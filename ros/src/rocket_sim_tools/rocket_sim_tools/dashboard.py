#!/usr/bin/env python3
"""Live GUI plots for every sensor topic the Godot bridges publish.

Discovers topics by message type, so new sensors appear automatically:

* sensor_msgs/Imu         -> linear acceleration, angular velocity, roll/pitch/yaw
* sensor_msgs/Image       -> live image tile with resolution and frame rate
* sensor_msgs/PointCloud2 -> top-down scatter (coloured by height) + point count
* rosgraph_msgs/Clock     -> simulation time and real-time factor

Subscriptions use best-effort QoS, which matches both reliable and best-effort
publishers. Time axes use the message stamps (simulation time when the Godot
clock is running).

    pixi run plots
    pixi run plots --window 20
"""

import argparse
import math
import signal
import sys
import threading
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
import rclpy
from rclpy.utilities import remove_ros_args
from pyqtgraph.Qt import QtCore, QtWidgets
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rocket_common.executor import make_executor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, PointCloud2

from rocket_sim_tools.msg_decode import cloud_to_xyz, image_to_array, stamp_seconds

IMU_TYPE = "sensor_msgs/msg/Imu"
IMAGE_TYPE = "sensor_msgs/msg/Image"
CLOUD_TYPE = "sensor_msgs/msg/PointCloud2"
CLOCK_TYPE = "rosgraph_msgs/msg/Clock"

AXIS_PENS = [pg.mkPen((230, 70, 70), width=1.5), pg.mkPen((70, 190, 90), width=1.5),
             pg.mkPen((80, 130, 240), width=1.5)]

def quaternion_to_rpy_deg(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class RateMeter:
    """Message rate over a sliding window of receive times (wall clock)."""

    def __init__(self, window_s=2.0):
        self.window_s = window_s
        self.times = deque()

    def tick(self):
        now = time.monotonic()
        self.times.append(now)
        while self.times and now - self.times[0] > self.window_s:
            self.times.popleft()

    def rate(self):
        now = time.monotonic()
        while self.times and now - self.times[0] > self.window_s:
            self.times.popleft()
        return len(self.times) / self.window_s


# ---------------------------------------------------------------------------
# Data stores: filled from ROS callbacks (executor thread), read by the GUI.
# ---------------------------------------------------------------------------
class ImuStore:
    def __init__(self, maxlen):
        self.lock = threading.Lock()
        self.rate = RateMeter()
        self.t = deque(maxlen=maxlen)
        self.acc = deque(maxlen=maxlen)
        self.gyro = deque(maxlen=maxlen)
        self.rpy = deque(maxlen=maxlen)
        self.frame_id = ""

    def add(self, msg):
        a, g, q = msg.linear_acceleration, msg.angular_velocity, msg.orientation
        with self.lock:
            self.rate.tick()
            self.frame_id = msg.header.frame_id
            self.t.append(stamp_seconds(msg.header.stamp))
            self.acc.append((a.x, a.y, a.z))
            self.gyro.append((g.x, g.y, g.z))
            self.rpy.append(quaternion_to_rpy_deg(q.x, q.y, q.z, q.w))

    def snapshot(self):
        with self.lock:
            if not self.t:
                return None
            return (np.fromiter(self.t, float), np.array(self.acc), np.array(self.gyro),
                    np.array(self.rpy), self.rate.rate(), self.frame_id)


class LatestStore:
    """Keeps only the newest message (images, point clouds)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.rate = RateMeter()
        self.msg = None
        self.version = 0

    def add(self, msg):
        with self.lock:
            self.rate.tick()
            self.msg = msg
            self.version += 1

    def take(self, last_version):
        with self.lock:
            if self.version == last_version:
                return None, last_version, self.rate.rate()
            return self.msg, self.version, self.rate.rate()


class SeriesStore:
    """(stamp, value) pairs, e.g. LiDAR point counts."""

    def __init__(self, maxlen):
        self.lock = threading.Lock()
        self.t = deque(maxlen=maxlen)
        self.v = deque(maxlen=maxlen)

    def add(self, t, v):
        with self.lock:
            self.t.append(t)
            self.v.append(v)

    def snapshot(self):
        with self.lock:
            return np.fromiter(self.t, float), np.fromiter(self.v, float)


class ClockStore:
    def __init__(self, maxlen):
        self.lock = threading.Lock()
        self.rate = RateMeter()
        self.wall = deque(maxlen=maxlen)
        self.sim = deque(maxlen=maxlen)

    def add(self, msg):
        with self.lock:
            self.rate.tick()
            self.wall.append(time.monotonic())
            self.sim.append(stamp_seconds(msg.clock))

    def snapshot(self):
        with self.lock:
            return np.fromiter(self.wall, float), np.fromiter(self.sim, float), self.rate.rate()


# ---------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------
class DashboardNode(Node):
    def __init__(self, args):
        super().__init__(
            "sensor_dashboard",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.args = args
        self.qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.lock = threading.Lock()
        self.imus = {}
        self.images = {}
        self.clouds = {}
        self.cloud_counts = {}
        self.clock = None
        self._sensor_subs = []
        self._discover()
        self.create_timer(1.0, self._discover)

    def _maxlen(self, rate_guess_hz):
        return int(self.args.window * rate_guess_hz * 2) + 100

    def _discover(self):
        for topic, types in self.get_topic_names_and_types():
            with self.lock:
                if IMU_TYPE in types and topic not in self.imus:
                    store = ImuStore(self._maxlen(400.0))
                    self.imus[topic] = store
                    self._sensor_subs.append(
                        self.create_subscription(Imu, topic, store.add, self.qos))
                    self.get_logger().info(f"Plotting IMU {topic}")
                elif IMAGE_TYPE in types and topic not in self.images:
                    store = LatestStore()
                    self.images[topic] = store
                    self._sensor_subs.append(
                        self.create_subscription(Image, topic, store.add, self.qos))
                    self.get_logger().info(f"Showing camera {topic}")
                elif CLOUD_TYPE in types and topic not in self.clouds:
                    store = LatestStore()
                    counts = SeriesStore(self._maxlen(60.0))
                    self.clouds[topic] = store
                    self.cloud_counts[topic] = counts

                    def on_cloud(msg, store=store, counts=counts):
                        store.add(msg)
                        counts.add(stamp_seconds(msg.header.stamp), msg.width * msg.height)

                    self._sensor_subs.append(
                        self.create_subscription(PointCloud2, topic, on_cloud, self.qos))
                    self.get_logger().info(f"Plotting point cloud {topic}")
                elif CLOCK_TYPE in types and topic == "/clock" and self.clock is None:
                    self.clock = ClockStore(self._maxlen(200.0))
                    self._sensor_subs.append(
                        self.create_subscription(Clock, topic, self.clock.add, self.qos))

    def streams(self):
        with self.lock:
            return dict(self.imus), dict(self.images), dict(self.clouds), \
                dict(self.cloud_counts), self.clock


# ---------------------------------------------------------------------------
# GUI panels
# ---------------------------------------------------------------------------
def disable_si_prefix(plot):
    # Show raw units (rad/s, ×) instead of auto-scaled ones (mrad/s, ×0.001).
    for axis in ("left", "bottom"):
        plot.getAxis(axis).enableAutoSIPrefix(False)


def make_time_plot(title, units):
    plot = pg.PlotWidget(title=title)
    plot.showGrid(x=True, y=True, alpha=0.25)
    plot.setLabel("left", units)
    plot.setLabel("bottom", "time", "s")
    plot.addLegend(offset=(5, 5), labelTextSize="8pt")
    disable_si_prefix(plot)
    return plot


class ImuPanel(QtWidgets.QWidget):
    def __init__(self, topic, store, window_s):
        super().__init__()
        self.topic, self.store, self.window_s = topic, store, window_s
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self.label = QtWidgets.QLabel(topic)
        layout.addWidget(self.label)
        row = QtWidgets.QHBoxLayout()
        layout.addLayout(row)
        self.curves = []
        specs = [("Linear acceleration (specific force)", "m/s²", "xyz"),
                 ("Angular velocity", "rad/s", "xyz"),
                 ("Orientation", "deg", ("roll", "pitch", "yaw"))]
        self.plots = []
        for title, units, names in specs:
            plot = make_time_plot(title, units)
            if self.plots:
                plot.setXLink(self.plots[0])
            curves = [plot.plot(pen=AXIS_PENS[i], name=str(names[i])) for i in range(3)]
            for curve in curves:
                curve.setClipToView(True)
                curve.setDownsampling(auto=True, method="peak")
            self.plots.append(plot)
            self.curves.append(curves)
            row.addWidget(plot)

    def refresh(self):
        snap = self.store.snapshot()
        if snap is None:
            return
        t, acc, gyro, rpy, rate, frame_id = snap
        keep = t >= t[-1] - self.window_s
        t = t[keep]
        for curves, values in zip(self.curves, (acc[keep], gyro[keep], rpy[keep])):
            for axis, curve in enumerate(curves):
                curve.setData(t, values[:, axis])
        self.plots[0].setXRange(t[-1] - self.window_s, t[-1], padding=0)
        self.label.setText(f"<b>{self.topic}</b>  frame <i>{frame_id}</i>  ·  {rate:.1f} Hz")


class CameraPanel(QtWidgets.QWidget):
    def __init__(self, topic, store):
        super().__init__()
        self.topic, self.store, self.version = topic, store, 0
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self.label = QtWidgets.QLabel(topic)
        layout.addWidget(self.label)
        view = pg.GraphicsLayoutWidget()
        self.viewbox = view.addViewBox(lockAspect=True, invertY=True)
        self.image = pg.ImageItem(axisOrder="row-major")
        self.viewbox.addItem(self.image)
        layout.addWidget(view)
        self.setMinimumSize(240, 200)

    def refresh(self):
        msg, self.version, rate = self.store.take(self.version)
        if msg is None:
            if rate == 0.0:
                self.label.setText(f"<b>{self.topic}</b>  ·  no frames")
            return
        image = image_to_array(msg)
        if image is None:
            self.label.setText(f"<b>{self.topic}</b>  ·  unsupported encoding {msg.encoding}")
            return
        self.image.setImage(image, autoLevels=False, levels=(0, 255))
        self.label.setText(
            f"<b>{self.topic}</b>  {msg.width}×{msg.height} {msg.encoding}  ·  {rate:.1f} fps")


class CloudPanel(QtWidgets.QWidget):
    def __init__(self, topic, store, counts, window_s, max_points):
        super().__init__()
        self.topic, self.store, self.counts = topic, store, counts
        self.window_s, self.max_points, self.version = window_s, max_points, 0
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self.label = QtWidgets.QLabel(topic)
        layout.addWidget(self.label)
        row = QtWidgets.QHBoxLayout()
        layout.addLayout(row)
        self.top = pg.PlotWidget(title="Top view (x forward, y left) · colour = z")
        self.top.setAspectLocked(True)
        self.top.showGrid(x=True, y=True, alpha=0.25)
        self.top.setLabel("left", "y", "m")
        self.top.setLabel("bottom", "x", "m")
        disable_si_prefix(self.top)
        self.scatter = pg.ScatterPlotItem(size=2, pen=None)
        self.top.addItem(self.scatter)
        self.colormap = pg.colormap.get("viridis")
        row.addWidget(self.top, 2)
        self.count_plot = make_time_plot("Points per scan", "points")
        self.count_curve = self.count_plot.plot(pen=AXIS_PENS[2], name="points")
        row.addWidget(self.count_plot, 1)

    def refresh(self):
        t, v = self.counts.snapshot()
        if len(t):
            keep = t >= t[-1] - self.window_s
            self.count_curve.setData(t[keep], v[keep])
        msg, self.version, rate = self.store.take(self.version)
        if msg is None:
            return
        xyz = cloud_to_xyz(msg, self.max_points)
        if xyz is None:
            self.label.setText(f"<b>{self.topic}</b>  ·  cloud has no float x/y/z fields")
            return
        if len(xyz):
            z = xyz[:, 2]
            span = max(float(z.max() - z.min()), 1e-6)
            brushes = self.colormap.map((z - z.min()) / span, mode="qcolor")
            # Show ROS x (forward) to the right and y (left) upwards.
            self.scatter.setData(x=xyz[:, 0], y=xyz[:, 1], brush=brushes)
            ranges = np.linalg.norm(xyz, axis=1)
            extra = f"range {ranges.min():.1f}–{ranges.max():.1f} m"
        else:
            self.scatter.clear()
            extra = "no returns"
        self.label.setText(
            f"<b>{self.topic}</b>  frame <i>{msg.header.frame_id}</i>  ·  "
            f"{msg.width * msg.height} pts  ·  {extra}  ·  {rate:.1f} Hz")


class ClockPanel(QtWidgets.QWidget):
    def __init__(self, store, window_s):
        super().__init__()
        self.store, self.window_s = store, window_s
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self.label = QtWidgets.QLabel("/clock")
        layout.addWidget(self.label)
        row = QtWidgets.QHBoxLayout()
        layout.addLayout(row)
        self.sim_plot = make_time_plot("Simulation time", "s")
        self.sim_plot.setLabel("bottom", "wall time", "s")
        self.sim_curve = self.sim_plot.plot(pen=AXIS_PENS[1], name="sim time")
        self.rtf_plot = make_time_plot("Real-time factor", "×")
        self.rtf_plot.setLabel("bottom", "wall time", "s")
        self.rtf_curve = self.rtf_plot.plot(pen=AXIS_PENS[2], name="RTF")
        self.rtf_plot.addItem(pg.InfiniteLine(1.0, angle=0, pen=pg.mkPen((150, 150, 150), style=QtCore.Qt.DashLine)))
        self.rtf_plot.setXLink(self.sim_plot)
        row.addWidget(self.sim_plot)
        row.addWidget(self.rtf_plot)
        self.start = time.monotonic()

    def refresh(self):
        wall, sim, rate = self.store.snapshot()
        if len(wall) < 2:
            return
        wall = wall - self.start
        keep = wall >= wall[-1] - self.window_s
        wall, sim = wall[keep], sim[keep]
        self.sim_curve.setData(wall, sim)
        if len(wall) >= 2:
            # RTF over ~0.5 s spans to smooth out polling jitter.
            lag = max(1, int(np.searchsorted(wall, wall[-1] - 0.5)))
            span = max(1, len(wall) - lag)
            dw = wall[span:] - wall[:-span]
            ds = sim[span:] - sim[:-span]
            valid = dw > 1e-6
            if valid.any():
                self.rtf_curve.setData(wall[span:][valid], ds[valid] / dw[valid])
                rtf = ds[valid][-1] / dw[valid][-1]
                self.label.setText(
                    f"<b>/clock</b>  sim t = {sim[-1]:.2f} s  ·  RTF {rtf:.2f}  ·  {rate:.0f} Hz")


class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, node, args):
        super().__init__()
        self.node, self.args = node, args
        self.setWindowTitle("ros2godot sensor dashboard")
        self.resize(1400, 900)
        self.panels = {}
        self.tabs = QtWidgets.QTabWidget()
        self.setCentralWidget(self.tabs)

        self.imu_grid = self._scroll_tab("IMU", QtWidgets.QVBoxLayout())
        self.camera_grid = self._scroll_tab("Cameras", QtWidgets.QGridLayout())
        self.cloud_grid = self._scroll_tab("LiDAR", QtWidgets.QVBoxLayout())
        self.clock_grid = self._scroll_tab("Clock", QtWidgets.QVBoxLayout())

        toolbar = self.addToolBar("controls")
        self.pause = QtWidgets.QCheckBox("Pause")
        toolbar.addWidget(self.pause)
        toolbar.addSeparator()
        toolbar.addWidget(QtWidgets.QLabel(" Window "))
        self.window_box = QtWidgets.QDoubleSpinBox()
        self.window_box.setRange(1.0, args.window)
        self.window_box.setValue(args.window)
        self.window_box.setSuffix(" s")
        self.window_box.valueChanged.connect(self._set_window)
        toolbar.addWidget(self.window_box)
        self.status = QtWidgets.QLabel()
        self.statusBar().addWidget(self.status)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(int(1000 / args.refresh_hz))

    def _scroll_tab(self, title, layout):
        container = QtWidgets.QWidget()
        container.setLayout(layout)
        if isinstance(layout, QtWidgets.QVBoxLayout):
            layout.addStretch(1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(container)
        self.tabs.addTab(scroll, title)
        return layout

    def _add_vbox(self, layout, widget):
        layout.insertWidget(layout.count() - 1, widget)

    def _set_window(self, value):
        for panel in self.panels.values():
            if hasattr(panel, "window_s"):
                panel.window_s = value

    def _sync_panels(self):
        imus, images, clouds, counts, clock = self.node.streams()
        window = self.window_box.value()
        for topic in sorted(imus):
            if ("imu", topic) not in self.panels:
                panel = ImuPanel(topic, imus[topic], window)
                panel.setMinimumHeight(260)
                self.panels[("imu", topic)] = panel
                self._add_vbox(self.imu_grid, panel)
        for topic in sorted(images):
            if ("camera", topic) not in self.panels:
                panel = CameraPanel(topic, images[topic])
                index = sum(1 for kind, _ in self.panels if kind == "camera")
                self.panels[("camera", topic)] = panel
                self.camera_grid.addWidget(panel, index // 2, index % 2)
        for topic in sorted(clouds):
            if ("cloud", topic) not in self.panels:
                panel = CloudPanel(topic, clouds[topic], counts[topic], window,
                                   self.args.max_points)
                panel.setMinimumHeight(380)
                self.panels[("cloud", topic)] = panel
                self._add_vbox(self.cloud_grid, panel)
        if clock is not None and ("clock", "/clock") not in self.panels:
            panel = ClockPanel(clock, window)
            panel.setMinimumHeight(300)
            self.panels[("clock", "/clock")] = panel
            self._add_vbox(self.clock_grid, panel)

        kinds = [kind for kind, _ in self.panels]
        self.status.setText(
            f"{kinds.count('imu')} IMU · {kinds.count('camera')} camera · "
            f"{kinds.count('cloud')} LiDAR · clock {'yes' if 'clock' in kinds else 'waiting'}"
            "   (topics are discovered automatically)")

    def refresh(self):
        self._sync_panels()
        if self.pause.isChecked():
            return
        current = self.tabs.currentIndex()
        for (kind, _), panel in self.panels.items():
            tab = {"imu": 0, "camera": 1, "cloud": 2, "clock": 3}[kind]
            if tab == current:
                panel.refresh()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--window", type=float, default=10.0,
                        help="seconds of history shown in time plots (default: 10)")
    parser.add_argument("--refresh-hz", type=float, default=30.0,
                        help="GUI refresh rate (default: 30)")
    parser.add_argument("--max-points", type=int, default=8000,
                        help="max LiDAR points drawn per scan (default: 8000)")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    if args.window <= 0 or args.refresh_hz <= 0 or args.max_points <= 0:
        parser.error("--window, --refresh-hz and --max-points must be positive")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = DashboardNode(args)
    executor = make_executor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    pg.setConfigOptions(antialias=False, background="k", foreground="w")
    app = QtWidgets.QApplication(sys.argv[:1])
    window = Dashboard(node, args)
    window.show()
    # Let Ctrl-C / SIGTERM (e.g. from ros2 launch) close the window cleanly.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())

    try:
        app.exec_() if hasattr(app, "exec_") else app.exec()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
