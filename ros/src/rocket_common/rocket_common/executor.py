"""The executor every Python node spins on.

rclpy's default (SingleThreadedExecutor) rebuilds its wait set in Python for every callback:
~490 us of CPU per message measured for a 370 Hz Odometry subscription (18% of a core for
that one topic). The nodes here take IMU, odometry and actuator state at the physics rate
(300 Hz x the real-time factor), so that overhead, not their own work, was most of their CPU.
rclpy's EventsExecutor (rclpy.experimental, Jazzy 7.1+) dispatches from C++: ~200 us per
message on the same test, sim-time timers included. Same callbacks, same order of delivery
per topic, single-threaded like before.

ROCKET_EXECUTOR=single goes back to the SingleThreadedExecutor.
"""

import os


def make_executor():
    if os.environ.get("ROCKET_EXECUTOR", "events") != "single":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except ImportError:
            pass
    from rclpy.executors import SingleThreadedExecutor
    return SingleThreadedExecutor()


def spin(node):
    """Spin `node` until shutdown (drop-in for rclpy.spin(node))."""
    executor = make_executor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.remove_node(node)
        executor.shutdown()
