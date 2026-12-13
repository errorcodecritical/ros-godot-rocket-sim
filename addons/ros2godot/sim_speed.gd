class_name SimSpeed
extends Node
## Simulation speed and performance read-out.
##
## The physics step (the simulation's dt) stays 1 / physics_ticks_per_second of the project
## settings whatever the speed: for speed k the engine runs k times as many ticks per wall
## second (Engine.physics_ticks_per_second = base * k) and scales every tick's delta back by
## Engine.time_scale = k, so each tick still advances the simulation (and GodotClockSource's
## /clock) by exactly 1 / base. Same ticks, same dt, same results - only faster or slower, as
## far as the CPU and GPU keep up. When they cannot, the engine falls behind (the real-time
## factor drops below the target); the step never grows.
##
## render_fps caps the main window's frame rate: fewer frames per wall second leaves more time
## for physics. Camera sensors render their own viewports at their stream rate, which must not
## exceed this cap (a capture needs a frame).
##
## The overlay (and a log line every log_every_s) shows the measured real-time factor, frames
## per second, physics ticks per frame and where the frame time goes. Command line:
##     godot --path . -- --sim-speed=2 --render-fps=30 --perf-overlay=1 --main-view=0
##           --disable-sensors=Cam_OpticalFlow_Down,Cam_StarTracker
## As fast as the machine allows (no wall-clock pacing, same fixed step):
##     godot --path . --disable-vsync --fixed-fps 60 -- --main-view=0

@export var speed := 1.0
@export var render_fps := 0              ## 0 = unlimited
## false: the main window draws no 3D (only the overlays). Camera sensors render their own
## viewports regardless, so they keep working - the cheapest way to run with cameras.
@export var render_main_view := true
## Sensor nodes (by name, anywhere in the scene) to switch off, e.g. cameras nothing uses:
## ["Cam_OpticalFlow_Down", "Cam_StarTracker"]
@export var disabled_sensors: Array[String] = []
## > 0: stream rate of every camera sensor [Hz] (e.g. 10, what rocket_perception's pad_pose
## uses); each capture costs a render and a synchronous GPU readback
@export var camera_rate_hz := 0.0
@export var show_overlay := true
@export var log_every_s := 10.0

var base_hz := 300
var _label: Label
var _sim_s := 0.0
var _win_sim := 0.0
var _win_wall := 0
var _win_frames := 0
var _win_ticks := 0
var _log_wall := 0
var _rtf := 0.0
var _fps := 0.0
var _tpf := 0.0

func _ready() -> void:
	process_mode = Node.PROCESS_MODE_ALWAYS
	for arg in OS.get_cmdline_user_args():
		var kv := arg.trim_prefix("--").split("=", true, 1)
		if kv.size() < 2:
			continue
		match kv[0]:
			"sim-speed":
				speed = kv[1].to_float()
			"render-fps":
				render_fps = kv[1].to_int()
			"perf-overlay":
				show_overlay = kv[1] != "0"
			"main-view":
				render_main_view = kv[1] != "0"
			"camera-rate":
				camera_rate_hz = kv[1].to_float()
			"disable-sensors":
				disabled_sensors.assign(kv[1].split(",", false))
	if DisplayServer.get_name() == "headless":
		push_warning("SimSpeed: running --headless: the renderer is a dummy, so camera sensors produce no images "
			+ "(and pad vision gets nothing). For a run without a screen use a virtual display instead: "
			+ "xvfb-run -a godot --path . -- ...  (scripts/test_sim.sh does this when there is no display)")
	base_hz = int(ProjectSettings.get_setting("physics/common/physics_ticks_per_second", 300))
	apply()
	if not render_main_view:
		get_viewport().disable_3d = true
		print("SimSpeed: main view not rendered (camera sensors still render their own viewports)")
	if camera_rate_hz > 0.0:
		for cam in get_tree().root.find_children("*", "CameraSensorROS", true, false):
			cam.set(&"stream_rate_hz", camera_rate_hz)
		print("SimSpeed: camera sensors stream at %.0f Hz" % camera_rate_hz)
	for sensor_name in disabled_sensors:
		var n := get_tree().root.find_child(sensor_name, true, false)
		if n == null:
			push_warning("SimSpeed: no sensor node named %s" % sensor_name)
			continue
		n.process_mode = Node.PROCESS_MODE_DISABLED
		print("SimSpeed: sensor %s switched off" % sensor_name)
	if show_overlay:
		var layer := CanvasLayer.new()
		layer.layer = 11
		_label = Label.new()
		_label.anchor_left = 1.0
		_label.anchor_right = 1.0
		_label.offset_left = -470
		_label.offset_top = 10
		_label.add_theme_font_size_override(&"font_size", 14)
		_label.add_theme_color_override(&"font_outline_color", Color.BLACK)
		_label.add_theme_constant_override(&"outline_size", 4)
		layer.add_child(_label)
		add_child(layer)
	_win_wall = Time.get_ticks_usec()
	_log_wall = _win_wall

## Apply `speed` and `render_fps` (call again after changing them at run time).
func apply() -> void:
	speed = clampf(speed, 0.05, 20.0)
	var ticks := maxi(1, int(round(base_hz * speed)))
	Engine.physics_ticks_per_second = ticks
	Engine.time_scale = float(ticks) / float(base_hz)       # delta = time_scale / ticks = 1 / base_hz exactly
	var steps0 := int(ProjectSettings.get_setting("physics/common/max_physics_steps_per_frame", 8))
	Engine.max_physics_steps_per_frame = maxi(steps0, ceili(ticks / 15.0))   # keep up down to 15 frames/s
	Engine.max_fps = maxi(render_fps, 0)
	if "--fixed-fps" in OS.get_cmdline_args() and render_fps > 0:
		# free-running: every frame advances the simulation by a fixed time, so a frame cap
		# would cap the simulation speed itself
		Engine.max_fps = 0
		print("SimSpeed: --fixed-fps given: render cap ignored (it would cap the simulation speed)")
	print("SimSpeed: dt 1/%d s, target %.2fx real time (%d ticks per wall second), render cap %s" % [
		base_hz, Engine.time_scale, ticks, str(render_fps) + " fps" if render_fps > 0 else "none"])

func _physics_process(delta: float) -> void:
	_sim_s += delta
	_win_sim += delta
	_win_ticks += 1

func _process(_delta: float) -> void:
	_win_frames += 1
	var now := Time.get_ticks_usec()
	var wall := (now - _win_wall) * 1e-6
	if wall < 1.0:
		return
	_rtf = _win_sim / wall
	_fps = _win_frames / wall
	_tpf = float(_win_ticks) / maxf(_win_frames, 1)
	_win_sim = 0.0
	_win_ticks = 0
	_win_frames = 0
	_win_wall = now
	# Godot's monitors hold the slowest physics tick and the slowest process step of the
	# last second (maxima, not averages)
	var tick_ms := Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1000.0
	var proc_ms := Performance.get_monitor(Performance.TIME_PROCESS) * 1000.0
	var frame_ms := 1000.0 / maxf(_fps, 0.1)
	var limit := ""
	if _tpf >= Engine.max_physics_steps_per_frame - 0.5:
		limit = "  [at the ticks-per-frame cap: frames too slow]"
	var text := "sim %.0f s   real-time factor %.2f (target %.2f)\n%.0f fps (%.1f ms per frame), %.1f physics ticks per frame%s\nslowest in the last second: physics tick %.1f ms, process step %.1f ms" % [
		_sim_s, _rtf, Engine.time_scale, _fps, frame_ms, _tpf, limit, tick_ms, proc_ms]
	if _label:
		_label.text = text
	if log_every_s > 0.0 and (now - _log_wall) * 1e-6 >= log_every_s:
		_log_wall = now
		print("SimSpeed: " + text.replace("\n", " | "))
