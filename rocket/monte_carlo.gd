class_name MonteCarloRunner
extends Node
## Flight tests and the M6 test campaign, run in the simulation itself: missions (or hops)
## flown one after another by the real flight software over ROS, judged from Godot's ground
## truth. Two modes:
##   test suite  fixed cases with pass/fail limits (tests/flight/<suite>.json):
##               `pixi run test-sim` or `godot --path . -- --test-suite=mission --mc-quit`
##               -> recordings/tests/<suite>-<time>/results.jsonl, exit code 1 on a failure
##   campaign    random dispersions per run (Monte Carlo), statistics afterwards (below)
##
## Per run: put the vehicle back on the pad (RocketPhysics / RocketActuators / RocketFailure
## reset_vehicle), apply the run's dispersions, wait for it to settle, publish a
## MissionRequest (/mission/request; rocket_sim_tools' campaign_operator sends the FlyMission
## goal, the estimator re-initialises), then watch: closest approach to the target, the
## touchdown (speeds just before foot contact, tilt, distance from the pad centre), a vehicle
## loss (RocketFailure), and the vehicle a few seconds later (tip-over). One JSON line per run
## goes to recordings/montecarlo/<campaign>/runs.jsonl; `pixi run campaign-report <campaign>`
## summarises it. A campaign resumes where it stopped (finished runs are skipped).
##
## Start: `pixi run sim`, `pixi run mission estimate:=true campaign:=true`, then Play with
## `enabled` ticked (inspector), or from a shell:
##     godot --path . -- --mc-name=ref --mc-runs=200 [--mc-targets=envelope] [--mc-wind=5]
##           [--mc-gust=1] [--mc-wind-known=0.5] [--mc-cancel-rate=0.1] [--mc-seed=1]
##           [--mc-only-run=17] [--mc-quit]
##
## Each run's dispersions come from (seed, run index) alone, so `only_run` flies one run again
## with exactly the same draw. Outcomes (thresholds mirror rocket_guidance.mission and
## rocket_common.vehicle CRASH_*):
##   success / target missed / unsafe landing / vehicle lost / error (no lift-off: goal refused?)

@export var enabled := false
@export var campaign_name := "ref"
@export var runs := 200
@export var campaign_seed := 1
## "east,north,up" in the map frame (up = vehicle origin height at the apex), or "envelope"
@export var targets := "150,0,300"
@export var tolerance_m := 25.0
@export var only_run := -1               ## >= 0: fly just this run (again), not the campaign
## Test suite name (tests/flight/<suite>.json); empty = random campaign
@export var suite := ""

@export_group("Dispersions")
@export var wind_max_mps := 5.0          ## steady wind ~ U(0, max), direction ~ U(0, 360 deg)
@export var gust_sigma_mps := 1.0        ## Gauss-Markov gusts per horizontal axis
@export var gust_tau_s := 4.0
@export var wind_known_sigma_mps := -1.0 ## >= 0: the guidance is told the steady wind with this error
@export var thrust_sigma := 0.015
@export var aero_sigma := 0.10           ## RocketPhysics.density_scale (body and fin forces)
@export var lox_sigma_kg := 25.0
@export var rp1_sigma_kg := 10.0
@export var gas_sigma_kg := 2.0
@export var ignition_delay_s := Vector2(0.30, 0.45)
@export var cancel_rate := 0.0           ## share of runs whose goal is cancelled in flight

@export_group("Timing")
@export var settle_s := 4.0              ## on the pad after a reset, before the request
@export var timeout_s := 150.0           ## from the request to touchdown
@export var liftoff_timeout_s := 30.0
@export var landed_wait_s := 4.0         ## after touchdown, before judging (tip-over, explosion)

@export_group("Nodes")
@export var rocket_path: NodePath = ^"../Rocket"
@export var quit_when_done := false

# limits (rocket_guidance.mission.MissionConfig) and loss thresholds (rocket_common.vehicle)
const SAFE_VERTICAL := 3.0
const SAFE_LATERAL := 2.5
const SAFE_TILT := 8.0
const PAD_ACCURACY := 20.0
const CRASH_VERTICAL := 6.0
const CRASH_LATERAL := 4.0
const CRASH_TILT := 15.0
const PAD_RADIUS := 43.0
const MAX_RANGE := 200.0
const MIN_APEX := 250.0
const MAX_APEX := 600.0
const LOX_NOMINAL := 4917.0
const RP1_NOMINAL := 2083.0
const GAS_NOMINAL := 150.0

enum { IDLE, RESET, SETTLE, FLY, LANDED, DONE }

var _rocket: RocketPhysics
var _actuators: Node
var _failure: Node
var _geo: GeoReference
var _pub: ChannelPublisherROS
var _label: Label
var _dir := ""
var _done := {}                 # run -> outcome
var _queue: Array[int] = []
var _state := IDLE
var _t := 0.0
var _run := -1
var _d := {}                    # this run's dispersion
var _request_id := 0
var _pub_accum := 0.0
var _start_xf: Transform3D
var _wind_mean := Vector3.ZERO  # Godot frame
var _gust := Vector3.ZERO
var _rng := RandomNumberGenerator.new()
var _gust_rng := RandomNumberGenerator.new()
var _airborne := false
var _min_miss := INF
var _prev_vel := Vector3.ZERO
var _td := {}
var _tl := {}                     # run timeline (s from the request, heights in m)
var _t_request := 0.0
var _wall0 := 0
var _counts := {}
var _cases: Array = []          # test suite cases
var _suite_expect := {}
var _suite_kind := "mission"
var _suite_liftoff_s := 0.0
var _failures: Array = []

func _ready() -> void:
	_parse_cmdline()
	if not enabled:
		set_physics_process(false)
		return
	process_physics_priority = 40            # before the actuators (50) and the physics (100)
	_rocket = get_node_or_null(rocket_path) as RocketPhysics
	_geo = GeoReference.find(get_tree())
	if _rocket == null or _geo == null:
		push_error("MonteCarloRunner: needs rocket_path -> RocketPhysics and a GeoReference")
		set_physics_process(false)
		return
	_actuators = _rocket.get_node_or_null(^"Actuators")
	_failure = _rocket.get_node_or_null(^"Failure")
	_start_xf = _rocket.global_transform
	_pub = ChannelPublisherROS.new()
	_pub.name = "Channel_mission_request"
	_pub.ipc_id = "mission_request"
	_pub.topic_name = "/mission/request"
	_pub.frame_id = _geo.map_frame
	_pub.schema = "mission_request"
	_pub.value_names = PackedStringArray(["request_id", "run", "kind", "target_east_m", "target_north_m",
			"target_up_m", "tolerance_m", "wind_east_mps", "wind_north_mps", "cancel_after_s"])
	add_child(_pub)
	_make_hud()
	if suite != "":
		_open_suite()
	else:
		_open_campaign()
	_state = RESET if not _queue.is_empty() else DONE
	if _state == DONE:
		_hud("campaign %s: all %d runs already done (pixi run campaign-report %s)" % [campaign_name, runs, campaign_name])

# ---------------------------------------------------------------------------- loop
func _physics_process(delta: float) -> void:
	_t += delta
	match _state:
		RESET:
			_begin_run()
		SETTLE:
			if _t >= settle_s:
				_request_id = 1 + (_rng.randi() % 2000000000)
				_state = FLY
				_t = 0.0
				_t_request = 0.0
				_airborne = false
				_min_miss = INF
				_td = {}
				_tl = {"apex_m": 0.0}
				_publish()
		FLY:
			_fly(delta)
		LANDED:
			_publish_tick(delta)
			if _t >= landed_wait_s:
				_finish_run()
	if _state in [SETTLE, FLY, LANDED]:
		_update_wind(delta)
		_hud_progress()
	_prev_vel = _rocket.linear_velocity

func _begin_run() -> void:
	_run = _queue.pop_front()
	_d = _case(_run) if not _cases.is_empty() else _sample(_run)
	_rng.seed = hash([campaign_seed, _run, "request"])
	_gust_rng.seed = hash([campaign_seed, _run, "gust"])
	_gust = Vector3.ZERO
	var w: Array = _d["wind"]
	_wind_mean = Vector3(w[0], 0.0, -w[1])                     # ENU -> Godot
	_rocket.wind_velocity_world = _wind_mean
	if _failure and _failure.has_method(&"reset"):
		_failure.call(&"reset")
	if _actuators and _actuators.has_method(&"reset_vehicle"):
		_actuators.call(&"reset_vehicle")
		_actuators.set(&"ignition_delay_s", float(_d["ignition_delay_s"]))
	var xf := _start_xf
	xf.basis = Basis(Vector3.UP, deg_to_rad(float(_d["yaw0_deg"]))) * _start_xf.basis
	_rocket.reset_vehicle(xf, float(_d["lox_kg"]), float(_d["rp1_kg"]), float(_d["gas_kg"]))
	_rocket.set_thrust_scale(float(_d["thrust_scale"]))
	_rocket.density_scale = float(_d["aero_scale"])
	if int(_d.get("ignitions_left", -1)) >= 0 and _actuators and _actuators.has_method(&"set_ignitions_left"):
		_actuators.call(&"set_ignitions_left", &"center", int(_d["ignitions_left"]))
	_wall0 = Time.get_ticks_msec()
	_state = SETTLE
	_t = 0.0
	print("MonteCarlo %s: run %d (%d left) %s" % [campaign_name, _run, _queue.size(), JSON.stringify(_d)])

func _fly(delta: float) -> void:
	_publish_tick(delta)
	var p := _geo.world_to_enu(_rocket.global_position)
	var tgt: Array = _d["target"]
	var height := p.z - _start_enu_z()
	if height > 2.0:
		if not _airborne:
			_tl["liftoff_s"] = _t
		_airborne = true
	# timeline from the request: lift-off, apex, legs stowed (start) and deployed again (complete)
	if _airborne and height > float(_tl["apex_m"]):
		_tl["apex_m"] = height
		_tl["apex_s"] = _t
	if _actuators and _actuators.has_method(&"legs_deployed"):
		var deployed := bool(_actuators.call(&"legs_deployed"))
		if not deployed and not _tl.has("legs_stow_s"):
			_tl["legs_stow_s"] = _t
			_tl["legs_stow_h_m"] = height
		elif deployed and _tl.has("legs_stow_s") and not _tl.has("legs_deployed_s"):
			_tl["legs_deployed_s"] = _t
			_tl["legs_deployed_h_m"] = height
	if _airborne:
		_min_miss = minf(_min_miss, p.distance_to(Vector3(tgt[0], tgt[1], tgt[2])))
	var destroyed := _rocket.destroyed
	if _airborne and (_rocket.get_contact_count() > 0 or destroyed) and _td.is_empty():
		var v := _geo.world_vector_to_enu(_prev_vel)
		_tl["touchdown_s"] = _t
		_td = {"t": _t, "vz": v.z, "vlat": Vector2(v.x, v.y).length(), "x": p.x, "y": p.y,
			"offset": Vector2(p.x, p.y).length(),
			"tilt_deg": rad_to_deg(_rocket.global_transform.basis.y.angle_to(Vector3.UP))}
		_state = LANDED
		_t = 0.0
		return
	var lift_s := _suite_liftoff_s if _suite_liftoff_s > 0.0 else liftoff_timeout_s
	if not _airborne and _t > lift_s:
		_record("no lift-off", ["no lift-off within %.0f s (goal refused? is the operator / hop node running?)" % lift_s])
	elif _t > timeout_s:
		_record("vehicle lost", ["no touchdown within %.0f s" % timeout_s])

func _finish_run() -> void:
	var reasons: Array = []
	var outcome := "success"
	var td := _td
	var tilt_now := rad_to_deg(_rocket.global_transform.basis.y.angle_to(Vector3.UP))
	if _rocket.destroyed:
		outcome = "vehicle lost"
		reasons.append("destroyed: %s" % _rocket.destroyed_reason)
	else:
		var lost: Array = []
		if -float(td["vz"]) > CRASH_VERTICAL: lost.append("hard landing %.1f m/s" % -float(td["vz"]))
		if float(td["vlat"]) > CRASH_LATERAL: lost.append("lateral %.1f m/s" % td["vlat"])
		if float(td["tilt_deg"]) > CRASH_TILT or tilt_now > 30.0: lost.append("tipped over (%.0f deg)" % maxf(float(td["tilt_deg"]), tilt_now))
		if float(td["offset"]) > PAD_RADIUS: lost.append("off the pad %.0f m" % td["offset"])
		if not lost.is_empty():
			outcome = "vehicle lost"
			reasons = lost
		else:
			var unsafe: Array = []
			if -float(td["vz"]) > SAFE_VERTICAL: unsafe.append("vertical %.2f m/s" % -float(td["vz"]))
			if float(td["vlat"]) > SAFE_LATERAL: unsafe.append("lateral %.2f m/s" % td["vlat"])
			if float(td["tilt_deg"]) > SAFE_TILT: unsafe.append("tilt %.1f deg" % td["tilt_deg"])
			if float(td["offset"]) > PAD_ACCURACY: unsafe.append("offset %.1f m" % td["offset"])
			if not unsafe.is_empty():
				outcome = "unsafe landing"
				reasons = unsafe
			elif _d["cancel_at_s"] == null and not (_min_miss < tolerance_m):
				outcome = "target missed"
				reasons.append("miss %.1f m" % _min_miss)
	_record(outcome, reasons)

func _record(outcome: String, reasons: Array) -> void:
	var miss = null
	if _min_miss < INF:
		miss = _min_miss
	var row := {"run": _run, "dispersion": _d, "outcome": outcome, "reasons": reasons,
		"cancelled": _d["cancel_at_s"] != null, "target_miss_m": miss,
		"propellant_kg": _rocket.lox_kg + _rocket.rp1_kg, "gas_kg": _rocket.rcs_gas_kg,
		"ignitions_used": 4 - (int(_actuators.call(&"ignitions_left", &"center")) if _actuators else 0),
		"destroyed_reason": _rocket.destroyed_reason, "wall_s": (Time.get_ticks_msec() - _wall0) / 1000.0,
		"timeline": _tl, "sim_rate_hz": Engine.physics_ticks_per_second / maxf(Engine.time_scale, 1e-6)}
	if not _td.is_empty():
		row["t_touchdown"] = _td["t"]
		for k in ["vz", "vlat", "x", "y", "offset", "tilt_deg"]:
			row[k] = _td[k]
	var file_name := "runs.jsonl"
	if not _cases.is_empty():
		var fails := _judge(outcome, reasons)
		row["case"] = _d["name"]
		row["pass"] = fails.is_empty()
		row["failures"] = fails
		file_name = "results.jsonl"
		if fails.is_empty():
			print_rich("[color=green][b]PASS[/b][/color] %s" % _d["name"])
		else:
			_failures.append("%s: %s" % [_d["name"], "; ".join(fails)])
			print_rich("[color=red][b]FAIL[/b][/color] %s: %s" % [_d["name"], "; ".join(fails)])
	var f := FileAccess.open(_dir.path_join(file_name), FileAccess.READ_WRITE)
	if f == null:
		f = FileAccess.open(_dir.path_join(file_name), FileAccess.WRITE)
	if f:
		f.seek_end()
		f.store_line(JSON.stringify(row))
		f.close()
	_done[_run] = outcome
	_counts[outcome] = int(_counts.get(outcome, 0)) + 1
	print_rich("[b]MonteCarlo %s: run %d -> %s[/b] %s" % [campaign_name, _run, outcome, ", ".join(reasons)])
	if _queue.is_empty():
		_state = DONE
		var summary := "campaign %s done: %s. pixi run campaign-report %s" % [campaign_name, JSON.stringify(_counts), campaign_name]
		var code := 0
		if not _cases.is_empty():
			summary = "test suite %s: %d of %d cases passed%s\n%s" % [suite, _cases.size() - _failures.size(), _cases.size(),
				"" if _failures.is_empty() else " - FAILED:", "\n".join(_failures)]
			code = 0 if _failures.is_empty() else 1
			var sf := FileAccess.open(_dir.path_join("summary.json"), FileAccess.WRITE)
			sf.store_string(JSON.stringify({"suite": suite, "cases": _cases.size(), "failures": _failures}, " "))
			sf.close()
		print(summary)
		_hud(summary)
		if quit_when_done:
			get_tree().quit(code)
	else:
		_state = RESET
	_t = 0.0

# ---------------------------------------------------------------------------- wind, request
func _update_wind(delta: float) -> void:
	var a := exp(-delta / maxf(gust_tau_s, 1e-3))
	var b := float(_d["gust_sigma_mps"]) * sqrt(1.0 - a * a)
	_gust.x = a * _gust.x + b * _gust_rng.randfn()
	_gust.z = a * _gust.z + b * _gust_rng.randfn()
	_rocket.wind_velocity_world = _wind_mean + _gust

func _publish_tick(delta: float) -> void:
	_pub_accum += delta
	if _pub_accum >= 0.2:
		_pub_accum = 0.0
		_publish()

func _publish() -> void:
	var tgt: Array = _d["target"]
	var told = _d["wind_told"]
	var wind_e := 0.0
	var wind_n := 0.0
	if told != null:
		wind_e = float(told[0])
		wind_n = float(told[1])
	var cancel = _d["cancel_at_s"]
	var kind := 1 if str(_d.get("kind", "mission")) == "hop" else 0
	var v := PackedFloat64Array([_request_id, _run, kind, tgt[0], tgt[1], tgt[2], tolerance_m, wind_e, wind_n,
		float(cancel) if cancel != null else -1.0])
	_pub.publish(v)

func _start_enu_z() -> float:
	return _geo.world_to_enu(_start_xf.origin).z

# ---------------------------------------------------------------------------- dispersions
func _sample(i: int) -> Dictionary:
	var r := RandomNumberGenerator.new()
	r.seed = hash([campaign_seed, i])
	var target := []
	if targets == "envelope":
		var rr := MAX_RANGE * sqrt(r.randf())
		var az := r.randf() * TAU
		target = [rr * cos(az), rr * sin(az), r.randf_range(MIN_APEX, MAX_APEX)]
	else:
		for s in targets.split(","):
			target.append(s.to_float())
	var speed := r.randf() * wind_max_mps
	var wdir := r.randf() * TAU
	var wind := [speed * cos(wdir), speed * sin(wdir), 0.0]
	var told = null
	if wind_known_sigma_mps >= 0.0:
		told = [wind[0] + r.randfn(0.0, wind_known_sigma_mps), wind[1] + r.randfn(0.0, wind_known_sigma_mps)]
	var cancel = null
	if r.randf() < cancel_rate:
		cancel = r.randf_range(3.0, 15.0)
	return {
		"target": target, "wind": wind, "gust_sigma_mps": gust_sigma_mps,
		"thrust_scale": r.randfn(1.0, thrust_sigma), "aero_scale": maxf(r.randfn(1.0, aero_sigma), 0.5),
		"lox_kg": minf(r.randfn(LOX_NOMINAL, lox_sigma_kg), 5000.0),
		"rp1_kg": minf(r.randfn(RP1_NOMINAL, rp1_sigma_kg), 2000.0),
		"gas_kg": r.randfn(GAS_NOMINAL, gas_sigma_kg),
		"ignition_delay_s": r.randf_range(ignition_delay_s.x, ignition_delay_s.y),
		"yaw0_deg": r.randf() * 360.0, "cancel_at_s": cancel, "wind_told": told,
	}

# ---------------------------------------------------------------------------- test suite
func _open_suite() -> void:
	var path := "res://tests/flight/%s.json" % suite
	if not FileAccess.file_exists(path):
		push_error("MonteCarloRunner: no test suite %s" % path)
		return
	var spec = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not (spec is Dictionary) or not spec.has("cases"):
		push_error("MonteCarloRunner: %s is not a test suite (needs \"cases\")" % path)
		return
	_cases = spec["cases"]
	_suite_expect = spec.get("expect", {})
	_suite_kind = str(spec.get("kind", "mission"))
	_suite_liftoff_s = float(spec.get("liftoff_timeout_s", 0.0))
	tolerance_m = float(spec.get("tolerance_m", tolerance_m))
	var stamp := Time.get_datetime_string_from_system(false, true).replace(":", "").replace(" ", "-")
	_dir = ProjectSettings.globalize_path("res://").path_join("recordings/tests").path_join("%s-%s" % [suite, stamp])
	DirAccess.make_dir_recursive_absolute(_dir)
	if only_run >= 0:
		_queue.append(only_run)
	else:
		for i in _cases.size():
			_queue.append(i)
	print("Test suite %s: %d cases -> %s" % [suite, _queue.size(), _dir])

func _case(i: int) -> Dictionary:
	var c: Dictionary = _cases[i]
	var kind := str(c.get("kind", _suite_kind))
	var w: Array = c.get("wind", [0.0, 0.0])
	var tgt: Array = c.get("target", [0.0, 0.0, float(c.get("apex", 100.0))])
	var expect := _suite_expect.duplicate()
	expect.merge(c.get("expect", {}), true)
	return {"name": str(c.get("name", "case %d" % i)), "kind": kind,
		"target": [float(tgt[0]), float(tgt[1]), float(tgt[2])], "wind": [float(w[0]), float(w[1]), 0.0],
		"gust_sigma_mps": float(c.get("gust", 0.0)), "thrust_scale": float(c.get("thrust_scale", 1.0)),
		"aero_scale": float(c.get("aero_scale", 1.0)), "lox_kg": LOX_NOMINAL, "rp1_kg": RP1_NOMINAL,
		"gas_kg": GAS_NOMINAL, "ignition_delay_s": float(c.get("ignition_delay_s", 0.35)),
		"yaw0_deg": float(c.get("yaw0_deg", 0.0)), "cancel_at_s": c.get("cancel_at_s", null),
		"wind_told": c.get("wind_told", null), "ignitions_left": int(c.get("ignitions_left", -1)),
		"expect": expect}

## Failed checks of this test case (empty = pass).
func _judge(outcome: String, reasons: Array) -> Array:
	var e: Dictionary = _d["expect"]
	var fails: Array = []
	if str(e.get("outcome", "landed")) == "refused":
		if outcome != "no lift-off":
			fails.append("expected the goal to be refused, but it flew (%s)" % outcome)
		return fails
	if outcome == "no lift-off" or _rocket.destroyed or _td.is_empty():
		fails.append("%s: %s" % [outcome, ", ".join(reasons)])
		return fails
	var vz := -float(_td["vz"])
	if e.has("vertical_max") and vz > float(e["vertical_max"]):
		fails.append("vertical %.2f m/s > %.2f" % [vz, float(e["vertical_max"])])
	if e.has("vertical_min") and vz < float(e["vertical_min"]):
		fails.append("vertical %.2f m/s < %.2f (hovering down)" % [vz, float(e["vertical_min"])])
	if e.has("lateral_max") and float(_td["vlat"]) > float(e["lateral_max"]):
		fails.append("lateral %.2f m/s > %.2f" % [float(_td["vlat"]), float(e["lateral_max"])])
	if e.has("tilt_max") and float(_td["tilt_deg"]) > float(e["tilt_max"]):
		fails.append("tilt %.1f deg > %.1f" % [float(_td["tilt_deg"]), float(e["tilt_max"])])
	if e.has("offset_max") and float(_td["offset"]) > float(e["offset_max"]):
		fails.append("offset %.1f m > %.1f" % [float(_td["offset"]), float(e["offset_max"])])
	if bool(e.get("target", false)) and _d["cancel_at_s"] == null and not (_min_miss < tolerance_m):
		fails.append("target miss %.1f m > %.0f" % [_min_miss, tolerance_m])
	return fails

# ---------------------------------------------------------------------------- campaign files
func _settings() -> Dictionary:
	return {"seed": campaign_seed, "targets": targets, "tolerance_m": tolerance_m, "wind_max_mps": wind_max_mps,
		"gust_sigma_mps": gust_sigma_mps, "gust_tau_s": gust_tau_s, "wind_known_sigma_mps": wind_known_sigma_mps,
		"thrust_sigma": thrust_sigma, "aero_sigma": aero_sigma, "lox_sigma_kg": lox_sigma_kg,
		"rp1_sigma_kg": rp1_sigma_kg, "gas_sigma_kg": gas_sigma_kg,
		"ignition_delay_s": [ignition_delay_s.x, ignition_delay_s.y], "cancel_rate": cancel_rate}

func _open_campaign() -> void:
	_dir = ProjectSettings.globalize_path("res://").path_join("recordings/montecarlo").path_join(campaign_name)
	DirAccess.make_dir_recursive_absolute(_dir)
	var meta_path := _dir.path_join("campaign.json")
	var settings := _settings()
	if FileAccess.file_exists(meta_path):
		var old = JSON.parse_string(FileAccess.get_file_as_string(meta_path))
		if JSON.stringify(old, "", true) != JSON.stringify(JSON.parse_string(JSON.stringify(settings)), "", true):
			push_error("MonteCarloRunner: %s holds a campaign with other settings; use another campaign_name" % meta_path)
			_queue.clear()
			return
	else:
		var f := FileAccess.open(meta_path, FileAccess.WRITE)
		f.store_string(JSON.stringify(settings, " ", true))
		f.close()
	var runs_path := _dir.path_join("runs.jsonl")
	if FileAccess.file_exists(runs_path):
		for line in FileAccess.get_file_as_string(runs_path).split("\n", false):
			var row = JSON.parse_string(line)
			if row is Dictionary and row.has("run"):
				_done[int(row["run"])] = row["outcome"]
				_counts[row["outcome"]] = int(_counts.get(row["outcome"], 0)) + 1
	if only_run >= 0:
		_queue.clear()
		_queue.append(only_run)
	else:
		for i in runs:
			if not _done.has(i):
				_queue.append(i)
	print("MonteCarlo %s: %d done, %d to fly -> %s" % [campaign_name, _done.size(), _queue.size(), _dir])

func _parse_cmdline() -> void:
	for arg in OS.get_cmdline_user_args():
		var kv := arg.trim_prefix("--").split("=", true, 1)
		var key := kv[0]
		var val := kv[1] if kv.size() > 1 else ""
		match key:
			"mc-name":
				campaign_name = val
				enabled = true
			"mc-runs": runs = int(val)
			"mc-seed": campaign_seed = int(val)
			"mc-targets": targets = val
			"mc-wind": wind_max_mps = float(val)
			"mc-gust": gust_sigma_mps = float(val)
			"mc-wind-known": wind_known_sigma_mps = float(val)
			"mc-cancel-rate": cancel_rate = float(val)
			"mc-only-run": only_run = int(val)
			"mc-quit": quit_when_done = true
			"test-suite":
				suite = val
				enabled = true
				quit_when_done = true

# ---------------------------------------------------------------------------- HUD
func _make_hud() -> void:
	var layer := CanvasLayer.new()
	layer.layer = 10
	_label = Label.new()
	_label.position = Vector2(12, 12)
	_label.add_theme_font_size_override(&"font_size", 16)
	_label.add_theme_color_override(&"font_outline_color", Color.BLACK)
	_label.add_theme_constant_override(&"outline_size", 4)
	layer.add_child(_label)
	add_child(layer)

func _hud(text: String) -> void:
	if _label:
		_label.text = text

func _hud_progress() -> void:
	var phase: String = {SETTLE: "settling on the pad", FLY: "flying", LANDED: "landed, judging"}.get(_state, "")
	var parts := []
	for o in ["success", "target missed", "unsafe landing", "vehicle lost", "no lift-off"]:
		if _counts.has(o):
			parts.append("%s %d" % [o, _counts[o]])
	var title := "Test campaign %s - run %d" % [campaign_name, _run]
	if not _cases.is_empty():
		title = "Test suite %s - %s (%d left, %d failed)" % [suite, _d.get("name", ""), _queue.size(), _failures.size()]
	_hud("%s (%d done, %d left)\n%s %.0f s\n%s" % [title, _done.size(), _queue.size(), phase, _t, "  ".join(parts)])
