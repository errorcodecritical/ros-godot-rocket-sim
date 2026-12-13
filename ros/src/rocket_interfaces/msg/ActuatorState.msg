# Achieved actuator state, as the vehicle's own telemetry reports it (engine
# controllers, valve drivers, tank level sensors). Published by godot_bridge from the
# simulation. Joint angles and rates (gimbal, grid fins, legs) are on /joint_states.
# Array order follows rocket_interfaces/ActuatorCommand.

std_msgs/Header header

uint8 ENGINE_OFF = 0
uint8 ENGINE_STARTING = 1     # igniting; thrust builds up to min_throttle
uint8 ENGINE_RUNNING = 2
uint8 ENGINE_SHUTDOWN = 3     # thrust tailing off

uint8[5] engine_state
float32[5] engine_throttle    # achieved throttle fraction (0 when not producing thrust)
float32[5] engine_thrust_n    # delivered thrust, after the ambient-pressure loss
uint8[5] engine_ignitions_left
float32[8] rcs_duty           # fraction of the last reporting interval each valve was open
bool legs_deployed            # every leg fully deployed

float32 lox_kg
float32 rp1_kg
float32 rcs_gas_kg

# Simulation seconds since the stamp of the ActuatorCommand being applied (inf: none yet).
float32 command_age_s
# True when that command is older than the simulation's timeout (0.25 s of sim time by
# default), or no command arrived for 2 s of wall time: engines and RCS are then
# commanded off and the aerodynamic surfaces hold their position.
bool command_timed_out
