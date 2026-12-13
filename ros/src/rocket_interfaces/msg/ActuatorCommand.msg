# Actuator set-points for the rocket, published by rocket_control and applied by the
# Godot simulation (godot_bridge writes them to shared memory). The simulation models
# each actuator's dynamics (rate limits, ignition delay), so these are targets, not states;
# the achieved positions come back on /joint_states.
#
# Array order follows the URDF:
#   engines:   center, outer_px, outer_nx, outer_py, outer_ny
#   grid fins: px, py, nx, ny
#   RCS:       pitchyaw_px, pitchyaw_py, pitchyaw_nx, pitchyaw_ny,
#              roll_cw_a, roll_cw_b, roll_ccw_a, roll_ccw_b

std_msgs/Header header

uint8 ENGINE_COUNT = 5
uint8 GRID_FIN_COUNT = 4
uint8 RCS_COUNT = 8

# Engine throttle as a fraction of full thrust. 0 shuts the engine down; a running
# Merlin-class engine cannot go below min_throttle (about 0.4), so values in
# (0, min_throttle) are raised to min_throttle by the simulation.
float32[5] engine_throttle

# Centre-engine gimbal angles [rad] about the body x and y axes (URDF
# engine_center_gimbal_x_joint / _y_joint), limited to +-0.0873 at 0.5 rad/s.
float32 gimbal_x
float32 gimbal_y

# Grid-fin deflections [rad], limited to +-0.5236 at 1.0 rad/s.
float32[4] grid_fin

# RCS thruster duty in [0, 1] (pulse-width modulated by the simulation).
float32[8] rcs

# Landing legs: false = stowed, true = deploy (deployment cannot be reversed).
bool legs_deploy
