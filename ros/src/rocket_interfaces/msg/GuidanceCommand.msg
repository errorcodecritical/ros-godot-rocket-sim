# Thrust-vector command from rocket_guidance to rocket_control (the guidance/control
# split used by powered-descent guidance: guidance decides *what* acceleration the
# engines must deliver, control decides how to point and throttle them).

std_msgs/Header header        # frame_id: map (ENU at the pad)

uint8 MODE_COAST = 0          # engines off; RCS holds `attitude`
uint8 MODE_THRUST = 1         # engines in engine_mask lit; deliver specific_force
uint8 MODE_DRIFT = 2          # engines off; attitude free, RCS only damps body rates above a limit
                              # (saves gas where the airflow keeps the vehicle stable)

uint8 mode
# Bit i lights ActuatorCommand.engine_throttle[i] (1 = centre engine only).
uint8 engine_mask

# Desired acceleration from thrust (specific force, gravity excluded) in map ENU [m/s^2].
# Its direction is the thrust axis the vehicle must point along, its magnitude sets the
# throttle. A rocket cannot throttle below minimum: control reports saturation instead.
geometry_msgs/Vector3 specific_force

# Desired base_link orientation in map. COAST: full attitude target. THRUST: only its
# heading (body x) is used to set roll; the thrust axis comes from specific_force.
geometry_msgs/Quaternion attitude

# Largest angle of the thrust axis from vertical [rad]; 0 = controller default.
float32 max_tilt_rad

# true: legs deployed, false: stowed. They follow it both ways at the hinge rate limit (~5 s end
# to end); the vehicle starts deployed (standing on them).
bool legs_deploy
