# Mission phase and progress, published by rocket_guidance.

std_msgs/Header header

uint8 PHASE_IDLE = 0          # on the pad, waiting for a FlyMission goal
uint8 PHASE_ASCENT = 1        # powered ascent towards the target's apogee
uint8 PHASE_COAST = 2         # engines off, coasting to apogee at the target
uint8 PHASE_FLIP = 3          # RCS flip to retrograde for boostback
uint8 PHASE_BOOSTBACK = 4     # burn to put the ballistic impact point on the pad
uint8 PHASE_DESCENT = 5       # engines off, grid fins steer the fall (legs deploy from the apex on)
uint8 PHASE_LANDING_BURN = 6  # single-engine hoverslam
uint8 PHASE_LANDED = 7
uint8 PHASE_ABORT = 8         # abort in progress; see detail

uint8 phase
float32 phase_time_s          # time since this phase began
float32 propellant_kg         # remaining propellant
float32 target_miss_m          # closest 3D approach to the target so far (NaN until ascent)
string detail                 # human-readable note, e.g. the abort reason
