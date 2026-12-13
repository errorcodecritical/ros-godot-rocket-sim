# A mission the Godot test campaign (rocket/monte_carlo.gd) asks for, after it has reset the
# vehicle on the pad. rocket_sim_tools' campaign_operator turns it into a FlyMission goal,
# as an operator would; the state estimator re-initialises on a new request_id.

std_msgs/Header header

uint8 KIND_MISSION = 0    # FlyMission goal through campaign_operator
uint8 KIND_HOP = 1        # hop: rocket_guidance hop node (hop.launch.py campaign:=true) flies it itself

uint32 request_id         # changes for every new request (a random number per request)
uint32 run                # campaign run / test case index (logging)
uint8 kind
float64 target_east_m     # target in the map frame (ENU at the pad)
float64 target_north_m
float64 target_up_m       # mission: height of the vehicle origin (base_link) at the apex;
                          # hop: apex height of the foot pads above the pad
float32 tolerance_m
float32 wind_east_mps     # surface wind as the pad's anemometer reports it to the guidance
float32 wind_north_mps
float32 cancel_after_s    # cancel the goal this long after sending it; < 0: never
