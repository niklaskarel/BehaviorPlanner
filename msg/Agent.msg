# A road user near the vehicle. Its size is simplified to a circle.

uint8 PERSON=0
uint8 VEHICLE=1
uint8 AIRCRAFT=2

uint8 type
geometry_msgs/Point position    # Centre of the circle in metres.
float64 radius                  # Metres.
float64 heading                 # Direction of travel in radians.
float64 speed                   # m/s.
