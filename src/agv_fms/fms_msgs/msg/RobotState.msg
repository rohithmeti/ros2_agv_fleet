# Fleet adapter -> everyone, 1 Hz.
builtin_interfaces/Time stamp
string name
string mode            # IDLE, MOVING, WAITING, CHARGING, BLOCKED, LOST, LIFTING, LOWERING (jack)
float64 x
float64 y
float64 yaw
int32 tag              # nearest tag
int32 goal_tag         # current navigation goal (-1 none)
float64 battery_soc    # 0..1
string active_task
string[] queue         # task ids waiting, in execution order (automatic charge tasks included)
float64 jack_height       # [m] lift plate height (0 = down; robots without jack: 0)
