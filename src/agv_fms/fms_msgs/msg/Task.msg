# One job for the fleet. Places are AprilTag ids (nodes of the tag graph).
uint8 DELIVERY=0     # tags = [pickup, dropoff]: drive to pickup, (jack up,) wait, drive to dropoff, (jack down,) wait
uint8 PATROL=1       # tags = [a, b]: drive a -> b -> a ... `loops` times (ends at b)
uint8 CHARGE=2       # tags = []: drive to the robot's own charger and charge to the recharge level
uint8 GOTO=3         # tags = [goal]: drive there

string id            # empty: the dispatcher assigns task_<n>
uint8 type
int32[] tags
uint32 loops 1
float64 wait_s 5.0   # seconds at pickup and at dropoff
uint8 priority 0     # 0 normal, 1 high (high tasks are planned before normal ones)
string robot         # empty: auction among all robots; set: only this robot may take it
builtin_interfaces/Time earliest_start   # zero = now
