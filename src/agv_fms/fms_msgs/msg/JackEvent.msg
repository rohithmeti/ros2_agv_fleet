# Fleet adapter -> pallet registry: the jack of a robot finished lifting or lowering (on a delivery).
uint8 LIFTED=0
uint8 LOWERED=1
builtin_interfaces/Time stamp
string robot
string task_id
int32 tag            # the tag the robot stands on
uint8 event
int32[] seen_tags     # pallet leg tag ids (>= 401) this robot's front camera saw in the last 20 s: the pallet's identity
