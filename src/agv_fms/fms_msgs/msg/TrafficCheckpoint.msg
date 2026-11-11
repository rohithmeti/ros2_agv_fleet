# Fleet adapter -> traffic manager: progress along the reserved path (index into its tags).
uint8 READY=0     # the robot is at this checkpoint and wants to go on
uint8 REACHED=1   # the robot has reached this checkpoint (everything before it is free again)
uint8 RELEASE=2   # the robot no longer wants to leave this checkpoint
string robot
uint64 reservation_id
uint32 checkpoint
uint8 event
