# Fleet adapter -> traffic manager: the path this robot wants to drive (tag ids, in order). A new reservation_id
# replaces the robot's previous reservation. Empty tags = cancel (the robot no longer reserves anything).
string robot
uint64 reservation_id
int32[] tags
float64 radius 0.45        # [m] robot footprint radius used for conflicts between paths
