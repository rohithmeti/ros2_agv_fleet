# One pallet, as the pallet registry knows it.
string name
int32 tag            # tag it stands on; -1 while it is carried
string carried_by    # robot carrying it ('' = standing)
int32 home_tag       # where it stands when the simulation starts
int32 default_drop   # default place for "move to default" (-1 = none)
string pending_task  # a move task on its way ('' = none)
float64 x                  # [m] map position: its tag, or the carrying robot while carried
float64 y
int32[] leg_tags           # its two AprilTag ids (its identity)
string last_seen_by        # robot whose front camera last saw a leg tag of it ('' = never)
builtin_interfaces/Time last_seen
float64 seen_x             # [m] where that camera put the pallet (from the leg tag)
float64 seen_y
