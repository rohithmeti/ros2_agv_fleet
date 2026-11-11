# Fleet adapter -> dispatcher: this robot's offer for one task.
string task_id
string robot
bool feasible                       # false: cannot do it (battery, no path...) - see reason
string reason
float64 prev_cost                   # cost of the robot's queue without the new task [s]
float64 new_cost                    # cost of the robot's queue with the new task inserted [s]
builtin_interfaces/Time finish_time # predicted end of the new task
float64 start_soc                   # battery now (0..1)
float64 finish_soc                  # predicted battery when the new task ends (0..1)
int32 start_tag                     # where the robot will be when it can start planning (now, or end of its current task)
uint32 queue_length                 # tasks already in its queue
