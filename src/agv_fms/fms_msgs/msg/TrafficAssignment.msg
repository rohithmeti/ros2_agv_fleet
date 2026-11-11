# Traffic manager -> fleet adapters: how far each robot may drive along its reservation (checkpoints begin..end).
builtin_interfaces/Time stamp
string[] robots
uint64[] reservation_ids
uint32[] begin
uint32[] end
bool gridlock              # the moderator found robots waiting for each other in a cycle
