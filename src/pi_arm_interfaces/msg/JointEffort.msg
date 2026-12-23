# ROS time when sampled. Use the current session and a strictly increasing sequence.
builtin_interfaces/Time stamp
uint32 session_id
uint32 sequence
# J1..J6 in N m. Composite joints use the total angle.
float64[6] effort_nm
