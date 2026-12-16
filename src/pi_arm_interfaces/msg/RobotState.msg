uint8 DISABLED=0
uint8 READY=1
uint8 RUNNING=2
uint8 FAULT=3
uint8 DISCONNECTED=4

builtin_interfaces/Time stamp
string controller_instance_id
uint8 state
string state_name
pi_arm_interfaces/HardwareState hardware
pi_arm_interfaces/TaskState task
# A latched deviation during this session's hold. The completed task stays immutable.
string hold_error
# Loaded by this controller. Empty name means the profile is unavailable.
string cable_model_name
bool j2_compensation_enabled
bool backlash_compensation_enabled
