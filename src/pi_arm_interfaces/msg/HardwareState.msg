builtin_interfaces/Time stamp
bool connected
string driver_mode
string management_operation
string[] joint_names
float64[] positions
float64[] velocities
# Joint-level availability aggregated through the actuator dependency map.
# These arrays are indexed by joint_names and are not independent motor state.
bool[] enabled
bool[] errors
bool[] moving
bool[] fresh
int32[] error_codes
float64[] ages_sec
# Raw controller state indexed by motor_ids. Consumers must use motor_ids
# rather than assuming array indexes.
int32[] motor_ids
bool[] motor_enabled
bool[] motor_errors
bool[] motor_moving
bool[] motor_fresh
int32[] motor_error_codes
float64[] motor_ages_sec
# Pack-reference calibration and actuator-coordinate diagnostics.
bool calibrated
bool kinematics_valid
bool teaching_active
bool control_permitted
bool motion_stop_pending
bool motion_stop_failed
# Task whose trajectory sample was rejected by the hardware writer. Zero when clear.
uint64 rejected_motion_lease
string calibration_id
float64[] raw_protocol_positions_deg
float64[] raw_output_positions_rad
float64[] software_output_offsets_rad
float64[] model_output_positions_rad
string kinematics_error_code
int32 kinematics_error_axis
float64 kinematics_error_value
string kinematics_error_message
string diagnostic
# Dedicated direction-verification mode, independent of normal motion permission.
bool commissioning
string can_interface
bool motor_test_permitted
bool joint_test_permitted
bool axis_test_active
uint64 axis_test_id
string axis_test_status
# Torque commands follow motor_ids. Joint targets follow J1..J6.
bool torque_active
uint32 torque_session_id
uint32 torque_sequence
uint64 torque_cycles
string torque_status
bool joint_torque_active
float64[6] joint_torques_nm
int32[] torque_targets_raw
int32 torque_motor_id
int32 torque_target_iq_raw
bool torque_streaming
int32[] motor_iq_raw
float64[] motor_nm_per_amp
float64[] motor_rated_nm
float64[] motor_peak_nm
float64 motor_amps_per_count
# Loaded cable geometry in fixed physical order CAN1..5, CAN6 branch A, CAN6 branch B.
float64[7] cable_drum_radii_mm
bool swap_wrist_channels
float64[] protocol_angle_ratios
int32[] motor_directions
