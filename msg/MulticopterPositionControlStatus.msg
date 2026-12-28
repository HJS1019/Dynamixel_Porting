uint64 timestamp

uint8 nav_state
bool auto_takeoff
bool auto_land
bool mode_changed
bool trajectory_fresh
bool takeoff_intent

uint8 takeoff_state
float32 raw_takeoff_ramp
float32 velocity_limit_up

float32 active_position_z
float32 active_velocity_z
float32 velocity_setpoint_z
float32 acceleration_setpoint_z
float32 force_setpoint_z

bool landed
bool ground_contact
bool attitude_valid
bool controller_update_success
bool failsafe_update_success

# Palletrone RC reference diagnostics. Positions/velocities are local NED.
uint8 RC_DISABLED = 0
uint8 RC_MOVE = 1
uint8 RC_BRAKE = 2
uint8 RC_HOLD = 3
bool manual_position_mode
bool manual_reference_enabled
bool rc_input_valid
uint64 rc_timestamp_sample
uint8 rc_xy_phase
uint8 rc_z_phase
float32 rc_origin_z
float32[3] active_position
float32[3] active_velocity_ff
