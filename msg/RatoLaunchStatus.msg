# Detailed supervisory status of the RATO (rocket-assisted takeoff) launch state machine
# (fixed-wing only). This is diagnostic/logging detail; other modules that only need a
# coarse "has launch reached flying" signal use LaunchDetectionStatus instead.

uint64 timestamp # time since system start (microseconds)

uint64 state_entry_timestamp	# time the current state was entered
uint64 go_timestamp		# time the operator GO command was accepted, 0 if not yet
uint64 launch_timestamp	# time RATO launch acceleration was detected, 0 if not yet
uint64 burnout_timestamp	# time RATO burnout was declared, 0 if not yet

uint8 STATE_INIT               = 0
uint8 STATE_ENGINE_SPOOLUP     = 1
uint8 STATE_ENGINE_HOLD_THRUST = 2
uint8 STATE_PRE_LAUNCH_CHECK   = 3
uint8 STATE_RATO_AWAIT_LAUNCH  = 4
uint8 STATE_RATO_LAUNCHED      = 5
uint8 STATE_STABILIZE          = 6
uint8 STATE_CLIMB              = 7
uint8 STATE_FLYING             = 8
uint8 STATE_LAUNCH_ABORT       = 9
uint8 STATE_SAFE_STATE         = 10

uint8 ABORT_NONE                  = 0
uint8 ABORT_PARAM_INVALID         = 1
uint8 ABORT_HEALTH_INVALID        = 2
uint8 ABORT_ENGINE_SPOOL_TIMEOUT  = 3
uint8 ABORT_ENGINE_UNSTABLE       = 4
uint8 ABORT_OPERATOR_ABORT        = 5
uint8 ABORT_GO_TIMEOUT            = 6
uint8 ABORT_UNAUTHORIZED_LAUNCH   = 7
uint8 ABORT_NO_RATO_IGNITION      = 8
uint8 ABORT_ATTITUDE_DIVERGENCE   = 9

uint8 SEPARATION_UNKNOWN   = 0
uint8 SEPARATION_CONFIRMED = 1
uint8 SEPARATION_RETAINED  = 2

uint8 BURNOUT_SOURCE_NONE               = 0
uint8 BURNOUT_SOURCE_NOMINAL            = 1
uint8 BURNOUT_SOURCE_MAX_TIME_FALLBACK  = 2

uint8 state		# current State
uint8 previous_state	# State before the most recent transition
uint8 abort_reason	# ABORT_* reason for the most recent LAUNCH_ABORT/SAFE_STATE transition
uint8 abort_source_state	# State the machine was in when the abort was triggered
uint8 separation_status	# SEPARATION_*
uint8 burnout_source	# BURNOUT_SOURCE_*

bool enabled		# RATO launch path enabled (FW_LAUN_DETCN_ON)
bool go_authorized	# operator GO command has been accepted
bool launch_detected	# RATO launch acceleration has been detected
bool burnout_detected	# RATO burnout has been declared
bool burnout_event	# one-shot pulse on the update that declared burnout
bool burnout_timeout	# burnout was declared via the max-burn-time fallback, not nominal
bool stabilize_capture	# attitude/rate capture condition satisfied for FW_LAUN_STAB_H
bool nav_capture	# navigation-readiness condition satisfied for FW_LAUN_NAV_H
bool engine_status_valid	# engine telemetry is present
bool engine_ready	# engine RPM gate satisfied (or bypassed)
bool ground_abort_latched	# a ground-phase abort has been latched since the last reset

float32 state_elapsed_s		# time spent in the current state [s]
float32 accel_x_m_s2			# raw body forward acceleration [m/s^2]
float32 accel_x_filtered_m_s2		# filtered body forward acceleration [m/s^2]
float32 launch_hold_s			# consecutive time body accel exceeded the launch threshold [s]
float32 boost_elapsed_s		# time since RATO launch was detected [s]
float32 burnout_hold_s			# consecutive time filtered accel has been below the burnout threshold [s]
float32 divergence_hold_s		# consecutive post-blend time actual attitude has exceeded FW_LAUN_DIV_A [s]
float32 stabilize_hold_s		# consecutive time the stabilization capture condition has held [s]
float32 nav_hold_s			# consecutive time the navigation-readiness condition has held [s]
float32 engine_rpm			# reported engine RPM
float32 roll_error_rad			# roll error vs. the boost attitude target [rad]
float32 pitch_error_rad		# pitch error vs. the boost attitude target [rad]
float32 roll_rate_rad_s		# body roll rate [rad/s]
float32 pitch_rate_rad_s		# body pitch rate [rad/s]
