# Status of the launch detection state machine (fixed-wing only)

uint64 timestamp # time since system start (microseconds)

uint8 STATE_IDLE 				= 0 # idle, launch detection not yet started
uint8 STATE_JET_SPOOL_UP 			= 1 # jet engine spooling up to RPM threshold
uint8 STATE_HOLD_FULL_THRUST 			= 2 # holding full thrust, waiting for RATO ignition
uint8 STATE_RATO_BOOST_ON_RAIL 		= 3 # RATO boosting while still on the launch rail
uint8 STATE_RATO_BOOST_FREE 			= 4 # RATO boosting in free flight (off rail)
uint8 STATE_RATO_BURNOUT 			= 5 # RATO burned out, stabilizing attitude
uint8 STATE_INITIAL_CLIMB 			= 6 # climbing to clearance altitude
uint8 STATE_FLYING 				= 7 # clearance altitude reached, normal flight
uint8 STATE_LAUNCH_ABORT 			= 8 # launch aborted

uint8 ABORT_NONE 				= 0 # no abort
uint8 ABORT_SENSOR_INVALID 			= 1 # sensor data invalid (e.g. update called with excessive dt)
uint8 ABORT_JET_SPOOL_TIMEOUT 			= 2 # jet engine failed to reach RPM threshold in time
uint8 ABORT_NO_RATO_IGNITION 			= 3 # RATO ignition not detected within hold timeout
uint8 ABORT_ATTITUDE_LIMIT 			= 4 # attitude limit exceeded during launch

uint8 launch_detection_state
