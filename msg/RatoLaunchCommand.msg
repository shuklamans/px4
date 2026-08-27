# Operator authorization/safety command for the RATO (rocket-assisted takeoff) launch state
# machine, published once per issued command (e.g. by the `rato_cmd` command-line tool).
# FixedwingPositionControl treats each new publication as a one-shot edge: it decodes exactly
# one rato_launch::Input command flag as true for the single control-loop update following
# receipt, then it self-clears (freshness/edge detection is via uORB subscription update()).

uint64 timestamp # time since system start (microseconds)

# rato_cmd is a short-lived CLI process: its uORB::Publication object is destroyed the instant
# main() returns. With the default queue length (1), that destructor auto-unadvertises the topic,
# so the command is lost before any subscriber's next poll (see how LedControl.msg/ActuatorTest.msg
# use the same ORB_QUEUE_LENGTH mechanism for the same reason: a short-lived systemcmd publisher).
uint8 ORB_QUEUE_LENGTH = 4

uint8 command
uint8 CMD_GO    = 0 # authorize the RATO launch state machine to proceed from PRE_LAUNCH_CHECK
uint8 CMD_SAFE  = 1 # command the state machine back to the safe/idle state
uint8 CMD_ABORT = 2 # command an immediate launch abort
