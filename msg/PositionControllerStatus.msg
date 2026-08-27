uint64 timestamp		# time since system start (microseconds)

float32 nav_roll		# Roll setpoint [rad]
float32 nav_pitch		# Pitch setpoint [rad]
float32 nav_bearing 		# Bearing angle[rad]
float32 target_bearing		# Bearing angle from aircraft to current target [rad]
float32 xtrack_error		# Signed track error [m]
float32 wp_dist			# Distance to active (next) waypoint [m]
float32 acceptance_radius	# Current horizontal acceptance radius [m]
uint8 type			# Current (applied) position setpoint type (see PositionSetpoint.msg)

bool launch_climbout_active	# true while a custom launch controller (e.g. RATO) is still actively
				# driving the takeoff climb-out and has not yet handed over to normal
				# flight control. While true, Navigator withholds automatic
				# takeoff-altitude-reached detection so the vehicle isn't pulled out of
				# AUTO_TAKEOFF mid-handover purely because ballistic altitude crossed the
				# clearance altitude before the launch controller was ready. Always false
				# outside of a custom-launch-controlled takeoff.
