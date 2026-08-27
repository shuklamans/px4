/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file RatoLaunch.cpp
 */

#include "RatoLaunch.hpp"

using matrix::Quatf;
using matrix::Eulerf;
using matrix::Dcmf;

namespace rato_launch
{

namespace
{

bool isFiniteQuat(const Quatf &q)
{
	return PX4_ISFINITE(q(0)) && PX4_ISFINITE(q(1)) && PX4_ISFINITE(q(2)) && PX4_ISFINITE(q(3))
	       && ((fabsf(q(0)) + fabsf(q(1)) + fabsf(q(2)) + fabsf(q(3))) > FLT_EPSILON);
}

// Total rotation angle between two unit quaternions. Singularity-free (no Euler decomposition
// involved; only degenerate, harmlessly, right at angle == 0), so this is safe to use for gross
// attitude-divergence detection regardless of how far off actual attitude has drifted.
float angleBetween(const Quatf &q0, const Quatf &q1)
{
	const float d = fabsf(q0(0) * q1(0) + q0(1) * q1(1) + q0(2) * q1(2) + q0(3) * q1(3));
	return 2.f * acosf(math::constrain(d, 0.f, 1.f));
}

// Guard band, measured from the +/-90 deg pole, within which the roll-error extraction below
// is no longer trusted.
static constexpr float kGimbalLockGuardRad = 0.0872664626f; // 5 deg

// Body-frame roll/pitch error of q_error (rotation from the boost target attitude to the
// actual attitude), robust near the STABILIZE state's pitch-of-error singularity.
//
// pitch_error = asin(-R(2,0)) is smooth and bounded for every input in [-1, 1], so the pitch
// error itself never chatters even as it approaches +/-90 deg. Roll error, atan2(R(2,1),
// R(2,2)), shares the classic 3-2-1 Euler gimbal-lock singularity with yaw exactly where
// pitch_error -> +/-90 deg: R(2,1) and R(2,2) collapse toward zero together, so their ratio
// becomes noise-dominated and can swing wildly (e.g. near +/-180 deg) between updates for a
// negligible change in actual attitude. A stabilization target that far off is already failing
// the (much tighter, default 8 deg) pitch capture threshold on its own, so when the pole is
// close, freeze the previous roll-error reading rather than feeding a numerically arbitrary
// value into either the capture check or the logged rato_launch_status telemetry.
void updateStabilizeError(const Quatf &q_error, float &roll_error_rad, float &pitch_error_rad)
{
	const Dcmf R_error(q_error);

	pitch_error_rad = asinf(math::constrain(-R_error(2, 0), -1.f, 1.f));

	if (fabsf(pitch_error_rad) < (M_PI_2_F - kGimbalLockGuardRad)) {
		roll_error_rad = atan2f(R_error(2, 1), R_error(2, 2));
	}
}

// Shortest-path spherical interpolation between two unit quaternions.
Quatf slerpShortest(const Quatf &q0, const Quatf &q1, float t)
{
	float d = q0(0) * q1(0) + q0(1) * q1(1) + q0(2) * q1(2) + q0(3) * q1(3);
	const float sign = (d < 0.f) ? -1.f : 1.f;
	d *= sign;

	float s0;
	float s1;

	if (d > 0.9995f) {
		// Nearly parallel: fall back to normalized linear interpolation.
		s0 = 1.f - t;
		s1 = t;

	} else {
		d = math::constrain(d, -1.f, 1.f);
		const float theta0 = acosf(d);
		const float theta = theta0 * t;
		const float sin_theta0 = sinf(theta0);
		s1 = sinf(theta) / sin_theta0;
		s0 = cosf(theta) - d * s1;
	}

	s1 *= sign;

	Quatf r(s0 * q0(0) + s1 * q1(0),
		s0 * q0(1) + s1 * q1(1),
		s0 * q0(2) + s1 * q1(2),
		s0 * q0(3) + s1 * q1(3));
	r.normalize();
	return r;
}

} // namespace

RatoLaunch::RatoLaunch(ModuleParams *parent) : ModuleParams(parent)
{
	updateParams();
	reset(0);
}

void RatoLaunch::updateParams()
{
	ModuleParams::updateParams();

	_p.launch_thr          = _param_fw_laun_thr.get();
	_p.rpm_thr             = _param_fw_laun_rpm_thr.get();
	_p.spool_timeout_s     = _param_fw_laun_spol_t.get();
	_p.hold_time_s         = _param_fw_laun_jhld_t.get();
	_p.auth_timeout_s      = _param_fw_laun_auth_t.get();
	_p.ignition_timeout_s  = _param_fw_laun_ign_t.get();
	_p.launch_accel_thld   = _param_fw_laun_rto_a.get();
	_p.launch_accel_time_s = _param_fw_laun_rto_at.get();
	_p.blend_time_s        = _param_fw_laun_blend_t.get();
	_p.integrator_time_s   = _param_fw_laun_int_t.get();
	_p.accel_filter_tc_s   = _param_fw_laun_ax_tc.get();
	_p.burnout_accel_thld  = _param_fw_laun_bout_a.get();
	_p.burnout_accel_hyst  = _param_fw_laun_bout_ah.get();
	_p.burnout_min_time_s  = _param_fw_laun_bmin_t.get();
	_p.burnout_hold_time_s = _param_fw_laun_bhld_t.get();
	_p.burnout_max_time_s  = _param_fw_laun_bmax_t.get();
	_p.diverge_angle_rad   = math::radians(_param_fw_laun_diverge_a.get());
	_p.diverge_hold_time_s = _param_fw_laun_diverge_t.get();
	_p.stabilize_min_time_s  = _param_fw_laun_stab_t.get();
	_p.stabilize_hold_time_s = _param_fw_laun_stab_h.get();
	_p.roll_error_rad      = math::radians(_param_fw_laun_roll_e.get());
	_p.pitch_error_rad     = math::radians(_param_fw_laun_pitch_e.get());
	_p.roll_rate_rad_s     = math::radians(_param_fw_laun_p_rate.get());
	_p.pitch_rate_rad_s    = math::radians(_param_fw_laun_q_rate.get());
	_p.nav_hold_time_s     = _param_fw_laun_nav_h.get();
	_p.nav_eph_max         = _param_fw_laun_nav_eph.get();
	_p.nav_evh_max         = _param_fw_laun_nav_evh.get();
}

void RatoLaunch::reset(hrt_abstime now)
{
	_state = State::INIT;
	_previous_state = State::INIT;

	_now = now;
	_state_entry_time = now;
	_go_time = 0;
	_launch_time = 0;
	_burnout_time = 0;

	_engine_hold_s = 0.f;
	_launch_hold_s = 0.f;
	_boost_elapsed_s = 0.f;
	_burnout_hold_s = 0.f;
	_divergence_hold_s = 0.f;
	_stabilize_hold_s = 0.f;
	_nav_hold_s = 0.f;

	_accel_x_filtered = 0.f;
	_accel_filter_initialized = false;

	_go_authorized = false;
	_launch_detected = false;
	_burnout_detected = false;
	_burnout_below_latched = false;
	_burnout_timeout = false;
	_burnout_event = false;
	_stabilize_captured = false;
	_nav_captured = false;
	_ground_abort_latched = false;

	_abort_reason = rato_launch_status_s::ABORT_NONE;
	_abort_source_state = 0;
	_separation_status = rato_launch_status_s::SEPARATION_UNKNOWN;
	_burnout_source = rato_launch_status_s::BURNOUT_SOURCE_NONE;

	_q_launch = Quatf();
	_q_boost_target = Quatf();
	_yaw_launch = 0.f;
	_q_last_valid = Quatf();

	_accel_x_raw = 0.f;
	_engine_rpm = 0.f;
	_roll_error_rad = 0.f;
	_pitch_error_rad = 0.f;
	_roll_rate_rad_s = 0.f;
	_pitch_rate_rad_s = 0.f;
	_engine_status_valid = false;
	_engine_ready = false;
}

bool RatoLaunch::parametersValid() const
{
	return _p.burnout_max_time_s > _p.burnout_min_time_s
	       && _p.burnout_hold_time_s > 0.f
	       && _p.burnout_min_time_s >= 0.f
	       && _p.burnout_accel_hyst >= 0.f
	       && _p.accel_filter_tc_s >= 0.f
	       && _p.launch_accel_time_s >= 0.f
	       && _p.diverge_angle_rad > 0.f
	       && _p.diverge_hold_time_s >= 0.f
	       && _p.stabilize_hold_time_s > 0.f
	       && _p.nav_hold_time_s >= 0.f
	       && _p.nav_eph_max > 0.f
	       && _p.nav_evh_max > 0.f
	       && _p.launch_thr >= 0.f && _p.launch_thr <= 1.f;
}

float RatoLaunch::stateElapsedSeconds(const Input &input) const
{
	if (input.now <= _state_entry_time) {
		return 0.f;
	}

	return static_cast<float>(input.now - _state_entry_time) * 1e-6f;
}

bool RatoLaunch::engineReady(const Input &input) const
{
	if (_p.rpm_thr <= 0.f) {
		// RPM gate explicitly bypassed.
		return true;
	}

	return input.engine_status_valid && PX4_ISFINITE(input.engine_rpm) && (input.engine_rpm >= _p.rpm_thr);
}

bool RatoLaunch::engineStable(const Input &input) const
{
	if (!engineReady(input)) {
		return false;
	}

	// If telemetry is present, require the stable flag; otherwise accept the bypass.
	return input.engine_status_valid ? input.engine_stable : true;
}

bool RatoLaunch::navReady(const Input &input) const
{
	return input.nav_xy_valid
	       && input.nav_v_xy_valid
	       && !input.nav_dead_reckoning
	       && PX4_ISFINITE(input.nav_eph) && (input.nav_eph <= _p.nav_eph_max)
	       && PX4_ISFINITE(input.nav_evh) && (input.nav_evh <= _p.nav_evh_max);
}

matrix::Quatf RatoLaunch::boostAttitudeSetpoint() const
{
	return _q_boost_target;
}

void RatoLaunch::updateAccelFilter(const Input &input)
{
	const float ax = input.body_accel_x;

	if (!PX4_ISFINITE(ax)) {
		// Hold the last valid filtered value; do not substitute zero (would fake burnout).
		return;
	}

	if (!_accel_filter_initialized) {
		_accel_x_filtered = ax;
		_accel_filter_initialized = true;

	} else if (_p.accel_filter_tc_s <= FLT_EPSILON) {
		_accel_x_filtered = ax;

	} else {
		const float beta = input.dt_s / (_p.accel_filter_tc_s + input.dt_s);
		_accel_x_filtered += beta * (ax - _accel_x_filtered);
	}
}

void RatoLaunch::transitionTo(State next, const Input &input)
{
	if (next == _state) {
		return;
	}

	_previous_state = _state;
	_state = next;
	_state_entry_time = input.now;

	// Per-state entry actions.
	switch (next) {
	case State::ENGINE_HOLD_THRUST:
		_engine_hold_s = 0.f;
		break;

	case State::RATO_AWAIT_LAUNCH:
		_launch_hold_s = 0.f;
		break;

	case State::RATO_LAUNCHED:
		if (input.attitude_valid && isFiniteQuat(input.attitude)) {
			_q_launch = input.attitude;
			_q_launch.normalize();

		} else {
			_q_launch = isFiniteQuat(_q_last_valid) ? _q_last_valid : Quatf();
		}

		_yaw_launch = Eulerf(_q_launch).psi();
		_q_boost_target = Quatf(Eulerf(input.boost_target_roll_rad, input.boost_target_pitch_rad, _yaw_launch));
		_q_boost_target.normalize();

		_launch_time = input.now;
		_launch_detected = true;
		_boost_elapsed_s = 0.f;
		_burnout_hold_s = 0.f;
		_divergence_hold_s = 0.f;
		_burnout_below_latched = false;
		_accel_filter_initialized = false;
		updateAccelFilter(input);
		break;

	case State::STABILIZE:
		// When entered outside the burnout transition, ensure capture timers start clean.
		_stabilize_hold_s = 0.f;
		_nav_hold_s = 0.f;
		_nav_captured = false;
		break;

	case State::LAUNCH_ABORT:
		_ground_abort_latched = true;
		_abort_source_state = static_cast<uint8_t>(_previous_state);
		break;

	default:
		break;
	}
}

void RatoLaunch::enterStabilizeFromBurnout(const Input &input, bool timeout_fallback)
{
	_burnout_detected = true;
	_burnout_timeout = timeout_fallback;
	_burnout_time = input.now;
	_burnout_source = timeout_fallback ? rato_launch_status_s::BURNOUT_SOURCE_MAX_TIME_FALLBACK
			  : rato_launch_status_s::BURNOUT_SOURCE_NOMINAL;
	_burnout_event = true;

	if (_separation_status == rato_launch_status_s::SEPARATION_UNKNOWN && input.separation_confirmed) {
		_separation_status = rato_launch_status_s::SEPARATION_CONFIRMED;
	}

	_stabilize_hold_s = 0.f;
	_nav_hold_s = 0.f;
	_nav_captured = false;

	transitionTo(State::STABILIZE, input);
}

void RatoLaunch::runState(const Input &input)
{
	const float elapsed = stateElapsedSeconds(input);

	// Informational separation updates are accepted in any active state.
	if (input.separation_confirmed && _separation_status == rato_launch_status_s::SEPARATION_UNKNOWN) {
		_separation_status = rato_launch_status_s::SEPARATION_CONFIRMED;
	}

	if (input.booster_retained) {
		_separation_status = rato_launch_status_s::SEPARATION_RETAINED;
	}

	switch (_state) {
	case State::INIT: {
			const bool activation_ready = input.armed && input.landed && input.auto_takeoff_active;

			if (!activation_ready || !parametersValid()) {
				if (!parametersValid()) {
					_abort_reason = rato_launch_status_s::ABORT_PARAM_INVALID;
				}

				break;
			}

			if (!input.health_valid) {
				break;
			}

			_abort_reason = rato_launch_status_s::ABORT_NONE;
			transitionTo(State::ENGINE_SPOOLUP, input);
			break;
		}

	case State::ENGINE_SPOOLUP: {
			if (input.abort_command) {
				_abort_reason = rato_launch_status_s::ABORT_OPERATOR_ABORT;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (!input.health_valid) {
				_abort_reason = rato_launch_status_s::ABORT_HEALTH_INVALID;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (engineReady(input)) {
				transitionTo(State::ENGINE_HOLD_THRUST, input);
				break;
			}

			if (elapsed >= _p.spool_timeout_s) {
				_abort_reason = rato_launch_status_s::ABORT_ENGINE_SPOOL_TIMEOUT;
				transitionTo(State::LAUNCH_ABORT, input);
			}

			break;
		}

	case State::ENGINE_HOLD_THRUST: {
			if (input.abort_command) {
				_abort_reason = rato_launch_status_s::ABORT_OPERATOR_ABORT;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (!input.health_valid) {
				_abort_reason = rato_launch_status_s::ABORT_HEALTH_INVALID;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (engineStable(input)) {
				_engine_hold_s += input.dt_s;

			} else {
				_engine_hold_s = 0.f;

				if (elapsed >= _p.spool_timeout_s) {
					_abort_reason = rato_launch_status_s::ABORT_ENGINE_UNSTABLE;
					transitionTo(State::LAUNCH_ABORT, input);
					break;
				}
			}

			if (_engine_hold_s >= _p.hold_time_s) {
				transitionTo(State::PRE_LAUNCH_CHECK, input);
			}

			break;
		}

	case State::PRE_LAUNCH_CHECK: {
			if (input.abort_command) {
				_abort_reason = rato_launch_status_s::ABORT_OPERATOR_ABORT;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (!input.health_valid) {
				_abort_reason = rato_launch_status_s::ABORT_HEALTH_INVALID;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (input.safe_command || (elapsed >= _p.auth_timeout_s)) {
				_abort_reason = rato_launch_status_s::ABORT_GO_TIMEOUT;
				transitionTo(State::SAFE_STATE, input);
				break;
			}

			if (input.go_command) {
				_go_authorized = true;
				_go_time = input.now;
				_abort_reason = rato_launch_status_s::ABORT_NONE;
				transitionTo(State::RATO_AWAIT_LAUNCH, input);
				break;
			}

			if (PX4_ISFINITE(input.body_accel_x) && (input.body_accel_x > _p.launch_accel_thld)) {
				_launch_hold_s += input.dt_s;

			} else {
				_launch_hold_s = 0.f;
			}

			if (_launch_hold_s >= _p.launch_accel_time_s) {
				_abort_reason = rato_launch_status_s::ABORT_UNAUTHORIZED_LAUNCH;
				transitionTo(State::LAUNCH_ABORT, input);
			}

			break;
		}

	case State::RATO_AWAIT_LAUNCH: {
			if (input.abort_command) {
				_abort_reason = rato_launch_status_s::ABORT_OPERATOR_ABORT;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (!input.health_valid) {
				_abort_reason = rato_launch_status_s::ABORT_HEALTH_INVALID;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (elapsed >= _p.ignition_timeout_s) {
				_abort_reason = rato_launch_status_s::ABORT_NO_RATO_IGNITION;
				transitionTo(State::LAUNCH_ABORT, input);
				break;
			}

			if (PX4_ISFINITE(input.body_accel_x) && (input.body_accel_x > _p.launch_accel_thld)) {
				_launch_hold_s += input.dt_s;

			} else {
				_launch_hold_s = 0.f;
			}

			if (_launch_hold_s >= _p.launch_accel_time_s) {
				transitionTo(State::RATO_LAUNCHED, input);
			}

			break;
		}

	case State::RATO_LAUNCHED: {
			_boost_elapsed_s += input.dt_s;
			updateAccelFilter(input);

			// Gross attitude divergence from the commanded (post-blend) boost target -- e.g. an
			// unmodeled thrust moment, aerodynamic upset, or actuator failure driving the vehicle
			// far off an attitude it should be holding. angleBetween() has no Euler-decomposition
			// singularity, so this stays valid no matter how far attitude has actually diverged
			// (including through the core attitude controller's own gimbal-lock zone near +/-90 deg
			// pitch). Gated on blend completion: during the blend the commanded attitude is still
			// ramping from the launch attitude to the boost target, so comparing against the final
			// target too early would false-trigger on a perfectly normal launch.
			if (_boost_elapsed_s >= _p.blend_time_s) {
				if (input.attitude_valid && isFiniteQuat(input.attitude)
				    && (angleBetween(_q_boost_target, input.attitude) > _p.diverge_angle_rad)) {
					_divergence_hold_s += input.dt_s;

				} else {
					_divergence_hold_s = 0.f;
				}

				if (_divergence_hold_s >= _p.diverge_hold_time_s) {
					_abort_reason = rato_launch_status_s::ABORT_ATTITUDE_DIVERGENCE;
					transitionTo(State::LAUNCH_ABORT, input);
					break;
				}

			} else {
				_divergence_hold_s = 0.f;
			}

			const bool burnout_armed = _boost_elapsed_s >= _p.burnout_min_time_s;

			if (!input.body_accel_valid) {
				// Stale/invalid accel: reject nominal burnout evidence and reset the dwell and the
				// hysteresis latch. The boost timer keeps running so FW_LAUN_BMAX_T stays the
				// guaranteed exit.
				_burnout_below_latched = false;
				_burnout_hold_s = 0.f;

			} else {
				// Hysteresis: latch the below-threshold state when the filtered acceleration drops
				// under FW_LAUN_BOUT_A, and only clear it once it recovers above BOUT_A + BOUT_AH.
				// The debounce timer then runs uninterrupted through noise that straddles BOUT_A.
				if (_accel_filter_initialized && PX4_ISFINITE(_accel_x_filtered)) {
					if (_accel_x_filtered < _p.burnout_accel_thld) {
						_burnout_below_latched = true;

					} else if (_accel_x_filtered > (_p.burnout_accel_thld + _p.burnout_accel_hyst)) {
						_burnout_below_latched = false;
					}
				}

				if (burnout_armed && _burnout_below_latched) {
					_burnout_hold_s += input.dt_s;

				} else {
					_burnout_hold_s = 0.f;
				}
			}

			if (_burnout_hold_s >= _p.burnout_hold_time_s) {
				enterStabilizeFromBurnout(input, false);

			} else if (_boost_elapsed_s >= _p.burnout_max_time_s) {
				enterStabilizeFromBurnout(input, true);
			}

			break;
		}

	case State::STABILIZE: {
			bool inside = false;

			if (input.attitude_valid && isFiniteQuat(input.attitude) && input.rates_valid
			    && PX4_ISFINITE(input.roll_rate) && PX4_ISFINITE(input.pitch_rate)) {

				const Quatf q_error = _q_boost_target.inversed() * input.attitude;
				updateStabilizeError(q_error, _roll_error_rad, _pitch_error_rad);
				_roll_rate_rad_s = input.roll_rate;
				_pitch_rate_rad_s = input.pitch_rate;

				inside = (fabsf(_roll_error_rad) <= _p.roll_error_rad)
					 && (fabsf(_pitch_error_rad) <= _p.pitch_error_rad)
					 && (fabsf(input.roll_rate) <= _p.roll_rate_rad_s)
					 && (fabsf(input.pitch_rate) <= _p.pitch_rate_rad_s);
			}

			if ((elapsed >= _p.stabilize_min_time_s) && inside) {
				_stabilize_hold_s += input.dt_s;

			} else {
				_stabilize_hold_s = 0.f;
			}

			_stabilize_captured = _stabilize_hold_s >= _p.stabilize_hold_time_s;

			// Navigation-readiness gate (estimator ready for NPFG/TECS): horizontal position
			// and velocity valid, not dead-reckoning, eph/evh within limits, held for FW_LAUN_NAV_H.
			if (navReady(input)) {
				_nav_hold_s += input.dt_s;

			} else {
				_nav_hold_s = 0.f;
			}

			_nav_captured = _nav_hold_s >= _p.nav_hold_time_s;

			// Handover only when dynamically stabilized AND navigation is ready.
			if (_stabilize_captured && _nav_captured) {
				transitionTo(State::CLIMB, input);
			}

			break;
		}

	case State::CLIMB:
		if (input.takeoff_completed) {
			transitionTo(State::FLYING, input);
		}

		break;

	case State::FLYING:
		break;

	case State::LAUNCH_ABORT:
		if (input.safe_command || !engineReady(input)) {
			transitionTo(State::SAFE_STATE, input);
		}

		break;

	case State::SAFE_STATE:
		// Cleared by the disarm/re-arm reset handled in update().
		break;
	}
}

void RatoLaunch::computeOutputs(const Input &input, Output &output) const
{
	const Quatf q_hold = (input.attitude_valid && isFiniteQuat(input.attitude)) ? input.attitude
			     : (isFiniteQuat(_q_last_valid) ? _q_last_valid : Quatf());

	switch (_state) {
	case State::INIT:
		output.attitude_override = true;
		output.attitude_setpoint = q_hold;
		output.throttle_override = true;
		output.throttle_setpoint = 0.f;
		output.reset_integral = true;
		break;

	case State::ENGINE_SPOOLUP:
	case State::ENGINE_HOLD_THRUST:
	case State::PRE_LAUNCH_CHECK:
	case State::RATO_AWAIT_LAUNCH:
		output.attitude_override = true;
		output.attitude_setpoint = q_hold;
		output.throttle_override = true;
		output.throttle_setpoint = _p.launch_thr;
		output.reset_integral = true;
		break;

	case State::RATO_LAUNCHED: {
			const float alpha = (_p.blend_time_s <= FLT_EPSILON)
					    ? 1.f
					    : math::constrain(_boost_elapsed_s / _p.blend_time_s, 0.f, 1.f);
			output.attitude_override = true;
			output.attitude_setpoint = slerpShortest(_q_launch, _q_boost_target, alpha);
			output.throttle_override = true;
			output.throttle_setpoint = _p.launch_thr;
			output.reset_integral = _boost_elapsed_s < _p.integrator_time_s;
			break;
		}

	case State::STABILIZE:
		output.attitude_override = true;
		output.attitude_setpoint = _q_boost_target;
		output.throttle_override = true;
		output.throttle_setpoint = _p.launch_thr;
		output.reset_integral = false;
		break;

	case State::CLIMB:
	case State::FLYING:
		output.attitude_override = false;
		output.throttle_override = false;
		output.reset_integral = false;
		output.use_normal_takeoff_control = true;
		break;

	case State::LAUNCH_ABORT:
	case State::SAFE_STATE:
		output.attitude_override = true;
		output.attitude_setpoint = q_hold;
		output.throttle_override = true;
		output.throttle_setpoint = 0.f;
		output.reset_integral = true;
		break;
	}

	// Output bounding.
	if (!isFiniteQuat(output.attitude_setpoint)) {
		output.attitude_setpoint = q_hold;
	}

	output.attitude_setpoint.normalize();
	output.throttle_setpoint = math::constrain(output.throttle_setpoint, 0.f, 1.f);
}

Output RatoLaunch::update(const Input &input_in)
{
	Input input = input_in;

	// 1. Validate and bound dt.
	if (!PX4_ISFINITE(input.dt_s) || (input.dt_s < 0.f)) {
		input.dt_s = 0.f;

	} else if (input.dt_s > kMaxDtSeconds) {
		input.dt_s = kMaxDtSeconds;
	}

	_now = input.now;
	_burnout_event = false;
	_enabled = input.enabled;

	// Snapshot status inputs.
	_accel_x_raw = PX4_ISFINITE(input.body_accel_x) ? input.body_accel_x : 0.f;
	_engine_rpm = PX4_ISFINITE(input.engine_rpm) ? input.engine_rpm : 0.f;
	_engine_status_valid = input.engine_status_valid;
	_engine_ready = engineReady(input);

	if (input.attitude_valid && isFiniteQuat(input.attitude)) {
		_q_last_valid = input.attitude;
		_q_last_valid.normalize();
	}

	Output output{};

	// 2. Feature disabled or not armed: stay passive and request normal takeoff control.
	if (!input.enabled) {
		if (_state != State::INIT) {
			reset(input.now);
		}

		output.state = _state;
		output.use_normal_takeoff_control = true;
		output.reset_integral = false;
		return output;
	}

	if (!input.armed) {
		reset(input.now);
		output.state = _state;
		computeOutputs(input, output);
		output.launch_detected = _launch_detected;
		return output;
	}

	// 3-7. Run current-state logic (performs at most one transition, runs entry actions).
	runState(input);

	// 8-9. Compute and bound outputs from the resulting state.
	computeOutputs(input, output);

	output.state = _state;
	output.launch_detected = _launch_detected;
	output.burnout_detected = _burnout_detected;
	output.burnout_event = _burnout_event;
	output.burnout_timeout = _burnout_timeout;
	output.ground_abort_latched = _ground_abort_latched;

	return output;
}

void RatoLaunch::fillStatus(rato_launch_status_s &status) const
{
	status.timestamp = _now;
	status.state_entry_timestamp = _state_entry_time;
	status.go_timestamp = _go_time;
	status.launch_timestamp = _launch_time;
	status.burnout_timestamp = _burnout_time;

	status.state = static_cast<uint8_t>(_state);
	status.previous_state = static_cast<uint8_t>(_previous_state);
	status.abort_reason = _abort_reason;
	status.abort_source_state = _abort_source_state;
	status.separation_status = _separation_status;
	status.burnout_source = _burnout_source;

	status.enabled = _enabled;
	status.go_authorized = _go_authorized;
	status.launch_detected = _launch_detected;
	status.burnout_detected = _burnout_detected;
	status.burnout_event = _burnout_event;
	status.burnout_timeout = _burnout_timeout;
	status.stabilize_capture = _stabilize_captured;
	status.nav_capture = _nav_captured;
	status.engine_status_valid = _engine_status_valid;
	status.engine_ready = _engine_ready;
	status.ground_abort_latched = _ground_abort_latched;

	status.state_elapsed_s = (_now > _state_entry_time) ? static_cast<float>(_now - _state_entry_time) * 1e-6f : 0.f;
	status.accel_x_m_s2 = _accel_x_raw;
	status.accel_x_filtered_m_s2 = _accel_x_filtered;
	status.launch_hold_s = _launch_hold_s;
	status.boost_elapsed_s = _boost_elapsed_s;
	status.burnout_hold_s = _burnout_hold_s;
	status.divergence_hold_s = _divergence_hold_s;
	status.stabilize_hold_s = _stabilize_hold_s;
	status.nav_hold_s = _nav_hold_s;
	status.engine_rpm = _engine_rpm;
	status.roll_error_rad = _roll_error_rad;
	status.pitch_error_rad = _pitch_error_rad;
	status.roll_rate_rad_s = _roll_rate_rad_s;
	status.pitch_rate_rad_s = _pitch_rate_rad_s;
}

} // namespace rato_launch
