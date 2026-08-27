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
 * @file RatoLaunch.hpp
 * Deterministic state machine for RATO (rocket-assisted takeoff) launch of fixed-wing
 * vehicles. Replaces the removed catapult/hand-launch detector. This is a pure helper:
 * it produces requested attitude/throttle/integrator outputs and status, and never
 * publishes uORB, drives actuators, or bypasses Commander/failsafe authority.
 */

#ifndef RATO_LAUNCH_HPP_
#define RATO_LAUNCH_HPP_

#include <stdint.h>
#include <math.h>

#include <drivers/drv_hrt.h>
#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module_params.h>
#include <uORB/topics/rato_launch_status.h>

namespace rato_launch
{

// Maximum accepted control time step; larger/invalid steps are clamped for determinism [s].
static constexpr float kMaxDtSeconds = 0.1f;

enum class State : uint8_t {
	INIT               = 0,
	ENGINE_SPOOLUP     = 1,
	ENGINE_HOLD_THRUST = 2,
	PRE_LAUNCH_CHECK   = 3,
	RATO_AWAIT_LAUNCH  = 4,
	RATO_LAUNCHED      = 5,
	STABILIZE          = 6,
	CLIMB              = 7,
	FLYING             = 8,
	LAUNCH_ABORT       = 9,
	SAFE_STATE         = 10,
};

// Tunable parameters snapshot. Angles/rates are stored in SI (rad, rad/s).
struct Parameters {
	float launch_thr{0.9f};
	float rpm_thr{0.f};
	float spool_timeout_s{5.f};
	float hold_time_s{2.f};
	float auth_timeout_s{30.f};
	float ignition_timeout_s{10.f};
	float launch_accel_thld{30.f};
	float launch_accel_time_s{0.05f};
	float blend_time_s{1.f};
	float integrator_time_s{0.3f};
	float accel_filter_tc_s{0.2f};
	float burnout_accel_thld{5.f};
	float burnout_accel_hyst{3.f};
	float burnout_min_time_s{0.5f};
	float burnout_hold_time_s{0.2f};
	float burnout_max_time_s{3.f};
	float diverge_angle_rad{math::radians(60.f)};
	float diverge_hold_time_s{0.2f};
	float stabilize_min_time_s{0.5f};
	float stabilize_hold_time_s{0.3f};
	float roll_error_rad{math::radians(8.f)};
	float pitch_error_rad{math::radians(8.f)};
	float roll_rate_rad_s{math::radians(30.f)};
	float pitch_rate_rad_s{math::radians(30.f)};
	float nav_hold_time_s{0.5f};
	float nav_eph_max{5.f};
	float nav_evh_max{1.f};
};

// Inputs assembled by the owner (FixedwingPositionControl) once per takeoff update.
struct Input {
	hrt_abstime now{0};
	float dt_s{0.f};

	bool enabled{false};             // RATO launch path enabled (existing FW_LAUN_DETCN_ON)
	bool armed{false};
	bool landed{true};
	bool auto_takeoff_active{false};
	bool health_valid{false};

	// Decoded, freshness-checked operator command edges (owner enforces sequence/freshness).
	bool go_command{false};
	bool safe_command{false};
	bool abort_command{false};
	bool separation_confirmed{false};
	bool booster_retained{false};

	// Decoded engine telemetry (project-specific adapter fills these).
	bool engine_status_valid{false};
	bool engine_ready{false};
	bool engine_stable{false};
	float engine_rpm{NAN};

	// Estimator-derived signals.
	float body_accel_x{NAN};
	bool body_accel_valid{false};
	matrix::Quatf attitude{};
	bool attitude_valid{false};
	float roll_rate{NAN};
	float pitch_rate{NAN};
	bool rates_valid{false};

	// Navigation-readiness signals from vehicle_local_position (STABILIZE->CLIMB handover).
	bool nav_xy_valid{false};
	bool nav_v_xy_valid{false};
	bool nav_dead_reckoning{false};
	float nav_eph{NAN};
	float nav_evh{NAN};

	// Boost attitude target (owner computes, clamps pitch to >= FW_TKO_PITCH_MIN) [rad].
	float boost_target_roll_rad{0.f};
	float boost_target_pitch_rad{math::radians(15.f)};

	// Existing PX4 takeoff completion (owner sets from clearance-altitude logic).
	bool takeoff_completed{false};
};

// Reference/flags requested by the helper. The owner decides how to apply them.
struct Output {
	State state{State::INIT};

	bool attitude_override{false};
	matrix::Quatf attitude_setpoint{};

	bool throttle_override{false};
	float throttle_setpoint{0.f};

	bool reset_integral{true};
	bool use_normal_takeoff_control{false};

	bool launch_detected{false};
	bool burnout_detected{false};
	bool burnout_event{false};       // one-update pulse on the direct 5->6 transition
	bool burnout_timeout{false};
	bool ground_abort_latched{false};
};

class __EXPORT RatoLaunch : public ModuleParams
{
public:
	explicit RatoLaunch(ModuleParams *parent);
	~RatoLaunch() = default;

	RatoLaunch(const RatoLaunch &) = delete;
	RatoLaunch &operator=(const RatoLaunch &) = delete;

	// Advance the state machine one step and return the requested references/flags.
	Output update(const Input &input);

	// Clear all latches, timers and references to the documented initial values.
	void reset(hrt_abstime now);

	State state() const { return _state; }

	// Inject a deterministic parameter set (used by unit tests, bypassing the param system).
	void setParameters(const Parameters &p) { _p = p; }
	const Parameters &parameters() const { return _p; }

	// True if the configured parameter relationships are internally consistent.
	bool parametersValid() const;

	// Fill the detailed supervisory status message from internal truth.
	void fillStatus(rato_launch_status_s &status) const;

	// Snapshot the FW_LAUN_* parameters into the internal struct.
	void updateParams() override;

private:
	void transitionTo(State next, const Input &input);
	void runState(const Input &input);
	void enterStabilizeFromBurnout(const Input &input, bool timeout_fallback);
	void updateAccelFilter(const Input &input);
	bool engineReady(const Input &input) const;
	bool engineStable(const Input &input) const;
	bool navReady(const Input &input) const;
	matrix::Quatf boostAttitudeSetpoint() const;
	void computeOutputs(const Input &input, Output &output) const;

	float stateElapsedSeconds(const Input &input) const;

	State _state{State::INIT};
	State _previous_state{State::INIT};

	hrt_abstime _now{0};
	hrt_abstime _state_entry_time{0};
	hrt_abstime _go_time{0};
	hrt_abstime _launch_time{0};
	hrt_abstime _burnout_time{0};

	// Debounce / hold accumulators [s].
	float _engine_hold_s{0.f};
	float _launch_hold_s{0.f};
	float _boost_elapsed_s{0.f};
	float _burnout_hold_s{0.f};
	float _divergence_hold_s{0.f};
	float _stabilize_hold_s{0.f};
	float _nav_hold_s{0.f};

	// Burnout acceleration low-pass filter state.
	float _accel_x_filtered{0.f};
	bool _accel_filter_initialized{false};

	// Latches.
	bool _go_authorized{false};
	bool _launch_detected{false};
	bool _burnout_detected{false};
	bool _burnout_below_latched{false};
	bool _burnout_timeout{false};
	bool _burnout_event{false};
	bool _stabilize_captured{false};
	bool _nav_captured{false};
	bool _ground_abort_latched{false};

	uint8_t _abort_reason{rato_launch_status_s::ABORT_NONE};
	uint8_t _abort_source_state{0};
	uint8_t _separation_status{rato_launch_status_s::SEPARATION_UNKNOWN};
	uint8_t _burnout_source{rato_launch_status_s::BURNOUT_SOURCE_NONE};

	// Latched launch reference and boost target.
	matrix::Quatf _q_launch{};
	matrix::Quatf _q_boost_target{};
	float _yaw_launch{0.f};

	// Last valid attitude for output fallback.
	matrix::Quatf _q_last_valid{};

	// Status snapshot of the most recent inputs/derived values.
	float _accel_x_raw{0.f};
	float _engine_rpm{0.f};
	float _roll_error_rad{0.f};
	float _pitch_error_rad{0.f};
	float _roll_rate_rad_s{0.f};
	float _pitch_rate_rad_s{0.f};
	bool _engine_status_valid{false};
	bool _engine_ready{false};
	bool _enabled{false};

	Parameters _p{};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::FW_LAUN_THR>) _param_fw_laun_thr,
		(ParamFloat<px4::params::FW_LAUN_RPM_THR>) _param_fw_laun_rpm_thr,
		(ParamFloat<px4::params::FW_LAUN_SPOL_T>) _param_fw_laun_spol_t,
		(ParamFloat<px4::params::FW_LAUN_JHLD_T>) _param_fw_laun_jhld_t,
		(ParamFloat<px4::params::FW_LAUN_AUTH_T>) _param_fw_laun_auth_t,
		(ParamFloat<px4::params::FW_LAUN_IGN_T>) _param_fw_laun_ign_t,
		(ParamFloat<px4::params::FW_LAUN_RTO_A>) _param_fw_laun_rto_a,
		(ParamFloat<px4::params::FW_LAUN_RTO_AT>) _param_fw_laun_rto_at,
		(ParamFloat<px4::params::FW_LAUN_BLEND_T>) _param_fw_laun_blend_t,
		(ParamFloat<px4::params::FW_LAUN_INT_T>) _param_fw_laun_int_t,
		(ParamFloat<px4::params::FW_LAUN_AX_TC>) _param_fw_laun_ax_tc,
		(ParamFloat<px4::params::FW_LAUN_BOUT_A>) _param_fw_laun_bout_a,
		(ParamFloat<px4::params::FW_LAUN_BOUT_AH>) _param_fw_laun_bout_ah,
		(ParamFloat<px4::params::FW_LAUN_BMIN_T>) _param_fw_laun_bmin_t,
		(ParamFloat<px4::params::FW_LAUN_BHLD_T>) _param_fw_laun_bhld_t,
		(ParamFloat<px4::params::FW_LAUN_BMAX_T>) _param_fw_laun_bmax_t,
		(ParamFloat<px4::params::FW_LAUN_DIV_A>) _param_fw_laun_diverge_a,
		(ParamFloat<px4::params::FW_LAUN_DIV_T>) _param_fw_laun_diverge_t,
		(ParamFloat<px4::params::FW_LAUN_STAB_T>) _param_fw_laun_stab_t,
		(ParamFloat<px4::params::FW_LAUN_STAB_H>) _param_fw_laun_stab_h,
		(ParamFloat<px4::params::FW_LAUN_ROLL_E>) _param_fw_laun_roll_e,
		(ParamFloat<px4::params::FW_LAUN_PITCH_E>) _param_fw_laun_pitch_e,
		(ParamFloat<px4::params::FW_LAUN_P_RATE>) _param_fw_laun_p_rate,
		(ParamFloat<px4::params::FW_LAUN_Q_RATE>) _param_fw_laun_q_rate,
		(ParamFloat<px4::params::FW_LAUN_NAV_H>) _param_fw_laun_nav_h,
		(ParamFloat<px4::params::FW_LAUN_NAV_EPH>) _param_fw_laun_nav_eph,
		(ParamFloat<px4::params::FW_LAUN_NAV_EVH>) _param_fw_laun_nav_evh
	)
};

} // namespace rato_launch

#endif // RATO_LAUNCH_HPP_
