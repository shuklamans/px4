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
 * @file rato_launch_params.c
 *
 * Parameters for the RATO (rocket-assisted takeoff) launch state machine.
 * The RATO launch path replaces the removed catapult/hand-launch detector and is
 * gated by the existing FW_LAUN_DETCN_ON parameter. All defaults below are provisional
 * and must be tuned from RATO thrust-time data before flight.
 */

/**
 * RATO launch throttle
 *
 * Normalized throttle commanded during the engine spool-up, hold, pre-launch, await,
 * boost and stabilization phases of the RATO sequence.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_THR, 0.9f);

/**
 * RATO engine ready RPM threshold
 *
 * Engine is considered ready when reported RPM is at or above this value. Set to 0 to
 * explicitly bypass the RPM gate (e.g. when no engine telemetry is available).
 *
 * @unit rpm
 * @min 0.0
 * @decimal 0
 * @increment 100
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_RPM_THR, 0.0f);

/**
 * RATO engine spool-up timeout
 *
 * Maximum time to wait for engine readiness in the spool-up state before aborting.
 *
 * @unit s
 * @min 0.1
 * @max 120.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_SPOL_T, 5.0f);

/**
 * RATO engine stable-hold duration
 *
 * Engine readiness must be continuously stable for this duration before progressing to
 * the pre-launch check.
 *
 * @unit s
 * @min 0.0
 * @max 60.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_JHLD_T, 2.0f);

/**
 * RATO GO authorization timeout
 *
 * Maximum time to wait for a fresh operator GO command in the pre-launch check before
 * returning to the safe state.
 *
 * @unit s
 * @min 0.0
 * @max 600.0
 * @decimal 1
 * @increment 1.0
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_AUTH_T, 30.0f);

/**
 * RATO ignition timeout
 *
 * Maximum time to wait for launch acceleration after GO before aborting.
 *
 * @unit s
 * @min 0.1
 * @max 600.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_IGN_T, 10.0f);

/**
 * RATO launch acceleration threshold
 *
 * Launch is detected when body forward acceleration is above this threshold for
 * FW_LAUN_RTO_AT seconds.
 *
 * @unit m/s^2
 * @min 0.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_RTO_A, 30.0f);

/**
 * RATO launch acceleration debounce time
 *
 * Body forward acceleration must exceed FW_LAUN_RTO_A continuously for this time to
 * declare launch.
 *
 * @unit s
 * @min 0.01
 * @max 5.0
 * @decimal 2
 * @increment 0.01
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_RTO_AT, 0.05f);

/**
 * RATO boost attitude blend time
 *
 * Duration over which the attitude setpoint blends from the latched launch attitude to
 * the boost target attitude.
 *
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BLEND_T, 1.0f);

/**
 * RATO integrator-reset window after launch
 *
 * After launch detection the attitude integrator is held reset for this time before
 * being released.
 *
 * @unit s
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_INT_T, 0.3f);

/**
 * RATO burnout acceleration filter time constant
 *
 * First-order low-pass time constant applied to body forward acceleration for burnout
 * detection. Set to 0 to bypass filtering.
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 3
 * @increment 0.01
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_AX_TC, 0.2f);

/**
 * RATO acceleration freshness timeout
 *
 * Maximum age of the body-forward acceleration sample (vehicle_acceleration.timestamp_sample
 * relative to now) for it to be considered valid. Older samples mark the launch health as
 * invalid, which aborts the pre-launch sequence (boost and later states do not consume health).
 * Set generously above the sensor period to tolerate normal jitter. Set to 0 to disable the gate.
 *
 * @unit ms
 * @min 0
 * @max 500
 * @decimal 0
 * @increment 5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_ACC_TMO, 50.0f);

/**
 * RATO burnout acceleration threshold
 *
 * Nominal burnout is declared when filtered body forward acceleration remains below this
 * value for FW_LAUN_BHLD_T seconds (after the minimum burn time). A latched below-state is
 * only cleared once acceleration recovers above FW_LAUN_BOUT_A + FW_LAUN_BOUT_AH (hysteresis).
 *
 * @unit m/s^2
 * @min 0.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BOUT_A, 5.0f);

/**
 * RATO burnout detection hysteresis band
 *
 * Upper-threshold offset above FW_LAUN_BOUT_A used for burnout detection hysteresis. Once
 * filtered acceleration drops below FW_LAUN_BOUT_A the below-threshold state latches, and it
 * is only cleared when acceleration rises above FW_LAUN_BOUT_A + this value. This prevents the
 * debounce timer from being reset by noise straddling a single threshold as thrust decays.
 * Set to 0 to disable hysteresis (single-threshold behaviour).
 *
 * @unit m/s^2
 * @min 0.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BOUT_AH, 3.0f);

/**
 * RATO minimum burn time
 *
 * Burnout detection is inhibited until this time has elapsed since launch.
 *
 * @unit s
 * @min 0.0
 * @max 20.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BMIN_T, 0.5f);

/**
 * RATO burnout debounce time
 *
 * Filtered acceleration must remain below FW_LAUN_BOUT_A continuously for this time to
 * confirm nominal burnout.
 *
 * @unit s
 * @min 0.01
 * @max 2.0
 * @decimal 2
 * @increment 0.01
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BHLD_T, 0.2f);

/**
 * RATO maximum burn time
 *
 * If nominal burnout is not detected by this time since launch, a degraded max-time
 * fallback burnout is latched and the sequence transitions to stabilization.
 *
 * @unit s
 * @min 0.1
 * @max 30.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_BMAX_T, 3.0f);

/**
 * RATO post-blend attitude divergence limit
 *
 * Once the boost attitude blend (FW_LAUN_BLEND_T) has completed, the RATO_LAUNCHED state
 * expects actual attitude to track the fixed boost target. If the angle between actual
 * attitude and the boost target exceeds this value continuously for FW_LAUN_DIV_T, the
 * vehicle is judged to have lost attitude tracking (e.g. an unmodeled thrust moment,
 * aerodynamic upset, or actuator failure) and the launch is aborted rather than continuing to
 * command an attitude the vehicle has clearly stopped following.
 *
 * @unit deg
 * @min 5.0
 * @max 90.0
 * @decimal 1
 * @increment 1.0
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_DIV_A, 60.0f);

/**
 * RATO post-blend attitude divergence debounce time
 *
 * Attitude divergence (see FW_LAUN_DIV_A) must persist continuously for this long,
 * after the boost attitude blend has completed, before the launch is aborted.
 *
 * @unit s
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_DIV_T, 0.2f);

/**
 * RATO stabilization minimum dwell
 *
 * Minimum time to remain in the stabilization state before a handover to normal takeoff
 * is possible.
 *
 * @unit s
 * @min 0.0
 * @max 30.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_STAB_T, 0.5f);

/**
 * RATO stabilization capture hold
 *
 * Attitude and rate capture conditions must be satisfied continuously for this time
 * before handover to normal takeoff.
 *
 * @unit s
 * @min 0.01
 * @max 5.0
 * @decimal 2
 * @increment 0.01
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_STAB_H, 0.3f);

/**
 * RATO stabilization roll error limit
 *
 * Maximum absolute roll error for the stabilization capture condition.
 *
 * @unit deg
 * @min 0.1
 * @max 90.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_ROLL_E, 8.0f);

/**
 * RATO stabilization pitch error limit
 *
 * Maximum absolute pitch error for the stabilization capture condition.
 *
 * @unit deg
 * @min 0.1
 * @max 90.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_PITCH_E, 8.0f);

/**
 * RATO stabilization roll-rate limit
 *
 * Maximum absolute roll rate for the stabilization capture condition.
 *
 * @unit deg/s
 * @min 1.0
 * @max 1000.0
 * @decimal 1
 * @increment 1.0
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_P_RATE, 30.0f);

/**
 * RATO stabilization pitch-rate limit
 *
 * Maximum absolute pitch rate for the stabilization capture condition.
 *
 * @unit deg/s
 * @min 1.0
 * @max 1000.0
 * @decimal 1
 * @increment 1.0
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_Q_RATE, 30.0f);

/**
 * RATO navigation-ready hold time
 *
 * The estimator navigation-readiness conditions (horizontal position and velocity valid, not
 * dead-reckoning, eph/evh within FW_LAUN_NAV_EPH/FW_LAUN_NAV_EVH) must be satisfied continuously
 * for this time in the STABILIZE state before handover to CLIMB (NPFG + TECS). This runs in
 * parallel with the attitude/rate capture; both gates must be met. Set to 0 for immediate
 * handover once navigation is ready.
 *
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 2
 * @increment 0.05
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_NAV_H, 0.5f);

/**
 * RATO navigation handover max horizontal position error
 *
 * Maximum estimator horizontal position standard deviation (vehicle_local_position.eph) accepted
 * for the STABILIZE to CLIMB navigation-readiness gate.
 *
 * @unit m
 * @min 0.1
 * @max 100.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_NAV_EPH, 5.0f);

/**
 * RATO navigation handover max horizontal velocity error
 *
 * Maximum estimator horizontal velocity standard deviation (vehicle_local_position.evh) accepted
 * for the STABILIZE to CLIMB navigation-readiness gate.
 *
 * @unit m/s
 * @min 0.1
 * @max 50.0
 * @decimal 1
 * @increment 0.1
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_NAV_EVH, 1.0f);

/**
 * RATO boost target roll
 *
 * Roll (bank) angle of the boost attitude target that the setpoint blends to after launch.
 *
 * @unit deg
 * @min -45.0
 * @max 45.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_ROLL_T, 0.0f);

/**
 * RATO boost target pitch
 *
 * Pitch angle of the boost attitude target that the setpoint blends to after launch.
 * The effective target is not allowed below FW_TKO_PITCH_MIN.
 *
 * @unit deg
 * @min 0.0
 * @max 45.0
 * @decimal 1
 * @increment 0.5
 * @group FW Launch detection
 */
PARAM_DEFINE_FLOAT(FW_LAUN_PITCH_T, 15.0f);
