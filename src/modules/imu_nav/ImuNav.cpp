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

#include "ImuNav.hpp"

#include <mathlib/mathlib.h>
#include <parameters/param.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <uORB/topics/sensor_gps.h>

ImuNav::ImuNav() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

bool
ImuNav::init()
{
	if (!_sensor_combined_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void
ImuNav::parameters_updated()
{
	ModuleParams::updateParams();

	// IMU_NAV_GPS = 0 forbids the handover, but EKF2 has its own GNSS switch. If it
	// still fuses GNSS the EKF runs on the fix while we publish dead reckoning,
	// which shows up as position jitter instead of clean dead-reckoning behaviour.
	if (_param_imu_nav_gps.get() == 0) {
		int32_t ekf_gps_ctrl = -1;
		const param_t handle = param_find("EKF2_GPS_CTRL");

		if (handle != PARAM_INVALID && param_get(handle, &ekf_gps_ctrl) == PX4_OK
		    && ekf_gps_ctrl != 0 && ekf_gps_ctrl != _warned_ekf_gps_ctrl) {

			_warned_ekf_gps_ctrl = ekf_gps_ctrl;
			PX4_WARN("IMU_NAV_GPS=0 but EKF2_GPS_CTRL=%d: EKF2 still fuses GNSS, set EKF2_GPS_CTRL=0",
				 (int)ekf_gps_ctrl);

		} else if (ekf_gps_ctrl == 0) {
			_warned_ekf_gps_ctrl = 0;
		}

	} else {
		_warned_ekf_gps_ctrl = -1;
	}
}

void
ImuNav::activate()
{
	_pos.zero();
	_vel.zero();
	_last_accel = 0;
	_last_pub = 0;
	_still_since = 0;
	_origin_done = false;
	_origin_retries = 0;
	_origin_sent = 0;
	_origin_force = 5;      // activation is an explicit request: push the origin even
				// when GNSS is already locked (otherwise the EKF keeps the
				// origin it latched before the fix, which is how a stale
				// IMU_NAV_LAT/LON survives a correction)
	_ekf_ref_lat = NAN;     // re-announce the origin the EKF ends up using
	_ekf_ref_lon = NAN;
	_last_ref_mismatch = 0;
	// _org_lat/lon/alt are kept across activations on purpose: the push is repeated
	// whenever the parameters differ from what was last sent.
	_gnss_good_since = 0;
	_blend_start = 0;
	_last_handover_warn = 0;
	_last_report = 0;
	_last_drift_report = 0;
	_gnss_blocked = false;
	_last_announced_mode = -1;
	_moving_time = 0.f;
	_mode = GnssMode::Dr;
	_gnss_ok = false;
	_gnss_ned.zero();
	_gnss_vel.zero();
	_corr.zero();
	_corr_speed = 0.f;
	_pub_pos.zero();
	_last_run = 0;
	_zupt_locked = false;
	_was_armed = false;
	_accel_bias.zero();
	_track_err_sum.zero();
	_track_dt_sum = 0.f;
	// VIO arbitration state must start clean, otherwise a stale offset from a
	// previous activation would silently drag the estimate on the next flight.
	_vio_ok = false;
	_vio_last_msg = 0;
	_vio_good_since = 0;
	_vio_bad_since = 0;
	_vio_last_vel_msg = 0;
	_vio_offset.zero();
	_vio_offset_valid = false;
	_vio_reset_counter = 0;
	_vio_prev.zero();
	_vio_prev_valid = false;
	_vio_vel.zero();
	_vio_jump_cnt = 0;
	_vio_q_valid = false;
	_landed = false;
	_thrust_valid = false;
	_thrust_low = false;
	_rc_allow = true;
	_warn_level = 0;
	_active = true;
	++_reset_counter;

	PX4_INFO("GPS-denied navigation enabled, origin %.7f %.7f %.1f m MSL, GNSS %s, VIO arbitration %s",
		 (double)_param_imu_nav_lat.get(), (double)_param_imu_nav_lon.get(),
		 (double)_param_imu_nav_alt.get(),
		 _param_imu_nav_gps.get() != 0 ? "enabled" : "BLOCKED (IMU_NAV_GPS=0)",
		 _param_imu_nav_vio.get() != 0 ? "enabled" : "disabled");
}

void
ImuNav::deactivate()
{
	_pos.zero();
	_vel.zero();
	_last_accel = 0;
	_still_since = 0;
	_zupt_locked = false;
	_vio_ok = false;
	_vio_q_valid = false;
	_vio_offset_valid = false;
	_active = false;

	PX4_INFO("GPS-denied navigation disabled");
}

void
ImuNav::rezeroAtLaunch()
{
	// Deadline everything on the launch point: the vehicle must be at rest, still in
	// pure dead reckoning (no GNSS solution being tracked) and GNSS must not be usable,
	// otherwise re-zeroing would fight a good fix.
	if ((_mode != GnssMode::Dr) || (_gnss_good_since != 0)) {
		// 已经在跟踪 GNSS（或已接管）：EKF 有真值，这里什么都不该动。
		return;
	}

	// 静止确认。车载运输、发动机怠速、有人扶着筒，都会让加速度/角速度超出 ZUPT
	// 阈值，这个条件就不成立。以前是静默 return —— 操作员以为重零了，其实没有，
	// 于是"上电到发射"这几分钟的漂移全部带进飞行。现在明确报出来。
	if (!_zupt_locked) {
		PX4_WARN("armed while moving: dead reckoning NOT re-zeroed (pre-arm drift kept). "
			 "Arm on a stationary platform to clear it.");
		return;
	}

	// 上电点与解锁点已经拉开很远 -> 这是运输过来的，不是"上电就在筒里"。
	// 此时重零会把这段真实位移一起抹掉：EV 少算这段距离，global 跟着错，
	// GPS 回来时变成一次几公里的重锚。保留位移才是对的。
	const float travelled = matrix::Vector2f(_pub_pos.xy()).norm();

	if (travelled > kMaxRezeroDrift) {
		PX4_WARN("armed %.0f m away from power-on point: re-zero skipped (it would discard real "
			 "displacement). Use IMU_NAV_ARMZ=0 when the vehicle is transported before launch.",
			 (double)travelled);
		return;
	}

	const float discard = matrix::Vector2f(_pub_pos.xy()).norm();

	_pos.zero();
	_vel.zero();
	_corr.zero();
	_corr_speed = 0.f;
	_pub_pos.zero();
	_moving_time = 0.f;

	// Re-issue the global origin so the EKF moves its local frame to the arming
	// point. Without this the local position would still contain the displacement
	// accumulated since power-on (carrying the vehicle into the tube, loading it
	// onto a car, ...), and the follow-target coordinates would be biased by it.
	// Safe here because the vehicle is confirmed stationary on the ground.
	// Sent immediately (commander is running by now) and kept eligible for one retry.
	_origin_done = false;
	_origin_retries = 4;
	_origin_sent = 0;   // 0 = send on the next cycle

	++_reset_counter;

	PX4_INFO("armed at launch point: dead reckoning re-zeroed (discarded %.1f m of pre-arm drift)",
		 (double)discard);
}

bool
ImuNav::publishOrigin()
{
	const float lat = _param_imu_nav_lat.get();
	const float lon = _param_imu_nav_lon.get();
	const float alt = _param_imu_nav_alt.get();

	// Never hand the EKF (0, 0): EKF2 accepts it and the whole local frame ends up in
	// the Gulf of Guinea, with altitude references tens of kilometres off. A cleanly
	// erased vehicle has these parameters at zero.
	if (!PX4_ISFINITE(lat) || !PX4_ISFINITE(lon)
	    || (fabsf(lat) < 1e-6f && fabsf(lon) < 1e-6f)) {
		PX4_WARN("origin not sent: IMU_NAV_LAT/LON are unset (%f, %f)", (double)lat, (double)lon);
		return false;
	}

	vehicle_command_s cmd{};
	cmd.timestamp = hrt_absolute_time();
	cmd.command = vehicle_command_s::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN;
	cmd.param5 = (double)lat;
	cmd.param6 = (double)lon;
	cmd.param7 = (double)alt;
	cmd.target_system = 1;
	cmd.target_component = 1;
	cmd.source_system = 1;
	cmd.source_component = 1;
	cmd.confirmation = 0;
	cmd.from_external = false;

	_vehicle_command_pub.publish(cmd);
	return true;
}

void
ImuNav::integrate(const sensor_combined_s &sc, hrt_abstime now)
{
	if (_last_accel == 0) {
		_last_accel = now;
		return;
	}

	float dt = (now - _last_accel) * 1e-6f;
	_last_accel = now;

	// Discard gaps (sensor restart / scheduling hiccup) instead of integrating them
	if (dt <= 0.f || dt > 0.2f) {
		return;
	}

	dt = math::constrain(dt, 1e-4f, 0.05f);

	if (!_attitude_valid) {
		return;
	}

	const matrix::Vector3f accel_body(sc.accelerometer_m_s2);
	const matrix::Vector3f gyro_body(sc.gyro_rad);

	// Specific force (FRD body) -> NED, then remove gravity
	const matrix::Vector3f specific_force = _q.rotateVector(accel_body) + matrix::Vector3f(0.f, 0.f, kGravity);

	// ---- zero velocity update ----
	const bool gyro_quiet = gyro_body.norm() < kZuptGyroMax;
	const bool accel_quiet = fabsf(accel_body.norm() - kGravity) < kZuptAccelTol;

	// Zero-velocity update is a GROUND feature. A quadrotor cannot be at rest in the
	// air, and the old in-flight velocity gate was actively harmful: |a| barely
	// changes under a gentle horizontal acceleration, so a vehicle accelerating at
	// 0.3 m/s^2 kept passing the "quiet" test while its true speed rose to 0.7 m/s —
	// log_208 froze the dead reckoning for 25 s and 11 m of real travel.
	const bool on_ground = _landed || (_thrust_valid && _thrust_low);
	const bool still = on_ground && gyro_quiet && accel_quiet;

	if (_param_imu_nav_zupt.get() && still) {
		if (_still_since == 0) {
			_still_since = now;
		}

	} else {
		_still_since = 0;
	}

	// Stationary for long enough. Recorded independently of IMU_NAV_ZUPT so the
	// arming handler knows whether a re-zero is safe (the vehicle must be at rest).
	_zupt_locked = (_still_since != 0 && (now - _still_since) > kZuptHoldTime);

	if (_param_imu_nav_zupt.get() && _zupt_locked) {
		// Learn the horizontal specific force offset while we know we are at rest.
		// It lumps together accelerometer bias and attitude tilt error, which cannot
		// be separated here; removing it is what keeps the dead reckoning from
		// creeping during a long stationary phase (in the tube, on the bench).
		const float k = math::min(dt / kBiasLearnTau, 1.f);
		_accel_bias(0) = math::constrain(_accel_bias(0) + (specific_force(0) - _accel_bias(0)) * k,
						 -kBiasLimit, kBiasLimit);
		_accel_bias(1) = math::constrain(_accel_bias(1) + (specific_force(1) - _accel_bias(1)) * k,
						 -kBiasLimit, kBiasLimit);

		// Stationary for long enough: pin the velocity, this is what stops the
		// slow creep while sitting in the tube before launch.
		_vel.zero();

		// Confidence recovers while parked. A calibration session is dozens of flips
		// that accumulate "moving time" without producing any real horizontal
		// translation; without this decay the reported variance would stay in the
		// hundreds and EKF2 would ignore the odometry entirely.
		_moving_time = math::max(_moving_time * (1.f - dt / kMovingTimeDecayTau), 0.f);
		return;

	}

	_vel(0) += (specific_force(0) - _accel_bias(0)) * dt;
	_vel(1) += (specific_force(1) - _accel_bias(1)) * dt;
	_vel(2) += specific_force(2) * dt;
	_vel *= (1.f - dt / kVelDampingTau);

	// Learn the thrust that holds altitude, while slow enough to call it hovering.
	// cos(tilt) = hover_thrust / thrust only holds in that condition, and it is what
	// tells us how much attitude margin is left for the GNSS correction.
	if (_thrust_valid && _thrust_up > kThrustLow
	    && math::max(fabsf(_vel(0)), fabsf(_vel(1))) < 3.f) {

		_hover_thrust += (_thrust_up - _hover_thrust) * math::min(dt / kHoverLearnTau, 1.f);
		_hover_thrust = math::constrain(_hover_thrust, 0.15f, 0.8f);
	}

	_pos += _vel * dt;

	// Only count time where we are actually integrating: the ZUPT path above
	// returns early, so a vehicle standing still does not accumulate drift age.
	_moving_time += dt;

	for (int i = 0; i < 3; i++) {
		_pos(i) = math::constrain(_pos(i), -kPosClampM, kPosClampM);
	}
}

void
ImuNav::updateGnssInput(const sensor_gps_s &gps, hrt_abstime now)
{
	// This function only maintains the GNSS solution as a *measurement* of the dead
	// reckoning error. Whether it is allowed to take over is decided in
	// updateCorrection() by IMU_NAV_GPS, so that a test flight can keep GNSS as the
	// truth reference while the module publishes pure dead reckoning.
	// Reject jamming/spoofing outright: relaying a spoofed fix as odometry would
	// make the EKF follow it, which is worse than dead reckoning.
	//
	// 记录最后一帧时刻：GPS 被拔掉/串口断时不会再有回调，_gnss_ok 会一直停在 true，
	// 光靠它判断会让飞机以为还在跟踪 GNSS（位置固定在最后一帧）。必须用数据流
	// 是否还在来兜底。
	_gnss_last_msg = now;

	const bool spoofed = (gps.spoofing_state == sensor_gps_s::SPOOFING_STATE_INDICATED)
			     || (gps.spoofing_state == sensor_gps_s::SPOOFING_STATE_MULTIPLE);

	const bool gps_good = (gps.fix_type >= 3) && (gps.satellites_used >= 8)
			      && PX4_ISFINITE(gps.eph) && (gps.eph < 5.f)
			      && !spoofed;

	if (!gps_good) {
		_gnss_good_since = 0;
		_gnss_ok = false;

		// 记住"从什么时候开始连续不合格"。退出 Track 要等 kGnssExitHold，
		// 靠这个时间戳判断，而不是靠单帧结果。
		if (_gnss_bad_since == 0) {
			_gnss_bad_since = now;
		}

		return;
	}

	_gnss_bad_since = 0;

	const double lat0 = (double)_param_imu_nav_lat.get();
	const double lon0 = (double)_param_imu_nav_lon.get();

	// Keep the whole expression in double: mixing a float (math::radians) into a
	// double product trips -Werror=double-promotion on the posix/SITL build.
	const double cos_lat = cos(math::radians(lat0));
	const float north = (float)((gps.latitude_deg - lat0) * 111320.0);
	const float east = (float)((gps.longitude_deg - lon0) * 111320.0 * cos_lat);

	if (!PX4_ISFINITE(north) || !PX4_ISFINITE(east)) {
		_gnss_good_since = 0;
		_gnss_ok = false;

		if (_gnss_bad_since == 0) {
			_gnss_bad_since = now;
		}

		return;
	}

	_gnss_ned = matrix::Vector3f(north, east, 0.f);
	_gnss_vel = gps.vel_ned_valid
		    ? matrix::Vector3f(gps.vel_n_m_s, gps.vel_e_m_s, 0.f)
		    : matrix::Vector3f(NAN, NAN, NAN);
	_gnss_ok = true;

	if (_gnss_good_since == 0) {
		_gnss_good_since = now;
	}

	// While tracking GNSS we can see the truth, so use it to calibrate the
	// integrator: the average (DR velocity - GNSS velocity) over one GNSS interval,
	// divided by that interval, is the effective horizontal acceleration error. Real
	// accelerations average out, a bias does not — so a later GNSS outage starts
	// from a calibrated integrator instead of a raw one. This is the only "reset"
	// that actually reduces absolute error, because it injects new information.
	if (_mode == GnssMode::Track && _track_dt_sum > 0.5f) {
		const float k = math::min(_track_dt_sum / kBiasTrackTau, 1.f);
		const float obs_0 = _track_err_sum(0) / _track_dt_sum;
		const float obs_1 = _track_err_sum(1) / _track_dt_sum;

		// A sustained acceleration (chase, braking) would be recorded as bias and then
		// pollute the next GNSS outage. Only learn from windows that look like level
		// flight; bigger values are maneuvers, not sensor error.
		if (math::max(fabsf(obs_0), fabsf(obs_1)) < kBiasLimit) {
			_accel_bias(0) = math::constrain(_accel_bias(0) + (obs_0 - _accel_bias(0)) * k,
							 -kBiasLimit, kBiasLimit);
			_accel_bias(1) = math::constrain(_accel_bias(1) + (obs_1 - _accel_bias(1)) * k,
							 -kBiasLimit, kBiasLimit);
		}

		_track_err_sum.zero();
		_track_dt_sum = 0.f;
	}
}

bool
ImuNav::updateVioInput(hrt_abstime now)
{
	vehicle_odometry_s vio{};
	const bool updated = _vio_input_sub.update(&vio);

	if (updated) {
		_vio_last_msg = now;
	}

	// Freshness is judged on local receive time: the VIO's own timestamps may
	// not share the flight controller's clock.
	const bool fresh = (_vio_last_msg != 0) && ((now - _vio_last_msg) < kVioStale);

	if (!fresh) {
		_vio_ok = false;
		_vio_good_since = 0;

		if (_vio_bad_since == 0) {
			_vio_bad_since = (_vio_last_msg != 0) ? _vio_last_msg : now;
		}

		return false;
	}

	// A fresh frame we already processed: keep the previous observation alive.
	// VIO (50 Hz) and the imu_nav loop are not phase-locked; without this the
	// source would flap between VIO and GNSS on alternate cycles.
	if (!updated) {
		return _vio_ok;
	}

	// Reject NaN poses and implausible variances outright. A VIO that is losing
	// tracking often publishes a finite but huge covariance before it dies.
	const bool pose_ok = PX4_ISFINITE(vio.position[0]) && PX4_ISFINITE(vio.position[1])
			     && PX4_ISFINITE(vio.q[0]) && PX4_ISFINITE(vio.q[1])
			     && PX4_ISFINITE(vio.q[2]) && PX4_ISFINITE(vio.q[3]);
	const bool var_ok = PX4_ISFINITE(vio.position_variance[0])
			    && PX4_ISFINITE(vio.position_variance[1])
			    && vio.position_variance[0] < kVioVarMax
			    && vio.position_variance[1] < kVioVarMax;

	// Quality gate. MAVLink ODOMETRY / VISION_POSITION_ESTIMATE carry a 0-100
	// quality figure; a VIO that has lost tracking publishes 0 while still
	// emitting finite (but meaningless) poses. Reject those outright rather than
	// trusting a pose the source itself declares bad. IMU_NAV_VIO_QMIN=0 disables
	// the gate for sources that never fill the field in.
	const int vio_qmin = _param_imu_nav_vio_qmin.get();
	const bool quality_ok = (vio_qmin <= 0) || (vio.quality >= (uint8_t)vio_qmin);

	if (!pose_ok || !var_ok || !quality_ok) {
		_vio_ok = false;
		_vio_good_since = 0;

		if (_vio_bad_since == 0) {
			_vio_bad_since = now;
		}

		return false;
	}

	_vio_bad_since = 0;

	// VIO restarting changes its internal origin: re-baseline the static offset.
	if (_vio_reset_counter != 0 && vio.reset_counter != _vio_reset_counter) {
		_vio_offset_valid = false;
		_vio_prev_valid = false;
		_vio_jump_cnt = 0;
		PX4_WARN("VIO reset_counter changed (%u -> %u), re-anchoring",
			 (unsigned)_vio_reset_counter, (unsigned)vio.reset_counter);
	}

	_vio_reset_counter = vio.reset_counter;

	// Per-frame jump gate. A single glitch must never reach the estimator; a
	// persistent new position is treated as a genuine VIO re-anchor.
	if (_vio_prev_valid) {
		const float jump = matrix::Vector2f(vio.position[0] - _vio_prev(0),
						    vio.position[1] - _vio_prev(1)).norm();

		if (jump > kVioJumpReject) {
			if (_vio_jump_cnt < 255) {
				_vio_jump_cnt++;
			}

			_vio_prev = matrix::Vector3f(vio.position);
			_vio_prev_valid = true;

			if (_vio_jump_cnt >= kVioJumpConfirm) {
				_vio_offset_valid = false;   // re-baseline on the new frame
				_vio_jump_cnt = 0;
				PX4_WARN("VIO jumped %.1f m (persistent), re-anchored", (double)jump);
			}

			return false;
		}
	}

	_vio_jump_cnt = 0;

	// VISION_POSITION_ESTIMATE carries no velocity. Derive it from successive
	// poses and low-pass it, so Track mode has a velocity to bridge dropouts.
	const hrt_abstime dt_us = (_vio_last_vel_msg == 0 || now <= _vio_last_vel_msg)
				 ? 0 : (now - _vio_last_vel_msg);

	if (dt_us > 1000 && dt_us < 500000 && _vio_prev_valid) {
		const float dt = dt_us * 1e-6f;
		const float k = math::constrain(dt / math::max(kVioVelTau, 1e-3f), 0.f, 1.f);
		const float vx = (vio.position[0] - _vio_prev(0)) / dt;
		const float vy = (vio.position[1] - _vio_prev(1)) / dt;

		_vio_vel(0) += (vx - _vio_vel(0)) * k;
		_vio_vel(1) += (vy - _vio_vel(1)) * k;
	}

	_vio_last_vel_msg = now;
	_vio_prev = matrix::Vector3f(vio.position);
	_vio_prev_valid = true;

	if (_vio_good_since == 0) {
		_vio_good_since = now;
	}

	// Require a short run before VIO is trusted. During this window the existing
	// state machine keeps using GNSS / dead reckoning as before.
	if ((now - _vio_good_since) < kVioEnterHold) {
		return false;
	}

	// Establish the static transform at the moment VIO becomes trusted. Both
	// sources describe the same physical point at that instant, so the handover
	// itself has zero position step — no EKF reset, no mission interruption.
	if (!_vio_offset_valid) {
		_vio_offset = _pos.xy() - matrix::Vector2f(vio.position[0], vio.position[1]);
		_vio_offset_valid = true;
		_vio_vel.zero();   // first difference straddled the (re)anchor, discard it
		PX4_INFO("VIO anchor established: offset N%+.2f E%+.2f m",
			 (double)_vio_offset(0), (double)_vio_offset(1));
	}

	const matrix::Vector2f vio_ned = matrix::Vector2f(vio.position[0], vio.position[1]) + _vio_offset;

	// Feed VIO into the same observation channel GNSS uses. updateCorrection()
	// then applies all the existing smoothing / snap / hysteresis logic to it,
	// so VIO and GNSS share one state machine and cannot fight each other.
	_gnss_ned = matrix::Vector3f(vio_ned(0), vio_ned(1), 0.f);
	_gnss_vel = _vio_vel;
	_gnss_ok = true;
	// updateCorrection() judges source staleness on _gnss_last_msg. VIO feeds
	// the same channel, so it must refresh this timestamp too — otherwise the
	// observation would look stale and Track mode would never engage.
	_gnss_last_msg = now;
	_gnss_bad_since = 0;

	if (_gnss_good_since == 0) {
		_gnss_good_since = now;
	}

	// Keep VIO's attitude for EKF2 EV yaw fusion (bit 3 of EKF2_EV_CTRL). This is
	// what removes the dependence on a magnetometer near a magnetic GPS mount.
	_vio_q = matrix::Quatf(vio.q);
	_vio_q_valid = true;
	_vio_q_var = (PX4_ISFINITE(vio.orientation_variance[2]) && vio.orientation_variance[2] > 0.f
		      && vio.orientation_variance[2] < 1.f)
		     ? vio.orientation_variance[2] : kVioYawVarDefault;

	_vio_ok = true;
	return true;
}

void
ImuNav::updateCorrection(float dt, hrt_abstime now)
{
	// Navigation source mode, driven by a ground-station button:
	//   0 = dead reckoning only, 1 = smooth handover, 2 = fast handover.
	// IMU_NAV_GPS stays the master gate and can hard-disable the handover.
	const int nav_mode = _param_imu_nav_mode.get();

	const float blend_time = math::max(_param_imu_nav_blnd.get(), 1.f);
	const float max_rate = math::min(math::max(_param_imu_nav_crate.get(), 0.1f)
					 * ((nav_mode == 2) ? kFastRateScale : 1.f),
					 math::max(_param_imu_nav_rmax.get(), 0.5f));

	// The correction is a position the aircraft has to physically fly, so its speed is
	// capped by the remaining thrust/attitude margin. While holding altitude
	// cos(tilt) = hover_thrust / thrust, so (cos_now - cos_max) is the fraction of the
	// attitude envelope still free: hovering -> full rate, climbing away at 65% thrust
	// -> about a third, motors saturated -> no correction at all until it recovers.
	float rate_available = max_rate;

	if (_thrust_valid) {
		const float ct_max = math::constrain(_hover_thrust, 0.15f, 0.80f);
		const float ct_now = math::constrain(ct_max / math::max(_thrust_up, ct_max), 0.f, 1.f);
		const float margin = math::constrain((ct_now - ct_max) / math::max(1.f - ct_max, 1e-3f),
						     0.f, 1.f);

		rate_available = max_rate * math::max(kMinRateScale, margin);

		if (_thrust_up > kThrustSaturated) {
			rate_available = 0.f;
		}
	}

	// ---- 状态机判决（全部带迟滞，见 ImuNav.hpp 的状态迁移说明）----------------
	// handover_allowed：人为开关（IMU_NAV_GPS / IMU_NAV_MODE / RC 通道）
	// gnss_ready      ：连续合格 kGnssEnterHold 之后才允许接管
	// gnss_lost       ：连续不合格 kGnssExitHold 之后才允许退回惯导
	// 这样在 GNSS 边界（多路径、树荫、楼间）不会每几秒"接管-退出-重锚"抖一次，
	// 而每一次抖动都会给 EKF 一次位置阶跃，进而打断正在执行的任务。
	const bool handover_allowed = (_param_imu_nav_gps.get() != 0) && (nav_mode != 0) && _rc_allow;

	// 数据流断（被拔线 / 串口丢）也算不合格：_gnss_ok 只在有回调时才会被改写。
	const bool gnss_stale = (_gnss_last_msg == 0) || ((now - _gnss_last_msg) > 1_s);

	const bool gnss_ready = handover_allowed && _gnss_ok && !gnss_stale && _gnss_good_since != 0
				&& (now - _gnss_good_since) > kGnssEnterHold;

	hrt_abstime bad_since = _gnss_bad_since;

	if (gnss_stale && (bad_since == 0)) {
		bad_since = _gnss_last_msg;   // 从最后一帧开始计时
	}

	const bool gnss_lost = ((!_gnss_ok) || gnss_stale) && (bad_since != 0)
			       && (now - bad_since) > kGnssExitHold;

	if (_mode == GnssMode::Track) {
		if (!handover_allowed || gnss_lost) {
			// 退出 Track：DR 早就跟 GNSS 同步过（Track 里每周期都重锚），
			// 所以直接从当前位置继续推，不需要任何跳跃。
			_mode = GnssMode::Dr;
			_gnss_good_since = 0;
			_gnss_lpf_init = false;
			_gnss_prev_valid = false;
			_gnss_jump_cnt = 0;
			_corr.zero();
			_corr_speed = 0.f;
			_vff.zero();
			_corr_rate.zero();
			_track_err_sum.zero();
			_track_dt_sum = 0.f;

			if (handover_allowed) {
				const hrt_abstime lost_for = (bad_since != 0) ? (now - bad_since) : 0;

				PX4_WARN("GNSS track ended (no usable fix for %.1f s), falling back to dead reckoning",
					 (double)(lost_for / 1000000ULL));

			} else {
				PX4_WARN("GNSS track ended (handover disabled), falling back to dead reckoning");
			}

		} else {
			// Collect the DR-vs-GNSS velocity difference for the bias calibration in
			// updateGnssInput(). Done before re-anchoring, otherwise the difference
			// would always be zero.
			if (gnss_ready && _gnss_vel.isAllFinite() && dt > 1e-4f) {
				_track_err_sum(0) += (_vel(0) - _gnss_vel(0)) * dt;
				_track_err_sum(1) += (_vel(1) - _gnss_vel(1)) * dt;
				_track_dt_sum += dt;
			}

			if (!_gnss_lpf_init) {
				_gnss_lpf = _gnss_ned;
				_gnss_lpf_init = true;
				_gnss_jump_cnt = 0;
				_gnss_prev = _gnss_ned;
				_gnss_prev_valid = true;

			} else {
				// 跳变闸门：单帧原始位移超过 kGnssJumpReject 视为可疑（多路径/干扰），
				// 只有连续 kGnssJumpConfirm 帧都指向新位置才承认。
				// 用"原始帧间位移"而不是相对低通值的差，否则高速飞行时低通滞后
				// 会被误判成跳变（0.3 s × 10 m/s 就有 3 m）。
				const float jump = _gnss_prev_valid ? (_gnss_ned - _gnss_prev).xy().norm() : 0.f;

				_gnss_prev = _gnss_ned;
				_gnss_prev_valid = true;

				if (jump > kGnssJumpReject) {
					if (_gnss_jump_cnt < 255) {
						_gnss_jump_cnt++;
					}

					if (_gnss_jump_cnt >= kGnssJumpConfirm) {
						_gnss_lpf = _gnss_ned;
						_gnss_jump_cnt = 0;
						PX4_WARN("GNSS position jumped %.1f m, accepted (persistent)", (double)jump);
					}

					// 未确认期间保持原位置，不跟随这个跳变

				} else {
					_gnss_jump_cnt = 0;
					// 不再单独做一级低通：平滑由下面的位置修正环节负责，
					// 再加一级只会叠加滞后（0.3 s × 10 m/s = 3 m 稳态偏差）。
					_gnss_lpf = _gnss_ned;
				}
			}

			if (gnss_ready) {
				// 用"修正"而不是"赋值"：GPS 两次更新之间继续用 IMU/速度预测，位置是连续的。
				// 直接赋值在 1 Hz GPS + 10 m/s 时会把轨迹变成 10 m 一级的阶梯，
				// EKF 每级都要 reset 一次（任务被打断的主要来源之一）。
				matrix::Vector3f corr = (_gnss_lpf - _pos)
							* math::constrain(dt / math::max(kTrackCorrTau, 1e-3f), 0.f, 1.f);

				// 单步修正量限幅：GPS 偶尔给个离谱值时不要把位置一把拽飞
				const float corr_norm = corr.xy().norm();
				const float max_step = kTrackCorrRate * math::max(dt, 1e-3f);

				if (corr_norm > max_step) {
					corr *= max_step / corr_norm;
				}

				_pos += corr;
				_pub_pos = _pos;

				// 速度直接取 GNSS：两次修正之间靠它预测，比纯 IMU 积分稳得多。
				if (_gnss_vel.isAllFinite()) {
					_vel = _gnss_vel;
				}

				_moving_time = 0.f;

			} else {
				// 退出确认期：GPS 刚丢、还没到 kGnssExitHold。
				// **不要冻结位置** —— 冻结会把这一段的真实位移整段丢掉。抛飞瞬间
				// 飞机正在加速，1.5 s 就是十几米，而且只能等 GPS 回来才补得上。
				// 这里继续用上一帧的 GNSS 速度做 DR 积分（integrate() 已经在推进 _pos）。
				_pub_pos = _pos;
			}

			_corr.zero();
			_corr_speed = 0.f;
			_vff.zero();
			_corr_rate.zero();
		}

		return;
	}

	_track_err_sum.zero();
	_track_dt_sum = 0.f;

	// GNSS 短暂掉线（还没达到 kGnssExitHold）：冻结当前修正量。
	// 绝不能把 corr_target 当 0 —— 那会让飞机按 CRATE 飞回旧位置，
	// 表现就是"GPS 一闪断，飞机就自己往回飘一段"。
	if (!gnss_ready && !gnss_lost && (_corr.xy().norm() > 1e-3f)) {
		_vff.zero();
		_corr_rate.zero();
		_corr_speed = 0.f;
		_pub_pos = _pos + _corr;
		return;
	}

	// ---- Dr / Blend: ramp the offset towards its target ----
	matrix::Vector3f corr_target{};

	if (gnss_ready) {
		corr_target = _gnss_ned - _pos;

		const float offset = corr_target.xy().norm();

		// A large offset is either drift (long dead-reckoning phase) or a wrong origin.
		// Drift cannot exceed 0.5 * b_max * t^2 with the bias clamp, so the limit grows
		// with the time actually spent integrating: a typo in IMU_NAV_LAT/LON shows up
		// within seconds, when this is still the plain 2 km, while a two-minute dead
		// reckoning phase after launch is allowed to be several kilometres off - that
		// is drift, and refusing to take it back would lose the vehicle.
		const float plausible_drift = 0.5f * kBiasLimit * (_moving_time * _moving_time) * 3.f;
		const float max_offset = math::max(kMaxHandoverDist, plausible_drift);

		if (offset > max_offset) {
			// Dead-reckoning drift is metres, not kilometres. An offset this large
			// means the configured origin does not describe where the vehicle
			// actually is (IMU_NAV_LAT/LON typo, or the vehicle was moved far away
			// before arming). Ramping onto it would look like a steady CRATE m/s
			// position motion and drag the vehicle along with it, so refuse and keep
			// dead reckoning instead.
			corr_target.zero();

			if (_mode == GnssMode::Blend) {
				_mode = GnssMode::Dr;
				_corr_speed = 0.f;
			}

			if (_last_handover_warn == 0 || (now - _last_handover_warn) > 10_s) {
				_last_handover_warn = now;
				// Say it in the units the operator thinks in, and name the fix. A 13 km
				// offset is never drift, it is a wrong (or copied-from-another-site)
				// origin, so the message must not read like a sensor problem.
				PX4_ERR("handover refused: origin %.1f km away (> %.1f km limit). Check IMU_NAV_LAT/LON/ALT",
					(double)(offset / 1000.f), (double)(max_offset / 1000.f));
			}

		} else if ((_mode == GnssMode::Dr) || (_mode == GnssMode::Blend)) {
			// In-place re-anchor (IMU_NAV_REANCH): when following a moving target the
			// vehicle is already beside it and only the estimate has drifted, so flying
			// the offset back over minutes is pointless and can drag the follower away.
			// Snap the DR origin straight onto the GNSS fix and go to Track in one step;
			// EKF2 reconciles the jump through its EV-position reset. Small offsets still
			// use the smooth ramp so a brief GNSS dropout is not disruptive.
			//
			// 允许从 Blend 也重锚：接管途中偏差变大（例如 GNSS 恢复后跑得更远），
			// 继续按 CRATE 慢慢收已经没意义，直接吸附更安全。
			// 两次重锚至少隔 kReanchorMinInterval，防止在 GNSS 边界抖动时被连续吸附
			// （历史日志里出现过 1.3 s 一次、连吸 6 次，每次都让 EKF reset 一次）。
			const bool reanchor_due = (_param_imu_nav_reanch.get() != 0)
						  && (offset > math::max(_param_imu_nav_reanch_d.get(), 1.f))
						  && ((_last_reanchor == 0) || ((now - _last_reanchor) > kReanchorMinInterval));

			if (reanchor_due) {
				_mode = GnssMode::Track;
				_pos = _gnss_ned;
				_pub_pos = _gnss_ned;
				_gnss_lpf = _gnss_ned;
				_gnss_lpf_init = true;
				_gnss_prev = _gnss_ned;
				_gnss_prev_valid = true;
				_gnss_jump_cnt = 0;
				_last_reanchor = now;
				_reanchor_count++;
				if (_gnss_vel.isAllFinite()) {
					_vel = _gnss_vel;
				}
				_corr.zero();
				_corr_speed = 0.f;
				_vff.zero();
				_corr_rate.zero();
				_track_err_sum.zero();
				_track_dt_sum = 0.f;
				_moving_time = 0.f;

				PX4_INFO("GNSS re-anchored in place: discarded %.1f m of DR drift (no fly-back) #%u",
					 (double)offset, (unsigned)_reanchor_count);

			} else {
				_mode = GnssMode::Blend;
				_blend_start = now;
				_corr_speed = 0.f;

				PX4_INFO("GNSS takeover started: offset %.1f m, ramping at %.2f m/s (%+.1f, %+.1f)",
					 (double)offset, (double)rate_available,
					 (double)corr_target(0), (double)corr_target(1));
			}
		}
	}

	// ---- Velocity feed-forward (IMU_NAV_VFF) ------------------------------------
	// The correction below is only a position offset, so on its own the published
	// position keeps moving at the dead-reckoning velocity _vel. EKF2 differentiates
	// it, and the position controller flies the vehicle at (drift - CRATE): a drift
	// faster than CRATE could never be caught, however the ramp is tuned, because
	// the offset chases a target that is itself running away at the drift speed.
	//
	// Cancelling the velocity *error* makes the published position move at the true
	// (GNSS) velocity while the offset closes at CRATE. The drift velocity is
	// therefore removed first, and the return is bounded and flyable no matter how
	// fast the dead reckoning was drifting.
	//
	// Only the error is cancelled, never _vel itself: during a chase the vehicle is
	// genuinely moving and freezing that would stop the follower dead.
	matrix::Vector3f vff_target{};

	if (_param_imu_nav_vff.get() != 0 && gnss_ready && _gnss_vel.isAllFinite()) {
		matrix::Vector3f vel_err = _vel - _gnss_vel;
		vel_err(2) = 0.f;

		const float vel_err_norm = vel_err.xy().norm();
		const float ff_limit = math::max(_param_imu_nav_vffl.get(), 0.5f);

		if (vel_err_norm < kFfDeadband) {
			// DR and GNSS agree: nothing to cancel, do not amplify noise.
			vel_err.zero();

		} else if (vel_err_norm > ff_limit) {
			// Beyond the clamp the rest is left to the normal correction ramp.
			vel_err = vel_err.normalized() * ff_limit;
		}

		vff_target = -vel_err;
	}

	// Acceleration-limited ramp. A first-order time constant cannot bound the
	// acceleration: with 0.3 s a 25 m/s velocity error would be cancelled at ~80 m/s^2,
	// which is far beyond anything the airframe can do and shows up in EKF2 as a
	// velocity step it may reject the EV position over. Bound the rate instead, so the
	// estimate is never corrected faster than the vehicle could physically change its
	// velocity. 27 m/s of error at 6 m/s^2 takes ~4.5 s; raise IMU_NAV_VFFA for a
	// faster (but more abrupt) correction, lower it for a gentler one.
	{
		const matrix::Vector3f vff_step = vff_target - _vff;
		const float step_norm = vff_step.xy().norm();
		const float max_step = math::max(_param_imu_nav_vffa.get(), 0.5f) * dt;

		if (step_norm > max_step && step_norm > 1e-6f) {
			_vff += vff_step * (max_step / step_norm);

		} else {
			_vff = vff_target;
		}
	}

	const matrix::Vector3f err = corr_target - _corr;
	const float dist = err.norm();

	if (dist > 1e-3f) {
		// Closing speed adapts to the distance still to be flown: a couple of metres
		// are taken up gently at IMU_NAV_CRATE, a few hundred metres use the full
		// IMU_NAV_RMAX. Without this the same 0.8 m/s applied to a 300 m offset meant
		// six minutes of return flight, and the operator had to press the "fast" mode
		// button to get anywhere. The acceleration limit is unchanged, so the speed
		// still builds up smoothly instead of stepping.
		const float adaptive_rate = math::min(math::max(dist / kReturnTau,
							   math::max(_param_imu_nav_crate.get(), 0.1f)),
						      rate_available);

		// Speed builds up with bounded acceleration: no matter how large the drift,
		// the correction never turns into a step the controller would chase.
		_corr_speed = math::min(_corr_speed + kMaxCorrAccel * dt, adaptive_rate);

		const matrix::Vector3f corr_rate = err.normalized() * _corr_speed + _vff;
		_corr_rate = corr_rate;
		_corr += corr_rate * dt;

		// The feed-forward follows a moving target, so after the step check whether
		// the offset was carried past corr_target. Overshooting would show up as a
		// visible bounce back.
		if (err.dot(corr_target - _corr) < 0.f) {
			_corr = corr_target;
			_corr_speed = 0.f;
		}

	} else {
		_corr = corr_target;
		_corr_speed = 0.f;
		_corr_rate.zero();
	}

	_pub_pos = _pos + _corr;

	if (_mode != GnssMode::Blend) {
		return;
	}

	if (!handover_allowed || gnss_lost) {
		// Fix dropped mid-ramp: keep decaying the offset back to the dead reckoning
		_mode = GnssMode::Dr;
		_gnss_good_since = 0;
		_vff.zero();
		_corr_rate.zero();
		return;
	}

	if (dist < 0.2f && (now - _blend_start) > (hrt_abstime)(blend_time * 1e6f)) {
		_mode = GnssMode::Track;
		_corr.zero();
		_corr_speed = 0.f;
		_vff.zero();
		_corr_rate.zero();
		_gnss_lpf = _gnss_ned;
		_gnss_lpf_init = true;
		_gnss_prev = _gnss_ned;
		_gnss_prev_valid = true;
		_gnss_jump_cnt = 0;
		_pos = _gnss_lpf;
		_pub_pos = _gnss_lpf;
		_moving_time = 0.f;

		PX4_INFO("GNSS takeover complete, tracking GNSS (DR re-anchored)");
	}
}

void
ImuNav::publishOdometry(hrt_abstime now, hrt_abstime sample_time, const matrix::Vector3f &pos)
{
	vehicle_odometry_s odom{};

	odom.timestamp = now;
	odom.timestamp_sample = sample_time;

	odom.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
	odom.position[0] = pos(0);
	odom.position[1] = pos(1);
	odom.position[2] = 0.f;

	// Pass VIO's body->NED quaternion when available, so EKF2 can fuse yaw from
	// VIO (EKF2_EV_CTRL bit 3) instead of a disturbed magnetometer. Without it,
	// leave the quaternion invalid so EKF2 simply skips EV yaw fusion.
	if (_vio_q_valid && _vio_ok) {
		_vio_q.copyTo(odom.q);

	} else {
		odom.q[0] = NAN;
		odom.q[1] = NAN;
		odom.q[2] = NAN;
		odom.q[3] = NAN;
	}

	// With the velocity feed-forward enabled the published position no longer moves at
	// _vel - the drift velocity has been cancelled - so reporting _vel would
	// contradict the position that is being published. Report the actual derivative of
	// the published position instead, so position and velocity stay consistent for
	// EKF2 (and a future EV velocity fusion would see the same motion).
	matrix::Vector3f pub_vel = _vel;

	if (_param_imu_nav_vff.get() != 0) {
		pub_vel += _corr_rate;
	}

	odom.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
	odom.velocity[0] = pub_vel(0);
	odom.velocity[1] = pub_vel(1);
	odom.velocity[2] = 0.f;

	odom.angular_velocity[0] = NAN;
	odom.angular_velocity[1] = NAN;
	odom.angular_velocity[2] = NAN;

	// Reported uncertainty must follow the physics: double integrating a horizontal
	// acceleration error b drifts as 0.5*b*t^2. The old "1 + 0.05*t^2" was ~10x too
	// optimistic (11 m at 50 s while the real error was >100 m), so EKF2 kept trusting
	// a position that was leading the vehicle away. With an honest sigma the EKF
	// down-weights the dead reckoning after tens of seconds — losing position control
	// is bad, but it is far better than flying after a phantom position.
	float horiz_var;

	if (_mode == GnssMode::Dr) {
		const float bias_assumed = math::max(_accel_bias.norm(), _param_imu_nav_bassum.get());
		const float sigma = math::max(0.5f * bias_assumed * _moving_time * _moving_time, 1.f);
		horiz_var = math::constrain(sigma * sigma, 1.f, kMaxPosVar);

	} else {
		// While blending or tracking GNSS the published position is trustworthy:
		// keep the variance small so EKF2 actually follows it instead of ignoring
		// it and then snapping onto the raw GNSS fix (which shows up as a reset).
		horiz_var = 1.0f;
		_warn_level = 0;
	}

	odom.position_variance[0] = horiz_var;
	odom.position_variance[1] = horiz_var;
	odom.position_variance[2] = 100.f;

	// Warn before the estimate becomes dangerous, so the pilot knows the vehicle is
	// about to lose position hold instead of discovering it when it starts drifting.
	const float sigma_h = sqrtf(horiz_var);

	if (sigma_h > kSigmaFail && _warn_level < 2) {
		_warn_level = 2;
		PX4_ERR("dead reckoning uncertainty %.0f m: position no longer usable", (double)sigma_h);

	} else if (sigma_h > kSigmaWarn && _warn_level < 1) {
		_warn_level = 1;
		PX4_WARN("dead reckoning uncertainty %.0f m: expect position loss", (double)sigma_h);
	}

	if (_vio_q_valid && _vio_ok) {
		odom.orientation_variance[0] = _vio_q_var;
		odom.orientation_variance[1] = _vio_q_var;
		odom.orientation_variance[2] = _vio_q_var;

	} else {
		odom.orientation_variance[0] = NAN;
		odom.orientation_variance[1] = NAN;
		odom.orientation_variance[2] = NAN;
	}

	odom.velocity_variance[0] = 0.5f;
	odom.velocity_variance[1] = 0.5f;
	odom.velocity_variance[2] = 100.f;

	odom.reset_counter = _reset_counter;
	odom.quality = 50;

	_vehicle_odometry_pub.publish(odom);

	_last_pub = now;
}

void
ImuNav::Run()
{
	if (should_exit()) {
		_sensor_combined_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		parameters_updated();
	}

	const hrt_abstime now = hrt_absolute_time();

	// Master switch: everything stays idle when disabled
	if (_param_imu_nav_en.get() == 0) {
		if (_active) {
			deactivate();
		}

		return;
	}

	if (!_active) {
		activate();
	}

	// IMU_NAV_MODE (0/1/2) is the ground-station button, IMU_NAV_GPS is the master gate.
	// IMU_NAV_GPS = 0 still forces pure dead reckoning whatever the mode says.
	const int mode_now = _param_imu_nav_mode.get();
	const bool gnss_allowed = (_param_imu_nav_gps.get() != 0) && (mode_now != 0);

	if (!gnss_allowed && !_gnss_blocked) {
		_gnss_blocked = true;
		_blend_start = 0;

	} else if (gnss_allowed && _gnss_blocked) {
		_gnss_blocked = false;
	}

	// Announce every button press as a status text, so the operator gets feedback in
	// the ground station instead of having to run `listener` to find out whether the
	// mode actually took effect. One line per change, never per loop iteration.
	if (mode_now != _last_announced_mode) {
		_last_announced_mode = mode_now;

		const bool en_on = (_param_imu_nav_en.get() != 0);
		const float cap = math::min(math::max(_param_imu_nav_crate.get(), 0.1f)
					    * ((mode_now == 2) ? kFastRateScale : 1.f),
					    math::max(_param_imu_nav_rmax.get(), 0.5f));

		if (!en_on) {
			PX4_WARN("nav mode %d selected, but IMU_NAV_EN=0: module inactive", (int)mode_now);

		} else if (mode_now == 0) {
			PX4_INFO("nav mode 0: dead reckoning only, no GNSS handover");

		} else {
			PX4_INFO("nav mode %d: %s handover, up to %.2f m/s (thrust margin may reduce it)",
				 (int)mode_now, (mode_now == 2) ? "fast" : "smooth", (double)cap);
		}
	}

	// Re-zero the dead reckoning when the vehicle is armed on the ground. Arming is
	// the launch point, and it is the only moment where the drift accumulated since
	// power-on (carrying the vehicle into the tube, loading it onto a car, thermal
	// effects) can be discarded without throwing away real motion. Doing it when the
	// motors spin up would be too late: by then the vehicle is already falling.
	if (_param_imu_nav_armz.get() != 0) {
		vehicle_status_s status;

		if (_vehicle_status_sub.update(&status)) {
			const bool armed = (status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

			if (armed && !_was_armed) {
				rezeroAtLaunch();
			}

			_was_armed = armed;
		}
	}

	// Observation source arbitration. A healthy VIO pose is far better than
	// either pure dead reckoning or a noisy GNSS fix. updateVioInput() writes the
	// accepted pose into the same _gnss_ned/_gnss_ok channel GNSS uses, so the
	// existing state machine (hysteresis, snap, smooth correction) is reused
	// unchanged and cannot have two sources fighting over the estimate.
	bool vio_used = false;

	if (_param_imu_nav_vio.get() != 0) {
		vio_used = updateVioInput(now);
	}

	if (!vio_used) {
		// VIO disabled, stale or rejected: fall back to GNSS, and from there
		// to pure dead reckoning (updateCorrection handles the transition).
		sensor_gps_s gps;

		if (_vehicle_gps_position_sub.update(&gps)) {
			updateGnssInput(gps, now);
		}

		// Without VIO there is no trusted yaw quaternion; let EKF2 fall back
		// to the magnetometer / its existing yaw alignment.
		_vio_q_valid = false;
	}

	// Push the configured start point to the EKF as the global origin (retry a few
	// times, the command is shared with commander/mavlink publishers).
	//
	// Two triggers: the initial boot-time push (only while GNSS is still unusable, a
	// good GPS origin must not be shifted), and an explicit parameter change. The
	// second one has to work WITH GNSS locked — that is the normal ground-station
	// case ("this origin is 13 km off, fix it"), and refusing to re-push there leaves
	// the operator with a button that does nothing.
	if (_param_imu_nav_orgn.get() != 0) {
		const float org_lat = _param_imu_nav_lat.get();
		const float org_lon = _param_imu_nav_lon.get();
		const float org_alt = _param_imu_nav_alt.get();

		if (!PX4_ISFINITE(_org_lat)) {
			// First evaluation after boot: adopt the configured values. Whether they
			// are pushed depends on _origin_force (set on activation) and on GNSS state.
			_org_lat = org_lat;
			_org_lon = org_lon;
			_org_alt = org_alt;

		} else if (fabsf(org_lat - _org_lat) > 1e-6f
			   || fabsf(org_lon - _org_lon) > 1e-6f
			   || fabsf(org_alt - _org_alt) > 0.5f) {
			_org_lat = org_lat;
			_org_lon = org_lon;
			_org_alt = org_alt;
			_origin_done = false;
			_origin_retries = 0;
			_origin_force = 5;   // a deliberate edit wins over the GNSS-locked guard
		}

		const bool allowed = (!_origin_done && _gnss_good_since == 0) || (_origin_force > 0);

		if (allowed && (_origin_sent == 0 || (now - _origin_sent) > 1_s)) {
			const bool sent = publishOrigin();
			_origin_sent = now;

			if (!sent) {
				// Parameters are unusable (still zero). Stop retrying, the warning above
				// tells the operator what to fix.
				_origin_done = true;
				_origin_force = 0;
				_origin_retries = 0;

			} else if (_origin_force > 0) {
				if (--_origin_force == 0) {
					_origin_done = true;
					_origin_retries = 0;
				}

			} else if (++_origin_retries >= 5) {
				_origin_done = true;
			}
		}
	}

	// Close the loop on the origin: EKF2 acknowledges the command, and then publishes
	// the origin it is really using in vehicle_local_position. Logging both is the
	// difference between "I sent it" and "it took effect" — and the mismatch check is
	// what turns a silently ignored origin (the reason the mode buttons look dead)
	// into a visible error.
	{
		vehicle_command_ack_s ack;

		while (_vehicle_command_ack_sub.update(&ack)) {
			if (ack.command == vehicle_command_s::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN) {
				if (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) {
					PX4_INFO("EKF accepted the new origin");

				} else {
					PX4_ERR("EKF rejected the new origin (result %d)", (int)ack.result);
				}
			}
		}

		vehicle_local_position_s lp;

		if (_vehicle_local_position_sub.update(&lp)) {
			const bool ekf_ref_valid = PX4_ISFINITE(lp.ref_lat) && PX4_ISFINITE(lp.ref_lon);

			// Only record and print a *valid* EKF origin. Storing NAN would make
			// PX4_ISFINITE(_ekf_ref_lat) false forever, so the change detector below
			// would fire every cycle (observed: 800+ identical log lines per flight).
			if (ekf_ref_valid
			    && (!PX4_ISFINITE(_ekf_ref_lat)
				|| fabs(_ekf_ref_lat - lp.ref_lat) > 1e-7
				|| fabs(_ekf_ref_lon - lp.ref_lon) > 1e-7)) {

				_ekf_ref_lat = lp.ref_lat;
				_ekf_ref_lon = lp.ref_lon;
				PX4_INFO("EKF origin in use: %.6f, %.6f (local z %.1f m)",
					 (double)lp.ref_lat, (double)lp.ref_lon, (double)lp.z);
			}

			// EKF has no origin at all: this is the state that breaks GPS handover
			// and leaves QGC without a vehicle icon. Report it once every 30 s with
			// the actual cause instead of spamming an INFO line at 100 Hz.
			if (!ekf_ref_valid && _param_imu_nav_en.get() != 0
			    && (_last_origin_nan_warn == 0 || (now - _last_origin_nan_warn) > 30_s)) {

				_last_origin_nan_warn = now;
				PX4_ERR("EKF origin invalid (nan): set IMU_NAV_LAT/LON/ALT at the launch point and reboot");
			}

			// Parameters and EKF disagree by more than ~20 m: the push did not take.
			// Use ekf_ref_valid so a NAN ref is handled by the dedicated warning above
			// instead of being silently skipped (fabs(NAN) > x is always false).
			if (ekf_ref_valid && _param_imu_nav_orgn.get() != 0 && _origin_force == 0
			    && PX4_ISFINITE(_org_lat) && fabs(lp.ref_lat - (double)_org_lat) > 2e-4) {

				if (_last_ref_mismatch == 0 || (now - _last_ref_mismatch) > 30_s) {
					_last_ref_mismatch = now;
					PX4_ERR("EKF origin %.6f/%.6f != IMU_NAV_LAT/LON %.6f/%.6f: origin not applied",
						(double)lp.ref_lat, (double)lp.ref_lon, (double)_org_lat, (double)_org_lon);
				}
			}
		}
	}

	vehicle_attitude_s attitude;

	if (_vehicle_attitude_sub.update(&attitude)) {
		_q = matrix::Quatf(attitude.q);
		_attitude_valid = PX4_ISFINITE(attitude.q[0]) && PX4_ISFINITE(attitude.q[1])
				  && PX4_ISFINITE(attitude.q[2]) && PX4_ISFINITE(attitude.q[3]);
	}

	// Ground contact decides whether the ZUPT may ignore the (possibly already
	// drifted) velocity: on the ground the velocity is known to be zero.
	vehicle_land_detected_s land;

	if (_vehicle_land_detected_sub.update(&land)) {
		_landed = land.landed;
	}

	// Thrust backstop: zero thrust means the vehicle cannot be flying, whatever the
	// land detector believes. Kept conservative — until the topic has been seen once
	// this stays false, so a missing publisher never zeroes the velocity in flight.
	vehicle_thrust_setpoint_s thrust;

	if (_vehicle_thrust_setpoint_sub.update(&thrust)) {
		_thrust_valid = true;
		_thrust_up = -thrust.xyz[2];                   // NED: upward is -z
		_thrust_low = _thrust_up < kThrustLow;
	}

	// Optional RC switch (IMU_NAV_RCCH): high enables the GNSS handover, low keeps
	// pure dead reckoning, so the pilot can "save" a drifting flight by flicking it.
	// On RC loss the handover is allowed — a GNSS fix beats a drifting integrator.
	const int rc_ch = _param_imu_nav_rcch.get();

	if (rc_ch >= 1 && rc_ch <= 18) {
		input_rc_s rc;

		if (_input_rc_sub.update(&rc)) {
			const bool allow = (rc.rc_lost != 0) || (rc.values[rc_ch - 1] > kRcEnablePwm);

			if (allow != _rc_allow) {
				_rc_allow = allow;
				PX4_INFO("GNSS handover %s by RC channel %d", allow ? "enabled" : "disabled", rc_ch);
			}
		}

	} else if (!_rc_allow) {
		_rc_allow = true;
	}

	sensor_combined_s sc{};

	if (_sensor_combined_sub.copy(&sc)) {
		integrate(sc, now);
	}

	// Ground report: while parked, print the learned bias and how far the dead
	// reckoning has crept. This is the quickest way to judge whether the attitude /
	// accelerometer calibration is good enough, without flying: a healthy vehicle
	// sits well below 0.05 m/s^2.
	if (_landed && _zupt_locked && (_last_report == 0 || (now - _last_report) > 20_s)) {
		_last_report = now;
		const float tilt_deg = math::degrees(asinf(math::constrain(_accel_bias.norm() / kGravity, -1.f, 1.f)));
		PX4_INFO("on ground: bias %+.3f %+.3f m/s^2 (~%.1f deg tilt error), drift %.2f m",
			 (double)_accel_bias(0), (double)_accel_bias(1), (double)tilt_deg,
			 (double)_pos.xy().norm());
	}

	// Ramp the correction offset towards the GNSS solution (or back to zero) and
	// derive what we publish from it. The ramp is acceleration limited, so even a
	// huge drift is absorbed as a slow, flyable motion.
	const float run_dt = _last_run == 0 ? 0.f
			    : math::constrain((now - _last_run) * 1e-6f, 0.f, 0.05f);
	_last_run = now;

	updateCorrection(run_dt, now);

	// Live drift report: while pure dead reckoning is published and a GNSS solution
	// exists as truth, print how far the dead reckoning has diverged. This turns a
	// normal test flight into a measurement, no post-processing needed.
	if (_gnss_ok && _mode == GnssMode::Dr
	    && (_last_drift_report == 0 || (now - _last_drift_report) > 5_s)) {

		_last_drift_report = now;
		const float d_n = _pub_pos(0) - _gnss_ned(0);
		const float d_e = _pub_pos(1) - _gnss_ned(1);

		PX4_INFO("DR drift %.1f m (N%+.1f E%+.1f) after %.0f s of integration",
			 (double)sqrtf(d_n * d_n + d_e * d_e), (double)d_n, (double)d_e,
			 (double)_moving_time);
	}

	if (_last_pub == 0 || (now - _last_pub) >= kPubInterval) {
		publishOdometry(now, sc.timestamp, _pub_pos);
	}
}

int ImuNav::task_spawn(int argc, char *argv[])
{
	ImuNav *instance = new ImuNav();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int ImuNav::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int ImuNav::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
GPS-denied bootstrap navigation.

Integrates the IMU (rotating the accelerometer into NED with the EKF attitude)
into a local horizontal position and publishes it as `vehicle_odometry`, so
EKF2 fuses it as an external-vision position source. The starting point comes
from IMU_NAV_LAT/LON/ALT and is also pushed to the EKF as the global origin.

When a usable GNSS fix is available the published position is corrected onto the
GNSS solution by ramping a position offset with a bounded acceleration (see
IMU_NAV_CRATE), so even a large dead-reckoning drift is taken up as a slow,
flyable motion rather than a step that the controller would have to chase. After
that the module tracks GNSS while re-anchoring the dead reckoning to it, so
losing GNSS continues from the last good position without a jump.

Altitude is deliberately NOT provided by this module: pure inertial height
drifts within seconds, so height keeps coming from the barometer.

Requires IMU_NAV_EN = 1 and EKF2_EV_CTRL = 1 (horizontal position only).

Set IMU_NAV_GPS = 0 to ignore GNSS completely: the handover never happens and
the published position stays pure dead reckoning for the whole flight. To also
stop EKF2 from fusing GNSS, set EKF2_GPS_CTRL = 0 and COM_ARM_WO_GPS = 1.

### Examples
imu_nav start
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("imu_nav", "module");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int imu_nav_main(int argc, char *argv[])
{
	return ImuNav::main(argc, argv);
}
