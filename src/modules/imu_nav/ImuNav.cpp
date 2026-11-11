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
	_gnss_good_since = 0;
	_blend_start = 0;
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
	_active = true;
	++_reset_counter;

	PX4_INFO("GPS-denied navigation enabled, origin %.7f %.7f %.1f m MSL",
		 (double)_param_imu_nav_lat.get(), (double)_param_imu_nav_lon.get(),
		 (double)_param_imu_nav_alt.get());
}

void
ImuNav::deactivate()
{
	_pos.zero();
	_vel.zero();
	_last_accel = 0;
	_still_since = 0;
	_zupt_locked = false;
	_active = false;

	PX4_INFO("GPS-denied navigation disabled");
}

void
ImuNav::rezeroAtLaunch()
{
	// Deadline everything on the launch point: the vehicle must be at rest, still in
	// pure dead reckoning (no GNSS solution being tracked) and GNSS must not be usable,
	// otherwise re-zeroing would fight a good fix.
	if (!_zupt_locked || (_mode != GnssMode::Dr) || (_gnss_good_since != 0)) {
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

void
ImuNav::publishOrigin()
{
	vehicle_command_s cmd{};
	cmd.timestamp = hrt_absolute_time();
	cmd.command = vehicle_command_s::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN;
	cmd.param5 = (double)_param_imu_nav_lat.get();
	cmd.param6 = (double)_param_imu_nav_lon.get();
	cmd.param7 = (double)_param_imu_nav_alt.get();
	cmd.target_system = 1;
	cmd.target_component = 1;
	cmd.source_system = 1;
	cmd.source_component = 1;
	cmd.confirmation = 0;
	cmd.from_external = false;

	_vehicle_command_pub.publish(cmd);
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
	const matrix::Vector3f accel_ned = _q.rotateVector(accel_body) + matrix::Vector3f(0.f, 0.f, kGravity);

	// ---- zero velocity update ----
	const bool gyro_quiet = gyro_body.norm() < kZuptGyroMax;
	const bool accel_quiet = fabsf(accel_body.norm() - kGravity) < kZuptAccelTol;
	const bool still = gyro_quiet && accel_quiet && (_vel.norm() < kZuptVelMax);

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

	_vel += accel_ned * dt;
	_vel *= (1.f - dt / kVelDampingTau);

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
	// Reject jamming/spoofing outright: relaying a spoofed fix as odometry would
	// make the EKF follow it, which is worse than dead reckoning.
	const bool spoofed = (gps.spoofing_state == sensor_gps_s::SPOOFING_STATE_INDICATED)
			     || (gps.spoofing_state == sensor_gps_s::SPOOFING_STATE_MULTIPLE);

	const bool gps_good = (gps.fix_type >= 3) && (gps.satellites_used >= 8)
			      && PX4_ISFINITE(gps.eph) && (gps.eph < 5.f)
			      && !spoofed;

	if (!gps_good) {
		_gnss_good_since = 0;
		_gnss_ok = false;
		return;
	}

	const double lat0 = (double)_param_imu_nav_lat.get();
	const double lon0 = (double)_param_imu_nav_lon.get();

	const float north = (float)((gps.latitude_deg - lat0) * 111320.0);
	const float east = (float)((gps.longitude_deg - lon0) * 111320.0
				   * cos(math::radians((float)lat0)));

	if (!PX4_ISFINITE(north) || !PX4_ISFINITE(east)) {
		_gnss_good_since = 0;
		_gnss_ok = false;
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
}

void
ImuNav::updateCorrection(float dt, hrt_abstime now)
{
	const float blend_time = math::max(_param_imu_nav_blnd.get(), 1.f);
	const float max_rate = math::max(_param_imu_nav_crate.get(), 0.1f);

	const bool want_gnss = _gnss_ok && _gnss_good_since != 0
			       && (now - _gnss_good_since) > 2_s;

	if (_mode == GnssMode::Track) {
		if (!_gnss_ok) {
			// GNSS lost: the dead reckoning sits on the last good position, so just
			// continue from there. _corr is already zero in Track.
			_mode = GnssMode::Dr;
			_gnss_good_since = 0;
			_corr.zero();
			_corr_speed = 0.f;
			PX4_WARN("GNSS lost, falling back to dead reckoning");

		} else {
			_pub_pos = _gnss_ned;
			_pos = _gnss_ned;

			if (_gnss_vel.isAllFinite()) {
				_vel = _gnss_vel;
			}

			_corr.zero();
			_corr_speed = 0.f;
			_moving_time = 0.f;
		}

		return;
	}

	// ---- Dr / Blend: ramp the offset towards its target ----
	matrix::Vector3f corr_target{};

	if (want_gnss) {
		corr_target = _gnss_ned - _pos;

		if (_mode == GnssMode::Dr) {
			_mode = GnssMode::Blend;
			_blend_start = now;
			_corr_speed = 0.f;

			PX4_INFO("GNSS takeover started: offset %.1f m, ramping at %.2f m/s (%+.1f, %+.1f)",
				 (double)corr_target.norm(), (double)max_rate,
				 (double)corr_target(0), (double)corr_target(1));
		}
	}

	const matrix::Vector3f err = corr_target - _corr;
	const float dist = err.norm();

	if (dist > 1e-3f) {
		// Speed builds up with bounded acceleration: no matter how large the drift,
		// the correction never turns into a step the controller would chase.
		_corr_speed = math::min(_corr_speed + kMaxCorrAccel * dt, max_rate);
		const float step = math::min(dist, _corr_speed * dt);
		_corr += err.normalized() * step;

	} else {
		_corr = corr_target;
		_corr_speed = 0.f;
	}

	_pub_pos = _pos + _corr;

	if (_mode != GnssMode::Blend) {
		return;
	}

	if (!want_gnss) {
		// Fix dropped mid-ramp: keep decaying the offset back to the dead reckoning
		_mode = GnssMode::Dr;
		return;
	}

	if (dist < 0.2f && (now - _blend_start) > (hrt_abstime)(blend_time * 1e6f)) {
		_mode = GnssMode::Track;
		_corr.zero();
		_corr_speed = 0.f;
		_pos = _gnss_ned;
		_pub_pos = _gnss_ned;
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

	// Orientation is not provided: EKF2_EV_CTRL must not enable the yaw bit
	odom.q[0] = NAN;
	odom.q[1] = NAN;
	odom.q[2] = NAN;
	odom.q[3] = NAN;

	odom.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
	odom.velocity[0] = _vel(0);
	odom.velocity[1] = _vel(1);
	odom.velocity[2] = 0.f;

	odom.angular_velocity[0] = NAN;
	odom.angular_velocity[1] = NAN;
	odom.angular_velocity[2] = NAN;

	// Dead reckoning accuracy degrades roughly as 0.5*b*t^2 of *moving* time. While
	// the vehicle is stationary the ZUPT keeps the position pinned, so the reported
	// variance stays small and EKF2 keeps trusting it until launch.
	float horiz_var;

	if (_mode == GnssMode::Dr) {
		horiz_var = math::constrain(1.f + 0.05f * _moving_time * _moving_time, 1.f, 400.f);

	} else {
		// While blending or tracking GNSS the published position is trustworthy:
		// keep the variance small so EKF2 actually follows it instead of ignoring
		// it and then snapping onto the raw GNSS fix (which shows up as a reset).
		horiz_var = 1.0f;
	}

	odom.position_variance[0] = horiz_var;
	odom.position_variance[1] = horiz_var;
	odom.position_variance[2] = 100.f;

	odom.orientation_variance[0] = NAN;
	odom.orientation_variance[1] = NAN;
	odom.orientation_variance[2] = NAN;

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

	// Track the GNSS solution as a candidate position source. This does not change
	// what we publish, it only keeps _gnss_ned/_gnss_ok up to date.
	sensor_gps_s gps;

	if (_vehicle_gps_position_sub.update(&gps)) {
		updateGnssInput(gps, now);
	}

	// Push the configured start point to the EKF as the global origin (retry a few
	// times, the command is shared with commander/mavlink publishers). Skipped when
	// GNSS is already usable, otherwise we would shift a perfectly good GPS origin.
	if (_param_imu_nav_orgn.get() != 0 && !_origin_done && _gnss_good_since == 0) {
		if (_origin_sent == 0 || (now - _origin_sent) > 1_s) {
			publishOrigin();
			_origin_sent = now;

			if (++_origin_retries >= 5) {
				_origin_done = true;
			}
		}
	}

	vehicle_attitude_s attitude;

	if (_vehicle_attitude_sub.update(&attitude)) {
		_q = matrix::Quatf(attitude.q);
		_attitude_valid = PX4_ISFINITE(attitude.q[0]) && PX4_ISFINITE(attitude.q[1])
				  && PX4_ISFINITE(attitude.q[2]) && PX4_ISFINITE(attitude.q[3]);
	}

	sensor_combined_s sc{};

	if (_sensor_combined_sub.copy(&sc)) {
		integrate(sc, now);
	}

	// Ramp the correction offset towards the GNSS solution (or back to zero) and
	// derive what we publish from it. The ramp is acceleration limited, so even a
	// huge drift is absorbed as a slow, flyable motion.
	const float run_dt = _last_run == 0 ? 0.f
			    : math::constrain((now - _last_run) * 1e-6f, 0.f, 0.05f);
	_last_run = now;

	updateCorrection(run_dt, now);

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
