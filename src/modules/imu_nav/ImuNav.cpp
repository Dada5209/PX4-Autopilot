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
	_active = false;

	PX4_INFO("GPS-denied navigation disabled");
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

	if (_still_since != 0 && (now - _still_since) > kZuptHoldTime) {
		// Stationary for long enough: pin the velocity, this is what stops the
		// slow creep while sitting in the tube before launch.
		_vel.zero();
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
ImuNav::startBlend(hrt_abstime now)
{
	_blend_from = _pub_pos;
	_blend_to = _gnss_ned;
	_blend_start = now;
	_blend_step = now;
	_mode = GnssMode::Blend;

	PX4_INFO("GNSS handover started: DR (%.1f, %.1f) -> GNSS (%.1f, %.1f) over %.1f s",
		 (double)_blend_from(0), (double)_blend_from(1),
		 (double)_blend_to(0), (double)_blend_to(1),
		 (double)_param_imu_nav_blnd.get());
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

	// Decide what to publish:
	//   Dr    - the dead-reckoned position
	//   Blend - interpolate from the dead-reckoned position onto GNSS
	//   Track - follow GNSS, and keep re-anchoring the dead reckoning to it so a
	//           later GNSS loss falls back to Dr with no position step and no
	//           moment where the EKF has no horizontal position source at all
	const float blend_time = math::max(_param_imu_nav_blnd.get(), 0.5f);

	switch (_mode) {
	case GnssMode::Dr:
		_pub_pos = _pos;

		// Start blending once the fix has been usable for a moment
		if (_gnss_ok && _gnss_good_since != 0 && (now - _gnss_good_since) > 2_s) {
			startBlend(now);
		}

		break;

	case GnssMode::Blend: {
		if (!_gnss_ok) {
			// Fix dropped mid-blend: go back to pure dead reckoning (still anchored
			// at the last blended point, so no step)
			_mode = GnssMode::Dr;
			_pub_pos = _pos;
			break;
		}

		_blend_to = _gnss_ned; // keep the target live while sliding
		const float s = math::constrain((now - _blend_start) * 1e-6f / blend_time, 0.f, 1.f);
		matrix::Vector3f target = _blend_from + (_blend_to - _blend_from) * s;

		// Rate limit the slide: a 10 m drift corrected in 5 s would look like a
		// 2 m/s jump to the EKF and trigger a position reset. Better to take longer.
		const float step_dt = math::constrain((now - _blend_step) * 1e-6f, 0.f, 0.05f);
		_blend_step = now;

		const matrix::Vector3f delta = target - _pub_pos;

		if (delta.norm() > kMaxCorrRate * step_dt) {
			target = _pub_pos + delta.normalized() * (kMaxCorrRate * step_dt);
		}

		_pub_pos = target;

		if (s >= 1.f && (_blend_to - _pub_pos).norm() < 0.2f) {
			_mode = GnssMode::Track;
			_pos = _gnss_ned;
			_moving_time = 0.f;
			PX4_INFO("GNSS handover complete, tracking GNSS (DR re-anchored)");
		}

		break;
	}

	case GnssMode::Track:
		if (_gnss_ok) {
			_pub_pos = _gnss_ned;
			_pos = _gnss_ned;

			if (_gnss_vel.isAllFinite()) {
				_vel = _gnss_vel;
			}

			_moving_time = 0.f;

		} else {
			// GNSS lost: the dead reckoning is already sitting on the last good
			// position, so just continue from there
			_mode = GnssMode::Dr;
			_gnss_good_since = 0;
			_pub_pos = _pos;
			PX4_WARN("GNSS lost, falling back to dead reckoning");
		}

		break;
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

When a usable GNSS fix is available the published position is blended onto the
GNSS solution over IMU_NAV_BLND seconds, then the module keeps tracking GNSS
while re-anchoring the dead reckoning to it. If GNSS is lost again the vehicle
continues from the last good position without any jump, and the EKF never loses
its horizontal position source.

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
