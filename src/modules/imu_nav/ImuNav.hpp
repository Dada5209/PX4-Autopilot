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
 * GPS-denied bootstrap navigation.
 *
 * At power-on inside a tube there is no GNSS fix. This module integrates the
 * IMU (using the EKF attitude, which is already available without GNSS) into a
 * local NED position and publishes it as `vehicle_odometry`, so that EKF2 can
 * fuse it as an external-vision horizontal position source.
 *
 * The starting point (lat/lon/alt) comes from parameters and is also pushed to
 * the EKF as the global origin, so `vehicle_global_position` (and therefore the
 * follow-target logic) works before the first GNSS fix.
 *
 * It deliberately does NOT provide a vertical position: pure inertial altitude
 * drifts within seconds. Height keeps coming from the barometer, so EKF2 must
 * be configured with EKF2_EV_CTRL bit 0 only (horizontal position).
 */

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_status.h>

#include <lib/matrix/matrix/math.hpp>

using namespace time_literals;

class ImuNav : public ModuleBase<ImuNav>, public ModuleParams, public px4::WorkItem
{
public:
	ImuNav();
	~ImuNav() override = default;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	void parameters_updated();
	void activate();
	void deactivate();
	void publishOrigin();
	void integrate(const sensor_combined_s &sc, hrt_abstime now);
	void publishOdometry(hrt_abstime now, hrt_abstime sample_time, const matrix::Vector3f &pos);
	void updateGnssInput(const sensor_gps_s &gps, hrt_abstime now);
	void updateCorrection(float dt, hrt_abstime now);
	// Re-zero the dead reckoning at arming time, so the launch point becomes the
	// local origin instead of wherever the vehicle happened to be powered on.
	void rezeroAtLaunch();

	uORB::SubscriptionCallbackWorkItem _sensor_combined_sub{this, ORB_ID(sensor_combined)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_gps_position_sub{ORB_ID(vehicle_gps_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// EKF2 subscribes to the EV input on `vehicle_visual_odometry` (see EKF2.hpp),
	// NOT on `vehicle_odometry` (which EKF2 itself publishes as its output).
	uORB::Publication<vehicle_odometry_s> _vehicle_odometry_pub{ORB_ID(vehicle_visual_odometry)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::IMU_NAV_EN>)   _param_imu_nav_en,
		(ParamInt<px4::params::IMU_NAV_ORGN>) _param_imu_nav_orgn,
		(ParamInt<px4::params::IMU_NAV_ZUPT>) _param_imu_nav_zupt,
		(ParamInt<px4::params::IMU_NAV_ARMZ>) _param_imu_nav_armz,
		(ParamFloat<px4::params::IMU_NAV_BLND>) _param_imu_nav_blnd,
		(ParamFloat<px4::params::IMU_NAV_CRATE>) _param_imu_nav_crate,
		(ParamFloat<px4::params::IMU_NAV_LAT>) _param_imu_nav_lat,
		(ParamFloat<px4::params::IMU_NAV_LON>) _param_imu_nav_lon,
		(ParamFloat<px4::params::IMU_NAV_ALT>) _param_imu_nav_alt
	)

	static constexpr float kGravity = 9.80665f;

	// Zero-velocity detection thresholds
	static constexpr float kZuptAccelTol  = 0.35f;   // m/s^2 deviation from 1 g
	static constexpr float kZuptGyroMax   = 0.06f;   // rad/s
	static constexpr float kZuptVelMax    = 0.40f;   // m/s
	static constexpr hrt_abstime kZuptHoldTime = 500_ms;

	static constexpr float kVelDampingTau = 3000.f;  // s, extremely slow decay
	static constexpr float kPosClampM     = 100.f;   // m, anti-divergence

	// Time constant with which the accumulated "moving time" (and therefore the
	// reported position variance) recovers while the vehicle is parked. Keeping the
	// position pinned by the ZUPT means the uncertainty genuinely stops growing.
	static constexpr float kMovingTimeDecayTau = 10.f;  // s

	// The correction from the dead-reckoned position onto GNSS is applied as a
	// position offset that ramps up in speed with a bounded acceleration, so even a
	// large drift is absorbed as a slow, flyable motion instead of a step that
	// would make the position controller slam the vehicle.
	static constexpr float kMaxCorrAccel = 0.3f;     // m/s^2

	// Publish rate for the odometry message
	static constexpr hrt_abstime kPubInterval = 20_ms;

	bool _active{false};
	bool _attitude_valid{false};
	bool _origin_done{false};
	bool _was_armed{false};
	// True once the vehicle has been detected as stationary long enough for the ZUPT
	// to pin the velocity. Only then is it safe to zero the dead reckoning on arming.
	bool _zupt_locked{false};
	uint8_t _origin_retries{0};
	uint8_t _reset_counter{0};

	// GNSS handover state machine:
	//   Dr    - pure dead reckoning, published as-is
	//   Blend - sliding from the dead-reckoned position onto the GNSS solution
	//   Track - following GNSS, with the dead reckoning continuously re-anchored
	//           to it, so losing GNSS falls back to Dr without a position step
	enum class GnssMode { Dr, Blend, Track };
	GnssMode _mode{GnssMode::Dr};

	bool _gnss_ok{false};
	matrix::Vector3f _gnss_ned{};
	matrix::Vector3f _gnss_vel{};

	hrt_abstime _last_accel{0};
	hrt_abstime _last_pub{0};
	hrt_abstime _still_since{0};
	hrt_abstime _origin_sent{0};
	hrt_abstime _gnss_good_since{0};
	hrt_abstime _blend_start{0};
	hrt_abstime _last_run{0};

	// Offset between the dead-reckoned position and what we actually publish.
	// _pub_pos = _pos + _corr. Ramping _corr instead of snapping it is what makes
	// the GNSS takeover smooth.
	matrix::Vector3f _corr{};
	float _corr_speed{0.f};

	matrix::Vector3f _pub_pos{};

	// Time spent actually moving (seconds). The reported variance grows with this
	// instead of wall-clock time: while the vehicle sits still the ZUPT keeps the
	// position pinned, so there is no reason to declare it less accurate.
	float _moving_time{0.f};

	matrix::Quatf _q{};              // body -> NED, from EKF attitude
	matrix::Vector3f _pos{};         // local NED, origin = IMU_NAV_LAT/LON/ALT
	matrix::Vector3f _vel{};         // local NED, m/s
};
