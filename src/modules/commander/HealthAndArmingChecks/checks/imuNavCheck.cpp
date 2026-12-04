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

#include "imuNavCheck.hpp"

// mavlink_log_critical() is already included via Common.hpp -> systemlib/mavlink_log.h,
// consistent with all other checks. No explicit include needed here.

void ImuNavChecks::checkAndReport(const Context &context, Report &reporter)
{
	// 标准 PX4 / 未启用惯导模块时完全不检查，避免影响其他用户。
	if (_param_imu_nav_en.get() == 0) {
		return;
	}

	const double origin_lat = (double)_param_imu_nav_lat.get();
	const double origin_lon = (double)_param_imu_nav_lon.get();

	// 情况一：原点参数被清零（刷固件、参数重置、误操作）。
	// 这时 imu_nav 用 lat0=0 把 GPS 经纬度当米换算，得到上千万米的假偏移，
	// GPS 接管被 2 km 上限拒绝，飞行器全程纯惯导漂移，且没有全局位置。
	if (!PX4_ISFINITE(origin_lat) || !PX4_ISFINITE(origin_lon)
	    || (fabs(origin_lat) < 1e-6 && fabs(origin_lon) < 1e-6)) {

		/* EVENT
		 * @description
		 * IMU_NAV is enabled but the launch origin is unset. Set IMU_NAV_LAT/LON/ALT
		 * to the launch point before arming, otherwise GPS handover is refused and
		 * the vehicle will drift on dead reckoning only.
		 */
		reporter.armingCheckFailure(NavModes::All, health_component_t::system,
					    events::ID("check_imu_nav_origin_unset"),
					    events::Log::Error, "IMU nav origin unset (IMU_NAV_LAT/LON = 0)");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(),
					     "Preflight Fail: IMU nav origin unset, set IMU_NAV_LAT/LON/ALT");
		}

		return;
	}

	// 情况二：参数有效，但 EKF 实际用的原点仍然是 nan/0（推送没生效、
	// 被其他源覆盖、或刚上电还没收到）。这时全局位置无效，QGC 上没有飞机图标。
	if (_param_imu_nav_orgn.get() != 0) {
		vehicle_local_position_s lpos;

		if (_vehicle_local_position_sub.copy(&lpos)) {
			if (!PX4_ISFINITE((double)lpos.ref_lat) || !PX4_ISFINITE((double)lpos.ref_lon)
			    || (fabs((double)lpos.ref_lat) < 1e-6 && fabs((double)lpos.ref_lon) < 1e-6)) {

				/* EVENT
				 * @description
				 * IMU_NAV origin parameters are set, but EKF2 has not adopted the origin.
				 * Re-apply the origin from the ground station or reboot the flight controller.
				 */
				reporter.armingCheckFailure(NavModes::All, health_component_t::system,
							    events::ID("check_imu_nav_origin_not_applied"),
							    events::Log::Error, "IMU nav origin not applied by EKF (ref lat/lon invalid)");

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(),
							     "Preflight Fail: EKF origin invalid, re-apply IMU nav origin");
				}
			}
		}
	}
}
