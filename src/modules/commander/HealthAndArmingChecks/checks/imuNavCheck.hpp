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

#pragma once

#include "../Common.hpp"

#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_local_position.h>

/**
 * imu_nav 原点有效性解锁检查。
 *
 * IMU_NAV_EN=1 时，GPS 接管、EV 位置、全局坐标全部依赖 IMU_NAV_LAT/LON 与
 * EKF 实际采用的原点一致。刷固件/参数清零会把 LAT/LON 变成 0，飞控会算出
 * 一万多公里的假偏移并拒绝接管，表现就是"有 30 颗星还一直飘"。
 * 这个检查在解锁前把该状态变成显式的 Preflight Fail，而不是让人带病起飞。
 *
 * IMU_NAV_EN=0（标准 PX4、不用惯导模块）时完全不检查，零影响。
 */
class ImuNavChecks : public HealthAndArmingCheckBase
{
public:
	ImuNavChecks() = default;
	~ImuNavChecks() = default;

	void checkAndReport(const Context &context, Report &reporter) override;

private:
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};

	DEFINE_PARAMETERS_CUSTOM_PARENT(HealthAndArmingCheckBase,
					(ParamInt<px4::params::IMU_NAV_EN>)   _param_imu_nav_en,
					(ParamInt<px4::params::IMU_NAV_ORGN>) _param_imu_nav_orgn,
					(ParamFloat<px4::params::IMU_NAV_LAT>) _param_imu_nav_lat,
					(ParamFloat<px4::params::IMU_NAV_LON>) _param_imu_nav_lon
				       )
};
