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
 * GPS-denied navigation (IMU dead reckoning) enable
 *
 * When enabled, the imu_nav module integrates the IMU into a local horizontal
 * position and publishes it as external odometry, so that position control and
 * the follow-target mode work before the first GNSS fix. Requires
 * EKF2_EV_CTRL = 1 (horizontal position only). Height is never taken from the
 * dead reckoning: it keeps coming from the barometer.
 *
 * @group IMU Nav
 * @value 0 Disabled
 * @value 1 Enabled
 * @reboot_required true
 */
PARAM_DEFINE_INT32(IMU_NAV_EN, 0);

/**
 * GPS-denied navigation start latitude
 *
 * Latitude of the launch point, used as the local NED origin. Only read when
 * IMU_NAV_EN is set.
 *
 * @group IMU Nav
 * @min -90
 * @max 90
 * @decimal 7
 * @increment 0.0000001
 */
PARAM_DEFINE_FLOAT(IMU_NAV_LAT, 0.0f);

/**
 * GPS-denied navigation start longitude
 *
 * Longitude of the launch point, used as the local NED origin.
 *
 * @group IMU Nav
 * @min -180
 * @max 180
 * @decimal 7
 * @increment 0.0000001
 */
PARAM_DEFINE_FLOAT(IMU_NAV_LON, 0.0f);

/**
 * GPS-denied navigation start altitude
 *
 * Altitude of the launch point above mean sea level. Also used as the EKF
 * reference altitude, so it should match the map value at the launch site.
 *
 * @group IMU Nav
 * @min -500
 * @max 10000
 * @unit m
 * @decimal 1
 * @increment 0.1
 */
PARAM_DEFINE_FLOAT(IMU_NAV_ALT, 0.0f);

/**
 * Push the start point to the EKF as global origin
 *
 * Sends VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN with IMU_NAV_LAT/LON/ALT at startup so
 * that global position (and the follow-target logic) is valid without GNSS.
 *
 * Keep this enabled: the GNSS handover assumes the EKF local frame origin is the
 * same point as IMU_NAV_LAT/LON. If another source sets a different origin, the
 * dead-reckoned and GNSS positions would be expressed in different frames.
 *
 * @group IMU Nav
 * @value 0 Do not set
 * @value 1 Set origin at startup
 * @reboot_required true
 */
PARAM_DEFINE_INT32(IMU_NAV_ORGN, 1);

/**
 * Zero velocity update
 *
 * When the IMU reports no rotation, an acceleration magnitude close to 1 g and
 * a small velocity for 0.5 s, the integrated velocity is pinned to zero. This
 * is what keeps the position from creeping while the vehicle sits in the tube.
 * Disable only for debugging.
 *
 * @group IMU Nav
 * @value 0 Disabled
 * @value 1 Enabled
 */
PARAM_DEFINE_INT32(IMU_NAV_ZUPT, 1);

/**
 * GPS handover blend time
 *
 * When a usable GNSS fix has been stable for 2 seconds, the published position
 * is slid from the dead-reckoned one onto the GNSS solution over this time.
 * Sliding instead of switching keeps the EKF from seeing a position step, so no
 * innovation gate is tripped and the takeover is smooth.
 *
 * @group IMU Nav
 * @unit s
 * @min 0.5
 * @max 30
 * @decimal 1
 * @increment 0.5
 */
PARAM_DEFINE_FLOAT(IMU_NAV_BLND, 5.0f);
