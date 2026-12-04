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
 */
PARAM_DEFINE_INT32(IMU_NAV_EN, 1);

/**
 * Allow handover to GNSS
 *
 * When enabled, a usable GNSS fix is taken over smoothly (see IMU_NAV_BLND /
 * IMU_NAV_CRATE) and afterwards tracked, so the vehicle switches from dead
 * reckoning to GNSS without a position step.
 *
 * When disabled, GNSS is completely ignored by this module: the published
 * position stays pure dead reckoning for the whole flight, even if a perfect
 * fix is available. This is the setting to use when testing drift, or when the
 * GNSS signal is suspect (jamming, spoofing, multipath) and must not be trusted
 * at all.
 *
 * Note: this only stops imu_nav from following GNSS. To also stop EKF2 from
 * fusing GNSS, additionally set EKF2_GPS_CTRL = 0 (and COM_ARM_WO_GPS = 1 so
 * arming is still allowed).
 *
 * @group IMU Nav
 * @value 0 Ignore GNSS (dead reckoning only)
 * @value 1 Hand over to GNSS when available
 */
PARAM_DEFINE_INT32(IMU_NAV_GPS, 1);

/**
 * External VIO (visual inertial odometry) source arbitration
 *
 * When enabled, imu_nav listens on `vehicle_vio_input` (fed by MAVLink
 * VISION_POSITION_ESTIMATE) and uses a healthy VIO pose as its primary position
 * observation. VIO drifts with travelled distance (~1%) instead of with time,
 * so it stays accurate far longer than pure dead reckoning. While VIO is
 * available the dead-reckoned solution is smoothly aligned onto it; when VIO
 * goes stale, reports a non-finite pose or an implausible jump, imu_nav falls
 * back to GNSS (if usable) and finally to pure dead reckoning, without a
 * position step and without interrupting the active mission.
 *
 * imu_nav stays the ONLY publisher of `vehicle_visual_odometry` in this mode,
 * so EKF2 never sees two competing sources. Use EKF2_EV_CTRL = 9 to fuse both
 * the VIO position and its yaw quaternion; that also removes the dependency on
 * a magnetometer disturbed by a magnetic GPS mount (pair with
 * COM_ARM_MAG_STR = 0 to stop the pre-arm mag check blocking arming).
 *
 * The VIO position frame is aligned to the dead-reckoned NED frame the first
 * time a valid pose is received, so no manual offset calibration is needed.
 *
 * @group IMU Nav
 * @value 0 Disabled (VIO ignored)
 * @value 1 Enabled (VIO preferred, automatic fallback)
 */
PARAM_DEFINE_INT32(IMU_NAV_VIO, 1);

/**
 * Minimum VIO quality accepted by imu_nav
 *
 * MAVLink ODOMETRY / VISION_POSITION_ESTIMATE carry a quality figure (0-100).
 * A pose whose quality is below this value is discarded and imu_nav falls back
 * to GNSS / dead reckoning. A VIO that has lost tracking typically publishes
 * quality 0 while still sending finite but meaningless poses; accepting those
 * shows up as large position jumps in the estimator. Set to 0 to accept any
 * quality (legacy behaviour, for sources that never fill the field in).
 *
 * @group IMU Nav
 * @value 0 Accept any quality (no gate)
 * @value 1 Reject quality 0 (recommended)
 * @min 0
 * @max 100
 */
PARAM_DEFINE_INT32(IMU_NAV_VIO_QMIN, 1);

/**
 * Assumed accelerometer bias for the uncertainty model
 *
 * Lower bound on the horizontal acceleration error used to report the position
 * uncertainty: sigma = 0.5 * b * t^2. A larger value makes EKF2 stop trusting
 * the dead reckoning sooner, which is the safe direction — with a 0.02 m/s^2
 * bias the position error after 60 s is already ~36 m.
 *
 * The learned bias (IMU_NAV_ZUPT path) is used when it is larger than this.
 *
 * @group IMU Nav
 * @unit m/s^2
 * @min 0.005
 * @max 0.5
 * @decimal 3
 * @increment 0.005
 */
PARAM_DEFINE_FLOAT(IMU_NAV_BASSUM, 0.02f);

/**
 * RC channel that enables the GNSS handover in flight
 *
 * Lets the pilot decide at runtime whether the dead reckoning may be handed over
 * to GNSS: channel above 1500 us enables the handover, below keeps pure dead
 * reckoning. Set to 0 to disable (the handover then only follows IMU_NAV_GPS).
 *
 * This is a gate on top of IMU_NAV_GPS, not a replacement: with IMU_NAV_GPS = 0
 * the handover stays disabled whatever the channel does. On RC loss the handover
 * is allowed, because a GNSS fix is always better than a drifting dead reckoning.
 *
 * @group IMU Nav
 * @min 0
 * @max 18
 * @increment 1
 */
PARAM_DEFINE_INT32(IMU_NAV_RCCH, 0);

/**
 * Navigation source mode
 *
 * Single knob for a ground-station button: selects which source the published
 * position follows. Works together with IMU_NAV_GPS, which stays the master gate
 * (IMU_NAV_GPS = 0 forces dead reckoning whatever this is set to).
 *
 * 0 = Dead reckoning only, GNSS is never taken over (drift is visible).
 * 1 = Smooth handover: when a good fix is available the position is ramped onto
 *     GNSS at IMU_NAV_CRATE, then tracked. Normal operating mode.
 * 2 = GNSS priority: same handover but 4x faster, for "get me back on GPS now"
 *     after a long dead-reckoning phase. Still acceleration limited, but the
 *     aircraft will visibly move as the position is pulled back.
 *
 * @group IMU Nav
 * @value 0 Dead reckoning only
 * @value 1 Smooth handover (default)
 * @value 2 GNSS priority (fast handover)
 * @min 0
 * @max 2
 * @increment 1
 */
PARAM_DEFINE_INT32(IMU_NAV_MODE, 1);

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
 * Re-zero the dead reckoning when arming
 *
 * On the disarmed to armed transition, while the vehicle is confirmed stationary,
 * the integrated position and velocity are reset to zero and the EKF global origin
 * is re-issued. This makes the arming point the local origin instead of the point
 * where the vehicle was powered on, discarding any drift or displacement picked up
 * while carrying the vehicle into the tube. Requires the vehicle to be at rest, and
 * is skipped when a GNSS solution is already being tracked.
 *
 * Set to 0 when the vehicle is transported (for example on a moving car) between
 * power-on and launch: re-zeroing there would throw away the real displacement,
 * the published position would be short by that distance, and the GNSS handover
 * would have to recover it as one large jump. Arming while moving, or arming more
 * than 30 m from the power-on point, is skipped automatically with a warning.
 *
 * @group IMU Nav
 * @value 0 Disabled
 * @value 1 Re-zero at arming
 */
PARAM_DEFINE_INT32(IMU_NAV_ARMZ, 1);

/**
 * GPS handover blend time
 *
 * Minimum duration of the handover before the GNSS solution is fully taken over.
 * The correction itself is applied as a position offset that ramps up in speed
 * with a bounded acceleration, so the actual duration is longer when the dead
 * reckoning has drifted a long way. Use IMU_NAV_CRATE to cap the correction speed.
 *
 * @group IMU Nav
 * @unit s
 * @min 1.0
 * @max 30
 * @decimal 1
 * @increment 0.5
 */
PARAM_DEFINE_FLOAT(IMU_NAV_BLND, 5.0f);

/**
 * GPS handover maximum correction speed
 *
 * Upper bound on how fast the position may be corrected towards GNSS, in m/s.
 * The correction accelerates at a fixed 0.3 m/s^2 up to this speed, so a large
 * drift is absorbed as a slow, flyable motion instead of a sudden jump that the
 * position controller would have to chase. Keep this well below the vehicle's
 * comfortable cruise speed.
 *
 * @group IMU Nav
 * @unit m/s
 * @min 0.1
 * @max 3.0
 * @decimal 2
 * @increment 0.05
 */
PARAM_DEFINE_FLOAT(IMU_NAV_CRATE, 0.8f);

/**
 * GPS handover velocity feed-forward
 *
 * The handover correction is only a position offset, so on its own the published
 * position keeps moving at the dead-reckoning drift velocity. The position
 * controller then flies the vehicle at (drift velocity - correction speed), which
 * means a drift faster than IMU_NAV_CRATE can never be caught: raising the
 * correction speed only slows the runaway, it does not stop it.
 *
 * When enabled the correction also cancels the velocity *error*
 * (dead-reckoning velocity - GNSS velocity). The published position then moves at
 * the true velocity while the offset is taken up at IMU_NAV_CRATE, so the drift
 * velocity is removed first and the position is then pulled back at a bounded,
 * flyable speed - independent of how fast the dead reckoning was drifting.
 *
 * A genuine motion is not affected: while chasing a moving target the vehicle's
 * true velocity is in both terms and cancels out, only the drift error remains.
 * Requires a valid GNSS velocity (vel_ned_valid); otherwise it is skipped.
 *
 * @group IMU Nav
 * @min 0
 * @max 1
 * @value 0 Disabled (position offset only)
 * @value 1 Enabled (cancel the drift velocity error)
 */
PARAM_DEFINE_INT32(IMU_NAV_VFF, 1);

/**
 * GPS handover feed-forward limit
 *
 * Sanity clamp on the velocity error handled by IMU_NAV_VFF, in m/s. The
 * feed-forward does not raise the commanded speed - the published position still
 * closes at IMU_NAV_CRATE - it only decides how much drift velocity is
 * neutralised immediately. Anything above this limit is left to the normal
 * correction ramp. Raise it if a long GNSS outage can build up more drift.
 *
 * @group IMU Nav
 * @unit m/s
 * @min 1.0
 * @max 30.0
 * @decimal 1
 * @increment 0.5
 */
PARAM_DEFINE_FLOAT(IMU_NAV_VFFL, 12.0f);

/**
 * GPS handover feed-forward acceleration limit
 *
 * How fast the drift velocity may be cancelled, in m/s^2. The velocity error is a
 * vector: flying 35 m/s north while the dead reckoning believes 35 m/s north-east
 * leaves a 26 m/s error even though both speeds read 35, so the correction is
 * never small and its rate has to be bounded.
 *
 * Cancelling a 25 m/s error in 0.3 s would be ~80 m/s^2 - far beyond what the
 * airframe can do, and EKF2 sees it as a velocity step. This limit keeps the
 * estimate from being corrected faster than the vehicle could physically change
 * velocity. 6 m/s^2 cancels 27 m/s in about 4.5 s; 10-12 m/s^2 gives the 2-3 s
 * response at the cost of a more abrupt transient.
 *
 * Note this only limits how fast the *estimate* is corrected. The aircraft itself
 * still decelerates at MPC_ACC_HOR, whatever this is set to.
 *
 * @group IMU Nav
 * @unit m/s^2
 * @min 0.5
 * @max 30.0
 * @decimal 1
 * @increment 0.5
 */
PARAM_DEFINE_FLOAT(IMU_NAV_VFFA, 6.0f);

/**
 * GPS handover maximum closing speed
 *
 * Absolute ceiling for how fast the position is pulled back to GNSS, in m/s. The
 * closing speed adapts to the distance still to be corrected (a 15 s time
 * constant, so anything beyond ~45 m already uses the ceiling), which means a
 * long drift is brought back quickly instead of at IMU_NAV_CRATE for minutes.
 *
 * Keep it below the vehicle's comfortable cruise speed: the published position
 * moves at this speed and the position controller flies the vehicle accordingly
 * (the thrust-margin scaling still applies on top). MPC_XY_VEL_MAX is the hard
 * limit of the airframe, but 3-6 m/s is plenty for a recovery.
 *
 * @group IMU Nav
 * @unit m/s
 * @min 0.5
 * @max 15.0
 * @decimal 1
 * @increment 0.5
 */
PARAM_DEFINE_FLOAT(IMU_NAV_RMAX, 3.0f);

/**
 * Re-anchor in place on GNSS recovery (follow/search-rescue use case)
 *
 * When the vehicle is following a moving target (e.g. it was launched from, and
 * chases, the same car), flying back to the accumulated dead-reckoning error is
 * pointless and dangerous: the vehicle is already next to the target, only the
 * *estimate* is off. With this enabled, once GNSS returns and the offset exceeds
 * IMU_NAV_REANCH_D, the DR origin is snapped straight onto the GNSS position and
 * velocity in one step (the same state Track mode ends up in), instead of ramping
 * a correction over several minutes. EKF2 reconciles the jump via its EV-position
 * reset (reset_pos_to_vision), so local position stays continuous for the
 * controller. Set to 0 to keep the classic smooth fly-back ramp (better for
 * fixed-point hover/mission work where the vehicle really must return).
 *
 * @group IMU Nav
 * @value 0 Smooth fly-back ramp
 * @value 1 Re-anchor in place
 */
PARAM_DEFINE_INT32(IMU_NAV_REANCH, 1);

/**
 * Re-anchor offset threshold
 *
 * Minimum DR-vs-GNSS offset (m) that triggers the in-place re-anchor. Smaller
 * offsets are absorbed by the normal smooth ramp so a brief GNSS drop is not
 * disruptive. Use a few metres for a follower; larger values tolerate noisier
 * fixes before snapping.
 *
 * @group IMU Nav
 * @unit m
 * @min 1
 * @max 500
 * @decimal 0
 * @increment 1
 */
PARAM_DEFINE_FLOAT(IMU_NAV_REANCH_D, 15.0f);
