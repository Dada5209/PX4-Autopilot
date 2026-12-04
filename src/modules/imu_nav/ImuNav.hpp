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
#include <uORB/topics/input_rc.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>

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
	bool publishOrigin();
	void integrate(const sensor_combined_s &sc, hrt_abstime now);
	void publishOdometry(hrt_abstime now, hrt_abstime sample_time, const matrix::Vector3f &pos);
	void updateGnssInput(const sensor_gps_s &gps, hrt_abstime now);
	// Bring one VIO measurement into the GNSS observation channel. Returns true
	// when a healthy VIO pose was consumed this cycle (GNSS then skipped).
	bool updateVioInput(hrt_abstime now);
	void updateCorrection(float dt, hrt_abstime now);
	// Re-zero the dead reckoning at arming time, so the launch point becomes the
	// local origin instead of wherever the vehicle happened to be powered on.
	void rezeroAtLaunch();

	uORB::SubscriptionCallbackWorkItem _sensor_combined_sub{this, ORB_ID(sensor_combined)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_gps_position_sub{ORB_ID(vehicle_gps_position)};
	// Raw VIO from MAVLink VISION_POSITION_ESTIMATE. imu_nav arbitrates between
	// this and GNSS, then publishes the single EV topic EKF2 actually reads.
	uORB::Subscription _vio_input_sub{ORB_ID(vehicle_vio_input)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Closed loop for the origin: EKF2 answers our SET_GPS_GLOBAL_ORIGIN with an ack,
	// and the ref_lat/ref_lon it actually uses shows up in vehicle_local_position.
	// Without watching these the module can only say "I sent it", never "it took".
	uORB::Subscription _vehicle_command_ack_sub{ORB_ID(vehicle_command_ack)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};

	// EKF2 subscribes to the EV input on `vehicle_visual_odometry` (see EKF2.hpp),
	// NOT on `vehicle_odometry` (which EKF2 itself publishes as its output).
	uORB::Publication<vehicle_odometry_s> _vehicle_odometry_pub{ORB_ID(vehicle_visual_odometry)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::IMU_NAV_EN>)   _param_imu_nav_en,
		(ParamInt<px4::params::IMU_NAV_GPS>)  _param_imu_nav_gps,
		(ParamInt<px4::params::IMU_NAV_VIO>)  _param_imu_nav_vio,
		(ParamInt<px4::params::IMU_NAV_ORGN>) _param_imu_nav_orgn,
		(ParamInt<px4::params::IMU_NAV_ZUPT>) _param_imu_nav_zupt,
		(ParamInt<px4::params::IMU_NAV_ARMZ>) _param_imu_nav_armz,
		(ParamFloat<px4::params::IMU_NAV_BLND>) _param_imu_nav_blnd,
		(ParamFloat<px4::params::IMU_NAV_CRATE>) _param_imu_nav_crate,
		(ParamFloat<px4::params::IMU_NAV_BASSUM>) _param_imu_nav_bassum,
		(ParamInt<px4::params::IMU_NAV_RCCH>) _param_imu_nav_rcch,
		(ParamInt<px4::params::IMU_NAV_MODE>) _param_imu_nav_mode,
		(ParamFloat<px4::params::IMU_NAV_LAT>) _param_imu_nav_lat,
		(ParamFloat<px4::params::IMU_NAV_LON>) _param_imu_nav_lon,
		(ParamFloat<px4::params::IMU_NAV_ALT>) _param_imu_nav_alt,
		(ParamInt<px4::params::IMU_NAV_VFF>) _param_imu_nav_vff,
		(ParamFloat<px4::params::IMU_NAV_VFFL>) _param_imu_nav_vffl,
		(ParamFloat<px4::params::IMU_NAV_RMAX>) _param_imu_nav_rmax,
		(ParamFloat<px4::params::IMU_NAV_VFFA>) _param_imu_nav_vffa,
		(ParamInt<px4::params::IMU_NAV_REANCH>) _param_imu_nav_reanch,
		(ParamFloat<px4::params::IMU_NAV_REANCH_D>) _param_imu_nav_reanch_d,
		(ParamInt<px4::params::IMU_NAV_VIO_QMIN>) _param_imu_nav_vio_qmin
	)

	static constexpr float kGravity = 9.80665f;

	// Zero-velocity detection thresholds
	static constexpr float kZuptAccelTol  = 0.35f;   // m/s^2 deviation from 1 g
	static constexpr float kZuptGyroMax   = 0.06f;   // rad/s
	static constexpr hrt_abstime kZuptHoldTime = 500_ms;

	// Below this normalised upward thrust the vehicle cannot be sustaining flight
	static constexpr float kThrustLow = 0.05f;

	// The GNSS correction moves the published position, and the aircraft has to
	// physically fly that distance — so the allowed speed depends on how much thrust
	// margin is left. Above this thrust the correction is paused entirely.
	static constexpr float kThrustSaturated = 0.90f;
	static constexpr float kMinRateScale    = 0.20f;
	static constexpr float kHoverLearnTau   = 10.f;    // s
	static constexpr float kHoverThrustInit = 0.40f;

	// IMU_NAV_MODE = 2 ("GNSS priority") multiplies the correction speed by this, so a
	// ground-station button can bring the position back quickly after a long DR phase.
	static constexpr float kFastRateScale = 4.f;
	// Upper bound of that. Was hard-coded to 3 m/s, which meant minutes of return
	// flight after a long drift; it is IMU_NAV_RMAX now, and the closing speed also
	// grows with the distance still to be corrected (kReturnTau).
	static constexpr float kReturnTau = 15.f;   // s, distance-to-speed time constant

	// RC channel above this pulse width enables the GNSS handover (see IMU_NAV_RCCH)
	static constexpr uint16_t kRcEnablePwm = 1500;

	static constexpr float kVelDampingTau = 3000.f;  // s, extremely slow decay
	static constexpr float kPosClampM     = 2000.f;  // m, anti-divergence only

	// 重零（IMU_NAV_ARMZ）的距离闸门。上电点与解锁点拉开超过这个距离的，说明是
	// 车载/人力运输过来的（而不是"上电就在筒里"）。此时重零会把这段真实位移一起
	// 抹掉，EV 少算几公里，GPS 回来时变成一次几公里的重锚。宁可保留这段位移。
	static constexpr float kMaxRezeroDrift = 30.f;   // m

	// Horizontal specific-force offset learned while the vehicle is known to be at
	// rest (accelerometer bias + attitude tilt error). Subtracted from the
	// integration so a parked vehicle does not build up phantom velocity.
	static constexpr float kBiasLearnTau = 2.f;      // s, low-pass on the bias estimate
	static constexpr float kBiasTrackTau = 20.f;     // s, low-pass when calibrating from GNSS
	static constexpr float kBiasLimit    = 0.5f;     // m/s^2, sanity clamp

	// Time constant with which the accumulated "moving time" (and therefore the
	// reported position variance) recovers while the vehicle is parked. Keeping the
	// position pinned by the ZUPT means the uncertainty genuinely stops growing.
	static constexpr float kMovingTimeDecayTau = 10.f;  // s

	// The correction from the dead-reckoned position onto GNSS is applied as a
	// position offset that ramps up in speed with a bounded acceleration, so even a
	// large drift is absorbed as a slow, flyable motion instead of a step that
	// would make the position controller slam the vehicle.
	static constexpr float kMaxCorrAccel = 0.3f;     // m/s^2

	// Velocity feed-forward (IMU_NAV_VFF). The error term is low-passed so a noisy
	// GNSS velocity does not shake the published position, and values below the
	// deadband are ignored instead of being amplified.
	// The ramp is acceleration limited (IMU_NAV_VFFA), not time-constant based: a
	// fixed tau cannot bound the acceleration, and a large velocity error cancelled
	// in 0.3 s would be tens of m/s^2.
	static constexpr float kFfDeadband = 0.15f;  // m/s, ignore GNSS/DR agreement noise

	// Beyond this offset the handover is refused instead of blended: dead reckoning
	// does not drift kilometres, so a gap that large means the configured origin is
	// wrong and following it would drag the vehicle away at CRATE m/s.
	static constexpr float kMaxHandoverDist = 2000.f;  // m

	// ---- GNSS 接管状态机的迟滞参数 -------------------------------------------
	// 进入 Track 之前，GNSS 必须连续合格这么久。单帧合格就接管，会在多路径环境里
	// 反复"接管-退出-重锚"，每一次重锚都是一次位置阶跃 -> EKF reset -> 任务被打断。
	static constexpr hrt_abstime kGnssEnterHold = 2000_ms;
	// 掉线退出 Track 的确认时间。同理，单帧坏样本就退回惯导会让模式每几秒抖一次。
	static constexpr hrt_abstime kGnssExitHold  = 1500_ms;
	// 两次就地重锚的最小间隔，防止 GNSS 边界抖动时被连续吸附（日志里出现过 1.3s 一次）。
	static constexpr hrt_abstime kReanchorMinInterval = 5000_ms;
	// Track 中单帧位置跳变超过这个值按"可疑"处理（多路径/干扰），连续 kGnssJumpConfirm
	// 帧都指向新位置才认，否则忽略。真实的高速运动每帧位移远小于此值。
	static constexpr float kGnssJumpReject = 15.f;   // m per sample (10 Hz -> 150 m/s)
	static constexpr uint8_t kGnssJumpConfirm = 5;
	// Track 里用"修正"而不是"赋值"把位置拉向 GNSS。
	// 直接 _pos = GNSS 会让两次修正之间位置冻住：车上 GPS 只有 1 Hz、车开 10 m/s 时，
	// 轨迹变成 10 m 一级的阶梯，EKF 每级都要 reset 一次。改成用速度预测 + 位置修正，
	// 位置连续，而且 GPS 间隔越长越依赖 IMU，正是 INS/GPS 组合该有的样子。
	static constexpr float kTrackCorrTau  = 0.2f;   // s, 修正时间常数
	static constexpr float kTrackCorrRate = 5.f;    // m/s, 单步修正量上限（防异常值拽飞）

	// ---- VIO 源仲裁参数 ------------------------------------------------------
	// VIO 典型 50 Hz。超过这个时间没有新数据就判流断开（拔线/跟踪丢失）。
	static constexpr hrt_abstime kVioStale      = 300_ms;
	// 连续有效这么久才允许 VIO 接管。VIO 在 35 m/s 高速段可能瞬间丢跟踪，
	// 进入保持可以避免单帧有效就接管。失效则立即回退到 GNSS / 纯惯导。
	static constexpr hrt_abstime kVioEnterHold  = 500_ms;
	// 位置方差超过这个值（m^2，即 2 m sigma）视为 VIO 不可信。
	static constexpr float kVioVarMax = 4.f;
	// 单帧位置跳变超过这个值视为可疑；连续 kVioJumpConfirm 帧都指向新位置
	// 才当作 VIO 内部重锚并重新标定偏移，否则丢弃该帧。
	static constexpr float kVioJumpReject = 3.f;    // m / sample
	static constexpr uint8_t kVioJumpConfirm = 3;
	// VIO 消息不带速度，用相邻位姿差分并低通得到速度（供 Track 和 VFF 使用）。
	static constexpr float kVioVelTau = 0.3f;       // s
	// 缺省 yaw 方差（rad^2），约 8 deg sigma；VIO 自带更可信的值时用它。
	static constexpr float kVioYawVarDefault = 0.02f;

	// Publish rate for the odometry message
	static constexpr hrt_abstime kPubInterval = 20_ms;

	// Upper bound for the reported position variance.
	// 原来 1e5（sigma=316 m）：漂移超过 ~50 m 后 EKF2 直接丢弃本 odometry，判位置
	// 不可用，进入位置失效 failsafe（盲降）。筒射/无星起飞场景要求"GPS 回来之前必须
	// 继续飞"，所以把上限压到 2500（sigma=50 m）：EKF2 仍会以低但非零的权重融合，
	// 位置保持"可用"，不触发 failsafe。
	// 代价：长时间 DR 期间保持的位置只有约 50 m 精度，会继续漂，必须靠 GPS 回锚修正。
	static constexpr float kMaxPosVar = 2500.f;

	// Uncertainty levels at which the pilot gets told that the dead reckoning is
	// about to become useless (metres, 1-sigma).
	static constexpr float kSigmaWarn = 20.f;
	static constexpr float kSigmaFail = 50.f;

	bool _active{false};
	bool _attitude_valid{false};
	bool _origin_done{false};

	// Origin values that were last pushed to the EKF, plus a countdown of forced
	// pushes. An IMU_NAV_LAT/LON/ALT edit sets _origin_force, so the new origin is
	// re-sent even when GNSS is already locked (the usual ground-station case).
	float _org_lat{NAN};
	float _org_lon{NAN};
	float _org_alt{NAN};
	uint8_t _origin_force{0};

	// Last origin the EKF reported in vehicle_local_position, for change detection.
	double _ekf_ref_lat{NAN};
	double _ekf_ref_lon{NAN};
	hrt_abstime _last_ref_mismatch{0};
	// NAN origin (IMU_NAV_LAT/LON unset) must not be stored as "last seen ref":
	// PX4_ISFINITE(NAN) is always false so the change detector would spam every cycle.
	hrt_abstime _last_origin_nan_warn{0};
	bool _was_armed{false};
	// Ground contact from the land detector: while true the velocity is known to be
	// zero, which lets the ZUPT engage even if the integrated velocity has already
	// drifted away (see integrate()).
	bool _landed{false};

	// Thrust-based backstop for the same thing. The land detector depends on the
	// height estimate, so a baro/QNH offset makes it report "in the air" while the
	// vehicle sits on the bench — and then the ZUPT loses its ground reference and
	// the dead reckoning runs away. A quadrotor cannot hover at zero thrust, so
	// "quiet IMU + no thrust" is a physics-based "we are resting on something".
	bool _thrust_valid{false};
	bool _thrust_low{false};
	float _thrust_up{0.f};

	// Thrust needed to hold altitude, learned while hovering slowly. Used to judge the
	// remaining attitude/thrust margin: cos(tilt) = hover / thrust when holding height.
	float _hover_thrust{kHoverThrustInit};

	// RC switch state for the in-flight handover gate (IMU_NAV_RCCH); default true so
	// a vehicle without that channel configured behaves like before.
	bool _rc_allow{true};
	// True once the vehicle has been detected as stationary long enough for the ZUPT
	// to pin the velocity. Only then is it safe to zero the dead reckoning on arming.
	bool _zupt_locked{false};
	uint8_t _origin_retries{0};
	uint8_t _reset_counter{0};

	// GNSS handover state machine (see 设计文档 "GPS/惯导融合状态机"):
	//   Dr    - pure dead reckoning, published as-is
	//   Blend - sliding from the dead-reckoned position onto the GNSS solution
	//   Track - following GNSS, with the dead reckoning continuously re-anchored
	//           to it, so losing GNSS falls back to Dr without a position step
	//
	// 迁移规则（全部带迟滞，避免在 GNSS 边界上反复抖）：
	//   Dr    -> Track   GNSS 连续合格 kGnssEnterHold 且 |偏差| > IMU_NAV_REANCH_D
	//                    （IMU_NAV_REANCH=1 时一步吸附，就地重锚，不飞回）
	//   Dr    -> Blend   GNSS 连续合格 kGnssEnterHold 且偏差较小（按 CRATE 收）
	//   Blend -> Track   偏差被收小到 REANCH_D 以内后自然收敛
	//   Blend -> Dr      偏差超过可解释范围（origin 配错）或接管被关闭
	//   Track -> Dr      GNSS 连续不合格 kGnssExitHold（或 IMU_NAV_GPS / 模式 / RC 被关）
	//   任意状态 -> Dr   参数把手动关掉（IMU_NAV_EN=0 / IMU_NAV_GPS=0）
	enum class GnssMode { Dr, Blend, Track };
	GnssMode _mode{GnssMode::Dr};

	// 状态机内部计时/计数（只在 .cpp 里用，不对外）
	hrt_abstime _gnss_bad_since{0};      // GNSS 从什么时候开始连续不合格
	hrt_abstime _gnss_last_msg{0};       // 最后一条 sensor_gps 的时刻（判数据流是否断）
	hrt_abstime _last_reanchor{0};       // 上次就地重锚时刻
	uint32_t    _reanchor_count{0};      // 本次上电累计重锚次数
	uint8_t     _gnss_jump_cnt{0};       // Track 中"可疑跳变"的连续帧数
	matrix::Vector3f _gnss_prev{};       // 上一帧原始 GNSS 位置（判单帧跳变用）
	bool        _gnss_prev_valid{false};
	matrix::Vector3f _gnss_lpf{};        // Track 时对外发布的 GNSS 位置（低通后）
	bool        _gnss_lpf_init{false};

	bool _gnss_ok{false};
	matrix::Vector3f _gnss_ned{};
	matrix::Vector3f _gnss_vel{};

	// Velocity feed-forward (see IMU_NAV_VFF): the negative of the velocity error
	// (dead-reckoning minus GNSS) that is added to the correction rate, so the
	// published position stops drifting instead of being dragged along at _vel.
	// Ramped in with IMU_NAV_VFFA to avoid a step in the published velocity.
	matrix::Vector3f _vff{};

	// Change rate of the correction applied in the last step (m/s). Published as the
	// odometry velocity together with _vel so the position and velocity reported to
	// EKF2 stay consistent.
	matrix::Vector3f _corr_rate{};

	// IMU_NAV_GPS = 0: GNSS is ignored entirely and the published position stays
	// pure dead reckoning for the whole flight. Tracked so the transition is only
	// reported once.
	bool _gnss_blocked{false};
	int32_t _warned_ekf_gps_ctrl{-1};

	// ---- VIO 仲裁状态 --------------------------------------------------------
	bool _vio_ok{false};                  // 当前是否有健康且新鲜的 VIO 位姿
	hrt_abstime _vio_last_msg{0};         // 最后一次收到原始 VIO 的时刻
	hrt_abstime _vio_good_since{0};       // 连续合格起点
	hrt_abstime _vio_bad_since{0};        // 连续不合格起点
	hrt_abstime _vio_last_vel_msg{0};     // 上一次用于差分速度的位姿时刻
	matrix::Vector2f _vio_offset{};       // VIO xy -> imu_nav NED xy 的静态偏移
	bool _vio_offset_valid{false};
	uint32_t _vio_reset_counter{0};       // VIO 内部 reset_counter，变了就重新标定
	matrix::Vector3f _vio_prev{};         // 上一帧原始 VIO 位置
	bool _vio_prev_valid{false};
	matrix::Vector3f _vio_vel{};          // VIO 差分速度（NED，低通）
	uint8_t _vio_jump_cnt{0};
	matrix::Quatf _vio_q{};               // VIO 姿态，body -> NED
	float _vio_q_var{kVioYawVarDefault};
	bool _vio_q_valid{false};

	// Last IMU_NAV_MODE value that was announced, so a ground-station button press
	// produces exactly one MAVLink status text the operator can see in QGC.
	int32_t _last_announced_mode{-1};

	// 0 = quiet, 1 = warned at kSigmaWarn, 2 = failed at kSigmaFail
	uint8_t _warn_level{0};

	hrt_abstime _last_accel{0};
	hrt_abstime _last_pub{0};
	hrt_abstime _still_since{0};
	hrt_abstime _origin_sent{0};
	hrt_abstime _gnss_good_since{0};
	hrt_abstime _blend_start{0};
	hrt_abstime _last_run{0};
	hrt_abstime _last_handover_warn{0};
	hrt_abstime _last_report{0};
	hrt_abstime _last_drift_report{0};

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
	matrix::Vector2f _accel_bias{};  // horizontal specific force offset, NED, m/s^2

	// Accumulated (DR velocity - GNSS velocity) * dt while tracking GNSS, used to
	// calibrate _accel_bias from a trusted reference (see updateGnssInput()).
	matrix::Vector2f _track_err_sum{};
	float _track_dt_sum{0.f};
};
