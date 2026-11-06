/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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
 * @file MulticopterThrowLaunch.cpp
 *
 * Tube-launch / throw-launch state machine (see .hpp for the full flow).
 */

#include "MulticopterThrowLaunch.hpp"
#include <px4_platform_common/events.h>
#include <board_config.h>
#include <mathlib/mathlib.h>

#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_attitude.h>

MulticopterThrowLaunch::MulticopterThrowLaunch(ModuleParams *parent) :
	ModuleParams(parent)
{}

bool MulticopterThrowLaunch::switchOpen()
{
	// Disabled
	if (_param_com_throw_gpio.get() == 0) {
		return false;
	}

#ifdef GPIO_SWITCH
	const bool level = (px4_arch_gpioread(GPIO_SWITCH) != 0);
	// COM_THROW_SWPOL=0: closed(筒内)=pin low, open(出筒)=pin high
	return (_param_com_throw_gpio_pol.get() == 0) ? level : !level;
#else
	return false;
#endif
}

void MulticopterThrowLaunch::update(const bool armed)
{
	if (_vehicle_status_sub.updated()) {
		vehicle_status_s vehicle_status{};

		if (_vehicle_status_sub.copy(&vehicle_status)) {
			_nav_state = vehicle_status.nav_state;
		}
	}

	if (_param_com_throw_en.get()) {
		// ---- read local position / velocity ----
		if (_vehicle_local_position_sub.updated()) {
			vehicle_local_position_s vehicle_local_position{};

			if (_vehicle_local_position_sub.copy(&vehicle_local_position)) {
				_last_velocity = matrix::Vector3f(vehicle_local_position.vx, vehicle_local_position.vy, vehicle_local_position.vz);
				_velocity_valid = vehicle_local_position.v_z_valid;

				if (!vehicle_local_position.z_valid) {
					_z_at_exit_valid = false;
				}
			}
		}

		// ---- read attitude (roll / pitch) ----
		if (_vehicle_attitude_sub.updated()) {
			vehicle_attitude_s att{};

			if (_vehicle_attitude_sub.copy(&att)) {
				matrix::Quatf q(att.q);
				matrix::Eulerf euler(q);
				_roll = euler.phi();
				_pitch = euler.theta();
				_attitude_valid = true;
			}
		}

		const hrt_abstime now = hrt_absolute_time();

		// ---- disarm reset ----
		if (!armed && _throw_launch_state != ThrowLaunchState::IDLE) {
			events::send(events::ID("mc_throw_launch_not_ready"), events::Log::Critical, "Disarmed, don't throw");
			_throw_launch_state = ThrowLaunchState::IDLE;
			_throw_done = false;
			_requested_nav_state = 0;
			_follow_requested = false;
			_hover_since = 0;
			_fall_since = 0;
			_stable_since = 0;
		}

		// ---- mode dispatch ----
		const int mode = _param_com_throw_mode.get();

		switch (_throw_launch_state) {
		case ThrowLaunchState::IDLE:
			if (armed) {
				events::send(events::ID("mc_throw_launch_ready"), events::Log::Critical, "Ready for throw launch");
				_throw_launch_state = ThrowLaunchState::ARMED;
				_fall_since = 0;
				_stable_since = 0;
				_switch_known = false;
				_switch_open_prev = switchOpen();
				_switch_known = true;
				PX4_INFO("Throw launch armed, switch %s",
					 _switch_open_prev ? "OPEN (out of tube)" : "CLOSED (in tube)");
			}

			break;

		case ThrowLaunchState::ARMED: {
			// Read switch for edge detection
			const bool sw_open = switchOpen();
			bool trigger = false;

			if (mode == 0) {
				// Tube launch: fire on switch edge (closed -> open = exit tube)
				if (!_switch_known) {
					_switch_open_prev = sw_open;
					_switch_known = true;
				}

				if (sw_open && !_switch_open_prev) {
					trigger = true; // rising edge = exited tube
					PX4_INFO("Throw switch: tube-exit edge detected (open=1, pin high)");
				}

				_switch_open_prev = sw_open;

			} else {
				// Hand throw: speed only
				trigger = _velocity_valid && _last_velocity.longerThan(_param_com_throw_min_speed.get());

				if (trigger) {
					PX4_INFO("Throw detected by speed (%.1f m/s)", (double)_last_velocity.length());
				}
			}

			if (trigger) {
				PX4_INFO("Throw detected, motors will start once falling");
				_throw_launch_state = ThrowLaunchState::UNSAFE;

				// record exit altitude reference for fall detection
				_z_at_exit_valid = false;

				vehicle_local_position_s lp{};
				if (_vehicle_local_position_sub.copy(&lp) && lp.z_valid) {
					_z_at_exit = lp.z;
					_z_reset_counter_at_exit = lp.z_reset_counter;
					_z_at_exit_valid = true;
				}

				_fall_since = 0;
			}

			break;
		}

		case ThrowLaunchState::UNSAFE: {
			// Fall detection: vz > threshold OR altitude dropped, continuously for hold time
			vehicle_local_position_s lp{};
			bool have_lp = _vehicle_local_position_sub.copy(&lp);

			const bool vz_falling = _velocity_valid && (_last_velocity(2) > _param_com_throw_fall_vz.get());

			bool alt_falling = false;

			if (have_lp && _z_at_exit_valid && lp.z_valid && (lp.z_reset_counter == _z_reset_counter_at_exit)) {
				alt_falling = ((lp.z - _z_at_exit) > _param_com_throw_fall_drop.get());
			}

			const bool falling = vz_falling || alt_falling;

			if (falling) {
				if (_fall_since == 0) {
					_fall_since = now;
				}

				if (now - _fall_since >= (hrt_abstime)_param_com_throw_fall_hold.get() * 1000) {
					PX4_INFO("Throw and fall detected, starting motors");
					_throw_launch_state = ThrowLaunchState::FLYING;
					_throw_done = true;
					_fall_since = 0;
					_stable_since = 0;

					// request STAB for the catch phase
					_requested_nav_state = vehicle_status_s::NAVIGATION_STATE_STAB;
				}

			} else {
				_fall_since = 0;
			}

			break;
		}

		case ThrowLaunchState::FLYING: {
			// Upright detection: roll & pitch below tilt threshold for stab time -> POSCTL
			const float tilt_lim_rad = math::radians((float)_param_com_throw_tilt.get());

			const bool upright = _attitude_valid
					     && (fabsf(_roll) < tilt_lim_rad) && (fabsf(_pitch) < tilt_lim_rad);

			if (upright) {
				if (_stable_since == 0) {
					_stable_since = now;
				}

				if (_requested_nav_state == vehicle_status_s::NAVIGATION_STATE_STAB
				    && now - _stable_since >= (hrt_abstime)(_param_com_throw_stab_t.get() * 1e6f)) {
					PX4_INFO("Throw launch upright (roll=%.1f pitch=%.1f deg), switching to position control",
						 (double)math::degrees(_roll), (double)math::degrees(_pitch));
					_requested_nav_state = vehicle_status_s::NAVIGATION_STATE_POSCTL;
					_stable_since = now; // restart timer for hover gate
				}

			} else {
				_stable_since = 0;
			}

			// Auto-follow: after POSCTL, hover stably for follow time -> request follow target
			if (_param_com_throw_auto_follow.get() && _requested_nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL
			    && !_follow_requested) {
				const float vh = sqrtf(_last_velocity(0) * _last_velocity(0) + _last_velocity(1) * _last_velocity(1));
				const bool hovering = _velocity_valid && (vh < _param_com_throw_follow_v.get())
						      && upright;

				if (hovering) {
					if (_hover_since == 0) {
						_hover_since = now;
					}

					if (now - _hover_since >= (hrt_abstime)(_param_com_throw_follow_t.get() * 1e6f)) {
						_follow_requested = true;
						// Stop enforcing POSCTL: from here on the mode is owned by the
						// follow request / pilot. Otherwise Commander would keep forcing
						// POSCTL every cycle and the pilot could never switch to mission.
						_requested_nav_state = 0;
						PX4_INFO("Throw launch complete, requesting follow target mode");
					}

				} else {
					_hover_since = 0;
				}
			}

			break;
		}

		case ThrowLaunchState::DISABLED:
			break;
		}

	} else if (_throw_launch_state != ThrowLaunchState::DISABLED) {
		// make sure everything is reset when the throw launch is disabled
		_throw_launch_state = ThrowLaunchState::DISABLED;
	}

	publishStatus(armed);
}

void MulticopterThrowLaunch::publishStatus(bool armed)
{
	const hrt_abstime now = hrt_absolute_time();

	if (now - _last_status_pub < 100000ULL) { // 10 Hz
		return;
	}

	_last_status_pub = now;

	// The throw-launch flow owns the manual input:
	//  - ARMED / UNSAFE: waiting for the tube exit / fall, sticks must not interfere
	//  - FLYING before the follow request: keep the catch phase isolated
	//  - after the follow request: only AUTO_FOLLOW_TARGET is isolated; any mode change
	//    (POSCTL/STAB/MANUAL/...) hands control back to the pilot
	bool flow_active = false;

	if (armed) {
		if (_throw_launch_state == ThrowLaunchState::ARMED || _throw_launch_state == ThrowLaunchState::UNSAFE) {
			flow_active = true;

		} else if (_throw_launch_state == ThrowLaunchState::FLYING) {
			if (_follow_requested) {
				flow_active = (_nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET);

			} else {
				flow_active = (_nav_state == vehicle_status_s::NAVIGATION_STATE_STAB)
					      || (_nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL);
			}
		}
	}

	throw_launch_status_s status{};
	status.timestamp = now;
	status.state = static_cast<uint8_t>(_throw_launch_state);
	status.flow_active = flow_active;
	status.follow_requested = _follow_requested;
	_throw_launch_status_pub.publish(status);
}
