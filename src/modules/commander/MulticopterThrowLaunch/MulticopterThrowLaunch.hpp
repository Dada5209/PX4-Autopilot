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
 * @file MulticopterThrowLaunch.hpp
 *
 * Tube-launch / throw-launch state machine for a multicopter.
 *
 * Trigger sources (COM_THROW_MODE):
 *   0 = micro-switch on a board GPIO (tube launch). Switch closed = in tube,
 *       open = exited tube (edge fires the sequence). COM_THROW_SPEED ignored.
 *   1 = speed only (hand throw), GPIO ignored.
 *
 * In both modes the motors only start once a fall is detected
 * (vz > COM_THROW_FVZ OR altitude dropped > COM_THROW_FDZ,
 *  continuously for COM_THROW_FT).
 *
 * After motors start the vehicle switches to STAB, then to POSCTL once roll &
 * pitch stay below COM_THROW_TILT for COM_THROW_STAB_T. Optionally the vehicle
 * then auto-switches to follow target mode after hovering stably for
 * COM_THROW_FLWT.
 *
 * @author Michał Barciś <mbarcis@mbarcis.net>
 */

#pragma once

#include <lib/matrix/matrix/math.hpp>
#include <px4_platform_common/module_params.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/throw_launch_status.h>

class MulticopterThrowLaunch : public ModuleParams
{
public:
	explicit MulticopterThrowLaunch(ModuleParams *parent);
	~MulticopterThrowLaunch() override = default;

	/**
	 * @return false if feature disabled or already flying
	 */
	bool isThrowLaunchInProgress() const
	{
		return _throw_launch_state != ThrowLaunchState::DISABLED
		       && _throw_launch_state != ThrowLaunchState::FLYING;
	}

	bool isReadyToThrow() const { return _throw_launch_state == ThrowLaunchState::ARMED; }

	/**
	 * @return true once the throw sequence completed (motors started, FLYING).
	 *         Cleared on disarm.
	 */
	bool throwDone() const { return _throw_done; }

	/**
	 * @return nav_state the state machine requests to switch to, or 0 for none.
	 */
	int requestedNavState() const { return _requested_nav_state; }

	/**
	 * @return true when the state machine requests an auto switch to follow target.
	 */
	bool followRequested() const { return _follow_requested; }

	/**
	 * Main update of the state
	 * @param armed true if vehicle is armed
	 */
	void update(const bool armed);

	enum class ThrowLaunchState {
		DISABLED = 0,
		IDLE = 1,
		ARMED = 2,
		UNSAFE = 3,
		FLYING = 4
	};

private:
	// Read the switch GPIO, returning true when the switch is "open" (exited tube)
	// for the configured polarity. Returns false if the switch is disabled.
	bool switchOpen();

	// Publish the throw-launch status (state + whether the flow owns manual input)
	void publishStatus(bool armed);

	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<throw_launch_status_s> _throw_launch_status_pub{ORB_ID(throw_launch_status)};

	int _nav_state{0};
	hrt_abstime _last_status_pub{0};

	ThrowLaunchState _throw_launch_state{ThrowLaunchState::DISABLED};

	matrix::Vector3f _last_velocity{};
	bool _velocity_valid{false};

	// fall detection
	float _z_at_exit{NAN};
	bool _z_at_exit_valid{false};
	uint32_t _z_reset_counter_at_exit{0};
	hrt_abstime _fall_since{0};

	// last valid attitude (used for the upright check after motor start)
	float _roll{0.0f};
	float _pitch{0.0f};
	bool _attitude_valid{false};

	// stabilization / position control transition
	hrt_abstime _stable_since{0};

	// throw done flag (motors started)
	bool _throw_done{false};

	// requested nav state (0 = none)
	int _requested_nav_state{0};

	// auto-follow
	hrt_abstime _hover_since{0};
	bool _follow_requested{false};

	// switch edge detection
	bool _switch_open_prev{false};
	bool _switch_known{false};

	DEFINE_PARAMETERS(
		(ParamBool<px4::params::COM_THROW_EN>) _param_com_throw_en,
		(ParamFloat<px4::params::COM_THROW_SPEED>) _param_com_throw_min_speed,
		(ParamInt<px4::params::COM_THROW_MODE>) _param_com_throw_mode,
		(ParamInt<px4::params::COM_THROW_GPIO>) _param_com_throw_gpio,
		(ParamInt<px4::params::COM_THROW_SWPOL>) _param_com_throw_gpio_pol,
		(ParamFloat<px4::params::COM_THROW_FVZ>) _param_com_throw_fall_vz,
		(ParamFloat<px4::params::COM_THROW_FDZ>) _param_com_throw_fall_drop,
		(ParamInt<px4::params::COM_THROW_FT>) _param_com_throw_fall_hold,
		(ParamInt<px4::params::COM_THROW_TILT>) _param_com_throw_tilt,
		(ParamFloat<px4::params::COM_THROW_STAB_T>) _param_com_throw_stab_t,
		(ParamInt<px4::params::COM_THROW_AUTFLW>) _param_com_throw_auto_follow,
		(ParamFloat<px4::params::COM_THROW_FLWT>) _param_com_throw_follow_t,
		(ParamFloat<px4::params::COM_THROW_FLWV>) _param_com_throw_follow_v
	);
};
