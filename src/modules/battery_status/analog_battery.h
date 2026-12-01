/****************************************************************************
 *
 *   Copyright (c) 2019-2021 PX4 Development Team. All rights reserved.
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

#include <battery/battery.h>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/instance_param/InstanceParam.hpp>
#include <parameters/param.h>
class AnalogBattery : public Battery
{
public:
	AnalogBattery(int index, ModuleParams *parent, const int sample_interval_us, const uint8_t source,
		      const uint8_t priority);

	/**
	 * Update current battery status message.
	 *
	 * @param voltage_raw Battery voltage read from ADC, volts
	 * @param current_raw Voltage of current sense resistor, volts
	 * @param timestamp Time at which the ADC was read (use hrt_absolute_time())
	 * @param source The source as defined by param BAT%d_SOURCE
	 * @param priority: The brick number -1. The term priority refers to the Vn connection on the LTC4417
	 */
	void updateBatteryStatusADC(hrt_abstime timestamp, float voltage_raw, float current_raw);

	/**
	 * Whether the ADC channel for the voltage of this battery is valid.
	 * Corresponds to BOARD_BRICK_VALID_LIST
	 */
	bool is_valid();

	/**
	 * Which ADC channel is used for voltage reading of this battery
	 */
	int get_voltage_channel();

	/**
	 * Which ADC channel is used for current reading of this battery
	 */
	int get_current_channel();

protected:

	// BAT<index>_* parameters, resolved at compile time
	static constexpr int MAX_ANALOG_BATTERIES = 2; // checked against max_num_config_instances in module.yaml at compile time
	static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES> V_DIV{"BAT${i}_V_DIV", 1};
	static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES> A_PER_V{"BAT${i}_A_PER_V", 1};
	static constexpr instance_param::Family<int32_t, MAX_ANALOG_BATTERIES> V_CHANNEL{"BAT${i}_V_CHANNEL", 1};
	static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES> V_FILT{"BAT${i}_V_FILT", 1};
	static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES> I_FILT{"BAT${i}_I_FILT", 1};

	param_t _v_offs_cur_handle{PARAM_INVALID};
	InstanceParam<V_DIV> _param_v_div;
	InstanceParam<A_PER_V> _param_a_per_v;
	InstanceParam<V_CHANNEL> _param_v_channel;
	InstanceParam<V_FILT> _param_v_filt;
	InstanceParam<I_FILT> _param_i_filt;
	float _v_offs_cur{0.f};

	virtual void updateParams() override;

private:

	static constexpr int V_CHANNEL_DISABLED = -2;

	hrt_abstime _last_timestamp{0};
	AlphaFilter<float> _voltage_filter{};
	AlphaFilter<float> _current_filter{};
	bool _voltage_filter_seeded{false};
	bool _current_filter_seeded{false};
};
