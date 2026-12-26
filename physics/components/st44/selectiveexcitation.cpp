/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/st44/selectiveexcitation.h"

#include <algorithm>
#include <cmath>

namespace physics::st44
{

namespace
{

// the resistance of copper at the temperature, from that at 20 degrees
double copper(double const Resistance20, double const Temperature)
{
	return Resistance20 * (235.0 + Temperature) / (235.0 + 20.0);
}

} // namespace

double SelectiveExcitation::Setting(int const Position, double const EngineRpm, double const PositionRpm, double const Core) const
{
	if (Position <= 0 || Position >= static_cast<int>(positions))
	{
		return 0.0;
	}
	if (Position < config.settingFromPosition)
	{
		// the first positions have no regulating winding: their setting goes with the speed of the engine alone
		return PositionRpm > 0.0 ? config.lowSettings[Position] * EngineRpm / PositionRpm : 0.0;
	}
	auto const tachometric{std::max(0.0, config.settingA + config.settingB * EngineRpm)};
	auto const regulated{Position >= config.regulator.fromPosition ? 1.0 - config.regulator.share * (1.0 - Core) : 1.0};
	return tachometric * regulated;
}

double SelectiveExcitation::Emf(double const FieldCurrent, double const EngineRpm) const
{
	if (config.generatorRpm <= 0.0)
	{
		return 0.0;
	}
	return EngineRpm / config.generatorRpm * (config.emfA * std::tanh(FieldCurrent / config.emfB) + config.emfC * FieldCurrent);
}

double SelectiveExcitation::ExciterPower() const
{
	// the exciter at an efficiency of 0.85 and its losses running light
	return std::max(exciterVoltage * fieldCurrent, 0.0) / 0.85 + 400.0;
}

double SelectiveExcitation::emergencyOutput(int const Position) const
{
	if (Position <= 0)
	{
		return 0.0;
	}
	return Position <= config.emergency.lowPositions ? config.emergency.low : config.emergency.high;
}

void SelectiveExcitation::updateRegulator(Inputs const &In)
{
	if (In.setRack < 0.0 || In.position < config.regulator.fromPosition || In.emergency || config.regulator.time <= 0.0)
	{
		// with no regulation the core goes out, the excitation to the full of the setting
		core = config.regulator.time > 0.0 ? std::min(1.0, core + In.dt / config.regulator.time) : 1.0;
		return;
	}
	if (In.rack > In.setRack * (1.0 + config.regulator.deadBand))
	{
		core = std::max(0.0, core - In.dt / config.regulator.time);
	}
	else if (In.rack < In.setRack * (1.0 - config.regulator.deadBand))
	{
		core = std::min(1.0, core + In.dt / config.regulator.time);
	}
}

double SelectiveExcitation::Update(Inputs const &In)
{
	if (In.dt <= 0.0)
	{
		return emf;
	}
	updateRegulator(In);
	auto const steps{std::max(1, static_cast<int>(std::ceil(In.dt / maxStep)))};
	auto const h{In.dt / steps};
	auto const fieldResistance{copper(config.fieldResistance, In.fieldTemperature)};
	auto const inductance{config.fieldTime * config.fieldResistance};
	auto const exciterRpm{In.engineRpm * config.exciter.ratio};
	setting = In.excited ? Setting(In.position, In.engineRpm, In.positionRpm, core) : 0.0;
	signal = std::max({In.voltage, config.currentRatio * In.current, config.slope * (In.voltage + config.currentRatio * In.current)});
	for (int i = 0; i < steps; ++i)
	{
		auto target{0.0};
		if (In.excited && In.emergency)
		{
			target = emergencyOutput(In.position);
		}
		else if (In.excited && setting > 0.0)
		{
			target = config.amplistat.outputMin + config.amplistat.bias + config.amplistat.gain * (setting - signal) - config.stabiliser.gain * stabilising;
			target = std::clamp(target, config.amplistat.outputMin, config.amplistat.outputMax);
		}
		auto const previous{exciterVoltage};
		output += (target - output) * std::min(1.0, h / std::max(config.amplistat.time, h));
		// the demagnetising winding is fed whenever the exciter turns
		auto const turns{config.exciter.magnetisingTurns * output - (exciterRpm > 0.0 ? config.exciter.demagnetisingTurns * config.exciter.demagnetisingCurrent : 0.0)};
		auto const exciterEmf{config.exciter.rpm > 0.0 ? exciterRpm / config.exciter.rpm * config.exciter.emf * std::tanh(turns / config.exciter.ampereTurns) : 0.0};
		fieldCurrent += (exciterEmf - (fieldResistance + config.exciter.resistance) * fieldCurrent) / inductance * h;
		// the field of the generator can't take its current back through the exciter
		fieldCurrent = std::max(fieldCurrent, 0.0);
		exciterVoltage = exciterEmf - config.exciter.resistance * fieldCurrent;
		auto const rate{(exciterVoltage - previous) / h};
		stabilising += (rate - stabilising) * std::min(1.0, h / std::max(config.stabiliser.time, h));
	}
	emf = Emf(fieldCurrent, In.engineRpm);
	return emf;
}

void SelectiveExcitation::Restore(State const &Saved)
{
	output = Saved.output;
	fieldCurrent = Saved.fieldCurrent;
	exciterVoltage = Saved.exciterVoltage;
	stabilising = Saved.stabilising;
	core = Saved.core;
}

} // namespace physics::st44
