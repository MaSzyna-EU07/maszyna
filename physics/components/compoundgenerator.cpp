/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/compoundgenerator.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{

// the temperature the resistance of a winding is given at [deg C]
constexpr double referenceTemperature{20.0};
// the most the starter's current is looked for up to [A]
constexpr double starterCurrentLimit{6000.0};
constexpr int starterIterations{50};

} // namespace

double physics::CompoundGenerator::fieldWindingResistance() const
{
	return config.fieldResistance * (copperZero + config.fieldTemperature) / (copperZero + referenceTemperature);
}

double physics::CompoundGenerator::ExternalResistance(double const Rheostat, int const Position, bool const AllGroups) const
{
	auto resistance{config.fixedResistance + Rheostat};
	if (Position <= 1)
	{
		resistance += config.startResistance1;
	}
	if (Position <= 2)
	{
		resistance += config.startResistance2;
	}
	if (false == AllGroups)
	{
		resistance += config.groupOutResistance;
	}
	return resistance;
}

double physics::CompoundGenerator::SupplyVoltage(double const GeneratorRpm) const
{
	if (config.fieldVoltageSpeed <= 0.0)
	{
		return config.fieldVoltage;
	}
	return config.fieldVoltage * std::clamp(GeneratorRpm / config.fieldVoltageSpeed, 0.0, 1.0);
}

void physics::CompoundGenerator::UpdateField(FieldInputs const &In)
{
	if (In.dt <= 0.0)
	{
		return;
	}
	auto const winding{fieldWindingResistance()};
	// the time of the winding stays as its resistance grows with the temperature
	auto const inductance{config.fieldTime * winding};
	auto const damped{config.dampingResistance > 0.0};
	if (In.excited && In.supplyVoltage > 0.0)
	{
		auto const external{std::max(ExternalResistance(In.rheostat, In.position, In.allGroups), 1e-6)};
		// implicit: the winding and its damping resistor together behind the external resistance
		auto const conductance{1.0 / external + (damped ? 1.0 / config.dampingResistance : 0.0)};
		fieldCurrent = (inductance / In.dt * fieldCurrent + In.supplyVoltage / external / conductance) / (inductance / In.dt + winding + 1.0 / conductance);
	}
	else if (damped)
	{
		// the field dies away through the damping resistor
		fieldCurrent = inductance / In.dt * fieldCurrent / (inductance / In.dt + winding + config.dampingResistance);
	}
	else
	{
		fieldCurrent = 0.0;
	}
	if (config.shuntResistance > 0.0)
	{
		shuntCurrent += (std::max(In.terminalVoltage, 0.0) / config.shuntResistance - shuntCurrent) * In.dt / (config.shuntTime + In.dt);
	}
}

double physics::CompoundGenerator::RatedEmf(double const Excitation) const
{
	auto const magnitude{std::abs(Excitation)};
	auto const rise{config.emfSaturation * std::tanh(magnitude / config.emfKnee) + config.emfSlope * magnitude};
	// the series winding stronger than the others turns the field round against the residual one
	return Excitation >= 0.0 ? config.emfResidual + rise : config.emfResidual - rise;
}

double physics::CompoundGenerator::Emf(double const GeneratorRpm, double const ArmatureCurrent) const
{
	return GeneratorRpm / config.ratedSpeed * RatedEmf(Excitation(ArmatureCurrent));
}

double physics::CompoundGenerator::EmfSlope(double const GeneratorRpm, double const ArmatureCurrent) const
{
	auto const cosh{std::cosh(Excitation(ArmatureCurrent) / config.emfKnee)};
	return -GeneratorRpm / config.ratedSpeed * config.seriesTurns * (config.emfSaturation / config.emfKnee / (cosh * cosh) + config.emfSlope);
}

double physics::CompoundGenerator::ArmatureResistance() const
{
	return config.armatureResistance * (copperZero + temperature) / (copperZero + config.armatureTemperature);
}

double physics::CompoundGenerator::TerminalVoltage(double const GeneratorRpm, double const ArmatureCurrent) const
{
	return Emf(GeneratorRpm, ArmatureCurrent) - ArmatureResistance() * ArmatureCurrent - (ArmatureCurrent > 0.0 ? config.brushDrop : 0.0);
}

double physics::CompoundGenerator::ConstantLoss(double const GeneratorRpm) const
{
	return config.constantLoss * std::pow(std::max(GeneratorRpm, 0.0) / config.ratedSpeed, constantLossExponent);
}

double physics::CompoundGenerator::ShaftPower(double const GeneratorRpm, double const ArmatureCurrent) const
{
	return (Emf(GeneratorRpm, ArmatureCurrent) * ArmatureCurrent + ConstantLoss(GeneratorRpm)) / config.gearEfficiency;
}

physics::CompoundGenerator::Starter physics::CompoundGenerator::Start(double const BatteryEmf, double const BatteryResistance, double const EngineRevolutions) const
{
	auto const resistance{BatteryResistance + config.armatureResistance + config.starterResistance};
	auto const ratedOmega{config.ratedSpeed * std::numbers::pi / 30.0};
	auto const omega{2.0 * std::numbers::pi * EngineRevolutions * config.gearRatio};
	// the series winding alone excites it, with what the shunt one still carries
	auto const flux{[this, ratedOmega](double const Current) { return RatedEmf(config.seriesTurns * std::abs(Current) + config.shuntTurns * shuntCurrent) / ratedOmega; }};
	auto low{0.0};
	auto high{starterCurrentLimit};
	for (int i = 0; i < starterIterations; ++i)
	{
		auto const current{0.5 * (low + high)};
		if (BatteryEmf - resistance * current - config.brushDrop - flux(current) * omega > 0.0)
		{
			low = current;
		}
		else
		{
			high = current;
		}
	}
	auto const current{0.5 * (low + high)};
	return {current, flux(current) * current * config.gearRatio};
}

void physics::CompoundGenerator::Heat(double const ArmatureCurrent, double const Ambient, double const dt)
{
	auto const cooling{config.ratedCurrent * config.ratedCurrent * config.armatureResistance / config.temperatureRise};
	if (cooling <= 0.0 || config.thermalTime <= 0.0)
	{
		return;
	}
	auto const heat{ArmatureCurrent * ArmatureCurrent * config.armatureResistance};
	temperature += (heat - cooling * (temperature - Ambient)) / (cooling * config.thermalTime) * dt;
}

void physics::CompoundGenerator::Restore(State const &Saved)
{
	fieldCurrent = Saved.fieldCurrent;
	shuntCurrent = Saved.shuntCurrent;
	temperature = Saved.temperature;
}
