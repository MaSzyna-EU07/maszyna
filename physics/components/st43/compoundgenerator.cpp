/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/st43/compoundgenerator.h"

#include <algorithm>
#include <cmath>

namespace
{

// the temperature the resistance of a winding is given at [deg C]
constexpr double referenceTemperature{20.0};

} // namespace

double physics::st43::CompoundGenerator::fieldWindingResistance() const
{
	return config.field.resistance * (copperZero + (config.windingsFollowArmature ? temperature : config.field.temperature)) / (copperZero + referenceTemperature);
}

double physics::st43::CompoundGenerator::shuntCircuitResistance(bool const excited) const
{
	if (config.shunt.resistance <= 0.0)
	{
		return 0.0;
	}
	auto const winding{config.shunt.windingResistance * (copperZero + (config.windingsFollowArmature ? temperature : referenceTemperature)) / (copperZero + referenceTemperature)};
	return config.shunt.resistance + winding + (excited ? 0.0 : config.shunt.openResistance);
}

double physics::st43::CompoundGenerator::SeriesWindingResistance() const
{
	return config.seriesWindingResistance * (copperZero + temperature) / (copperZero + referenceTemperature);
}

void physics::st43::CompoundGenerator::UpdateFieldFromExciter(double const exciterVoltage, bool const excited, double const terminalVoltage, double const dt)
{
	if (dt <= 0.0)
	{
		return;
	}
	auto const winding{fieldWindingResistance()};
	// implicit, steady with any step; the time of the winding stays as its resistance grows with the temperature
	auto const inductance{config.field.time * winding};
	fieldCurrent = (inductance / dt * fieldCurrent + std::max(exciterVoltage, 0.0)) / (inductance / dt + winding);
	if (auto const shunt{shuntCircuitResistance(excited)}; shunt > 0.0)
	{
		shuntCurrent += (std::max(terminalVoltage, 0.0) / shunt - shuntCurrent) * dt / (config.shunt.time + dt);
	}
}

double physics::st43::CompoundGenerator::ExternalResistance(double const rheostat, int const position, bool const allGroups) const
{
	auto resistance{config.fieldCircuit.fixed + rheostat};
	if (position <= 1)
	{
		resistance += config.fieldCircuit.start1;
	}
	if (position <= 2)
	{
		resistance += config.fieldCircuit.start2;
	}
	if (false == allGroups)
	{
		resistance += config.fieldCircuit.groupOut;
	}
	return resistance;
}

double physics::st43::CompoundGenerator::SupplyVoltage(double const generatorRpm) const
{
	if (config.field.voltageSpeed <= 0.0)
	{
		return config.field.voltage;
	}
	return config.field.voltage * std::clamp(generatorRpm / config.field.voltageSpeed, 0.0, 1.0);
}

void physics::st43::CompoundGenerator::UpdateField(FieldInputs const &in)
{
	if (in.dt <= 0.0)
	{
		return;
	}
	auto const winding{fieldWindingResistance()};
	// the time of the winding stays as its resistance grows with the temperature
	auto const inductance{config.field.time * winding};
	auto const damped{config.fieldCircuit.damping > 0.0};
	if (in.excited && in.supplyVoltage > 0.0)
	{
		auto const external{std::max(ExternalResistance(in.rheostat, in.position, in.allGroups), 1e-6)};
		// implicit: the winding and its damping resistor together behind the external resistance
		auto const conductance{1.0 / external + (damped ? 1.0 / config.fieldCircuit.damping : 0.0)};
		fieldCurrent = (inductance / in.dt * fieldCurrent + in.supplyVoltage / external / conductance) / (inductance / in.dt + winding + 1.0 / conductance);
	}
	else if (damped)
	{
		// the field dies away through the damping resistor
		fieldCurrent = inductance / in.dt * fieldCurrent / (inductance / in.dt + winding + config.fieldCircuit.damping);
	}
	else
	{
		fieldCurrent = 0.0;
	}
	if (auto const shunt{shuntCircuitResistance(in.excited)}; shunt > 0.0)
	{
		shuntCurrent += (std::max(in.terminalVoltage, 0.0) / shunt - shuntCurrent) * in.dt / (config.shunt.time + in.dt);
	}
}

double physics::st43::CompoundGenerator::RatedEmf(double const ampereturns) const
{
	if (config.magnetisation.size() > 1)
	{
		// the excitation turned round takes the residual field down, the generator giving no voltage the other way
		return std::max(CurveValue(config.magnetisation, std::max(ampereturns, 0.0)) + std::min(ampereturns, 0.0) * CurveSlope(config.magnetisation, 0.0), 0.0);
	}
	auto const magnitude{std::abs(ampereturns)};
	auto const rise{config.emf.saturation * std::tanh(magnitude / config.emf.knee) + config.emf.slope * magnitude};
	// the series winding stronger than the others turns the field round against the residual one
	return ampereturns >= 0.0 ? config.emf.residual + rise : config.emf.residual - rise;
}

double physics::st43::CompoundGenerator::Emf(double const generatorRpm, double const armatureCurrent) const
{
	return generatorRpm / config.ratedSpeed * RatedEmf(Excitation(armatureCurrent));
}

double physics::st43::CompoundGenerator::ratedEmfSlope(double const ampereturns) const
{
	if (config.magnetisation.size() > 1)
	{
		return CurveSlope(config.magnetisation, std::max(ampereturns, 0.0));
	}
	auto const cosh{std::cosh(ampereturns / config.emf.knee)};
	return config.emf.saturation / config.emf.knee / (cosh * cosh) + config.emf.slope;
}

double physics::st43::CompoundGenerator::EmfSlope(double const generatorRpm, double const armatureCurrent) const
{
	// the excitation the current of the armature takes away for each of its amperes
	auto const demagnetising{config.seriesTurns + 2.0e-6 * config.armature.reactionSquare * armatureCurrent};
	return -generatorRpm / config.ratedSpeed * demagnetising * ratedEmfSlope(Excitation(armatureCurrent));
}

double physics::st43::CompoundGenerator::IronLoss(double const generatorRpm, double const armatureCurrent) const
{
	if (config.ironLoss.size() < 2)
	{
		return 0.0;
	}
	return CurveValue(config.ironLoss, RatedEmf(Excitation(armatureCurrent))) * std::pow(std::max(generatorRpm, 0.0) / config.ratedSpeed, constantLossExponent);
}

double physics::st43::CompoundGenerator::ArmatureResistance() const
{
	return config.armature.resistance * (copperZero + temperature) / (copperZero + config.armature.temperature);
}

double physics::st43::CompoundGenerator::TerminalVoltage(double const generatorRpm, double const armatureCurrent) const
{
	return Emf(generatorRpm, armatureCurrent) - ArmatureResistance() * armatureCurrent - (armatureCurrent > 0.0 ? config.brushDrop : 0.0);
}

double physics::st43::CompoundGenerator::ConstantLoss(double const generatorRpm) const
{
	return config.constantLoss * std::pow(std::max(generatorRpm, 0.0) / config.ratedSpeed, constantLossExponent);
}

double physics::st43::CompoundGenerator::ShaftPower(double const generatorRpm, double const armatureCurrent) const
{
	return (Emf(generatorRpm, armatureCurrent) * armatureCurrent + ConstantLoss(generatorRpm) + IronLoss(generatorRpm, armatureCurrent)) / config.gearEfficiency;
}

void physics::st43::CompoundGenerator::Heat(double const armatureCurrent, double const ambient, double const dt, double const cooling)
{
	// the winding which heats the armature: with HeatRes its own, growing with its temperature, the continuous rating
	// reaching TempRise over the air of 20 deg C
	auto const warm{config.armature.heatResistance > 0.0};
	auto const heating{warm ? config.armature.heatResistance * (copperZero + temperature) / (copperZero + referenceTemperature) : config.armature.resistance};
	auto const rated{warm ? config.armature.heatResistance * (copperZero + referenceTemperature + config.rating.temperatureRise) / (copperZero + referenceTemperature) : config.armature.resistance};
	auto const ratedCooling{config.rating.current * config.rating.current * rated / config.rating.temperatureRise};
	if (ratedCooling <= 0.0 || config.rating.thermalTime <= 0.0)
	{
		return;
	}
	auto const heat{armatureCurrent * armatureCurrent * heating};
	temperature += (heat - ratedCooling * cooling * (temperature - ambient)) / (ratedCooling * config.rating.thermalTime) * dt;
}

void physics::st43::CompoundGenerator::Restore(State const &saved)
{
	fieldCurrent = saved.fieldCurrent;
	shuntCurrent = saved.shuntCurrent;
	temperature = saved.temperature;
}
