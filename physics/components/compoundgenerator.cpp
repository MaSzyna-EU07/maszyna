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

namespace
{

// the temperature the resistance of a winding is given at [deg C]
constexpr double referenceTemperature{20.0};

// a measured curve at X: linear between its points and past its ends
double curve(std::vector<physics::CompoundGenerator::CurvePoint> const &Points, double const X, bool const Slope = false)
{
	auto upper{std::size_t{1}};
	while (upper + 1 < Points.size() && Points[upper].x < X)
	{
		++upper;
	}
	auto const &from{Points[upper - 1]};
	auto const &to{Points[upper]};
	auto const slope{(to.y - from.y) / (to.x - from.x)};
	return Slope ? slope : from.y + slope * (X - from.x);
}

} // namespace

double physics::CompoundGenerator::fieldWindingResistance() const
{
	return config.fieldResistance * (copperZero + (config.windingsFollowArmature ? temperature : config.fieldTemperature)) / (copperZero + referenceTemperature);
}

double physics::CompoundGenerator::shuntCircuitResistance(bool const excited) const
{
	if (config.shuntResistance <= 0.0)
	{
		return 0.0;
	}
	auto const winding{config.shuntWindingResistance * (copperZero + (config.windingsFollowArmature ? temperature : referenceTemperature)) / (copperZero + referenceTemperature)};
	return config.shuntResistance + winding + (excited ? 0.0 : config.shuntOpenResistance);
}

double physics::CompoundGenerator::SeriesWindingResistance() const
{
	return config.seriesWindingResistance * (copperZero + temperature) / (copperZero + referenceTemperature);
}

void physics::CompoundGenerator::UpdateFieldFromExciter(double const exciterVoltage, bool const excited, double const terminalVoltage, double const dt)
{
	if (dt <= 0.0)
	{
		return;
	}
	auto const winding{fieldWindingResistance()};
	// implicit, steady with any step; the time of the winding stays as its resistance grows with the temperature
	auto const inductance{config.fieldTime * winding};
	fieldCurrent = (inductance / dt * fieldCurrent + std::max(exciterVoltage, 0.0)) / (inductance / dt + winding);
	if (auto const shunt{shuntCircuitResistance(excited)}; shunt > 0.0)
	{
		shuntCurrent += (std::max(terminalVoltage, 0.0) / shunt - shuntCurrent) * dt / (config.shuntTime + dt);
	}
}

double physics::CompoundGenerator::ExternalResistance(double const rheostat, int const position, bool const allGroups) const
{
	auto resistance{config.fixedResistance + rheostat};
	if (position <= 1)
	{
		resistance += config.startResistance1;
	}
	if (position <= 2)
	{
		resistance += config.startResistance2;
	}
	if (false == allGroups)
	{
		resistance += config.groupOutResistance;
	}
	return resistance;
}

double physics::CompoundGenerator::SupplyVoltage(double const generatorRpm) const
{
	if (config.fieldVoltageSpeed <= 0.0)
	{
		return config.fieldVoltage;
	}
	return config.fieldVoltage * std::clamp(generatorRpm / config.fieldVoltageSpeed, 0.0, 1.0);
}

void physics::CompoundGenerator::UpdateField(FieldInputs const &in)
{
	if (in.dt <= 0.0)
	{
		return;
	}
	auto const winding{fieldWindingResistance()};
	// the time of the winding stays as its resistance grows with the temperature
	auto const inductance{config.fieldTime * winding};
	auto const damped{config.dampingResistance > 0.0};
	if (in.excited && in.supplyVoltage > 0.0)
	{
		auto const external{std::max(ExternalResistance(in.rheostat, in.position, in.allGroups), 1e-6)};
		// implicit: the winding and its damping resistor together behind the external resistance
		auto const conductance{1.0 / external + (damped ? 1.0 / config.dampingResistance : 0.0)};
		fieldCurrent = (inductance / in.dt * fieldCurrent + in.supplyVoltage / external / conductance) / (inductance / in.dt + winding + 1.0 / conductance);
	}
	else if (damped)
	{
		// the field dies away through the damping resistor
		fieldCurrent = inductance / in.dt * fieldCurrent / (inductance / in.dt + winding + config.dampingResistance);
	}
	else
	{
		fieldCurrent = 0.0;
	}
	if (auto const shunt{shuntCircuitResistance(in.excited)}; shunt > 0.0)
	{
		shuntCurrent += (std::max(in.terminalVoltage, 0.0) / shunt - shuntCurrent) * in.dt / (config.shuntTime + in.dt);
	}
}

double physics::CompoundGenerator::RatedEmf(double const ampereturns) const
{
	if (config.magnetisation.size() > 1)
	{
		// the excitation turned round takes the residual field down, the generator giving no voltage the other way
		return std::max(curve(config.magnetisation, std::max(ampereturns, 0.0)) + std::min(ampereturns, 0.0) * curve(config.magnetisation, 0.0, true), 0.0);
	}
	auto const magnitude{std::abs(ampereturns)};
	auto const rise{config.emfSaturation * std::tanh(magnitude / config.emfKnee) + config.emfSlope * magnitude};
	// the series winding stronger than the others turns the field round against the residual one
	return ampereturns >= 0.0 ? config.emfResidual + rise : config.emfResidual - rise;
}

double physics::CompoundGenerator::Emf(double const generatorRpm, double const armatureCurrent) const
{
	return generatorRpm / config.ratedSpeed * RatedEmf(Excitation(armatureCurrent));
}

double physics::CompoundGenerator::ratedEmfSlope(double const ampereturns) const
{
	if (config.magnetisation.size() > 1)
	{
		return curve(config.magnetisation, std::max(ampereturns, 0.0), true);
	}
	auto const cosh{std::cosh(ampereturns / config.emfKnee)};
	return config.emfSaturation / config.emfKnee / (cosh * cosh) + config.emfSlope;
}

double physics::CompoundGenerator::EmfSlope(double const generatorRpm, double const armatureCurrent) const
{
	// the excitation the current of the armature takes away for each of its amperes
	auto const demagnetising{config.seriesTurns + 2.0e-6 * config.armatureReactionSquare * armatureCurrent};
	return -generatorRpm / config.ratedSpeed * demagnetising * ratedEmfSlope(Excitation(armatureCurrent));
}

double physics::CompoundGenerator::IronLoss(double const generatorRpm, double const armatureCurrent) const
{
	if (config.ironLoss.size() < 2)
	{
		return 0.0;
	}
	return curve(config.ironLoss, RatedEmf(Excitation(armatureCurrent))) * std::pow(std::max(generatorRpm, 0.0) / config.ratedSpeed, constantLossExponent);
}

double physics::CompoundGenerator::ArmatureResistance() const
{
	return config.armatureResistance * (copperZero + temperature) / (copperZero + config.armatureTemperature);
}

double physics::CompoundGenerator::TerminalVoltage(double const generatorRpm, double const armatureCurrent) const
{
	return Emf(generatorRpm, armatureCurrent) - ArmatureResistance() * armatureCurrent - (armatureCurrent > 0.0 ? config.brushDrop : 0.0);
}

double physics::CompoundGenerator::ConstantLoss(double const generatorRpm) const
{
	return config.constantLoss * std::pow(std::max(generatorRpm, 0.0) / config.ratedSpeed, constantLossExponent);
}

double physics::CompoundGenerator::ShaftPower(double const generatorRpm, double const armatureCurrent) const
{
	return (Emf(generatorRpm, armatureCurrent) * armatureCurrent + ConstantLoss(generatorRpm) + IronLoss(generatorRpm, armatureCurrent)) / config.gearEfficiency;
}

void physics::CompoundGenerator::Heat(double const armatureCurrent, double const ambient, double const dt, double const cooling)
{
	// the winding which heats the armature: with HeatRes its own, growing with its temperature, the continuous rating
	// reaching TempRise over the air of 20 deg C
	auto const warm{config.heatResistance > 0.0};
	auto const heating{warm ? config.heatResistance * (copperZero + temperature) / (copperZero + referenceTemperature) : config.armatureResistance};
	auto const rated{warm ? config.heatResistance * (copperZero + referenceTemperature + config.temperatureRise) / (copperZero + referenceTemperature) : config.armatureResistance};
	auto const ratedCooling{config.ratedCurrent * config.ratedCurrent * rated / config.temperatureRise};
	if (ratedCooling <= 0.0 || config.thermalTime <= 0.0)
	{
		return;
	}
	auto const heat{armatureCurrent * armatureCurrent * heating};
	temperature += (heat - ratedCooling * cooling * (temperature - ambient)) / (ratedCooling * config.thermalTime) * dt;
}

void physics::CompoundGenerator::Restore(State const &saved)
{
	fieldCurrent = saved.fieldCurrent;
	shuntCurrent = saved.shuntCurrent;
	temperature = saved.temperature;
}
