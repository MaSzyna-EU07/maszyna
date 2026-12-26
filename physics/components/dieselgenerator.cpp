/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/dieselgenerator.h"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace physics
{

namespace dieselelectric
{

namespace
{

constexpr int balanceIterations{40};
// the smallest current the balance looks at [A], under which the motors give no electromotive force to speak of
constexpr double smallestCurrent{1e-6};

// what is left of the voltage of the generator past the motors at the current: falls as the current grows
double balanceMargin(BalanceInput const &Input, double const Current)
{
	auto const motorCurrent{Current / Input.motors};
	if (Input.seriesMotor != nullptr)
	{
		// the motor by its own curve: its electromotive force and the drop on its circuit and its brushes
		auto const &motor{*Input.seriesMotor};
		auto const resistance{motor.Resistance(Input.fieldShare, motor.config.resistanceTemperature)};
		return Input.voltageScale * TableVoltage(Input.table, Current) - motor.Flux(motorCurrent, Input.fieldShare) * Input.motorOmega - resistance * motorCurrent -
		       motor.BrushDrop(motorCurrent);
	}
	auto const fluxConstant{motorCurrent > 0.0 ? MotorMoment(Input.motor, motorCurrent) / (motorCurrent * Input.efficiency) : 0.0};
	return Input.voltageScale * TableVoltage(Input.table, Current) - fluxConstant * Input.motorOmega - Input.motorResistance * motorCurrent - Input.brushDrop;
}

double balancedCurrent(BalanceInput const &Input)
{
	auto high{Input.table.back().current};
	if (balanceMargin(Input, high) >= 0.0)
	{
		return high;
	}
	if (balanceMargin(Input, smallestCurrent) <= 0.0)
	{
		return 0.0;
	}
	auto low{0.0};
	for (int i = 0; i < balanceIterations; ++i)
	{
		auto const middle{0.5 * (low + high)};
		if (balanceMargin(Input, middle) > 0.0)
		{
			low = middle;
		}
		else
		{
			high = middle;
		}
	}
	return 0.5 * (low + high);
}

} // namespace

double MotorMoment(MotorCurve const &Motor, double const Current)
{
	if (Motor.mfi > 0.0 && Current > Motor.fi / Motor.mfi + Motor.mIsat)
	{
		return Motor.mfi * (Current - Motor.mIsat);
	}
	return Motor.Isat > 0.0 ? Current * Current / Motor.Isat : 0.0;
}

double TableVoltage(std::span<GeneratorPoint const> const Table, double const Current)
{
	if (Table.empty())
	{
		return 0.0;
	}
	if (Current <= Table.front().current)
	{
		return Table.front().voltage;
	}
	auto const next{std::ranges::find_if(Table, [Current](GeneratorPoint const &Point) { return Point.current >= Current; })};
	if (next == Table.end())
	{
		return Table.back().voltage;
	}
	auto const &previous{*std::prev(next)};
	auto const span{next->current - previous.current};
	if (span <= 0.0)
	{
		return next->voltage;
	}
	return std::lerp(previous.voltage, next->voltage, (Current - previous.current) / span);
}

BalanceResult BalanceCurrent(BalanceInput const &Input)
{
	if (Input.table.empty() || Input.motors <= 0 || Input.voltageScale <= 0.0)
	{
		return {};
	}
	auto const current{balancedCurrent(Input)};
	if (current <= 0.0)
	{
		return {};
	}
	auto const motorCurrent{current / Input.motors};
	// the moments of MotorParamTable include the efficiency of the transmission, that of DEMotor: is the shaft's
	auto const moment{Input.seriesMotor != nullptr ? Input.seriesMotor->Moment(motorCurrent, Input.motorOmega, Input.fieldShare) * Input.efficiency : MotorMoment(Input.motor, motorCurrent)};
	return {current, Input.voltageScale * TableVoltage(Input.table, current), moment};
}

} // namespace dieselelectric

void DieselGenerator::AddPoint(int const Position, dieselelectric::GeneratorPoint const Point)
{
	auto &table{config.tables[static_cast<std::size_t>(Position)]};
	auto const place{std::ranges::upper_bound(table, Point.current, {}, &dieselelectric::GeneratorPoint::current)};
	table.insert(place, Point);
}

void DieselGenerator::AddEmergencyPoint(int const Position, dieselelectric::GeneratorPoint const Point)
{
	auto &table{config.emergencyTables[static_cast<std::size_t>(Position)]};
	auto const place{std::ranges::upper_bound(table, Point.current, {}, &dieselelectric::GeneratorPoint::current)};
	table.insert(place, Point);
}

void DieselGenerator::AddShuntPoint(int const Position, dieselelectric::GeneratorPoint const Point)
{
	auto &table{config.shuntTables[static_cast<std::size_t>(Position)]};
	auto const place{std::ranges::upper_bound(table, Point.current, {}, &dieselelectric::GeneratorPoint::current)};
	table.insert(place, Point);
}

double DieselGenerator::FieldShare(int const Stage) const
{
	if (Stage <= 0 || config.fieldShares.empty())
	{
		return 1.0;
	}
	return config.fieldShares[std::min(static_cast<std::size_t>(Stage), config.fieldShares.size() - 1)];
}

bool DieselGenerator::HasTables() const
{
	return std::ranges::any_of(config.tables, [](Table const &Points) { return false == Points.empty(); });
}

bool DieselGenerator::HasEmergencyTables() const
{
	return std::ranges::any_of(config.emergencyTables, [](Table const &Points) { return false == Points.empty(); });
}

bool DieselGenerator::HasShuntTables() const
{
	return std::ranges::any_of(config.shuntTables, [](Table const &Points) { return false == Points.empty(); });
}

DieselGenerator::Table const &DieselGenerator::tableOf(int const Position, bool const Emergency, bool const Shunted) const
{
	auto const index{static_cast<std::size_t>(Position)};
	if (Emergency && HasEmergencyTables())
	{
		return config.emergencyTables[index];
	}
	// a position without a row of DEGenUIShunt keeps its own table shunted too
	if (Shunted && false == config.shuntTables[index].empty())
	{
		return config.shuntTables[index];
	}
	return config.tables[index];
}

void DieselGenerator::Restore(State const &Saved)
{
	excitation = Saved.excitation;
	field = Saved.field;
	loadRegulator = Saved.loadRegulator;
	filteredPower = Saved.filteredPower;
	lastPosition = Saved.position;
	lastCurrent = Saved.current;
	lastEmergency = Saved.emergency;
	lastShunted = Saved.shunted;
}

dieselelectric::BalanceResult DieselGenerator::Update(Inputs const &In)
{
	updateExcitation(In.excited, In.dt);
	if (In.position < 0 || static_cast<std::size_t>(In.position) >= positions)
	{
		return {};
	}
	auto const &table{tableOf(In.position, In.emergency, In.shunted)};
	// the generator's electromotive force goes with its speed and with its field, which the exciter driven by the engine
	// gives with the speed too
	auto const speedRatio{std::clamp(In.engineSpeedRatio, 0.0, maxSpeedRatio)};
	updateField(In, table, speedRatio);
	lastPosition = In.position;
	lastEmergency = In.emergency;
	lastShunted = In.shunted;
	dieselelectric::BalanceInput const balance{
	    .table = table,
	    .voltageScale = speedRatio * field * loadRegulator,
	    .motor = In.motor,
	    .motors = In.motors,
	    .motorResistance = In.motorResistance,
	    .efficiency = In.efficiency,
	    .motorOmega = In.motorOmega,
	    .seriesMotor = HasMotor() ? &config.motor : nullptr,
	    .fieldShare = In.fieldShare,
	};
	if (false == In.circuitClosed)
	{
		// no load: the voltage of the table at no current
		updateLoadRegulator(In, table, 0.0);
		lastCurrent = 0.0;
		return {0.0, balance.voltageScale * dieselelectric::TableVoltage(table, 0.0), 0.0};
	}
	auto const result{dieselelectric::BalanceCurrent(balance)};
	updateLoadRegulator(In, table, result.current * result.voltage / 1000.0);
	lastCurrent = result.current;
	return result;
}

void DieselGenerator::updateField(Inputs const &In, Table const &Points, double const SpeedRatio)
{
	auto const target{excitation * SpeedRatio};
	if (config.fieldTime <= 0.0)
	{
		field = target;
		return;
	}
	if (lastPosition >= 0 && (lastPosition != In.position || lastEmergency != In.emergency || lastShunted != In.shunted))
	{
		// the field doesn't jump with the position: the same voltage at the same current, with the table of the new one.
		// the contact of the shunting raises the excitation through the field's own lag, as the position does
		auto const before{dieselelectric::TableVoltage(tableOf(lastPosition, lastEmergency, lastShunted), lastCurrent)};
		auto const after{dieselelectric::TableVoltage(Points, lastCurrent)};
		field = after > 0.0 ? field * before / after : 0.0;
	}
	// implicit, steady with any step
	field += (target - field) * In.dt / (config.fieldTime + In.dt);
}

void DieselGenerator::updateExcitation(bool const Excited, double const Dt)
{
	auto const target{Excited ? 1.0 : 0.0};
	if (config.excitationTime <= 0.0)
	{
		excitation = target;
		return;
	}
	// implicit, steady with any step
	excitation += (target - excitation) * Dt / (config.excitationTime + Dt);
}

// the pilot of the regulator compares the load of the engine, as it follows it, with the load set for the position: over
// it, the rheostat takes the excitation down; under it, with the engine at its revolutions, up, to that of the table
void DieselGenerator::updateLoadRegulator(Inputs const &In, Table const &Points, double const Power)
{
	// the table is the steady state with the regulator settled: no load of it moves the regulator
	auto setPower{In.setPower};
	for (auto const &point : Points)
	{
		setPower = std::max(setPower, point.current * point.voltage / 1000.0);
	}
	if (In.towardsMinimum && config.loadRegulatorTime > 0.0 && In.excited)
	{
		// the coil RW: the rheostat towards the least excitation at its full speed, whatever the pilot says
		filteredPower += (Power - filteredPower) * std::min(In.dt / loadFilterTime, 1.0);
		loadRegulator = std::max(loadRegulator - In.dt / config.loadRegulatorTime, 0.0);
		return;
	}
	if (config.loadRegulatorTime <= 0.0 || false == In.excited || setPower <= 0.0)
	{
		// the solenoid of the position takes the rheostat back to where the regulator starts
		loadRegulator = 1.0;
		filteredPower = Power;
		return;
	}
	filteredPower += (Power - filteredPower) * std::min(In.dt / loadFilterTime, 1.0);
	auto error{(filteredPower - setPower) / setPower};
	if (In.speedShortfall > overloadSpeedBand)
	{
		// the engine overloaded, falling under its set speed: the pilot takes the excitation down the faster the more
		error = std::max(error, loadDeadBand + loadFullError * (In.speedShortfall - overloadSpeedBand) / overloadFullShortfall);
	}
	if (std::abs(error) < loadDeadBand)
	{
		return;
	}
	auto const fullError{error > 0.0 ? loadFullError : loadFullShortfall};
	auto const speed{std::clamp((error - std::copysign(loadDeadBand, error)) / fullError, -1.0, 1.0) / config.loadRegulatorTime};
	if (speed < 0.0 && false == In.atSetSpeed)
	{
		return;
	}
	loadRegulator = std::clamp(loadRegulator - speed * In.dt, 0.0, 1.0);
}

} // namespace physics
