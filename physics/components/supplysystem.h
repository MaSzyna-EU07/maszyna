/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the supply systems of a multi-system vehicle with induction motors, the sections SupplySystem1: .. SupplySystem4: of the
// .fiz. each says at what voltage it's picked and what of the drive is different on it; the rest stays as Power: and Engine:
// give it. the vehicle picks the system by the voltage of the wire while its line breaker is open, and keeps it as long as
// the breaker is closed. on its genset it has none of them, but what Power: and Engine: give

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "physics/components/inductionmotor.h"

namespace physics
{

// how much over MaxVoltage the overvoltage trip is without TripVoltage [V]
inline constexpr double tripMargin{200.0};

// the voltage of the overvoltage trip [V]
inline double TripVoltage(double const given, double const maxVoltage)
{
	return given > 0.0 ? given : maxVoltage + tripMargin;
}

// what a supply system sets in the vehicle
struct SupplyValues
{
	double minVoltage = 0.0; // [V]
	double maxVoltage = 0.0; // [V]
	double tripVoltage = 0.0; // [V], 0: from the most voltage
	InductionMotorWinding motor;
	InductionMotorConverter converter;
	InductionMotorTraction traction;
	InductionMotorBraking braking;
	double currentReserve = 0.0; // of the limit of the line current [A]
};

// a section SupplySystem<n>:, with the keys it gives
struct SupplySystem
{
	int number = 0; // of the section
	double nominalVoltage = 0.0; // Volt [V]
	double minVoltage = 0.0; // MinV [V]
	double maxVoltage = 0.0; // MaxVoltage [V]
	double tripVoltage = 0.0; // TripVoltage [V]
	std::optional<double> maxPower; // Pmax [kW]
	std::optional<double> maxCurrent; // Imax [A]
	std::optional<double> noLoadCurrent; // I0 [A]
	std::optional<double> maxLinkVoltage; // Uzmax [V]
	std::optional<double> brakingLinkVoltage; // Uzh [V]
	std::optional<double> brakingPower; // Ph [kW]
	std::optional<double> resistorPower; // PhRes [kW]
	std::optional<bool> recuperationOff; // RecupOff
	std::optional<double> currentReserve; // LineCurrentReserve [A]
	double recuperationMaxVoltage = 0.0; // RecupVMax [V], 0: MaxVoltage of the system
	bool delta = false; // Delta: the motors switched from star to delta

	bool Valid() const { return minVoltage > 0.0 && nominalVoltage >= minVoltage && maxVoltage >= nominalVoltage && (tripVoltage == 0.0 || tripVoltage >= maxVoltage); }
	// up to the overvoltage trip: between MaxVoltage and it the vehicle still runs, the braking energy going to the resistors
	bool Takes(double const voltage) const { return voltage >= minVoltage && voltage <= TripVoltage(tripVoltage, maxVoltage); }

	// what the vehicle has on this system, with what it has by Power: and Engine:
	SupplyValues Apply(SupplyValues values) const
	{
		values.minVoltage = minVoltage;
		values.maxVoltage = maxVoltage;
		values.tripVoltage = tripVoltage;
		if (maxPower.has_value())
		{
			values.traction.maxPower = *maxPower;
			values.traction.systemMaxPower = *maxPower;
		}
		values.traction.maxCurrent = maxCurrent.value_or(values.traction.maxCurrent);
		values.converter.noLoadCurrent = noLoadCurrent.value_or(values.converter.noLoadCurrent);
		values.converter.maxLinkVoltage = maxLinkVoltage.value_or(values.converter.maxLinkVoltage);
		values.converter.brakingLinkVoltage = brakingLinkVoltage.value_or(values.converter.brakingLinkVoltage);
		values.braking.maxPower = brakingPower.value_or(values.braking.maxPower);
		values.braking.resistorMaxPower = resistorPower.value_or(values.braking.resistorMaxPower);
		values.braking.recuperationOff = recuperationOff.value_or(values.braking.recuperationOff);
		// RecupVMax of Engine: is of another voltage, but says that the resistors take over gradually: here up to MaxVoltage
		if (recuperationMaxVoltage > 0.0)
		{
			values.braking.recuperationMaxVoltage = recuperationMaxVoltage;
		}
		else if (values.braking.recuperationMaxVoltage > 0.0)
		{
			values.braking.recuperationMaxVoltage = maxVoltage;
		}
		values.currentReserve = currentReserve.value_or(values.currentReserve);
		if (delta)
		{
			SwitchToDelta(values);
		}
		return values;
	}

  private:
	// a winding of the star has 1/sqrt(3) of the voltage between the phases, one of the delta all of it: the same flux takes
	// sqrt(3) times less voltage per hertz, and the same torque sqrt(3) times more current of the inverter
	static void SwitchToDelta(SupplyValues &values)
	{
		auto const ratio{std::sqrt(3.0)};
		values.motor.voltsPerHertz /= ratio;
		values.motor.torquePerCurrent /= ratio;
		values.motor.currentPerSlip *= ratio;
		values.converter.voltsPerHertz /= ratio;
		values.converter.brakingVoltsPerHertz /= ratio;
	}
};

class SupplySystems
{
  public:
	static constexpr int none{-1};

	bool Fitted() const { return false == systems.empty(); }
	int Count() const { return static_cast<int>(systems.size()); }
	// the system the vehicle is set to, none before it first had voltage
	int Active() const { return active; }
	// the number of its section, 0 with none
	int ActiveNumber() const { return active == none ? 0 : systems[active].number; }
	// the system of the section, none without it
	int Find(int const number) const
	{
		auto const found{std::ranges::find(systems, number, &SupplySystem::number)};
		return found == systems.end() ? none : static_cast<int>(found - systems.begin());
	}
	// its nominal voltage [V], 0 with none
	double NominalVoltage() const { return active == none ? 0.0 : systems[active].nominalVoltage; }

	// a section given again takes the place of the one before
	void Set(SupplySystem const &system)
	{
		if (auto const same{std::ranges::find(systems, system.number, &SupplySystem::number)}; same != systems.end())
		{
			*same = system;
			return;
		}
		systems.push_back(system);
	}

	// the system for the voltage: where two of them take it, the one whose nominal voltage it's nearer to, by their ratio
	int Pick(double const voltage) const
	{
		auto picked{none};
		auto nearest{std::numeric_limits<double>::max()};
		for (auto index = 0; index < Count(); ++index)
		{
			auto const &system{systems[index]};
			if (false == system.Takes(voltage))
			{
				continue;
			}
			if (auto const distance{std::abs(std::log(voltage / system.nominalVoltage))}; distance < nearest)
			{
				nearest = distance;
				picked = index;
			}
		}
		return picked;
	}

	// what Power: and Engine: give, kept from the first system the vehicle was set to; nothing before it
	std::optional<SupplyValues> const &Base() const { return base; }

	// sets the vehicle to the system; present: what it has now, kept the first time as what Power: and Engine: give
	SupplyValues Select(int const system, SupplyValues const &present)
	{
		if (false == base.has_value())
		{
			base = present;
		}
		active = system;
		return systems[system].Apply(*base);
	}

	// the vehicle set to none of them, with what Power: and Engine: give
	void Leave() { active = none; }

  private:
	std::vector<SupplySystem> systems;
	std::optional<SupplyValues> base;
	int active{none};
};

} // namespace physics
