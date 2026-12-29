/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the most power a train of units with induction motors coupled in multiple takes from the line (Engine.TrainPmax), shared
// out over its powered vehicles

#include "stdafx.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <limits>

#include "utilities/utilities.h"

namespace {

// what the vehicles which keep to the limit have together
struct TrainPower
{
	double limit{std::numeric_limits<double>::max()}; // the lowest TrainPmax of them [kW]
	double available{0.0}; // the traction power of their working inverters [kW]
	double noLoad{0.0}; // what they take from the line without driving, their motors cut out or not [kW]

	void Add(physics::Vehicle const &vehicle)
	{
		// one running on its genset takes nothing from the line
		if (vehicle.inductionMotor.traction.trainMaxPower <= 0.0 || vehicle.GensetSelected())
		{
			return;
		}
		limit = std::min(limit, vehicle.inductionMotor.traction.trainMaxPower);
		available += vehicle.WorkingTractionPower();
		if (vehicle.MainCircuitPowered())
		{
			noLoad += 0.001 * vehicle.EngineVoltage * vehicle.inductionMotor.converter.noLoadCurrent;
		}
	}
	// the vehicles coupled by control beyond the given end of the vehicle; false when they come round to it again
	bool AddBeyond(physics::Vehicle const &vehicle, VehicleEnd const end)
	{
		auto const *coupler{&vehicle.Couplers[end]};
		while (coupler->Connected != nullptr && coupler->CouplingFlag.HasAll(Coupling::control))
		{
			auto const &next{*coupler->Connected};
			if (&next == &vehicle)
			{
				return false;
			}
			Add(next);
			coupler = &next.Couplers[coupler->ConnectedNr == 0 ? VehicleEnd::rear : VehicleEnd::front];
		}
		return true;
	}
};

} // namespace

// the traction power of the inverters at work [kW]; 0 for a vehicle without them or with its main circuit off
double physics::Vehicle::WorkingTractionPower() const
{
	if (EngineType != TEngineType::ElectricInductionMotor || inductionMotor.inverterCount == 0)
	{
		return 0.0;
	}
	auto const working{std::ranges::count_if(inductionMotor.inverters, [](Inverter const &unit) { return unit.IsActive; })};
	return inductionMotor.traction.maxPower * static_cast<double>(working) / inductionMotor.inverterCount;
}

// the power the traction may take [kW, at the wheels of the whole vehicle, all inverters working]: this vehicle's part of
// what the train may take from the line (TrainPmax) over what its vehicles take with no load, through the losses of the drive.
// no limit without the key, or running on the genset
double physics::Vehicle::TrainTractionPowerLimit() const
{
	auto const own{WorkingTractionPower()};
	if (inductionMotor.traction.trainMaxPower <= 0.0 || own <= 0.0 || GensetSelected())
	{
		return std::numeric_limits<double>::max();
	}
	TrainPower train;
	train.Add(*this);
	if (train.AddBeyond(*this, VehicleEnd::front))
	{
		train.AddBeyond(*this, VehicleEnd::rear);
	}

	auto const &motor{inductionMotor.motor};
	// of the wheels to the line, as in the limit of the most current (Imax)
	auto const efficiency{Pirazy2 * motor.torquePerCurrent / motor.polePairs / motor.voltsPerHertz};
	auto const fromLine{std::max(0.0, train.limit - train.noLoad) * own / train.available};
	auto const workingShare{own / inductionMotor.traction.maxPower};
	return fromLine * efficiency / workingShare;
}
