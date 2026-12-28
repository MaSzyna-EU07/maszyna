/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the levers of the cab a hand can take (cab_lever). the values are those updateControllers() and the like give the gauges, the
// parameters those the commands which set the levers take

#include "stdafx.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"

namespace
{

// where a command which takes whole positions cuts the fraction off, a position worked out from one doesn't fall to the one below
constexpr double rounding{0.01};

cab_lever masterLever(physics::Vehicle const &Controlled)
{
	cab_lever lever;
	lever.high = static_cast<float>(Controlled.CoupledCtrl ? Controlled.MainCtrlPosNo + Controlled.ScndCtrlPosNo() : Controlled.MainCtrlPosNo);
	lever.steps = true;
	lever.command = user_command::mastercontrollerset;
	lever.centre = rounding;
	return lever;
}

// the power above 0, the brakes below it (OnCommand_jointcontrollerset())
cab_lever jointLever(physics::Vehicle const &Controlled)
{
	auto lever{masterLever(Controlled)};
	auto const &electrodynamic{Controlled.brakes.electrodynamic};
	auto const brakes{electrodynamic.splitFromPneumatic ? std::max(1, electrodynamic.controllerPositions) : LocalBrakePosNo};
	auto const power{std::max(1.0, static_cast<double>(lever.high))};
	lever.command = user_command::jointcontrollerset;
	lever.low = static_cast<float>(-brakes);
	lever.centre = 0.5 + 0.5 * rounding / power;
	lever.above = 0.5 / power;
	lever.below = 0.5 / brakes;
	return lever;
}

cab_lever trainBrakeLever(physics::Vehicle const &Occupied)
{
	auto &valve{*Occupied.brakes.driverValve};
	auto const low{valve.GetPos(bh_MIN)};
	auto const high{valve.GetPos(bh_MAX)};
	cab_lever lever;
	lever.low = static_cast<float>(low);
	lever.high = static_cast<float>(high);
	lever.command = user_command::trainbrakeset;
	if (high > low)
	{
		lever.centre = -low / (high - low);
		lever.above = 1.0 / (high - low);
		lever.below = lever.above;
	}
	return lever;
}

} // namespace

std::vector<cab_lever> TTrain::Levers() const
{
	std::vector<cab_lever> levers;
	// the copies of a lever on another desk are levers of their own
	auto const add = [&levers](TGauge const &Gauge, cab_lever Lever) {
		if ((Gauge.SubModel == nullptr) || Gauge.is_push() || (Lever.high <= Lever.low) || (false == (Gauge.turns() || Gauge.slides())))
		{
			return;
		}
		Lever.gauge = &Gauge;
		levers.push_back(Lever);
		for (auto const &mirror : Gauge.mirrors())
		{
			if (mirror.SubModel != nullptr)
			{
				Lever.gauge = &mirror;
				levers.push_back(Lever);
			}
		}
	};

	if ((controlled == nullptr) || (occupied == nullptr))
	{
		return levers;
	}
	add(ggJointCtrl, jointLever(*controlled));
	add(ggMainCtrl, masterLever(*controlled));

	cab_lever second;
	second.high = static_cast<float>(controlled->ScndCtrlPosNo());
	second.steps = true;
	second.command = user_command::secondcontrollerset;
	second.centre = rounding;
	add(ggScndCtrl, second);

	cab_lever reverser;
	reverser.low = -1.f;
	// the units show the shunting and the driving range by the reverser too (updateDirectionKey())
	reverser.high = controlled->TrainType() == train_type::emu ? 2.f : 1.f;
	reverser.steps = true;
	reverser.up = user_command::reverserincrease;
	reverser.down = user_command::reverserdecrease;
	add(ggDirKey, reverser);

	if (occupied->brakes.driverValve != nullptr)
	{
		add(ggBrakeCtrl, trainBrakeLever(*occupied));
	}
	cab_lever independent;
	independent.high = static_cast<float>(LocalBrakePosNo);
	independent.command = user_command::independentbrakeset;
	independent.above = 1.0 / LocalBrakePosNo;
	add(ggLocalBrake, independent);

	for (std::size_t i = 0; i < ggUniversals.size(); ++i)
	{
		if (ggUniversals[i].drag() != universal_drag::direction::none)
		{
			cab_lever universal;
			universal.command = static_cast<user_command>(static_cast<int>(user_command::genericset0) + static_cast<int>(i));
			add(ggUniversals[i], universal);
		}
	}
	return levers;
}
