#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include <array>
#include <cstdint>
#include <format>
#include <string>
#include <vector>

// the master and the shunt controllers moved down and up (DecMainCtrl, IncScndCtrl, DecScndCtrl) and the speed control
// checked (CheckSpeedCtrl) as they were before they were split up: every vehicle of a list taken through the states their
// branches look at, what each call leaves written down and the text of it all hashed

using test::definition;
using test::vehicle;

namespace
{

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{1469598103934665603ULL};
	for (auto const letter : Text)
	{
		hash ^= static_cast<unsigned char>(letter);
		hash *= 1099511628211ULL;
	}
	return hash;
}

// the vehicles of the kinds the controllers tell apart: the ET22 and the ET42 by their type, a unit with the two controllers
// coupled, one driven by its wheels, series motors, induction motors of every kind of their controller, diesel-electric and
// diesel engines, and a wagon with no controller at all
std::vector<definition> controller_vehicles()
{
	std::vector<definition> list;
	for (auto const *path : {"et22_v3/201e-rn", "et42_v2/112e-a", "ed72_v1/6bs-sa", "dr2_v1/dr2", "4e_v1/4e", "e186_v2/eu47", "vectron_v1/wariant_7w", "elf_v1/21we-a", "st44_v2/m62-1151",
	                         "sm40_v1/sm40", "sm03_v1/sm03", "21xm_v1/214ma"})
		list.push_back(definition::fiz(path));
	list.push_back(definition::fiz("4e_v1/4e").set("Cntrl", "CoupledCtrl", "Yes"));
	// the line contactors waiting at the first position (delayCtrlFlag) for long enough to be seen, and the speed control turning
	// itself off
	list.push_back(definition::fiz("4e_v1/4e").set("Cntrl", "IniCDelay", 2.0));
	list.push_back(definition::fiz("elf_v1/21we-a").set("Cntrl", "EIMCtrlType", 0).set("SpeedControl", "SpeedCtrlATOF", 1));
	list.push_back(definition::load("wagon"));
	return list;
}

struct controls
{
	int cab;
	int main;
	int shunt;
	double timer;
	bool electrodynamic;
	bool linebreaker;
	bool waiting; // the line contactors waiting to close at the first position
};

void set_controls(physics::Vehicle &Vehicle, controls const &State)
{
	Vehicle.CabActive = State.cab;
	// the line contactors wait to close at the first position, or not at the others
	Vehicle.SetMainCtrlPos(State.waiting ? 1 : 0);
	Vehicle.lineContactors.RestartSwitchTimer();
	Vehicle.AutoRelayLineContactorsStep(false);
	Vehicle.SetMainCtrlPos(State.main);
	Vehicle.SetScndCtrlPos(State.shunt);
	Vehicle.lineContactors.RestartSwitchTimer();
	Vehicle.lineContactors.AdvanceSwitchTimer(State.timer);
	Vehicle.brakes.electrodynamic.on = State.electrodynamic;
	if (State.linebreaker)
		Vehicle.lineBreaker.Close();
	else
		Vehicle.lineBreaker.Open();
	Vehicle.SpeedCtrlValue = 0.0;
	Vehicle.SpeedCtrlUnit.IsActive = false;
	Vehicle.eimic = 0.25;
	Vehicle.Vel = 37.0;
}

std::string after_controls(physics::Vehicle const &Vehicle, bool const Moved)
{
	return std::format("{} {} {} {:g} {} {:.3f} {} {:.3f}\n", Moved, Vehicle.MainCtrlPos(), Vehicle.ScndCtrlPos(), Vehicle.lineContactors.TimeSinceSwitch(), Vehicle.brakes.electrodynamic.on,
	                   Vehicle.SpeedCtrlValue, Vehicle.SpeedCtrlUnit.IsActive, Vehicle.eimic);
}

// the positions a controller of Count positions is tried at: the first few and the last ones
std::vector<int> positions(int const Count)
{
	std::vector<int> list;
	for (int position = 0; position <= Count; ++position)
		if (position < 4 || position >= Count - 2)
			list.push_back(position);
	return list;
}

// the states of the controllers the moves look at: both cabs, the timer of the line contactors short and long, the
// electrodynamic brake and the line breaker off and on, the line contactors waiting and not, and the three speeds of a move
std::vector<std::pair<controls, int>> controller_states(int const Mains, int const Shunts)
{
	std::vector<std::pair<controls, int>> list;
	for (auto const main : positions(Mains))
		for (auto const shunt : positions(Shunts))
			for (int index = 0; index < 96; ++index)
				list.emplace_back(controls{index & 1, main, shunt, (index & 2) != 0 ? 1000.0 : 1e-6, (index & 4) != 0, (index & 8) != 0, (index & 16) != 0}, index / 32);
	return list;
}

// every state of the controllers the moves look at, the move made in each, what it left
template <typename Move> std::string controller_trace(Move const &Change)
{
	std::string trace;
	for (auto const &given : controller_vehicles())
	{
		test::reseed_random();
		vehicle tried{given, 0.0, "test", 1};
		auto &tested{tried.physics()};
		trace += std::format("{} {} {}\n", given.type_name(), tested.MainCtrlPosNo, tested.ScndCtrlPosNo());
		for (auto const &[state, speed] : controller_states(tested.MainCtrlPosNo, tested.ScndCtrlPosNo()))
		{
			set_controls(tested, state);
			auto const moved{Change(tested, speed)};
			trace += after_controls(tested, moved);
		}
	}
	return trace;
}

// the vehicles with a speed control, of every kind of the controller
std::vector<definition> speed_control_vehicles()
{
	std::vector<definition> list;
	for (auto const *path : {"e186_v2/eu47", "vectron_v1/wariant_7w", "elf_v1/21we-a", "21xm_v1/214ma", "e6act_v2/e6acta", "br285_v1/br285"})
		list.push_back(definition::fiz(path));
	return list;
}

struct speed_state
{
	int main;
	bool active;
	bool standby;
	bool intervention;
	double velocity;
	double eimic;
	int turnoff;
};

std::string speed_control_step(physics::Vehicle &Vehicle, speed_state const &State)
{
	Vehicle.CabActive = 1;
	Vehicle.SetMainCtrlPos(State.main);
	Vehicle.SpeedCtrlUnit.IsActive = State.active;
	Vehicle.SpeedCtrlUnit.Standby = State.standby;
	Vehicle.SpeedCtrlUnit.BrakeIntervention = State.intervention;
	Vehicle.Vel = State.velocity;
	Vehicle.eimic = State.eimic;
	Vehicle.SpeedCtrlAutoTurnOffFlag = State.turnoff;
	Vehicle.SpeedCtrlValue = 60.0;
	Vehicle.CheckSpeedCtrl(0.1);
	auto const &unit{Vehicle.SpeedCtrlUnit};
	return std::format("{} {} {} {} {:.4f} {:.4f} {:.4f} {:.4f}\n", unit.IsActive, unit.Standby, unit.Parking, unit.BrakeInterventionBraking, unit.DesiredPower, Vehicle.eimicSpeedCtrl(), Vehicle.eimic,
	                   Vehicle.SpeedCtrlValue);
}

// the states of the speed control at each position of the master controller: on and off, waiting and not, with the brake
// intervention and without, standing and running, the power demanded down and up, turned off by the brake and not
std::vector<speed_state> speed_states(int const Mains)
{
	std::vector<speed_state> list;
	constexpr std::array velocities{0.0, 40.0, 75.0};
	constexpr std::array demands{-0.5, 0.0, 0.5};
	for (auto const main : positions(Mains))
		for (std::size_t index = 0; index < 144; ++index)
			list.emplace_back(main, (index & 1) != 0, (index & 2) != 0, (index & 4) != 0, velocities[index / 8 % 3], demands[index / 24 % 3], (index / 72) != 0 ? 2 : 0);
	return list;
}

std::string speed_control_trace()
{
	std::string trace;
	for (auto const &given : speed_control_vehicles())
	{
		test::reseed_random();
		vehicle tried{given, 0.0, "test", 1};
		auto &tested{tried.physics()};
		trace += std::format("{} {} {}\n", given.type_name(), tested.MainCtrlPosNo, tested.EIMCtrlType);
		for (auto const &state : speed_states(tested.MainCtrlPosNo))
			trace += speed_control_step(tested, state);
	}
	return trace;
}

} // namespace

TEST_CASE("controllers: the master controller moves down as it did")
{
	auto const trace{controller_trace([](physics::Vehicle &Vehicle, int const Speed) { return Vehicle.DecMainCtrl(Speed); })};
	INFO(std::format("DecMainCtrl {} {:016x}", trace.size(), fnv(trace)));
	CHECK(trace.size() == 1787028);
	CHECK(fnv(trace) == 0xba229837a3f9e1baULL);
}

TEST_CASE("controllers: the shunt controller moves up as it did")
{
	auto const trace{controller_trace([](physics::Vehicle &Vehicle, int const Speed) { return Vehicle.IncScndCtrl(Speed); })};
	INFO(std::format("IncScndCtrl {} {:016x}", trace.size(), fnv(trace)));
	CHECK(trace.size() == 1781004);
	CHECK(fnv(trace) == 0x7a646721278be482ULL);
}

TEST_CASE("controllers: the shunt controller moves down as it did")
{
	auto const trace{controller_trace([](physics::Vehicle &Vehicle, int const Speed) { return Vehicle.DecScndCtrl(Speed); })};
	INFO(std::format("DecScndCtrl {} {:016x}", trace.size(), fnv(trace)));
	CHECK(trace.size() == 1778368);
	CHECK(fnv(trace) == 0x815fcf41a38dc97eULL);
}

TEST_CASE("controllers: the speed control is checked as it was")
{
	auto const trace{speed_control_trace()};
	INFO(std::format("CheckSpeedCtrl {} {:016x}", trace.size(), fnv(trace)));
	CHECK(trace.size() == 293170);
	CHECK(fnv(trace) == 0xddc3ea1b34e41b58ULL);
}

