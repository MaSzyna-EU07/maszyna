#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "golden.h"
#include "vehicle.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <cmath>
#include <cstdint>
#include <format>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

// characterisation of physics::Vehicle::CollisionDetect (physics/components/collisions.cpp): two vehicles meeting, with each
// model of the collisions, with the crash damage on and off and with the legacy and the physical model of the couplers, in
// golden traces of both of them (tests/unit/golden.h: recorded on the code before a change, compared after it; under
// couplers/collision/, where the hits may break the invariants of the acceleration and the distance). The cases:
// a locomotive into a wagon and into another locomotive, a coupled pair closing in, a vehicle into one derailed before,
// and road vehicles on a lane with and without physics.collisions.road. The state of both vehicles at the end of each meeting
// is written down as text and kept as a hash, which the CI checks too (it has no golden traces)

using test::consist;
using test::definition;

namespace {

template <typename Type_> class setting {
public:
	setting(Type_ &Value, Type_ const Wanted) : m_value{Value}, m_previous{std::exchange(Value, Wanted)} {}
	~setting() { m_value = m_previous; }
	setting(setting const &) = delete;
	setting &operator=(setting const &) = delete;

private:
	Type_ &m_value;
	Type_ m_previous;
};

// the draws of the simulation (the coupler smashed by chance, the delays of the brakes) from an engine of its own, the same in
// every run whatever ran before
class OwnDraws {
public:
	OwnDraws() { set_thread_random_engine(&m_draws); }
	~OwnDraws() { set_thread_random_engine(m_previous); }
	OwnDraws(OwnDraws const &) = delete;
	OwnDraws &operator=(OwnDraws const &) = delete;

private:
	std::mt19937 m_draws{20261221U}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	std::mt19937 *m_previous{thread_random_engine()}; // NOSONAR(cpp:S2245) the engine to put back, not a draw of its own
};

double flag(bool const Value) {
	return Value ? 1.0 : 0.0;
}

std::uint64_t fnv(std::string const &Text) {
	std::uint64_t hash{1469598103934665603ULL};
	for (unsigned char const letter : Text) {
		hash ^= letter;
		hash *= 1099511628211ULL;
	}
	return hash;
}

// rounded to a thousandth and then to 6 significant digits (the forces after a derailment run up to 1e22, where a last bit
// of the maths library of another compiler would show in a fixed number of decimals), the zero without its sign
std::string number(double const Value) {
	auto rounded{std::round(Value * 1000.0) / 1000.0};
	if (rounded == 0.0) {
		rounded = 0.0;
	}
	return std::format("{:.6g}", rounded);
}

std::vector<test::channel> collision_channels() {
	auto result{test::channels::motion()};
	for (auto const end : VehicleEnds) {
		auto const name{std::string{end == VehicleEnd::front ? "Front" : "Rear"}};
		result.emplace_back("Crush" + name, [end](physics::Vehicle const &M) { return M.Couplers[end].crush; });
		result.emplace_back("Coupling" + name, [end](physics::Vehicle const &M) { return static_cast<double>(M.Couplers[end].CouplingFlag.Bits()); });
		result.emplace_back("Broken" + name, [end](physics::Vehicle const &M) { return flag(M.Couplers[end].broken); });
		result.emplace_back("HitForce" + name, [end](physics::Vehicle const &M) { return M.Couplers[end].hit_force; });
	}
	result.emplace_back("DamageFlag", [](physics::Vehicle const &M) { return static_cast<double>(M.DamageFlag.Bits()); });
	result.emplace_back("CrushReports", [](physics::Vehicle const &M) { return static_cast<double>(M.crush_reports()); });
	result.emplace_back("RoadWreck", [](physics::Vehicle const &M) { return flag(M.RoadWreck()); });
	result.emplace_back("AlarmChain", [](physics::Vehicle const &M) { return flag(M.brakes.alarmChain); });
	return result;
}

struct meeting {
	char const *name;
	char const *front;
	char const *back;
	double speed; // of the back one, running into the front one standing [km/h]
	double gap; // [m]
	bool coupled; // the pair coupled, closing in on the slack of the coupling
	bool wall; // the front one derailed before
	bool road; // physics.collisions.road
};

std::vector<meeting> const meetings{
    {"locomotive into a wagon at 60", "3wl_v2/3wl", "4e_v1/4e", 60.0, 20.0, false, false, false},
    {"locomotive into a locomotive at 25", "4e_v1/4e", "4e_v1/4e", 25.0, 20.0, false, false, false},
    {"locomotive into a locomotive at 8", "4e_v1/4e", "4e_v1/4e", 8.0, 2.0, false, false, false},
    {"a coupled pair closing in", "3wl_v2/3wl", "4e_v1/4e", 20.0, 0.5, true, false, false},
    {"locomotive into a derailed wagon at 30", "3wl_v2/3wl", "4e_v1/4e", 30.0, 5.0, false, true, false},
    {"road vehicles at 30 on a lane", "road/man/nl293", "road/man/nl293", 30.0, 2.0, false, false, true},
    {"road vehicles at 30, the legacy rule", "road/man/nl293", "road/man/nl293", 30.0, 2.0, false, false, false},
    {"road vehicles at 10 on a lane", "road/man/nl293", "road/man/nl293", 10.0, 2.0, false, false, true},
};

// one meeting in one setting: both vehicles recorded in traces, their state at the end written to State
int run_meeting(meeting const &Meeting, std::string const &Setting, std::string &State) {
	setting const road{Global.collisionsRoad, Meeting.road};
	OwnDraws const draws;
	// the coupler smashed by chance: the same draws in every run
	Global.local_random_engine.seed(20261221U);
	consist pair;
	pair.add(definition::fiz(Meeting.front));
	pair.add(definition::fiz(Meeting.back), 0, Meeting.coupled ? CouplingSet{Coupling::coupler} : CouplingSet{Coupling::none}, Meeting.speed, Meeting.gap);
	if (Meeting.wall) {
		pair[0]->Derail(END_OF_TRACK);
	}
	std::vector<std::unique_ptr<test::trace>> traces;
	for (std::size_t index = 0; index < pair.size(); ++index) {
		traces.push_back(std::make_unique<test::trace>(std::format("couplers/collision/detect/{}/{}/{}", Meeting.name, Setting, index), collision_channels(), 10, false));
		pair[index].record(*traces.back());
	}
	pair.run(6.0);
	for (auto const &trace : traces) {
		trace->check();
	}
	auto const channels{collision_channels()};
	for (std::size_t index = 0; index < pair.size(); ++index) {
		State += std::format("{} / {} / {}:", Meeting.name, Setting, index);
		for (auto const &channel : channels) {
			State += ' ';
			State += number(channel.value(pair[index].physics()));
		}
		State += "\n";
	}
	auto derailed{0};
	for (std::size_t index = 0; index < pair.size(); ++index) {
		if (pair[index]->DamageFlag.HasAll(VehicleDamage::derailed) || pair[index]->RoadWreck()) {
			++derailed;
		}
	}
	return derailed;
}

// every meeting in one setting: the vehicles derailed or wrecked at the end of them
int runMeetings(std::string const &Setting, std::string &State) {
	auto derailed{0};
	for (auto const &item : meetings) {
		CAPTURE(item.name);
		CAPTURE(Setting);
		derailed += run_meeting(item, Setting, State);
	}
	return derailed;
}

} // namespace

TEST_CASE("collision detect characterisation: two vehicles meeting in every setting") {
	using model = global_settings::collision_model;
	auto total{0};
	std::string state;
	for (auto const collisions : {model::old, model::physical, model::monitor}) {
		setting const collisionmodel{Global.collisions, collisions};
		for (auto const damage : {true, false}) {
			setting const crashdamage{Global.crash_damage, damage};
			for (auto const couplers : {false, true}) {
				setting const couplerphysics{Global.coupler_physics, couplers};
				setting const couplerphysicsall{Global.coupler_physics_all, couplers};
				total += runMeetings(std::format("{} damage {} couplers {}", name_of(collisions), damage, couplers), state);
			}
		}
	}
	// the vehicles derailed or wrecked at the end of the meetings, the wagon derailed before them among them
	CHECK(total > 0);
	// the state of the vehicles at the end of every meeting
	CHECK(std::format("{:016x}", fnv(state)) == "c747d84a8583ba64");
}
