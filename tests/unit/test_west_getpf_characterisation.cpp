#include "stdafx.h"

#include "doctest.h"

#include "physics/brakes.h"

#include <array>
#include <bit>
#include <cstdint>
#include <format>
#include <string>

// pins TWest::GetPF (the Westinghouse distributor step) over a grid of start states: the distributor status, the pressures,
// the auxiliary brake, the EP brake and the load weighing, stepped through a schedule of pipe pressures. the values the
// valve returns and the pressures it leaves are folded into one hash of their bits

namespace {

struct fingerprint {
	std::uint64_t hash{14695981039346656037ULL};
	void add(double const Value) {
		hash ^= std::bit_cast<std::uint64_t>(Value);
		hash *= 1099511628211ULL;
	}
	void add(int const Value) {
		hash ^= static_cast<std::uint64_t>(Value);
		hash *= 1099511628211ULL;
	}
};

struct start_state {
	int status;
	double pipe;
	double supply;
	double cylinder;
	double auxiliary;
	double ep;
	double mass;
};

void run_case(start_state const &State, fingerprint &Print) {
	TWest valve{3.8, 0.2032, 0.14, 100, 1, 3, 1, 16, 4};
	valve.Init(State.pipe, State.supply, 0.0, State.cylinder, 1);
	valve.SetLP(20.0, 60.0, 1.5);
	valve.PLC(State.mass);
	valve.SetBrakeStatus(State.status);
	valve.SetLBP(State.auxiliary);
	valve.SetEPS(State.ep);
	constexpr std::array<double, 24> schedule{5.0, 5.0, 4.9, 4.6, 4.2, 3.8, 3.5, 3.4, 3.4, 3.6, 4.0, 4.5, 5.0, 5.2, 5.4, 5.4, 4.0, 2.0, 0.5, 0.0, 1.0, 3.0, 5.0, 5.4};
	for (auto const pipe : schedule) {
		Print.add(valve.GetPF(pipe, 0.1, 10.0));
		Print.add(valve.GetBrakeStatus());
		Print.add(valve.GetHPFlow(5.0, 0.1));
		Print.add(valve.GetBCP());
		Print.add(valve.GetBRP());
		Print.add(valve.GetVRP());
	}
}

// the start states of one cylinder pressure over the auxiliary pressures, the EP brake and the load weighing
void run_cylinder(int const Status, double const Pipe, double const Supply, double const Cylinder, fingerprint &Print, int &Cases) {
	for (auto const auxiliary : {0.0, 0.5, 2.0, 5.0}) {
		for (auto const ep : {0.0, 0.5, 1.0}) {
			for (auto const mass : {10.0, 40.0, 90.0}) {
				run_case({Status, Pipe, Supply, Cylinder, auxiliary, ep, mass}, Print);
				++Cases;
			}
		}
	}
}

} // namespace

TEST_CASE("brakes: the Westinghouse distributor step over a grid of start states") {
	fingerprint print;
	int cases{0};
	for (auto const status : {b_off, b_hld, b_hld | b_on, b_rls, b_hld | b_rls, b_on}) {
		for (auto const [pipe, supply] : {std::pair{5.0, 5.4}, std::pair{4.0, 5.0}, std::pair{3.0, 5.4}, std::pair{5.4, 5.0}}) {
			for (auto const cylinder : {0.0, 1.0, 3.0})
				run_cylinder(status, pipe, supply, cylinder, print, cases);
		}
	}
	CHECK(cases == 2592);
	CHECK(std::format("{:016x}", print.hash) == "0930d9a8668923ed");
}
