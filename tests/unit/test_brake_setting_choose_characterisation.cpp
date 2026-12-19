#include "stdafx.h"

#include "doctest.h"

#include "physics/brakes.h"
#include "vehicle/brakesetting.h"

#include <array>
#include <bit>
#include <cstdint>
#include <format>
#include <vector>

// pins brake_setting::choose over every consist of up to four vehicles of eleven kinds, in three sizes of train, run as a
// train and shunting: the settings of all of them are folded into one hash

namespace {

using brake_setting::vehicle;

constexpr int G{bdelay_G};
constexpr int P{bdelay_P};
constexpr int R{bdelay_R};
constexpr int M{bdelay_M};

std::vector<vehicle> const &kinds() {
	static std::vector<vehicle> const all{
	    {G | P | R, true, 0.0, 0.0, false, false, false}, // a locomotive
	    {G | P, true, 0.0, 0.0, false, true, false}, // the one the train is driven from, with no R
	    {G | P, true, 0.0, 0.0, false, false, true}, // a locomotive hauled dead
	    {G, false, 0.0, 0.0, false, false, false}, // a freight wagon
	    {P, false, 0.0, 0.0, false, false, false}, // a passenger car on P
	    {G | P, false, 0.0, 0.0, false, false, false}, // a wagon with both
	    {P | R, false, 0.0, 0.0, false, false, false}, // a fast passenger car
	    {P | R | M, false, 0.0, 0.0, false, false, false}, // with Mg
	    {P | R, false, 0.0, 0.0, true, false, false}, // with its brake cut out
	    {0, false, 0.0, 0.0, false, false, false}, // one which tells nothing
	    {P, false, 0.0, 0.0, false, true, false}, // a driving trailer
	};
	return all;
}

struct fingerprint {
	std::uint64_t hash{14695981039346656037ULL};
	void add(int const Value) {
		hash ^= static_cast<std::uint64_t>(static_cast<std::int64_t>(Value));
		hash *= 1099511628211ULL;
	}
};

void run_sequence(std::vector<std::size_t> const &Picks, fingerprint &Print, int &Cases) {
	struct size {
		double length;
		double mass;
	};
	for (auto const &[length, mass] : {size{14.0, 20000.0}, size{22.0, 40000.0}, size{26.0, 95000.0}, size{90.0, 160000.0}, size{160.0, 330000.0}}) {
		std::vector<vehicle> consist;
		for (auto const pick : Picks) {
			auto item{kinds()[pick]};
			item.length = length;
			item.mass = mass;
			consist.push_back(item);
		}
		for (auto const train : {true, false}) {
			for (auto const setting : brake_setting::choose(consist, train))
				Print.add(setting);
			Print.add(static_cast<int>(brake_setting::choose_train_setting(consist)));
			++Cases;
		}
	}
}

// the consists of the vehicles First, Second and Third, with the fourth one on (and no fourth one): Count meaning "none"
void run_fourth(std::size_t const First, std::size_t const Second, std::size_t const Third, std::size_t const Count, fingerprint &Print, int &Cases) {
	for (std::size_t fourth = 0; fourth <= Count; ++fourth) {
		std::vector<std::size_t> picks{First};
		for (auto const more : {Second, Third, fourth}) {
			if (more < Count)
				picks.push_back(more);
		}
		run_sequence(picks, Print, Cases);
	}
}

} // namespace

TEST_CASE("brake setting: choose over every short consist of the kinds of vehicles") {
	fingerprint print;
	int cases{0};
	auto const count{kinds().size()};
	std::vector<std::size_t> picks;
	run_sequence(picks, print, cases);
	for (std::size_t first = 0; first < count; ++first) {
		for (std::size_t second = 0; second <= count; ++second) {
			for (std::size_t third = 0; third <= count; ++third)
				run_fourth(first, second, third, count, print, cases);
		}
	}
	CHECK(cases > 0);
	CHECK(std::format("{}:{:016x}", cases, print.hash) == "190090:86a87fe9472cb251");
}
