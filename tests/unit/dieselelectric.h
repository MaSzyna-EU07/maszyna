#pragma once

// what the tests of the diesel-electric locomotives built from their books (test_st43.cpp, test_sp32.cpp) do alike: a
// run at a speed held as on a roller rig, the controller notched up, a copy of the .fiz with some of its texts changed,
// the entry of a snapshot, the two stages of the brake on R

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "doctest.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/brakes.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

namespace test {

// the step and the level track of a run at a speed held
inline constexpr double heldStep{0.01};
inline track const heldTrack{0.15, 0.0};

// the vehicle's speed held, as on a roller rig, with the vigilance acknowledged once a second
inline void HoldSpeed(driven const &train, double const speed, double const seconds, std::function<void(double)> const &each = {}, track const &Track = heldTrack) {
	auto const steps{static_cast<int>(std::lround(seconds / heldStep))};
	auto const stepsASecond{static_cast<int>(std::lround(1.0 / heldStep))};
	for (int i = 0; i < steps; ++i) {
		if (i % stepsASecond == 0 && train.cab.SecuritySystem.is_blinking()) {
			train.cab.SecuritySystemReset();
		}
		train.controlling.SetSpeedForTest(speed);
		train.run(heldStep, Track);
		if (each) {
			each((i + 1) * heldStep);
		}
	}
}

// started, the brakes released, forward
inline void MakeReady(driven const &train, track const &Track = heldTrack) {
	REQUIRE(start_up(train, Track));
	release_brakes(train.cab);
	for (int i = 0; i < 3 && train.controlling.DirActive <= 0; ++i) {
		train.controlling.DirectionForward();
	}
}

// the controller up to the position, two positions a second, with the speed held
inline void NotchUpHeld(driven const &train, int const position, double const speed) {
	auto &loco{train.controlling};
	for (int i = 0; i < 200 && loco.MainCtrlPowerPos() < position; ++i) {
		loco.IncMainCtrl(1);
		HoldSpeed(train, speed, 0.5);
	}
}

// the mean of a value over the seconds of a run at the speed held
inline double MeanHeld(driven const &train, double const speed, double const seconds, std::function<double()> const &value) {
	auto sum{0.0};
	auto count{0};
	HoldSpeed(train, speed, seconds, [&sum, &count, &value](double) {
		sum += value();
		++count;
	});
	return sum / count;
}

// the .fiz at the path with each text of Changes found in it put the other way, written to the folder under the name; the
// path of the copy. the copy's lines end in \n whatever the checkout gave the file (CRLF on Windows with core.autocrlf), so
// that a text of Changes that spans lines is found on every system
inline std::string FizChanged(scratch_folder const &folder, std::string_view const path, std::string const &name,
                              std::vector<std::pair<std::string, std::string>> const &changes) {
	auto text{definition::source(std::string{path}).text()};
	std::erase(text, '\r');
	for (auto const &[from, to] : changes) {
		auto const at{text.find(from)};
		REQUIRE(at != std::string::npos);
		text.replace(at, from.size(), to);
	}
	return folder.write(name, text);
}

// whether a line logged has the text
inline bool Logged(log_capture const &log, std::string_view const text) {
	auto const lines{log.lines()};
	return std::ranges::any_of(lines, [text](std::string_view const line) { return line.find(text) != std::string::npos; });
}

// the entry of the vehicle in a snapshot, as a reader of the file gets it
inline simulation::snapshot::record SnapshotOf(physics::Vehicle const &loco) {
	simulation::snapshot::record entry{"vehicle", loco.Name};
	simulation::snapshot::capture_mover(entry, loco);
	simulation::snapshot::document document;
	document.add("snapshot", "1");
	document.records.emplace_back(entry);
	auto const read{simulation::snapshot::parse(simulation::snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

// the pressure of the brake cylinders on R after a full service application: at 80 km/h, at 55 km/h coming down, at 45 km/h,
// and at 55 km/h going up again [bar]
struct BrakeOnR {
	double fast;
	double between;
	double slow;
	double rising;
};
inline BrakeOnR BrakedOnR(driven const &train) {
	REQUIRE(train.controlling.BrakeDelaySwitch(bdelay_R));
	HoldSpeed(train, 80.0, 10.0);
	// the full service braking
	for (int i = 0; i < 4; ++i) {
		train.cab.IncBrakeLevel();
	}
	HoldSpeed(train, 80.0, 30.0);
	BrakeOnR result{};
	result.fast = train.controlling.brakes.cylinderPressure;
	// still the second stage between the two speeds, coming down
	HoldSpeed(train, 55.0, 20.0);
	result.between = train.controlling.brakes.cylinderPressure;
	HoldSpeed(train, 45.0, 30.0);
	result.slow = train.controlling.brakes.cylinderPressure;
	// and going up again, the first stage until 60 km/h
	HoldSpeed(train, 55.0, 20.0);
	result.rising = train.controlling.brakes.cylinderPressure;
	MESSAGE("cylinders at 80 km/h ", result.fast, " bar, at 55 km/h coming down ", result.between, ", at 45 km/h ", result.slow,
	        ", at 55 km/h going up ", result.rising);
	return result;
}

} // namespace test
