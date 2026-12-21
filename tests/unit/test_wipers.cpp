#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "vehicle.h"

#include <algorithm>
#include <array>
#include <string>
#include <vector>

using test::definition;
using test::vehicle;

// the first number of a WiperList row is the mask of the wipers working in that position of the wiper switch,
// bit n for the wiper n. it's a number: read as a character "5" was 53 and "12" was '1', the wiper 0 alone

namespace {

definition wiper_list(nlohmann::ordered_json const &Rows) {
	return definition::load("cab_vehicle")
	    .set("WiperList", "rows", Rows)
	    .set("WiperList", "Size", static_cast<int>(Rows.size()))
	    .set("WiperList", "Angle", 58);
}

// the rows of an EP09: off, interval, two speeds
std::array<physics::WiperScheme, 4> constexpr ep09Rows{{
    {0, 0.7, 0.0, 0.5},
    {5, 0.7, 7.0, 0.5},
    {12, 0.6, 0.7, 0.0},
    {15, 0.5, 0.5, 0.25},
}};

physics::Wipers wipersOf(physics::WiperDrive const drive, physics::WiperControl const control = physics::WiperControl::common) {
	physics::Wipers wipers;
	std::ranges::copy(ep09Rows, wipers.config.schemes.begin());
	wipers.config.positions = static_cast<int>(ep09Rows.size());
	wipers.config.drive = drive;
	wipers.config.control = control;
	wipers.Fit(4);
	wipers.SetToDefault();
	return wipers;
}

// the steps of the wipers of TDynamicObject before they became a part of the vehicle (GE#545), line by line: the electric
// wipers have to move as they did
struct LegacyWipers {
	std::vector<double> position = std::vector<double>(4, 0.0);
	std::vector<double> outTimer = std::vector<double>(8, 0.0);
	std::vector<double> parkTimer = std::vector<double>(8, 0.0);
	std::vector<int> workingSwitchPos = std::vector<int>(8, 0);
	std::vector<bool> direction = std::vector<bool>(8, false);

	bool active(std::array<physics::WiperScheme, 4> const &list, int const i, int const switchPos, int const cabActive, bool const battery) const {
		int const bytesum = list[switchPos].mask;
		if (cabActive == 1) {
			return (bytesum & 1 << i) != 0 && battery;
		}
		if (cabActive == -1) {
			return (bytesum & 1 << (position.size() - 1 - i)) != 0 && battery;
		}
		return false;
	}

	void step(std::array<physics::WiperScheme, 4> const &list, int const switchPos, int const cabActive, bool const battery, double const dt) {
		for (int i = 0; i < static_cast<int>(position.size()); i++) {
			bool const wipersActive = active(list, i, switchPos, cabActive, battery);
			auto const &params = list[workingSwitchPos[i]];
			outTimer[i] += dt;
			parkTimer[i] += dt;
			if (!wipersActive && position[i] <= 0.0) {
				continue;
			}
			if (position[i] > 0.0 && !wipersActive) {
				position[i] = std::max(0.0, position[i] - 1.f / params.strokeTime * dt);
				continue;
			}
			if (position[i] < 1.0 && !direction[i] && parkTimer[i] > params.interval) {
				position[i] = std::min(1.0, position[i] + 1.f / params.strokeTime * dt);
			}
			if (position[i] > 0.0 && direction[i] && outTimer[i] > params.outBackDelay) {
				position[i] = std::max(0.0, position[i] - 1.f / params.strokeTime * dt);
			}
			if (position[i] >= 1.0) {
				parkTimer[i] = 0.0;
				direction[i] = true;
			}
			if (position[i] <= 0.0) {
				outTimer[i] = 0.0;
				direction[i] = false;
				workingSwitchPos[i] = switchPos;
			}
		}
	}
};

void run(physics::Wipers &wipers, physics::WiperSupply const &supply, double const seconds, double const dt = 0.02) {
	for (auto step{0}; step * dt < seconds; ++step) {
		wipers.Update(supply, dt);
	}
}

// the cabs in turn: 1, -1, none
int nextCab(int const cab) {
	if (cab == 1) {
		return -1;
	}
	return cab == -1 ? 0 : 1;
}

physics::WiperSupply constexpr cab1{1, true, 6.0};

} // namespace

TEST_CASE("wipers: the mask of the wipers of a WiperList row is read as a number") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({
	    {"0", "0.7", "0.0", "0.5"},
	    {"5", "0.7", "7.0", "0.5"},
	    {"12", "0.6", "0.7", "0.0"},
	    {"15", "0.5", "0.5", "0.25"},
	}))};
	auto const &config{cab->wipers.config};
	REQUIRE(config.positions == 4);

	CHECK(config.schemes[0].mask == 0);
	CHECK(config.schemes[1].mask == 5);
	CHECK(config.schemes[2].mask == 12);
	CHECK(config.schemes[3].mask == 15);

	// and the numbers after it still land in their own fields
	CHECK(config.schemes[1].interval == doctest::Approx(7.0));
	CHECK(config.schemes[2].strokeTime == doctest::Approx(0.6));
	CHECK(config.schemes[3].outBackDelay == doctest::Approx(0.25));
}

TEST_CASE("wipers: a mask out of the range of a byte is clamped to it") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({
	    {"-1", "0.7", "0.0", "0.5"},
	    {"300", "0.7", "0.0", "0.5"},
	}))};

	CHECK(cab->wipers.config.schemes[0].mask == 0);
	CHECK(cab->wipers.config.schemes[1].mask == 255);
}

TEST_CASE("wipers: a WiperList without the keys of GE#545 gives electric wipers on one switch") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "0.7", "0.0", "0.5"}, {"5", "0.7", "0.0", "0.5"}})).set("WiperList", "Default", 1)};
	auto const &config{cab->wipers.config};
	CHECK(config.drive == physics::WiperDrive::electric);
	CHECK(config.control == physics::WiperControl::common);
	CHECK(config.minPressure == 0.0);
	CHECK(config.manualStrokeTime == 1.0);
	CHECK(config.angle == 58.0);
	CHECK(std::ranges::none_of(config.angles, [](auto const &angle) { return angle.has_value(); }));
	CHECK(cab->wipers.SelectorPosition() == 1);
}

TEST_CASE("wipers: the drive, the switches, the air, the handle and the angles of each wiper are read from WiperList") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "0.7", "0.0", "0.5"}, {"1", "0.7", "0.0", "0.5"}}))
	                .set("WiperList", "Drive", "Pneumatic")
	                .set("WiperList", "Control", "Single")
	                .set("WiperList", "MinPress", 3.5)
	                .set("WiperList", "ManualTime", 2.5)
	                .set("WiperList", "Angle1", 50)
	                .set("WiperList", "Angle3", -40)};
	auto const &config{cab->wipers.config};
	CHECK(config.drive == physics::WiperDrive::pneumatic);
	CHECK(config.control == physics::WiperControl::single);
	CHECK(config.minPressure == 3.5);
	CHECK(config.manualStrokeTime == 2.5);
	CHECK(cab->wipers.Angle(0) == 50.0);
	CHECK(cab->wipers.Angle(1) == -58.0); // not given: every other one turned the other way, as before
	CHECK(cab->wipers.Angle(2) == -40.0);
	CHECK(cab->wipers.Angle(3) == -58.0);
}

TEST_CASE("wipers: a ManualTime of zero or less is ignored and the stroke by hand keeps its second") {
	for (auto const manualTime : {0.0, -1.5}) {
		CAPTURE(manualTime);
		vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "0.7", "0.0", "0.5"}, {"1", "0.7", "0.0", "0.5"}}))
		                .set("WiperList", "Drive", "Pneumatic")
		                .set("WiperList", "ManualTime", manualTime)};
		CHECK(cab->wipers.config.manualStrokeTime == 1.0);
	}
}

TEST_CASE("wipers: electric wipers on one switch move as TDynamicObject moved them") {
	auto wipers{wipersOf(physics::WiperDrive::electric)};
	LegacyWipers legacy;
	// the switch, the battery and the cab changed now and then, at uneven steps
	auto switchPos{0};
	auto cab{1};
	auto battery{true};
	for (auto step{0}; step < 40000; ++step) {
		if (step % 997 == 0) {
			switchPos = (switchPos + 1 + step / 997 % 3) % 4;
			wipers.StepSelector(switchPos - wipers.SelectorPosition());
		}
		if (step % 4513 == 0) {
			cab = nextCab(cab);
		}
		if (step % 7919 == 0) {
			battery = !battery;
		}
		auto const dt{0.005 + 0.001 * (step % 37)};
		legacy.step(ep09Rows, switchPos, cab, battery, dt);
		wipers.Update({cab, battery, 0.0}, dt);
		for (auto wiper{0}; wiper < 4; ++wiper) {
			CAPTURE(step);
			CAPTURE(wiper);
			REQUIRE(wipers.Position(wiper) == legacy.position[wiper]);
			REQUIRE(wipers.IsReturning(wiper) == legacy.direction[wiper]);
		}
	}
}

TEST_CASE("wipers: an electric wiper switched off goes back to the park position") {
	auto wipers{wipersOf(physics::WiperDrive::electric)};
	wipers.StepSelector(3);
	run(wipers, cab1, 0.3);
	REQUIRE(wipers.Position(0) > 0.3);
	wipers.StepSelector(-3);
	run(wipers, cab1, 2.0);
	CHECK(wipers.Position(0) == 0.0);
}

TEST_CASE("wipers: a pneumatic wiper switched off stops where it is, and goes on when switched on") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.StepSelector(3); // 0.5 s a stroke, after 0.5 s parked
	run(wipers, cab1, 0.8);
	auto const stopped{wipers.Position(0)};
	REQUIRE(stopped > 0.3);
	REQUIRE(stopped < 1.0);
	wipers.StepSelector(-3);
	run(wipers, cab1, 5.0);
	CHECK(wipers.Position(0) == stopped);
	CHECK(wipers.Position(2) == wipers.Position(0)); // the other one stopped too
	wipers.StepSelector(3);
	wipers.Update(cab1, 0.02);
	CHECK(wipers.Position(0) > stopped);
}

TEST_CASE("wipers: a pneumatic wiper works only above the pressure it needs") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.minPressure = 3.0;
	wipers.StepSelector(3);
	run(wipers, {1, true, 2.9}, 1.0);
	CHECK(wipers.Position(0) == 0.0);
	run(wipers, {1, false, 3.1}, 0.2); // no battery needed
	CHECK(wipers.Position(0) > 0.0);
	auto const position{wipers.Position(0)};
	run(wipers, {1, true, 2.0}, 1.0); // the air gone, it stops
	CHECK(wipers.Position(0) == position);
}

TEST_CASE("wipers: a pneumatic wiper takes a new speed at once, an electric one in the park position") {
	for (auto const drive : {physics::WiperDrive::pneumatic, physics::WiperDrive::electric}) {
		CAPTURE(static_cast<int>(drive));
		auto wipers{wipersOf(drive)};
		wipers.StepSelector(2); // 0.6 s a stroke, after 0.7 s parked
		// the pneumatic one waits the 0.7 s of its row, the electric one starts by the row it found parked, at once
		run(wipers, cab1, drive == physics::WiperDrive::pneumatic ? 0.8 : 0.5);
		REQUIRE(wipers.Position(2) > 0.0);
		REQUIRE_FALSE(wipers.IsReturning(2));
		wipers.StepSelector(1); // 0.5 s a stroke
		auto const before{wipers.Position(2)};
		wipers.Update(cab1, 0.02);
		// the electric one started its first stroke by the switch it found parked: off, 0.7 s a stroke
		auto const stroke{drive == physics::WiperDrive::pneumatic ? 0.5 : 0.7};
		CHECK(wipers.Position(2) - before == doctest::Approx(0.02 / stroke));
	}
}

TEST_CASE("wipers: wipers of their own switches work each by its switch, from either cab or none") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic, physics::WiperControl::single)};
	wipers.StepSelector(0, 2);
	CHECK(wipers.SelectorPosition(0) == 2);
	CHECK(wipers.SelectorPosition(1) == 0);
	run(wipers, {0, false, 6.0}, 1.0); // after the 0.7 s of row 2 parked
	CHECK(wipers.Position(0) > 0.0);
	CHECK(wipers.Position(1) == 0.0);
	// the common switch moves none of them
	wipers.StepSelector(3);
	run(wipers, {1, true, 6.0}, 0.2);
	CHECK(wipers.Position(1) == 0.0);
	// a switch goes only as far as the rows
	CHECK_FALSE(wipers.StepSelector(1, -1));
	CHECK(wipers.StepSelector(1, 10));
	CHECK(wipers.SelectorPosition(1) == 3);
}

TEST_CASE("wipers: under one switch the switches of the wipers are that switch") {
	auto wipers{wipersOf(physics::WiperDrive::electric)};
	CHECK(&wipers.SelectorPosition(2) == &wipers.SelectorPosition());
	wipers.StepSelector(2, 1);
	CHECK(wipers.SelectorPosition() == 1);
}

TEST_CASE("wipers: the common switch stays within the rows") {
	auto wipers{wipersOf(physics::WiperDrive::electric)};
	CHECK_FALSE(wipers.StepSelector(-1));
	CHECK(wipers.SelectorPosition() == 0);
	CHECK(wipers.StepSelector(9));
	CHECK(wipers.SelectorPosition() == 3);
	physics::Wipers noWipers;
	CHECK_FALSE(noWipers.StepSelector(1));
	CHECK(noWipers.SelectorPosition() == 0);
}

TEST_CASE("wipers: a wiper cut off its drive stops where it is while the others work") {
	for (auto const drive : {physics::WiperDrive::pneumatic, physics::WiperDrive::electric}) {
		CAPTURE(static_cast<int>(drive));
		auto wipers{wipersOf(drive)};
		wipers.StepSelector(3);
		// out of the park position on the stroke (the pneumatic one waits the interval of the row first)
		run(wipers, cab1, 0.6);
		wipers.ToggleCutOff(1);
		CHECK(wipers.IsCutOff(1));
		auto const cutoff{wipers.Position(1)};
		CHECK(cutoff > 0.0);
		CHECK(cutoff < 1.0);
		run(wipers, cab1, 3.0);
		// the isolating switch takes the park circuit of the electric one too: both stay
		CHECK(wipers.Position(1) == cutoff);
		auto moved{false};
		for (auto step{0}; step < 50; ++step) {
			auto const before{wipers.Position(0)};
			wipers.Update(cab1, 0.02);
			moved = moved || wipers.Position(0) != before;
		}
		CHECK(moved);
		// put back on its drive with the switch off: the electric one parks as when switched off, the pneumatic one stays
		wipers.StepSelector(-3);
		wipers.ToggleCutOff(1);
		run(wipers, cab1, 3.0);
		CHECK(wipers.Position(1) == (drive == physics::WiperDrive::pneumatic ? cutoff : 0.0));
	}
}

TEST_CASE("wipers: the handle moves a pneumatic wiper without its air out and back, and ends the stroke when let go") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.manualStrokeTime = 1.0;
	physics::WiperSupply const noair{1, true, 0.0};
	wipers.HoldHandle(0, true);
	run(wipers, noair, 0.5, 0.01);
	CHECK(wipers.Position(0) == doctest::Approx(0.5).epsilon(0.03));
	CHECK_FALSE(wipers.IsReturning(0));
	CHECK(wipers.Position(1) == 0.0);
	wipers.HoldHandle(0, false);
	run(wipers, noair, 0.6, 0.01);
	CHECK(wipers.Position(0) > 0.8);
	CHECK(wipers.IsReturning(0));
	run(wipers, noair, 3.0, 0.01);
	CHECK(wipers.Position(0) == 0.0);
	// held on, it goes again after the park position
	wipers.HoldHandle(0, true);
	run(wipers, noair, 2.2, 0.01);
	CHECK(wipers.Position(0) > 0.0);
	CHECK_FALSE(wipers.IsReturning(0));
}

TEST_CASE("wipers: a dragged handle takes a pneumatic wiper without its air to its position, and leaves it there") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.manualStrokeTime = 1.0;
	physics::WiperSupply const noair{1, true, 0.0};
	wipers.DragHandle(0, 0.4);
	run(wipers, noair, 0.2, 0.01);
	CHECK(wipers.Position(0) == doctest::Approx(0.2).epsilon(0.05)); // no faster than a stroke in ManualTime
	CHECK_FALSE(wipers.IsReturning(0));
	run(wipers, noair, 1.0, 0.01);
	CHECK(wipers.Position(0) == 0.4); // there, and no farther
	CHECK(wipers.Position(1) == 0.0);
	wipers.DragHandle(0, 0.1); // dragged back
	run(wipers, noair, 1.0, 0.01);
	CHECK(wipers.Position(0) == doctest::Approx(0.1));
	CHECK(wipers.IsReturning(0));
	wipers.DragHandle(0, std::nullopt); // let go: it stays
	run(wipers, noair, 3.0, 0.01);
	CHECK(wipers.Position(0) == doctest::Approx(0.1));
	wipers.DragHandle(0, 1.7); // beyond the end: to the end
	run(wipers, noair, 2.0, 0.01);
	CHECK(wipers.Position(0) == 1.0);
}

TEST_CASE("wipers: a dragged handle doesn't move an electric wiper, nor a pneumatic one its air drives") {
	auto electric{wipersOf(physics::WiperDrive::electric)};
	electric.DragHandle(0, 0.5);
	run(electric, cab1, 1.0);
	CHECK(electric.Position(0) == 0.0);

	auto pneumaticWipers{wipersOf(physics::WiperDrive::pneumatic)};
	auto reference{wipersOf(physics::WiperDrive::pneumatic)};
	pneumaticWipers.StepSelector(1);
	reference.StepSelector(1);
	pneumaticWipers.DragHandle(0, 0.5);
	for (auto step{0}; step < 200; ++step) {
		pneumaticWipers.Update(cab1, 0.02);
		reference.Update(cab1, 0.02);
		REQUIRE(pneumaticWipers.Position(0) == reference.Position(0));
	}
}

TEST_CASE("wipers: the handle doesn't move an electric wiper, nor a pneumatic one its air drives") {
	auto electric{wipersOf(physics::WiperDrive::electric)};
	electric.HoldHandle(0, true);
	run(electric, cab1, 1.0);
	CHECK(electric.Position(0) == 0.0);

	auto pneumaticWipers{wipersOf(physics::WiperDrive::pneumatic)};
	auto reference{wipersOf(physics::WiperDrive::pneumatic)};
	pneumaticWipers.StepSelector(1);
	reference.StepSelector(1);
	pneumaticWipers.HoldHandle(0, true);
	for (auto step{0}; step < 200; ++step) {
		pneumaticWipers.Update(cab1, 0.02);
		reference.Update(cab1, 0.02);
		REQUIRE(pneumaticWipers.Position(0) == reference.Position(0));
	}
}

TEST_CASE("wipers: a pneumatic wiper moving tells the vehicle its air works, an electric one doesn't") {
	for (auto const drive : {physics::WiperDrive::pneumatic, physics::WiperDrive::electric}) {
		auto wipers{wipersOf(drive)};
		wipers.StepSelector(3);
		auto out{false};
		auto air{false};
		for (auto step{0}; step < 50; ++step) {
			auto const &motions{wipers.Update(cab1, 0.02)};
			out = out || motions[0].strokeOut;
			air = air || motions[0].movedByAir;
		}
		CHECK(out);
		CHECK(air == (drive == physics::WiperDrive::pneumatic));
	}
}

TEST_CASE("wipers: the channels of the masks follow the wipers from the end of the cab, by default") {
	using W = physics::Wipers;
	// front cab: R the first wiper, G the second ..; rear cab: R the last one, G the one before ..
	CHECK(W::MaskChannelWiper(0, 4, 1, 0) == 0);
	CHECK(W::MaskChannelWiper(1, 4, 1, 0) == 1);
	CHECK(W::MaskChannelWiper(3, 4, 1, 0) == 3);
	CHECK(W::MaskChannelWiper(0, 4, -1, 0) == 3);
	CHECK(W::MaskChannelWiper(1, 4, -1, 0) == 2);
	CHECK(W::MaskChannelWiper(2, 2, 1, 0) == -1); // a channel without a wiper
	CHECK(W::MaskChannelWiper(0, 4, 0, 0) == -1); // no cab
	// all the wipers at one cab (CabWipers=4 of 4) count as not given
	CHECK(W::MaskChannelWiper(0, 4, -1, 4) == 3);
	CHECK(W::MaskChannelWiper(1, 4, -1, 6) == 2);
}

TEST_CASE("wipers: with CabWipers the channels follow the wipers of the cab, alike in both cabs") {
	using W = physics::Wipers;
	// two at each cab, the first two at the front one: one mask for both cabs
	CHECK(W::MaskChannelWiper(0, 4, 1, 2) == 0);
	CHECK(W::MaskChannelWiper(1, 4, 1, 2) == 1);
	CHECK(W::MaskChannelWiper(0, 4, -1, 2) == 2);
	CHECK(W::MaskChannelWiper(1, 4, -1, 2) == 3);
	CHECK(W::MaskChannelWiper(2, 4, 1, 2) == -1); // B and A follow nothing: the wipers of the other cab aren't at this glass
	CHECK(W::MaskChannelWiper(3, 4, -1, 2) == -1);
	CHECK(W::MaskChannelWiper(0, 4, 0, 2) == -1);
	// one at each cab
	CHECK(W::MaskChannelWiper(0, 2, 1, 1) == 0);
	CHECK(W::MaskChannelWiper(0, 2, -1, 1) == 1);
	CHECK(W::MaskChannelWiper(1, 2, -1, 1) == -1);
	// the rear cab short of wipers: none
	CHECK(W::MaskChannelWiper(1, 3, -1, 2) == -1);

	vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}, {"3", "1.0", "0.0", "0.5"}})).set("WiperList", "CabWipers", 2)};
	CHECK(cab->wipers.config.cabWipers == 2);
	vehicle without{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}}))};
	CHECK(without->wipers.config.cabWipers == 0);
}

TEST_CASE("wipers: ReducerMax of WiperList gives pneumatic wipers a reducer, opened fully as the vehicle is placed") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}, {"3", "1.0", "0.0", "0.5"}}))
	                .set("WiperList", "Drive", "Pneumatic")
	                .set("WiperList", "MinPress", 1.5)
	                .set("WiperList", "ReducerMax", 5.0)};
	CHECK(cab->wipers.config.reducerMaxPressure == 5.0);
	CHECK(cab->wipers.HasReducer());
	CHECK(cab->wipers.ReducerSetting(0) == 1.0);

	vehicle electric{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}})).set("WiperList", "ReducerMax", 5.0)};
	CHECK_FALSE(electric->wipers.HasReducer()); // only the air goes through a reducer
	vehicle without{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}})).set("WiperList", "Drive", "Pneumatic")};
	CHECK_FALSE(without->wipers.HasReducer());

	// a reducer giving no more than MinPress counts as none: the wipers go at the speed of their rows on the main reservoir
	vehicle low{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}}))
	                .set("WiperList", "Drive", "Pneumatic")
	                .set("WiperList", "MinPress", 5.0)
	                .set("WiperList", "ReducerMax", 5.0)};
	CHECK_FALSE(low->wipers.HasReducer());
	CHECK(low->wipers.DrivePressure(0, 8.0) == 8.0);
	CHECK(low->wipers.StrokeSlowdown(low->wipers.DrivePressure(0, 8.0)) == 1.0);
}

TEST_CASE("wipers: the reducer sets the pressure of the air, and the pressure the speed of the strokes") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.minPressure = 1.5;
	wipers.config.reducerMaxPressure = 5.0;
	// the knob spans the pressures the wiper works at: closed no air, opened a little the least that moves it (1.85 bar), fully
	// open the full outlet; never above the main reservoir
	wipers.SetReducer(0, 0.0);
	CHECK(wipers.DrivePressure(0, 8.0) == 0.0);
	wipers.SetReducer(0, 0.001);
	CHECK(wipers.DrivePressure(0, 8.0) == doctest::Approx(1.85).epsilon(0.002));
	CHECK(wipers.StrokeSlowdown(wipers.DrivePressure(0, 8.0)) == doctest::Approx(10.0).epsilon(0.02)); // it moves, slowest
	wipers.SetReducer(0, 0.5);
	CHECK(wipers.DrivePressure(0, 8.0) == doctest::Approx(3.425));
	CHECK(wipers.DrivePressure(0, 2.0) == 2.0);
	wipers.SetReducer(0, 1.7);
	CHECK(wipers.ReducerSetting(0) == 1.0);
	CHECK(wipers.DrivePressure(0, 8.0) == 5.0);
	// the stroke of the row at the full outlet, twice as long at half the pressure over MinPress, still under a tenth of it
	CHECK(wipers.StrokeSlowdown(5.0) == 1.0);
	CHECK(wipers.StrokeSlowdown(3.25) == doctest::Approx(2.0));
	CHECK(wipers.StrokeSlowdown(1.85) == doctest::Approx(10.0));
	CHECK(wipers.StrokeSlowdown(1.8) == 0.0);
	CHECK(wipers.StrokeSlowdown(1.0) == 0.0);
}

TEST_CASE("wipers: a pneumatic wiper strokes slower with the reducer turned down, and stands with it closed") {
	auto timeToEnd = [](double const setting) {
		auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
		wipers.config.minPressure = 1.5;
		wipers.config.reducerMaxPressure = 5.0;
		wipers.SetReducer(0, setting);
		wipers.StepSelector(3); // 0.5 s a stroke at the full outlet, after 0.5 s parked
		auto seconds{0.0};
		while (wipers.Position(0) < 1.0 && seconds < 20.0) {
			wipers.Update(cab1, 0.01);
			seconds += 0.01;
		}
		return seconds;
	};
	CHECK(timeToEnd(1.0) == doctest::Approx(1.0).epsilon(0.03)); // 0.5 s parked and 0.5 s out, as without a reducer
	CHECK(timeToEnd(1.4 / 3.15) == doctest::Approx(1.5).epsilon(0.03)); // 3.25 bar: the stroke twice as long
	CHECK(timeToEnd(0.0) >= 20.0);

	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.minPressure = 1.5;
	wipers.config.reducerMaxPressure = 5.0;
	wipers.StepSelector(3);
	run(wipers, cab1, 0.8);
	auto const position{wipers.Position(0)};
	REQUIRE(position > 0.0);
	REQUIRE(position < 1.0);
	wipers.SetReducer(0, 0.0); // the air cut off by the reducer: it stops where it is, as a pneumatic wiper does
	run(wipers, cab1, 2.0);
	CHECK(wipers.Position(0) == position);
}

TEST_CASE("wipers: each wiper has a reducer of its own") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.minPressure = 1.5;
	wipers.config.reducerMaxPressure = 5.0;
	wipers.SetReducer(1, 0.0); // the second closed, the first open fully
	CHECK(wipers.DrivePressure(0, 8.0) == 5.0);
	CHECK(wipers.DrivePressure(1, 8.0) == 0.0);
	wipers.StepSelector(3); // all of them, 0.5 s a stroke after 0.5 s parked
	run(wipers, cab1, 0.8);
	CHECK(wipers.Position(0) > 0.0);
	CHECK(wipers.Position(1) == 0.0);
}

TEST_CASE("wipers: a pneumatic wiper without a reducer strokes at the speed of its row at any pressure above MinPress") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.minPressure = 3.0;
	wipers.SetReducer(0, 0.1); // no reducer: the knob changes nothing
	CHECK(wipers.StrokeSlowdown(3.1) == 1.0);
	CHECK(wipers.DrivePressure(0, 6.0) == 6.0);
}

TEST_CASE("wipers: a snapshot keeps the setting of the reducer") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic)};
	wipers.config.reducerMaxPressure = 5.0;
	wipers.SetReducer(0, 0.3);
	auto const snapshot{wipers.TakeSnapshot()};
	wipers.SetReducer(0, 1.0);
	wipers.RestoreSnapshot(snapshot);
	CHECK(wipers.ReducerSetting(0) == doctest::Approx(0.3));
}

TEST_CASE("wipers: a wiper the model doesn't have stands parked") {
	auto wipers{wipersOf(physics::WiperDrive::electric)};
	CHECK(wipers.Count() == 4);
	CHECK(wipers.Position(7) == 0.0);
	CHECK_FALSE(wipers.IsReturning(7));
	wipers.Fit(2); // never fewer
	CHECK(wipers.Count() == 4);
}

TEST_CASE("wipers: Control=Groups and Groups of WiperList give the wipers a switch for each group") {
	vehicle cab{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}, {"15", "1.0", "0.0", "0.5"}}))
	                .set("WiperList", "Drive", "Pneumatic")
	                .set("WiperList", "Control", "Groups")
	                .set("WiperList", "Groups", "1,1,2,2")};
	auto const &wipers{cab->wipers};
	CHECK(wipers.config.control == physics::WiperControl::groups);
	CHECK(wipers.SwitchOf(0) == 0);
	CHECK(wipers.SwitchOf(1) == 0);
	CHECK(wipers.SwitchOf(2) == 1);
	CHECK(wipers.SwitchOf(3) == 1);
	CHECK(wipers.SwitchOf(4) == -1); // not listed: the common switch
	CHECK(wipers.ReducerOf(3) == 1);
	CHECK(wipers.HasOwnSwitch(1));

	// a group out of the switches, or not a number, leaves its wiper on the common switch, and the log says so
	test::log_capture const log;
	vehicle odd{wiper_list(nlohmann::ordered_json::array({{"0", "1.0", "0.0", "0.5"}}))
	                .set("WiperList", "Control", "Groups")
	                .set("WiperList", "Groups", "2,5,x,1")};
	CHECK(odd->wipers.SwitchOf(0) == 1);
	CHECK(odd->wipers.SwitchOf(1) == -1);
	CHECK(odd->wipers.SwitchOf(2) == -1);
	CHECK(odd->wipers.SwitchOf(3) == 0);
	auto const logged{log.lines()};
	CHECK(std::ranges::count_if(logged, [](std::string const &line) { return line.find("WiperList Groups entry") != std::string::npos; }) == 2);
}

TEST_CASE("wipers: the wipers of a group work by its switch and on its reducer, from either cab or none") {
	auto wipers{wipersOf(physics::WiperDrive::pneumatic, physics::WiperControl::groups)};
	wipers.config.groups = {0, 0, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
	wipers.config.minPressure = 1.5;
	wipers.config.reducerMaxPressure = 5.0;
	// the switch of the first desk: its two wipers, not the other two
	wipers.StepSelector(0, 3);
	CHECK(wipers.SelectorPosition(1) == 0);
	run(wipers, {0, false, 6.0}, 0.8); // 0.5 s a stroke after 0.5 s parked
	CHECK(wipers.Position(0) > 0.0);
	CHECK(wipers.Position(1) > 0.0);
	CHECK(wipers.Position(2) == 0.0);
	CHECK(wipers.Position(3) == 0.0);
	// the knob of the second desk sets the air of both its wipers
	wipers.SetReducer(1, 0.0);
	CHECK(wipers.DrivePressure(2, 8.0) == 0.0);
	CHECK(wipers.DrivePressure(3, 8.0) == 0.0);
	CHECK(wipers.DrivePressure(0, 8.0) == 5.0);
	wipers.SetReducer(1, 1.0);
	wipers.StepSelector(1, 3);
	run(wipers, {0, false, 6.0}, 0.8);
	CHECK(wipers.Position(2) > 0.0);
	CHECK(wipers.Position(3) > 0.0);
	// the common switch moves none of them
	wipers.StepSelector(0, -3);
	wipers.StepSelector(1, -3);
	wipers.StepSelector(3);
	CHECK(wipers.SelectorPosition(0) == 0);
}
