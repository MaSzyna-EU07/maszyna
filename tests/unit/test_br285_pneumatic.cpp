#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/brakes.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/tractioncontroller.h"
#include "scratch.h"

// the friction brake of the BR 285 (Bombardier TRAXX F140 DE), its dynamic brake by the train brake and its compressor:
// docs/br285_v1/br285.fiz read by the parser of the game, against the maker's papers and the physics model built from
// them (Python), whose numbers the tests name

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

// the braking force of the friction brake at the rims [kN], fitted in the game to the 21 stopping distances of S5 p. 23
// (each within 4.3 %): 30.226 kN/bar over 0.573 bar at 120 km/h, greater by 7.76 % at rest. the reference model's
// fit, 26.22 kN/bar over 0.338 bar and 14.39 %, left the stop in P from 50 km/h 6.7 % short
double friction_force(double const Pressure, double const Speed) {
	return 30.226 * std::max(0.0, Pressure - 0.573) * (1.0 + 0.07759 * (120.0 - Speed) / 120.0);
}

// the pressure of the cylinders at which they give the force [kN]
double friction_pressure(double const Force, double const Speed) {
	return 0.573 + Force / (30.226 * (1.0 + 0.07759 * (120.0 - Speed) / 120.0));
}

// the share of the friction at rest lost with each km/h
constexpr double speedFade{0.07759 / 1.07759 / 120.0};

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the locomotive started on a rig with its distributor valve set, the brake let go
struct braked {
	vehicle loco;
	test::driven driven;
	explicit braked(int const Mode, double const Speed = 0.0, std::string const &File = br285_fiz) : loco{definition::source(File), 0.0, "br285", 1}, driven{test::driving(loco)} {
		rig(loco);
		make_ready(driven);
		loco->BrakeDelaySwitch(Mode);
		REQUIRE(loco->brakes.delaySetting == Mode);
		release(Speed);
	}
	// the handle of the train brake to running, until the cylinders are empty
	void release(double const Speed) {
		loco->BrakeLevelSet(position(bh_RP));
		for (int second = 0; second < 300 && (second < 2 || loco->brakes.cylinderPressure > 0.005); ++second) {
			test::HoldSpeed(driven, Speed, 1.0);
		}
		REQUIRE(loco->brakes.cylinderPressure <= 0.005);
	}
	double position(int const Of) { return loco->brakes.driverValve->GetPos(Of); }
	physics::br285::MainCircuit const &circuit() { return circuit_of(loco); }
	// against the motion, at the rims [kN]
	double dynamic_force() { return -circuit().Controller().Force() / 1000.0; }
	double friction() { return loco->Fb() / 1000.0; }
	double cylinders() { return loco->brakes.cylinderPressure; }
};

// the time the cylinders take from the handle of the train brake put to the position to the share of their greatest
// pressure [s], standing; under 0, never in the two minutes
double fill_time(braked &Run, int const Position, double const Pressure) {
	Run.loco->BrakeLevelSet(Run.position(Position));
	for (int step = 1; step <= 12000; ++step) {
		Run.driven.run(test::heldStep, test::heldTrack);
		if (Run.cylinders() >= Pressure) {
			return step * test::heldStep;
		}
	}
	return -1.0;
}

// the time the cylinders take from the handle put to running down to the pressure [s], standing
double release_time(braked &Run, double const Pressure) {
	Run.loco->BrakeLevelSet(Run.position(bh_RP));
	for (int step = 1; step <= 20000; ++step) {
		Run.driven.run(test::heldStep, test::heldTrack);
		if (Run.cylinders() <= Pressure) {
			return step * test::heldStep;
		}
	}
	return -1.0;
}

char const *name_of(int const Mode) {
	if (Mode == bdelay_R) {
		return "R";
	}
	return Mode == bdelay_P ? "P" : "G";
}

// the entry of the vehicle in a snapshot, as a reader of the file gets it
simulation::snapshot::record saved_state(vehicle &Loco) {
	namespace snapshot = simulation::snapshot;
	snapshot::record entry{"vehicle", Loco->Name};
	snapshot::capture_mover(entry, Loco.physics());
	snapshot::document document;
	document.add("snapshot", "1");
	document.records.emplace_back(entry);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

} // namespace

TEST_CASE("br285: the brake of the file is the one of the papers") {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const &brakes{loco->brakes.config};
	// the cylinders: 3.6 bar in R, 2.55 bar in P and G
	CHECK(brakes.maxCylinderPressure[3] == doctest::Approx(3.6));
	CHECK(brakes.maxCylinderPressure[3] / brakes.rapidRatio == doctest::Approx(2.55).epsilon(0.001));
	CHECK(brakes.frictionSpeedFade == doctest::Approx(speedFade).epsilon(0.0001));
	CHECK(brakes.chamberNozzles.fillG == doctest::Approx(0.072));
	CHECK(brakes.chamberNozzles.fillPR == doctest::Approx(0.45));
	CHECK(brakes.chamberNozzles.releaseG == doctest::Approx(0.110));
	CHECK(brakes.chamberNozzles.releasePR == doctest::Approx(0.225));
	CHECK(brakes.independentTraxx);
	CHECK(brakes.independentTraxxRate == doctest::Approx(0.20));
	// the force by the pressure and the speed: K (p - p0) (1 + 0.0776 (120 - v) / 120)
	for (auto const pressure : {0.573, 0.859, 1.357, 2.448, 2.55, 3.6}) {
		for (auto const speed : {0.0, 30.0, 80.0, 120.0, 140.0}) {
			CAPTURE(pressure);
			CAPTURE(speed);
			CHECK(loco->BrakeForceP(pressure, speed) / 1000.0 == doctest::Approx(friction_force(pressure, speed)).epsilon(0.002));
		}
	}
	// the train brake of the drive: kN, bar, and the pressures of the brake pipe the vehicle has
	auto const &control{circuit_of(loco).Controller()};
	CHECK(control.config.trainBrakeForceRapid == doctest::Approx(130000.0));
	CHECK(control.config.trainBrakeForce == doctest::Approx(100000.0));
	CHECK(control.config.trainBrakeLeastDrop == doctest::Approx(0.15));
	CHECK(control.config.emergencyBrakeForce == doctest::Approx(30000.0));
	CHECK(control.config.emergencyPipePressure == doctest::Approx(2.5));
	CHECK(control.config.brakePipeHigh == doctest::Approx(5.0));
	CHECK(control.config.brakePipeLow == doctest::Approx(3.4));
	// the share of the full service application by the pressure of the brake pipe
	CHECK(control.TrainBrakeShare(5.0) == 0.0);
	CHECK(control.TrainBrakeShare(4.86) == 0.0);
	CHECK(control.TrainBrakeShare(4.6) == doctest::Approx(0.25));
	CHECK(control.TrainBrakeShare(3.4) == doctest::Approx(1.0));
	CHECK(control.TrainBrakeShare(0.0) == 1.0);
}

TEST_CASE("br285: dynamic brake from the train brake") {
	// the reference model at the full service application (the brake pipe at 3.4 bar): the locomotive brakes with
	// 130 kN in R and 100 kN in P and G, the motors first and the cylinders for the rest, with no more than their
	// 3.6 bar in R and 2.55 bar in P and G. the pressure the cylinders need for the rest, and what they give at their
	// most, from the friction of the pads (friction_force(): 90.3 and 58.4 kN at 140 km/h, which leaves R there at
	// its 130 kN)
	struct point {
		int mode;
		double speed; // [km/h]
		double dynamic; // [kN]
		double total; // [kN]
	};
	constexpr std::array<point, 13> points{{
	    {bdelay_R, 30.0, 130.0, 130.0},
	    {bdelay_R, 40.0, 130.0, 130.0},
	    {bdelay_R, 50.0, 115.2, 130.0},
	    {bdelay_R, 80.0, 72.0, 130.0},
	    {bdelay_R, 140.0, 41.143, 130.0},
	    {bdelay_P, 30.0, 100.0, 100.0},
	    {bdelay_P, 40.0, 100.0, 100.0},
	    {bdelay_P, 50.0, 100.0, 100.0},
	    {bdelay_P, 80.0, 72.0, 100.0},
	    {bdelay_P, 140.0, 41.143, 100.0},
	    {bdelay_G, 30.0, 100.0, 100.0},
	    {bdelay_G, 80.0, 72.0, 100.0},
	    {bdelay_G, 140.0, 41.143, 100.0},
	}};
	air_temperature const air{20.f};
	std::string measured;
	for (auto const &at : points) {
		CAPTURE(name_of(at.mode));
		CAPTURE(at.speed);
		braked run{at.mode, at.speed};
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, at.speed, 60.0);
		REQUIRE(run.loco->brakePipe.Pressure() == doctest::Approx(3.4).epsilon(0.01));
		auto const dynamic{run.dynamic_force()};
		auto const friction{run.friction()};
		measured += std::format("{} {:.0f} km/h: {:.1f} + {:.1f} = {:.1f} kN at {:.3f} bar; ", name_of(at.mode), at.speed, dynamic, friction, dynamic + friction, run.cylinders());
		auto const most{at.mode == bdelay_R ? 3.6 : 2.55};
		auto const rest{at.total - at.dynamic};
		auto const pressure{rest > 0.0 ? std::min(most, friction_pressure(rest, at.speed)) : 0.0};
		CHECK(dynamic + friction == doctest::Approx(at.dynamic + (rest > 0.0 ? friction_force(pressure, at.speed) : 0.0)).epsilon(0.05));
		CHECK(dynamic == doctest::Approx(at.dynamic).epsilon(0.02));
		// within 0.05 bar
		CHECK(std::abs(run.cylinders() - pressure) < 0.05);
		CHECK(run.loco->brakes.electrodynamic.on);
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the motors brake by the train brake only with the drive ready, and give the cylinders back what they lose") {
	air_temperature const air{20.f};
	SUBCASE("the line breaker open: the cylinders alone, with their whole pressure") {
		braked run{bdelay_R, 80.0};
		run.loco->MainSwitch(false);
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 80.0, 40.0);
		CHECK(run.dynamic_force() == 0.0);
		CHECK(run.circuit().BlendedBrakeForce() < 0.0);
		CHECK(run.cylinders() == doctest::Approx(3.6).epsilon(0.02));
		CHECK(run.friction() == doctest::Approx(friction_force(3.6, 80.0)).epsilon(0.02));
	}
	SUBCASE("slowing down under the speed of the whole dynamic brake the cylinders take over, and standing they have it all") {
		braked run{bdelay_P, 80.0};
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 80.0, 30.0);
		REQUIRE(run.cylinders() == doctest::Approx(1.357).epsilon(0.05));
		// 5 km/h: half of the 150 kN is left, 75 kN, and 25 kN for the cylinders
		test::HoldSpeed(run.driven, 5.0, 30.0);
		CHECK(run.dynamic_force() == doctest::Approx(75.0).epsilon(0.02));
		CHECK(run.dynamic_force() + run.friction() == doctest::Approx(100.0).epsilon(0.05));
		test::HoldSpeed(run.driven, 0.0, 30.0);
		CHECK(run.dynamic_force() == 0.0);
		CHECK(run.circuit().BlendedBrakeForce() < 0.0);
		CHECK(run.cylinders() == doctest::Approx(2.55).epsilon(0.02));
	}
	SUBCASE("the brake let go: no force of the motors, the cylinders empty and held so, the valve its own again with the next application") {
		braked run{bdelay_R, 80.0};
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 80.0, 30.0);
		REQUIRE(run.dynamic_force() == doctest::Approx(72.0).epsilon(0.02));
		REQUIRE(run.loco->brakes.distributor->OwnPressureLimit() == doctest::Approx(2.448).epsilon(0.05));
		run.release(80.0);
		CHECK(run.dynamic_force() == 0.0);
		// nothing is left to the cylinders the motors held until the brake is applied anew
		CHECK(run.circuit().BlendedBrakeForce() == 0.0);
		CHECK(run.loco->brakes.distributor->OwnPressureLimit() == 0.0);
		CHECK_FALSE(run.loco->brakes.electrodynamic.on);
		// applied standing, where the motors don't brake: the valve by itself
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 0.0, 30.0);
		CHECK(run.circuit().BlendedBrakeForce() < 0.0);
		CHECK(run.loco->brakes.distributor->OwnPressureLimit() == -1.0);
		CHECK(run.cylinders() == doctest::Approx(3.6).epsilon(0.02));
	}
	SUBCASE("a part of the service application: the motors give all of it running, the valve by itself its share of the pressure standing") {
		// the handle held at braking until the pipe is at 4.2 bar, then at holding
		auto const applied{[](braked &run, double const speed) {
			run.loco->BrakeLevelSet(run.position(bh_FB));
			for (int step = 0; step < 2000 && run.loco->brakePipe.Pressure() > 4.2; ++step) {
				test::HoldSpeed(run.driven, speed, test::heldStep);
			}
			run.loco->BrakeLevelSet(2.0);
			test::HoldSpeed(run.driven, speed, 40.0);
			return run.circuit().Controller().TrainBrakeShare(run.loco->brakePipe.Pressure());
		}};
		braked running{bdelay_P, 80.0};
		auto const share{applied(running, 80.0)};
		REQUIRE(share > 0.3);
		REQUIRE(share < 0.7);
		CHECK(running.dynamic_force() == doctest::Approx(100.0 * share).epsilon(0.02));
		CHECK(running.friction() == 0.0);
		CHECK(running.cylinders() < 0.05);
		// standing the valve is not held, and gives the share of its 2.55 bar, not the pressure of the force: less
		// than the force asked for (a departure from the reference model, which sets the pressure of the missing force)
		braked standing{bdelay_P, 0.0};
		auto const standingShare{applied(standing, 0.0)};
		CHECK(standing.circuit().BlendedBrakeForce() < 0.0);
		CHECK(standing.cylinders() == doctest::Approx(2.55 * standingShare).epsilon(0.10));
		MESSAGE(std::format("standing in P with the pipe at {:.2f} bar: {:.3f} bar, {:.1f} kN of the {:.1f} kN asked for", standing.loco->brakePipe.Pressure(), standing.cylinders(), standing.friction(),
		                    100.0 * standingShare));
		CHECK(standing.friction() < 100.0 * standingShare);
	}
	SUBCASE("the independent brake isn't held by the motors braking") {
		braked run{bdelay_P, 40.0};
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 40.0, 30.0);
		REQUIRE(run.cylinders() < 0.05);
		run.loco->IncLocalBrakeLevel(LocalBrakePosNo);
		test::HoldSpeed(run.driven, 40.0, 20.0);
		// the whole 3.6 bar of the independent brake
		CHECK(run.cylinders() == doctest::Approx(3.6).epsilon(0.02));
		CHECK(run.friction() == doctest::Approx(friction_force(3.6, 40.0)).epsilon(0.03));
		// the motors go on braking with the 100 kN of the train brake, not with the 144 kN the dynamic brake has at
		// 40 km/h: the handle of the independent brake is that of the air brake alone (UCList: LocalBrakeED=No)
		CHECK(run.dynamic_force() == doctest::Approx(100.0).epsilon(0.02));
	}
}

TEST_CASE("br285: the control of the dynamic brake by the train brake") {
	// the part by itself, with the numbers of the file
	physics::br285::PowerChain const chain{.generatorEfficiency = 0.9728, .tractionEfficiency = 0.985 * 0.940057 * 0.98, .auxiliaryPower = 18.2e3, .fanPower = 0.0};
	physics::br285::TractionController control;
	control.config.startingForce = 300.09e3;
	control.config.wheelPower = 2042.8e3;
	control.config.forceRate = 150.0e3;
	control.config.loadLine.points = {{0.0, 600.0}, {1.0, 1800.0}};
	control.config.brakeForce = 150.0e3;
	control.config.brakePower = 1600.0e3;
	control.config.brakeFullSpeed = 10.0 / 3.6;
	control.config.trainBrakeForceRapid = 130.0e3;
	control.config.trainBrakeForce = 100.0e3;
	control.config.trainBrakeLeastDrop = 0.15;
	control.config.emergencyBrakeForce = 30.0e3;
	control.config.emergencyPipePressure = 2.5;
	control.config.brakePipeHigh = 5.0;
	control.config.brakePipeLow = 3.4;
	struct state {
		double effort{0.0};
		double pipe{5.0};
		bool rapid{true};
		bool ready{true};
		double resistors{1.0};
		double speed{80.0 / 3.6};
	};
	auto const settled{[&control, &chain](state const &at) {
		for (int step = 0; step < 300; ++step) {
			control.Update({.effort = at.effort,
			                .speed = at.speed,
			                .engineRpm = 1800.0,
			                .enginePower = 2.4e6,
			                .ratedPower = 2.4e6,
			                .chain = chain,
			                .dt = 0.01,
			                .resistorShare = at.resistors,
			                .generatedLimit = 1.8e6,
			                .brakePipePressure = at.pipe,
			                .rapidBrakeSetting = at.rapid,
			                .driveReady = at.ready});
		}
	}};
	SUBCASE("released, and under the least drop of the pipe: nothing") {
		settled({});
		CHECK(control.Force() == 0.0);
		CHECK(control.TrainBrakeDemand() == 0.0);
		CHECK(control.BlendedBrakeForce() < 0.0);
		settled({.pipe = 4.86});
		CHECK(control.Force() == 0.0);
		CHECK(control.BlendedBrakeForce() < 0.0);
	}
	SUBCASE("a part of the service application: the motors give all of it while they can") {
		// half of the way to 3.4 bar: 65 kN in R, under the 72 kN there are at 80 km/h
		settled({.pipe = 4.2});
		CHECK(control.TrainBrakeDemand() == doctest::Approx(65.0e3));
		CHECK(control.Force() == doctest::Approx(-65.0e3));
		CHECK(control.BlendedBrakeForce() == doctest::Approx(0.0).scale(1.0e3));
		// in P 50 kN
		settled({.pipe = 4.2, .rapid = false});
		CHECK(control.Force() == doctest::Approx(-50.0e3));
	}
	SUBCASE("the full application: the cylinders are left what the motors don't give") {
		settled({.pipe = 3.4});
		CHECK(control.Force() == doctest::Approx(-72.0e3));
		CHECK(control.BlendedBrakeForce() == doctest::Approx(58.0e3));
		// under 3.4 bar and over the pressure of the emergency application it stays the full one
		settled({.pipe = 3.0});
		CHECK(control.BlendedBrakeForce() == doctest::Approx(58.0e3));
		// a hot resistor takes half: the cylinders get the rest
		settled({.pipe = 3.4, .resistors = 0.5});
		CHECK(control.Force() == doctest::Approx(-36.0e3));
		CHECK(control.BlendedBrakeForce() == doctest::Approx(94.0e3));
	}
	SUBCASE("the pipe released after the motors took the part of the cylinders: nothing left for them until it is applied anew") {
		settled({.pipe = 3.4});
		REQUIRE(control.BlendedBrakeForce() == doctest::Approx(58.0e3));
		// on the way up the motors and the cylinders share what the pipe still asks for
		settled({.pipe = 4.6});
		CHECK(control.Force() == doctest::Approx(-32.5e3));
		CHECK(control.BlendedBrakeForce() == doctest::Approx(0.0).scale(1.0e3));
		settled({.pipe = 5.0});
		CHECK(control.Force() == 0.0);
		CHECK(control.TrainBrakeDemand() == 0.0);
		CHECK(control.BlendedBrakeForce() == 0.0);
		// and it stays so whatever the drive does meanwhile
		settled({.pipe = 5.0, .ready = false});
		CHECK(control.BlendedBrakeForce() == 0.0);
		// applied anew with the motors braking: their part again
		settled({.pipe = 3.4});
		CHECK(control.BlendedBrakeForce() == doctest::Approx(58.0e3));
		settled({.pipe = 5.0});
		REQUIRE(control.BlendedBrakeForce() == 0.0);
		// applied anew without them: the valve by itself, and so it is let go
		settled({.pipe = 3.4, .ready = false});
		CHECK(control.BlendedBrakeForce() < 0.0);
		settled({.pipe = 5.0, .ready = false});
		CHECK(control.BlendedBrakeForce() < 0.0);
		// an emergency application ends it at once
		settled({.pipe = 3.4});
		settled({.pipe = 5.0});
		REQUIRE(control.BlendedBrakeForce() == 0.0);
		settled({.pipe = 0.0});
		CHECK(control.BlendedBrakeForce() < 0.0);
	}
	SUBCASE("the greater of the controller's brake and of the train brake's holds, and nothing drives against the train brake") {
		settled({.effort = -1.0, .pipe = 4.6, .speed = 30.0 / 3.6});
		CHECK(control.Force() == doctest::Approx(-150.0e3));
		// the motors give more than the 32.5 kN the train brake asks for: nothing left for the cylinders
		CHECK(control.BlendedBrakeForce() == doctest::Approx(0.0).scale(1.0e3));
		settled({.effort = -0.1, .pipe = 3.4, .speed = 30.0 / 3.6});
		CHECK(control.Force() == doctest::Approx(-130.0e3));
		settled({.effort = 1.0, .pipe = 3.4});
		CHECK(control.Force() == doctest::Approx(-72.0e3));
		CHECK(control.Demand() == 0.0);
	}
	SUBCASE("the emergency application: 30 kN of the motors, and the cylinders aren't held") {
		settled({.pipe = 2.4});
		CHECK(control.Force() == doctest::Approx(-30.0e3));
		CHECK(control.TrainBrakeDemand() == 0.0);
		CHECK(control.BlendedBrakeForce() < 0.0);
		// with the controller's brake asked for besides, the greater
		settled({.effort = -1.0, .pipe = 0.0});
		CHECK(control.Force() == doctest::Approx(-72.0e3));
		CHECK(control.BlendedBrakeForce() < 0.0);
	}
	SUBCASE("without the drive ready: nothing by the train brake") {
		settled({.pipe = 3.4, .ready = false});
		CHECK(control.Force() == 0.0);
		CHECK(control.BlendedBrakeForce() < 0.0);
		settled({.pipe = 0.0, .ready = false});
		CHECK(control.Force() == 0.0);
	}
	SUBCASE("without the keys of the train brake the pipe does nothing") {
		control.config.trainBrakeForceRapid = 0.0;
		control.config.trainBrakeForce = 0.0;
		control.config.trainBrakeLeastDrop = 0.0;
		control.config.emergencyBrakeForce = 0.0;
		control.config.emergencyPipePressure = 0.0;
		for (auto const pipe : {5.0, 4.2, 3.4, 0.0}) {
			settled({.pipe = pipe});
			CHECK(control.Force() == 0.0);
			CHECK(control.BlendedBrakeForce() < 0.0);
		}
		settled({.effort = 1.0, .pipe = 0.0});
		CHECK(control.Force() == doctest::Approx(2042.8e3 * 3.6 / 80.0));
	}
}

TEST_CASE("br285: emergency braking adds 30 kN of dynamic brake") {
	// the reference model at 80 km/h: 30 kN of the motors, the cylinders at their whole pressure
	struct point {
		int mode;
		double pressure; // [bar]
	};
	constexpr std::array<point, 3> points{{{bdelay_R, 3.6}, {bdelay_P, 2.55}, {bdelay_G, 2.55}}};
	air_temperature const air{20.f};
	for (auto const &at : points) {
		CAPTURE(name_of(at.mode));
		braked run{at.mode, 80.0};
		run.loco->BrakeLevelSet(run.position(bh_EB));
		test::HoldSpeed(run.driven, 80.0, 40.0);
		REQUIRE(run.loco->brakePipe.Pressure() < 0.5);
		MESSAGE(std::format("{}: {:.2f} kN of the motors, {:.2f} kN of the cylinders at {:.3f} bar", name_of(at.mode), run.dynamic_force(), run.friction(), run.cylinders()));
		CHECK(run.dynamic_force() == doctest::Approx(30.0).epsilon(0.02));
		CHECK(run.cylinders() == doctest::Approx(at.pressure).epsilon(0.02));
		CHECK(run.friction() == doctest::Approx(friction_force(at.pressure, 80.0)).epsilon(0.02));
		CHECK(run.circuit().BlendedBrakeForce() < 0.0);
	}
}

TEST_CASE("br285: emergency stopping distances") {
	// the locomotive alone on a level track, without the dynamic brake (the line breaker open): the distances of the
	// maker's papers [m] from the speeds they were measured at [km/h]
	struct stop {
		double speed;
		double distance;
	};
	struct series {
		int mode;
		std::array<stop, 7> stops;
	};
	constexpr std::array<series, 3> papers{{
	    {bdelay_G, {{{49.9, 235.1}, {69.9, 399.4}, {79.8, 493.8}, {89.8, 600.6}, {109.8, 842.9}, {120.1, 975.4}, {140.0, 1272.1}}}},
	    {bdelay_P, {{{49.7, 154.8}, {69.7, 280.7}, {79.7, 360.4}, {89.7, 450.1}, {109.6, 656.5}, {119.9, 773.1}, {139.8, 1031.8}}}},
	    {bdelay_R, {{{50.0, 103.5}, {70.0, 199.2}, {80.0, 250.9}, {89.9, 314.6}, {109.9, 462.4}, {120.1, 547.0}, {140.1, 732.6}}}},
	}};
	air_temperature const air{20.f};
	std::string measured;
	for (auto const &of : papers) {
		for (std::size_t i = 0; i < of.stops.size(); ++i) {
			auto const &from{of.stops[i]};
			CAPTURE(name_of(of.mode));
			CAPTURE(from.speed);
			braked run{of.mode, from.speed};
			run.loco->MainSwitch(false);
			test::HoldSpeed(run.driven, from.speed, 0.5);
			run.loco->BrakeLevelSet(run.position(bh_EB));
			auto distance{0.0};
			auto time{0.0};
			while (run.loco->V() > 0.01 && time < 200.0) {
				run.driven.run(test::heldStep, test::heldTrack);
				distance += run.loco->V() * test::heldStep;
				time += test::heldStep;
			}
			REQUIRE(time < 200.0);
			measured += std::format("{} {:.1f} km/h: {:.1f} m ({:+.1f} %); ", name_of(of.mode), from.speed, distance, 100.0 * (distance / from.distance - 1.0));
			// every stop within 5 % of the papers, P from 50 km/h too (-4.3 %, with the reference model's friction -6.7 %)
			CHECK(distance == doctest::Approx(from.distance).epsilon(0.05));
		}
	}
	MESSAGE(measured);
}

TEST_CASE("br285: brake cylinder fill and release times") {
	// the times of the distributor valve as a valve is measured: filling in an emergency application up to 95 % of the
	// greatest pressure, 3.0 s in P and 18 s in G; letting go from the full service application down to 0.4 bar, 17 s
	// in P and 50 s in G. R has the times of P. the specification asks for the filling at the full service
	// application: there the driver's valve of the game (MHZ_6P, shared) takes the brake pipe down in its own time,
	// and the cylinders of P and R fill in 5.8 s, not in 3 s. that time is held to what was measured, so that a change
	// of the handle or of the valve shows
	struct times {
		int mode;
		double full; // [bar]
		double fill; // [s]
		double release; // [s]
	};
	constexpr std::array<times, 3> papers{{{bdelay_P, 2.55, 3.0, 17.0}, {bdelay_G, 2.55, 18.0, 50.0}, {bdelay_R, 3.6, 3.0, 17.0}}};
	std::string measured;
	for (auto const &of : papers) {
		CAPTURE(name_of(of.mode));
		braked run{of.mode};
		auto const fill{fill_time(run, bh_EB, 0.95 * of.full)};
		run.driven.run(20.0, test::heldTrack);
		CHECK(run.cylinders() == doctest::Approx(of.full).epsilon(0.01));
		run.release(0.0);
		auto const service{fill_time(run, bh_FB, 0.95 * of.full)};
		run.driven.run(30.0, test::heldTrack);
		REQUIRE(run.cylinders() == doctest::Approx(of.full).epsilon(0.02));
		auto const release{release_time(run, 0.4)};
		measured += std::format("{}: fills in {:.2f} s (emergency), {:.2f} s (full service), lets go in {:.2f} s; ", name_of(of.mode), fill, service, release);
		CHECK(fill == doctest::Approx(of.fill).epsilon(0.10));
		CHECK(release == doctest::Approx(of.release).epsilon(0.10));
		// measured 5.77 s (P), 5.82 s (R), 17.73 s (G); 7.15 s and 7.13 s before the first stage of 0.4 bar of B+
		// (BrakeHandleFirstStage), which takes the pipe down at once
		CHECK(service == doctest::Approx(of.mode == bdelay_G ? 18.0 : 5.8).epsilon(0.10));
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the independent brake goes up in 5 s") {
	braked run{bdelay_P};
	run.loco->IncLocalBrakeLevel(LocalBrakePosNo);
	run.driven.run(4.9, test::heldTrack);
	CHECK(run.loco->eim_localbrake == doctest::Approx(0.98).epsilon(0.01));
	run.driven.run(0.2, test::heldTrack);
	CHECK(run.loco->eim_localbrake == 1.0);
	// the cylinders follow: 95 % of their 3.6 bar within the 5 s and a tenth, then the whole
	auto reached{5.1};
	while (reached < 20.0 && run.cylinders() < 0.95 * 3.6) {
		run.driven.run(test::heldStep, test::heldTrack);
		reached += test::heldStep;
	}
	MESSAGE(std::format("the cylinders at 95 % of 3.6 bar {:.2f} s after the handle", reached));
	CHECK(reached < 5.5);
	run.driven.run(15.0, test::heldTrack);
	CHECK(run.cylinders() == doctest::Approx(3.6).epsilon(0.02));
	// and down
	run.loco->DecLocalBrakeLevel(LocalBrakePosNo);
	run.driven.run(4.9, test::heldTrack);
	CHECK(run.loco->eim_localbrake == doctest::Approx(0.02).epsilon(0.01).scale(1.0));
	run.driven.run(0.2, test::heldTrack);
	CHECK(run.loco->eim_localbrake == 0.0);
}

TEST_CASE("br285: main reservoir 8.5 to 10 bar") {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const driven{test::driving(loco)};
	loco.hold_main_reservoir(10.05);
	make_ready(driven);
	// full, the compressor stands
	REQUIRE_FALSE(loco->air.compressor.IsRunning());
	// under 8.5 bar it starts; the pipe of the main reservoir goes down with it
	loco.hold_main_reservoir(8.49);
	driven.run(20.0, test::heldTrack);
	REQUIRE(loco->air.compressor.IsRunning());
	loco.hold_main_reservoir(-1.0);
	auto from{-1.0};
	auto to{-1.0};
	for (int step = 1; step <= 12000 && to < 0.0; ++step) {
		driven.run(test::heldStep, test::heldTrack);
		if (from < 0.0 && loco->air.MainReservoirPressure() >= 8.5) {
			from = step * test::heldStep;
		}
		if (false == loco->air.compressor.IsRunning()) {
			to = step * test::heldStep;
		}
	}
	REQUIRE(from >= 0.0);
	REQUIRE(to >= 0.0);
	MESSAGE(std::format("from 8.5 bar to {:.3f} bar in {:.2f} s", loco->air.MainReservoirPressure(), to - from));
	CHECK(loco->air.MainReservoirPressure() == doctest::Approx(10.0).epsilon(0.002));
	CHECK(to - from == doctest::Approx(30.0).epsilon(0.05));
	// and it stays out until the pressure is under 8.5 bar again
	driven.run(30.0, test::heldTrack);
	CHECK_FALSE(loco->air.compressor.IsRunning());
}

TEST_CASE("br285: the compressor takes its power from the DC link beside the drive, which keeps its force") {
	air_temperature const air{20.f};
	struct load {
		double force; // [kN]
		double revolutions; // [rpm]
		double shaft; // what the circuit takes from the shaft [kW]
		bool compressor;
	};
	auto const full_load{[](double const reservoir) {
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		loco->WheelsetsForTest().config.dry.mu0 = 5.0;
		loco.hold_main_reservoir(reservoir);
		make_ready(driven);
		full_effort(driven);
		test::HoldSpeed(driven, 80.0, 60.0);
		return load{loco->Ft() / 1000.0, 60.0 * loco->enrot, circuit_of(loco).ShaftPower() / 1000.0, loco->air.compressor.IsRunning()};
	}};
	auto const standing{full_load(10.05)};
	auto const working{full_load(9.0)};
	REQUIRE_FALSE(standing.compressor);
	REQUIRE(working.compressor);
	MESSAGE(std::format("the compressor standing {:.2f} kN at {:.1f} rpm, working {:.2f} kN at {:.1f} rpm", standing.force, standing.revolutions, working.force, working.revolutions));
	// the engine has the power for both at 80 km/h: the force at the rims stays, the generator takes the 26.1 kW of
	// the compressor besides (A), through its efficiency
	CHECK(working.force == doctest::Approx(standing.force).epsilon(0.001));
	CHECK(working.shaft - standing.shaft == doctest::Approx(26.1 / 0.9728).epsilon(0.01));
	// and the engine is set faster along its load line by as much: 1000 rpm for the whole 2400 kW there
	CHECK(working.revolutions - standing.revolutions == doctest::Approx(26.1 / 0.9728 / 2400.0 * 1000.0).epsilon(0.1));
}

TEST_CASE("br285: what the compressor takes of the engine idling") {
	// the papers have 26.1 kW whenever the compressor runs, whatever the revolutions of the engine: the auxiliary
	// converter takes it from the DC link (TraxxDrive: CompressorDraw)
	auto const idling{[](double const reservoir) {
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		loco.hold_main_reservoir(reservoir);
		make_ready(driven);
		driven.run(60.0, test::heldTrack);
		REQUIRE(loco->air.compressor.IsRunning() == (reservoir < 10.0));
		REQUIRE(loco->Governor().config.compressorPower == 0.0);
		return std::pair{loco->Governor().ShaftPower(), circuit_of(loco).ShaftPower() / 1000.0};
	}};
	auto const [standing, standingCircuit]{idling(10.05)};
	auto const [working, workingCircuit]{idling(9.25)};
	MESSAGE(std::format("idling: {:.2f} kW of the engine with the compressor standing, {:.2f} kW with it working against 9.25 bar", standing, working));
	// counted once: what the circuit takes from the shaft is what the engine gives, the compressor in it, the game's
	// own CompressorShaftPower not in the file
	CHECK(working == doctest::Approx(workingCircuit).epsilon(0.001));
	CHECK(standing == doctest::Approx(standingCircuit).epsilon(0.001));
	CHECK(standing == doctest::Approx(18.2 / 0.9728).epsilon(0.01));
	CHECK(working - standing == doctest::Approx(26.1 / 0.9728).epsilon(0.01));
}

TEST_CASE("br285: without the new keys of the brake a vehicle has the brake it had") {
	test::scratch_folder const folder{"br285_brake_keys"};
	SUBCASE("the friction of the pads without DiskMuV is the material's alone") {
		vehicle with{definition::source(br285_fiz), 0.0, "br285", 1};
		vehicle without{definition::source(br285_changed(folder, {{" DiskMuV=6.0e-4", ""}})), 0.0, "br285", 1};
		CHECK(without->brakes.config.frictionSpeedFade == 0.0);
		CHECK(without->BrakeForceP(3.6, 0.0) == with->BrakeForceP(3.6, 0.0));
		for (auto const speed : {40.0, 120.0, 140.0}) {
			CAPTURE(speed);
			CHECK(without->BrakeForceP(3.6, speed) == without->BrakeForceP(3.6, 0.0));
			CHECK(with->BrakeForceP(3.6, speed) == doctest::Approx(without->BrakeForceP(3.6, speed) * (1.0 - speedFade * speed)).epsilon(0.0001));
		}
	}
	SUBCASE("the valve without the keys of its nozzles has those it always had") {
		auto const file{br285_changed(folder, {{" KEFillG=0.072 KEFillPR=0.45 KEReleaseG=0.110 KEReleasePR=0.225", ""}})};
		TKE::ChamberNozzles const usual;
		CHECK(usual.fillG == 0.113);
		CHECK(usual.fillPR == 0.636);
		CHECK(usual.releaseG == 0.139);
		CHECK(usual.releasePR == 0.283);
		{
			vehicle loco{definition::source(file), 0.0, "br285", 1};
			auto const &nozzles{loco->brakes.config.chamberNozzles};
			CHECK(nozzles.fillG == usual.fillG);
			CHECK(nozzles.fillPR == usual.fillPR);
			CHECK(nozzles.releaseG == usual.releaseG);
			CHECK(nozzles.releasePR == usual.releasePR);
		}
		// the times measured with them before the keys were there: 2.28 s in P and 11.49 s in G in an emergency
		// application, 13.07 s in P down to 0.4 bar from the full service one. G is 12.80 s since the return springs of
		// the cylinders (BCS) were fitted to the stopping distances of S5
		braked quick{bdelay_P, 0.0, file};
		CHECK(fill_time(quick, bh_EB, 0.95 * 2.55) == doctest::Approx(2.28).epsilon(0.02));
		quick.release(0.0);
		fill_time(quick, bh_FB, 0.95 * 2.55);
		quick.driven.run(30.0, test::heldTrack);
		CHECK(release_time(quick, 0.4) == doctest::Approx(13.07).epsilon(0.02));
		braked slow{bdelay_G, 0.0, file};
		CHECK(fill_time(slow, bh_EB, 0.95 * 2.55) == doctest::Approx(12.80).epsilon(0.02));
	}
	SUBCASE("a key which can't be is told and not taken") {
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{" DiskMuV=6.0e-4", " DiskMuV=-0.001"}, {" KEFillG=0.072", " KEFillG=0"}, {" LocalBrakeTraxxRate=0.20", " LocalBrakeTraxxRate=-1"}})), 0.0, "br285", 1};
		CHECK(test::Logged(log, "DiskMuV=-0.001 ignored"));
		CHECK(test::Logged(log, "KEFillG=0 ignored"));
		CHECK(test::Logged(log, "LocalBrakeTraxxRate=-1 ignored"));
		CHECK(loco->brakes.config.frictionSpeedFade == 0.0);
		CHECK(loco->brakes.config.chamberNozzles.fillG == 0.113);
		CHECK(loco->brakes.config.independentTraxxRate == 0.17);
	}
	SUBCASE("the independent brake without its pace goes at the one it had, all of it in 5.9 s") {
		braked run{bdelay_P, 0.0, br285_changed(folder, {{" LocalBrakeTraxxRate=0.20", ""}})};
		CHECK(run.loco->brakes.config.independentTraxxRate == 0.17);
		run.loco->IncLocalBrakeLevel(LocalBrakePosNo);
		run.driven.run(5.0, test::heldTrack);
		CHECK(run.loco->eim_localbrake == doctest::Approx(0.85).epsilon(0.01));
	}
	SUBCASE("without the keys of the train brake the motors don't brake by it and the valve isn't held") {
		air_temperature const air{20.f};
		auto const file{br285_changed(folder, {{" TrainBrakeForceR=130 TrainBrakeForcePG=100 TrainBrakeMinDrop=0.15 EmergencyBrakeForce=30 EmergencyPipePressure=2.5", ""}})};
		test::log_capture const log;
		braked run{bdelay_R, 80.0, file};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 80.0, 40.0);
		CHECK(run.dynamic_force() == 0.0);
		CHECK(run.circuit().BlendedBrakeForce() < 0.0);
		CHECK(run.loco->brakes.distributor->OwnPressureLimit() == -1.0);
		CHECK(run.cylinders() == doctest::Approx(3.6).epsilon(0.02));
		run.loco->BrakeLevelSet(run.position(bh_EB));
		test::HoldSpeed(run.driven, 80.0, 20.0);
		CHECK(run.dynamic_force() == 0.0);
	}
}

TEST_CASE("br285: the limit of the distributor valve goes through a snapshot, and the latches of a KE valve are those they were") {
	namespace snapshot = simulation::snapshot;
	vehicle first{definition::source(br285_fiz), 0.0, "br285", 1};
	auto &valve{*first->brakes.distributor};
	// a KE valve keeps the five numbers it kept before there was a limit: a snapshot holds its latches only for a
	// valve with as many, so one number more would lose those of every file written before
	REQUIRE(valve.latches().size() == 5);
	CHECK(valve.OwnPressureLimit() == -1.0);
	auto latches{valve.latches()};
	for (auto &value : latches) {
		value = (value == 0.0 ? 1.0 : 0.0);
	}
	valve.latches(latches);
	// not held, the entry is the one of before: no key of the limit
	auto const plain{saved_state(first)};
	CHECK_FALSE(plain.has("brakeownlimit"));
	CHECK(snapshot::text_numbers(plain.text("brakelatches")) == latches);
	valve.SetOwnPressureLimit(1.25);
	auto const held{saved_state(first)};
	CHECK(held.value("brakeownlimit", -1.0) == 1.25);
	CHECK(snapshot::text_numbers(held.text("brakelatches")) == latches);

	vehicle second{definition::source(br285_fiz), 0.0, "br285", 1};
	REQUIRE(second->brakes.distributor->latches() != latches);
	snapshot::apply_mover(second.physics(), held);
	CHECK(second->brakes.distributor->latches() == latches);
	CHECK(second->brakes.distributor->OwnPressureLimit() == 1.25);
	// and an entry without the key, as every one written before: the latches come back, the valve isn't held
	snapshot::apply_mover(second.physics(), plain);
	CHECK(second->brakes.distributor->latches() == latches);
	CHECK(second->brakes.distributor->OwnPressureLimit() == -1.0);
	// a limit which can't be isn't taken
	auto wrong{held};
	wrong.set("brakeownlimit", -3.0);
	snapshot::apply_mover(second.physics(), wrong);
	CHECK(second->brakes.distributor->OwnPressureLimit() == -1.0);
	static_cast<void>(snapshot::take_refusals());
}

TEST_CASE("br285: the state of the control which holds the cylinders goes through the numbers of a snapshot") {
	air_temperature const air{20.f};
	braked run{bdelay_R, 80.0};
	run.loco->BrakeLevelSet(run.position(bh_FB));
	test::HoldSpeed(run.driven, 80.0, 30.0);
	run.loco->BrakeLevelSet(run.position(bh_RP));
	// the pipe full again, the valve still with its pressure: the cylinders are held with nothing
	test::HoldSpeed(run.driven, 80.0, 9.0);
	REQUIRE(run.circuit().BlendedBrakeForce() == 0.0);
	auto const numbers{run.circuit().SaveNumbers()};
	REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
	CHECK(numbers[10] == 0.0);
	vehicle other{definition::source(br285_fiz), 0.0, "br285", 1};
	auto *restored{dynamic_cast<physics::br285::MainCircuit *>(other->DieselCircuitForTest())};
	REQUIRE(restored != nullptr);
	REQUIRE(restored->BlendedBrakeForce() < 0.0);
	restored->RestoreNumbers(numbers);
	CHECK(restored->BlendedBrakeForce() == 0.0);
	CHECK(restored->SaveNumbers() == numbers);
}

TEST_CASE("br285: letting the train brake go never brings the friction brake back") {
	// the full service application held with the motors braking, then the handle to running: the motors' part ends with
	// the brake pipe, long before the distributor valve has let its own pressure go. the cylinders the motors kept
	// empty, or part filled, must only empty from there
	struct point {
		int mode;
		double speed; // [km/h]
	};
	constexpr std::array<point, 5> points{{{bdelay_R, 30.0}, {bdelay_P, 40.0}, {bdelay_G, 30.0}, {bdelay_R, 80.0}, {bdelay_G, 80.0}}};
	air_temperature const air{20.f};
	std::string measured;
	for (auto const &at : points) {
		CAPTURE(name_of(at.mode));
		CAPTURE(at.speed);
		braked run{at.mode, at.speed};
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, at.speed, 60.0);
		auto const held{run.friction()};
		auto const heldPressure{run.cylinders()};
		run.loco->BrakeLevelSet(run.position(bh_RP));
		auto last{held};
		auto lastPressure{heldPressure};
		auto greatestRise{0.0};
		auto greatestPressureRise{0.0};
		auto lastTotal{held + run.dynamic_force()};
		auto greatestTotalRise{0.0};
		auto empty{0.0};
		test::HoldSpeed(run.driven, at.speed, 90.0, [&run, &last, &lastPressure, &lastTotal, &greatestRise, &greatestPressureRise, &greatestTotalRise, &empty](double const time) {
			auto const total{run.friction() + run.dynamic_force()};
			greatestRise = std::max(greatestRise, run.friction() - last);
			greatestPressureRise = std::max(greatestPressureRise, run.cylinders() - lastPressure);
			greatestTotalRise = std::max(greatestTotalRise, total - lastTotal);
			last = std::min(last, run.friction());
			lastPressure = std::min(lastPressure, run.cylinders());
			lastTotal = std::min(lastTotal, total);
			if (total > 0.0) {
				empty = time;
			}
		});
		measured += std::format("{} {:.0f} km/h: from {:.1f} kN at {:.3f} bar, greatest rise {:.2f} kN / {:.3f} bar, no force after {:.1f} s; ", name_of(at.mode), at.speed, held, heldPressure, greatestRise,
		                        greatestPressureRise, empty);
		// over the lowest value seen so far: the hunting of the valve about its pressure is under 0.02 bar
		CHECK(greatestRise < 0.5);
		CHECK(greatestPressureRise < 0.02);
		// nor does the whole braking force of the locomotive rise
		CHECK(greatestTotalRise < 0.5);
		CHECK(run.friction() == 0.0);
		CHECK(run.dynamic_force() == 0.0);
		CHECK(run.cylinders() < 0.05);
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the spring brake holds with the force of its braked weight") {
	// 46 t of braked weight against the 82 t of P, whose cylinders give 66.3 kN at rest: 37.2 kN at the rims
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const driven{test::driving(loco)};
	rig(loco);
	make_ready(driven);
	loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_RP));
	driven.run(30.0, test::heldTrack);
	REQUIRE(loco->brakes.cylinderPressure < 0.01);
	REQUIRE(loco->Fb() == 0.0);
	loco->SpringBrakeActivate(true);
	driven.run(120.0, test::heldTrack);
	REQUIRE(loco->brakes.spring.cylinder->P() < 0.01);
	MESSAGE(std::format("the spring brake: {:.2f} kN at the rims", loco->Fb() / 1000.0));
	CHECK(loco->Fb() / 1000.0 == doctest::Approx(46.0 / 82.0 * friction_force(2.55, 0.0)).epsilon(0.02));
	// enough for the locomotive on 40 per mille, and well under its service brake
	CHECK(loco->Fb() > 0.040 * 9.81 * loco->TotalMass());
	CHECK(loco->Fb() / 1000.0 < friction_force(2.55, 0.0));
	// A (S1 4-2): released, its cylinders reach the 4.8 bar of the release in up to about 30 s, and then it holds no more
	loco->SpringBrakeActivate(false);
	auto seconds{0.0};
	while (loco->brakes.spring.cylinder->P() < 4.8 && seconds < 120.0) {
		driven.run(0.1, test::heldTrack);
		seconds += 0.1;
	}
	MESSAGE(std::format("the spring brake released: 4.8 bar after {:.1f} s, {:.2f} kN at the rims", seconds, loco->Fb() / 1000.0));
	CHECK(seconds <= 30.0);
	CHECK(seconds >= 20.0);
	CHECK(loco->Fb() == doctest::Approx(0.0).epsilon(0.001));
}
