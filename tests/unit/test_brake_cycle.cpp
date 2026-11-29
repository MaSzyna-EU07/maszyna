#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "golden.h"
#include "real_vehicles.h"

#include "physics/brakes.h"

#include <array>
#include <map>

using test::definition;
using test::vehicle;

// characterisation of the brakes of every real vehicle: the brake pipe driven through a whole cycle, as the
// locomotive of a train would drive it, and the distributor valve, the cylinders and the reservoirs followed
// in golden traces (data/golden/brake cycle/). pressures in bar, the pipe runs at 5.0

namespace {

struct stage {
	char const *name;
	double pipe; // held brake pipe pressure
	double seconds;
};

// charging, the service application in steps, release, the overcharge used to speed the release up and its
// drop back, the emergency application and recharging after it
std::array<stage, 9> const cycle{{
    {"charge", 5.0, 90.0},   {"light", 4.6, 20.0},         {"medium", 4.2, 20.0},      {"full service", 3.5, 20.0},
    {"release", 5.0, 40.0},  {"overcharge", 5.4, 15.0},    {"back to 5", 5.0, 45.0},   {"emergency", 0.0, 15.0},
    {"recharge", 5.0, 90.0},
}};

// returns the pressure in the cylinders at the end of each stage, by the name of the stage
std::map<std::string, double, std::less<>> run_cycle(vehicle &Vehicle, test::trace &Trace) {
	std::map<std::string, double, std::less<>> cylinders;
	for (auto const &stage : cycle) {
		Trace.mark(stage.name);
		Vehicle.hold_brake_pipe(stage.pipe);
		Vehicle.run(stage.seconds);
		cylinders[stage.name] = Vehicle->brakes.cylinderPressure;
	}
	return cylinders;
}

} // namespace

TEST_CASE("brake cycle: every real vehicle through charge, service steps, release, overcharge and emergency") {
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::reseed_random();
		vehicle real{definition::fiz(path)};
		test::trace trace{"brake cycle/" + path, test::channels::brakes(), 100};
		real.record(trace);
		// a vehicle braked by the pipe: released once charged, braking harder by every step of the service
		// application, and by the emergency one. the release isn't checked: some vehicles don't release within
		// its 40 s, others keep a little air after the overcharge
		if (auto cylinders{run_cycle(real, trace)}; cylinders["full service"] > 0.0) {
			CHECK(cylinders["charge"] < 0.1);
			CHECK(cylinders["light"] <= cylinders["medium"]);
			CHECK(cylinders["medium"] <= cylinders["full service"] + 0.01);
			CHECK(cylinders["full service"] > 1.0);
			CHECK(cylinders["emergency"] > 0.5);
		}
		else {
			// the draisine, the road vehicle and the catenary car, which have no brake worked by the pipe
			CHECK(cylinders["emergency"] == 0.0);
		}
		trace.check();
	}
}

TEST_CASE("brake cycle: every brake delay setting of the real vehicles") {
	// G, P, R and their mixes change how fast the cylinders fill and empty; every vehicle offering more
	// than one setting goes through the service part of the cycle on each
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::reseed_random();
		vehicle probe{definition::fiz(path)};
		for (auto const delay : {bdelay_G, bdelay_P, bdelay_R, bdelay_R + bdelay_M, bdelay_G + bdelay_M}) {
			if ((probe->brakes.config.availableDelays & delay) != delay || delay == probe->brakes.delaySetting) {
				continue;
			}
			CAPTURE(delay);
			test::reseed_random();
			vehicle real{definition::fiz(path)};
			REQUIRE(real->BrakeDelaySwitch(delay));
			test::trace trace{std::format("brake delays/{} {}", path, delay), test::channels::brakes(), 100};
			real.record(trace);
			std::map<std::string, double, std::less<>> cylinders;
			for (auto const &stage : {stage{"charge", 5.0, 90.0}, stage{"full service", 3.5, 30.0}, stage{"release", 5.0, 60.0}}) {
				trace.mark(stage.name);
				real.hold_brake_pipe(stage.pipe);
				real.run(stage.seconds);
				cylinders[stage.name] = real->brakes.cylinderPressure;
			}
			// every setting brakes in half a minute and releases in a minute
			CHECK(cylinders["full service"] > 1.0);
			CHECK(cylinders["release"] < 0.3);
			trace.check();
		}
	}
}

TEST_CASE("brake cycle: the valves the game knows but none of its vehicles has, fitted to a wagon") {
	// the variants of the Westinghouse and Knorr valves, the Hik ones, the old ESt3 and the CV1 ones, with a name
	// the game doesn't know at the end. any other name with ESt in it is an Oerlikon valve (NESt3) whose name sets
	// its relays: -ED the electrodynamic brake's one, AL2 the load-weighing one, without ESt3 the rapid one
	for (auto const *name : {"W_Lu_L", "W_Lu_XR", "W_Lu_VI", "Kg", "Kp", "Kss", "Kkg", "Kkp", "Kks", "Hikp1", "Hikss", "Hikg1", "SW", "NESt3", "M483", "CV1", "CV1_L_TR",
	                         "CV1_R", "ESt4-ED", "ESt4AL2", "no such valve"}) {
		CAPTURE(name);
		test::reseed_random();
		vehicle real{definition::fiz("3wl_v2/3wl").set("Brake", "BrakeValve", name)};
		test::trace trace{std::string{"brake cycle/fitted/"} + name, test::channels::brakes(), 100};
		real.record(trace);
		run_cycle(real, trace);
		trace.check();
	}
}

TEST_CASE("brake cycle: the rapid setting at speed, the anti-slip brake and the releaser button") {
	// R gives the cylinders more air at speed (RM); the anti-slip request the game makes while the wheels slip and
	// slow down (3) and the releaser button (ub_Release) let the LSt's cylinders out, the KE's not
	struct valve {
		char const *name;
		char const *path;
		int delay;
		double service; // in the cylinders, full service over 100 km/h
		bool releases; // by the button
	};
	for (auto const &[name, path, delay, service, releases] : {valve{"KE", "z1_v2/152a", bdelay_R, 3.78, false}, valve{"KE in P", "z1_v2/152a", bdelay_P, 2.70, false},
	                                                           valve{"LSt", "4e_v1/4e", bdelay_R, 5.79, true}, valve{"LSt in P", "4e_v1/4e", bdelay_P, 3.68, true}}) {
		CAPTURE(name);
		test::reseed_random();
		vehicle real{definition::fiz(path), 160.0};
		real->DecManualBrakeLevel(ManualBrakePosNo);
		real->BrakeDelaySwitch(delay); // false when already set
		REQUIRE(real->brakes.delaySetting == delay);
		using test::channels::operator+;
		test::trace trace{std::string{"brake cycle/at speed/"} + name, test::channels::motion() + test::channels::brakes(), 100};
		real.record(trace);
		trace.mark("charge");
		real.hold_brake_pipe(5.0);
		real.run(60.0);
		trace.mark("full service");
		real.hold_brake_pipe(3.5);
		real.run(10.0);
		CHECK(real->Vel > 100.0);
		CHECK(real->brakes.cylinderPressure == doctest::Approx(service).epsilon(0.01));
		trace.mark("anti-slip");
		real->brakes.distributor->ASB(3);
		real.run(2.0);
		real->brakes.distributor->ASB(0);
		real.run(3.0);
		trace.mark("releaser button");
		real->brakes.distributor->SetUniversalFlag(TUniversalBrake::ub_Release);
		real.run(3.0);
		real->brakes.distributor->SetUniversalFlag(0);
		CHECK((real->brakes.cylinderPressure < 1.0) == releases);
		// released for good, the pipe still at full service
		real.run(40.0);
		CHECK((real->brakes.cylinderPressure < 0.1) == releases);
		trace.check();
	}
}

TEST_CASE("brake cycle: every material of the brake shoes and disks, braking a wagon from speed") {
	// the friction of the shoes (BM) against the speed and the pressing force (friction.cpp): the game's wagons
	// have P10-Bg, P10-Bgu, Cosid and the disks; FR513, FR510, P10yBg and P10yBgu none of them, nor an unknown one
	// (P10, as with no BM). Mg adds the magnetic rail brake under 3 bar in the pipe
	for (auto const *material : {"P10-Bg", "P10-Bgu", "FR513", "FR510", "Cosid", "P10yBg", "P10yBgu", "Disk1", "Disk1+Mg", "Disk2", "no such material"}) {
		CAPTURE(material);
		test::reseed_random();
		vehicle real{definition::fiz("3wl_v2/3wl").set("Brake", "BM", material), 100.0};
		real->DecManualBrakeLevel(ManualBrakePosNo);
		using test::channels::operator+;
		test::trace trace{std::string{"brake cycle/materials/"} + material, test::channels::motion() + test::channels::brakes(), 100};
		real.record(trace);
		trace.mark("charge");
		real.hold_brake_pipe(5.0);
		real.run(30.0);
		auto const speed{real->Vel};
		trace.mark("full service");
		real.hold_brake_pipe(3.5);
		real.run(20.0);
		CHECK(real->Vel < speed - 10.0);
		CHECK(real->Fb() > 0.0);
		trace.mark("emergency");
		real.hold_brake_pipe(0.0);
		real.run(60.0);
		trace.check();
	}
}
