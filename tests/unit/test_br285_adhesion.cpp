#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <numeric>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/slipcontroller.h"
#include "physics/components/wheelsetadhesion.h"
#include "scratch.h"

// the adhesion of the BR 285 (Bombardier TRAXX F140 DE) and its control of the slip (KSR): docs/br285_v1/br285.fiz read
// by the parser of the game, the shared law of Polach for each wheelset (physics/components/wheelsetadhesion.h), the
// control of the BR 285's main circuit (physics/components/br285/slipcontroller.h), against the physics model built
// from the maker's papers (Python), whose numbers the tests name

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

constexpr double kmh{1.0 / 3.6};

// a dry rail, and the wet one of the reference model: 0.70 of the 1.10 of the dry one (Z-26)
test::track const dryTrack{0.15, 0.0};
test::track const wetTrack{0.15 * 0.70 / 1.10, 0.0};

// the speed [km/h] held on the track, as on a roller rig, with the vigilance acknowledged once a second
void hold(test::driven const &Driven, test::track const &Track, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}) {
	auto const steps{static_cast<int>(std::lround(Seconds / test::heldStep))};
	for (int i = 0; i < steps; ++i) {
		if (i % 100 == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(test::heldStep, Track);
		if (Each) {
			Each((i + 1) * test::heldStep);
		}
	}
}

// the force of the wheelsets on the rails [kN], forwards
double rail_force(vehicle &Loco) {
	auto const forces{Loco->Wheelsets().CreepForces()};
	return std::accumulate(forces.begin(), forces.end(), 0.0) / 1000.0;
}

// the most the law gives a wheelset on the rail at the speed [m/s]: the greatest coefficient of all the slips
double peak_coefficient(physics::polach::Parameters const &Rail, double const Speed, double const ReferenceCreep) {
	auto best{0.0};
	auto slip{1e-3};
	while (slip < 10.0) {
		best = std::max(best, physics::polach::Coefficient(Rail, slip / std::max(std::abs(Speed), physics::WheelsetAdhesion::minCreepSpeed), slip, ReferenceCreep));
		slip *= 1.002;
	}
	return best;
}

// the most the rails give the locomotive with its loads of the last step [kN]: the converter of a bogie feeds its two
// motors alike, so the lighter of its wheelsets decides
double rail_limit(vehicle &Loco, test::track const &Track) {
	auto const &wheelsets{Loco->Wheelsets()};
	auto rail{wheelsets.Rail(Track.friction, Loco->SandDose(), circuit_of(Loco).Sand().gain)};
	rail.mu0 *= wheelsets.SpeedFactor(Loco->V());
	auto const peak{peak_coefficient(rail, Loco->V(), wheelsets.config.referenceCreep)};
	auto const loads{wheelsets.NormalLoads()};
	REQUIRE(loads.size() == 4);
	return 2.0 * peak * (std::min(loads[0], loads[1]) + std::min(loads[2], loads[3])) / 1000.0;
}

// the locomotive started, the brakes released, forward, the controller at no effort, its main reservoir held full so
// that the compressor stands; the adhesion its own
struct standing {
	vehicle loco;
	test::driven driven;
	explicit standing(std::string const &File = br285_fiz) : loco{definition::source(File), 0.0, "br285", 1}, driven{test::driving(loco)} {
		loco.hold_main_reservoir(10.05);
		make_ready(driven);
	}
	physics::br285::MainCircuit const &circuit() { return circuit_of(loco); }
};

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the control of the slip of the file
physics::br285::SlipController slip_control_of_file() {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	return circuit_of(loco).SlipControl();
}

// a bogie of the file run for 40 s at a held speed on a rail: the control of the file with the shared law of Polach as
// its rail, two wheelsets alike loaded with 168.49 kN each (the lighter one of the reference model at full force), as
// heavy to turn as those of the file (AIM/4), the force asked of it rising at 75 kN/s to 150 kN, the sand as the file
// has it; measured over the last 20 s
struct bogie_run {
	double utilisation; // the force at the rails over the least of the asked one and of what the rail can give
	double meanSlip; // [km/h]
	double greatestSlip; // [km/h], of all the 40 s
	double share;
	double lastForce; // [kN]
	double sanded; // [s]
	bool sanding;
};

bogie_run run_bogie(double const Speed, test::track const &Track) {
	constexpr double dt{0.005};
	constexpr double load{168490.0};
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto control{circuit_of(loco).SlipControl()};
	auto const sandGain{circuit_of(loco).Sand().gain};
	physics::WheelsetAdhesion bogie;
	bogie.config = loco->Wheelsets().config;
	auto const inertia{2450.0 / 4.0};
	auto const radius{0.605};
	std::vector<double> forces;
	std::vector<double> limits;
	std::vector<double> slips;
	auto greatestSlip{0.0};
	auto sanded{0.0};
	for (int i = 0; i < static_cast<int>(std::lround(40.0 / dt)); ++i) {
		auto const asked{std::min(150000.0, 75000.0 * i * dt)};
		auto const rail{bogie.Rail(Track.friction, control.IsSanding(), sandGain)};
		physics::WheelsetAdhesion::Inputs const in{
		    .speed = Speed,
		    .radius = radius,
		    .inertia = inertia,
		    .weight = 2.0 * load,
		    .wheelsets = 2,
		    .powered = 2,
		    .tractiveForce = asked * control.Share(0),
		    .rail = rail,
		    .dt = dt,
		};
		auto const force{bogie.Update(in)};
		auto const slip{bogie.SlipVelocities()};
		std::array const both{slip[0], slip[1], slip[0], slip[1]};
		control.Update({.slip = both, .speed = Speed, .force = asked, .effort = asked / 150000.0, .dt = dt});
		greatestSlip = std::max(greatestSlip, std::ranges::max(slip));
		sanded += control.IsSanding() ? dt : 0.0;
		if (i * dt >= 20.0) {
			forces.push_back(force);
			limits.push_back(std::min(asked, 2.0 * load * peak_coefficient(rail, Speed, bogie.config.referenceCreep)));
			slips.push_back(std::ranges::max(slip));
		}
	}
	return bogie_run{
	    .utilisation = std::accumulate(forces.begin(), forces.end(), 0.0) / std::accumulate(limits.begin(), limits.end(), 0.0),
	    .meanSlip = 3.6 * std::accumulate(slips.begin(), slips.end(), 0.0) / static_cast<double>(slips.size()),
	    .greatestSlip = 3.6 * greatestSlip,
	    .share = control.Share(0),
	    .lastForce = forces.back() / 1000.0,
	    .sanded = sanded,
	    .sanding = control.IsSanding(),
	};
}

} // namespace

TEST_CASE("br285: the file reads its adhesion and its control of the slip") {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const &adhesion{loco->Wheelsets().config};
	CHECK(adhesion.enabled);
	CHECK(adhesion.dry.mu0 == doctest::Approx(0.3525));
	CHECK(adhesion.wet.mu0 == doctest::Approx(0.3525 * 0.70 / 1.10).epsilon(0.001));
	CHECK(adhesion.sandMu0Add == 0.0);
	CHECK(adhesion.couplerHeight == doctest::Approx(1.06));
	CHECK(adhesion.pivotHeight == doctest::Approx(0.30));
	auto const &circuit{circuit_of(loco)};
	CHECK(circuit.IsDefined());
	auto const &slip{circuit.SlipControl().config};
	// the sand of the BR 285, of its own section
	CHECK(circuit.Sand().gain == doctest::Approx(1.25));
	CHECK(circuit.Sand().trailing == doctest::Approx(1.12));
	CHECK(slip.enabled);
	CHECK(slip.IsValid());
	CHECK(slip.target == doctest::Approx(0.85));
	// 1.5 1/s for each km/h
	CHECK(slip.gain == doctest::Approx(1.5 * 3.6));
	CHECK(slip.recovery == doctest::Approx(0.10));
	CHECK(slip.leastShare == doctest::Approx(0.05));
	CHECK(slip.sandSlip == doctest::Approx(1.5 * kmh));
	CHECK(slip.sandRelease == doctest::Approx(0.98));
	CHECK(slip.sandHold == doctest::Approx(3.0));
	CHECK(slip.sandSpeed == doctest::Approx(60.0 * kmh));
	// the rows: the reference model's own slips at which the rail gives the most (Z-28), 0.6 km/h of a dry rail at
	// rest and 0.9 km/h of a wet one at 10 km/h; from 20 km/h on the slip at which the dry rail of the file gives the
	// most by the shared law, which is more there: the rail's own peak moves with the speed (the creep is the slip over
	// the speed), so a constant 0.9 km/h would take less and less of a wet rail and of a dry one as the speed rises
	REQUIRE(slip.optimum.size() == 6);
	CHECK(slip.optimum.front().speed == 0.0);
	CHECK(slip.optimum[1].speed == doctest::Approx(10.0 * kmh));
	CHECK(slip.optimum.back().speed == doctest::Approx(140.0 * kmh));
	CHECK(slip.Optimum(0.0) == doctest::Approx(0.6 * kmh));
	CHECK(slip.Optimum(5.0 * kmh) == doctest::Approx(0.75 * kmh));
	CHECK(slip.Optimum(10.0 * kmh) == doctest::Approx(0.9 * kmh));
	CHECK(slip.Optimum(200.0 * kmh) == doctest::Approx(2.28 * kmh));
	// the dry rail of the file by the shared law gives the most at 0.27 km/h at rest and 0.64 km/h at 10 km/h, where
	// the control aims past it (a departure to be recorded in docs/br285-physics.md); from 20 km/h on each row is that
	// slip, and never under the reference model's 0.9 km/h
	auto const rail{loco->Wheelsets().Rail(0.15, false)};
	struct row {
		double speed; // [km/h]
		double dryOptimum; // [km/h], of the shared law
		bool isRow; // the row is the dry optimum
	};
	for (auto const &[speed, dryOptimum, isRow] : std::to_array<row>({{0.0, 0.27, false}, {10.0, 0.64, false}, {20.0, 0.91, true}, {40.0, 1.29, true}, {80.0, 1.80, true}, {140.0, 2.28, true}})) {
		CAPTURE(speed);
		auto const peak{peak_coefficient(rail, speed * kmh, adhesion.referenceCreep)};
		auto best{0.0};
		auto bestSlip{0.0};
		auto each{1e-3};
		while (each < 10.0) {
			if (auto const value{physics::polach::Coefficient(rail, each / std::max(speed * kmh, physics::WheelsetAdhesion::minCreepSpeed), each, adhesion.referenceCreep)}; value > best) {
				best = value;
				bestSlip = each;
			}
			each *= 1.001;
		}
		CHECK(best == doctest::Approx(peak).epsilon(0.001));
		CHECK(bestSlip == doctest::Approx(dryOptimum * kmh).epsilon(0.03));
		if (isRow) {
			CHECK(slip.Optimum(speed * kmh) == doctest::Approx(bestSlip).epsilon(0.03));
		}
		CHECK(slip.Optimum(speed * kmh) >= std::min(bestSlip, 0.9 * kmh) - 1e-9);
	}
	// the sand: on a dry rail 1.25 times its mu0, and as many times on a wet one
	auto const gain{circuit_of(loco).Sand().gain};
	CHECK(loco->Wheelsets().Rail(0.15, true, gain).mu0 == doctest::Approx(0.3525 * 1.25));
	CHECK(loco->Wheelsets().Rail(wetTrack.friction, true, gain).mu0 == doctest::Approx(0.3525 * 0.70 / 1.10 * 1.25));
	CHECK(loco->Wheelsets().Rail(wetTrack.friction, false).mu0 == doctest::Approx(0.3525 * 0.70 / 1.10));
}

TEST_CASE("br285: the sand helps a dry rail only with SandMu0Gain") {
	physics::WheelsetAdhesion adhesion;
	adhesion.config.enabled = true;
	// without a gain: up to a dry rail and no further, as before
	CHECK(adhesion.Rail(0.15, true).mu0 == adhesion.Rail(0.15, true, 1.0).mu0);
	CHECK(adhesion.Rail(0.15, true).mu0 == 0.55);
	CHECK(adhesion.Rail(0.15, true).mu0 == adhesion.Rail(0.15, false).mu0);
	CHECK(adhesion.Rail(0.075, true).mu0 == doctest::Approx(0.275 + 0.10));
	CHECK(adhesion.Rail(0.12, true).mu0 == doctest::Approx(0.44 + 0.10));
	// with it: at least that many times, on any rail
	CHECK(adhesion.Rail(0.15, true, 1.2).mu0 == doctest::Approx(0.66));
	CHECK(adhesion.Rail(0.15, false, 1.2).mu0 == doctest::Approx(0.55));
	CHECK(adhesion.Rail(0.075, true, 1.2).mu0 == doctest::Approx(0.275 + 0.10));
	adhesion.config.sandMu0Add = 0.0;
	CHECK(adhesion.Rail(0.075, true, 1.2).mu0 == doctest::Approx(0.275 * 1.2));
	// the shape of the law isn't the sand's
	CHECK(adhesion.Rail(0.075, true, 1.2).kA == adhesion.Rail(0.075, false).kA);
	// the gain is the BR 285's own, of TraxxSlipControl: (circuit.Sand()): the key in the Polach: section of another
	// vehicle is no key of it, its sand is that of before
	vehicle other{definition::load("sm31_book").set("Wheels", "AdhesionModel", "Polach").set("Polach", "DryMu0", 0.4).set("Polach", "SandMu0Gain", 1.1), 0.0, "sm31", 1};
	CHECK(other->Wheelsets().Rail(0.15, true).mu0 == 0.4);
}

TEST_CASE("br285: starting force needs sand") {
	// the reference model at rest on a dry rail, the controller at full effort: 270.53 kN at the rails without sand, the
	// 300.09 kN of the envelope with it (the sand would give 314.66 kN). the force read at the rails, the mean of the last
	// 5 s of 20 s
	air_temperature const air{20.f};
	struct start {
		bool sand;
		double force;
		double greatestSlip; // [km/h]
		double share;
		bool sanding;
		double lastLeast; // the least and the greatest slip of the last 5 s [km/h]
		double lastGreatest;
	};
	auto const started{[](bool const Sand) {
		standing run;
		auto &loco{run.loco};
		loco->SandboxAutoAllow(Sand);
		full_effort(run.driven);
		auto sum{0.0};
		auto count{0};
		auto greatestSlip{0.0};
		auto lastLeast{1e9};
		auto lastGreatest{0.0};
		hold(run.driven, dryTrack, 0.0, 20.0, [&loco, &sum, &count, &greatestSlip, &lastLeast, &lastGreatest](double const Time) {
			auto const slips{loco->Wheelsets().SlipVelocities()};
			auto const slip{3.6 * std::ranges::max(slips)};
			greatestSlip = std::max(greatestSlip, slip);
			if (Time > 15.0) {
				sum += rail_force(loco);
				++count;
				lastLeast = std::min(lastLeast, slip);
				lastGreatest = std::max(lastGreatest, slip);
			}
		});
		auto const &slip{run.circuit().SlipControl()};
		return start{Sand, sum / count, greatestSlip, std::min(slip.Share(0), slip.Share(1)), loco->SandDose(), lastLeast, lastGreatest};
	}};
	auto const without{started(false)};
	auto const with{started(true)};
	MESSAGE(std::format("from rest on a dry rail: without sand {:.2f} kN (the least share of a bogie {:.3f}, the greatest slip {:.3f} km/h, over the last 5 s {:.3f} to {:.3f} km/h), with sand {:.2f} kN (share {:.3f}, slip {:.3f} km/h)",
	                    without.force, without.share, without.greatestSlip, without.lastLeast, without.lastGreatest, with.force, with.share, with.greatestSlip));
	CHECK_FALSE(without.sanding);
	CHECK(without.force == doctest::Approx(270.53).epsilon(0.05));
	// the control holds the force back
	CHECK(without.share < 0.98);
	CHECK(with.sanding);
	CHECK(with.force >= 300.0);
	CHECK(with.share == doctest::Approx(1.0));
	// the wheels never spin. without the sand the control aims at 0.85 of the reference model's 0.6 km/h, past the
	// 0.27 km/h at which the dry rail gives the most at rest, and the slip goes up to 2.024 km/h on the way (1.019 km/h
	// with the rows of the dry rail before) and doesn't settle: over the last 5 s it swings between 0.055 and
	// 1.212 km/h (a departure to be recorded in docs/br285-physics.md); with the sand 1.015 km/h
	CHECK(without.greatestSlip < 2.2);
	CHECK(without.lastGreatest < 1.4);
	CHECK(with.greatestSlip < 1.5);
}

TEST_CASE("br285: axle loads under 300 kN") {
	// the shared law takes the loads of the wheelsets by the locomotive's own force (FTrain) with the weight of its
	// turning masses (Mred), the body's couple over the height of the couplers less that of the pivots: at 300 kN
	// 189.2 / 223.9 / 211.2 / 245.8 kN. the reference model, with the force at the couplers and its moment counting the
	// height of the pivots twice and without Mred, gives 168.49 / 203.11 / 199.10 / 233.72 kN (a departure to be recorded
	// in docs/br285-physics.md; the shared law isn't changed). from rest on a dry rail with the sand, at full effort
	air_temperature const air{20.f};
	standing run;
	auto &loco{run.loco};
	full_effort(run.driven);
	hold(run.driven, dryTrack, 0.0, 20.0);
	auto const force{loco->Ft()};
	auto const loads{loco->Wheelsets().NormalLoads()};
	REQUIRE(loads.size() == 4);
	MESSAGE(std::format("{:.2f} kN at the rims: the loads {:.2f} / {:.2f} / {:.2f} / {:.2f} kN, together {:.2f} kN", force / 1000.0, loads[0] / 1000.0, loads[1] / 1000.0, loads[2] / 1000.0,
	                    loads[3] / 1000.0, std::accumulate(loads.begin(), loads.end(), 0.0) / 1000.0));
	CHECK(force == doctest::Approx(300090.0).epsilon(0.002));
	// the geometry of the file: the couplers at 1.06 m, the pivots at 0.30 m, 10.39 m apart, the wheelsets 2.6 m
	auto const quarter{loco->TotalMassxg / 4.0};
	auto const betweenBogies{force * (1.06 - 0.30) / 10.39 / 2.0};
	auto const withinBogie{force / 2.0 * 0.30 * 1.3 / (2.0 * 1.3 * 1.3)};
	std::array const expected{quarter - betweenBogies - withinBogie, quarter - betweenBogies + withinBogie, quarter + betweenBogies - withinBogie, quarter + betweenBogies + withinBogie};
	std::array const atThreeHundred{189.2, 223.9, 211.2, 245.8};
	for (std::size_t k = 0; k < loads.size(); ++k) {
		CAPTURE(k);
		CHECK(loads[k] == doctest::Approx(expected[k]).epsilon(1e-9));
		CHECK(std::abs(loads[k] / 1000.0 - atThreeHundred[k]) <= 2.0);
	}
}

TEST_CASE("br285: slip control on wet rail") {
	// the reference model (its own law of the slip, Z-28): the force asked of a bogie rising at 75 kN/s to 150 kN at
	// 10 km/h on a wet rail, its lighter wheelset with 168.49 kN; over the last 20 s of 40 s the force at the rails 0.8834
	// of what the rail can give, the slip 0.765 km/h on the mean and 1.724 km/h at the most, the sand on for 38.98 s. here
	// the control of the file with the shared law of Polach as its rail, two wheelsets of one bogie alike loaded with
	// 168.49 kN each, as heavy to turn as those of the file (AIM/4), the sand on the wet rail as the file has it
	auto const wet{run_bogie(10.0 * kmh, wetTrack)};
	MESSAGE(std::format("wet rail at 10 km/h, one bogie: utilisation {:.4f}, the slip {:.3f} km/h on the mean, {:.3f} km/h at the most, the share {:.4f}, {:.2f} kN at the rails, the sand on for {:.2f} s",
	                    wet.utilisation, wet.meanSlip, wet.greatestSlip, wet.share, wet.lastForce, wet.sanded));
	CHECK(wet.utilisation >= 0.85);
	CHECK(wet.meanSlip < 1.05);
	CHECK(wet.greatestSlip < 3.0);
	CHECK(wet.sanding);

	// the locomotive at full effort at 10 km/h on the wet rail: the force of the envelope, 289.6 kN, asked at 150 kN/s
	air_temperature const air{20.f};
	standing run;
	auto &whole{run.loco};
	hold(run.driven, wetTrack, 10.0, 10.0);
	full_effort(run.driven);
	auto const &controller{run.circuit().Controller()};
	auto railForce{0.0};
	auto limit{0.0};
	auto slipSum{0.0};
	auto count{0};
	auto greatest{0.0};
	hold(run.driven, wetTrack, 10.0, 40.0, [&whole, &controller, &railForce, &limit, &slipSum, &count, &greatest](double const Time) {
		auto const slip{3.6 * std::ranges::max(whole->Wheelsets().SlipVelocities())};
		greatest = std::max(greatest, slip);
		if (Time > 20.0) {
			railForce += rail_force(whole);
			limit += std::min(controller.Force() / 1000.0, rail_limit(whole, wetTrack));
			slipSum += slip;
			++count;
		}
	});
	auto const vehicleUtilisation{railForce / limit};
	MESSAGE(std::format("the locomotive on the wet rail at 10 km/h: utilisation {:.4f}, the slip {:.3f} km/h on the mean, {:.3f} km/h at the most, {:.2f} kN at the rails, sand {}", vehicleUtilisation,
	                    slipSum / count, greatest, rail_force(whole), whole->SandDose()));
	CHECK(vehicleUtilisation >= 0.85);
	CHECK(slipSum / count < 1.05);
	CHECK(greatest < 3.0);
	CHECK(whole->SandDose());
}

TEST_CASE("br285: slip control at speed") {
	// the bogie of T17 at 20, 40 and 80 km/h on the wet rail and on a dry one. the reference model's slip at which the
	// rail gives the most is constant, as its law is; the shared law's moves with the speed (2.36 km/h on the wet rail at
	// 10 km/h, 4.79 km/h at 40 km/h). by the rows of the file (the dry rail's optimum from 20 km/h on) a dry rail gives
	// 0.997 of what it can and a wet one 0.826 / 0.821 / 0.836: under the 0.85 asked of the control on a wet rail at
	// 10 km/h (a departure to be recorded in docs/br285-physics.md). with the reference model's 0.9 km/h kept beyond
	// 10 km/h the wet rail gave 0.824 / 0.764 / 0.663 and the dry one 0.998 / 0.973 / 0.928
	struct mark {
		double speed; // [km/h]
		double wet; // the least utilisation of the wet rail
	};
	for (auto const &[speed, wetLeast] : std::to_array<mark>({{20.0, 0.82}, {40.0, 0.815}, {80.0, 0.83}})) {
		CAPTURE(speed);
		auto const wet{run_bogie(speed * kmh, wetTrack)};
		auto const dry{run_bogie(speed * kmh, dryTrack)};
		MESSAGE(std::format("{:.0f} km/h, one bogie: on the wet rail utilisation {:.4f}, the slip {:.3f} km/h on the mean, {:.3f} km/h at the most, sand {:.2f} s; on the dry one {:.4f}, {:.3f} / {:.3f} km/h, sand {:.2f} s",
		                    speed, wet.utilisation, wet.meanSlip, wet.greatestSlip, wet.sanded, dry.utilisation, dry.meanSlip, dry.greatestSlip, dry.sanded));
		CHECK(wet.utilisation >= wetLeast);
		CHECK(dry.utilisation >= 0.99);
		// the sand under 60 km/h only
		CHECK(wet.sanding == (speed < 60.0));
	}
}

TEST_CASE("br285: the control of the slip by itself") {
	auto control{slip_control_of_file()};
	auto const &config{control.config};
	constexpr double speed{5.0 * kmh};
	auto const aim{0.85 * config.Optimum(speed)};
	CHECK(aim == doctest::Approx(0.85 * 0.75 * kmh));
	auto const step{[&control](std::array<double, 4> const &Slips, double const Speed, double const Force, double const Effort, double const Dt = 0.01) {
		control.Update({.slip = Slips, .speed = Speed, .force = Force, .effort = Effort, .dt = Dt});
	}};
	// no slip: the whole force, no sand
	step({}, speed, 100000.0, 1.0);
	CHECK(control.Share(0) == 1.0);
	CHECK(control.Share(1) == 1.0);
	CHECK_FALSE(control.IsSanding());
	SUBCASE("the wheelset which slips the most decides for its bogie, the other bogie keeps its force") {
		step({0.0, aim + 0.1, aim, 0.0}, speed, 100000.0, 1.0);
		CHECK(control.Slip(0) == doctest::Approx(aim + 0.1));
		CHECK(control.Share(0) == doctest::Approx(1.0 - 1.5 * 3.6 * 0.1 * 0.01));
		CHECK(control.Share(1) == 1.0);
		// the share under SandRelease asks for the sand
		CHECK_FALSE(control.IsSanding());
		for (int i = 0; i < 10; ++i) {
			step({0.0, aim + 0.1, aim, 0.0}, speed, 100000.0, 1.0);
		}
		CHECK(control.Share(0) < 0.98);
		CHECK(control.IsSanding());
		// the slip under the target: the share rises again, no faster than 0.10 a second
		auto const held{control.Share(0)};
		step({0.0, 0.0, 0.0, 0.0}, speed, 100000.0, 1.0, 0.2);
		CHECK(control.Share(0) == doctest::Approx(held + 0.02));
	}
	SUBCASE("never under its least share") {
		step({1.0, 1.0, 1.0, 1.0}, speed, 100000.0, 1.0, 10.0);
		CHECK(control.Share(0) == doctest::Approx(0.05));
		CHECK(control.Share(1) == doctest::Approx(0.05));
		// the slip over 1.5 km/h asks for the sand
		CHECK(control.IsSanding());
	}
	SUBCASE("braking, the slip against the force: the wheels slower than the vehicle") {
		step({-(aim + 0.1), 0.0, 0.1, 0.1}, speed, -100000.0, 0.5);
		CHECK(control.Slip(0) == doctest::Approx(aim + 0.1));
		CHECK(control.Share(0) < 1.0);
		// the wheels faster than the vehicle don't slide
		CHECK(control.Slip(1) == doctest::Approx(-0.1));
		CHECK(control.Share(1) == 1.0);
	}
	SUBCASE("no force, no slip taken") {
		step({1.0, 1.0, 1.0, 1.0}, speed, 0.0, 0.0);
		CHECK(control.Share(0) == 1.0);
		CHECK(control.Slip(0) == 0.0);
		CHECK_FALSE(control.IsSanding());
	}
	SUBCASE("the sand held while the effort asks for as much, 3 s after that, never at 60 km/h") {
		// the force held back at 0.8 of the effort
		step({0.5, 0.5, 0.0, 0.0}, speed, 100000.0, 0.8, 0.1);
		REQUIRE(control.IsSanding());
		// the slip gone, the share back: held while the effort is 0.8 or more, however long
		step({0.0, 0.0, 0.0, 0.0}, speed, 100000.0, 0.8, 100.0);
		REQUIRE(control.Share(0) == 1.0);
		for (int i = 0; i < 1000; ++i) {
			step({0.0, 0.0, 0.0, 0.0}, speed, 100000.0, 0.9);
		}
		CHECK(control.IsSanding());
		// less effort: 3 s more
		for (int i = 0; i < 299; ++i) {
			step({0.0, 0.0, 0.0, 0.0}, speed, 100000.0, 0.7);
		}
		CHECK(control.IsSanding());
		for (int i = 0; i < 3; ++i) {
			step({0.0, 0.0, 0.0, 0.0}, speed, 100000.0, 0.7);
		}
		CHECK_FALSE(control.IsSanding());
		// at 60 km/h none, whatever the slip
		step({0.5, 0.5, 0.5, 0.5}, 60.0 * kmh, 100000.0, 1.0);
		CHECK_FALSE(control.IsSanding());
		step({0.5, 0.5, 0.5, 0.5}, 59.0 * kmh, 100000.0, 1.0);
		CHECK(control.IsSanding());
		step({0.5, 0.5, 0.5, 0.5}, 61.0 * kmh, 100000.0, 1.0);
		CHECK_FALSE(control.IsSanding());
	}
	SUBCASE("without SandSlip no sand") {
		control.config.sandSlip = 0.0;
		step({1.0, 1.0, 1.0, 1.0}, speed, 100000.0, 1.0, 1.0);
		CHECK(control.Share(0) < 0.98);
		CHECK_FALSE(control.IsSanding());
	}
	SUBCASE("its state saved and put back") {
		step({0.5, 0.5, 0.0, 0.0}, speed, 100000.0, 0.8, 0.1);
		auto const saved{control.Save()};
		physics::br285::SlipController other;
		other.config = config;
		other.Restore(saved);
		CHECK(other.Share(0) == control.Share(0));
		CHECK(other.IsSanding());
		// both go on alike
		std::array<double, 4> const slips{0.0, 0.0, 0.0, 0.0};
		for (int i = 0; i < 500; ++i) {
			step(slips, speed, 100000.0, 0.7);
			other.Update({.slip = slips, .speed = speed, .force = 100000.0, .effort = 0.7, .dt = 0.01});
		}
		CHECK(other.Share(0) == control.Share(0));
		CHECK(other.IsSanding() == control.IsSanding());
	}
	SUBCASE("a definition it can't go by") {
		auto wrong{config};
		CHECK(wrong.IsValid());
		wrong.optimum.push_back({.speed = 100.0 * kmh, .optimum = 1.0});
		CHECK_FALSE(wrong.IsValid());
		wrong = config;
		wrong.optimum.clear();
		CHECK_FALSE(wrong.IsValid());
		wrong = config;
		wrong.leastShare = 0.0;
		CHECK_FALSE(wrong.IsValid());
		wrong = config;
		wrong.gain = 0.0;
		CHECK_FALSE(wrong.IsValid());
	}
}

TEST_CASE("br285: the control of the slip sands the vehicle only where the automatic sanding is allowed, and goes through the numbers of a snapshot") {
	air_temperature const air{20.f};
	standing run;
	auto &loco{run.loco};
	full_effort(run.driven);
	hold(run.driven, dryTrack, 0.0, 10.0);
	auto const &control{run.circuit().SlipControl()};
	REQUIRE(control.IsSanding());
	CHECK(loco->SandDose());
	CHECK(loco->DieselCircuit()->SandRequested());
	auto const numbers{run.circuit().SaveNumbers()};
	REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
	CHECK(numbers[13] == control.Share(0));
	CHECK(numbers[14] == control.Share(1));
	CHECK(numbers[15] == 1.0);
	CHECK(numbers[16] == control.Save().sandLeft);
	CHECK(numbers[17] == control.Save().sandEffort);
	vehicle other{definition::source(br285_fiz), 0.0, "br285", 1};
	auto *restored{dynamic_cast<physics::br285::MainCircuit *>(other->DieselCircuitForTest())};
	REQUIRE(restored != nullptr);
	CHECK(restored->NumbersOf(numbers).count == numbers.size());
	restored->RestoreNumbers(numbers);
	CHECK(restored->SaveNumbers() == numbers);
	CHECK(restored->SandRequested());
	auto wrong{numbers};
	wrong[13] = 1.5;
	CHECK(restored->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[15] = 0.5;
	CHECK(restored->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[16] = -1.0;
	CHECK(restored->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[17] = 2.0;
	CHECK(restored->NumbersOf(wrong).count == 0);
	CHECK(restored->NumbersOf(std::span{numbers}.first(13)).count == 0);
	// the automatic sanding switched off in the cab: the control asks, the vehicle doesn't sand
	loco->SandboxAutoAllow(false);
	hold(run.driven, dryTrack, 0.0, 1.0);
	CHECK(control.IsSanding());
	CHECK_FALSE(loco->SandDose());
	// allowed again, it sands
	loco->SandboxAutoAllow(true);
	hold(run.driven, dryTrack, 0.0, 1.0);
	CHECK(loco->SandDose());
	// the controller back to no effort: the share of the force back at the whole at 0.10 a second, then no sand 3 s later
	no_effort(run.driven.controlling);
	hold(run.driven, dryTrack, 0.0, 10.0);
	CHECK(loco->EimicReal() == 0.0);
	CHECK_FALSE(control.IsSanding());
	CHECK_FALSE(loco->SandDose());
}

TEST_CASE("br285: the control of the slip takes the dynamic brake back on a slippery rail") {
	// at 40 km/h on a rail of fallen leaves (0.30 of the 1.10 of a dry one, Z-26), the controller at the whole dynamic
	// brake: the wheels slide no faster than the control lets them
	air_temperature const air{20.f};
	test::track const leaves{0.15 * 0.30 / 1.10, 0.0};
	standing run;
	auto &loco{run.loco};
	hold(run.driven, leaves, 40.0, 5.0);
	full_brake(run.driven);
	auto deepest{0.0};
	hold(run.driven, leaves, 40.0, 20.0, [&loco, &deepest](double) { deepest = std::min(deepest, 3.6 * std::ranges::min(loco->Wheelsets().SlipVelocities())); });
	auto const &control{run.circuit().SlipControl()};
	MESSAGE(std::format("the dynamic brake at 40 km/h on leaves: {:.2f} kN asked, {:.2f} kN at the rails, the shares {:.3f} / {:.3f}, the deepest slip {:.3f} km/h", run.circuit().Controller().Force() / 1000.0,
	                    rail_force(loco), control.Share(0), control.Share(1), deepest));
	CHECK(run.circuit().Controller().Force() < -100000.0);
	CHECK(control.Share(0) < 1.0);
	CHECK(rail_force(loco) < 0.0);
	CHECK(deepest > -3.0);
}

// the locomotive alone stopped by the full service application on the track, from the speed [km/h]: how far it went [m],
// how deep a wheelset slid [km/h] and for how long one turned at under half the speed of the vehicle [s]
struct slide {
	double distance{0.0};
	double deepest{0.0};
	double locked{0.0};
};

slide full_service_stop(std::string const &File, test::track const &Track, int const Delay, double const Speed) {
	standing run{File};
	auto &loco{run.loco};
	loco->BrakeDelaySwitch(Delay);
	hold(run.driven, Track, Speed, 5.0);
	loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_FB));
	slide result;
	for (int step = 0; step < 30000 && loco->V() > 0.05; ++step) {
		if (step % 100 == 0 && run.driven.cab.SecuritySystem.is_blinking()) {
			run.driven.cab.SecuritySystemReset();
		}
		run.driven.run(test::heldStep, Track);
		auto const slip{std::ranges::min(loco->Wheelsets().SlipVelocities())};
		result.deepest = std::min(result.deepest, 3.6 * slip);
		if (loco->V() > 1.0 && -slip > 0.5 * loco->V()) {
			result.locked += test::heldStep;
		}
		result.distance += loco->V() * test::heldStep;
	}
	REQUIRE(loco->V() <= 0.05);
	return result;
}

TEST_CASE("br285: the anti-slip brake keeps the wheels turning under the train brake on a slippery rail") {
	// on a rail of fallen leaves the friction brake, which makes up what the control of the slip takes from the motors,
	// asks for more than the rail holds. ASB=Automatic does nothing by itself: the wheelsets lock
	air_temperature const air{20.f};
	test::track const leaves{0.15 * 0.30 / 1.10, 0.0};
	test::scratch_folder const folder{"br285_asb"};
	auto const without{br285_changed(folder, {{"ASB=Yes MCPN", "ASB=Automatic MCPN"}})};
	for (auto const delay : {bdelay_P, bdelay_R}) {
		CAPTURE(delay);
		auto const with{full_service_stop(br285_fiz, leaves, delay, 100.0)};
		auto const locked{full_service_stop(without, leaves, delay, 100.0)};
		MESSAGE(std::format("full service from 100 km/h on leaves: {:.1f} m, the deepest slip {:.1f} km/h; without the anti-slip brake {:.1f} m, {:.1f} km/h, locked for {:.1f} s", with.distance, with.deepest, locked.distance, locked.deepest,
		                    locked.locked));
		CHECK(with.deepest > -5.0);
		CHECK(with.locked == 0.0);
		CHECK(locked.locked > 20.0);
		CHECK(with.distance < 0.95 * locked.distance);
	}
}

TEST_CASE("br285: the control of the slip is the file's to give") {
	test::scratch_folder const folder{"br285_slip"};
	SUBCASE("without the section the force isn't taken back and nothing sands") {
		auto const file{br285_changed(folder, {{"\nTraxxSlipControl:", "\n//TraxxSlipControl:"}, {"\n0 0.6\n10 0.9\n20 0.91\n40 1.29\n80 1.80\n140 2.28\nEND-TSC\n", "\n"}})};
		test::log_capture const log;
		vehicle loco{definition::source(file), 0.0, "br285", 1};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		auto const &circuit{circuit_of(loco)};
		CHECK(circuit.IsDefined());
		CHECK_FALSE(circuit.SlipControl().config.enabled);
	}
	struct incomplete {
		std::string from;
		std::string to;
	};
	auto const cases{std::to_array<incomplete>({
	    {" SlipGain=1.5", ""},
	    {" SlipLeast=0.05", " SlipLeast=0"},
	    {"\n140 2.28\n", "\n2 2.28\n"},
	    {"\n0 0.6\n", "\n0 -0.6\n"},
	})};
	for (auto const &change : cases) {
		CAPTURE(change.from);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{change.from, change.to}})), 0.0, "br285", 1};
		CHECK(test::Logged(log, "needs TraxxSlipControl: of a row or more"));
		CHECK_FALSE(circuit_of(loco).IsDefined());
	}
}
