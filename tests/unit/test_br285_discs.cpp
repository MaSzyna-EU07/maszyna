#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/brakes.h"
#include "physics/components/br285/discheat.h"
#include "physics/components/br285/maincircuit.h"
#include "scratch.h"

// the heat of the brake discs of the BR 285 (Bombardier TRAXX F140 DE): docs/br285_v1/br285.fiz read by the parser of
// the game, against the physics model built from the maker's papers (Python, its thermal part), whose numbers the tests
// name

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the heat of the discs of the file by itself
physics::br285::DiscHeat discs_of_file() {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto discs{circuit_of(loco).DiscsHeat()};
	REQUIRE(discs.config.IsValid());
	return discs;
}

// the locomotive on a rig with its distributor valve set, the brake let go, the line breaker open: the friction brake
// alone
struct braking {
	vehicle loco;
	test::driven driven;
	explicit braking(std::string const &File = br285_fiz) : loco{definition::source(File), 0.0, "br285", 1}, driven{test::driving(loco)} {
		rig(loco);
		make_ready(driven);
		loco->BrakeDelaySwitch(bdelay_R);
		REQUIRE(loco->brakes.delaySetting == bdelay_R);
		loco->MainSwitch(false);
	}
	double position(int const Of) { return loco->brakes.driverValve->GetPos(Of); }
	physics::br285::MainCircuit &circuit() {
		auto *const main{dynamic_cast<physics::br285::MainCircuit *>(loco->DieselCircuitForTest())};
		if (main == nullptr) {
			throw std::logic_error("the BR 285 has no main circuit of its own");
		}
		return *main;
	}
	// the handle of the train brake to running, held at the speed until the cylinders are empty
	void release(double const Speed) {
		loco->BrakeLevelSet(position(bh_RP));
		for (int second = 0; second < 300 && (second < 2 || loco->brakes.cylinderPressure > 0.005); ++second) {
			test::HoldSpeed(driven, Speed, 1.0);
		}
		REQUIRE(loco->brakes.cylinderPressure <= 0.005);
	}
};

} // namespace

TEST_CASE("br285: the brake discs of the file") {
	auto const discs{discs_of_file()};
	// the rings of 1040 by 660 by 25 mm of cast iron: the reference model's face and mass
	CHECK(discs.config.FaceArea() == doctest::Approx(0.5074).epsilon(0.0002));
	CHECK(discs.config.RingMass() == doctest::Approx(92.59).epsilon(0.0002));
	// the layer of 3 mm of the 16 rings, the rest the core
	CHECK(discs.config.LayerMass() == doctest::Approx(0.5074 * 0.003 * 7300.0 * 16.0).epsilon(0.0002));
	CHECK(discs.config.LayerMass() + discs.config.CoreMass() == doctest::Approx(16.0 * 92.59).epsilon(0.0002));
	// 37.2 W/(m K) over the 3 mm of the layer and a quarter of the ring, 6.25 mm
	CHECK(discs.config.Conductance() == doctest::Approx(37.2 * 0.5074 * 16.0 / 0.00925).epsilon(0.0002));
	CHECK(discs.config.heatShare == 0.93);
}

TEST_CASE("br285: the brake discs keep the heat of the braking they take") {
	// without the air the rings keep what they take: HeatShare of the power of the brake
	auto discs{discs_of_file()};
	discs.config.convection = 0.0;
	discs.config.convectionSpeed = 0.0;
	discs.config.emissivity = 0.0;
	for (int step = 0; step < 1000; ++step) {
		discs.Update({.power = 1.0e6, .speed = 20.0, .ambient = 20.0, .dt = 0.01});
	}
	auto const kept{discs.config.specificHeat * (discs.config.LayerMass() * (discs.SurfaceTemperature() - 20.0) + discs.config.CoreMass() * (discs.CoreTemperature() - 20.0))};
	CHECK(kept == doctest::Approx(0.93 * 1.0e6 * 10.0).epsilon(1.0e-9));
	// the faces hotter than the core, which they pass the heat to
	CHECK(discs.SurfaceTemperature() > discs.CoreTemperature());
	CHECK(discs.CoreTemperature() > 20.0);
	// a step longer than the layer can take is cut into shorter ones: the same heat
	auto once{discs_of_file()};
	once.config = discs.config;
	once.Update({.power = 1.0e6, .speed = 20.0, .ambient = 20.0, .dt = 10.0});
	CHECK(std::isfinite(once.SurfaceTemperature()));
	CHECK(once.SurfaceTemperature() == doctest::Approx(discs.SurfaceTemperature()).epsilon(0.02));
	CHECK(once.CoreTemperature() == doctest::Approx(discs.CoreTemperature()).epsilon(0.02));
	// a step that would take five times the most steps there are is taken in those: longer than is exact, all its heat
	// kept still
	auto lengthy{discs_of_file()};
	lengthy.config = discs.config;
	auto const longest{0.1 * lengthy.config.LayerMass() * lengthy.config.specificHeat / lengthy.config.Conductance()};
	auto const whole{5000.0 * longest};
	lengthy.Update({.power = 1.0e3, .speed = 20.0, .ambient = 20.0, .dt = whole});
	REQUIRE(std::isfinite(lengthy.SurfaceTemperature()));
	REQUIRE(std::isfinite(lengthy.CoreTemperature()));
	auto const keptLengthy{lengthy.config.specificHeat * (lengthy.config.LayerMass() * (lengthy.SurfaceTemperature() - 20.0) + lengthy.config.CoreMass() * (lengthy.CoreTemperature() - 20.0))};
	CHECK(keptLengthy == doctest::Approx(0.93 * 1.0e3 * whole).epsilon(1.0e-9));
	CHECK(lengthy.SurfaceTemperature() > lengthy.CoreTemperature());
}

TEST_CASE("br285: the brake discs give the air their heat faster with the speed") {
	// the faces at 100 deg C over the core alike, a short step: what they lose is that of the air going past them,
	// 10 + 3.5 * v ^ 0.8 W/(m2 K) with v in km/h, and of their glow, from both faces of the 16 rings
	auto const lost{[](double const Speed) {
		auto discs{discs_of_file()};
		discs.SetTemperatureForTest(120.0, 120.0);
		discs.Update({.power = 0.0, .speed = Speed / 3.6, .ambient = 20.0, .dt = 0.001});
		return (120.0 - discs.SurfaceTemperature()) * discs.config.LayerMass() * discs.config.specificHeat / 0.001;
	}};
	auto const faces{2.0 * 0.5074 * 16.0};
	auto const glow{0.6 * 5.670374419e-8 * faces * (std::pow(393.15, 4) - std::pow(293.15, 4))};
	CHECK(lost(0.0) == doctest::Approx(10.0 * faces * 100.0 + glow).epsilon(0.001));
	CHECK(lost(100.0) == doctest::Approx((10.0 + 3.5 * std::pow(100.0, 0.8)) * faces * 100.0 + glow).epsilon(0.001));
}

TEST_CASE("br285: hot brake discs keep less of their friction") {
	auto discs{discs_of_file()};
	struct point {
		double surface; // [deg C]
		double share;
	};
	for (auto const &at : std::to_array<point>({{20.0, 1.0}, {300.0, 1.0}, {375.0, 0.925}, {450.0, 0.85}, {600.0, 0.85}})) {
		CAPTURE(at.surface);
		discs.SetTemperatureForTest(at.surface, 100.0);
		CHECK(discs.FrictionShare() == doctest::Approx(at.share).epsilon(1.0e-12));
	}
	SUBCASE("the vehicle's friction brake") {
		// standing with the cylinders full: the force of the brake with the faces at 600 deg C is 0.85 of that cold
		air_temperature const air{20.f};
		braking run;
		run.loco->BrakeLevelSet(run.position(bh_EB));
		run.driven.run(20.0, test::heldTrack);
		auto const cold{run.loco->Fb()};
		REQUIRE(cold > 50.0e3);
		run.circuit().SetDiscTemperatureForTest(600.0, 600.0);
		run.driven.run(test::heldStep, test::heldTrack);
		CHECK(run.circuit().BrakeHeatFactor() == 0.85);
		CHECK(run.loco->Fb() == doctest::Approx(0.85 * cold).epsilon(1.0e-6));
	}
}

TEST_CASE("br285: disc temperature after two stops from 140 km/h") {
	// T23: in R, the friction brake alone (the line breaker open), two emergency stops from 140 km/h with 60 s standing
	// between them, in air of 20 deg C. the core stays under 400 deg C. the reference model gives 107.0 deg C of the
	// core with its code's heat share of 0.742; with the 0.93 of the papers, which the file has, 61.3 MJ a stop, the
	// faces 83.29 / 134.74 deg C and the core 76.57 / 128.95 deg C at the end of the stops, the faces 154.0 deg C at the
	// most. the reference model starts each stop with the cylinders empty: so does the locomotive, which stands 60 s
	// with the handle at running and its vigilance acknowledged (unacknowledged, it brakes again and the cylinders stay
	// full). measured: 61.44 / 61.50 MJ, the faces 83.77 / 135.60, the core 76.76 / 129.49, the faces 157.17 deg C at
	// the most, the core 130.02. the friction of the pads fitted to the stopping distances of S5 fades less with the
	// speed than the reference model's (7.8 % against 14.4 % between rest and 120 km/h): the same energy comes sooner in
	// the stop, the faces 2.1 % over the reference model's at the most (0.03 % with its friction)
	air_temperature const air{20.f};
	braking run;
	auto core{0.0};
	auto surface{0.0};
	auto share{1.0};
	auto const &discs{run.circuit().DiscsHeat()};
	auto const follow{[&run, &discs, &core, &surface, &share]() {
		run.driven.run(test::heldStep, test::heldTrack);
		core = std::max(core, discs.CoreTemperature());
		surface = std::max(surface, discs.SurfaceTemperature());
		share = std::min(share, discs.FrictionShare());
	}};
	struct stopped {
		double energy; // of the brake [J]
		double surface; // at the end of the stop [deg C]
		double core;
	};
	std::array<stopped, 2> stops{};
	std::string measured;
	// the discs at the air's temperature, the cylinders empty
	run.release(0.0);
	for (int stop = 1; stop <= 2; ++stop) {
		// at once at 140 km/h with the cylinders empty, as the reference model starts each stop (held at 140 km/h with
		// them full, the discs would take heat no stop gives them)
		test::HoldSpeed(run.driven, 140.0, 0.5);
		run.loco->BrakeLevelSet(run.position(bh_EB));
		auto distance{0.0};
		auto time{0.0};
		auto energy{0.0};
		while (run.loco->V() > 0.01 && time < 200.0) {
			follow();
			REQUIRE(run.circuit().Controller().Force() == 0.0);
			distance += run.loco->V() * test::heldStep;
			energy += std::abs(run.loco->Fb() * run.loco->V()) * test::heldStep;
			time += test::heldStep;
		}
		REQUIRE(time < 200.0);
		auto const &discs{run.circuit().DiscsHeat()};
		stops[stop - 1] = {energy, discs.SurfaceTemperature(), discs.CoreTemperature()};
		measured += std::format("stop {}: {:.1f} m in {:.2f} s, {:.2f} MJ of the brake, faces {:.2f} deg C, core {:.2f} deg C", stop, distance, time, energy / 1.0e6, discs.SurfaceTemperature(), discs.CoreTemperature());
		// standing 60 s, on if the cylinders weren't empty yet (the time is printed), the vigilance acknowledged
		run.loco->BrakeLevelSet(run.position(bh_RP));
		auto standing{0.0};
		while ((standing < 60.0 - 0.5 * test::heldStep || run.loco->brakes.cylinderPressure > 0.005) && standing < 300.0) {
			if (run.driven.cab.SecuritySystem.is_blinking()) {
				run.driven.cab.SecuritySystemReset();
			}
			follow();
			standing += test::heldStep;
		}
		REQUIRE(run.loco->brakes.cylinderPressure <= 0.005);
		CHECK(standing < 60.0 + 0.5 * test::heldStep);
		measured += std::format(", after {:.1f} s standing faces {:.2f} deg C, core {:.2f} deg C; ", standing, discs.SurfaceTemperature(), discs.CoreTemperature());
	}
	MESSAGE(std::format("{}at the most: faces {:.2f} deg C, core {:.2f} deg C, the share of the friction kept {:.4f}", measured, surface, core, share));
	CHECK(core < 400.0);
	CHECK(share == 1.0);
	// the vehicle hands its discs the heat of its brake: the reference model's within 1 %
	CHECK(stops[0].core > 60.0);
	for (auto const &each : stops) {
		CHECK(each.energy == doctest::Approx(61.30e6).epsilon(0.01));
	}
	CHECK(stops[0].surface == doctest::Approx(83.29).epsilon(0.01));
	CHECK(stops[0].core == doctest::Approx(76.57).epsilon(0.01));
	CHECK(stops[1].surface == doctest::Approx(134.74).epsilon(0.01));
	CHECK(stops[1].core == doctest::Approx(128.95).epsilon(0.01));
	CHECK(surface == doctest::Approx(153.99).epsilon(0.025));
}

TEST_CASE("br285: the heat of the brake discs is the file's to give") {
	test::scratch_folder const folder{"br285_discs"};
	SUBCASE("without the section the discs don't warm and the brake keeps its friction") {
		auto const file{br285_changed(folder, {{"\nTraxxBrakeDiscs:", "\n//TraxxBrakeDiscs:"}})};
		test::log_capture const log;
		air_temperature const air{20.f};
		braking run{file};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		CHECK(run.circuit().IsDefined());
		CHECK_FALSE(run.circuit().DiscsHeat().config.IsValid());
		run.release(140.0);
		run.loco->BrakeLevelSet(run.position(bh_EB));
		test::HoldSpeed(run.driven, 140.0, 30.0, [&run](double) { run.circuit().SetDiscTemperatureForTest(600.0, 600.0); });
		CHECK(run.circuit().BrakeHeatFactor() == 1.0);
		CHECK(run.circuit().DiscsHeat().SurfaceTemperature() == 600.0);
		CHECK(run.circuit().DiscsHeat().FrictionShare() == 1.0);
	}
	struct incomplete {
		std::string from;
		std::string to;
	};
	auto const cases{std::to_array<incomplete>({
	    {" Rings=16", ""},
	    {" OuterDiameter=1.04", ""},
	    {" InnerDiameter=0.66", " InnerDiameter=1.10"},
	    {" Thickness=0.025", ""},
	    {" Density=7300", ""},
	    {" SpecificHeat=615", ""},
	    {" SurfaceLayer=0.003", " SurfaceLayer=0.03"},
	    {" Conductivity=37.2", ""},
	    {" HeatShare=0.93", ""},
	    {" FadeFrom=300", ""},
	    {" FadeTo=450", ""},
	})};
	for (auto const &change : cases) {
		CAPTURE(change.from);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{change.from, change.to}})), 0.0, "br285", 1};
		CHECK(test::Logged(log, "needs TraxxBrakeDiscs: with"));
		CHECK_FALSE(circuit_of(loco).IsDefined());
	}
}
