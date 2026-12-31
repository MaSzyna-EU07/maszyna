#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "real_vehicles.h"
#include "vehicle.h"

#include <algorithm>

#include "physics/brakes.h"

// how the MHZ_K5P handle releases with OMPAuto and BPFillRate of the .fiz: the overcharge it lets in by itself after a
// braking and the rate its pressure rises at

namespace {

constexpr double dt{0.01};
constexpr double release{0.0};
constexpr double wave{-1.0};
constexpr double hold{1.0};
constexpr double brake{2.0};

// a handle with a full pipe, the pipe following it as one of a lone locomotive does
class handle {
public:
	handle(double const Overcharge, double const FillRate, double const Wave = 0.4) {
		valve.SetParams(false, false, Wave, 0.0, 0.4, 0.002);
		if (Overcharge > 0.0 || FillRate > 0.0) {
			REQUIRE(valve.SetRelease(Overcharge, FillRate));
		}
		valve.Init(5.0);
	}
	void run(double const Position, double const Seconds) {
		for (auto step = std::lround(Seconds / dt); step > 0; --step) {
			pipe -= valve.GetPF(Position, pipe, 8.0, dt, 0.0) * 0.2;
			highest = std::max(highest, pipe);
		}
	}
	// how long the pressure the handle sets takes to rise to the given one [s]
	double time_to(double const Pressure) {
		auto time{0.0};
		while (valve.GetCP() < Pressure && time < 60.0) {
			run(release, dt);
			time += dt;
		}
		return time;
	}
	// the overcharge now [bar]
	double overcharge() { return valve.GetRP() - 5.0; }

	TMHZ_K5P valve;
	double pipe{5.0};
	double highest{0.0};
};

void to_full_braking(handle &Handle) {
	while (Handle.valve.GetCP() > 3.5) {
		Handle.run(brake, dt);
	}
}

} // namespace

TEST_CASE("K5P release: the pressure rises at BPFillRate") {
	handle plain{0.0, 0.0};
	handle quick{0.0, 0.28};
	to_full_braking(plain);
	to_full_braking(quick);
	auto const before{plain.time_to(4.9)};
	auto const after{quick.time_to(4.9)};
	MESSAGE("3.5 to 4.9 bar: ", before, " s without the key, ", after, " s with 0.28 bar/s");
	CHECK(before > 6.0);
	CHECK(after == doctest::Approx(5.0).epsilon(0.01));
	quick.run(release, 5.0);
	CHECK(quick.valve.GetCP() == doctest::Approx(5.0).epsilon(0.001));
	CHECK(quick.valve.GetCP() <= 5.0);
	// the braking and the hold aren't touched
	plain.run(release, 60.0);
	quick.run(release, 60.0);
	plain.run(brake, 3.0);
	quick.run(brake, 3.0);
	CHECK(quick.valve.GetCP() == doctest::Approx(plain.valve.GetCP()).epsilon(0.001));
	auto const held{quick.valve.GetCP()};
	quick.run(hold, 5.0);
	CHECK(quick.valve.GetCP() == held);
}

TEST_CASE("K5P release: the overcharge after a braking") {
	handle handle{0.2, 0.0};
	// none before the first braking
	handle.run(release, 30.0);
	CHECK(handle.overcharge() == doctest::Approx(0.0));
	to_full_braking(handle);
	CHECK(handle.overcharge() == doctest::Approx(0.0));
	handle.run(hold, 10.0);
	CHECK(handle.overcharge() == doctest::Approx(0.0));
	auto most{0.0};
	for (int second = 0; second < 20; ++second) {
		handle.run(release, 1.0);
		most = std::max(most, handle.overcharge());
	}
	CHECK(most == doctest::Approx(0.2).epsilon(0.02));
	CHECK(handle.highest <= 5.0 + 0.2 + 0.01);
	// once it's in, it falls by OPD and isn't let in again
	auto const at{handle.overcharge()};
	handle.run(release, 50.0);
	CHECK(handle.overcharge() == doctest::Approx(at - 0.1).epsilon(0.02));
	handle.run(release, 100.0);
	CHECK(handle.overcharge() == doctest::Approx(0.0).epsilon(0.001));
}

TEST_CASE("K5P release: after a quick release the overcharge still comes in whole, then falls by OPD") {
	// the pressure is up in 5 s, then the overcharge in 7 s
	handle handle{0.2, 0.28};
	to_full_braking(handle);
	handle.run(release, 4.0);
	CHECK(handle.overcharge() == 0.0);
	handle.run(release, 9.0);
	auto const at{handle.overcharge()};
	CHECK(at == doctest::Approx(0.2).epsilon(0.05));
	handle.run(release, 50.0);
	CHECK(handle.overcharge() == doctest::Approx(at - 0.1).epsilon(0.02));
	handle.run(release, 60.0);
	CHECK(handle.overcharge() == doctest::Approx(0.0).epsilon(0.001));
}

TEST_CASE("K5P release: a braking after a short release ends at the pressure it does without the overcharge") {
	handle plain{0.0, 0.28};
	handle handle{0.2, 0.28};
	to_full_braking(plain);
	to_full_braking(handle);
	// short of 4.9 bar, and with some of the overcharge in
	for (auto const seconds : {3.0, 3.0, 8.0, 12.0}) {
		CAPTURE(seconds);
		plain.run(release, seconds);
		handle.run(release, seconds);
		plain.run(brake, 30.0);
		handle.run(brake, 30.0);
		CHECK(handle.overcharge() == 0.0);
		CHECK(handle.valve.GetCP() == plain.valve.GetCP());
		CHECK(handle.pipe == doctest::Approx(plain.pipe).epsilon(0.001));
	}
}

TEST_CASE("K5P release: the button still gives the whole overcharge") {
	handle handle{0.2, 0.0};
	to_full_braking(handle);
	handle.valve.SetUniversalFlag(TUniversalBrake::ub_Overload);
	handle.run(release, 30.0);
	CHECK(handle.overcharge() == doctest::Approx(0.4).epsilon(0.02));
	handle.valve.SetUniversalFlag(0);
	handle.run(release, 1.0);
	CHECK(handle.overcharge() > 0.38);
}

TEST_CASE("K5P release: the overcharge comes within the pressure of the wave") {
	for (auto const overcharge : {0.0, 0.2}) {
		CAPTURE(overcharge);
		handle handle{overcharge, 0.0};
		handle.valve.SetParams(false, true, 0.4, 0.0, 0.4, 0.002); // HMO: the wave is there without its button
		to_full_braking(handle);
		handle.valve.SetUniversalFlag(TUniversalBrake::ub_HighPressure);
		handle.run(wave, 20.0);
		CHECK(handle.pipe == doctest::Approx(5.4).epsilon(0.005));
	}
}

TEST_CASE("K5P release: a snapshot keeps the overcharge, and one from before the vehicle had it still fits") {
	using test::definition;
	auto const e6act{definition::fiz("e6act_v2/e6acta")};
	auto const overcharged{definition{e6act}.set("Cntrl", "OMPAuto", 0.2)};
	auto const state{[](test::vehicle &Vehicle) {
		auto &valve{*Vehicle->brakes.driverValve};
		std::vector<double> values;
		for (auto const &places : {valve.pressures(), valve.ReleaseState()}) {
			for (auto const *place : places) {
				values.emplace_back(*place);
			}
		}
		return values;
	}};
	test::vehicle first{overcharged, 0.0, "test", 1};
	REQUIRE(state(first).size() == 6);
	auto &valve{*first->brakes.driverValve};
	auto const pressures{valve.pressures()};
	*pressures[0] = 4.95;
	*pressures[1] = 0.3;
	*pressures[3] = 0.4;
	auto const automatic{valve.ReleaseState()};
	*automatic[0] = 0.125;
	*automatic[1] = 1.0;
	test::vehicle second{overcharged, 0.0, "test", 1};
	simulation::snapshot::apply_mover(second.physics(), test::SnapshotOf(first.physics()));
	CHECK(state(second) == std::vector{4.95, 0.3, 0.0, 0.4, 0.125, 1.0});

	test::vehicle old{e6act, 0.0, "test", 1};
	REQUIRE(state(old).size() == 4);
	CHECK_FALSE(test::SnapshotOf(old.physics()).has("handlerelease"));
	*old->brakes.driverValve->pressures()[0] = 3.75;
	simulation::snapshot::apply_mover(second.physics(), test::SnapshotOf(old.physics()));
	CHECK(second->brakes.driverValve->GetCP() == 3.75);
}

TEST_CASE("K5P release: the keys of the .fiz, only for this handle") {
	using test::definition;
	test::log_capture log;
	auto e6act{definition::fiz("e6act_v2/e6acta").set("Cntrl", "OMPAuto", 0.2).set("Cntrl", "BPFillRate", 0.28)};
	test::vehicle loco{e6act};
	CHECK(loco->brakes.driverValve->ReleaseState().size() == 2);
	CHECK_FALSE(test::Logged(log, "OMPAuto and BPFillRate ignored"));
	test::vehicle other{definition::fiz("4e_v1/4e").set("Cntrl", "OMPAuto", 0.2)};
	CHECK(test::Logged(log, "OMPAuto and BPFillRate ignored"));
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::vehicle vehicle{definition::fiz(path)};
		CHECK(vehicle->brakes.config.driverValveSettings.automaticOverloadPressure == 0.0);
		CHECK(vehicle->brakes.config.driverValveSettings.fillRate == 0.0);
	}
}
