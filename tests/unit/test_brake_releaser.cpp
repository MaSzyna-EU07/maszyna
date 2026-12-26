#include "stdafx.h"
#include "doctest.h"

#include "physics/brakes.h"
#include "vehicle/brakereleaser.h"

// when the AI works the brake releaser of its locomotive (TController::control_releaser). in stage 3 of uncoupling
// the locomotive pushes towards the cut it leaves, until the screw coupler slackens enough to be let go
// (TController::UpdateDisconnect). the consist brakes applied in stage 2 hold the locomotive too, and only the
// releaser lets it go. the releaser was worked only while the driver wanted to speed up (AccDesired above
// -0.05), so a signal at stop the cut stood across after the direction change, which caps the speed at 0, left the
// locomotive braked and the uncoupling went on for good (SM42 at Debica on L053).

namespace {

// a locomotive standing in stage 3 of uncoupling, braked by the consist's brake application of stage 2
brake_releaser::conditions compressing_buffers(double const Acceleration) {
	brake_releaser::conditions state;
	state.acceleration_desired = Acceleration;
	state.pipe_pressure = 3.8;
	state.cylinder_pressure = 1.5;
	state.control_pressure = 5.0;
	state.velocity = 0.0;
	state.pressing = true;
	state.compressing_buffers = true;
	return state;
}

// a locomotive standing braked at the head of a train with a charged brake pipe, about to start off
brake_releaser::conditions standing_braked(double const Acceleration) {
	brake_releaser::conditions state;
	state.acceleration_desired = Acceleration;
	state.pipe_pressure = 5.0;
	state.cylinder_pressure = 1.0;
	state.control_pressure = 5.0;
	state.velocity = 0.0;
	return state;
}

} // namespace

TEST_CASE("brake releaser: stage 3 of uncoupling releases the locomotive whatever the driver's acceleration") {
	for (auto const acceleration : {0.3, 0.0, -0.05, -0.2, -0.9}) {
		CAPTURE(acceleration);
		auto const wanted{brake_releaser::decide(compressing_buffers(acceleration))};
		CHECK(wanted.actuate);
		CHECK_FALSE(wanted.fill_pipe);
	}
}

TEST_CASE("brake releaser: stage 3 of uncoupling leaves a released locomotive alone") {
	for (auto const acceleration : {0.3, -0.9}) {
		CAPTURE(acceleration);
		auto state{compressing_buffers(acceleration)};
		state.cylinder_pressure = 0.05;
		CHECK_FALSE(brake_releaser::decide(state).actuate);
	}
}

TEST_CASE("brake releaser: pressing outside stage 3 still needs the driver to want to speed up") {
	// the direction changes of stages 2 and 4, and coupling, are as before: the releaser goes on only with
	// AccDesired above -0.05
	auto state{compressing_buffers(0.3)};
	state.compressing_buffers = false;
	CHECK(brake_releaser::decide(state).actuate);
	state.acceleration_desired = -0.05;
	CHECK_FALSE(brake_releaser::decide(state).actuate);
	state.acceleration_desired = -0.9;
	CHECK_FALSE(brake_releaser::decide(state).actuate);
}

TEST_CASE("brake releaser: starting off releases a braked locomotive below 1 km/h") {
	CHECK(brake_releaser::decide(standing_braked(0.3)).actuate);
	CHECK_FALSE(brake_releaser::decide(standing_braked(-0.05)).actuate);

	auto moving{standing_braked(0.3)};
	moving.velocity = 1.0;
	CHECK_FALSE(brake_releaser::decide(moving).actuate);

	auto lightly{standing_braked(0.3)};
	lightly.cylinder_pressure = 0.4;
	CHECK_FALSE(brake_releaser::decide(lightly).actuate);

	// the control reservoir not charged: releasing would vent it
	auto uncharged{standing_braked(0.3)};
	uncharged.control_pressure = 4.9;
	CHECK_FALSE(brake_releaser::decide(uncharged).actuate);
	// unless the train brake is held on purpose to start uphill
	uncharged.uphill_start = true;
	CHECK(brake_releaser::decide(uncharged).actuate);
}

TEST_CASE("brake releaser: an empty brake pipe is filled up when the driver wants to speed up") {
	auto state{standing_braked(0.3)};
	state.pipe_pressure = 2.9;
	state.cylinder_pressure = 0.0;
	auto const wanted{brake_releaser::decide(state)};
	CHECK(wanted.actuate);
	CHECK(wanted.fill_pipe);

	state.acceleration_desired = -0.2;
	auto const braking{brake_releaser::decide(state)};
	CHECK_FALSE(braking.actuate);
	CHECK_FALSE(braking.fill_pipe);
}

TEST_CASE("brake releaser: an overcharged brake pipe turns the releaser off, in stage 3 of uncoupling too") {
	auto starting{standing_braked(0.3)};
	starting.pipe_pressure = 5.3;
	CHECK_FALSE(brake_releaser::decide(starting).actuate);

	auto uncoupling{compressing_buffers(-0.9)};
	uncoupling.pipe_pressure = 5.3;
	CHECK_FALSE(brake_releaser::decide(uncoupling).actuate);
}

TEST_CASE("brake releaser: a train charging its brakes standing gets an empty pipe filled up before the order to go") {
	// a train placed cold, its pipe below the lock of the driver's brake valve, waits for its brakes to charge
	// before the first start (#444): the pipe is unlocked as it stands, not only once the driver wants to go
	auto state{standing_braked(-0.2)};
	state.pipe_pressure = 1.5;
	state.charging_standing = true;
	auto const wanted{brake_releaser::decide(state)};
	CHECK(wanted.actuate);
	CHECK(wanted.fill_pipe);

	// once the pipe is above the lock the locomotive stays braked: venting it is a rule for the start only
	state.pipe_pressure = 3.5;
	auto const charging{brake_releaser::decide(state)};
	CHECK_FALSE(charging.actuate);
	CHECK_FALSE(charging.fill_pipe);
}

// the Vectron of tomaszewo_eie1411: its pipe filled up at a start fed the control reservoir to 5.2 bar, and a light
// application a few minutes later let the pipe go back to 5.0 bar at once. the distributor held 0.44 bar of the brake, the
// electrodynamic brake took it over with the cylinders empty, and the motors braked against the full power asked for
TEST_CASE("brake releaser: an overcharged vehicle held by its electrodynamic brake alone is let go") {
	brake_releaser::overcharge_conditions state{
	    .cylinder_pressure = 0.004, .electrodynamic_pressure = 0.4366, .pipe_pressure = 4.997, .valve_pressure = 5.0, .control_pressure = 5.18, .electrodynamic_brake = true};
	CHECK(brake_releaser::holds_overcharged(state));

	// standing: the cylinders take a brake under 0.4 bar back, and the electrodynamic one still holds the power off
	state.cylinder_pressure = 0.3;
	state.electrodynamic_pressure = 0.3;
	state.control_pressure = 5.126;
	CHECK(brake_releaser::holds_overcharged(state));

	SUBCASE("not with the electrodynamic brake off") {
		state.electrodynamic_brake = false;
		CHECK_FALSE(brake_releaser::holds_overcharged(state));
	}
	SUBCASE("not while the pipe is still being filled") {
		state.pipe_pressure = 4.8;
		CHECK_FALSE(brake_releaser::holds_overcharged(state));
	}
	SUBCASE("not with the control reservoir charged as the pipe is: that brake is just going off") {
		state.control_pressure = 5.0;
		CHECK_FALSE(brake_releaser::holds_overcharged(state));
	}
}

// the releaser of the driven locomotive is worked by decide() alone: whatever else turned it on is undone in the same update
TEST_CASE("brake releaser: the driver works the releaser at speed when the electrodynamic brake holds against the power") {
	brake_releaser::conditions state;
	state.acceleration_desired = 0.3;
	state.pipe_pressure = 4.997;
	state.cylinder_pressure = 0.004;
	state.control_pressure = 5.2;
	state.velocity = 150.0;
	CHECK_FALSE(brake_releaser::decide(state).actuate);

	state.overcharged_electrodynamic = true;
	CHECK(brake_releaser::decide(state).actuate);
	CHECK_FALSE(brake_releaser::decide(state).fill_pipe);

	// a driver who wants to slow down keeps the brake
	state.acceleration_desired = -0.2;
	CHECK_FALSE(brake_releaser::decide(state).actuate);
}

TEST_CASE("brake releaser: an overcharged vehicle held by its brake cylinders is let go as before") {
	brake_releaser::overcharge_conditions state{.cylinder_pressure = 0.4, .pipe_pressure = 5.0, .valve_pressure = 5.0, .control_pressure = 5.13};
	CHECK(brake_releaser::holds_overcharged(state));
	state.cylinder_pressure = 0.39;
	CHECK_FALSE(brake_releaser::holds_overcharged(state));
	state.cylinder_pressure = 1.0;
	state.control_pressure = 5.11;
	CHECK_FALSE(brake_releaser::holds_overcharged(state));
}

// the distributor itself, as the driver finds it: held on for good after the overcharge, let go by the releaser
TEST_CASE("brake releaser: the EStED distributor overcharged keeps the electrodynamic brake on until the releaser is used") {
	constexpr double step{0.01};
	TEStED valve{3.7, 0.127, 0.04, 125.0, 8, bdelay_P, bp_D2, 4, 4};
	valve.Init(5.0, 5.0, 3.5, 0.0, bdelay_P);
	valve.PLC(90000.0); // no weighing valve: the whole of the brake
	valve.SetED(1.0); // the electrodynamic brake does it all: the cylinders stay empty
	auto const run = [&valve](double const Pipe, double const Seconds) {
		auto const steps{static_cast<int>(std::lround(Seconds / step))};
		for (auto i{0}; i < steps; ++i) {
			valve.GetPF(Pipe, step, 40.0);
			valve.GetHPFlow(9.0, step);
		}
	};
	auto const held = [&valve]() {
		return brake_releaser::holds_overcharged(
		    {.cylinder_pressure = valve.GetBCP(), .electrodynamic_pressure = valve.GetEDBCP(), .pipe_pressure = 5.0, .valve_pressure = 5.0, .control_pressure = valve.GetCRP(), .electrodynamic_brake = true});
	};
	run(5.2, 600.0);
	REQUIRE(valve.GetCRP() > 5.15);
	run(4.7, 4.0);
	run(5.0, 300.0);
	CHECK(valve.GetBCP() < 0.1);
	CHECK(valve.GetEDBCP() > 0.25);
	CHECK(held());

	// the driver looks at it a few times a second
	auto ticks{0};
	while (held() && ticks < 50) {
		valve.Releaser(1);
		run(5.0, 0.5);
		valve.Releaser(0);
		run(5.0, 0.5);
		++ticks;
	}
	CHECK(ticks < 5);
	run(5.0, 10.0);
	CHECK(valve.GetEDBCP() < 0.1);
	CHECK(valve.GetCRP() > 4.5); // and it can brake again
}
