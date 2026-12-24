#include "stdafx.h"
#include "doctest.h"

#include "vehicle/ainotching.h"

// the AI driver notching up a diesel-electric with overcurrent relays on its motor groups: it goes by the ammeter, as
// docs/st43-physics.md tells of the ST43 (a position a second while the groups carry under 1100 of the 1250 A)

namespace {

using ai_notching::step;

// the setting of the relays of the ST43 [A]
constexpr double relay{1250.0};

} // namespace

TEST_CASE("ai notching: a vehicle without overcurrent relays of the circuit is notched up as before") {
	CHECK(ai_notching::by_current(0.0, 0.0) == step::up);
	ai_notching::ammeter ammeter;
	CHECK(ammeter.advice() == step::up);
	ammeter.update(0.0, 10.0);
	ammeter.update(0.0, 10.5);
	CHECK(ammeter.advice() == step::up);
}

TEST_CASE("ai notching: with a steady current the next position is taken under 1100 A of the ST43") {
	CHECK(ai_notching::by_current(1000.0 / relay, 0.0) == step::up);
	CHECK(ai_notching::by_current(1095.0 / relay, 0.0) == step::up);
	CHECK(ai_notching::by_current(1100.0 / relay, 0.0) == step::hold);
	CHECK(ai_notching::by_current(1170.0 / relay, 0.0) == step::hold);
}

TEST_CASE("ai notching: near the setting of the relays the controller goes a position back") {
	CHECK(ai_notching::by_current(1175.0 / relay, 0.0) == step::down);
	CHECK(ai_notching::by_current(1.0, 0.0) == step::down);
	// and falling, the current near the setting still is too much
	CHECK(ai_notching::by_current(1200.0 / relay, -0.1) == step::down);
}

TEST_CASE("ai notching: a current still rising is read ahead") {
	// 66 A/s, as on the last position of the ST43 with 1000 t behind it at 8 km/h
	auto const rate{66.0 / relay};
	// in 2 s it is over 1175 A: no further up
	CHECK(ai_notching::by_current(1050.0 / relay, rate) == step::hold);
	// in 2 s it is at the relays: a position back
	CHECK(ai_notching::by_current(1120.0 / relay, rate) == step::down);
	// far from them the rise alone doesn't hold the controller
	CHECK(ai_notching::by_current(700.0 / relay, rate) == step::up);
	// a falling current is taken as it is
	CHECK(ai_notching::by_current(1050.0 / relay, -rate) == step::up);
}

TEST_CASE("ai notching: far from the relays the rise of the current isn't counted, however fast") {
	// the first positions taken: the current jumps, at 0.2 of the setting a second
	CHECK(ai_notching::by_current(0.5, 0.2) == step::up);
	CHECK(ai_notching::by_current(0.79, 0.2) == step::up);
	// from 0.8 of the setting on it is
	CHECK(ai_notching::by_current(0.8, 0.08) == step::hold);
	CHECK(ai_notching::by_current(0.8, 0.2) == step::down);
}

TEST_CASE("ai notching: the ammeter gives the rise of the current over the looks at it") {
	ai_notching::ammeter ammeter;
	// the first look has nothing to compare with
	ammeter.update(0.5, 100.0);
	CHECK(ammeter.rate() == doctest::Approx(0.0));
	// a steady rise of 0.05 a second, a look every 0.25 s: the rate comes to it
	auto share{0.5};
	auto now{100.0};
	for (auto look{0}; look < 40; ++look) {
		share += 0.0125;
		now += 0.25;
		ammeter.update(share, now);
	}
	CHECK(ammeter.share() == doctest::Approx(1.0));
	CHECK(ammeter.rate() == doctest::Approx(0.05).epsilon(0.01));
	// two looks at the same moment change nothing
	auto const rate{ammeter.rate()};
	ammeter.update(share, now);
	CHECK(ammeter.rate() == doctest::Approx(rate));
}

TEST_CASE("ai notching: one position taken doesn't count as the whole rise at once") {
	ai_notching::ammeter ammeter;
	ammeter.update(0.5, 0.0);
	// the current jumps by 0.05 within one look of 0.1 s: 0.5 a second for that look, a tenth of it in the rate
	ammeter.update(0.55, 0.1);
	CHECK(ammeter.rate() == doctest::Approx(0.05));
	CHECK(ammeter.advice() == step::up);
}

TEST_CASE("ai notching: time going back, as after a snapshot is loaded, starts the ammeter anew") {
	ai_notching::ammeter ammeter;
	ammeter.update(0.2, 50.0);
	ammeter.update(0.6, 51.0);
	REQUIRE(ammeter.rate() > 0.3);
	ammeter.update(0.6, 5.0);
	CHECK(ammeter.rate() == doctest::Approx(0.0));
	CHECK(ammeter.advice() == step::up);
}

// the overspeed relay on the excitation of the SM31 (OverspeedExcitationOff=80)

TEST_CASE("ai notching: a vehicle without an overspeed relay on its excitation is notched up at any speed") {
	CHECK(ai_notching::by_speed(79.9, 0.0, 0.0) == step::up);
	CHECK(ai_notching::by_speed(120.0, 0.5, 0.0) == step::up);
}

TEST_CASE("ai notching: at a steady speed the controller is held from 1.5 km/h under the relay and taken back from 0.5") {
	CHECK(ai_notching::by_speed(78.0, 0.0, 80.0) == step::up);
	CHECK(ai_notching::by_speed(78.5, 0.0, 80.0) == step::hold);
	CHECK(ai_notching::by_speed(79.4, 0.0, 80.0) == step::hold);
	CHECK(ai_notching::by_speed(79.5, 0.0, 80.0) == step::down);
	CHECK(ai_notching::by_speed(80.5, 0.0, 80.0) == step::down);
}

TEST_CASE("ai notching: speeding up, the speed is read 5 s ahead") {
	// 0.2 m/s2 is 3.6 km/h in 5 s
	CHECK(ai_notching::by_speed(74.0, 0.2, 80.0) == step::up);
	CHECK(ai_notching::by_speed(75.0, 0.2, 80.0) == step::hold);
	CHECK(ai_notching::by_speed(76.0, 0.2, 80.0) == step::down);
	// slowing down, the speed there is counts
	CHECK(ai_notching::by_speed(78.0, -0.3, 80.0) == step::up);
	CHECK(ai_notching::by_speed(79.6, -0.3, 80.0) == step::down);
}
