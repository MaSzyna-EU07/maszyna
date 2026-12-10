#include "stdafx.h"
#include "doctest.h"

#include "physics/jointjolt.h"
#include "utilities/utilities.h"

#include <array>

// the jolt of an axle over a rail joint of a damaged track (physics/jointjolt.h), taken out of
// TDynamicObject::applyJointJolt(): what it was up to 26.05.1 and since #412, to the bit

namespace {

// the computation as applyJointJolt() had it inline before it was taken out, word for word
struct inline_jolt {
	double vertical;
	double horizontal;
};

inline_jolt as_it_was(double const Vmax, double const Vel, int const iDamageFlag, bool const Switch, int const axleindex) {
	double const headroom = safe_clamp(0.0, Vmax, Vmax - (Vel + Vmax * 0.32f));
	double const jolt = headroom * .05f * (static_cast<float>(iDamageFlag) * 0.25f);
	if (false == Switch)
		return {safe_clamp(0.0, 4.0, jolt), 0.0};
	double const accHorizontal = safe_clamp(0.0, 1.0, jolt) * ((axleindex % 2) != 0 ? 1 : -1);
	return {safe_clamp(0.0, 2.0, jolt), accHorizontal};
}

// the jolt on a switch, for each axle, the same as the inline computation
void checkOnSwitch(double const Jolt, double const Vmax, double const Speed, int const Damage) {
	for (int axle{0}; axle < 4; ++axle) {
		CAPTURE(axle);
		auto const onswitch{joint_jolt::on_switch(Jolt, axle)};
		auto const switchwas{as_it_was(Vmax, Speed, Damage, true, axle)};
		CHECK(onswitch.vertical == switchwas.vertical);
		CHECK(onswitch.horizontal == switchwas.horizontal);
	}
}

} // namespace

TEST_CASE("joint jolt: the same to the bit as the inline computation it was taken out of") {
	// the top speeds of wagons up to fast units, 0 for a .fiz which gives none; the speeds over the joints from creeping
	// to over the top speed; the damage flags of the sceneries (31 on all of line 107, 128 derails), and a negative one
	auto const vmaxes = std::to_array<double>({0.0, 20.0, 60.0, 100.0, 120.0, 160.0, 250.0});
	auto const speeds = std::to_array<double>({0.1, 1.0, 10.0, 33.3, 60.0, 81.6, 100.0, 108.8, 160.0, 200.0, 300.0});
	auto const damages = std::to_array<int>({0, 1, 2, 4, 7, 31, 128, -4});
	for (auto const vmax : vmaxes) {
		for (auto const speed : speeds) {
			for (auto const damage : damages) {
				auto const jolt{joint_jolt::strength(vmax, speed, damage)};
				CAPTURE(vmax);
				CAPTURE(speed);
				CAPTURE(damage);
				auto const plain{joint_jolt::on_plain_track(jolt)};
				auto const plainwas{as_it_was(vmax, speed, damage, false, 0)};
				CHECK(plain.vertical == plainwas.vertical);
				CHECK(plain.horizontal == 0.0);
				checkOnSwitch(jolt, vmax, speed, damage);
			}
		}
	}
}

TEST_CASE("joint jolt: a quarter of the damage flag times 0.05 of the headroom under 68% of the top speed") {
	// 100 km/h top speed, 20 km/h: the headroom 100 - (20 + 32) = 48, the jolt 48 * 0.05 * 4 / 4
	CHECK(joint_jolt::strength(100.0, 20.0, 4) == doctest::Approx(2.4).epsilon(1e-6));
	CHECK(joint_jolt::strength(100.0, 20.0, 8) == doctest::Approx(4.8).epsilon(1e-6));
	// slower, a stronger jolt
	CHECK(joint_jolt::strength(100.0, 10.0, 4) > joint_jolt::strength(100.0, 20.0, 4));
	// a track in order has no jolt
	CHECK(joint_jolt::strength(100.0, 20.0, 0) == 0.0);
	// at 68% of the top speed none either
	CHECK(joint_jolt::strength(100.0, 68.0, 4) == doctest::Approx(0.0).epsilon(1e-6));
}

TEST_CASE("joint jolt: on a plain track up and down only, at most 4") {
	auto const mild{joint_jolt::on_plain_track(2.4)};
	CHECK(mild.vertical == 2.4);
	CHECK(mild.horizontal == 0.0);
	CHECK(joint_jolt::on_plain_track(4.8).vertical == 4.0);
	CHECK(joint_jolt::on_plain_track(0.0).vertical == 0.0);
}

TEST_CASE("joint jolt: on a switch at most 2 up and down, at most 1 sideways, the side changing from axle to axle") {
	auto const strong{joint_jolt::on_switch(4.8, 0)};
	CHECK(strong.vertical == 2.0);
	CHECK(strong.horizontal == -1.0);
	CHECK(joint_jolt::on_switch(4.8, 1).horizontal == 1.0);
	CHECK(joint_jolt::on_switch(4.8, 2).horizontal == -1.0);
	CHECK(joint_jolt::on_switch(4.8, 3).horizontal == 1.0);
	auto const mild{joint_jolt::on_switch(0.5, 3)};
	CHECK(mild.vertical == 0.5);
	CHECK(mild.horizontal == 0.5);
}

// the gap #412 left open: the jolt has no lower limit. these pin what 26.05.1 does, so a lower limit, if one is
// decided on, is a change these cases show, not one made by the way
TEST_CASE("joint jolt: above 68% of the top speed the jolt goes below zero, without a lower limit") {
	// 90 of 100 km/h: the headroom 100 - (90 + 32) = -22, the jolt -22 * 0.05 = -1.1
	auto const fast{joint_jolt::strength(100.0, 90.0, 4)};
	CHECK(fast == doctest::Approx(-1.1).epsilon(1e-6));
	CHECK(joint_jolt::on_plain_track(fast).vertical == fast);
	// at the top speed of a 160 km/h vehicle on line 107 (damage 31): -51.2 * 0.05 * 7.75, five times the upper limit
	auto const top{joint_jolt::strength(160.0, 160.0, 31)};
	CHECK(top == doctest::Approx(-19.84).epsilon(1e-6));
	CHECK(joint_jolt::on_plain_track(top).vertical == top);
	// on a switch the negative jolt passes too, and turns the side round
	auto const onswitch{joint_jolt::on_switch(top, 0)};
	CHECK(onswitch.vertical == top);
	CHECK(onswitch.horizontal == -top);
	// the faster, the stronger downwards
	CHECK(joint_jolt::strength(160.0, 200.0, 31) < top);
}

TEST_CASE("joint jolt: a vehicle with no top speed has a jolt below zero at any speed") {
	// Vmax 0: the headroom is -Vel
	CHECK(joint_jolt::strength(0.0, 10.0, 4) == doctest::Approx(-0.5).epsilon(1e-6));
	CHECK(joint_jolt::strength(0.0, 0.1, 4) < 0.0);
}

TEST_CASE("joint jolt: a negative damage flag turns the jolt round, the upper limit still holding") {
	// what a scenery's negative damage gives: below 68% of the top speed downwards, above it upwards and capped
	CHECK(joint_jolt::strength(100.0, 20.0, -4) == doctest::Approx(-2.4).epsilon(1e-6));
	CHECK(joint_jolt::on_plain_track(joint_jolt::strength(160.0, 160.0, -31)).vertical == 4.0);
}
