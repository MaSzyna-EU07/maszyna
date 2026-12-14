#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "golden.h"

#include "physics/brakes.h"

#include <string>

using test::definition;
using test::vehicle;
using test::channels::operator+;

// the rapid step of the KE distributor valve (TKE) in the R setting: the cylinders fill fuller at speed, and how
// long that lasts depends on the friction material. with cast-iron blocks the step drops out once the speed falls
// below RV and comes back only above RV + 20 km/h; with discs it stays on down to the stop. the wagon of
// data/wagon.json has discs, the other cases of the KE valve too, so this is the one case of the cast-iron branch

namespace {

// the cylinder pressure while the wagon still runs fast, and once it has slowed down well below RV (55 km/h)
struct rapid_braking {
	double fast{0.0};
	double slow{0.0};
};

rapid_braking brake_from_120(char const *Material) {
	test::reseed_random();
	// RM 1.4 as the KE valve of br285: without the rapid step the cylinders get 1/1.4 of the pressure
	vehicle wagon{definition::load("wagon").set("Brake", "BM", Material).set("Brake", "RM", 1.4).set("Cntrl", "BrakeDelays", "PR"), 120.0};
	REQUIRE(wagon->brakes.delaySetting == bdelay_R);
	test::trace trace{std::string{"brake rapid/"} + Material, test::channels::motion() + test::channels::brakes(), 100};
	wagon.record(trace);

	rapid_braking result;
	trace.mark("charged");
	wagon.hold_brake_pipe(5.0);
	wagon.run(5.0);
	trace.mark("full service");
	wagon.hold_brake_pipe(3.5);
	// the cylinders filled, the wagon still above RV + 20 km/h
	wagon.run(10.0);
	CHECK(wagon.speed() > 80.0);
	result.fast = wagon->brakes.cylinderPressure;
	// down to a crawl, well below RV
	for (int second = 0; second < 120 && wagon.speed() > 20.0; ++second) {
		wagon.run(1.0);
	}
	CHECK(wagon.speed() <= 20.0);
	result.slow = wagon->brakes.cylinderPressure;
	trace.mark("slow");
	wagon.run(30.0);
	trace.check();
	return result;
}

} // namespace

TEST_CASE("brakes: the rapid step of a KE wagon drops out below its speed with cast-iron blocks, and stays with discs") {
	auto const castiron{brake_from_120("P10-Bg")};
	auto const disc{brake_from_120("Disk1")};
	// braked at speed, both have the rapid step
	CHECK(castiron.fast > 1.0);
	CHECK(castiron.fast == doctest::Approx(disc.fast).epsilon(0.05));
	// slowed down, the cast-iron one has let some of it out, the disc one hasn't
	CHECK(castiron.slow < 0.9 * castiron.fast);
	CHECK(disc.slow == doctest::Approx(disc.fast).epsilon(0.05));
}
