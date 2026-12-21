#include "stdafx.h"
#include "doctest.h"

#include "physics/brakes.h"

#include <cmath>

// the load-weighing coefficient of the distributors, from the .fiz: MaxBPMass at the empty mass made it NaN or minus infinity
TEST_CASE("the load coefficient goes from the tare pressure to the whole of it") {
	// tare 20 t, loaded 60 t; 1.5 bar empty of 3.8 at most
	CHECK(BrakeLoadCoefficient(20000.0, 20000.0, 60000.0, 1.5, 3.8) == doctest::Approx(1.5 / 3.8));
	CHECK(BrakeLoadCoefficient(40000.0, 20000.0, 60000.0, 1.5, 3.8) == doctest::Approx((1.5 + 2.3 * 0.5) / 3.8));
	CHECK(BrakeLoadCoefficient(60000.0, 20000.0, 60000.0, 1.5, 3.8) == 1.0);
	CHECK(BrakeLoadCoefficient(80000.0, 20000.0, 60000.0, 1.5, 3.8) == 1.0);
	// the same number as the formula each distributor had
	auto const mass{33333.0};
	CHECK(BrakeLoadCoefficient(mass, 20000.0, 60000.0, 1.5, 3.8) == 1 + ((1.5 + (3.8 - 1.5) * (mass - 20000.0) / (60000.0 - 20000.0)) / 3.8 - 1));
}

TEST_CASE("a load mass not above the tare one weighs nothing") {
	for (auto const mass : {19000.0, 20000.0, 21000.0}) {
		auto const coefficient{BrakeLoadCoefficient(mass, 20000.0, 20000.0, 1.5, 3.8)};
		CHECK(std::isfinite(coefficient));
		CHECK(coefficient == 1.0);
	}
	CHECK(BrakeLoadCoefficient(10000.0, 20000.0, 15000.0, 1.5, 3.8) == 1.0);
	CHECK(BrakeLoadCoefficient(10000.0, 5000.0, 15000.0, 1.5, 0.0) == 1.0);
}
