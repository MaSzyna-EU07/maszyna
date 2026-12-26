#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_span.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <filesystem>
#include <numbers>
#include <span>

// how the conductors of the power lines hang (world/powerline_span.h): the change-of-state equation against its own
// identities and against the parabola of the textbooks, the catenary between supports at different heights, and the force a
// line puts on its poles

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

// the left side of the change-of-state equation: the same for every state of a conductor in one span
double stateOf(powerline::Conductor const &Wire, double const Length, double const Stress, double const Temperature, double const LoadFactor)
{
	auto const weight{Wire.WeightPerMetre() * LoadFactor / Wire.LoadedArea() * Length};
	return Stress - Wire.modulus * weight * weight / (24.0 * Stress * Stress) + Wire.expansion * Wire.modulus * Temperature;
}

} // namespace

TEST_CASE("power line span: the stress of the reference state is given back at its temperature")
{
	auto const catalogue{realCatalogue()};
	for (auto const &wire : catalogue.Conductors())
	{
		INFO(wire.info.code);
		// in a span so short that the weight doesn't matter, the reference stress holds at the reference temperature and load
		CHECK(powerline::StressAt(wire, 0.5, wire.temperature, wire.referenceLoad) == doctest::Approx(wire.stress).epsilon(1e-4));
		// and every state found keeps the equation: its left side the same as of the reference state
		for (double const length : {20.0, 40.0, 60.0, 90.0})
		{
			auto const reference{stateOf(wire, length, wire.stress, wire.temperature, wire.referenceLoad)};
			for (double const temperature : {-25.0, -5.0, 10.0, 40.0})
			{
				auto const stress{powerline::StressAt(wire, length, temperature)};
				CHECK(stress > 0.0);
				CHECK(stateOf(wire, length, stress, temperature, 1.0) == doctest::Approx(reference).epsilon(1e-6));
			}
		}
	}
}

TEST_CASE("power line span: warmer, a conductor loses stress and hangs lower; iced, it hangs lower too")
{
	auto const catalogue{realCatalogue()};
	auto const &wire{*catalogue.FindConductor("AsXSn4x70")};
	auto const cold{powerline::StressAt(wire, 40.0, -20.0)};
	auto const mild{powerline::StressAt(wire, 40.0, 10.0)};
	auto const hot{powerline::StressAt(wire, 40.0, 40.0)};
	CHECK(cold > mild);
	CHECK(mild > hot);
	auto const sagMild{powerline::MidSag(40.0, 0.0, powerline::CatenaryParameter(wire, mild)).value()};
	auto const sagHot{powerline::MidSag(40.0, 0.0, powerline::CatenaryParameter(wire, hot)).value()};
	CHECK(sagHot > sagMild);
	// a 40 m span of a low voltage line hangs some decimetres to a metre
	CHECK(sagMild > 0.2);
	CHECK(sagHot < 1.5);
	auto const iced{powerline::StressAt(wire, 40.0, -5.0, 2.0)};
	auto const sagIced{powerline::MidSag(40.0, 0.0, powerline::CatenaryParameter(wire, iced, 2.0)).value()};
	CHECK(sagIced > powerline::MidSag(40.0, 0.0, powerline::CatenaryParameter(wire, powerline::StressAt(wire, 40.0, -5.0))).value());
}

TEST_CASE("power line span: a level span sags as the parabola of the textbooks when the sag is small")
{
	auto const catalogue{realCatalogue()};
	auto const &wire{*catalogue.FindConductor("AFL-6_70")};
	auto const stress{powerline::StressAt(wire, 80.0, 10.0)};
	auto const weight{wire.WeightPerMetre() / wire.LoadedArea()};
	auto const parabola{weight * 80.0 * 80.0 / (8.0 * stress)};
	CHECK(powerline::MidSag(80.0, 0.0, powerline::CatenaryParameter(wire, stress)).value() == doctest::Approx(parabola).epsilon(0.005));
	// the tension is the stress over the cores
	CHECK(powerline::TensionOf(wire, stress) == doctest::Approx(stress * wire.LoadedArea()));
}

TEST_CASE("power line span: the catenary reaches both supports, whatever their heights")
{
	for (double const rise : {-6.0, -1.0, 0.0, 0.5, 4.0, 12.0})
	{
		INFO("rise ", rise);
		auto const curve{powerline::SpanCurve(45.0, rise, 300.0, 31)};
		REQUIRE(curve.size() == 31);
		CHECK(curve.front().along == doctest::Approx(0.0));
		CHECK(curve.front().up == doctest::Approx(0.0));
		CHECK(curve.back().along == doctest::Approx(45.0));
		CHECK(curve.back().up == doctest::Approx(rise));
		// the last point lies on the curve, not only set there: the one before it is as close as its neighbours
		auto const step{curve[1].up - curve[0].up};
		CHECK(std::abs(curve[30].up - curve[29].up - (curve[29].up - curve[28].up)) < std::abs(step) + 0.1);
		// a hanging rope is under the straight line between its supports, everywhere between them
		for (auto const &point : curve)
		{
			CHECK(point.up <= rise * point.along / 45.0 + 1e-9);
		}
	}
	// level: symmetric, lowest in the middle
	auto const level{powerline::SpanCurve(40.0, 0.0, 250.0, 41)};
	for (std::size_t i = 0; i < level.size(); ++i)
	{
		CHECK(level[i].up == doctest::Approx(level[level.size() - 1 - i].up));
	}
	CHECK(level[20].up == doctest::Approx(-250.0 * (std::cosh(20.0 / 250.0) - 1.0)));
}

TEST_CASE("power line span: the pulls of a line bend its poles as the line turns")
{
	auto const pull = [](double const Angle, double const Tension, double const Height) { return powerline::Pull{std::cos(Angle), std::sin(Angle), Tension, Height}; };
	auto const pi{std::numbers::pi};
	// straight through: the pulls cancel out
	std::array const straight{pull(0.0, 4000.0, 8.0), pull(pi, 4000.0, 8.0)};
	CHECK(powerline::EquivalentTopForce(straight, 8.0) == doctest::Approx(0.0).epsilon(1e-9));
	// the end of a line: all the tension
	std::array const end{pull(0.0, 4000.0, 8.0)};
	CHECK(powerline::EquivalentTopForce(end, 8.0) == doctest::Approx(4000.0));
	// and fixed lower than the force is given at, less of it
	CHECK(powerline::EquivalentTopForce(end, 10.0) == doctest::Approx(3200.0));
	// a corner of 90 degrees: the root of two times the tension
	std::array const corner{pull(0.0, 4000.0, 8.0), pull(pi / 2.0, 4000.0, 8.0)};
	CHECK(powerline::EquivalentTopForce(corner, 8.0) == doctest::Approx(4000.0 * std::numbers::sqrt2));
	// a line turning by an angle: twice the tension times the sine of its half
	auto const turn{pi / 9.0};
	std::array const bend{pull(0.0, 4000.0, 8.0), pull(pi - turn, 4000.0, 8.0)};
	CHECK(powerline::EquivalentTopForce(bend, 8.0) == doctest::Approx(2.0 * 4000.0 * std::sin(turn / 2.0)));
}

TEST_CASE("power line span: the weakest pole holding the force is picked, the lighter one of two alike")
{
	auto const catalogue{realCatalogue()};
	auto const *const light{powerline::PickSpun(catalogue, 12.0, 1500.0)};
	REQUIRE(light != nullptr);
	CHECK(light->info.code == "E12/2,5");
	auto const *const middle{powerline::PickSpun(catalogue, 12.0, 5000.0)};
	REQUIRE(middle != nullptr);
	// E12/6c and E12/6 both hold 6 kN; the thinner c is lighter
	CHECK(middle->info.code == "E12/6c");
	auto const *const strong{powerline::PickSpun(catalogue, 10.5, 33000.0)};
	REQUIRE(strong != nullptr);
	CHECK(strong->info.code == "E10,5/35");
	CHECK(powerline::PickSpun(catalogue, 10.5, 40000.0) == nullptr);
	CHECK(powerline::PickSpun(catalogue, 11.0, 1000.0) == nullptr);
}

TEST_CASE("power line span: a span which doesn't hang gives no curve, never NaN or infinity")
{
	auto const nan{std::numeric_limits<double>::quiet_NaN()};
	auto const infinity{std::numeric_limits<double>::infinity()};
	struct Case
	{
		double length;
		double rise;
		double parameter;
	};
	for (auto const &[length, rise, parameter] : {Case{0.0, 0.0, 300.0}, Case{-10.0, 0.0, 300.0}, Case{40.0, 0.0, 0.0}, Case{40.0, 0.0, -300.0}, Case{40.0, 1.0, 0.39},
	                                             Case{nan, 0.0, 300.0}, Case{40.0, nan, 300.0}, Case{40.0, 0.0, nan}, Case{infinity, 0.0, 300.0}, Case{40.0, infinity, 300.0}})
	{
		INFO(length, " ", rise, " ", parameter);
		CHECK(powerline::SpanCurve(length, rise, parameter, 11).empty());
		CHECK_FALSE(powerline::MidSag(length, rise, parameter).has_value());
	}
	// a rise far beyond the span: a curve of finite points or none at all
	for (double const rise : {1e6, -1e6, 1e154, 1e308, -1e308})
	{
		for (double const parameter : {1.0, 300.0, 1e6})
		{
			INFO(rise, " ", parameter);
			auto const curve{powerline::SpanCurve(40.0, rise, parameter, 11)};
			CHECK(std::ranges::all_of(curve, [](powerline::SpanPoint const &Point) { return std::isfinite(Point.up); }));
			auto const sag{powerline::MidSag(40.0, rise, parameter)};
			CHECK((false == sag.has_value() || std::isfinite(*sag)));
		}
	}
	// the edge of the steepest span hangs, just past it doesn't
	CHECK_FALSE(powerline::SpanCurve(100.0, 0.0, 1.0, 11).empty());
	CHECK(powerline::SpanCurve(100.0, 0.0, 100.0 / (2.0 * powerline::SteepestHalfSpan) * 0.999, 11).empty());
}

// the curves of a span of every rise from a steep fall to a steep climb are finite, from support to support
bool finiteCurves(double const Length, double const Parameter)
{
	return std::ranges::all_of(std::array{-1.0, -0.5, 0.0, 0.25, 1.0}, [Length, Parameter](double const Share) {
		auto const curve{powerline::SpanCurve(Length, Share * Length, Parameter, 21)};
		auto const sag{powerline::MidSag(Length, Share * Length, Parameter)};
		return curve.size() == 21 && sag.has_value() && std::isfinite(*sag) && curve.back().up == Share * Length &&
		       std::ranges::all_of(curve, [](powerline::SpanPoint const &Point) { return std::isfinite(Point.along) && std::isfinite(Point.up); });
	});
}

TEST_CASE("power line span: every span that hangs gives finite points, from support to support")
{
	for (double const length : {0.5, 1.0, 10.0, 40.0, 120.0, 400.0, 1000.0})
	{
		for (double const parameter : {10.0, 100.0, 1000.0, 10000.0})
		{
			INFO(length, " ", parameter);
			CHECK(finiteCurves(length, parameter) == (length / (2.0 * parameter) <= powerline::SteepestHalfSpan));
		}
	}
}

TEST_CASE("power line span: a tension section behaves as its ruling span")
{
	// one span: the span itself
	CHECK(powerline::RulingSpan(std::array{40.0}).value() == doctest::Approx(40.0));
	// equal spans: any of them
	CHECK(powerline::RulingSpan(std::array{35.0, 35.0, 35.0}).value() == doctest::Approx(35.0));
	// the square root of the cubes of 30, 40 and 50 over their sum, 120: of 1800
	auto const mixed{powerline::RulingSpan(std::array{30.0, 40.0, 50.0}).value()};
	CHECK(mixed == doctest::Approx(std::sqrt(1800.0)));
	// between the mean and the longest
	CHECK(mixed > 40.0);
	CHECK(mixed < 50.0);
	// nothing to rule
	CHECK_FALSE(powerline::RulingSpan(std::span<double const>{}).has_value());
	CHECK_FALSE(powerline::RulingSpan(std::array{40.0, 0.0}).has_value());
	CHECK_FALSE(powerline::RulingSpan(std::array{40.0, -5.0}).has_value());
	CHECK_FALSE(powerline::RulingSpan(std::array{40.0, std::numeric_limits<double>::quiet_NaN()}).has_value());
	CHECK_FALSE(powerline::RulingSpan(std::array{40.0, std::numeric_limits<double>::infinity()}).has_value());
}

TEST_CASE("power line span: the least clearance is the sag under the supports over level ground, less over a slope")
{
	auto const catalogue{realCatalogue()};
	auto const &wire{*catalogue.FindConductor("AsXSn4x70")};
	auto const parameter{powerline::CatenaryParameter(wire, powerline::StressAt(wire, 50.0, 40.0))};
	auto const sag{powerline::MidSag(50.0, 0.0, parameter)};
	REQUIRE(sag.has_value());
	// level supports 8 m over level ground: the lowest point is in the middle, the sag below them
	auto const level{powerline::LeastClearance(50.0, 0.0, parameter, -8.0, -8.0)};
	REQUIRE(level.has_value());
	CHECK(*level == doctest::Approx(8.0 - *sag).epsilon(1e-9));
	// the ground rising toward the second pole only takes the clearance away
	auto const slope{powerline::LeastClearance(50.0, 0.0, parameter, -8.0, -6.0)};
	REQUIRE(slope.has_value());
	CHECK(*slope < *level);
	CHECK(*slope > 6.0 - *sag);
	// a longer span sags more, so it clears the ground less
	auto const longer{powerline::CatenaryParameter(wire, powerline::StressAt(wire, 90.0, 40.0))};
	CHECK(*powerline::LeastClearance(90.0, 0.0, longer, -8.0, -8.0) < *level);
	// a span that doesn't hang has none
	CHECK_FALSE(powerline::LeastClearance(0.0, 0.0, parameter, -8.0, -8.0).has_value());
}

TEST_CASE("power line span: a conductor is checked bare, and under its ice where the catalogue gives it a load")
{
	auto const catalogue{realCatalogue()};
	auto const &bundle{*catalogue.FindConductor("AsXSn4x70")};
	auto const &bare{*catalogue.FindConductor("AFL-6_50")};
	REQUIRE(bundle.referenceLoad == doctest::Approx(1.0));
	REQUIRE(bare.referenceLoad > 1.0);
	auto const plain{powerline::WireStates(bundle, 40.0)};
	REQUIRE(plain.size() == 1);
	CHECK(plain[0].temperature == doctest::Approx(40.0));
	CHECK(plain[0].load == doctest::Approx(1.0));
	auto const iced{powerline::WireStates(bare, 40.0)};
	REQUIRE(iced.size() == 2);
	CHECK(iced[1].temperature == doctest::Approx(-5.0));
	CHECK(iced[1].load == doctest::Approx(bare.referenceLoad));
	// the clearance in a state is that of the curve the conductor hangs in then
	auto const parameter{powerline::CatenaryParameter(bare, powerline::StressAt(bare, 50.0, -5.0, bare.referenceLoad), bare.referenceLoad)};
	CHECK(powerline::ClearanceIn(bare, 50.0, iced[1], 50.0, 0.0, -8.0, -8.0).value() == doctest::Approx(powerline::LeastClearance(50.0, 0.0, parameter, -8.0, -8.0).value()));
	// the greatest pull: the cold one, or the iced one where that pulls more
	for (auto const *wire : {&bundle, &bare})
	{
		INFO(wire->info.code);
		auto const cold{powerline::TensionOf(*wire, powerline::StressAt(*wire, 40.0, -25.0))};
		auto const ice{powerline::TensionOf(*wire, powerline::StressAt(*wire, 40.0, -5.0, wire->referenceLoad))};
		CHECK(powerline::GreatestTension(*wire, 40.0, -25.0) == doctest::Approx(std::max(cold, ice)));
	}
}

TEST_CASE("power line span: the height of the conductor along its span is on its curve")
{
	powerline::Conductor wire;
	auto const catalogue{realCatalogue()};
	wire = *catalogue.FindConductor("AFL-6_240");
	powerline::WireState const warm{40.0, 1.0};
	auto const parameter{powerline::CatenaryParameter(wire, powerline::StressAt(wire, 300.0, 40.0))};
	CHECK(*powerline::HeightIn(wire, 300.0, warm, 300.0, 4.0, 0.0) == doctest::Approx(0.0));
	CHECK(*powerline::HeightIn(wire, 300.0, warm, 300.0, 4.0, 300.0) == doctest::Approx(4.0));
	CHECK(*powerline::HeightIn(wire, 300.0, warm, 300.0, 4.0, 150.0) == doctest::Approx(2.0 - *powerline::MidSag(300.0, 4.0, parameter)));
	CHECK_FALSE(powerline::HeightIn(wire, 300.0, warm, 0.0, 4.0, 0.0).has_value());
}

TEST_CASE("power line span: a round pole bears its force every way, a ZN pole the weaker way it is pulled")
{
	auto const pi{std::numbers::pi};
	// 4 kN at the end of a line, fixed at 8 m, the strength given at 8 m
	std::array const end{powerline::Pull{1.0, 0.0, 4000.0, 8.0}};
	auto const round{powerline::BendingOf(end, powerline::PoleStrength{5000.0, 5000.0, 8.0, true}, 0.0)};
	REQUIRE(round.has_value());
	CHECK(round->force == doctest::Approx(4000.0));
	CHECK(round->bears == doctest::Approx(5000.0));
	// fixed lower than the strength is given at: less of the force
	CHECK(powerline::BendingOf(end, powerline::PoleStrength{5000.0, 5000.0, 10.0, true}, 0.0)->force == doctest::Approx(3200.0));
	// a ZN pole along the line bears its force along it
	powerline::PoleStrength const zn{6000.0, 3000.0, 8.0, false};
	auto const along{powerline::BendingOf(end, zn, 0.0)};
	CHECK(along->force == doctest::Approx(4000.0));
	CHECK(along->bears == doctest::Approx(6000.0));
	// turned across the line, only the weaker force across
	auto const across{powerline::BendingOf(end, zn, 90.0)};
	CHECK(across->force == doctest::Approx(4000.0));
	CHECK(across->bears == doctest::Approx(3000.0));
	// pulled at 45 degrees: each axis takes its part, the one nearer its limit counts
	std::array const corner{powerline::Pull{std::cos(pi / 4.0), std::sin(pi / 4.0), 4000.0, 8.0}};
	auto const halfway{powerline::BendingOf(corner, zn, 0.0)};
	CHECK(halfway->force == doctest::Approx(4000.0 / std::numbers::sqrt2));
	CHECK(halfway->bears == doctest::Approx(3000.0));
	// no strength given: nothing to say
	CHECK_FALSE(powerline::BendingOf(end, powerline::PoleStrength{}, 0.0).has_value());
	CHECK_FALSE(powerline::BendingOf(end, powerline::PoleStrength{5000.0, 5000.0, 0.0, true}, 0.0).has_value());
}
