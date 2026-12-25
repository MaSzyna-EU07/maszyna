#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_lattice.h"
#include "world/powerline_model.h"
#include "world/powerline_run.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string_view>
#include <vector>

// a line from pole to pole (world/powerline_run.h): the fixings its conductors go on to, and what it asks of the poles

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

// the tower standing at Foot, turned by Yaw
powerline::RunPole standing(powerline::Catalog const &Catalogue, std::string_view const Code, glm::dvec3 const &Foot, double const Yaw)
{
	auto const *const tower{Catalogue.FindLattice(Code)};
	REQUIRE(tower != nullptr);
	powerline::RunPole pole{tower, {}};
	auto const turn{powerline::PoleTurn(Yaw, glm::dvec2{0.0})};
	for (auto const &fixing : powerline::LatticeFixings(*tower))
		pole.fixings.push_back(Foot + glm::dvec3{turn * glm::dvec4{fixing.position, 1.0}});
	return pole;
}

} // namespace

TEST_CASE("power line run: between towers each conductor goes on to its own phase or earth wire, not to the nearest fixing")
{
	auto const catalogue{realCatalogue()};
	auto const from{standing(catalogue, "C3-M1-10,2", glm::dvec3{0.0}, 0.0)};
	auto const to{standing(catalogue, "C3-P-22", {250.0, 6.0, 0.0}, 10.0)};
	auto const ends{powerline::SpanEnds(from, to)};
	REQUIRE(ends.size() == from.fixings.size());
	for (std::size_t i = 0; i < ends.size(); ++i)
	{
		CHECK(ends[i].from == from.fixings[i]);
		CHECK(ends[i].to == to.fixings[i]);
		CHECK(ends[i].earth == (i >= 6));
		CHECK(powerline::GoesOnTo(ends, from.fixings[i]) == to.fixings[i]);
		CHECK(powerline::IsEarthWire(from, from.fixings[i]) == (i >= 6));
	}
	// a tower and another pole, two voltages, a pole without fixings
	powerline::RunPole const pole{nullptr, {{100.0, 8.0, 0.5}, {100.0, 8.0, -0.5}}};
	CHECK(powerline::SpanEnds(from, pole).empty());
	CHECK(powerline::SpanEnds(pole, from).empty());
	CHECK(powerline::SpanEnds(from, standing(catalogue, "H52-P-26,5", {250.0, 0.0, 0.0}, 0.0)).empty());
	CHECK(powerline::SpanEnds(pole, {}).empty());
	CHECK_FALSE(powerline::IsEarthWire(pole, pole.fixings.front()));
}

TEST_CASE("power line run: between other poles each conductor goes on to the nearest fixing")
{
	powerline::RunPole const from{nullptr, {{0.0, 8.0, 0.5}, {0.0, 8.0, -0.5}}};
	powerline::RunPole const to{nullptr, {{40.0, 8.0, -0.6}, {40.0, 8.0, 0.6}}};
	auto const ends{powerline::SpanEnds(from, to)};
	REQUIRE(ends.size() == 2);
	CHECK(ends[0].to == to.fixings[1]);
	CHECK(ends[1].to == to.fixings[0]);
	CHECK_FALSE(ends[0].earth);
}

TEST_CASE("power line run: the wires of the bundles stay on their fixings as the tower is turned")
{
	auto const catalogue{realCatalogue()};
	auto const before{standing(catalogue, "E33-P-36,5", {10.0, 0.0, 20.0}, 0.0)};
	auto const now{standing(catalogue, "E33-P-36,5", {10.0, 0.0, 20.0}, 120.0)};
	auto astray{0};
	for (std::size_t i = 0; i < before.fixings.size(); ++i)
	{
		auto const &point{before.fixings[i]};
		CHECK(powerline::FollowedFixing(before.fixings, now, point) == now.fixings[i]);
		auto const nearest{std::ranges::min_element(now.fixings, {}, [&point](glm::dvec3 const &Each) { return glm::distance(Each, point); })};
		astray += *nearest != now.fixings[i] ? 1 : 0;
	}
	// what the nearest fixing would have done
	CHECK(astray > 0);
	// another tower, of other fixings, and a pole which isn't one
	CHECK_FALSE(powerline::FollowedFixing(before.fixings, standing(catalogue, "Y52-P-29", glm::dvec3{0.0}, 0.0), before.fixings.front()).has_value());
	CHECK_FALSE(powerline::FollowedFixing(before.fixings, {nullptr, before.fixings}, before.fixings.front()).has_value());
	CHECK_FALSE(powerline::FollowedFixing({}, {now.tower, {}}, glm::dvec3{0.0}).has_value());
}

TEST_CASE("power line run: the height over the ground by the voltage, the kind of the conductor without a tower")
{
	auto const catalogue{realCatalogue()};
	auto const &bare{*catalogue.FindConductor("AFL-6_70")};
	auto const &bundle{*catalogue.FindConductor("AsXSn2x16")};
	CHECK(powerline::GroundClearance(catalogue, bundle, nullptr) == doctest::Approx(5.0));
	CHECK(powerline::GroundClearance(catalogue, bare, nullptr) == doctest::Approx(5.10));
	CHECK(powerline::GroundClearance(catalogue, bare, catalogue.FindLattice("B2-P-14")) == doctest::Approx(5.74));
	CHECK(powerline::GroundClearance(catalogue, bare, catalogue.FindLattice("H52-P-26,5")) == doctest::Approx(6.47));
	CHECK(powerline::GroundClearance(catalogue, bare, catalogue.FindLattice("Y52-P-29")) == doctest::Approx(7.67));
	CHECK(powerline::GroundClearance({}, bare, nullptr) == doctest::Approx(5.0));
	// without the heights of the catalogue the rule they follow, to the centimetre they're rounded up to
	for (auto const *code : {"B2-P-14", "H52-P-26,5", "Y52-P-29"})
	{
		auto const *const tower{catalogue.FindLattice(code)};
		CHECK(std::abs(powerline::GroundClearance({}, bare, tower) - powerline::GroundClearance(catalogue, bare, tower)) < 0.01);
	}
}

TEST_CASE("power line run: a suspension tower is told of at the ends and the turns of a line, where there are tension towers")
{
	auto const catalogue{realCatalogue()};
	CHECK(powerline::TurnOf({0.0, 0.0, 0.0}, {100.0, 5.0, 0.0}, {200.0, 0.0, 0.0}) == doctest::Approx(0.0));
	CHECK(powerline::TurnOf({0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}, {100.0, 0.0, -50.0}) == doctest::Approx(90.0));
	CHECK(powerline::TurnOf({0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}, {0.0, 0.0, 0.0}) == doctest::Approx(180.0));
	auto const &suspension{*catalogue.FindLattice("B2-P-14")};
	auto const &tension{*catalogue.FindLattice("B2-M3-10")};
	CHECK(powerline::WantsTensionTower(catalogue, suspension, std::nullopt));
	CHECK(powerline::WantsTensionTower(catalogue, suspension, 20.0));
	CHECK_FALSE(powerline::WantsTensionTower(catalogue, suspension, 2.0));
	CHECK_FALSE(powerline::WantsTensionTower(catalogue, tension, std::nullopt));
	CHECK_FALSE(powerline::WantsTensionTower(catalogue, tension, 60.0));
	// straight on over towers whose first phases are to different sides of the axis: by the poles no turn, however short the spans
	CHECK(powerline::LeastTurn({{0.0, 0.0, 0.0}}, {50.0, 0.0, 0.0}, {100.0, 0.0, 0.0}) == doctest::Approx(0.0));
	// a line going on from the tower to another one: the straightest way counts, none is an end
	CHECK(powerline::LeastTurn({{100.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}, {50.0, 0.0, 0.0}, {100.0, 0.0, 0.0}) == doctest::Approx(0.0));
	CHECK_FALSE(powerline::LeastTurn({}, {50.0, 0.0, 0.0}, {100.0, 0.0, 0.0}).has_value());
	// no tension tower of 220 kV to put there
	CHECK_FALSE(powerline::WantsTensionTower(catalogue, *catalogue.FindLattice("H52-P-26,5"), std::nullopt));
}
