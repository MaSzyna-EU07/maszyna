#include "stdafx.h"

#include "doctest.h"

#include "editor/editorVerge.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <iterator>
#include <map>
#include <numbers>
#include <numeric>
#include <tuple>
#include <utility>
#include <vector>

// the zones of the verge beside a track bed (editor/editorVerge.cpp)

namespace
{

double constexpr halfWidth{3.0};

track_bed::Axis axisOf(std::vector<glm::dvec2> const &points, double const step = 5.0)
{
	std::vector<track_bed::AxisPoint> made;
	for (auto const &point : points)
		made.emplace_back(point, 10.0, halfWidth);
	return track_bed::Resampled(made, step);
}

// along +x from the origin: the right is +z
track_bed::Axis straight(double const length, double const z = 0.0)
{
	return axisOf({{0.0, z}, {length, z}});
}

// a quarter of a circle about the origin, from (radius, 0) to (0, radius): the centre lies on its right
track_bed::Axis bend(double const radius)
{
	std::vector<glm::dvec2> points;
	for (int i = 0; i <= 90; ++i)
	{
		auto const angle{i * std::numbers::pi / 180.0};
		points.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
	}
	return axisOf(points, 1.0);
}

verge::Zone zoneOf(double const width, double const feather)
{
	verge::Zone zone;
	zone.width = width;
	zone.feather = feather;
	return zone;
}

verge::Zone bushes(double const width, double const density, double const spacing)
{
	auto zone{zoneOf(width, 0.0)};
	zone.density = density;
	zone.spacing = spacing;
	return zone;
}

verge::Section wholeOf(track_bed::Axis const &line)
{
	verge::Section section;
	section.to = line.station.back();
	return section;
}

verge::Strip stripOf(track_bed::Axis const &line, std::vector<verge::Zone> const &zones, std::uint32_t const seed = 7)
{
	return {line, {line}, wholeOf(line), zones, seed};
}

double sumOf(std::vector<double> const &shares)
{
	return std::accumulate(shares.begin(), shares.end(), 0.0);
}

double closestPair(std::vector<verge::Plant> const &plants)
{
	auto least{std::numeric_limits<double>::max()};
	for (std::size_t i = 0; i < plants.size(); ++i)
		for (std::size_t j = i + 1; j < plants.size(); ++j)
			least = std::min(least, glm::distance(plants[i].at, plants[j].at));
	return least;
}

using Key = std::tuple<std::size_t, std::int64_t, std::int64_t, int>;

std::map<Key, glm::dvec2> byKey(std::vector<verge::Plant> const &plants)
{
	std::map<Key, glm::dvec2> result;
	for (auto const &plant : plants)
		result.try_emplace(Key{plant.zone, plant.cellX, plant.cellZ, plant.candidate}, plant.at);
	return result;
}

} // namespace

TEST_CASE("verge: the zones lie side by side from the edge of the track bed")
{
	auto const line{straight(100.0)};
	auto const strip{stripOf(line, {zoneOf(1.5, 0.0), zoneOf(4.5, 0.0), zoneOf(9.0, 0.0)})};
	CHECK(strip.Reach() == doctest::Approx(15.0));
	CHECK(strip.Shares({50.0, halfWidth - 0.1}).empty()); // on the bed
	CHECK(strip.Shares({50.0, halfWidth + 1.0}) == std::vector{1.0, 0.0, 0.0});
	CHECK(strip.Shares({50.0, -halfWidth - 3.0}) == std::vector{0.0, 1.0, 0.0}); // as on the left
	CHECK(strip.Shares({50.0, halfWidth + 14.0}) == std::vector{0.0, 0.0, 1.0});
	CHECK(strip.Shares({50.0, halfWidth + 15.1}).empty());
	CHECK(strip.Shares({-0.1, halfWidth + 1.0}).empty()); // past the ends of the line
	CHECK(strip.Shares({100.1, halfWidth + 1.0}).empty());
}

TEST_CASE("verge: a transition is even at the border, and the shares never add up to more than the ground")
{
	auto const line{straight(100.0)};
	auto const strip{stripOf(line, {zoneOf(2.0, 1.0), zoneOf(4.0, 2.0)})};
	auto const border{strip.Shares({50.0, halfWidth + 2.0})};
	REQUIRE(border.size() == 2);
	CHECK(border[0] == doctest::Approx(0.5));
	CHECK(border[1] == doctest::Approx(0.5));
	// the last zone fades out into the ground
	CHECK(sumOf(strip.Shares({50.0, halfWidth + 6.0})) == doctest::Approx(0.5));

	// borders which wander over each other and wide transitions
	auto wild{zoneOf(1.0, 3.0)};
	wild.noise = 4.0;
	auto const mixed{stripOf(line, {wild, wild, wild})};
	for (int i = 0; i < 2000; ++i)
	{
		auto const shares{mixed.Shares({5.0 + i * 0.04, halfWidth + 0.01 + (i % 97) * 0.1})};
		CHECK(std::ranges::all_of(shares, [](double const share) { return share >= 0.0; }));
		CHECK(sumOf(shares) <= 1.0 + 1e-9);
	}
}

TEST_CASE("verge: painted one after another, every zone ends up with its share")
{
	std::vector const shares{0.2, 0.3, 0.1, 0.25};
	std::vector const painted{true, true, false, true};
	std::vector<double> weights(shares.size(), 0.0);
	for (std::size_t zone = 0; zone < shares.size(); ++zone)
	{
		auto const amount{verge::PaintAmount(shares, painted, zone)};
		for (auto &weight : weights)
			weight *= 1.0 - amount;
		weights[zone] += amount;
	}
	for (std::size_t zone = 0; zone < shares.size(); ++zone)
		CHECK(weights[zone] == doctest::Approx(painted[zone] ? shares[zone] : 0.0));
	CHECK(verge::PaintAmount({}, painted, 0) == 0.0); // where the strip doesn't reach
	CHECK(verge::PaintAmount({0.0, 1.0}, {true, true}, 0) == 0.0);
}

TEST_CASE("verge: on a bend the place, the side and the distance go by the axis")
{
	double constexpr radius{200.0};
	auto const line{bend(radius)};
	auto const strip{stripOf(line, {zoneOf(10.0, 0.0)})};
	auto const middle{std::numbers::pi / 4.0};
	for (auto const &[distance, side] : {std::pair{radius - halfWidth - 4.0, 0}, std::pair{radius + halfWidth + 4.0, 1}})
	{
		auto const spot{strip.At({distance * std::cos(middle), distance * std::sin(middle)})};
		REQUIRE(spot.has_value());
		CHECK(spot->side == side);
		CHECK(spot->outside == doctest::Approx(4.0).epsilon(0.01));
		CHECK(spot->station == doctest::Approx(radius * middle).epsilon(0.001));
	}
}

TEST_CASE("verge: the bed of a track beside stays free, the zones go on from its outer edge")
{
	auto const line{straight(100.0)};
	verge::Strip const strip{line, {line, straight(100.0, 8.0)}, wholeOf(line), {zoneOf(1.5, 0.0), zoneOf(5.0, 0.0)}, 7};
	CHECK_FALSE(strip.At({50.0, 8.0}).has_value()); // on the other track
	CHECK_FALSE(strip.At({50.0, 10.9}).has_value());
	CHECK(strip.Shares({50.0, 4.0}) == std::vector{1.0, 0.0}); // between the tracks
	CHECK(strip.Shares({50.0, 12.0}) == std::vector{1.0, 0.0});
	CHECK(strip.Shares({50.0, 14.0}) == std::vector{0.0, 1.0});
	CHECK(strip.Shares({50.0, -4.0}) == std::vector{1.0, 0.0}); // the side with no track beside
}

TEST_CASE("verge: the axis between two tracks only measures, and a place too far from it or with no bed by it is left")
{
	auto const line{straight(100.0)};
	auto section{wholeOf(line)};
	section.across = 12.0;
	verge::Strip const strip{line, {straight(100.0, 2.0), straight(50.0, -2.0)}, section, {zoneOf(20.0, 0.0)}, 7};
	CHECK_FALSE(strip.At({25.0, 0.0}).has_value()); // on the beds
	auto const right{strip.At({25.0, 6.0})};
	REQUIRE(right.has_value());
	CHECK(right->outside == doctest::Approx(1.0));
	CHECK(right->side == 0);
	CHECK(strip.At({25.0, 11.9}).has_value());
	CHECK_FALSE(strip.At({25.0, 12.1}).has_value());
	CHECK_FALSE(verge::Strip(line, {}, section, {zoneOf(20.0, 0.0)}, 7).At({25.0, 6.0}).has_value()); // as over a bridge
}

TEST_CASE("verge: a section takes its part of the line and its side, two which meet leave no gap")
{
	auto const line{straight(200.0)};
	verge::Section first;
	first.to = 100.0;
	first.sides = {true, false};
	auto second{first};
	second.from = 100.0;
	second.to = 200.0;
	verge::Strip const before{line, {line}, first, {zoneOf(10.0, 0.0)}, 1};
	verge::Strip const after{line, {line}, second, {zoneOf(10.0, 0.0)}, 2};
	for (int i = 0; i < 4000; ++i)
	{
		glm::dvec2 const place{0.02 + i * 0.05, halfWidth + 0.05 + (i % 89) * 0.1};
		auto const inFirst{before.At(place).has_value()};
		CHECK(inFirst != after.At(place).has_value()); // no gap, nothing twice
		CHECK(inFirst == (place.x < 100.0));
		CHECK_FALSE(before.At({place.x, -place.y}).has_value());
	}
}

TEST_CASE("verge: the models keep their spacing and their density, and stay in their zone")
{
	auto const line{straight(400.0)};
	auto const strip{stripOf(line, {zoneOf(2.0, 0.0), bushes(20.0, 6.0, 1.5)})};
	auto const plants{strip.Plants({0.0, 0.0}, {400.0, 30.0})};
	CHECK(plants.size() == doctest::Approx(400.0 * 20.0 / 100.0 * 6.0).epsilon(0.12));
	CHECK(closestPair(plants) >= 1.5);
	for (auto const &plant : plants)
	{
		CHECK(plant.zone == 1);
		CHECK(plant.at.y >= halfWidth + 2.0);
		CHECK(plant.at.y <= halfWidth + 22.0);
		for (auto const drawn : {plant.pick, plant.turn, plant.size})
		{
			CHECK(drawn >= 0.0);
			CHECK(drawn < 1.0);
		}
	}
	// more than can stand so far apart: as many as can
	auto const thick{stripOf(line, {bushes(20.0, 1000.0, 2.0)}).Plants({0.0, 0.0}, {400.0, 30.0})};
	CHECK(thick.size() == doctest::Approx(verge::MostDensity(2.0) * 80.0).epsilon(0.12));
	CHECK(closestPair(thick) >= 2.0);
}

TEST_CASE("verge: the models come out the same however the ground is split, and again with the same seed")
{
	auto const line{bend(150.0)};
	std::vector const zones{bushes(5.0, 10.0, 1.0), bushes(10.0, 3.0, 2.5)};
	auto const strip{stripOf(line, zones)};
	auto const whole{byKey(strip.Plants({-20.0, -20.0}, {180.0, 180.0}))};
	REQUIRE(whole.size() > 100);
	std::vector<verge::Plant> pieces;
	for (int z = 0; z < 4; ++z)
		for (int x = 0; x < 4; ++x)
			std::ranges::copy(strip.Plants({-20.0 + x * 50.0, -20.0 + z * 50.0}, {30.0 + x * 50.0, 30.0 + z * 50.0}), std::back_inserter(pieces));
	CHECK(pieces.size() == whole.size()); // none twice
	CHECK(byKey(pieces) == whole);
	CHECK(byKey(stripOf(line, zones).Plants({-20.0, -20.0}, {180.0, 180.0})) == whole);
	CHECK(byKey(stripOf(line, zones, 8).Plants({-20.0, -20.0}, {180.0, 180.0})) != whole);
}

TEST_CASE("verge: a change of the recipe leaves the models it doesn't concern where they are")
{
	auto const line{straight(300.0)};
	auto const at = [&line](std::vector<verge::Zone> const &zones, verge::Section const &section) {
		return byKey(verge::Strip{line, {line}, section, zones, 7}.Plants({0.0, 0.0}, {300.0, 40.0}));
	};
	auto const section{wholeOf(line)};
	auto const usual{at({bushes(15.0, 3.0, 2.0)}, section)};
	auto const denser{at({bushes(15.0, 5.0, 2.0)}, section)};
	CHECK(denser.size() > usual.size());
	// within a zone of the same growth all over the ones there stay, more come between them
	CHECK(std::ranges::includes(denser, usual, {}, [](auto const &item) { return item.first; }, [](auto const &item) { return item.first; }));

	auto shorter{section};
	shorter.to = 150.0;
	auto const half{at({bushes(15.0, 3.0, 2.0)}, shorter)};
	for (auto const &[key, place] : usual)
		if (place.x < 148.0) // farther from the new end than the spacing
			CHECK(half.contains(key));
}

TEST_CASE("verge: the clumps thin the plants out between them, never past the share of the zone")
{
	auto const line{straight(200.0)};
	auto zone{zoneOf(20.0, 0.0)};
	zone.clumps = 1.0;
	auto const strip{stripOf(line, {zone})};
	double least{1.0};
	double most{0.0};
	for (int i = 0; i < 4000; ++i)
	{
		auto const growth{strip.Growth(0, {0.5 + i * 0.049, halfWidth + 0.1 + (i % 83) * 0.2})};
		least = std::min(least, growth);
		most = std::max(most, growth);
	}
	CHECK(least < 0.05);
	CHECK(most > 0.95);
	CHECK(most <= 1.0);
	CHECK(strip.Growth(1, {50.0, halfWidth + 1.0}) == 0.0); // no such zone
}

TEST_CASE("verge: an axis with no length, no zones and settings which aren't numbers do no harm")
{
	auto const line{straight(50.0)};
	CHECK_FALSE(verge::Strip({}, {}, {}, {zoneOf(5.0, 0.0)}, 1).At({0.0, 4.0}).has_value());
	CHECK(stripOf(line, {}).Plants({0.0, 0.0}, {50.0, 20.0}).empty());

	auto const nan{std::numeric_limits<double>::quiet_NaN()};
	auto broken{bushes(5.0, 5.0, 0.0)};
	broken.noise = nan;
	broken.feather = nan;
	broken.clumps = std::numeric_limits<double>::infinity();
	auto const strip{stripOf(line, {broken})};
	CHECK(strip.Shares({25.0, halfWidth + 1.0}) == std::vector{1.0});
	for (auto const &plant : strip.Plants({0.0, 0.0}, {50.0, 20.0}))
		CHECK(std::isfinite(plant.at.x + plant.at.y));
}

TEST_CASE("verge: a place on the axis and the station of a place go one way and back")
{
	auto const axis{bend(100.0)};
	for (auto const station : {0.0, 12.3, 80.0, axis.station.back()})
		CHECK(verge::StationOf(axis, verge::PointAt(axis, station)) == doctest::Approx(station).epsilon(1e-6));
	CHECK(verge::PointAt(axis, -5.0) == axis.points.front());
	CHECK(glm::distance(verge::PointAt(axis, 1e6), axis.points.back()) < 1e-9);
	CHECK(verge::StationOf(straight(100.0), {40.0, 25.0}) == doctest::Approx(40.0));
	CHECK(verge::PointAt({}, 5.0) == glm::dvec2{0.0});
}

TEST_CASE("verge: a model stands in sight of a signal only off the lines from the driver to it")
{
	std::vector<verge::Sight> const sights{{{0.0, 5.0}, {{200.0, 0.0}, {100.0, 0.0}}}};
	CHECK(verge::InSight(sights, {50.0, 2.5}, 1.5)); // on the line from the nearer place
	CHECK(verge::InSight(sights, {100.0, 3.5}, 1.5)); // by the one from the farther
	CHECK_FALSE(verge::InSight(sights, {100.0, 4.5}, 1.5));
	CHECK_FALSE(verge::InSight(sights, {-2.0, 5.0}, 1.5)); // behind the signal
	CHECK_FALSE(verge::InSight({}, {50.0, 2.5}, 1.5));
	CHECK(verge::SightWanted("main") > verge::SightWanted("warning"));
	CHECK(verge::SightWanted("warning") > verge::SightWanted("shunt"));
}

TEST_CASE("verge: a section of a line which comes back beside itself is told from the rest of the line")
{
	// there and back 20 m apart, and a tail far away
	auto const line{axisOf({{0.0, 0.0}, {200.0, 0.0}, {200.0, 20.0}, {0.0, 20.0}, {-3000.0, 20.0}})};
	auto section{wholeOf(line)};
	section.from = 50.0;
	section.to = 150.0;
	verge::Strip const strip{line, {line}, section, {zoneOf(30.0, 0.0)}, 7};
	CHECK(strip.At({100.0, -6.0}).has_value());
	CHECK(strip.At({100.0, 6.0}).has_value()); // nearer the way there
	CHECK_FALSE(strip.At({100.0, 14.0}).has_value()); // nearer the way back, which isn't of the section
	CHECK_FALSE(strip.At({100.0, 26.0}).has_value());
	CHECK_FALSE(strip.At({-2000.0, 26.0}).has_value());
}

TEST_CASE("verge: the growth is the same with the shares worked out before")
{
	auto zone{zoneOf(20.0, 2.0)};
	zone.clumps = 0.7;
	auto const strip{stripOf(straight(100.0), {zoneOf(2.0, 1.0), zone})};
	for (int i = 0; i < 200; ++i)
	{
		glm::dvec2 const place{1.0 + i * 0.4, halfWidth + 0.1 * i};
		CHECK(strip.Growth(1, place) == strip.Growth(1, place, strip.Shares(place)));
	}
}
