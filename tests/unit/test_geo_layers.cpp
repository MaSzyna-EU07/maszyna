// What the tools lay from the objects of the topographic database: the lines joined (editor/editorGeoLines), the tracks as
// a map of railway lines (editor/editorRailSource), the roadways as roads (editor/editorRoadData) and the power lines with
// their poles (editor/editorPowerData).

#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "editor/editorBridgePlan.hpp"
#include "editor/editorGeoLines.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorPowerData.hpp"
#include "editor/editorRailData.hpp"
#include "editor/editorRailSource.hpp"
#include "editor/editorRoadData.hpp"
#include "editor/editorWaterPlan.hpp"

namespace
{

using Details = std::vector<std::pair<std::string, std::string>>;

geo_data::Feature lineOf(std::string Kind, std::vector<glm::dvec2> Points, Details About = {})
{
	geo_data::Feature feature;
	feature.kind = std::move(Kind);
	feature.details = std::move(About);
	feature.parts.push_back(std::move(Points));
	return feature;
}

// the length of a line of points [m]
double lengthOf(std::vector<glm::dvec2> const &Points)
{
	auto length{0.0};
	for (std::size_t i = 1; i < Points.size(); ++i)
		length += glm::distance(Points[i - 1], Points[i]);
	return length;
}

// the chains the Tracks make of the tracks of the database
std::vector<rail_data::chain> chainsOf(std::vector<geo_data::Feature> const &Tracks)
{
	rail_data::dataset data;
	std::string error;
	REQUIRE(rail_data::read_geojson(rail_source::GeoJson(Tracks), data, error));
	return rail_data::chains_of(data);
}

char const *const kMedium{"linia elektroenergetyczna średniego napięcia"};

} // namespace

TEST_CASE("geo layers: lines alike are joined where two of them meet, whichever way each was drawn")
{
	// three pieces of one line, the middle one drawn backwards and given last
	std::vector const pieces{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{200.0, 50.0}, {300.0, 50.0}}), lineOf("a", {{200.0, 50.0}, {100.0, 0.0}})};
	auto const joined{geo_data::JoinLines(pieces)};
	REQUIRE(joined.size() == 1);
	auto const &points{joined.front().parts.front()};
	REQUIRE(points.size() == 4);
	CHECK(points.front() == glm::dvec2{0.0, 0.0});
	CHECK(points[1] == glm::dvec2{100.0, 0.0});
	CHECK(points[2] == glm::dvec2{200.0, 50.0});
	CHECK(points.back() == glm::dvec2{300.0, 50.0});
	CHECK(joined.front().kind == "a");
	// the same pieces in the same order give the same line
	CHECK(geo_data::JoinLines(pieces).front().parts == joined.front().parts);
}

TEST_CASE("geo layers: lines aren't joined through a junction, nor where they differ")
{
	// three lines meeting at one point
	std::vector const junction{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{100.0, 0.0}, {200.0, 0.0}}), lineOf("a", {{100.0, 0.0}, {100.0, 100.0}})};
	CHECK(geo_data::JoinLines(junction).size() == 3);
	// two of different kinds, two of different details
	std::vector const kinds{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("b", {{100.0, 0.0}, {200.0, 0.0}})};
	CHECK(geo_data::JoinLines(kinds).size() == 2);
	std::vector const details{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}, {{"w", "5"}}), lineOf("a", {{100.0, 0.0}, {200.0, 0.0}}, {{"w", "6"}})};
	CHECK(geo_data::JoinLines(details).size() == 2);
	// ends a metre apart don't meet
	std::vector const apart{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{101.0, 0.0}, {200.0, 0.0}})};
	CHECK(geo_data::JoinLines(apart).size() == 2);
	// an object which isn't a line is left out
	geo_data::Feature empty;
	CHECK(geo_data::JoinLines(std::vector{empty}).empty());
}

TEST_CASE("geo layers: with a limit of the turn two lines that meet turning by more stay apart")
{
	constexpr double limit{30.0 * std::numbers::pi / 180.0};
	// two legs of a switch, the third leg not among the lines: they leave the point 10 degrees apart, so a line through
	// both would turn back by 170
	std::vector const legs{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{0.0, 0.0}, {98.5, 17.4}})};
	CHECK(geo_data::JoinLines(legs).size() == 1);
	CHECK(geo_data::JoinLines(legs, limit).size() == 2);
	// a line bending by 20 degrees where two of its pieces meet is still one, bending by 40 it's two
	std::vector const bend{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{100.0, 0.0}, {194.0, 34.2}})};
	CHECK(geo_data::JoinLines(bend, limit).size() == 1);
	std::vector const corner{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{176.6, 64.3}, {100.0, 0.0}})};
	CHECK(geo_data::JoinLines(corner, limit).size() == 2);
	CHECK(geo_data::JoinLines(corner).size() == 1);
}

TEST_CASE("geo layers: a ring of lines comes as one closed line")
{
	std::vector const ring{lineOf("a", {{0.0, 0.0}, {100.0, 0.0}}), lineOf("a", {{100.0, 0.0}, {100.0, 100.0}}), lineOf("a", {{100.0, 100.0}, {0.0, 0.0}})};
	auto const joined{geo_data::JoinLines(ring)};
	REQUIRE(joined.size() == 1);
	auto const &points{joined.front().parts.front()};
	REQUIRE(points.size() == 4);
	CHECK(points.front() == points.back());
}

TEST_CASE("geo layers: the detail of an object by its name")
{
	auto const line{lineOf("a", {{0.0, 0.0}, {1.0, 0.0}}, {{"numerLinii", "137"}})};
	CHECK(geo_data::DetailOf(line, "numerLinii") == "137");
	CHECK(geo_data::DetailOf(line, "numer").empty());
}

TEST_CASE("geo layers: the tracks become a map the Tracks read")
{
	// a line of two tracks in two objects parted by a bridge, and a siding with no number leaving it
	std::vector const tracks{
	    lineOf("tor szlakowy", {{0.0, 0.0}, {500.0, 0.0}}, {{"liczbaTorow", "2"}, {"rodzajTrakcji", "zelektryfikowana"}, {"numerLinii", "137"}, {"polozenie", "na powierzchni gruntu"}}),
	    lineOf("tor szlakowy", {{500.0, 0.0}, {900.0, 0.0}}, {{"liczbaTorow", "2"}, {"rodzajTrakcji", "zelektryfikowana"}, {"numerLinii", "137"}, {"polozenie", "ponad powierzchnią gruntu poziom 1"}}),
	    lineOf("bocznica", {{2000.0, 0.0}, {2000.0, 300.0}}, {{"liczbaTorow", "1"}, {"rodzajTrakcji", "niezelektryfikowana"}}),
	};
	rail_data::dataset data;
	std::string error;
	REQUIRE(rail_data::read_geojson(rail_source::GeoJson(tracks), data, error));
	REQUIRE(data.sections.size() == 2);
	CHECK(data.stations.empty());
	auto const &line{data.sections.front()};
	CHECK(line.about.line == "137");
	CHECK(line.about.tracks == 2);
	CHECK(line.about.electrified == 1);
	CHECK(line.about.speed == 0.0);
	REQUIRE(line.points.size() == 3);
	CHECK(line.points.back() == glm::dvec2{900.0, 0.0});
	auto const &siding{data.sections.back()};
	CHECK(siding.about.line == "bdot");
	CHECK(siding.about.tracks == 1);
	CHECK(siding.about.electrified == 0);
	// each is a chain of its own
	CHECK(rail_data::chains_of(data).size() == 2);
	// no tracks: a map with nothing in it, still one the Tracks read
	rail_data::dataset none;
	CHECK(rail_data::read_geojson(rail_source::GeoJson({}), none, error));
	CHECK(none.sections.empty());
}

TEST_CASE("geo layers: the two tracks of a passing loop stay two tracks, whole")
{
	// 600 m between the same two switches, 5 m apart; the tracks beyond the switches are of another kind, so they aren't
	// among these
	std::vector const loop{
	    lineOf("tor stacyjny", {{0.0, 0.0}, {600.0, 0.0}}, {{"liczbaTorow", "1"}}),
	    lineOf("tor stacyjny", {{0.0, 0.0}, {50.0, 5.0}, {550.0, 5.0}, {600.0, 0.0}}, {{"liczbaTorow", "1"}}),
	};
	auto const chains{chainsOf(loop)};
	REQUIRE(chains.size() == 2);
	CHECK(chains[0].name != chains[1].name);
	CHECK(chains[0].spikes + chains[1].spikes == 0);
	CHECK(lengthOf(chains[0].points) == doctest::Approx(600.0));
	CHECK(lengthOf(chains[1].points) == doctest::Approx(lengthOf(loop[1].parts.front())));
	// the same with the number of a railway line on both
	std::vector const numbered{
	    lineOf("tor stacyjny", {{0.0, 0.0}, {600.0, 0.0}}, {{"numerLinii", "137"}}),
	    lineOf("tor stacyjny", {{0.0, 0.0}, {50.0, 5.0}, {550.0, 5.0}, {600.0, 0.0}}, {{"numerLinii", "137"}}),
	};
	auto const lines{chainsOf(numbered)};
	REQUIRE(lines.size() == 2);
	CHECK(lines[0].spikes + lines[1].spikes == 0);
	CHECK(lengthOf(lines[0].points) + lengthOf(lines[1].points) == doctest::Approx(600.0 + lengthOf(numbered[1].parts.front())));
}

TEST_CASE("geo layers: two legs of a switch whose third leg is of another kind stay two tracks")
{
	// a siding running back beside the track it left; the track that goes on beyond the switch is of another kind
	std::vector const legs{
	    lineOf("bocznica", {{0.0, 0.0}, {400.0, 0.0}}),
	    lineOf("bocznica", {{0.0, 0.0}, {60.0, 5.0}, {300.0, 5.0}}),
	};
	auto const chains{chainsOf(legs)};
	REQUIRE(chains.size() == 2);
	CHECK(chains[0].spikes + chains[1].spikes == 0);
	CHECK(lengthOf(chains[0].points) + lengthOf(chains[1].points) == doctest::Approx(400.0 + lengthOf(legs[1].parts.front())));
}

TEST_CASE("geo layers: the file of the tracks is named by the question")
{
	geo_data::Box const box{{361250.0, 349000.0}, {361500.0, 349250.0}};
	CHECK(rail_source::FileName("tor szlakowy", box) == "bdot_torszlakowy_361250_349000_361500_349250.geojson");
	CHECK(rail_source::FileName("bocznica", box) == rail_source::FileName("bocznica", box));
	CHECK(rail_source::FileName("bocznica", box) != rail_source::FileName("tor szlakowy", box));
}

TEST_CASE("geo layers: the roadways become roads with the width of the database or of their class")
{
	std::vector const roadways{
	    lineOf("droga lokalna", {{0.0, 0.0}, {100.0, 0.0}}, {{"materialNawierzchni", "masa bitumiczna"}, {"szerokoscNawierzchni", "6.5"}, {"numerDrogi", "2908D"}}),
	    lineOf("droga lokalna", {{100.0, 0.0}, {200.0, 0.0}}, {{"materialNawierzchni", "masa bitumiczna"}, {"szerokoscNawierzchni", "6.5"}, {"numerDrogi", "2908D"}}),
	    lineOf("droga zbiorcza", {{0.0, 500.0}, {100.0, 500.0}}, {{"materialNawierzchni", "masa bitumiczna"}, {"polozenie", "ponad powierzchnią gruntu poziom 1"}}),
	    lineOf("droga wewnętrzna", {{0.0, 900.0}, {100.0, 900.0}}, {{"materialNawierzchni", "grunt naturalny"}}),
	    lineOf("droga dojazdowa", {{0.0, 1300.0}, {100.0, 1300.0}}, {{"materialNawierzchni", "kostka kamienna"}, {"szerokoscNawierzchni", "3.0"}}),
	    lineOf("", {{0.0, 1700.0}, {100.0, 1700.0}}),
	};
	auto const roads{road_data::RoadsOf(roadways)};
	REQUIRE(roads.size() == 4);
	CHECK(roads[0].roadClass == "droga lokalna");
	CHECK(roads[0].number == "2908D");
	CHECK(roads[0].axis.size() == 3);
	CHECK(roads[0].paved);
	CHECK(roads[0].widthKnown);
	CHECK(roads[0].width == 6.5);
	CHECK(roads[0].lanes == 2);
	CHECK_FALSE(roads[0].raised);
	// no width in the database: the one of the class
	CHECK_FALSE(roads[1].widthKnown);
	CHECK(roads[1].width == 6.0);
	CHECK(roads[1].raised);
	// a dirt road
	CHECK_FALSE(roads[2].paved);
	CHECK(roads[2].width == 3.0);
	CHECK(roads[2].lanes == 1);
	// a paved one too narrow for two lanes
	CHECK(roads[3].paved);
	CHECK(roads[3].lanes == 1);
}

TEST_CASE("geo layers: the surfaces and the usual widths")
{
	CHECK(road_data::Paved("masa bitumiczna"));
	CHECK(road_data::Paved("bruk"));
	CHECK_FALSE(road_data::Paved("żwir"));
	CHECK_FALSE(road_data::Paved("tłuczeń"));
	CHECK(road_data::UsualWidth("autostrada", true) == 7.0);
	CHECK(road_data::UsualWidth("droga ekspresowa", true) == 7.0);
	CHECK(road_data::UsualWidth("droga dojazdowa", true) == 5.0);
	CHECK(road_data::UsualWidth("droga wewnętrzna", true) == 3.5);
	CHECK(road_data::UsualWidth("droga główna", false) == 3.0);
}

TEST_CASE("geo layers: the power lines by their voltage")
{
	using enum power_data::Voltage;
	CHECK(power_data::VoltageOf(kMedium) == medium);
	CHECK(power_data::VoltageOf("linia elektroenergetyczna wysokiego napięcia") == high);
	CHECK(power_data::VoltageOf("linia elektroenergetyczna najwyższego napięcia") == highest);
	CHECK_FALSE(power_data::VoltageOf("linia telekomunikacyjna").has_value());
	CHECK(power_data::UsualSpan(medium) < power_data::UsualSpan(high));
	std::vector const lines{lineOf(kMedium, {{0.0, 0.0}, {300.0, 0.0}}), lineOf(kMedium, {{300.0, 0.0}, {300.0, 400.0}}), lineOf("linia telekomunikacyjna", {{0.0, 900.0}, {100.0, 900.0}})};
	auto const made{power_data::LinesOf(lines)};
	REQUIRE(made.size() == 1);
	CHECK(made.front().voltage == medium);
	CHECK(made.front().points.size() == 3);
}

TEST_CASE("geo layers: the poles stand at the ends and the bends of a line and evenly between")
{
	// 300 m east, a point on the way where the line goes straight on, then 250 m north
	power_data::Line const line{power_data::Voltage::medium, {{0.0, 0.0}, {120.0, 0.0}, {300.0, 0.0}, {300.0, 250.0}}};
	auto const poles{power_data::Poles(line, 100.0)};
	// 3 spans of 100 m, then 3 of 83.3 m
	REQUIRE(poles.size() == 7);
	CHECK(poles[0] == glm::dvec2{0.0, 0.0});
	CHECK(poles[1].x == doctest::Approx(100.0));
	CHECK(poles[2].x == doctest::Approx(200.0));
	CHECK(poles[3] == glm::dvec2{300.0, 0.0});
	CHECK(poles[4].y == doctest::Approx(250.0 / 3.0));
	CHECK(poles[6] == glm::dvec2{300.0, 250.0});
	// no pole stands at the point passed straight on
	for (auto const &pole : poles)
		CHECK(pole != glm::dvec2{120.0, 0.0});
	// a line shorter than the span: its two ends
	CHECK(power_data::Poles({power_data::Voltage::medium, {{0.0, 0.0}, {60.0, 0.0}}}, 100.0).size() == 2);
	// nothing of a line of one point, nor for a span which isn't one
	CHECK(power_data::Poles({power_data::Voltage::medium, {{0.0, 0.0}}}, 100.0).empty());
	CHECK(power_data::Poles(line, 0.0).empty());
}

TEST_CASE("geo data: the places along a line are even, round its bends and from one line to the next")
{
	auto const places{geo_data::PlacesAlong({{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}}, 4.0)};
	REQUIRE(places.size() == 5);
	CHECK(places[0].x == doctest::Approx(2.0));
	CHECK(places[2].x == doctest::Approx(10.0));
	CHECK(places[2].y == doctest::Approx(0.0));
	CHECK(places[4].y == doctest::Approx(8.0));
	// the last place of one line and the first one of the next are as far apart as the others
	auto const next{geo_data::PlacesAlong({{10.0, 10.0}, {10.0, 10.0}, {10.0, 22.0}}, 4.0)};
	REQUIRE(next.size() == 3);
	CHECK(glm::distance(places[4], next[0]) == doctest::Approx(4.0));
	CHECK(geo_data::PlacesAlong({{0.0, 0.0}, {1.0, 0.0}}, 4.0).empty());
	CHECK(geo_data::PlacesAlong({{0.0, 0.0}, {1.0, 0.0}}, 0.0).empty());
	CHECK(geo_data::PlacesAlong({}, 4.0).empty());
}

TEST_CASE("geo data: the places of a clump are round its point, none much nearer to another than the step")
{
	CHECK(geo_data::PlacesRound({5.0, 6.0}, 1, 2.0, 1.0) == std::vector{glm::dvec2{5.0, 6.0}});
	CHECK(geo_data::PlacesRound({5.0, 6.0}, 0, 2.0, 1.0).empty());
	for (std::size_t const count : {2, 5, 12, 40})
	{
		auto const places{geo_data::PlacesRound({5.0, 6.0}, count, 2.0, 1.0)};
		REQUIRE(places.size() == count);
		auto nearest{100.0};
		for (std::size_t i = 0; i < count; ++i)
		{
			CHECK(glm::distance(places[i], glm::dvec2{5.0, 6.0}) <= 2.0 * std::sqrt(static_cast<double>(count)));
			for (std::size_t j = i + 1; j < count; ++j)
				nearest = std::min(nearest, glm::distance(places[i], places[j]));
		}
		CHECK(nearest > 1.5);
		CHECK(nearest < 3.0);
	}
}

TEST_CASE("geo data: the rows of an area go along its longer side, outside its holes, and on from one part of it to the next")
{
	// 40 x 20 m turned by 30 degrees, with one of its longer sides in two pieces
	auto const turn{std::numbers::pi / 6.0};
	glm::dvec2 const along{std::cos(turn), std::sin(turn)};
	glm::dvec2 const across{-along.y, along.x};
	glm::dvec2 const corner{300000.0, 350000.0};
	std::vector const ring{corner, corner + 15.0 * along, corner + 40.0 * along, corner + 40.0 * along + 20.0 * across, corner + 20.0 * across, corner};
	auto const found{geo_data::RowTurn(ring)};
	CHECK(std::abs(std::sin(found - turn)) == doctest::Approx(0.0).epsilon(1e-6));
	auto const lengthOf = [](std::vector<std::vector<glm::dvec2>> const &Rows) {
		double length{0.0};
		for (auto const &row : Rows)
			length += glm::distance(row.front(), row.back());
		return length;
	};
	auto const rows{geo_data::RowsWithin({ring}, turn, 4.0)};
	REQUIRE(rows.size() == 5);
	CHECK(lengthOf(rows) == doctest::Approx(200.0));
	CHECK(std::abs(glm::dot(rows[1].front() - rows[0].front(), across)) == doctest::Approx(4.0));
	// a hole across the middle of it
	auto const at = [&corner, &along, &across](double const X, double const Y) { return corner + X * along + Y * across; };
	std::vector const hole{at(10.0, 0.5), at(10.0, 19.5), at(20.0, 19.5), at(20.0, 0.5), at(10.0, 0.5)};
	CHECK(lengthOf(geo_data::RowsWithin({ring, hole}, turn, 1.0)) == doctest::Approx(20.0 * 40.0 - 19.0 * 10.0).epsilon(0.02));
	// two halves have the rows of the whole
	geo_data::Feature const whole{.parts = {ring}};
	std::vector<std::vector<glm::dvec2>> halves;
	auto const middle{corner.x + 12.0};
	for (auto const &box : {geo_data::Box{.low = corner - 100.0, .high = {middle, corner.y + 100.0}}, geo_data::Box{.low = {middle, corner.y - 100.0}, .high = corner + 100.0}})
		for (auto const &part : geo_data::Cut(whole, geo_data::Shape::area, box))
			std::ranges::move(geo_data::RowsWithin(part.parts, turn, 4.0), std::back_inserter(halves));
	CHECK(halves.size() > rows.size());
	CHECK(lengthOf(halves) == doctest::Approx(200.0));
	CHECK(geo_data::RowsWithin({ring}, turn, 0.0).empty());
	CHECK(geo_data::RowsWithin({}, turn, 4.0).empty());
	CHECK(geo_data::RowTurn({}) == doctest::Approx(0.0));
}

TEST_CASE("geo data: areas with holes as one outline keep their size and what's inside them")
{
	std::vector<glm::dvec2> const outer{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}, {0.0, 0.0}};
	std::vector<glm::dvec2> const hole{{4.0, 4.0}, {6.0, 4.0}, {6.0, 6.0}, {4.0, 6.0}, {4.0, 4.0}};
	// the second area goes the other way round
	std::vector<glm::dvec2> const other{{30.0, 0.0}, {30.0, 5.0}, {35.0, 5.0}, {35.0, 0.0}, {30.0, 0.0}};
	auto const outline{geo_data::OneOutline({{outer, hole}, {other}})};

	double twice{0.0};
	auto const inside = [&outline](glm::dvec2 const &Point) {
		auto in{false};
		for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++)
			if ((outline[i].y > Point.y) != (outline[j].y > Point.y) && Point.x < (outline[j].x - outline[i].x) * (Point.y - outline[i].y) / (outline[j].y - outline[i].y) + outline[i].x)
				in = false == in;
		return in;
	};
	for (std::size_t i = 0; i < outline.size(); ++i)
	{
		auto const &next{outline[(i + 1) % outline.size()]};
		twice += outline[i].x * next.y - next.x * outline[i].y;
	}
	CHECK(0.5 * twice == doctest::Approx(100.0 - 4.0 + 25.0));
	CHECK(inside({2.0, 3.0}));
	CHECK_FALSE(inside({5.0, 5.1}));
	CHECK(inside({32.0, 2.0}));
	CHECK_FALSE(inside({20.0, 3.0}));
	CHECK(geo_data::OneOutline({}).empty());
}

TEST_CASE("water from the map: the level of a pond is near the lowest ground, that of a stream only goes down")
{
	CHECK(water_plan::PondLevel({5.0, 5.1, 9.0, 4.0, 5.0, 5.0, 5.2, 7.0, 5.0, 5.0}) == doctest::Approx(5.0));
	auto const levels{water_plan::StreamLevels({10.0, 9.0, 9.5, 8.0, 7.0, 8.5}, std::nullopt, 7.5)};
	REQUIRE(levels.size() == 6);
	CHECK(levels.front() == doctest::Approx(9.8));
	CHECK(levels[2] == doctest::Approx(8.8));
	CHECK(levels[4] == doctest::Approx(7.5));
	CHECK(levels.back() == doctest::Approx(7.5));
	CHECK(std::ranges::is_sorted(levels, std::ranges::greater{}));
	// drawn the other way it goes down the other way
	CHECK(std::ranges::is_sorted(water_plan::StreamLevels({7.0, 9.0, 8.0, 10.0}, std::nullopt, std::nullopt)));
	CHECK(water_plan::StreamLevels({}, 1.0, 2.0).empty());
	CHECK(water_plan::Sampled({{0.0, 0.0}, {12.0, 0.0}, {12.0, 0.0}, {12.0, 3.0}}, 5.0).size() == 5);
}

TEST_CASE("water from the map: a stream has a bed under its water and banks over it")
{
	water_plan::Plan const plan{.line = {{0.0, 0.0}, {50.0, 0.0}, {100.0, 0.0}}, .levels = {10.0, 9.0, 8.0}, .half = 3.0, .depth = 1.0, .grid = 2.0};
	float height{10.0f};
	CHECK(plan.Dig({25.0, 0.0}, height));
	CHECK(height == doctest::Approx(8.5));
	height = 12.0f;
	CHECK(plan.Dig({50.0, 4.0}, height));
	CHECK(height == doctest::Approx(10.05));
	height = 5.0f;
	CHECK_FALSE(plan.Dig({50.0, 0.0}, height));
	CHECK_FALSE(plan.Raise({50.0, 0.0}, height));
	CHECK(plan.Raise({50.0, 5.0}, height));
	CHECK(height == doctest::Approx(9.05));
	height = 5.0f;
	CHECK_FALSE(plan.Raise({50.0, 7.0}, height));
	auto const body{plan.Body()};
	REQUIRE(body.outline.size() == 6);
	REQUIRE(body.levels.size() == 3);
	CHECK(body.level == doctest::Approx(8.0));
	CHECK(body.level_at(0) == doctest::Approx(10.0));
	CHECK(body.level_at(5) == doctest::Approx(10.0));
	CHECK(body.level_at(3) == doctest::Approx(8.0));
	CHECK(water_plan::LevelAt({body}, {49.0, 1.0}).value_or(0.0) == doctest::Approx(9.0));
	CHECK_FALSE(water_plan::LevelAt({body}, {49.0, 9.0}).has_value());
	// where the next stretch of it begins
	CHECK(water_plan::LevelAt({body}, {-0.2, 0.0}).value_or(0.0) == doctest::Approx(10.0));
	CHECK(water_plan::LevelAt({body}, {100.2, 0.0}).value_or(0.0) == doctest::Approx(8.0));
	CHECK_FALSE(water_plan::LevelAt({body}, {102.0, 0.0}).has_value());
	// the triangles cover the water and are all turned the same way
	auto const triangles{heightmap::water_triangles(body)};
	double area{0.0};
	for (std::size_t i = 0; i + 2 < triangles.size(); i += 3)
	{
		auto const a{body.outline[triangles[i + 1]] - body.outline[triangles[i]]};
		auto const b{body.outline[triangles[i + 2]] - body.outline[triangles[i]]};
		CHECK(a.x * b.y - a.y * b.x > 0.0);
		area += 0.5 * (a.x * b.y - a.y * b.x);
	}
	CHECK(area == doctest::Approx(100.0 * 2.0 * (3.0 + 1.5)));
}

TEST_CASE("water from the map: a pond is dug from its shore down, no deeper than told")
{
	water_plan::Plan const plan{.line = {{0.0, 0.0}, {40.0, 0.0}, {40.0, 40.0}, {0.0, 40.0}}, .levels = {10.0}, .depth = 1.5, .grid = 2.0};
	float height{10.0f};
	CHECK(plan.Dig({0.5, 20.0}, height));
	CHECK(height == doctest::Approx(9.9));
	CHECK(plan.Dig({20.0, 20.0}, height));
	CHECK(height == doctest::Approx(8.5));
	height = 12.0f;
	CHECK_FALSE(plan.Dig({-1.0, 20.0}, height));
	height = 9.0f;
	CHECK(plan.Raise({-1.0, 20.0}, height));
	CHECK(height == doctest::Approx(10.05));
	CHECK(plan.Body().levels.empty());
	CHECK(plan.Body().level == doctest::Approx(10.0));
}

TEST_CASE("bridge from the map: what goes over it is told from what runs under it")
{
	bridge_plan::Deck const deck{{{0.0, 10.0, 0.0}, {20.0, 10.0, 0.0}, {40.0, 12.0, 0.0}}, 4.0};
	CHECK(deck.Length() == doctest::Approx(40.0));
	CHECK(deck.At(30.0).y == doctest::Approx(11.0));
	auto const spot{deck.Over({30.0, 3.0})};
	REQUIRE(spot.has_value());
	CHECK(spot->along == doctest::Approx(30.0));
	CHECK(spot->beside == doctest::Approx(3.0));
	CHECK(spot->top == doctest::Approx(11.0));
	CHECK(deck.Over({30.0, -3.0})->beside == doctest::Approx(-3.0));
	CHECK_FALSE(deck.Over({30.0, 5.0}).has_value());
	CHECK(deck.Over({30.0, 5.0}, 2.0).has_value());
	// beyond the ends
	CHECK_FALSE(deck.Over({-0.1, 0.0}).has_value());
	CHECK_FALSE(deck.Over({40.1, 0.0}).has_value());
	CHECK(deck.Carrying({20.0, 9.5, 1.0}));
	CHECK_FALSE(deck.Carrying({20.0, 5.0, 1.0})); // a road under it
	CHECK_FALSE(deck.Carrying({1.0, 10.0, 0.0})); // on the earth of the end
	bridge_plan::Decks const decks{{deck, {{{500.0, 0.0, 0.0}, {520.0, 0.0, 0.0}}, 2.0}}};
	CHECK(decks.Carrying({20.0, 9.5, 1.0}));
	CHECK_FALSE(decks.Carrying({300.0, 10.0, 0.0}));
	CHECK(decks.Through({20.0, 0.0}));
	CHECK(decks.Through({20.0, 11.0})); // beside it
	CHECK_FALSE(decks.Through({1.0, 0.0}));
	CHECK_FALSE(decks.Through({20.0, 13.0}));
	CHECK(decks.Through({510.0, 0.0}));
	CHECK(decks.InTheWay({20.0, 5.0, 1.0})); // a road under it
	CHECK_FALSE(decks.InTheWay({20.0, 10.0, 1.0}));
	CHECK_FALSE(decks.InTheWay({-3.0, 10.0, 0.0})); // the road coming on
	// kept beside the model, from where it stands
	std::stringstream file;
	bridge_plan::Write(file, {deck, {{{1.5, -2.0}, 9.25f, 4.5f}}}, {20.0, 10.0, 0.0});
	auto const moved{bridge_plan::Read(file, {120.0, 10.0, 0.0})};
	REQUIRE(moved.has_value());
	CHECK(moved->half == doctest::Approx(4.0));
	REQUIRE(moved->line.size() == 3);
	CHECK(moved->line[2].x == doctest::Approx(140.0));
	// what was changed under it stays where it was made
	file.clear();
	file.seekg(0);
	auto const opening{bridge_plan::ReadOpening(file)};
	REQUIRE(opening.has_value());
	CHECK(opening->deck.line[2].x == doctest::Approx(40.0));
	REQUIRE(opening->ground.size() == 1);
	CHECK(opening->ground[0].before == doctest::Approx(9.25));
	CHECK(opening->ground[0].after == doctest::Approx(4.5));
	std::stringstream older{"4.0\n0 0 0\n9 0 0\n"};
	CHECK_FALSE(bridge_plan::ReadOpening(older).has_value());
	std::stringstream broken{"4.0\n1 2 3\n"};
	CHECK_FALSE(bridge_plan::Read(broken, {0.0, 0.0, 0.0}).has_value());
}

TEST_CASE("bridge from the map: the ground led to a road is parted by it, the ground of what runs under it isn't")
{
	bridge_plan::Deck const deck{{{0.0, 10.0, 0.0}, {40.0, 10.0, 0.0}}, 4.0};
	auto const none = [](std::string const &) { return false; };
	heightmap::modifier road;
	road.name = "nmt tor";
	road.points = {{{-50.0, 0.0}, 10.0, 3.0}, {{50.0, 0.0}, 10.0, 5.0}};
	auto const parts{bridge_plan::Parted(road, deck, none)};
	REQUIRE(parts.has_value());
	REQUIRE(parts->size() == 2);
	CHECK(parts->front().name == "nmt tor");
	CHECK(parts->front().open_end);
	CHECK_FALSE(parts->front().open_start);
	CHECK(parts->front().points.back().position.x == doctest::Approx(deck.Earth()).epsilon(0.2));
	CHECK(parts->back().name == "nmt tor #1");
	CHECK(parts->back().open_start);
	CHECK_FALSE(parts->back().open_end);
	CHECK(parts->back().points.front().position.x == doctest::Approx(40.0 - deck.Earth()).epsilon(0.02));
	CHECK(parts->back().points.back().half_width == doctest::Approx(5.0));
	// a name there is isn't given again
	auto const other{bridge_plan::Parted(road, deck, [](std::string_view const Name) { return Name == "nmt tor" || Name == "nmt tor #1"; })};
	REQUIRE(other.has_value());
	CHECK(other->back().name == "nmt tor #2");
	// parted already: left as it is
	CHECK_FALSE(bridge_plan::Parted(parts->front(), deck, none).has_value());
	auto under{road};
	for (auto &point : under.points)
		point.formation = 4.0;
	CHECK_FALSE(bridge_plan::Parted(under, deck, none).has_value());
	auto whole{road};
	whole.points = {{{10.0, 0.0}, 10.0, 3.0}, {{30.0, 0.0}, 10.0, 3.0}};
	auto const gone{bridge_plan::Parted(whole, deck, none)};
	REQUIRE(gone.has_value());
	CHECK(gone->empty());
}

TEST_CASE("bridge from the map: with it deleted the embankment is led over its place again")
{
	bridge_plan::Deck const deck{{{0.0, 10.0, 0.0}, {20.0, 11.0, 0.0}, {40.0, 10.0, 0.0}}, 4.0};
	auto const none = [](std::string const &) { return false; };
	heightmap::modifier road;
	road.name = "nmt tor";
	road.points = {{{-50.0, 1.0}, 9.9, 3.0}, {{0.0, 1.0}, 9.9, 3.0}, {{20.0, 1.0}, 10.9, 3.0}, {{40.0, 1.0}, 9.9, 3.0}, {{90.0, 1.0}, 9.9, 3.0}};
	for (auto const backwards : {false, true})
	{
		CAPTURE(backwards);
		auto way{road};
		if (backwards)
			std::ranges::reverse(way.points);
		auto const parts{bridge_plan::Parted(way, deck, none)};
		REQUIRE(parts.has_value());
		REQUIRE(parts->size() == 2);
		auto const joined{bridge_plan::Joined(*parts, deck)};
		REQUIRE(joined.size() == 1);
		auto low{100.0};
		auto high{0.0};
		auto top{0.0};
		for (auto const &point : joined.front().points)
		{
			low = std::min(low, point.position.x);
			high = std::max(high, point.position.x);
			top = std::max(top, point.formation);
			CHECK(point.position.y == doctest::Approx(1.0));
			CHECK(point.half_width == doctest::Approx(3.0));
		}
		// from its own end over the bridge and onto the other part
		CHECK(std::min(low, 40.0 - high) < 0.0);
		CHECK(high - low > 85.0);
		CHECK(top == doctest::Approx(10.9).epsilon(0.005));
		// along the way, never back
		auto const &points{joined.front().points};
		for (std::size_t i = 1; i < points.size(); ++i)
			CHECK((points[i].position.x - points[i - 1].position.x) * (points.back().position.x - points.front().position.x) > 0.0);
	}
	// one side alone has nothing to go on to, and what ends under the bridge isn't led over it
	auto lonely{road};
	lonely.points.resize(2);
	CHECK(bridge_plan::Joined({lonely}, deck).empty());
	auto low{*bridge_plan::Parted(road, deck, none)};
	for (auto &part : low)
		for (auto &point : part.points)
			point.formation = 4.0;
	CHECK(bridge_plan::Joined(low, deck).empty());
}

TEST_CASE("bridge from the map: no wider than what goes over it needs")
{
	bridge_plan::Deck const wide{{{0.0, 10.0, 0.0}, {20.0, 10.0, 0.0}, {40.0, 10.0, 0.0}}, 7.0};
	auto deck{wide};
	bridge_plan::Fit(deck, {{-1.0, 5.0}, {-1.0, 5.0}, {-1.0, 5.0}});
	CHECK(deck.half == doctest::Approx(4.0));
	CHECK(deck.line[0].z == doctest::Approx(2.0));
	CHECK(deck.line[2].z == doctest::Approx(2.0));
	CHECK(deck.Over({20.0, 5.0}).has_value());
	auto const same = [&wide](std::vector<std::pair<double, double>> const &Spans) {
		auto fitted{wide};
		bridge_plan::Fit(fitted, Spans);
		return fitted.half == wide.half && fitted.line == wide.line;
	};
	CHECK(same({}));
	CHECK(same({{-6.5, 6.5}, {-6.5, 6.5}, {-6.5, 6.5}})); // as wide as the map gives it
	CHECK(same({{-3.0, 3.0}, {-3.0, 6.0}, {-3.0, 3.0}})); // a road comes on from aside
	// one that comes on at an end does it on the bank, and the deck is as wide as the road over it
	auto joined{wide};
	bridge_plan::Fit(joined, {{-3.0, 6.0}, {-2.0, 4.0}, {-6.0, 4.0}});
	CHECK(joined.half == doctest::Approx(4.0));
	for (auto const &point : joined.line)
		CHECK(point.z == doctest::Approx(1.0));
}

TEST_CASE("bridge from the map: what crosses it is told from what ends on it")
{
	std::vector<glm::dvec2> const bridge{{0.0, 0.0}, {40.0, 0.0}};
	CHECK(geometry::lines_cross(bridge, {{20.0, -30.0}, {20.0, -5.0}, {22.0, 30.0}}));
	CHECK_FALSE(geometry::lines_cross(bridge, {{20.0, -30.0}, {20.0, 0.0}}));
	CHECK_FALSE(geometry::lines_cross(bridge, {{-30.0, 0.0}, {80.0, 0.0}}));
	CHECK_FALSE(geometry::lines_cross(bridge, {{50.0, -30.0}, {50.0, 30.0}}));
}

TEST_CASE("bridge from the map: the ground is taken from in the deck, the piers stand off what runs under it")
{
	bridge_plan::Site site;
	site.deck = {{{0.0, 10.0, 0.0}, {60.0, 10.0, 0.0}}, 4.0};
	site.ground = [](glm::dvec2 const &) { return 3.0; };
	site.open = [](glm::dvec2 const &) { return true; };
	auto const made{bridge_plan::Build(site)};
	CHECK(made.piers == 2);
	CHECK(made.thickness == doctest::Approx(20.0 / 18.0));
	CHECK(made.mesh.triangles() > 0);
	auto lowest{100.0};
	auto highest{0.0};
	for (auto const &part : made.mesh.parts())
		for (auto const &point : part.points)
		{
			lowest = std::min(lowest, point.y);
			highest = std::max(highest, point.y);
			CHECK(std::isfinite(point.x + point.y + point.z));
		}
	CHECK(lowest == doctest::Approx(2.0));
	CHECK(highest > 11.0);
	// a road where a pier would stand moves it, one all along leaves the bridge without piers
	site.open = [](glm::dvec2 const &Place) { return std::abs(Place.x - 20.0) > 2.0; };
	CHECK(bridge_plan::Build(site).piers == 2);
	site.open = [](glm::dvec2 const &) { return false; };
	auto const bare{bridge_plan::Build(site)};
	CHECK(bare.piers == 0);
	CHECK(bare.thickness == doctest::Approx(1.3));

	auto height{9.9f};
	CHECK(bridge_plan::Clear(site.deck, 1.0, {30.0, 0.0}, height));
	CHECK(height == doctest::Approx(8.5));
	CHECK_FALSE(bridge_plan::Clear(site.deck, 1.0, {30.0, 0.0}, height));
	height = 9.8f;
	CHECK_FALSE(bridge_plan::Clear(site.deck, 1.0, {1.0, 0.0}, height)); // the earth by the abutment
	CHECK_FALSE(bridge_plan::Clear(site.deck, 1.0, {30.0, 6.0}, height)); // beside the bridge
}

TEST_CASE("geo layers: an island in a pond stays dry and over the water")
{
	water_plan::Plan const plan{.line = {{0.0, 0.0}, {60.0, 0.0}, {60.0, 60.0}, {0.0, 60.0}}, .islands = {{{20.0, 20.0}, {40.0, 20.0}, {40.0, 40.0}, {20.0, 40.0}, {20.0, 20.0}}}, .levels = {10.0}, .depth = 2.0, .grid = 2.0};
	auto height{11.0f};
	CHECK(plan.Dig({10.0, 30.0}, height));
	CHECK(height == doctest::Approx(8.0));
	height = 11.0f;
	CHECK_FALSE(plan.Dig({30.0, 30.0}, height));
	CHECK_FALSE(plan.Raise({30.0, 30.0}, height));
	// the middle of it, further from the shore than the ground is raised elsewhere
	height = 9.0f;
	CHECK(plan.Raise({30.0, 30.0}, height));
	CHECK(height > 10.0f);
	height = 9.0f;
	CHECK_FALSE(plan.Raise({-20.0, 30.0}, height));
	auto const wet{plan.Wet()};
	CHECK(geometry::point_in_polygon(wet, {10.0, 30.0}));
	CHECK(geometry::point_in_polygon(wet, {50.0, 11.0}));
	CHECK_FALSE(geometry::point_in_polygon(wet, {30.0, 31.0}));
	CHECK_FALSE(geometry::point_in_polygon(wet, {-1.0, 30.0}));
}

TEST_CASE("geo layers: a stream moved to another level keeps its fall")
{
	heightmap::water_body stream{.level = 10.0, .outline = {{0.0, 1.0}, {10.0, 1.0}, {10.0, -1.0}, {0.0, -1.0}}, .levels = {12.0, 10.0}};
	CHECK(stream.level_near({1.0, 0.0}) == doctest::Approx(12.0));
	stream.move_to(15.0);
	CHECK(stream.level == doctest::Approx(15.0));
	CHECK(stream.level_at(0) == doctest::Approx(17.0));
	CHECK(stream.level_near({9.0, 0.0}) == doctest::Approx(15.0));
}
