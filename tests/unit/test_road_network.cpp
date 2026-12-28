// The roads of a map made a network to lay (editor/editorRoadNetwork): the junctions with their arms, the arcs, what's left out;
// and the ready sets of the layers of the WMS services (editor/editorMapCatalogue).

#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "editor/editorMapCatalogue.hpp"
#include "editor/editorRoadNetwork.hpp"

using road_network::Fault;
using road_network::Network;
using road_network::none;
using road_network::Road;

namespace
{

Road roadOf(std::vector<glm::dvec2> Axis, double const Width = 5.0)
{
	Road road;
	road.axis = std::move(Axis);
	road.width = Width;
	return road;
}

std::size_t faults(Network const &Of, Fault const What)
{
	return static_cast<std::size_t>(std::ranges::count(Of.remarks, What, &road_network::Remark::what));
}

glm::dvec2 wayAt(road_network::Piece const &Of, bool const AtEnd)
{
	auto const control{AtEnd ? -Of.control2 : Of.control1};
	return glm::normalize(glm::length(control) > 1e-9 ? control : Of.end - Of.start);
}

// every piece starts where the one before ends, and goes on the same way; the runs end at the arms of their junctions
void checkWhole(Network const &Of)
{
	for (auto const &run : Of.runs)
	{
		std::vector<road_network::Piece> pieces;
		for (auto const &section : run.sections)
			pieces.insert(pieces.end(), section.pieces.begin(), section.pieces.end());
		REQUIRE_FALSE(pieces.empty());
		for (std::size_t i = 0; i < pieces.size(); ++i)
		{
			CHECK(std::isfinite(pieces[i].start.x + pieces[i].end.y + pieces[i].control1.x + pieces[i].control2.y));
			if (i == 0)
				continue;
			CHECK(glm::distance(pieces[i - 1].end, pieces[i].start) < 0.06);
			CHECK(glm::dot(wayAt(pieces[i - 1], true), wayAt(pieces[i], false)) > 0.999);
		}
		for (auto const &[junction, place, way] : {std::tuple{run.ends[0].junction, pieces.front().start, wayAt(pieces.front(), false)}, std::tuple{run.ends[1].junction, pieces.back().end, -wayAt(pieces.back(), true)}})
		{
			if (junction == none)
				continue;
			CHECK(std::ranges::any_of(Of.junctions.at(junction).arms, [&](road_network::Arm const &Arm) { return glm::distance(Arm.at, place) < 0.06 && glm::dot(Arm.outwards, way) > 0.999; }));
		}
	}
	for (auto const &junction : Of.junctions)
	{
		CHECK(junction.arms.size() >= 2);
		CHECK(junction.arms.size() <= 4);
	}
}

} // namespace

TEST_CASE("road network: a road led into the side of another one makes a junction of three arms")
{
	auto const made{road_network::Plan({roadOf({{-100.0, 0.0}, {0.0, 0.0}, {100.0, 0.0}}), roadOf({{0.0, 0.0}, {0.0, 80.0}})})};
	checkWhole(made);
	REQUIRE(made.junctions.size() == 1);
	CHECK(made.junctions[0].arms.size() == 3);
	CHECK(made.runs.size() == 3);
	CHECK(made.remarks.empty());
	// cut back past the edges of the others: half of their width and the room of the corner
	for (auto const &arm : made.junctions[0].arms)
		CHECK(glm::length(arm.at) == doctest::Approx(6.5).epsilon(0.01));
}

TEST_CASE("road network: two roads through one point cross, unless one of them is raised")
{
	std::vector roads{roadOf({{-100.0, 0.0}, {0.0, 0.0}, {100.0, 0.0}}), roadOf({{0.0, -80.0}, {0.0, 0.0}, {0.0, 80.0}})};
	auto const level{road_network::Plan(roads)};
	checkWhole(level);
	REQUIRE(level.junctions.size() == 1);
	CHECK(level.junctions[0].arms.size() == 4);
	roads[1].raised = true;
	auto const over{road_network::Plan(roads)};
	checkWhole(over);
	CHECK(over.junctions.empty());
	CHECK(over.runs.size() == 2);
}

TEST_CASE("road network: a bend is an arc, a hairpin tighter than the road allows is told of")
{
	auto const made{road_network::Plan({roadOf({{0.0, 0.0}, {60.0, 0.0}, {60.0, 60.0}})})};
	checkWhole(made);
	REQUIRE(made.runs.size() == 1);
	auto const &pieces{made.runs[0].sections.at(0).pieces};
	REQUIRE(pieces.size() == 3);
	// a quarter of a circle of 6 m, the tightest one of the road
	CHECK(glm::distance(road_network::PointOf(pieces[1], 0.5), glm::dvec2{54.0, 6.0}) == doctest::Approx(6.0).epsilon(0.01));
	CHECK(road_network::LengthOf(pieces[1]) == doctest::Approx(9.42).epsilon(0.01));
	CHECK(made.remarks.empty());

	auto const tight{road_network::Plan({roadOf({{0.0, 0.0}, {60.0, 0.0}, {60.0, 3.0}, {0.0, 3.0}})})};
	checkWhole(tight);
	CHECK(faults(tight, Fault::tightBend) > 0);
}

TEST_CASE("road network: a width which changes isn't a junction, a number of lanes which changes is")
{
	std::vector roads{roadOf({{0.0, 0.0}, {50.0, 0.0}}, 5.0), roadOf({{50.0, 0.0}, {100.0, 20.0}}, 7.0)};
	auto const made{road_network::Plan(roads)};
	checkWhole(made);
	CHECK(made.junctions.empty());
	REQUIRE(made.runs.size() == 1);
	REQUIRE(made.runs[0].sections.size() == 2);
	CHECK(made.runs[0].sections[1].startWidth == doctest::Approx(roads[made.runs[0].sections[0].road].width));
	roads[1].lanes = 2;
	auto const changed{road_network::Plan(roads)};
	checkWhole(changed);
	REQUIRE(changed.junctions.size() == 1);
	CHECK(changed.junctions[0].arms.size() == 2);
}

TEST_CASE("road network: two junctions too near each other are made one")
{
	auto const made{road_network::Plan({roadOf({{-100.0, 0.0}, {0.0, 0.0}, {5.0, 0.0}, {100.0, 0.0}}), roadOf({{0.0, 0.0}, {0.0, 80.0}}), roadOf({{5.0, 0.0}, {5.0, -80.0}})})};
	checkWhole(made);
	REQUIRE(made.junctions.size() == 1);
	CHECK(made.junctions[0].arms.size() == 4);
	CHECK(made.junctions[0].centre.x == doctest::Approx(2.5));
	CHECK(made.remarks.empty());
}

TEST_CASE("road network: what's laid a rectangle at a time meets at its edge")
{
	// a junction 5 m from the edge x = 0, on the left of it
	std::vector const roads{roadOf({{-200.0, 0.0}, {-5.0, 0.0}, {200.0, 0.0}}), roadOf({{-5.0, 0.0}, {-5.0, 90.0}})};
	auto const left{road_network::Plan(roads, {.within = std::pair{glm::dvec2{-250.0, -250.0}, glm::dvec2{0.0, 250.0}}})};
	auto const right{road_network::Plan(roads, {.within = std::pair{glm::dvec2{0.0, -250.0}, glm::dvec2{250.0, 250.0}}})};
	checkWhole(left);
	checkWhole(right);
	CHECK(left.junctions.size() == 1);
	CHECK(left.runs.size() == 3);
	CHECK(right.junctions.empty());
	REQUIRE(right.runs.size() == 1);
	auto const &end{right.runs[0].ends[0]};
	CHECK(end.kind == road_network::EndKind::edge);
	// away from the junction, on both sides at the same place
	CHECK(end.at.x == doctest::Approx(25.0));
	CHECK(std::ranges::any_of(left.runs, [&end](road_network::Run const &Run) {
		return std::ranges::any_of(Run.ends, [&end](road_network::RunEnd const &Other) { return Other.kind == road_network::EndKind::edge && glm::distance(Other.at, end.at) < 1e-6; });
	}));
}

TEST_CASE("road network: a bridge which reaches into the rectangle is laid whole, and is there for the one next to it")
{
	auto deck{roadOf({{-60.0, 0.0}, {0.0, 0.0}})};
	auto further{roadOf({{0.0, 0.0}, {120.0, 0.0}})};
	deck.raised = true;
	further.raised = true;
	std::vector const roads{roadOf({{-200.0, 0.0}, {-60.0, 0.0}}), deck, further, roadOf({{120.0, 0.0}, {240.0, 0.0}})};
	auto const reach = [](road_network::Network const &Of) {
		std::pair ends{1e9, -1e9};
		for (auto const &run : Of.runs)
			for (auto const &section : run.sections)
				for (auto const &piece : section.pieces)
					ends = {std::min({ends.first, piece.start.x, piece.end.x}), std::max({ends.second, piece.start.x, piece.end.x})};
		return ends;
	};
	road_network::Ground ground{.within = std::pair{glm::dvec2{-250.0, -250.0}, glm::dvec2{-20.0, 250.0}}};
	auto const left{road_network::Plan(roads, ground)};
	checkWhole(left);
	CHECK(reach(left).first == doctest::Approx(-200.0));
	CHECK(reach(left).second == doctest::Approx(120.0));

	// the next rectangle: the deck is laid, asked for by its own number
	ground.within = std::pair{glm::dvec2{-20.0, -250.0}, glm::dvec2{250.0, 250.0}};
	ground.laid = [](glm::dvec2 const &Point, std::size_t const Road) { return (Road == 1 || Road == 2) && Point.x < 120.5; };
	auto const right{road_network::Plan(roads, ground)};
	checkWhole(right);
	REQUIRE(right.runs.size() == 1);
	CHECK(reach(right).first >= 119.9);
	CHECK(reach(right).second == doctest::Approx(240.0));
	CHECK(std::ranges::any_of(right.runs[0].ends, [](road_network::RunEnd const &End) { return End.kind == road_network::EndKind::laid; }));
}

TEST_CASE("road network: a street under a bridge isn't taken for the bridge")
{
	std::vector<glm::dvec2> const bridge{{0.0, 0.0}, {200.0, 0.0}};
	std::vector<glm::dvec2> const along{{-50.0, 4.0}, {250.0, 4.0}};
	std::vector<glm::dvec2> const below{{50.0, 0.0}, {250.0, 0.0}};
	std::vector<glm::dvec2> const before{{-100.0, 0.0}, {0.0, 0.0}};
	CHECK(road_network::IsStreet({100.0, 4.2}, bridge, {&along}));
	CHECK(road_network::IsStreet({100.0, 0.0}, bridge, {&below})); // right under it
	CHECK_FALSE(road_network::IsStreet({100.0, 0.3}, bridge, {&along, &before})); // the bridge, low over the ground
	CHECK_FALSE(road_network::IsStreet({5.0, 0.0}, bridge, {&before})); // its end, past the road which leads to it
	CHECK_FALSE(road_network::IsStreet({100.0, 8.0}, bridge, {})); // one laid by hand
}

TEST_CASE("road network: a road is led into one laid before, and one not wanted only counts for the cuts")
{
	std::vector roads{roadOf({{-100.0, 0.0}, {0.0, 0.0}, {100.0, 0.0}}), roadOf({{0.0, 0.0}, {0.0, 80.0}})};
	road_network::Ground ground;
	ground.laid = [](glm::dvec2 const &Point, std::size_t) { return std::abs(Point.y) < 1.0; };
	auto const made{road_network::Plan(roads, ground)};
	checkWhole(made);
	CHECK(made.junctions.empty());
	REQUIRE(made.runs.size() == 1);
	CHECK(made.runs[0].ends[0].kind == road_network::EndKind::laid);
	CHECK(glm::length(made.runs[0].ends[0].at) < 0.01);
	CHECK(made.runs[0].ends[0].away.y == doctest::Approx(1.0));
	CHECK(made.runs[0].sections[0].pieces.front().start.y == doctest::Approx(14.5));

	roads[1].wanted = false;
	auto const alone{road_network::Plan(roads)};
	checkWhole(alone);
	CHECK(alone.junctions.empty());
	CHECK(alone.runs.size() == 1);
}

TEST_CASE("road network: of a road laid in part before only the rest is laid")
{
	std::vector const roads{roadOf({{-200.0, 0.0}, {200.0, 0.0}}), roadOf({{-200.0, 0.0}, {-200.0, 90.0}}), roadOf({{-200.0, 0.0}, {-290.0, 0.0}})};
	road_network::Ground ground;
	ground.laid = [](glm::dvec2 const &Point, std::size_t) { return std::abs(Point.y) < 2.0 && Point.x > -40.0 && Point.x < 60.0; };
	auto const made{road_network::Plan(roads, ground)};
	checkWhole(made);
	CHECK(made.junctions.size() == 1);
	REQUIRE(made.runs.size() == 4);
	std::vector<double> cuts;
	for (auto const &run : made.runs)
		for (auto const &end : run.ends)
			if (end.kind == road_network::EndKind::edge)
				cuts.push_back(end.at.x);
	std::ranges::sort(cuts);
	REQUIRE(cuts.size() == 2);
	CHECK(cuts[0] == doctest::Approx(-40.0).epsilon(0.01));
	CHECK(cuts[1] == doctest::Approx(60.0).epsilon(0.01));

	// all of it but a chink: nothing is left to lay
	ground.laid = [](glm::dvec2 const &Point, std::size_t) { return std::abs(Point.y) < 2.0 && std::abs(Point.x) > 2.0; };
	CHECK(road_network::Plan({roads[0]}, ground).runs.empty());

	// the half of a short road up to the edge of a chunk, the other half goes on to a junction which isn't laid yet
	std::vector const crossing{roadOf({{0.0, 0.0}, {30.0, 0.0}}), roadOf({{30.0, 0.0}, {30.0, 80.0}}), roadOf({{30.0, 0.0}, {30.0, -80.0}})};
	ground.laid = [](glm::dvec2 const &Point, std::size_t) { return std::abs(Point.y) < 2.0 && Point.x < 19.0; };
	auto const other{road_network::Plan(crossing, ground)};
	checkWhole(other);
	REQUIRE(other.junctions.size() == 1);
	CHECK(other.junctions[0].arms.size() >= 2);
	CHECK(std::ranges::none_of(other.runs, [](road_network::Run const &Run) { return std::ranges::any_of(Run.ends, [](road_network::RunEnd const &End) { return End.kind == road_network::EndKind::laid; }); }));
}

TEST_CASE("road network: what can't be made is left out and told of")
{
	std::vector<Road> star;
	for (int i = 0; i < 5; ++i)
		star.push_back(roadOf({{0.0, 0.0}, {100.0 * std::cos(i * 1.2566), 100.0 * std::sin(i * 1.2566)}}));
	star[2].importance = -1;
	auto const crowded{road_network::Plan(star)};
	checkWhole(crowded);
	REQUIRE(crowded.junctions.size() == 1);
	CHECK(crowded.junctions[0].arms.size() == 4);
	CHECK(std::ranges::none_of(crowded.junctions[0].arms, [](road_network::Arm const &Arm) { return Arm.road == 2; }));
	CHECK(faults(crowded, Fault::crowded) == 1);

	auto const sharp{road_network::Plan({roadOf({{-100.0, 0.0}, {0.0, 0.0}, {100.0, 0.0}}), roadOf({{0.0, 0.0}, {100.0, 10.0}})})};
	checkWhole(sharp);
	CHECK(faults(sharp, Fault::sharp) == 1);
	CHECK(sharp.junctions.empty());

	CHECK(road_network::Plan({}).runs.empty());
	CHECK(road_network::Plan({roadOf({}), roadOf({{1.0, 1.0}}), roadOf({{1.0, 1.0}, {1.0, 1.0}})}).runs.empty());
}

TEST_CASE("road network: a ring of roads and a net of short streets come out whole")
{
	std::vector ring{roadOf({{0.0, 0.0}, {60.0, 0.0}, {60.0, 60.0}, {0.0, 60.0}, {0.0, 0.0}})};
	CHECK(road_network::Plan(ring).runs.size() == 1);
	std::vector<Road> net;
	for (int i = 0; i < 12; ++i)
	{
		Road along;
		Road across;
		for (int j = 0; j < 12; ++j)
		{
			// a lattice whose streets are from 4 to 48 m apart
			along.axis.emplace_back(j * j * 0.33 + 4.0 * j, i * 17.0 + 3.0 * std::sin(j));
			across.axis.emplace_back(i * i * 0.33 + 4.0 * i, j * 17.0 + 3.0 * std::sin(i));
		}
		net.push_back(std::move(along));
		net.push_back(std::move(across));
	}
	checkWhole(road_network::Plan(net));
}

TEST_CASE("map catalogue: the sets of the layers")
{
	std::set<std::string, std::less<>> titles;
	for (auto const &set : map_catalogue::Sets())
	{
		CAPTURE(set.title);
		CHECK(titles.insert(set.title).second);
		CHECK(std::string{set.url}.starts_with("https://"));
		CHECK_FALSE(set.layers.empty());
		CHECK(std::ranges::any_of(map_catalogue::Services(), [&set](map_catalogue::Service const &Service) { return std::string_view{Service.url} == set.url; }));
	}
	CHECK(map_catalogue::Has("a,b,c", "c,a"));
	CHECK_FALSE(map_catalogue::Has("ab,c", "a"));
	CHECK(map_catalogue::Without("a,b,c", "b,c") == "a");
	CHECK(map_catalogue::Without("a", "a").empty());
	// the names over the roads, the roads over the fields, whichever was turned on first; a layer of no set on top
	CHECK(map_catalogue::With("other,NrDr,NazUl", "JAu,RTr,NrDr") == "RTr,JAu,NrDr,NazUl,other");
}
