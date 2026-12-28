#include "stdafx.h"
#include "doctest.h"
#include "world/RoadBridge.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

using road_bridge::entry;

entry bridge(float const From, float const To, int const Spans = 1) {
	entry result;
	result.from = From;
	result.to = To;
	result.spans = Spans;
	return result;
}

// a bridge of a straight, level road going along z at the height of 6 m, its edges 4 m to each side of the axis
road_bridge::layout straight(entry const &Look, double const Length) {
	road_bridge::layout layout;
	layout.look = Look;
	layout.from = Look.from;
	layout.to = road_bridge::end_of(Look, Length);
	layout.at = [](double const Station) { return road_barrier::frame{glm::dvec3{0.0, 6.0, Station}, glm::dvec3{0.0, 0.0, 1.0}, glm::dvec3{1.0, 0.0, 0.0}}; };
	layout.edge = [](double const, bool const) { return 4.0; };
	return layout;
}

struct box {
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{std::numeric_limits<double>::lowest()};
};

box box_of(std::vector<world_vertex> const &Vertices, double const From = -1e9, double const To = 1e9) {
	box result;
	for (auto const &vertex : Vertices) {
		if (vertex.position.z < From || vertex.position.z > To)
			continue;
		result.low = glm::min(result.low, vertex.position);
		result.high = glm::max(result.high, vertex.position);
	}
	return result;
}

// every triangle is seen from the side its normals point to, and has some area
bool sound(std::vector<world_vertex> const &Vertices) {
	if (Vertices.empty() || Vertices.size() % 3 != 0)
		return false;
	for (std::size_t idx = 0; idx < Vertices.size(); idx += 3) {
		auto const across{glm::cross(Vertices[idx + 1].position - Vertices[idx].position, Vertices[idx + 2].position - Vertices[idx].position)};
		if (false == (glm::dot(across, glm::dvec3{Vertices[idx].normal}) > 0.0))
			return false;
	}
	return true;
}

}

TEST_CASE("road bridge: an entry reads back as it was written") {
	auto written{bridge(12.5f, 40.25f, 3)};
	written.type = road_bridge::kind::girders;
	written.depth = 1.4f;
	written.feet = {5.f, 8.5f, 6.f};
	written.rails = road_bridge::railing::wall;
	written.material = "beton/most";
	auto const text{road_bridge::format(written)};
	CHECK(text == "12.5:40.25:girders:3:1.4:5:8.5:6:wall:beton/most");
	entry read;
	REQUIRE(road_bridge::parse(text, read));
	CHECK(read == written);
	// a texture can be given with settings of its own
	written.material = "beton:s/most:r";
	REQUIRE(road_bridge::parse(road_bridge::format(written), read));
	CHECK(read == written);
}

TEST_CASE("road bridge: what isn't an entry isn't read") {
	entry read{bridge(1.f, 9.f)};
	auto const before{read};
	for (auto const *text : {"", "1:2", "1:20:arch:1:1:5:5:5:none:none", "1:20:slab:1:1:5:5:5:rope:none", "x:20:slab:1:1:5:5:5:none:none", "1:20:slab:1.5:1:5:5:5:none:none", "1:20:slab:1:1:5:5:5:none:"}) {
		CAPTURE(text);
		CHECK_FALSE(road_bridge::parse(text, read));
	}
	CHECK(read == before);
	REQUIRE(road_bridge::parse("nan:20:slab:9999:-3:5:5:inf:none:none", read));
	CHECK(read.from == 0.f);
	CHECK(read.spans == road_bridge::most_spans);
	CHECK(read.depth == doctest::Approx(0.4));
	CHECK(std::isfinite(read.feet[2]));
}

TEST_CASE("road bridge: the bridges of a piece are kept in order and apart") {
	std::vector bridges{bridge(60.f, 99.9f), bridge(10.f, 40.f), bridge(30.f, 50.f), bridge(49.f, 51.f)};
	road_bridge::normalize(bridges, 100.0);
	REQUIRE(bridges.size() == 3);
	CHECK(bridges[0].from == 10.f);
	CHECK(bridges[1].from == 40.f);
	CHECK(bridges[1].to == 50.f);
	CHECK(bridges[2].to == -1.f);
	auto const once{bridges};
	road_bridge::normalize(bridges, 100.0);
	CHECK(bridges == once);
	// past the end of a piece made shorter
	road_bridge::normalize(bridges, 45.0);
	REQUIRE(bridges.size() == 2);
	CHECK(bridges[1].to == -1.f);
}

TEST_CASE("road bridge: a piece cut in two and joined again has the bridge it had") {
	auto whole{bridge(20.f, 80.f, 4)};
	whole.feet = {5.f, 9.f, 6.f};
	auto const first{road_bridge::part({whole}, 100.0, 0.0, 50.0)};
	auto const second{road_bridge::part({whole}, 100.0, 50.0, 100.0)};
	REQUIRE(first.size() == 1);
	REQUIRE(second.size() == 1);
	CHECK(first[0].to == -1.f);
	CHECK(first[0].spans == 2);
	CHECK(first[0].feet[2] == 9.f);
	CHECK(second[0].from == 0.f);
	CHECK(second[0].to == 30.f);
	auto const again{road_bridge::joined(first, 50.0, second, 50.0)};
	REQUIRE(again.size() == 1);
	CHECK(again[0] == whole);
	CHECK(road_bridge::part({whole}, 100.0, 0.0, 15.0).empty());
}

TEST_CASE("road bridge: a piece cut close to an end of a bridge keeps both parts of it") {
	auto const whole{bridge(20.f, 80.f, 4)};
	for (auto const cut : {21.0, 22.5, 77.5, 79.0}) {
		CAPTURE(cut);
		auto const first{road_bridge::part({whole}, 100.0, 0.0, cut)};
		auto const second{road_bridge::part({whole}, 100.0, cut, 100.0)};
		REQUIRE(first.size() == 1);
		REQUIRE(second.size() == 1);
		CHECK(first[0].to == -1.f);
		CHECK(second[0].from == 0.f);
		auto const again{road_bridge::joined(first, cut, second, 100.0 - cut)};
		REQUIRE(again.size() == 1);
		CHECK(again[0].from == doctest::Approx(whole.from));
		CHECK(again[0].to == doctest::Approx(whole.to));
	}
}

TEST_CASE("road bridge: the axis laid out the other way") {
	auto one{bridge(0.f, 30.f, 2)};
	one.feet = {5.f, 9.f, 6.f};
	auto const turned{road_bridge::flipped({one}, 100.0)};
	REQUIRE(turned.size() == 1);
	CHECK(turned[0].from == 70.f);
	CHECK(turned[0].to == -1.f);
	CHECK(turned[0].feet == std::array{6.f, 9.f, 5.f});
	CHECK(road_bridge::flipped(turned, 100.0) == std::vector{one});
}

TEST_CASE("road bridge: parts of a piece on its bridges and off them") {
	using parts = std::vector<std::pair<double, double>>;
	std::vector const bridges{bridge(0.f, 20.f), bridge(40.f, 60.f)};
	CHECK(road_bridge::stretches(bridges, 100.0, false) == parts{{20.0, 40.0}, {60.0, 100.0}});
	CHECK(road_bridge::stretches(bridges, 100.0, true) == parts{{0.0, 20.0}, {40.0, 60.0}});
	CHECK(road_bridge::stretches({}, 100.0, false) == parts{{0.0, 100.0}});
	CHECK(road_bridge::overlaps(bridges, 100.0, 15.0, 25.0));
	CHECK_FALSE(road_bridge::overlaps(bridges, 100.0, 20.0, 40.0));
}

TEST_CASE("road bridge: no support stands on what goes under it") {
	auto const usual{bridge(0.f, 36.f)};
	CHECK(road_bridge::fitting_spans(usual, 100.0, {}) == 2);
	// a track under the middle: an even number of spans has a support there
	CHECK(road_bridge::fitting_spans(usual, 100.0, {{15.0, 21.0}}) == 3);
	// a wide road leaves room for none
	CHECK(road_bridge::fitting_spans(usual, 100.0, {{2.0, 34.0}}) == 1);
	CHECK(road_bridge::fitting_spans(bridge(0.f, 90.f), 100.0, {{1.0, 89.0}}) == 0);
}

TEST_CASE("road bridge: the deck is under the roadway and gets to its edges") {
	road_bridge::mesh mesh;
	road_bridge::build(straight(bridge(10.f, 40.f), 100.0), mesh);
	CHECK(sound(mesh.concrete));
	CHECK(sound(mesh.steel));
	// away from the abutments, whose wings get further to the sides
	auto const deck{box_of(mesh.concrete, 15.0, 35.0)};
	CHECK(deck.low.x == doctest::Approx(-4.4));
	CHECK(deck.high.x == doctest::Approx(4.4));
	CHECK(deck.high.y == doctest::Approx(6.0 + road_bridge::cornice_rise));
	CHECK(deck.low.y == doctest::Approx(5.0));
	auto const whole{box_of(mesh.concrete)};
	CHECK(whole.low.z == doctest::Approx(10.0));
	CHECK(whole.high.z == doctest::Approx(40.0));
	// the abutments go down to the foot set for them
	CHECK(whole.low.y == doctest::Approx(0.0));
	for (auto const &vertex : mesh.concrete)
		CHECK_FALSE((std::abs(vertex.position.x) < 3.9 && vertex.position.y > 5.95));
}

TEST_CASE("road bridge: the supports between the spans, and girders under a thin slab") {
	auto look{bridge(0.f, 60.f, 3)};
	look.type = road_bridge::kind::girders;
	look.feet = {5.f, 9.f, 5.f};
	road_bridge::mesh mesh;
	road_bridge::build(straight(look, 60.0), mesh);
	CHECK(sound(mesh.concrete));
	CHECK(sound(mesh.steel));
	CHECK(box_of(mesh.concrete, 18.0, 22.0).low.y == doctest::Approx(-3.0));
	CHECK(box_of(mesh.concrete, 38.0, 42.0).low.y == doctest::Approx(-3.0));
	CHECK(box_of(mesh.concrete, 25.0, 35.0).low.y == doctest::Approx(6.0 - road_bridge::slab_depth));
	CHECK(box_of(mesh.steel, 25.0, 35.0).low.y == doctest::Approx(5.0));
}

TEST_CASE("road bridge: one which goes on as the bridge of the next piece has no abutment there") {
	auto layout{straight(bridge(0.f, -1.f), 30.0)};
	layout.closed = {true, false};
	road_bridge::mesh mesh;
	road_bridge::build(layout, mesh);
	CHECK(box_of(mesh.concrete, 25.0, 31.0).low.y == doctest::Approx(5.0));
	layout.shared = {false, true};
	road_bridge::mesh supported;
	road_bridge::build(layout, supported);
	CHECK(box_of(supported.concrete, 25.0, 31.0).low.y == doctest::Approx(0.0));
}

TEST_CASE("road bridge: a wall along its edges") {
	auto look{bridge(0.f, 20.f)};
	look.rails = road_bridge::railing::wall;
	road_bridge::mesh mesh;
	road_bridge::build(straight(look, 20.0), mesh);
	CHECK(sound(mesh.concrete));
	CHECK(mesh.steel.empty());
	CHECK(box_of(mesh.concrete).high.y > 6.8);
}
