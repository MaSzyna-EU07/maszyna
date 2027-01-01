#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/catenary_follow.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// the catenary goes up and down with the tracks under it (world/catenary_follow.h), and what was raised together stands as if all of it
// had been put up anew. The scene of gantries.txt: gantries over the tracks at x = 0 and x = 8, single poles by the one at x = -40

namespace {

using enum catenary_raise::element;

struct loaded {
	explicit loaded(std::string const &scene, std::string const &more = {}) {
		auto const data{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/"};
		catenary_scene_data(data + "catalogue/");
		catenary::types().directory(data + "catalogue/");
		Global.bLoadTraction = true;
		std::ifstream const file{data + "scenes/" + scene};
		std::ostringstream text;
		text << file.rdbuf() << more;
		cParser parser{text.str(), cParser::buffer_TEXT, "", true};
		for (auto word{parser.getToken<std::string>()}; false == word.empty(); word = parser.getToken<std::string>()) {
			if (word != "node") {
				continue;
			}
			auto const rangeMax{parser.getToken<double>()};
			auto const rangeMin{parser.getToken<double>()};
			auto const name{parser.getToken<std::string>(false)};
			auto const type{parser.getToken<std::string>()};
			catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
		}
		catenary_scene_resolve();
		catenary_scene_refresh();
	}
	~loaded() { Global.bLoadTraction = traction; }
	loaded(loaded const &) = delete;
	loaded &operator=(loaded const &) = delete;

	bool traction{Global.bLoadTraction};
	test::catenary_world::session session{test::catenary_world::fittings::none};
};

// level tracks along z at x = 0, 8 and -40, so many metres up
struct level_tracks : catenary::rails {
	std::array<std::optional<double>, 3> heights{0.0, 0.0, 0.0};
	double end{1000.0}; // no track farther along z

	std::optional<double> under(glm::dvec3 const &wire) const override {
		std::array<double, 3> const axes{0.0, 8.0, -40.0};
		for (std::size_t track = 0; track < axes.size(); ++track) {
			if (std::abs(wire.x - axes[track]) < 2.0 && wire.z < end) {
				return heights[track];
			}
		}
		return std::nullopt;
	}
	std::optional<double> beside(glm::dvec3 const &pole, glm::dvec3 const &wire) const override { return pole.z < end ? under({wire.x, wire.y, pole.z}) : std::nullopt; }
};

struct everywhere : catenary::rails_changed {
	using rails_changed::rails_changed;
	bool touches(glm::dvec3 const &) const override { return true; }
};

std::size_t named(std::string_view const name) {
	for (std::size_t index = 0; index < catenary_scene_size(); ++index) {
		if (auto const *data{catenary_scene_get(index)}; data != nullptr && data->name == name) {
			return index;
		}
	}
	return catenary_scene_size();
}
double wire(std::string_view const name) { return catenary_scene_get(named(name))->at[1]; }
double leg(std::string_view const name) {
	for (std::size_t index = 0; index < catenary_gantry_size(); ++index) {
		if (auto const *data{catenary_gantry_get(index)}; data != nullptr && data->name == name) {
			return data->points[1][1];
		}
	}
	return NAN;
}
double anchorage(std::string_view const name) {
	for (std::size_t index = 0; index < catenary_anchor_size(); ++index) {
		if (auto const *data{catenary_anchor_get(index)}; data != nullptr && data->name == name) {
			return data->pole[1];
		}
	}
	return NAN;
}

void finish() {
	while (catenary_scene_raising()) {
		catenary_scene_frame({});
	}
}

catenary::follower::outcome change(catenary::follower &follower, level_tracks &tracks, level_tracks const &now) {
	auto outcome{follower.follow(everywhere{tracks, now})};
	catenary_scene_raise(outcome.raises);
	finish();
	tracks = now;
	return outcome;
}

std::multiset<std::string, std::less<>> standing() {
	std::multiset<std::string, std::less<>> lines;
	std::istringstream dump{test::catenary_world::dump(true)};
	for (std::string line; std::getline(dump, line);) {
		lines.insert(line);
	}
	return lines;
}

} // namespace

TEST_CASE("catenary follow: what's raised at once stands as if put up anew") {
	for (auto const *scene : {"gantries.txt", "mixed-1-bare.txt", "mixed-2-bare.txt"}) {
		CAPTURE(scene);
		loaded const world{scene};
		std::vector<catenary_raise> raises;
		for (auto const &structure : catenary_scene_structures_standing()) {
			for (auto const index : structure.suspensions) { raises.emplace_back(suspension, index, 0.25); }
			for (auto const index : structure.gantries) { raises.emplace_back(gantry, index, 0.25); }
			for (auto const index : structure.anchors) { raises.emplace_back(anchor, index, 0.25); }
		}
		catenary_scene_raise(raises);
		CHECK(catenary_scene_raising());
		finish();
		auto const raised{standing()};
		catenary_scene_refresh();
		CHECK(raised == standing());
	}
}

TEST_CASE("catenary follow: a gantry goes whole, with its drops and the anchorings on it") {
	loaded const world{"gantries.txt"};
	catenary::follower follower;
	level_tracks tracks;
	level_tracks raised;
	raised.heights = {0.3, 0.3, 0.0};
	auto const outcome{change(follower, tracks, raised)};
	CHECK(outcome.uneven.empty());
	for (auto const *name : {"a0", "d0", "a4", "d4"}) {
		CHECK(wire(name) == doctest::Approx(5.8));
	}
	CHECK(leg("g2") == doctest::Approx(0.3));
	CHECK(anchorage("kb") == doctest::Approx(0.3)); // on the drop d0
	CHECK(anchorage("kg") == doctest::Approx(0.3)); // on a leg of g4
	CHECK(wire("c1") == doctest::Approx(5.5));
}

TEST_CASE("catenary follow: tracks which go apart lead the gantry by the higher one, whatever the order") {
	loaded const world{"gantries.txt"};
	catenary::follower follower;
	level_tracks tracks;
	auto now{tracks};
	now.heights[0] = 0.1;
	auto outcome{change(follower, tracks, now)};
	CHECK(outcome.uneven.size() == 5);
	CHECK(outcome.uneven.front().by == doctest::Approx(0.1));
	CHECK(wire("a1") == doctest::Approx(5.6));
	CHECK(wire("d1") == doctest::Approx(5.6));
	// the other track after it: the gantry is already there
	now.heights[1] = 0.1;
	outcome = change(follower, tracks, now);
	CHECK(outcome.raises.empty());
	CHECK(outcome.uneven.empty());
	CHECK(wire("d1") == doctest::Approx(5.6));
	// one track down: the wires over the other stay where they are over it
	now.heights[0] = -0.2;
	change(follower, tracks, now);
	CHECK(wire("a1") == doctest::Approx(5.6));
	// all taken back
	now.heights = {0.0, 0.0, 0.0};
	change(follower, tracks, now);
	CHECK(wire("a1") == doctest::Approx(5.5));
	CHECK(leg("g1") == doctest::Approx(0.0));
}

TEST_CASE("catenary follow: the height set by hand over the rail stays") {
	loaded const world{"gantries.txt"};
	catenary::follower follower;
	level_tracks tracks;
	auto now{tracks};
	now.heights[2] = 0.1;
	change(follower, tracks, now);
	auto data{*catenary_scene_get(named("c1"))};
	data.at[1] += 0.15;
	catenary_scene_update(named("c1"), data);
	now.heights[2] = 0.3;
	change(follower, tracks, now);
	CHECK(wire("c0") == doctest::Approx(5.8));
	CHECK(wire("c1") == doctest::Approx(5.95));
}

TEST_CASE("catenary follow: the pole of an anchoring goes with the track, past its end with the last pole") {
	loaded const world{"gantries.txt", "node -1 0 lc chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C anchor_start kc suspensions c0 c1 c2 c3 endchain\n"};
	catenary::follower follower;
	level_tracks tracks;
	auto now{tracks};
	now.heights[2] = 0.2;
	change(follower, tracks, now);
	CHECK(anchorage("kc") == doctest::Approx(0.2));
	// no track under c3 any more: it stands between the end and c2
	tracks.end = 140.0;
	now.end = 140.0;
	now.heights[2] = 0.5;
	follower.forget();
	change(follower, tracks, now);
	CHECK(wire("c2") == doctest::Approx(6.0));
	CHECK(wire("c3") == doctest::Approx(6.0));
}

TEST_CASE("catenary follow: pull-offs over many tracks go with the pole their rope comes from") {
	loaded const world{"mixed-1-bare.txt"};
	auto const structures{catenary_scene_structures_standing()};
	auto const p0{named("p0")};
	auto const found{std::ranges::find_if(structures, [p0](catenary_structure const &structure) { return std::ranges::find(structure.suspensions, p0) != structure.suspensions.end(); })};
	REQUIRE(found != structures.end());
	CHECK(std::ranges::find(found->suspensions, named("p1")) != found->suspensions.end());
	CHECK(found->gantries.empty());
}
