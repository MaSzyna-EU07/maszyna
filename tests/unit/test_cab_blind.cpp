#include "stdafx.h"
#include "doctest.h"

#include "model/meshclip.h"
#include "vehicle/cabblind.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

// the roller blinds of the cab (vehicle/cabblind.h): their definition in the .mmd and how the mouse moves them

namespace {

std::optional<cab_blinds::Definition> parse(std::initializer_list<std::string> const Words)
{
	return cab_blinds::Parse(std::vector<std::string>{Words});
}

constexpr double fov{std::numbers::pi / 3.0};

} // namespace

TEST_CASE("cab blind: the definition of one pulled by hand and of one with a cord")
{
	auto const manual{parse({"roleta_l", "-z", "0.85", "manual"})};
	REQUIRE(manual.has_value());
	CHECK(manual->submodel == "roleta_l");
	CHECK(manual->axis == glm::vec3{0.f, 0.f, -1.f});
	CHECK(manual->length == doctest::Approx(0.85));
	CHECK(manual->cord.empty());

	auto const cord{parse({"roleta_p", "x", "1", "cord", "sznurek_p"})};
	REQUIRE(cord.has_value());
	CHECK(cord->axis == glm::vec3{1.f, 0.f, 0.f});
	CHECK(cord->cord == "sznurek_p");
	CHECK(cab_blinds::ParseAxis("+y") == glm::vec3{0.f, 1.f, 0.f});
}

TEST_CASE("cab blind: a wrong definition is none")
{
	CHECK_FALSE(parse({}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.85"}).has_value());
	CHECK_FALSE(parse({"roleta", "down", "0.85", "manual"}).has_value());
	CHECK_FALSE(parse({"roleta", "-", "0.85", "manual"}).has_value());
	for (std::string const length : {"0", "-1", "long", "0.8m", "inf", "nan", ""})
	{
		CAPTURE(length);
		CHECK_FALSE(parse({"roleta", "-z", length, "manual"}).has_value());
	}
	CHECK_FALSE(parse({"roleta", "-z", "0.85", "electric"}).has_value());
	// a cord without its submodel, and a submodel too many
	CHECK_FALSE(parse({"roleta", "-z", "0.85", "cord"}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.85", "manual", "sznurek"}).has_value());
}

TEST_CASE("cab blind: the keys after the mode, in any order, and without them")
{
	auto const cord{parse({"roleta", "-z", "0.67", "cord", "sznurek", "grip", "kaseta"})};
	REQUIRE(cord.has_value());
	CHECK(cord->cord == "sznurek");
	CHECK(cord->grip == "kaseta");
	CHECK(cord->state == 0.f);
	for (auto const &door : {parse({"roleta", "-z", "0.7", "manual", "grip", "kaseta", "state", "0.25"}), parse({"roleta", "-z", "0.7", "manual", "state", "0.25", "grip", "kaseta"})})
	{
		REQUIRE(door.has_value());
		CHECK(door->cord.empty());
		CHECK(door->grip == "kaseta");
		CHECK(door->state == 0.25f);
	}
	auto const plain{parse({"roleta", "-z", "0.7", "manual"})};
	REQUIRE(plain.has_value());
	CHECK(plain->grip.empty());
	CHECK(plain->state == 0.f);
	CHECK(parse({"roleta", "-z", "0.7", "manual", "state", "1.0"})->state == 1.f);
}

TEST_CASE("cab blind: wrong keys after the mode make the definition wrong")
{
	for (std::string const state : {"-0.1", "1.1", "nan", "down", "0.5x", ""})
	{
		CAPTURE(state);
		CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "state", state}).has_value());
	}
	// one without its value, one which isn't there, and each given twice
	CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "grip"}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "state", "1", "grip"}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "handle", "kaseta"}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "grip", "a", "grip", "b"}).has_value());
	CHECK_FALSE(parse({"roleta", "-z", "0.7", "manual", "state", "0", "state", "1"}).has_value());
}

TEST_CASE("cab blind: one whose submodel or cord isn't in the model is left out, one without its grip isn't")
{
	// only whether they are there counts: nothing is read from them
	std::array<std::byte, 3> places{};
	auto *submodel{reinterpret_cast<TSubModel *>(&places[0])};
	auto *cord{reinterpret_cast<TSubModel *>(&places[1])};
	auto *grip{reinterpret_cast<TSubModel *>(&places[2])};
	auto const manual{parse({"roleta", "-z", "0.7", "manual", "grip", "kaseta"})};
	auto const withcord{parse({"roleta", "-z", "0.7", "cord", "sznurek", "grip", "kaseta"})};
	REQUIRE(manual.has_value());
	REQUIRE(withcord.has_value());

	CHECK(cab_blinds::Complete(*manual, {.submodel = submodel, .grip = grip}));
	CHECK(cab_blinds::Complete(*manual, {.submodel = submodel}));
	CHECK_FALSE(cab_blinds::Complete(*manual, {.grip = grip}));

	CHECK(cab_blinds::Complete(*withcord, {.submodel = submodel, .cord = cord}));
	// it would be pulled up by hand
	CHECK_FALSE(cab_blinds::Complete(*withcord, {.submodel = submodel, .grip = grip}));
	CHECK_FALSE(cab_blinds::Complete(*withcord, {.cord = cord}));
}

TEST_CASE("cab blind: the state of the definition is only for a blind without a position")
{
	std::vector<cab_blinds::Blind> const blinds{{.state = 1.f}, {.state = 0.5f}, {}};
	std::vector<float> positions;
	cab_blinds::Start(positions, blinds);
	CHECK(positions == std::vector<float>{1.f, 0.5f, 0.f});
	// back in the cab, or after a snapshot; one of an older .mmd had a blind less
	positions = {0.f, 0.3f};
	cab_blinds::Start(positions, blinds);
	CHECK(positions == std::vector<float>{0.f, 0.3f, 0.f});
	// one kept of more blinds than there are now
	cab_blinds::Start(positions, {});
	CHECK(positions.size() == 3);
}

TEST_CASE("cab blind: moved by what is rolled up and cut at the roller, its edge is there wherever the blind is")
{
	// a sheet 10 cm longer than the way it goes, hanging from the roller
	auto const length{0.6f};
	auto const sheet{0.7f};
	glm::vec3 const axis{0.f, 0.f, -1.f};
	auto const corner = [](float const X, float const Z) { return gfx::basic_vertex{glm::vec3{X, 0.f, Z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{X, -Z}}; };
	gfx::vertex_array const vertices{corner(0.f, 0.f), corner(1.f, 0.f), corner(1.f, -sheet), corner(0.f, -sheet)};
	gfx::index_array const indices{0, 1, 2, 0, 2, 3};
	for (auto const position : {0.f, 0.3f, 1.f})
	{
		CAPTURE(position);
		auto const rolled{cab_blinds::RolledLength(position, length)};
		auto const cut{gfx::ClipTriangles(indices, vertices, {}, -axis, -rolled)};
		auto nearest{sheet};
		auto furthest{0.f};
		for (std::size_t i{0}; i < cut.indices.size(); i += 3)
		{
			auto const &a{cut.vertices[cut.indices[i]].position};
			auto const &b{cut.vertices[cut.indices[i + 1]].position};
			auto const &c{cut.vertices[cut.indices[i + 2]].position};
			// the ones only filling the room up
			if (glm::length(glm::cross(b - a, c - a)) < 1e-6f)
				continue;
			for (auto const &place : {a, b, c})
			{
				auto const down{glm::dot(axis, place - axis * rolled)};
				nearest = std::min(nearest, down);
				furthest = std::max(furthest, down);
			}
		}
		CHECK(nearest == doctest::Approx(0.f).epsilon(1e-4));
		// the end left out when it's rolled up, the whole sheet all the way down
		CHECK(furthest == doctest::Approx(sheet - rolled));
	}
}

TEST_CASE("cab blind: the mouse moves it as far as the cursor goes along it")
{
	cab_blinds::Drag drag{{0.0, 400.0}, 0.25f, false};
	// where the drag starts from, wherever the cursor is put when it's hidden
	CHECK_FALSE(drag.Move({700.0, 900.0}));
	CHECK(drag.Move({700.0, 1000.0}));
	CHECK(drag.Position() == doctest::Approx(0.5));
	// across it nothing moves
	CHECK_FALSE(drag.Move({100.0, 1000.0}));
	CHECK(drag.Move({100.0, 940.0}));
	CHECK(drag.Position() == doctest::Approx(0.35));
	// it stops at its ends, and goes back from them at once
	CHECK(drag.Move({100.0, 5000.0}));
	CHECK(drag.Position() == 1.f);
	CHECK(drag.Move({100.0, 4960.0}));
	CHECK(drag.Position() == doctest::Approx(0.9));
	CHECK(drag.Move({100.0, 0.0}));
	CHECK(drag.Position() == 0.f);
}

TEST_CASE("cab blind: along one seen aslant only the part of the move along it counts")
{
	cab_blinds::Drag drag{{300.0, 400.0}, 0.f, false};
	drag.Move({0.0, 0.0});
	drag.Move({150.0, 200.0});
	CHECK(drag.Position() == doctest::Approx(0.5));
	drag.Move({150.0 + 400.0, 200.0 - 300.0});
	CHECK(drag.Position() == doctest::Approx(0.5));
}

TEST_CASE("cab blind: one with a cord is only pulled down by hand")
{
	cab_blinds::Drag drag{{0.0, 400.0}, 0.5f, true};
	drag.Move({0.0, 0.0});
	CHECK_FALSE(drag.Move({0.0, -200.0}));
	CHECK(drag.Position() == 0.5f);
	CHECK(drag.Move({0.0, -100.0}));
	CHECK(drag.Position() == doctest::Approx(0.75));
}

TEST_CASE("cab blind: the cord rolls it up at a steady speed, to its end")
{
	auto const step{static_cast<float>(cab_blinds::roll_speed * 0.5 / 0.9)};
	auto const once{cab_blinds::RolledUp(1.f, 0.9f, 0.5)};
	CHECK(once == doctest::Approx(1.f - step));
	CHECK(cab_blinds::RolledUp(once, 0.9f, 0.5) == doctest::Approx(1.f - 2.f * step));
	CHECK(cab_blinds::RolledUp(once, 0.9f, 0.0) == once);
	CHECK(cab_blinds::RolledUp(0.01f, 0.9f, 1.0) == 0.f);
}

TEST_CASE("cab blind: the way of the blind on the screen")
{
	auto const height{1000.0};
	auto const scale{0.5 * height / std::tan(0.5 * fov)};
	// a metre down, two metres ahead: down the screen
	auto const ahead{cab_blinds::OnScreen({0.0, 0.0, -2.0}, {0.0, -1.0, 0.0}, fov, height)};
	CHECK(ahead.x == doctest::Approx(0.0));
	CHECK(ahead.y == doctest::Approx(0.5 * scale));
	// the same as the places themselves go on the screen, off its middle and going away as well
	glm::dvec3 const place{0.4, 0.3, -1.5};
	glm::dvec3 const way{0.2, -0.8, -0.3};
	auto const shown = [scale](glm::dvec3 const &Point) { return glm::dvec2{scale * Point.x / -Point.z, -scale * Point.y / -Point.z}; };
	auto const step{1e-5};
	auto const expected{(shown(place + way * step) - shown(place)) / step};
	auto const moved{cab_blinds::OnScreen(place, way, fov, height)};
	CHECK(moved.x == doctest::Approx(expected.x).epsilon(1e-3));
	CHECK(moved.y == doctest::Approx(expected.y).epsilon(1e-3));
	// along the line of sight, and behind the camera: still a way the mouse can go
	CHECK(cab_blinds::OnScreen({0.0, 0.0, -1.0}, {0.0, 0.0, -1.0}, fov, height) == glm::dvec2{0.0, 150.0});
	CHECK(glm::length(cab_blinds::OnScreen({0.0, 0.0, -5.0}, {0.05, 0.0, 0.0}, fov, height)) == doctest::Approx(150.0));
	CHECK(std::isfinite(cab_blinds::OnScreen({0.5, 0.0, 1.0}, {0.0, -1.0, 0.0}, fov, height).y));
}
