#include "stdafx.h"
#include "doctest.h"

#include "vehicle/cabblind.h"

#include <cmath>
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
