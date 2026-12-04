#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_model.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>

// the models of the poles of the power lines (world/powerline_model.h): as tall as the catalogue says, the conductors fixed
// where the fittings hold them, the luminaires lit as their sheets say

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_UNIT_TESTS_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

// the lowest and the highest point of a mesh
std::pair<double, double> heights(t3d::MeshPart const &Part)
{
	auto const [low, high]{std::ranges::minmax(Part.points, {}, [](glm::dvec3 const &Point) { return Point.y; })};
	return {low.y, high.y};
}

t3d::MeshPart const &mesh(t3d::Model const &Model, std::string_view Name)
{
	auto const found{std::ranges::find(Model.Meshes(), Name, &t3d::MeshPart::name)};
	REQUIRE(found != Model.Meshes().end());
	return *found;
}

} // namespace

TEST_CASE("power line model: a spun pole stands as high above the ground as its length less its embedment")
{
	auto const catalogue{realCatalogue()};
	auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E10,5/12"})};
	REQUIRE(pole.error.empty());
	CHECK(pole.height == doctest::Approx(8.5));
	auto const [low, high]{heights(mesh(pole.model, "pole"))};
	CHECK(low == doctest::Approx(-0.5));
	CHECK(high == doctest::Approx(8.5));
	// the top as thick as the catalogue says
	auto const &points{mesh(pole.model, "pole").points};
	auto widest{0.0};
	for (auto const &point : points)
	{
		if (point.y > 8.499)
		{
			widest = std::max(widest, std::hypot(point.x, point.z));
		}
	}
	CHECK(widest == doctest::Approx(0.109).epsilon(1e-3));
	// set deeper by the editor, it stands lower
	auto const deeper{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E10,5/12", .depth = 2.5})};
	CHECK(deeper.height == doctest::Approx(8.0));
}

TEST_CASE("power line model: a ZN pole is open between its branches")
{
	auto const catalogue{realCatalogue()};
	auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::zn, .code = "ZN10/200"})};
	REQUIRE(pole.error.empty());
	CHECK(pole.height == doctest::Approx(8.2));
	// in the middle of an opening there's no concrete in the middle of the side along the line
	auto const &points{mesh(pole.model, "pole").points};
	auto const opening{0.5 * (3.06 + 3.06 + (7.84 - 3.06 - 8 * 0.06) / 9.0) - 1.8};
	auto const middle{std::ranges::any_of(points, [opening](glm::dvec3 const &Point) { return std::abs(Point.y - opening) < 0.01 && std::abs(Point.x) < 0.02; })};
	CHECK_FALSE(middle);
}

TEST_CASE("power line model: the conductors are fixed where the fittings hold them")
{
	auto const catalogue{realCatalogue()};
	auto const bundle{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E12/6", .fitting = powerline::Fitting::clamp, .fittingCode = "ABC-bracket"})};
	REQUIRE(bundle.error.empty());
	REQUIRE(bundle.attachments.size() == 1);
	auto const &clamp{*catalogue.FindClamp("ABC-bracket")};
	auto const height{12.0 - 2.0};
	CHECK(bundle.attachments[0].y == doctest::Approx(height - clamp.drop - clamp.height));
	// out of the face of the pole, square to the line
	CHECK(bundle.attachments[0].x == doctest::Approx(0.0));
	CHECK(bundle.attachments[0].z > clamp.offset + 0.1);

	auto const phases{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E12/10", .fitting = powerline::Fitting::crossarm, .fittingCode = "SN-flat"})};
	REQUIRE(phases.error.empty());
	auto const &arm{*catalogue.FindCrossarm("SN-flat")};
	REQUIRE(phases.attachments.size() == arm.positions.size());
	for (std::size_t i = 0; i < arm.positions.size(); ++i)
	{
		CHECK(phases.attachments[i].z == doctest::Approx(arm.positions[i]));
		CHECK(phases.attachments[i].y == doctest::Approx(height - arm.drop + arm.section + arm.insulatorHeight));
	}
}

TEST_CASE("power line model: a luminaire shines as its sheet says, switched by the lights of the instance")
{
	auto const catalogue{realCatalogue()};
	auto const pole{
	    powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5", .lamps = {{"W1-150/5", "BRP102-LED110", 0.0}, {"W1-150/5", "BRP102-LED110", 180.0}}})};
	REQUIRE(pole.error.empty());
	REQUIRE(pole.model.Lights().size() == 2);
	auto const &lamp{*catalogue.FindLuminaire("BRP102-LED110")};
	for (auto const &light : pole.model.Lights())
	{
		CHECK(light.parent == "Light_On00");
		// down, tilted no more than the arm
		CHECK(light.direction.y < -std::cos(0.1));
		CHECK(light.falloffAngle == doctest::Approx(120.0));
		CHECK(light.hotspotAngle == doctest::Approx(60.0));
		// 9680 lm over the solid angle of a cone of 120 degrees (pi sr), against 3183 cd
		CHECK(light.hotspotPower == doctest::Approx(100.0 * lamp.flux / std::numbers::pi / 3183.0));
		// a light of 4000 K: white with a little less blue
		CHECK(light.colour.r == doctest::Approx(255.0));
		CHECK(light.colour.b < light.colour.g);
		CHECK(light.colour.b > 150.0);
		// on the side the arm reaches to, out of the pole, high
		CHECK(light.position.y > pole.height);
	}
	CHECK(pole.model.Lights()[0].position.z > 1.0);
	CHECK(pole.model.Lights()[1].position.z < -1.0);
	CHECK(mesh(pole.model, "Light_On00").selfIllum == t3d::SelfIllumAlways);
	CHECK_FALSE(mesh(pole.model, "Light_Off00").points.empty());
	// a beam given by the sheet is the cone
	auto const streetos{powerline::ConeOf(*catalogue.FindLuminaire("STREETOS-100"))};
	CHECK(streetos.falloff == doctest::Approx(130.0));
	CHECK(streetos.hotspot == doctest::Approx(80.0));
}

TEST_CASE("power line model: the colour of a light follows its colour temperature")
{
	auto const sodium{powerline::ColourOf(2000.0)};
	CHECK(sodium.r == doctest::Approx(255.0));
	CHECK(sodium.g > sodium.b);
	CHECK(sodium.b < 60.0);
	auto const daylight{powerline::ColourOf(6600.0)};
	CHECK(daylight.r > 250.0);
	CHECK(daylight.g > 245.0);
	CHECK(daylight.b > 245.0);
	auto const cold{powerline::ColourOf(10000.0)};
	CHECK(cold.b == doctest::Approx(255.0));
	CHECK(cold.r < cold.b);
}

TEST_CASE("power line model: the same pole, the same file; a missing part told")
{
	auto const catalogue{realCatalogue()};
	powerline::PoleSpec const spec{
	    .family = powerline::PoleFamily::spun, .code = "E12/10", .fitting = powerline::Fitting::clamp, .fittingCode = "ABC-bracket", .lamps = {{"W1-100/5", "SGS102-150", 90.0}}};
	auto const one{powerline::BuildPole(catalogue, spec)};
	auto const two{powerline::BuildPole(catalogue, spec)};
	REQUIRE(one.error.empty());
	CHECK(one.model.Text({0.0, 0.0, 0.0}) == two.model.Text({0.0, 0.0, 0.0}));
	auto const name{powerline::ModelName(spec, 2.0)};
	CHECK(name == "E12_10_d200_ABC-bracket_W1-100_5-SGS102-150-90.t3d");
	CHECK(name.find_first_of("/\\ ,;()") == std::string::npos);

	auto missing{spec};
	missing.code = "E99/1";
	CHECK_FALSE(powerline::BuildPole(catalogue, missing).error.empty());
	missing = spec;
	missing.fittingCode = "no-such-clamp";
	auto const broken{powerline::BuildPole(catalogue, missing)};
	CHECK_FALSE(broken.error.empty());
	CHECK(broken.model.Meshes().empty());
	missing = spec;
	missing.lamps.front().luminaire = "no-such-lamp";
	CHECK_FALSE(powerline::BuildPole(catalogue, missing).error.empty());
}
