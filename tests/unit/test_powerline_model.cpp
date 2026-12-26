#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_model.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

// the models of the poles of the power lines (world/powerline_model.h): as tall as the catalogue says, the conductors fixed
// where the fittings hold them, the luminaires lit as their sheets say

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

// the lowest and the highest point of a mesh
std::pair<double, double> heights(t3d::MeshPart const &Part)
{
	auto const [low, high]{std::ranges::minmax(Part.points, {}, [](glm::dvec3 const &Point) { return Point.y; })};
	return {low.y, high.y};
}

// the real catalogue with Extra lines added, or with the lines of a kind and a code (Drop: "<kind> <code> ") left out
powerline::Catalog changedCatalogue(std::string_view Extra, std::string_view Drop = {})
{
	std::ifstream file{std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt", std::ios::binary};
	std::string text;
	for (std::string line; std::getline(file, line);)
	{
		if (Drop.empty() || false == line.starts_with(Drop))
		{
			text += line + "\n";
		}
	}
	powerline::Catalog catalogue;
	catalogue.Parse(text + std::string{Extra});
	for (auto const &error : catalogue.Errors())
	{
		INFO("line ", error.line, ": ", error.text);
		CHECK(false);
	}
	return catalogue;
}

// the highest point of the meshes of the model of these names
double highest(t3d::Model const &Model, std::initializer_list<std::string_view> const Names)
{
	auto top{-1e9};
	for (auto const &part : Model.Meshes())
	{
		if (std::ranges::find(Names, part.name) == Names.end())
		{
			continue;
		}
		for (auto const &point : part.points)
		{
			top = std::max(top, point.y);
		}
	}
	return top;
}

// a pole of a line with a bundle clamp and the lamps
powerline::PoleSpec lineLamps(std::string_view Code, std::vector<powerline::LampSpec> Lamps)
{
	return {.family = powerline::PoleFamily::spun, .code = std::string{Code}, .fitting = powerline::Fitting::clamp, .fittingCode = "ABC-bracket", .lamps = std::move(Lamps)};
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

// the widest a mesh reaches out of the axis of the pole across (x)
double widest(t3d::MeshPart const &Part)
{
	return std::ranges::max(Part.points, {}, [](glm::dvec3 const &Point) { return std::abs(Point.x); }).x;
}

TEST_CASE("power line model: a steel pole on a flange stands on its foundation, one set in the ground as deep as its maker says")
{
	auto const catalogue{realCatalogue()};
	auto const flange{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "S-80PC-3"})};
	REQUIRE(flange.error.empty());
	CHECK(flange.depth == doctest::Approx(0.0));
	CHECK(flange.height == doctest::Approx(8.0));
	auto const [shaftLow, shaftHigh]{heights(mesh(flange.model, "pole"))};
	CHECK(shaftLow == doctest::Approx(0.0));
	CHECK(shaftHigh == doctest::Approx(8.0));
	// the top of the foundation 2 cm over the ground (not in its plane), 0.3 m square, drawn down into it; the plate round the
	// bolts on it
	auto const &foundation{mesh(flange.model, "foundation")};
	auto const [footLow, footHigh]{heights(foundation)};
	CHECK(footLow == doctest::Approx(-0.5));
	CHECK(footHigh == doctest::Approx(0.02));
	CHECK(std::abs(widest(foundation)) == doctest::Approx(0.15));
	auto const &plate{mesh(flange.model, "fittings")};
	auto const [plateLow, plateHigh]{heights(plate)};
	CHECK(plateLow == doctest::Approx(0.02));
	CHECK(plateHigh == doctest::Approx(0.04));
	CHECK(std::abs(widest(plate)) == doctest::Approx(0.15)); // 200 mm between the bolts and 50 mm past them each way
	// a flange pole isn't set in the ground: a depth of the editor is refused, none at all taken
	auto const deeper{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "S-80PC-3", .depth = 1.0})};
	CHECK(deeper.error.find("flange") != std::string::npos);
	CHECK(deeper.model.Meshes().empty());
	auto const level{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "S-80PC-3", .depth = 0.0})};
	CHECK(level.error.empty());
	CHECK(level.height == doctest::Approx(8.0));

	auto const buried{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "SSO60/80/3"})};
	REQUIRE(buried.error.empty());
	CHECK(buried.depth == doctest::Approx(1.1));
	CHECK(buried.height == doctest::Approx(8.0));
	CHECK(std::ranges::find(buried.model.Meshes(), std::string_view{"foundation"}, &t3d::MeshPart::name) == buried.model.Meshes().end());
	auto const [buriedLow, buriedHigh]{heights(mesh(buried.model, "pole"))};
	CHECK(buriedLow == doctest::Approx(-0.5));
	CHECK(buriedHigh == doctest::Approx(8.0));
	// set deeper by the editor, it stands lower; as deep as it's long, it isn't a pole
	auto const lower{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "SSO60/80/3", .depth = 1.5})};
	CHECK(lower.height == doctest::Approx(7.6));
	auto const sunk{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "SSO60/80/3", .depth = 9.1})};
	CHECK_FALSE(sunk.error.empty());
	auto const unknown{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "EOP12/2,5"})};
	CHECK_FALSE(unknown.error.empty());
}

TEST_CASE("power line model: a steel pole carries its arms on its head, its shaft steel")
{
	auto const catalogue{realCatalogue()};
	auto const pole{
	    powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = "S-100PC-3", .lamps = {{"W1-150/5", "BRP102-LED110", 0.0}, {"W1-150/5", "BRP102-LED110", 180.0}}})};
	REQUIRE(pole.error.empty());
	REQUIRE(pole.model.Lights().size() == 2);
	REQUIRE(pole.feet.size() == 2);
	for (auto const &foot : pole.feet)
	{
		// on the axis of the pole at its top, as on a lighting pole, not on its side below it
		CHECK(foot.y == doctest::Approx(pole.height));
		CHECK(std::hypot(foot.x, foot.z) == doctest::Approx(0.0));
	}
	for (auto const &light : pole.model.Lights())
	{
		CHECK(light.position.y > pole.height);
	}
	auto const concrete{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5"})};
	CHECK(mesh(pole.model, "pole").colour != mesh(concrete.model, "pole").colour);
}

TEST_CASE("power line model: a park pole lower than the clearance over the ground carries its luminaire on its head")
{
	// the four steel poles under 4 m, on a flange and set in the ground: the clearance over the ground is for what hangs beside a
	// pole, not for the lamp on the head of one carrying no conductors
	auto const catalogue{realCatalogue()};
	auto const lowest{catalogue.ClearanceHeight("fittings_ground").value()};
	for (auto const *const code : {"SSO60/30/3P", "SSO60/35/3P", "SSO60/30/3", "SSO60/35/3"})
	{
		INFO(code);
		auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::steel, .code = code, .lamps = {{"W1-50/0", "SGS102-150", 0.0}}})};
		REQUIRE(pole.error.empty());
		CHECK(pole.height < lowest);
		REQUIRE(pole.feet.size() == 1);
		CHECK(pole.feet.front().y == doctest::Approx(pole.height));
		CHECK(pole.model.Lights().size() == 1);
	}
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
	// each bowl under the mesh the lights switch, lit or not
	for (auto const *const name : {"bowl1", "bowl2"})
	{
		auto const &lit{mesh(pole.model, std::string{name} + ".on")};
		CHECK(lit.parent == "Light_On00");
		CHECK(lit.selfIllum == t3d::SelfIllumAlways);
		CHECK_FALSE(lit.points.empty());
		auto const &dark{mesh(pole.model, std::string{name} + ".off")};
		CHECK(dark.parent == "Light_Off00");
		CHECK_FALSE(dark.points.empty());
	}
	// the wider beam the sheet gives is the cone, its full intensity in the half of it
	auto const streetos{powerline::ConeOf(*catalogue.FindLuminaire("STREETOS-100"))};
	CHECK(streetos.falloff == doctest::Approx(130.0));
	CHECK(streetos.hotspot == doctest::Approx(65.0));
}

TEST_CASE("power line model: the colour of a light follows its colour temperature")
{
	auto const sodium{powerline::ColourOf(2000.0)};
	CHECK(sodium.r == doctest::Approx(255.0));
	CHECK(sodium.g > sodium.b);
	CHECK(sodium.b < 60.0);
	auto const daylightColour{powerline::ColourOf(6600.0)};
	CHECK(daylightColour.r > 250.0);
	CHECK(daylightColour.g > 245.0);
	CHECK(daylightColour.b > 245.0);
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
	auto const name{powerline::ModelName(spec, one)};
	CHECK(name.starts_with("e12-10_abc-bracket_1x-w1-100-5-sgs102-150_d200_"));
	CHECK(name.ends_with(".t3d"));
	CHECK(name.size() == std::string_view{"e12-10_abc-bracket_1x-w1-100-5-sgs102-150_d200_"}.size() + 8 + 4);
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

TEST_CASE("power line model: luminaires of other colours share a pole, each bowl of its own colour")
{
	auto const catalogue{realCatalogue()};
	auto const pole{powerline::BuildPole(catalogue, lineLamps("E12/10", {{"W1-150/5", "SGS102-150", 0.0}, {"W1-150/5", "BRP102-LED110", 180.0}}))};
	REQUIRE(pole.error.empty());
	CHECK(mesh(pole.model, "bowl1.on").colour != mesh(pole.model, "bowl2.on").colour);
	CHECK(mesh(pole.model, "bowl1.on").colour == glm::ivec3{glm::round(powerline::ColourOf(2000.0))});
	// the meshes the lights switch hold only the bowls
	CHECK(mesh(pole.model, "Light_On00").points.empty());
	CHECK(mesh(pole.model, "Light_Off00").points.empty());
	CHECK(pole.model.Text(glm::dvec3{0.0}).find("Light_On00") != std::string::npos);
}

TEST_CASE("power line model: a luminaire is tilted by its arm and by itself, within its sheet and 45 degrees")
{
	auto const catalogue{changedCatalogue("luminaire SET-0-15 maker=m name=n power=50 flux=5000 cct=3000 tilt=0-15 spigot=42-60 length=600 width=250 height=100 src=philips_sgs102\n"
	                                      "luminaire STEEP-30 maker=m name=n power=50 flux=5000 cct=3000 tilt=30 spigot=42-60 length=600 width=250 height=100 src=philips_sgs102\n")};
	auto const tiltOf = [&catalogue](powerline::LampSpec const &Lamp) {
		auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5", .lamps = {Lamp}})};
		INFO(pole.error);
		REQUIRE(pole.error.empty());
		REQUIRE(pole.model.Lights().size() == 1);
		// the light shines down the up of the luminaire: tilted from the plumb as much as the luminaire from the level
		return std::acos(-pole.model.Lights().front().direction.y) * 180.0 / std::numbers::pi;
	};
	// the arm's 10 and the sheet's 15
	CHECK(tiltOf({"W1-150/10", "SGS102-150", 0.0}) == doctest::Approx(25.0));
	// a level luminaire: the arm's alone; a tilt of 0 asked for is 0, not the arm's
	CHECK(tiltOf({"W1-150/10", "BRP102-LED110", 0.0}) == doctest::Approx(10.0));
	CHECK(tiltOf({"W1-150/0", "SET-0-15", 0.0, 0.0}) == doctest::Approx(0.0));
	// a range: its lowest, or the one asked for in it
	CHECK(tiltOf({"W1-150/5", "SET-0-15", 0.0}) == doctest::Approx(5.0));
	CHECK(tiltOf({"W1-150/5", "SET-0-15", 0.0, 10.0}) == doctest::Approx(15.0));
	// up to 45 together
	CHECK(tiltOf({"W1-150/15", "STEEP-30", 0.0}) == doctest::Approx(45.0));
	auto const fault = [&catalogue](powerline::LampSpec const &Lamp) {
		auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5", .lamps = {Lamp}})};
		CHECK(pole.model.Meshes().empty());
		return pole.error;
	};
	CHECK_FALSE(fault({"W1-150/20", "STEEP-30", 0.0}).empty());
	CHECK_FALSE(fault({"W1-150/5", "SET-0-15", 0.0, 20.0}).empty());
	CHECK_FALSE(fault({"W1-150/5", "SET-0-15", 0.0, -5.0}).empty());
	CHECK_FALSE(fault({"W1-150/5", "SGS102-150", 0.0, 10.0}).empty());
}

TEST_CASE("power line model: a luminaire may be rolled or turned as it's mounted, by 10 degrees at most")
{
	auto const catalogue{realCatalogue()};
	auto const lampOf = [&catalogue](powerline::LampSpec const &Lamp) {
		auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5", .lamps = {Lamp}})};
		INFO(pole.error);
		REQUIRE(pole.model.Lights().size() == 1);
		return pole.model.Lights().front();
	};
	// the arm out along +z: a level luminaire shines straight down
	auto const straight{lampOf({"W1-150/0", "BRP102-LED110", 0.0})};
	CHECK(straight.direction.y == doctest::Approx(-1.0));
	// rolled about the arm: the light leans aside (x), not along the arm
	auto const rolled{lampOf({"W1-150/0", "BRP102-LED110", 0.0, std::nullopt, 10.0, 0.0})};
	CHECK(std::abs(rolled.direction.x) == doctest::Approx(std::sin(10.0 * std::numbers::pi / 180.0)));
	CHECK(rolled.direction.z == doctest::Approx(0.0));
	// turned aside: the luminaire reaches out a little aside, still shining straight down
	auto const turned{lampOf({"W1-150/0", "BRP102-LED110", 0.0, std::nullopt, 0.0, 10.0})};
	CHECK(turned.direction.y == doctest::Approx(-1.0));
	CHECK(turned.position.x != doctest::Approx(straight.position.x));
	// past the slack of a mounting: an error, either way
	for (auto const &[roll, turn] : {std::pair{10.5, 0.0}, std::pair{-11.0, 0.0}, std::pair{0.0, 10.6}, std::pair{0.0, -12.0}})
	{
		INFO(roll, " ", turn);
		CHECK_FALSE(powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5", .lamps = {{"W1-150/0", "BRP102-LED110", 0.0, std::nullopt, roll, turn}}})
		                .error.empty());
	}
}

TEST_CASE("power line model: an arm with its luminaire keeps clear below the conductors, the fittings clear over the ground")
{
	auto const catalogue{realCatalogue()};
	auto const gap{catalogue.ClearanceHeight("arm_conductors").value()};
	for (auto const *const arm : {"W1-50/0", "W1-150/20", "W1-250/20"})
	{
		INFO(arm);
		auto const pole{powerline::BuildPole(catalogue, lineLamps("E12/10", {{arm, "SGS102-150", 0.0}}))};
		REQUIRE(pole.error.empty());
		REQUIRE(pole.attachments.size() == 1);
		CHECK(highest(pole.model, {"arms", "luminaires", "bowl1.on", "bowl1.off"}) <= pole.attachments.front().y - gap + 1e-9);
		// and no higher than it would be without the conductors
		REQUIRE(pole.feet.size() == 1);
		CHECK(pole.feet.front().y <= pole.height - 0.6 + 1e-9);
	}
	// a pole without fittings takes its arm 0.6 m below its top, as before
	auto const bare{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E12/10", .lamps = {{"W1-150/5", "SGS102-150", 0.0}}})};
	REQUIRE(bare.error.empty());
	CHECK(bare.feet.front().y == doctest::Approx(bare.height - 0.6));
	// set so deep the fittings come lower than 4 m over the ground: an error, nothing made
	auto deep{lineLamps("E9/6", {{"W1-150/5", "SGS102-150", 0.0}})};
	deep.depth = 5.0;
	auto const sunk{powerline::BuildPole(catalogue, deep)};
	CHECK_FALSE(sunk.error.empty());
	CHECK(sunk.model.Meshes().empty());
	CHECK(sunk.attachments.empty());
	deep.lamps.clear();
	CHECK_FALSE(powerline::BuildPole(catalogue, deep).error.empty());
	// a bare pole set as deep has nothing to keep clear
	deep.fitting = powerline::Fitting::none;
	CHECK(powerline::BuildPole(catalogue, deep).error.empty());
}

TEST_CASE("power line model: what the lamps and the fittings need of the catalogue is there, or an error")
{
	auto const withLamp{lineLamps("E12/10", {{"W1-150/5", "SGS102-150", 0.0}})};
	CHECK_FALSE(powerline::BuildPole(changedCatalogue({}, "photometry "), withLamp).error.empty());
	CHECK_FALSE(powerline::BuildPole(changedCatalogue({}, "clearance arm_conductors "), withLamp).error.empty());
	CHECK_FALSE(powerline::BuildPole(changedCatalogue({}, "clearance fittings_ground "), withLamp).error.empty());
	// a pole with nothing on it needs none of them
	powerline::PoleSpec const bare{.family = powerline::PoleFamily::spun, .code = "E12/10"};
	CHECK(powerline::BuildPole(changedCatalogue({}, "photometry "), bare).error.empty());
	CHECK(powerline::BuildPole(changedCatalogue({}, "clearance fittings_ground "), bare).error.empty());
}

TEST_CASE("power line model: a luminaire whose model or skin isn't a single word is an error of the pole, not an exception")
{
	auto const catalogue{changedCatalogue("luminaire SPACED-SKIN maker=m name=n power=50 flux=5000 cct=3000 tilt=0 spigot=42-60 length=600 width=250 "
	                                      "height=100 src=philips_sgs102 model=lamps/spaced skin=\"two words\"\n"
	                                      "luminaire SPACED-MODEL maker=m name=n power=50 flux=5000 cct=3000 tilt=0 spigot=42-60 length=600 width=250 "
	                                      "height=100 src=philips_sgs102 model=\"lamps/two words\"\n")};
	for (auto const *code : {"SPACED-SKIN", "SPACED-MODEL"})
	{
		CAPTURE(code);
		auto const spec{lineLamps("E12/10", {{"W1-150/5", code, 0.0}})};
		powerline::BuiltPole pole;
		// the luminaire is there as a model of the game, so its model and skin are taken in
		auto const there{[](powerline::Luminaire const &) { return std::optional{powerline::LampModel{}}; }};
		CHECK_NOTHROW(pole = powerline::BuildPole(catalogue, spec, there));
		CHECK_FALSE(pole.error.empty());
		CHECK(pole.model.Meshes().empty());
	}
}

TEST_CASE("power line model: an arm on a ZN pole stands on the face it reaches out of")
{
	auto const catalogue{realCatalogue()};
	auto const footAt = [&catalogue](double const Heading) {
		auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::zn, .code = "ZN10/200", .lamps = {{"W1-100/5", "BRP101-LED44", Heading}}})};
		REQUIRE(pole.error.empty());
		return pole.feet.front();
	};
	auto const *const zn{catalogue.FindZn("ZN10/200")};
	auto const across{footAt(0.0)};
	auto const along{footAt(90.0)};
	// across the line on the narrow side, along it on the wide one: a rectangle, not a circle of its narrow side
	CHECK(along.x > across.z + 0.01);
	CHECK(across.x == doctest::Approx(0.0));
	CHECK(along.z == doctest::Approx(0.0).epsilon(1e-9));
	CHECK(along.x < 0.5 * zn->baseAlong);
	// on a corner: inside the rectangle, on its edge
	auto const corner{footAt(45.0)};
	CHECK(corner.x == doctest::Approx(corner.z));
	CHECK(corner.z == doctest::Approx(across.z));
}

TEST_CASE("power line model: a name says what the pole is made of; a model made otherwise is in another file")
{
	auto const catalogue{realCatalogue()};
	auto const nameOf = [&catalogue](powerline::PoleSpec const &Spec) {
		auto const pole{powerline::BuildPole(catalogue, Spec)};
		INFO(pole.error);
		REQUIRE(pole.error.empty());
		return powerline::ModelName(Spec, pole);
	};
	powerline::PoleSpec const bare{.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5"};
	CHECK(nameOf(bare).starts_with("eop10p5-2p5_bez-osprzetu_bez-opraw_d160_"));
	auto lamps{bare};
	lamps.lamps = {{"W1-150/5", "BRP102-LED110", 0.0}, {"W1-150/5", "SGS102-150", 90.0}, {"W1-150/5", "BRP102-LED110", 180.0}};
	CHECK(nameOf(lamps).starts_with("eop10p5-2p5_bez-osprzetu_2x-w1-150-5-brp102-led110_1x-w1-150-5-sgs102-150_d160_"));
	// set alike: the same model and file; set otherwise: another
	auto nearly{lamps};
	nearly.lamps[0].heading = 0.3;
	nearly.lamps[1].heading = 450.0;
	CHECK(nameOf(nearly) == nameOf(lamps));
	auto other{lamps};
	other.lamps[0].heading = 1.0;
	CHECK(nameOf(other) != nameOf(lamps));
	CHECK(nameOf(other).substr(0, nameOf(other).size() - 13) == nameOf(lamps).substr(0, nameOf(lamps).size() - 13));
	auto deeper{bare};
	deeper.depth = 1.604;
	CHECK(nameOf(deeper) == nameOf(bare));
	deeper.depth = 1.7;
	CHECK(nameOf(deeper).starts_with("eop10p5-2p5_bez-osprzetu_bez-opraw_d170_"));
	// another catalogue value, the same codes: another file
	auto const brighter{changedCatalogue("luminaire BRP102-LED110 maker=Philips name=n power=69 flux=12000 cct=4000 spigot=42-60 length=600 width=250 height=100 src=philips_brp101\n",
	                                     "luminaire BRP102-LED110 ")};
	auto const brighterPole{powerline::BuildPole(brighter, lamps)};
	REQUIRE(brighterPole.error.empty());
	CHECK(powerline::ModelName(lamps, brighterPole) != nameOf(lamps));
}

TEST_CASE("power line model: the light of a lamp's flux is less by the light output ratio of the luminaire")
{
	powerline::Luminaire lamp;
	lamp.flux = 10000.0;
	lamp.beamWide = 120.0;
	auto const full{powerline::HotspotPowerOf(lamp, 3183.0)};
	CHECK(full == doctest::Approx(100.0 * 10000.0 / std::numbers::pi / 3183.0));
	lamp.lor = 0.8;
	// a flux of the luminaire is what it gives out already
	CHECK(powerline::HotspotPowerOf(lamp, 3183.0) == doctest::Approx(full));
	lamp.fluxKind = powerline::FluxKind::lamp;
	CHECK(powerline::HotspotPowerOf(lamp, 3183.0) == doctest::Approx(0.8 * full));
	// without its ratio, the lamp's flux as it is
	lamp.lor.reset();
	CHECK(powerline::HotspotPowerOf(lamp, 3183.0) == doctest::Approx(full));
	// the widest beam, half the sphere: finite
	lamp.beamWide = 180.0;
	CHECK(std::isfinite(powerline::HotspotPowerOf(lamp, 3183.0)));
}

namespace
{

// every point of the model and every value of its lights finite
bool finite(t3d::Model const &Model)
{
	auto const point = [](glm::dvec3 const &Point) { return std::isfinite(Point.x) && std::isfinite(Point.y) && std::isfinite(Point.z); };
	auto const part = [&point](t3d::MeshPart const &Part) { return std::ranges::all_of(Part.points, point); };
	auto const light = [&point](t3d::SpotLight const &Light) {
		return point(Light.position) && point(Light.direction) && point(Light.colour) && std::isfinite(Light.hotspotPower) && std::isfinite(Light.falloffAngle) && std::isfinite(Light.hotspotAngle);
	};
	return std::ranges::all_of(Model.Meshes(), part) && std::ranges::all_of(Model.Lights(), light);
}

// the families and the codes of all the poles of the catalogue
std::vector<std::pair<powerline::PoleFamily, std::string>> allPoles(powerline::Catalog const &Catalogue)
{
	using enum powerline::PoleFamily;
	std::vector<std::pair<powerline::PoleFamily, std::string>> poles;
	for (auto const &pole : Catalogue.SpunPoles())
	{
		poles.emplace_back(spun, pole.info.code);
	}
	for (auto const &pole : Catalogue.ZnPoles())
	{
		poles.emplace_back(zn, pole.info.code);
	}
	for (auto const &pole : Catalogue.LightingPoles())
	{
		poles.emplace_back(lighting, pole.info.code);
	}
	for (auto const &pole : Catalogue.SteelPoles())
	{
		poles.emplace_back(steel, pole.info.code);
	}
	for (auto const &pole : Catalogue.LatticePoles())
	{
		poles.emplace_back(lattice, pole.info.code);
	}
	return poles;
}

} // namespace

TEST_CASE("power line model: every pole, fitting, arm and luminaire of the catalogue makes a finite model or an error")
{
	auto const catalogue{realCatalogue()};
	auto made{0};
	auto broken{0};
	auto const check = [&made, &broken, &catalogue](powerline::PoleSpec const &Spec) {
		auto const pole{powerline::BuildPole(catalogue, Spec)};
		if (pole.error.empty())
		{
			++made;
			CHECK(finite(pole.model));
			CHECK(pole.model.Text(glm::dvec3{0.0}).find("nan") == std::string::npos);
			CHECK(pole.model.Text(glm::dvec3{0.0}).find("inf") == std::string::npos);
			return;
		}
		++broken;
		CHECK(pole.model.Meshes().empty());
	};
	for (auto const &[family, code] : allPoles(catalogue))
	{
		for (auto const fitting : {powerline::Fitting::none, powerline::Fitting::clamp, powerline::Fitting::crossarm})
		{
			powerline::PoleSpec spec{.family = family, .code = code, .fitting = fitting, .fittingCode = fitting == powerline::Fitting::clamp ? "ABC-bracket" : "SN-flat"};
			check(spec);
			spec.lamps = {{"W1-250/20", "SGS102-150", 30.0}, {"W1-50/0", "STREETOS-100", 200.0}};
			check(spec);
		}
	}
	for (auto const &arm : catalogue.Arms())
	{
		for (auto const &luminaire : catalogue.Luminaires())
		{
			check(lineLamps("E12/10", {{arm.info.code, luminaire.info.code, 90.0, std::nullopt, 10.0, -10.0}}));
		}
	}
	// most of them made, a few too short for their fittings
	CHECK(made > broken);
}

TEST_CASE("power line model: a conductor hangs on the fixing of its pole nearest to its point, the pole turned as its instance")
{
	auto const catalogue{realCatalogue()};
	auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E12/10", .fitting = powerline::Fitting::crossarm, .fittingCode = "SN-flat"})};
	REQUIRE(pole.error.empty());
	REQUIRE(pole.attachments.size() == 3);
	glm::dvec3 const foot{100.0, 5.0, -20.0};
	// not turned: the fixing as it is on the pole, the nearest of the three
	auto const straight{powerline::NearestFixing(pole.attachments, foot, 0.0, foot + pole.attachments[2] + glm::dvec3{0.0, -0.2, 0.1})};
	REQUIRE(straight.has_value());
	CHECK(glm::distance(*straight, foot + pole.attachments[2]) == doctest::Approx(0.0));
	// turned by 90 degrees the way the renderer turns an instance: what was out along +z is out along +x
	auto const turn{glm::rotate(glm::mat4{1.0f}, glm::radians(90.0f), glm::vec3{0.0f, 1.0f, 0.0f})};
	auto const expected{foot + glm::dvec3{turn * glm::vec4{glm::vec3{pole.attachments[2]}, 1.0f}}};
	auto const turned{powerline::NearestFixing(pole.attachments, foot, 90.0, expected + glm::dvec3{0.05})};
	REQUIRE(turned.has_value());
	CHECK(turned->x == doctest::Approx(expected.x).epsilon(1e-5));
	CHECK(turned->z == doctest::Approx(expected.z).epsilon(1e-5));
	CHECK(turned->x - foot.x == doctest::Approx(pole.attachments[2].z).epsilon(1e-5));
	// a pole with nothing to fix to
	CHECK_FALSE(powerline::NearestFixing({}, foot, 0.0, foot).has_value());
}

TEST_CASE("power line model: a luminaire with a model of the game takes it in on the end of its arm, lit as a light of its own")
{
	auto const catalogue{realCatalogue()};
	powerline::PoleSpec spec{.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5"};
	spec.lamps.push_back({.arm = "W1-150/5", .luminaire = "ORZ-3KL", .heading = 0.0});
	spec.lamps.push_back({.arm = "W1-150/5", .luminaire = "SGS102-150", .heading = 180.0});
	std::vector<std::string> asked;
	auto const there = [&asked](powerline::Luminaire const &Lamp)
	{
		asked.push_back(Lamp.model);
		return std::optional{powerline::LampModel{.lamp = glm::dvec3{0.6, 0.02, -0.06}}};
	};
	auto const pole{powerline::BuildPole(catalogue, spec, there)};
	REQUIRE(pole.error.empty());
	CHECK(asked == std::vector<std::string>{"elektryczne/latarnie_cnodax/oprawa-orz-3kl"});
	REQUIRE(pole.model.Inclusions().size() == 1);
	auto const &taken{pole.model.Inclusions().front()};
	CHECK(taken.file == "models/elektryczne/latarnie_cnodax/oprawa-orz-3kl.t3d");
	CHECK(taken.parent == "lamp1.mount");
	CHECK(taken.args == std::vector<std::string>{"1", "01", "elektryczne/latarnie_cnodax/oprawa_orz-3kl"});
	auto const text{pole.model.Text(glm::dvec3{0.0})};
	CHECK(text.find("include models/elektryczne/latarnie_cnodax/oprawa-orz-3kl.t3d lamp1.mount 1 01 elektryczne/latarnie_cnodax/oprawa_orz-3kl end") != std::string::npos);
	// the light of the modelled one under its own part, after the include; the box under Light_On00, of its colour
	auto const &lights{pole.model.Lights()};
	REQUIRE(lights.size() == 2);
	CHECK(lights[0].parent == "light_on01");
	CHECK(lights[0].colour == glm::dvec3{191.0, 221.0, 195.0});
	CHECK(lights[1].parent == "Light_On00");
	CHECK(text.find("include") < text.find("Name: lamp1.star"));
	// the light at the lamp of the model, written in the frame of the mount it's under: where the model has it
	REQUIRE(lights[0].within.has_value());
	CHECK_FALSE(lights[1].within.has_value());
	auto const star{text.find("Transform:", text.find("Name: lamp1.star"))};
	REQUIRE(star != std::string::npos);
	CHECK(text.substr(star, 140).find(" 0.6000 0.0200 -0.0600 1.0000\n") != std::string::npos);
	// the mount at the end of the arm, which the luminaire reaches out from
	auto const mount{std::ranges::find(pole.model.Meshes(), "lamp1.mount", &t3d::MeshPart::name)};
	REQUIRE(mount != pole.model.Meshes().end());
	REQUIRE(mount->frame.has_value());
	CHECK(mount->points.empty());
	CHECK(mount->frame->position.z > 1.0);
	CHECK(mount->frame->along.z > 0.9);
	// without the model in the game, or asked of nothing: a box, no include
	auto const box{powerline::BuildPole(catalogue, spec, [](powerline::Luminaire const &) { return std::optional<powerline::LampModel>{}; })};
	CHECK(box.model.Inclusions().empty());
	CHECK(powerline::BuildPole(catalogue, spec).model.Inclusions().empty());
	// the text made of a binary model, where the game has that alone, is the one taken in
	auto const made{powerline::BuildPole(catalogue, spec, [](powerline::Luminaire const &) { return std::optional{powerline::LampModel{.file = "models/generated/powerline/e3d/l/o.t3d"}}; })};
	REQUIRE(made.model.Inclusions().size() == 1);
	CHECK(made.model.Inclusions().front().file == "models/generated/powerline/e3d/l/o.t3d");
	// the model is another one, so its file is
	CHECK(powerline::ModelName(spec, pole) != powerline::ModelName(spec, box));
}

TEST_CASE("power line model: lamps of one pole that would run into each other are told")
{
	auto const catalogue{realCatalogue()};
	auto const lamps = [](std::initializer_list<double> Headings, std::string const &Arm)
	{
		std::vector<powerline::LampSpec> specs;
		for (auto const heading : Headings)
			specs.push_back({.arm = Arm, .luminaire = "SGS102-150", .heading = heading});
		return specs;
	};
	auto const clash = [&catalogue](powerline::PoleSpec const &Spec)
	{
		auto const pole{powerline::BuildPole(catalogue, Spec)};
		REQUIRE(pole.error.empty());
		return powerline::LampsClash(catalogue, Spec, pole);
	};
	powerline::PoleSpec head{.family = powerline::PoleFamily::lighting, .code = "EOP10,5/2,5"};
	// a double arm on the head of a lighting pole: the straight part they share in the socket isn't a clash
	head.lamps = lamps({0.0, 180.0}, "W1-150/5");
	CHECK_FALSE(clash(head).has_value());
	head.lamps = lamps({0.0, 90.0}, "W1-150/5");
	CHECK_FALSE(clash(head).has_value());
	// the same way, or nearly: the luminaires (375 mm wide) meet
	head.lamps = lamps({0.0, 0.0}, "W1-150/5");
	CHECK(clash(head).has_value());
	head.lamps = lamps({90.0, 0.0, 20.0}, "W1-150/5");
	auto const told{clash(head)};
	REQUIRE(told.has_value());
	CHECK(told->first == 1U);
	CHECK(told->second == 2U);
	// arms on the side of a line pole
	powerline::PoleSpec side{.family = powerline::PoleFamily::spun, .code = "E10,5/4,3", .fitting = powerline::Fitting::clamp, .fittingCode = "ABC-bracket"};
	side.lamps = lamps({90.0, 270.0}, "W1-100/5");
	CHECK_FALSE(clash(side).has_value());
	side.lamps = lamps({90.0, 95.0}, "W1-100/5");
	CHECK(clash(side).has_value());
	// one lamp has nothing to run into
	side.lamps = lamps({90.0}, "W1-100/5");
	CHECK_FALSE(clash(side).has_value());
}

TEST_CASE("power line model: the fixings of a leaning pole lean as the renderer leans its instance")
{
	auto const catalogue{realCatalogue()};
	auto const pole{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::spun, .code = "E12/10", .fitting = powerline::Fitting::crossarm, .fittingCode = "SN-flat"})};
	REQUIRE(pole.error.empty());
	REQUIRE(pole.attachments.size() == 3);
	glm::dvec3 const foot{100.0, 5.0, -20.0};
	glm::dvec2 const lean{1.5, -2.0};
	// TAnimModel::rotation_scale(): round y, then x, then z
	auto turn{glm::rotate(glm::mat4{1.0f}, glm::radians(30.0f), glm::vec3{0.0f, 1.0f, 0.0f})};
	turn = glm::rotate(turn, glm::radians(1.5f), glm::vec3{1.0f, 0.0f, 0.0f});
	turn = glm::rotate(turn, glm::radians(-2.0f), glm::vec3{0.0f, 0.0f, 1.0f});
	for (auto const &fixing : pole.attachments)
	{
		auto const expected{foot + glm::dvec3{turn * glm::vec4{glm::vec3{fixing}, 1.0f}}};
		auto const placed{powerline::NearestFixing({fixing}, foot, 30.0, foot, lean)};
		REQUIRE(placed.has_value());
		CHECK(glm::distance(*placed, expected) == doctest::Approx(0.0).epsilon(1e-4));
	}
	// leant, a fixing 10 m up is off the upright by about the height times the lean
	auto const top{powerline::NearestFixing({glm::dvec3{0.0, 10.0, 0.0}}, foot, 0.0, foot, glm::dvec2{1.0, 0.0})};
	REQUIRE(top.has_value());
	CHECK(top->z - foot.z == doctest::Approx(10.0 * std::sin(glm::radians(1.0))).epsilon(1e-6));
	CHECK(top->x == doctest::Approx(foot.x));
}
