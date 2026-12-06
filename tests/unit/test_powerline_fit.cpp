/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_fit.h"

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>
#include <string_view>

namespace
{

// a lamp of its own: a body 0.6 long along its -y from its origin, its bowl a lit part under it, its glass an unlit one
constexpr std::string_view lampText{R"(// a lamp
Parent: none
Type: Mesh
Name: Body
Anim: false
Map: lamp
MaxDistance: 300
MinDistance: 0
Transform:
 1 0 0 0
 0 1 0 0
 0 0 1 0
 0 0 0.1 1
NumVerts: 6
0
-0.1 0 0 0 0
0.1 0 0 1 0
0.1 -0.6 0 1 1
-1
-0.1 0 0 0 0 1 0 0
0.1 -0.6 0 0 0 1 1 1
-0.1 -0.6 0 0 0 1 0 1
Parent: Body
Type: Mesh
Name: Light_On
Anim: false
Transform:
 1 0 0 0
 0 1 0 0
 0 0 1 0
 0 -0.4 -0.05 1
NumVerts: 3
0
-0.05 0.05 0 0 0
0.05 0.05 0 1 0
0 -0.05 0 0 1
Parent: Body
Type: Stars
Name: glare
Transform:
 1 0 0 0
 0 1 0 0
 0 0 1 0
 0 0 0 1
NumVerts: 1
1
0 -0.4 -0.06 255 0
Parent: body
Type: Mesh
Name: glass_off
Transform:
 1 0 0 0
 0 1 0 0
 0 0 1 0
 0 0 0 1
NumIndices: 3
0 1 2
NumVerts: 3
0 -0.3 0 0 0 1 0 0 1 0 0 1
0 -0.5 0 0 0 1 1 0 1 0 0 1
0.02 -0.4 0 0 0 1 1 1 1 0 0 1
Parent: Light_On
Type: FreeSpotLight
Name: spot
Transform:
 1 0 0 0
 0 1 0 0
 0 0 1 0
 0 0 0 1
)"};

powerline::ModelText readLamp()
{
	std::string error;
	auto const model{powerline::ReadModelText(lampText, error)};
	REQUIRE(model.has_value());
	CHECK(error.empty());
	return *model;
}

} // namespace

TEST_CASE("power line fit: a model's text gives its parts, placed after their parents, and its points")
{
	auto const model{readLamp()};
	REQUIRE(model.parts.size() == 5);
	CHECK(model.parts[0].name == "Body");
	CHECK(model.parts[0].root);
	CHECK(model.parts[1].parent == "Body");
	CHECK(model.parts[1].index == 0);
	CHECK(model.parts[3].index == 0); // its parent named in another case
	REQUIRE(model.parts[0].points.size() == 6);
	CHECK(model.parts[0].points[2].y == doctest::Approx(-0.6));
	CHECK(model.parts[0].points[2].z == doctest::Approx(0.1));
	// the lit part's own transform after its parent's
	REQUIRE(model.parts[1].points.size() == 3);
	CHECK(model.parts[1].points[2].y == doctest::Approx(-0.45));
	CHECK(model.parts[1].points[2].z == doctest::Approx(0.05));
	CHECK(model.parts[2].points.size() == 1);
	CHECK(model.parts[3].points.size() == 3);
	CHECK(model.parts[4].type == "freespotlight");
	CHECK(powerline::PartsUnder(model, "light_on") == std::vector<std::size_t>{1, 4});
	CHECK(powerline::PartsUnder(model, "body") == std::vector<std::size_t>{0, 1, 2, 3, 4});
}

TEST_CASE("power line fit: the fit is guessed along the longer side, from the end at the origin, its lights by their names")
{
	auto const model{readLamp()};
	auto const fit{powerline::GuessFit(model)};
	CHECK(fit.axis == powerline::FitAxis::minus_y);
	CHECK(fit.spigot[0] == doctest::Approx(0.0));
	CHECK(fit.spigot[1] == doctest::Approx(0.0));
	CHECK(fit.spigot[2] == doctest::Approx(0.07)); // the box, from 0.04 to 0.1, doesn't hold the origin: its middle
	CHECK(fit.lit == "Light_On");
	CHECK(fit.unlit.empty());

	// hung by it: along the arm from the spigot, the lamp under the middle of the lit part
	auto const measure{powerline::MeasureFit(model, fit)};
	REQUIRE(measure.has_value());
	CHECK(measure->low.x == doctest::Approx(0.0));
	CHECK(measure->high.x == doctest::Approx(0.6));
	CHECK(measure->high.y - measure->low.y == doctest::Approx(0.2));
	CHECK(measure->low.z == doctest::Approx(-0.03));
	CHECK(measure->high.z == doctest::Approx(0.03));
	CHECK(measure->lamp.x == doctest::Approx(0.4));
	CHECK(measure->lamp.y == doctest::Approx(0.0));
	CHECK(measure->lamp.z == doctest::Approx(-0.02));
}

TEST_CASE("power line fit: each axis lays the model along the arm, its spigot on the end of the arm")
{
	glm::dvec4 const ahead{0.0, 0.0, 0.0, 1.0};
	for (auto const &[axis, direction] : {std::pair{powerline::FitAxis::plus_x, glm::dvec3{1.0, 0.0, 0.0}}, std::pair{powerline::FitAxis::minus_x, glm::dvec3{-1.0, 0.0, 0.0}},
	                                      std::pair{powerline::FitAxis::plus_y, glm::dvec3{0.0, 1.0, 0.0}}, std::pair{powerline::FitAxis::minus_y, glm::dvec3{0.0, -1.0, 0.0}}})
	{
		powerline::LampFit const fit{.axis = axis, .spigot = {0.1, 0.2, 0.3}};
		auto const transform{powerline::FitTransform(fit)};
		auto const spigot{transform * glm::dvec4{0.1, 0.2, 0.3, 1.0}};
		CHECK(glm::length(glm::dvec3{spigot - ahead}) == doctest::Approx(0.0));
		auto const away{transform * glm::dvec4{glm::dvec3{0.1, 0.2, 0.3} + direction, 1.0}};
		CHECK(away.x == doctest::Approx(1.0));
		CHECK(away.y == doctest::Approx(0.0));
		CHECK(away.z == doctest::Approx(0.0));
		// turned round the upright only: its up stays up, and it isn't mirrored
		CHECK(glm::determinant(glm::dmat3{transform}) == doctest::Approx(1.0));
	}
}

TEST_CASE("power line fit: the module made of a model hangs it under (p1), numbers its names and switches its lit parts")
{
	auto const model{readLamp()};
	powerline::LampFit const fit{.axis = powerline::FitAxis::minus_y, .lit = "light_on", .unlit = "glass_off"};
	std::string error;
	auto const text{powerline::FittedText(lampText, model, fit, error)};
	REQUIRE(text.has_value());
	CHECK(error.empty());
	CHECK(text->find("Parent: (p1)\nType: Mesh\nName: fit_(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: (p1)\nType: Mesh\nName: light_on(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: light_on(p3)\nType: Mesh\nName: fit_on_(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: light_off(p3)\nType: Mesh\nName: fit_off_(p3)\n") != std::string::npos);
	// the root under the frame of the fit, the others under their parents, all of them numbered
	CHECK(text->find("Parent: fit_(p3)\nType: Mesh\nName: Body_(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: fit_on_(p3)\nType: Mesh\nName: Light_On_(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: Body_(p3)\nType: Stars\nName: glare_(p3)\n") != std::string::npos);
	CHECK(text->find("Parent: fit_off_(p3)\nType: Mesh\nName: glass_off_(p3)\n") != std::string::npos);
	// the frame of the lit part is where its parent was: the transform of the fit after the body's, (0, 0, 0.1) -> (0, 0, 0.1)
	// turned: the -y of the model along the x of the arm
	CHECK(text->find("Name: fit_on_(p3)\nAnim: false\nAmbient: 255 255 255\nDiffuse: 255 255 255\nSpecular: 0 0 0\nSelfIllum: false\nWire: false\nWireSize: 1\nOpacity: 100\nMap: none\n"
	                 "MaxDistance: -1\nMinDistance: 0\nTransform:\n 0 1 0 0\n -1 0 0 0\n 0 0 1 0\n 0 0 0.1 1\nNumVerts: 0\n") != std::string::npos);
	// the rest of the text as it was
	CHECK(text->find("0.1 -0.6 0 1 1\n") != std::string::npos);
	CHECK(text->find("// a lamp\n") != std::string::npos);
	// its own light left out: the luminaire gives one
	CHECK(text->find("Name: spot") == std::string::npos);
	CHECK(text->ends_with("// the light spot of the model is left out: the luminaire gives its own\n"));

	powerline::LampFit const missing{.lit = "bowl"};
	CHECK_FALSE(powerline::FittedText(lampText, model, missing, error).has_value());
	CHECK(error.find("bowl") != std::string::npos);
}

TEST_CASE("power line fit: what the fit can't follow is refused")
{
	std::string error;
	CHECK_FALSE(powerline::ReadModelText("include other.t3d end\n", error).has_value());
	CHECK(error.find("include") != std::string::npos);
	error.clear();
	CHECK_FALSE(powerline::ReadModelText("Parent: none\nType: Mesh\nName: a\nTransform:\n (p2) 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1\n", error).has_value());
	CHECK(error.find("(p2)") != std::string::npos);
	error.clear();
	CHECK_FALSE(powerline::ReadModelText("Parent: nobody\nType: Mesh\nName: a\n", error).has_value());
	CHECK(error.find("nobody") != std::string::npos);
	error.clear();
	CHECK_FALSE(powerline::ReadModelText("Parent: none\nType: Mesh\nName: a\nTransform:\n 1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1\nNumVerts: 3\n0\n0 0 0 0 0\n", error).has_value());
	CHECK(error.find("ends") != std::string::npos);
}

TEST_CASE("power line fit: a luminaire's line of the catalogue keeps its fit, and reads back as it was")
{
	powerline::Catalog catalogue;
	catalogue.ParseBeside(R"(source set_lamps url=https://example.org/lamps title="A set of lamps"
luminaire LAMP-1 maker="A maker" name="Lamp #1" power=70 flux=5600 flux_kind=lamp cct=2000 tilt=0-10 spigot=42-60 length=600 width=200 height=100 model=set/lamp fit_axis=-y fit_spigot=0/0/12,5 fit_lit=Light_On src=set_lamps
luminaire LAMP-2 maker=m name=n power=70 flux=5600 cct=2000 spigot=42-60 length=600 width=200 height=100 fit_axis=-y src=set_lamps
luminaire LAMP-3 maker=m name=n power=70 flux=5600 cct=2000 spigot=42-60 length=600 width=200 height=100 model=set/lamp fit_axis=up src=set_lamps
luminaire LAMP-4 maker=m name=n power=70 flux=5600 cct=2000 spigot=42-60 length=600 width=200 height=100 model=set/lamp fit_lit=x src=set_lamps
)",
	                      "models/set/powerline_catalog.txt");
	REQUIRE(catalogue.Luminaires().size() == 1);
	auto const &lamp{catalogue.Luminaires().front()};
	REQUIRE(lamp.fit.has_value());
	CHECK(lamp.fit->axis == powerline::FitAxis::minus_y);
	CHECK(lamp.fit->spigot[2] == doctest::Approx(0.0125));
	CHECK(lamp.fit->lit == "Light_On");
	REQUIRE(catalogue.Errors().size() == 3);
	CHECK(catalogue.Errors()[0].text.find("fit_axis goes with the model") != std::string::npos);
	CHECK(catalogue.Errors()[1].text.find("fit_axis is +x, -x, +y or -y") != std::string::npos);
	CHECK(catalogue.Errors()[2].text.find("go with fit_axis") != std::string::npos);

	auto const line{powerline::LuminaireLine(lamp)};
	CHECK(line == R"(luminaire LAMP-1 maker="A maker" name="Lamp #1" power=70 flux=5600 flux_kind=lamp cct=2000 tilt=0-10 spigot=42-60 length=600 width=200 height=100 model=set/lamp fit_axis=-y fit_spigot=0/0/13 fit_lit=Light_On src=set_lamps)");
	CHECK(powerline::SourceLine(*catalogue.FindSource("set_lamps")) == R"(source set_lamps url=https://example.org/lamps title="A set of lamps")");

	powerline::Catalog again;
	again.ParseBeside(powerline::SourceLine(*catalogue.FindSource("set_lamps")) + "\n" + line + "\n", "again");
	CHECK(again.Errors().empty());
	REQUIRE(again.Luminaires().size() == 1);
	CHECK(again.Luminaires().front().name == "Lamp #1");
	CHECK(again.Luminaires().front().tiltTo == doctest::Approx(10.0));
	CHECK(again.Luminaires().front().fit->lit == "Light_On");
}
