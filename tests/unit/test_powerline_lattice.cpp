#include "stdafx.h"
#include "doctest.h"

#include "scenery_directives.h"

#include "utilities/parser.h"
#include "world/powerline_catalog.h"
#include "world/powerline_lattice.h"
#include "world/powerline_line.h"
#include "world/powerline_model.h"
#include "world/powerline_poleentry.h"
#include "world/powerline_span.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <string>
#include <string_view>
#include <vector>

// the lattice towers of the high voltage lines (world/powerline_lattice.h): the conductors where the sources of the
// catalogue have them, a model for each, and the conductors of a span from phase to phase

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

powerline::LatticePole const &tower(powerline::Catalog const &Catalogue, std::string_view Code)
{
	auto const *pole{Catalogue.FindLattice(Code)};
	REQUIRE(pole != nullptr);
	return *pole;
}

// the fixings of the tower standing at Foot, turned by Yaw
std::vector<powerline::LatticeFixing> standing(powerline::LatticePole const &Pole, glm::dvec3 const &Foot, double const Yaw)
{
	auto fixings{powerline::LatticeFixings(Pole)};
	auto const turn{powerline::PoleTurn(Yaw, glm::dvec2{0.0})};
	for (auto &fixing : fixings)
		fixing.position = Foot + glm::dvec3{turn * glm::dvec4{fixing.position, 1.0}};
	return fixings;
}

// a line of the catalogue for a small mast, with Key given another value
std::string mastLine(std::string_view const Key = {}, std::string_view const Value = {})
{
	std::vector<std::pair<std::string, std::string>> const keys{{"voltage", "110"}, {"shape", "mast"}, {"duty", "suspension"}, {"hang", "14"}, {"phases", "-3:0/3:0/3:3.6"}, {"earth", "0:6"}, {"base", "3"},
	                                                            {"waist", "1.2"},   {"top", "1"},      {"arm", "1"},           {"insulator", "1.7"}, {"phase_wire", "A"}, {"earth_wire", "B"}, {"src", "a"}};
	std::string line{"source a url=u title=t\n"
	                 "conductor A kind=bare cores=1 area=276 diameter=21.7 mass=974 modulus=74000 expansion=0.0000182 stress=61.5 temperature=10 src=a\n"
	                 "conductor B kind=bare cores=1 area=97 diameter=12.8 mass=456 modulus=107500 expansion=0.0000153 stress=134 temperature=10 src=a\n"
	                 "pole_lattice T"};
	for (auto const &[key, value] : keys)
		line += std::format(" {}={}", key, key == Key ? Value : std::string_view{value});
	return line + "\n";
}

} // namespace

TEST_CASE("power line tower: the conductors are where the sources have them")
{
	auto const catalogue{realCatalogue()};
	// B2 P of 14 m: three phases a string under their arms, the earth wire on the top
	auto const single{powerline::LatticeFixings(tower(catalogue, "B2-P-14"))};
	REQUIRE(single.size() == 4);
	CHECK(single[0].position.y == doctest::Approx(14.0 + 3.6 - 1.7));
	CHECK(single[0].position.z == doctest::Approx(2.8));
	CHECK(single[2].position.z == doctest::Approx(-2.8));
	CHECK(single[3].earth);
	CHECK(single[3].position.y == doctest::Approx(20.6));
	// tied off at the arms of a tension tower, not a string lower
	CHECK(powerline::LatticeFixings(tower(catalogue, "B2-M3-10"))[1].position.y == doctest::Approx(10.0));
	// two circuits of three phases and two earth wires; bundles of two and of three
	CHECK(powerline::LatticeFixings(tower(catalogue, "C3-P-17")).size() == 8);
	CHECK(powerline::LatticeFixings(tower(catalogue, "E33-P-36,5")).size() == 20);
	auto const flat{powerline::LatticeFixings(tower(catalogue, "Y52-P-29"))};
	REQUIRE(flat.size() == 8);
	CHECK(std::abs(flat[1].position.z - flat[0].position.z) == doctest::Approx(0.4));
	CHECK(powerline::LatticeHeight(tower(catalogue, "Y52-P-29")) == doctest::Approx(32.5));
	CHECK(powerline::LatticeHeight(tower(catalogue, "H52-P-26,5")) == doctest::Approx(30.8));
	CHECK(powerline::LatticeHeight(tower(catalogue, "E33-P-36,5")) == doctest::Approx(62.0));
}

TEST_CASE("power line tower: each one has a model as high as it is, of a bounded size, its conductors in the catalogue")
{
	auto const catalogue{realCatalogue()};
	REQUIRE_FALSE(catalogue.LatticePoles().empty());
	for (auto const &pole : catalogue.LatticePoles())
	{
		INFO(pole.info.code);
		auto const built{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lattice, .code = pole.info.code})};
		REQUIRE(built.error.empty());
		CHECK(built.attachments.size() == powerline::LatticeFixings(pole).size());
		std::size_t points{0}; // seen from afar
		std::size_t sheds{0}; // of the insulators, near by only
		auto top{0.0};
		for (auto const &mesh : built.model.Meshes())
		{
			(mesh.maxDistance > 0.0 ? sheds : points) += mesh.points.size();
			for (auto const &point : mesh.points)
				top = std::max(top, point.y);
		}
		CHECK(top == doctest::Approx(powerline::LatticeHeight(pole)).epsilon(0.02));
		CAPTURE(points);
		CHECK(points / 3 < 12000);
		CAPTURE(sheds);
		CHECK(sheds / 3 < 13000);
		CHECK(catalogue.FindConductor(pole.phaseWire) != nullptr);
		CHECK(catalogue.FindConductor(pole.earthWire) != nullptr);
		CHECK(catalogue.ClearanceHeight(std::format("ground_{}", pole.voltage)).has_value());
	}
}

TEST_CASE("power line tower: in the span it's designed for, or a short one of the lowest, the conductors keep clear of the ground, the earth wires over the phases")
{
	auto const catalogue{realCatalogue()};
	for (auto const &pole : catalogue.LatticePoles())
	{
		INFO(pole.info.code);
		auto const span{pole.span > 0.0 ? pole.span : 150.0};
		auto const lowest{pole.tension ? pole.hang : pole.hang - pole.insulator};
		auto const &phase{*catalogue.FindConductor(pole.phaseWire)};
		auto const &earth{*catalogue.FindConductor(pole.earthWire)};
		for (auto const &state : powerline::WireStates(phase, 40.0))
		{
			auto const clear{powerline::ClearanceIn(phase, span, state, span, 0.0, -lowest, -lowest)};
			REQUIRE(clear.has_value());
			CHECK(*clear >= *catalogue.ClearanceHeight(std::format("ground_{}", pole.voltage)));
		}
		auto const sag = [span](powerline::Conductor const &Wire) { return powerline::MidSag(span, 0.0, powerline::CatenaryParameter(Wire, powerline::StressAt(Wire, span, 10.0))).value(); };
		CHECK(sag(earth) < sag(phase));
	}
}

TEST_CASE("power line tower: a conductor goes on from phase to phase, whatever the heights and the turns of the towers")
{
	auto const catalogue{realCatalogue()};
	auto const &low{tower(catalogue, "C3-M1-10,2")};
	auto const &high{tower(catalogue, "C3-P-22")};
	for (auto const yaw : {0.0, 25.0, -40.0, 90.0})
	{
		INFO(yaw);
		// along the line, the way the first tower looks, the next one turned a little more
		glm::dvec3 const along{powerline::PoleTurn(yaw, glm::dvec2{0.0}) * glm::dvec4{1.0, 0.0, 0.0, 0.0}};
		auto const from{standing(low, glm::dvec3{0.0}, yaw)};
		auto const to{standing(high, along * 250.0 + glm::dvec3{0.0, 6.0, 0.0}, yaw + 20.0)};
		auto const matched{powerline::MatchFixings(from, to)};
		REQUIRE(matched.has_value());
		for (std::size_t i = 0; i < from.size(); ++i)
			CHECK((*matched)[i] == i);
	}
	// the wires of a bundle don't cross, nor do two of them go to one fixing
	auto const &bundles{tower(catalogue, "E33-P-36,5")};
	auto const start{standing(bundles, glm::dvec3{0.0}, 0.0)};
	auto const matched{powerline::MatchFixings(start, standing(bundles, {400.0, 15.0, 0.0}, 15.0))};
	REQUIRE(matched.has_value());
	for (std::size_t i = 0; i < start.size(); ++i)
		CHECK((*matched)[i] == i);
	// a tower turned about has its sides changed over: still one for one, the left to the left
	auto const &flat{tower(catalogue, "H52-P-26,5")};
	auto const back{powerline::MatchFixings(standing(flat, glm::dvec3{0.0}, 0.0), standing(flat, {300.0, 0.0, 0.0}, 180.0))};
	REQUIRE(back.has_value());
	CHECK(*back == std::vector<std::size_t>{2, 1, 0, 4, 3});
}

TEST_CASE("power line tower: phases one over the other go on to two at one height the same way whatever the heading")
{
	auto const catalogue{realCatalogue()};
	for (auto const &[first, second] : {std::pair{"B2-PL-14", "B2-P-14"}, std::pair{"B2-PL-14", "B2-M3-10"}, std::pair{"B2-P-14", "B2-PL-14"}})
	{
		for (int heading = 0; heading < 360; ++heading)
		{
			INFO(first, " ", second, " ", heading);
			auto const yaw{static_cast<double>(heading)};
			glm::dvec3 const along{powerline::PoleTurn(yaw, glm::dvec2{0.0}) * glm::dvec4{1.0, 0.0, 0.0, 0.0}};
			glm::dvec3 const foot{1234.5, 0.0, -987.6};
			auto const matched{powerline::MatchFixings(standing(tower(catalogue, first), foot, yaw), standing(tower(catalogue, second), foot + along * 200.0, yaw))};
			REQUIRE(matched.has_value());
			CHECK(*matched == std::vector<std::size_t>{0, 1, 2, 3});
		}
	}
}

TEST_CASE("power line tower: towers of other conductors, or at the same place, have no span between them")
{
	auto const catalogue{realCatalogue()};
	auto const single{standing(tower(catalogue, "B2-P-14"), glm::dvec3{0.0}, 0.0)};
	CHECK_FALSE(powerline::MatchFixings(single, standing(tower(catalogue, "C3-P-17"), {200.0, 0.0, 0.0}, 0.0)).has_value());
	CHECK_FALSE(powerline::MatchFixings(single, single).has_value());
	CHECK_FALSE(powerline::MatchFixings({}, {}).has_value());
	// as many fixings, but not of the same: 3 phases of 2 and 2 earth wires aren't 6 phases and 2 earth wires
	CHECK_FALSE(powerline::MatchFixings(standing(tower(catalogue, "C3-P-17"), glm::dvec3{0.0}, 0.0), standing(tower(catalogue, "Y52-P-29"), {200.0, 0.0, 0.0}, 0.0)).has_value());
}

TEST_CASE("power line tower: it takes no fitting, lamp nor depth, and one that isn't in the catalogue is told")
{
	auto const catalogue{realCatalogue()};
	powerline::PoleSpec const plain{.family = powerline::PoleFamily::lattice, .code = "B2-P-14"};
	auto fitted{plain};
	fitted.fitting = powerline::Fitting::clamp;
	fitted.fittingCode = "ABC-bracket";
	CHECK_FALSE(powerline::BuildPole(catalogue, fitted).error.empty());
	auto lit{plain};
	lit.lamps = {{"W1-150/5", "SGS102-150", 0.0}};
	CHECK_FALSE(powerline::BuildPole(catalogue, lit).error.empty());
	auto deep{plain};
	deep.depth = 2.0;
	CHECK_FALSE(powerline::BuildPole(catalogue, deep).error.empty());
	auto unknown{plain};
	unknown.code = "B2-P-15";
	CHECK_FALSE(powerline::BuildPole(catalogue, unknown).error.empty());
}

TEST_CASE("power line tower: its entry is read and written back, no word of it a directive")
{
	// a code with a decimal comma is one word too
	for (std::string const code : {"B2-P-14", "B2-P-16,5"})
	{
		CAPTURE(code);
		auto const text{"powerpole 1.0000 2.0000 3.0000 45.0000 family lattice code " + code + " lights 3 endpowerpole"};
		cParser parser{text + " node"};
		REQUIRE(parser.getToken<std::string>() == "powerpole");
		powerline::PoleEntry pole;
		std::string error;
		REQUIRE(powerline::ReadPole(parser, glm::dvec3{0.0}, pole, error));
		CHECK(pole.spec.family == powerline::PoleFamily::lattice);
		CHECK(pole.spec.code == code);
		CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == text);
		CHECK(test::DirectivesIn(text).empty());
	}
}

TEST_CASE("power line tower: an earth wire whose code has a decimal comma is written and read back")
{
	auto const catalogue{realCatalogue()};
	powerline::LineDefinition line;
	line.wire = *catalogue.FindConductor("AFL-1,7_70");
	line.points = {{glm::dvec3{0.0, 25.0, 0.0}, "a", true}, {glm::dvec3{300.0, 25.0, 0.0}, "b", true}};
	auto const text{powerline::LineText(line, glm::dvec3{0.0})};
	cParser parser{text + " node"};
	REQUIRE(parser.getToken<std::string>() == "powerline");
	powerline::LineDefinition again;
	std::string error;
	REQUIRE(powerline::ReadLine(parser, glm::dvec3{0.0}, again, error));
	CHECK(again.wire.info.code == "AFL-1,7_70");
	CHECK(powerline::LineText(again, glm::dvec3{0.0}) == text);
}

TEST_CASE("power line catalogue: a broken line of a tower is reported and left out")
{
	auto const errors = [](std::string const &Text) {
		powerline::Catalog catalogue;
		catalogue.Parse(Text);
		CHECK(catalogue.LatticePoles().size() == (catalogue.Errors().empty() ? 1u : 0u));
		return catalogue.Errors().size();
	};
	CHECK(errors(mastLine()) == 0);
	CHECK(errors(mastLine("shape", "tree")) == 1);
	CHECK(errors(mastLine("duty", "none")) == 1);
	CHECK(errors(mastLine("phases", "3")) == 1);
	CHECK(errors(mastLine("phases", "3:-1")) == 1);
	CHECK(errors(mastLine("phases", "3:0/")) == 1);
	CHECK(errors(mastLine("phases", "1:0/2:0/3:0/4:0/5:0/6:0/7:0")) == 1);
	CHECK(errors(mastLine("earth", "0:4")) == 1);
	CHECK(errors(mastLine("insulator", "14")) == 1);
	CHECK(errors(mastLine("base", "1")) == 1);
	// a portal without its window
	CHECK(errors(mastLine("shape", "portal")) >= 1);
	// a key without its value: no list, no number
	for (auto const *key : {"phases", "earth", "top", "arm", "phase_wire"})
	{
		INFO(key);
		CHECK(errors(mastLine(key, "")) == 1);
	}
	// a portal hangs its phases in a row under its beam, which is longer than it's deep
	std::string const window{"mast window=8/9/11/5/6/4"};
	auto const portal = [&window](std::string_view const Phases) {
		auto line{mastLine("phases", Phases)};
		return line.replace(line.find("shape=mast"), 10, "shape=portal" + window.substr(4));
	};
	CHECK(errors(portal("-7:0/0:0/7:0")) == 0);
	CHECK(errors(portal("-7:0/0:3/7:0")) == 1);
	CHECK(errors(portal("-1:0/0:0/1:0")) == 1);
	// nor is its window (6 m) wider than the beam
	CHECK(errors(portal("-2.9:0/0:0/2.9:0")) == 1);
	// a size in millimetres
	CHECK(errors(mastLine("hang", "14000")) == 1);
	CHECK(errors(mastLine("phases", "-3000:0/3000:0/3000:3600")) == 1);
}

TEST_CASE("power line catalogue: a tower naming a conductor that isn't there is reported")
{
	powerline::Catalog catalogue;
	catalogue.Parse(mastLine("phase_wire", "C"));
	REQUIRE(catalogue.Errors().size() == 1);
	CHECK(catalogue.Errors().front().text.find("conductor C") != std::string::npos);
	CHECK(catalogue.LatticePoles().empty());
	powerline::Catalog negative;
	auto line{mastLine()};
	negative.Parse(line.insert(line.size() - 1, " span=-100"));
	CHECK(negative.Errors().size() == 1);
}

TEST_CASE("power line tower: a line tied off at a tension tower starts a new section there, one held up goes on")
{
	auto const catalogue{realCatalogue()};
	powerline::LineDefinition start;
	start.wire = *catalogue.FindConductor("AFL-6_240");
	start.points = {{glm::dvec3{0.0, 20.0, 0.0}, "a", true}, {glm::dvec3{400.0, 20.0, 0.0}, "b", true}};
	auto held{start};
	powerline::RunOn(held, {glm::dvec3{600.0, 25.0, 0.0}, "c", true}, false);
	CHECK(powerline::LastSection(held) == std::vector{400.0, 200.0});
	auto tied{start};
	powerline::RunOn(tied, {glm::dvec3{600.0, 25.0, 0.0}, "c", true}, true);
	CHECK(powerline::LastSection(tied) == std::vector{200.0});
	// and the conductor hangs so: in the short span by itself lower than under the ruling span of the two
	auto const stresses{powerline::SpanStresses(tied, 40.0)};
	REQUIRE(stresses.size() == 2);
	CHECK(stresses[0] == doctest::Approx(powerline::StressAt(start.wire, 400.0, 40.0)));
	CHECK(stresses[1] == doctest::Approx(powerline::StressAt(start.wire, 200.0, 40.0)));
	CHECK(stresses[1] < powerline::SpanStresses(held, 40.0)[1]);
	// the section after the next pole, which only holds it up, still starts at the tension tower
	powerline::RunOn(tied, {glm::dvec3{850.0, 25.0, 0.0}, "d", true}, false);
	CHECK(powerline::LastSection(tied) == std::vector{200.0, 250.0});
}

TEST_CASE("power line tower: the strings of the phase at the body of a tension tower start at its faces")
{
	auto const catalogue{realCatalogue()};
	auto const &pole{tower(catalogue, "B2-M3-10")};
	auto const built{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lattice, .code = pole.info.code})};
	REQUIRE(built.error.empty());
	auto const height{pole.hang + pole.phases.front().up};
	auto const nearestTo = [&built, height](std::string_view const Mesh, double const Within) {
		auto nearest{100.0};
		auto const mesh{std::ranges::find(built.model.Meshes(), Mesh, &t3d::MeshPart::name)};
		REQUIRE(mesh != built.model.Meshes().end());
		for (auto const &point : mesh->points)
		{
			if (std::abs(point.y - height) < Within && std::abs(point.z) < Within)
				nearest = std::min(nearest, std::abs(point.x));
		}
		return nearest;
	};
	// the body there, between its waist and its top: narrower than at the waist
	auto const half{0.5 * std::lerp(pole.waist, pole.top, pole.phases.front().up / (pole.phases.front().up + pole.armDepth))};
	CHECK(half < 0.5 * pole.waist);
	CHECK(nearestTo("fittings", 0.2) == doctest::Approx(half));
}

TEST_CASE("power line tower: a string is made of long rods with their sheds, plain ones from afar")
{
	auto const catalogue{realCatalogue()};
	// one rod to a string of 110 kV, two of 220 kV, three to the longest one
	for (auto const &[code, rods] : {std::pair{"B2-P-14", 1}, std::pair{"H52-P-26,5", 2}, std::pair{"E33-P-36,5", 3}})
	{
		CAPTURE(code);
		auto const &pole{tower(catalogue, code)};
		auto const built{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lattice, .code = code})};
		REQUIRE(built.error.empty());
		auto const mesh = [&built](std::string_view const Name) -> t3d::MeshPart const & {
			auto const found{std::ranges::find(built.model.Meshes(), Name, &t3d::MeshPart::name)};
			REQUIRE(found != built.model.Meshes().end());
			return *found;
		};
		auto const &sheds{mesh("insulators")};
		auto const &plain{mesh("insulators_far")};
		CHECK(sheds.minDistance == 0.0);
		CHECK(sheds.maxDistance > 0.0);
		CHECK(plain.minDistance == sheds.maxDistance);
		CHECK(plain.maxDistance < 0.0);
		// the rims of the sheds of the first phase, by their height
		auto const &phase{pole.phases.front()};
		auto const top{pole.hang + phase.up};
		std::vector<double> rims;
		for (auto const &point : sheds.points)
		{
			auto const off{std::hypot(point.x, point.z - phase.across)};
			if (off > 0.0751 || point.y > top || point.y < top - pole.insulator)
				continue;
			CHECK(off > 0.037);
			if (off > 0.0749 && std::ranges::none_of(rims, [&point](double const Rim) { return std::abs(Rim - point.y) < 0.001; }))
				rims.push_back(point.y);
		}
		CHECK(rims.size() == static_cast<std::size_t>(22 * rods));
	}
}

TEST_CASE("power line tower: the texture of the entry is that of the bars")
{
	auto const catalogue{realCatalogue()};
	auto const built{powerline::BuildPole(catalogue, {.family = powerline::PoleFamily::lattice, .code = "B2-P-14", .material = "elektryczne/stal"})};
	REQUIRE(built.error.empty());
	CHECK(std::ranges::find(built.model.Meshes(), "elektryczne/stal", &t3d::MeshPart::material) != built.model.Meshes().end());
}
