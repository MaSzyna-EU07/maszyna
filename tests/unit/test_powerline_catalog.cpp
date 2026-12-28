#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_profile.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the catalogue of the power line tool (world/powerline_catalog.h): the real file, as the game data has it, read in full and
// checked against what the makers' catalogues say of their poles; then what a broken line leads to

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	return catalogue;
}

} // namespace

TEST_CASE("power line catalogue: the real file reads without a fault")
{
	auto const catalogue{realCatalogue()};
	for (auto const &error : catalogue.Errors())
	{
		INFO("line ", error.line, ": ", error.text);
		CHECK(false);
	}
	CHECK(catalogue.Warnings().empty());
	// as many entries as the tables of the makers have rows
	CHECK(catalogue.SpunPoles().size() == 72);
	CHECK(catalogue.ZnPoles().size() == 6);
	CHECK(catalogue.LightingPoles().size() == 3);
	CHECK(catalogue.SteelPoles().size() == 56);
	CHECK(catalogue.Arms().size() == 25);
	CHECK(catalogue.Conductors().size() == 17);
	// B2: 6 types of 4 heights, C3: 5 of 3, H52, Y52 and E33 one each
	CHECK(catalogue.LatticePoles().size() == 42);
	// 9 from the sheets of their makers, 6 of the PRL drawn with the models of the scenery
	CHECK(catalogue.Luminaires().size() == 15);
	CHECK(catalogue.Clamps().size() == 1);
	CHECK(catalogue.Crossarms().size() == 1);
	REQUIRE(catalogue.Light().has_value());
	CHECK(catalogue.Light()->referenceIntensity == doctest::Approx(3183.0));
	REQUIRE(catalogue.FindCrossarm("SN-flat") != nullptr);
	CHECK(catalogue.FindCrossarm("SN-flat")->positions == std::vector{-0.8, 0.35, 0.8});
}

TEST_CASE("power line catalogue: the values are converted from the units of the catalogues")
{
	auto const catalogue{realCatalogue()};
	auto const *const pole{catalogue.FindSpun("E12/10")};
	REQUIRE(pole != nullptr);
	CHECK(pole->length == doctest::Approx(12.0));
	CHECK(pole->force == doctest::Approx(10000.0));
	CHECK(pole->breakForce == doctest::Approx(18000.0));
	CHECK(pole->topDiameter == doctest::Approx(0.218));
	CHECK(pole->baseDiameter == doctest::Approx(0.398));
	CHECK(pole->mass == doctest::Approx(1763.0));
	CHECK(pole->mark == "czerwony");
	CHECK(pole->info.source == "strunobet_e");
	CHECK(pole->info.check.empty());

	auto const *const zn{catalogue.FindZn("ZN10/200")};
	REQUIRE(zn != nullptr);
	CHECK(zn->forceAlong == doctest::Approx(2460.0)); // 246 daN
	CHECK(zn->baseAlong == doctest::Approx(0.250));
	CHECK_FALSE(zn->info.check.empty());

	auto const *const wire{catalogue.FindConductor("AsXSn4x70")};
	REQUIRE(wire != nullptr);
	CHECK(wire->kind == powerline::ConductorKind::bundle);
	CHECK(wire->LoadedArea() == doctest::Approx(280e-6));
	CHECK(wire->massPerMetre == doctest::Approx(0.941));
	CHECK(wire->diameter == doctest::Approx(0.0312));
	CHECK(wire->referenceLoad == doctest::Approx(1.0));
	CHECK(catalogue.FindConductor("AFL-6_70")->referenceLoad == doctest::Approx(3.0));

	auto const *const lamp{catalogue.FindLuminaire("STREETOS-100")};
	REQUIRE(lamp != nullptr);
	CHECK(lamp->maker == "Spectrum LED");
	CHECK(lamp->flux == doctest::Approx(14600.0));
	REQUIRE(lamp->beamWide.has_value());
	CHECK(*lamp->beamWide == doctest::Approx(130.0));
	CHECK(*lamp->beamNarrow == doctest::Approx(80.0));
	CHECK(lamp->spigotMax == doctest::Approx(0.060));
	CHECK(catalogue.FindLuminaire("SGS102-150")->fluxKind == powerline::FluxKind::lamp);

	CHECK(catalogue.EmbedmentDepth(powerline::PoleFamily::spun).value() == doctest::Approx(2.0));
	CHECK(catalogue.ClearanceHeight("ground_lv").value() == doctest::Approx(5.0));
}

TEST_CASE("power line catalogue: a steel pole stands on a flange or is set in the ground, its values in metres")
{
	auto const catalogue{realCatalogue()};
	auto const *const flange{catalogue.FindSteel("S-120PC-3")};
	REQUIRE(flange != nullptr);
	CHECK(flange->mount == powerline::SteelMount::flange);
	CHECK(flange->height == doctest::Approx(12.0));
	CHECK(flange->depth == doctest::Approx(0.0));
	CHECK(flange->Length() == doctest::Approx(12.0));
	CHECK(flange->topDiameter == doctest::Approx(0.060));
	CHECK(flange->baseDiameter == doctest::Approx(0.210));
	CHECK(flange->wall == doctest::Approx(0.003));
	CHECK(flange->mass == doctest::Approx(122.0));
	CHECK(flange->moment == doctest::Approx(16100.0)); // 16.1 kNm
	CHECK(flange->foundation == "F150/200");
	CHECK(flange->plinth == doctest::Approx(0.300));
	CHECK(flange->bolts == doctest::Approx(0.200));
	CHECK(flange->doorHeight == doctest::Approx(0.400));
	CHECK(flange->doorWidth == doctest::Approx(0.090));
	CHECK(flange->doorBottom == doctest::Approx(0.600));
	CHECK(flange->info.check.empty());
	CHECK(catalogue.FindSteel("S-60PC-3")->foundation == "F100/200");

	auto const *const buried{catalogue.FindSteel("SSO60/60/3")};
	REQUIRE(buried != nullptr);
	CHECK(buried->mount == powerline::SteelMount::buried);
	CHECK(buried->height == doctest::Approx(6.0));
	CHECK(buried->depth == doctest::Approx(0.9));
	CHECK(buried->Length() == doctest::Approx(6.9));
	CHECK(buried->moment == doctest::Approx(0.0)); // the table doesn't give it
	CHECK(buried->doorHeight == doctest::Approx(0.0));
	// the rows the table misprints say so
	CHECK_FALSE(catalogue.FindSteel("SSO76/70/4P")->info.check.empty());
	CHECK_FALSE(catalogue.FindSteel("SSO76/110/4")->info.check.empty());
}

TEST_CASE("power line catalogue: every steel pole is a tube wider at its foot, deeper in the ground the taller it is")
{
	auto const catalogue{realCatalogue()};
	for (auto const &pole : catalogue.SteelPoles())
	{
		INFO(pole.info.code);
		CHECK(pole.baseDiameter > pole.topDiameter);
		CHECK(2.0 * pole.wall < pole.topDiameter);
		if (pole.mount == powerline::SteelMount::flange)
		{
			CHECK(pole.depth == 0.0);
			CHECK(pole.bolts < pole.plinth);
			CHECK_FALSE(pole.foundation.empty());
			continue;
		}
		// the tables set a pole a tenth of its height and 0.2 to 0.4 m more in the ground
		CHECK(pole.depth - 0.1 * pole.height >= 0.19);
		CHECK(pole.depth - 0.1 * pole.height <= 0.41);
	}
}

TEST_CASE("power line catalogue: every spun pole tapers 15 mm/m and breaks well past its force")
{
	auto const catalogue{realCatalogue()};
	for (auto const &pole : catalogue.SpunPoles())
	{
		INFO(pole.info.code);
		CHECK((pole.baseDiameter - pole.topDiameter) / pole.length == doctest::Approx(0.015).epsilon(0.07));
		// the breaking force is at least 1.8 times the nominal one in the tables (more for the thicker (218) poles of 4.3 kN)
		CHECK(pole.breakForce / pole.force >= 1.79);
	}
}

TEST_CASE("power line catalogue: a pole's profile follows its entry")
{
	auto const catalogue{realCatalogue()};
	auto const spun{powerline::PoleProfile::Of(*catalogue.FindSpun("E10,5/12"))};
	CHECK(spun.At(0.0).across == doctest::Approx(0.375));
	CHECK(spun.At(10.5).across == doctest::Approx(0.218));
	CHECK(spun.At(5.25).across == doctest::Approx(0.2965));
	CHECK(spun.At(5.25).shape == powerline::SectionShape::round);
	CHECK(powerline::HeightAboveGround(spun, *catalogue.EmbedmentDepth(powerline::PoleFamily::spun)) == doctest::Approx(8.5));

	auto const zn{powerline::PoleProfile::Of(*catalogue.FindZn("ZN10/200"))};
	CHECK(zn.At(0.0).across == doctest::Approx(0.170));
	CHECK(zn.At(0.0).along == doctest::Approx(0.250));
	CHECK(zn.At(10.0).across == doctest::Approx(0.100));
	CHECK(zn.At(10.0).along == doctest::Approx(0.150));
	REQUIRE(zn.Openings().size() == 9);
	// the openings between 30 and 79 % of the height, ties of 60 mm between them and at their ends
	CHECK(zn.Openings().front().from == doctest::Approx(3.0 + 0.06));
	CHECK(zn.Openings().back().to == doctest::Approx(7.9 - 0.06));
	for (std::size_t i = 1; i < zn.Openings().size(); ++i)
	{
		CHECK(zn.Openings()[i].from - zn.Openings()[i - 1].to == doctest::Approx(0.06));
	}
	auto const middle{0.5 * (zn.Openings()[4].from + zn.Openings()[4].to)};
	CHECK(zn.At(middle).open);
	CHECK_FALSE(zn.At(1.0).open);
	CHECK(zn.Breaks().size() == 2 + 2 * 9);

	auto const lighting{powerline::PoleProfile::Of(*catalogue.FindLighting("EOP12/2,5"))};
	CHECK(lighting.At(0.0).across == doctest::Approx(0.375));
	CHECK(lighting.At(3.4999).across == doctest::Approx(0.330).epsilon(1e-3));
	CHECK(lighting.At(3.5001).across == doctest::Approx(0.281).epsilon(1e-3));
	CHECK(lighting.At(12.0).across == doctest::Approx(0.150));
	CHECK(lighting.Breaks() == std::vector{0.0, 3.5, 12.0});

	// a steel pole set in the ground: its length is its height and its depth, its butt as wide as the table says
	auto const steel{powerline::PoleProfile::Of(*catalogue.FindSteel("SSO76/100/3"))};
	CHECK(steel.Family() == powerline::PoleFamily::steel);
	CHECK(steel.Length() == doctest::Approx(11.4));
	CHECK(steel.At(0.0).across == doctest::Approx(0.190));
	CHECK(steel.At(11.4).across == doctest::Approx(0.076));
	CHECK(steel.At(0.0).shape == powerline::SectionShape::round);
	CHECK(powerline::HeightAboveGround(steel, catalogue.FindSteel("SSO76/100/3")->depth) == doctest::Approx(10.0));
}

TEST_CASE("power line catalogue: a broken line is reported and the rest read")
{
	powerline::Catalog catalogue;
	catalogue.Parse("source a url=x title=\"a title with spaces\" # comment\n"
	                "pole_spun E9/6 length=9 force=6 break=10.8 top=218 base=353 mass=1058 src=a\n"
	                "pole_spun E9/X length=9 force=x break=10.8 top=218 base=353 mass=1058 src=a\n"
	                "pole_spun E9/T length=9 force=6 break=10.8 top=218 base=300 mass=1058 src=a\n"
	                "pole_spun E9/S length=9 force=6 break=10.8 top=218 base=353 mass=1058 src=missing\n"
	                "pole_spun E9/M length=9 force=6 break=10.8 top=218 mass=1058 src=a\n"
	                "luminaire L1 maker=x name=\"open quote power=1\n"
	                "tower T1 height=40 src=a\n"
	                "arm W1 reach=50 tilt=5 height=52 mass=2,58 tube=48.3 vertical=300 bend=170 colour=grey src=a\n");
	CHECK(catalogue.Sources().size() == 1);
	CHECK(catalogue.Sources().front().title == "a title with spaces");
	// the good pole, the one whose source is missing (kept, reported) and the arm
	CHECK(catalogue.SpunPoles().size() == 2);
	CHECK(catalogue.FindSpun("E9/6") != nullptr);
	REQUIRE(catalogue.Arms().size() == 1);
	CHECK(catalogue.Arms().front().mass == doctest::Approx(2.58)); // a decimal comma
	std::vector<std::size_t> errorLines;
	for (auto const &error : catalogue.Errors())
	{
		errorLines.push_back(error.line);
	}
	// not a number; tapering 9 mm/m; no source; no base; the open quote
	CHECK(errorLines == std::vector<std::size_t>{3, 4, 6, 7, 5});
	std::vector<std::size_t> warningLines;
	for (auto const &warning : catalogue.Warnings())
	{
		warningLines.push_back(warning.line);
	}
	// a kind unknown, a key unknown: skipped, the rest of the line read
	CHECK(warningLines == std::vector<std::size_t>{8, 9});
}

namespace
{

// the lines of the errors of a catalogue read from Text
std::vector<std::size_t> errorLinesOf(powerline::Catalog const &Catalogue)
{
	std::vector<std::size_t> lines;
	for (auto const &error : Catalogue.Errors())
	{
		lines.push_back(error.line);
	}
	return lines;
}

// the Lines of a catalogue after the source they name
std::string withSource(std::string_view const Lines)
{
	return std::format("source a url=x title=t\n{}", Lines);
}

} // namespace

TEST_CASE("power line catalogue: an entry of a code there already is reported and left out, whatever its kind")
{
	// the second of each pair: a Find* would never reach it
	powerline::Catalog catalogue;
	catalogue.Parse(withSource("pole_spun E9/6 length=9 force=6 break=10.8 top=218 base=353 mass=1058 src=a\n"
	                             "pole_spun E9/6 length=9 force=6 break=10.8 top=218 base=353 mass=1059 src=a\n"
	                             "pole_zn ZN10/200 length=10 top_a=180 top_b=140 base_c=330 base_d=290 force_x=200 force_y=300 mass=800 openings_from=0.21 openings_to=0.70 openings=9 tie=60 src=a\n"
	                             "pole_zn ZN10/200 length=10 top_a=180 top_b=140 base_c=330 base_d=290 force_x=200 force_y=300 mass=801 openings_from=0.21 openings_to=0.70 openings=9 tie=60 src=a\n"
	                             "arm W1 reach=50 tilt=5 height=52 mass=2.58 tube=48.3 vertical=300 bend=170 src=a\n"
	                             "arm W1 reach=60 tilt=5 height=52 mass=2.58 tube=48.3 vertical=300 bend=170 src=a\n"
	                             "luminaire L1 maker=m name=n power=50 flux=5000 cct=3000 spigot=42-60 length=600 width=250 height=100 src=a\n"
	                             "luminaire L1 maker=m name=n power=60 flux=5000 cct=3000 spigot=42-60 length=600 width=250 height=100 src=a\n"
	                             "embedment spun depth=2.0 src=a\n"
	                             "embedment spun depth=2.5 src=a\n"
	                             "clearance ground_lv height=5.0 src=a\n"
	                             "clearance ground_lv height=6.0 src=a\n"));
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{3, 5, 7, 9, 11, 13});
	CHECK(catalogue.SpunPoles().size() == 1);
	CHECK(catalogue.FindSpun("E9/6")->mass == doctest::Approx(1058.0));
	CHECK(catalogue.ZnPoles().size() == 1);
	REQUIRE(catalogue.Arms().size() == 1);
	CHECK(catalogue.Arms().front().reach == doctest::Approx(0.5));
	REQUIRE(catalogue.Luminaires().size() == 1);
	CHECK(catalogue.Luminaires().front().power == doctest::Approx(50.0));
	CHECK(catalogue.EmbedmentDepth(powerline::PoleFamily::spun).value() == doctest::Approx(2.0));
	CHECK(catalogue.ClearanceHeight("ground_lv").value() == doctest::Approx(5.0));
}

// a luminaire line of the Code with the Keys added
std::string luminaireLine(std::string_view Code, std::string_view Keys)
{
	return std::format("luminaire {} maker=m name=n power=50 flux=5000 cct=3000 spigot=42-60 length=600 width=250 height=100 src=a {}\n", Code, Keys);
}

TEST_CASE("power line catalogue: tilts are from 0 to 45 degrees, a luminaire's one or a range")
{
	std::string const armTail{" height=52 mass=2.58 tube=48.3 vertical=300 bend=170 src=a\n"};
	powerline::Catalog catalogue;
	catalogue.Parse(withSource("arm A0 reach=50 tilt=0" + armTail + "arm A45 reach=50 tilt=45" + armTail + "arm Aneg reach=50 tilt=-1" + armTail +
	                "arm A46 reach=50 tilt=45.5" + armTail + luminaireLine("L1", "tilt=15") + luminaireLine("L2", "tilt=0-15") + luminaireLine("L3", "") +
	                luminaireLine("L4", "tilt=15-5") + luminaireLine("L5", "tilt=0-50") + luminaireLine("L6", "tilt=-5") + luminaireLine("L7", "tilt=x") +
	                luminaireLine("L8", "tilt=45-45")));
	// below 0 and past 45 for the arms; a range the wrong way round, past 45, below 0 and not a number for the luminaires
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{4, 5, 9, 10, 11, 12});
	CHECK(catalogue.Arms().size() == 2);
	REQUIRE(catalogue.Luminaires().size() == 4);
	auto const &list{catalogue.Luminaires()};
	CHECK(std::pair{list[0].tiltFrom, list[0].tiltTo} == std::pair{15.0, 15.0});
	CHECK(std::pair{list[1].tiltFrom, list[1].tiltTo} == std::pair{0.0, 15.0});
	// none given: level
	CHECK(std::pair{list[2].tiltFrom, list[2].tiltTo} == std::pair{0.0, 0.0});
	CHECK(std::pair{list[3].tiltFrom, list[3].tiltTo} == std::pair{45.0, 45.0});
}

TEST_CASE("power line catalogue: a beam is above 0 and up to 180 degrees, the light output ratio above 0 and up to 1")
{
	powerline::Catalog catalogue;
	catalogue.Parse(withSource(luminaireLine("L1", "beam=130/80") + luminaireLine("L2", "beam=180/180") + luminaireLine("L3", "beam=130/0") +
	                luminaireLine("L4", "beam=181/80") + luminaireLine("L5", "beam=-130/80") + luminaireLine("L6", "lor=0.8") + luminaireLine("L7", "lor=1") +
	                luminaireLine("L8", "lor=0") + luminaireLine("L9", "lor=1.2") + luminaireLine("L10", "lor=x") + luminaireLine("L11", "")));
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{4, 5, 6, 9, 10, 11});
	REQUIRE(catalogue.Luminaires().size() == 5);
	auto const &list{catalogue.Luminaires()};
	CHECK(*list[0].beamWide == doctest::Approx(130.0));
	CHECK(*list[0].beamNarrow == doctest::Approx(80.0));
	CHECK(*list[1].beamWide == doctest::Approx(180.0));
	CHECK_FALSE(list[0].lor.has_value());
	CHECK(*list[2].lor == doctest::Approx(0.8));
	CHECK(*list[3].lor == doctest::Approx(1.0));
	// none given: the flux is taken as it is
	CHECK_FALSE(list[4].lor.has_value());
}

TEST_CASE("power line catalogue: a luminaire may name the model it's drawn with, its texture and the colour of its light")
{
	powerline::Catalog catalogue;
	catalogue.Parse(withSource(luminaireLine("L1", "model=elektryczne/l/o skin=elektryczne/l/t colour=BFDDC3") + luminaireLine("L2", "") + luminaireLine("L3", "colour=ffb84c") +
	                luminaireLine("L4", "colour=BFDDC") + luminaireLine("L5", "colour=GGDDC3") + luminaireLine("L6", "colour=-1DDC3")));
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{5, 6, 7});
	REQUIRE(catalogue.Luminaires().size() == 3);
	auto const &list{catalogue.Luminaires()};
	CHECK(list[0].model == "elektryczne/l/o");
	CHECK(list[0].skin == "elektryczne/l/t");
	REQUIRE(list[0].colour.has_value());
	CHECK(*list[0].colour == std::array{191, 221, 195});
	// none of them: a box of its size, lit by its colour temperature
	CHECK(list[1].model.empty());
	CHECK(list[1].skin.empty());
	CHECK_FALSE(list[1].colour.has_value());
	CHECK(*list[2].colour == std::array{255, 184, 76});
}

TEST_CASE("power line catalogue: a catalogue is read once, the entries it pointed at stay")
{
	powerline::Catalog catalogue;
	catalogue.Parse(withSource("pole_spun E9/6 length=9 force=6 break=10.8 top=218 base=353 mass=1058 src=a\n"));
	auto const *const pole{catalogue.FindSpun("E9/6")};
	REQUIRE(pole != nullptr);
	REQUIRE(catalogue.Errors().empty());
	catalogue.Parse(withSource("pole_spun E10/6 length=10 force=6 break=10.8 top=218 base=368 mass=1200 src=a\n"));
	REQUIRE(catalogue.Errors().size() == 1);
	CHECK(catalogue.Errors().front().line == 0);
	CHECK(catalogue.FindSpun("E10/6") == nullptr);
	CHECK(catalogue.FindSpun("E9/6") == pole);
	// the same with a file read twice
	powerline::Catalog file;
	REQUIRE(file.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	REQUIRE(file.Errors().empty());
	REQUIRE(file.Load(std::filesystem::path{EU07_GAME_DATA} / "powerline_catalog.txt"));
	CHECK(file.Errors().size() == 1);
	CHECK(file.SpunPoles().size() == 72);
}

TEST_CASE("power line catalogue: a missing file is told apart")
{
	powerline::Catalog catalogue;
	CHECK_FALSE(catalogue.Load(std::filesystem::path{EU07_UNIT_TESTS_DATA} / "no_such_catalogue.txt"));
	CHECK(catalogue.SpunPoles().empty());
}

TEST_CASE("power line catalogue: counts are whole numbers, not rounded into one")
{
	powerline::Catalog catalogue;
	auto const conductor = [](std::string_view Code, std::string_view Cores) {
		return std::format("conductor {} kind=bundle cores={} area=70 diameter=31.2 mass=941 modulus=59000 expansion=0.000023 stress=15.4 temperature=-5 src=a\n", Code, Cores);
	};
	auto const zn = [](std::string_view Code, std::string_view Openings) {
		return std::format("pole_zn {} length=10 top_a=180 top_b=140 base_c=330 base_d=290 force_x=200 force_y=300 mass=800 openings_from=0.21 openings_to=0.70 openings={} tie=60 src=a\n", Code, Openings);
	};
	catalogue.Parse(withSource(conductor("C4", "4") + conductor("C4.0", "4.0") + conductor("C0.4", "0.4") + conductor("C0", "0") + conductor("C2.5", "2.5") +
	                           conductor("Cx", "x") + zn("Z9", "9") + zn("Z0", "0") + zn("Z2.5", "2.5") + zn("Zneg", "-1")));
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{4, 5, 6, 7, 10, 11});
	REQUIRE(catalogue.Conductors().size() == 2);
	CHECK(catalogue.Conductors()[0].cores == 4);
	CHECK(catalogue.Conductors()[1].cores == 4);
	REQUIRE(catalogue.ZnPoles().size() == 2);
	CHECK(catalogue.ZnPoles()[0].openings == 9);
	CHECK(catalogue.ZnPoles()[1].openings == 0);
}

TEST_CASE("power line catalogue: an embedment of the steel poles is reported, as a steel pole is set as deep as its maker says")
{
	powerline::Catalog catalogue;
	catalogue.Parse(withSource("embedment steel depth=1.5 src=a\n"
	                           "embedment spun depth=2.0 src=a\n"));
	REQUIRE(catalogue.Errors().size() == 1);
	CHECK(catalogue.Errors().front().text.find("spun, zn or lighting") != std::string::npos);
	CHECK_FALSE(catalogue.EmbedmentDepth(powerline::PoleFamily::steel).has_value());
	CHECK(catalogue.EmbedmentDepth(powerline::PoleFamily::spun).value() == doctest::Approx(2.0));
}

TEST_CASE("power line catalogue: a steel pole without its mount, on a foundation its bolts don't fit, or narrower at the foot is reported")
{
	auto const tail{std::string{" height=8 top=60 base=160 wall=3 mass=70 src=a\n"}};
	powerline::Catalog catalogue;
	catalogue.Parse(withSource("pole_steel S1 mount=flange foundation=F plinth=300 bolts=200" + tail +
	                           "pole_steel S2 mount=buried depth=1.1" + tail +
	                           "pole_steel S3 mount=hung" + tail +
	                           "pole_steel S4" + tail +
	                           "pole_steel S5 mount=buried" + tail +
	                           "pole_steel S6 mount=flange foundation=F plinth=200 bolts=200" + tail +
	                           "pole_steel S7 mount=flange foundation=F plinth=300 bolts=200 height=8 top=160 base=60 wall=3 mass=70 src=a\n"
	                           "pole_steel S8 mount=flange foundation=F plinth=300 bolts=200 height=8 top=60 base=160 wall=30 mass=70 src=a\n"
	                           "pole_steel S9 mount=flange plinth=300 bolts=200" + tail +
	                           "pole_steel S10 mount=buried depth=1.1 moment=7.2 door=400x90 door_bottom=600" + tail +
	                           "pole_steel S10 mount=buried depth=1.2" + tail));
	CHECK(errorLinesOf(catalogue) == std::vector<std::size_t>{4, 5, 6, 7, 8, 9, 10, 12});
	REQUIRE(catalogue.SteelPoles().size() == 3);
	CHECK(catalogue.FindSteel("S1")->Length() == doctest::Approx(8.0));
	CHECK(catalogue.FindSteel("S2")->Length() == doctest::Approx(9.1));
	auto const *const doored{catalogue.FindSteel("S10")};
	REQUIRE(doored != nullptr);
	CHECK(doored->depth == doctest::Approx(1.1));
	CHECK(doored->moment == doctest::Approx(7200.0));
	CHECK(doored->doorWidth == doctest::Approx(0.090));
}

TEST_CASE("power line catalogue: a catalogue beside the models adds its sources and luminaires, its remarks naming it")
{
	powerline::Catalog catalogue;
	catalogue.Parse(withSource(luminaireLine("L1", "")));
	REQUIRE(catalogue.Errors().empty());
	std::string const beside{"source b url=y title=u\n" + std::string{"luminaire P1 maker=m name=n power=70 flux=6000 cct=2000 spigot=42-60 length=700 width=300 height=200 src=b model=set/p1\n"} +
	                         "pole_spun E9/6 length=9 force=6 break=10.8 top=218 base=353 mass=1058 src=b\n" + luminaireLine("L1", "") +
	                         "luminaire P2 maker=m name=n power=70 flux=6000 cct=2000 spigot=42-60 length=700 width=300 height=200 src=c\n"};
	catalogue.ParseBeside(beside, "models/set/powerline_catalog.txt");
	// its luminaire with the source of its own, the one of the game's catalogue kept
	auto const *const added{catalogue.FindLuminaire("P1")};
	REQUIRE(added != nullptr);
	CHECK(added->model == "set/p1");
	CHECK(catalogue.FindSource("b") != nullptr);
	CHECK(catalogue.FindLuminaire("L1") != nullptr);
	// a pole is skipped with a warning; a code there already and a source nowhere are errors, all in the lines of that file
	CHECK(catalogue.FindSpun("E9/6") == nullptr);
	REQUIRE(catalogue.Warnings().size() == 1);
	CHECK(catalogue.Warnings().front().line == 3);
	CHECK(catalogue.Warnings().front().file == "models/set/powerline_catalog.txt");
	REQUIRE(catalogue.Errors().size() == 2);
	for (auto const &remark : catalogue.Errors())
		CHECK(remark.file == "models/set/powerline_catalog.txt");
	CHECK(catalogue.Errors()[0].line == 4);
	CHECK(catalogue.Errors()[1].line == 5);
	// another one after it, and the game's own catalogue still read once
	catalogue.ParseBeside(luminaireLine("Q1", "src=b"), "models/other/powerline_catalog.txt");
	CHECK(catalogue.FindLuminaire("Q1") != nullptr);
}
