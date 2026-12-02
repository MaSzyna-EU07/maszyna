#include "stdafx.h"
#include "doctest.h"

#include "world/powerline_catalog.h"
#include "world/powerline_profile.h"

#include <cmath>
#include <filesystem>
#include <string>

// the catalogue of the power line tool (world/powerline_catalog.h): the real file, as the game data has it, read in full and
// checked against what the makers' catalogues say of their poles; then what a broken line leads to

namespace
{

powerline::Catalog realCatalogue()
{
	powerline::Catalog catalogue;
	REQUIRE(catalogue.Load(std::filesystem::path{EU07_UNIT_TESTS_DATA} / "powerline_catalog.txt"));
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
	CHECK(catalogue.Arms().size() == 25);
	CHECK(catalogue.Conductors().size() == 12);
	CHECK(catalogue.Luminaires().size() == 9);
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

	CHECK(catalogue.EmbedmentDepth(powerline::PoleFamily::spun) == doctest::Approx(2.0));
	CHECK(catalogue.ClearanceHeight("ground_lv") == doctest::Approx(5.0));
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

TEST_CASE("power line catalogue: a missing file is told apart")
{
	powerline::Catalog catalogue;
	CHECK_FALSE(catalogue.Load(std::filesystem::path{EU07_UNIT_TESTS_DATA} / "no_such_catalogue.txt"));
	CHECK(catalogue.SpunPoles().empty());
}
