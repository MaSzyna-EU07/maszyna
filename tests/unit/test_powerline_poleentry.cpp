#include "stdafx.h"
#include "doctest.h"

#include "utilities/parser.h"
#include "world/powerline_poleentry.h"

#include <string>

// the entry of a pole of a power line in the scenery (world/powerline_poleentry.h): read with the parser of the game and
// written back the same

namespace
{

std::string const entry{"powerpole 12.5000 7.2500 -40.0000 90.0000 model generated/powerline/E12_10_d200_ABC-bracket.t3d family spun code E12/10 depth 2.0000 fitting clamp ABC-bracket "
                        "lamp W1-150/5 SGS102-150 90.0000 material elektryczne/slup_beton lights 3 endpowerpole"};

bool read(std::string const &Text, powerline::PoleEntry &Pole, std::string &Error, glm::dvec3 const &Offset = glm::dvec3{0.0})
{
	cParser parser{Text + " node"};
	REQUIRE(parser.getToken<std::string>() == "powerpole");
	auto const read{powerline::ReadPole(parser, Offset, Pole, Error)};
	// whatever comes after the entry is read as it would be
	CHECK(parser.getToken<std::string>() == "node");
	return read;
}

} // namespace

TEST_CASE("power pole entry: read with the case of its names, written back byte for byte")
{
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(entry, pole, error));
	CHECK(pole.position == glm::dvec3{12.5, 7.25, -40.0});
	CHECK(pole.yaw == doctest::Approx(90.0));
	CHECK(pole.model == "generated/powerline/E12_10_d200_ABC-bracket.t3d");
	CHECK(pole.spec.family == powerline::PoleFamily::spun);
	CHECK(pole.spec.code == "E12/10");
	REQUIRE(pole.spec.depth.has_value());
	CHECK(*pole.spec.depth == doctest::Approx(2.0));
	CHECK(pole.spec.fitting == powerline::Fitting::clamp);
	CHECK(pole.spec.fittingCode == "ABC-bracket");
	REQUIRE(pole.spec.lamps.size() == 1);
	CHECK(pole.spec.lamps[0].arm == "W1-150/5");
	CHECK(pole.spec.lamps[0].luminaire == "SGS102-150");
	CHECK(pole.spec.material == "elektryczne/slup_beton");
	CHECK(pole.lights == doctest::Approx(3.0));
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == entry);
	// from an origin block and back
	glm::dvec3 const origin{-500.0, 0.0, 300.0};
	powerline::PoleEntry moved;
	REQUIRE(read(entry, moved, error, origin));
	CHECK(moved.position.x == doctest::Approx(-487.5));
	CHECK(powerline::PoleText(moved, origin) == entry);
}

TEST_CASE("power pole entry: a broken one is told and skipped")
{
	auto const broken = [](std::string const &Text, std::string_view Reason)
	{
		powerline::PoleEntry pole;
		std::string error;
		CHECK_FALSE(read(Text, pole, error));
		INFO(error);
		CHECK(error.find(Reason) != std::string::npos);
	};
	broken("powerpole 1 2 x 0 model m family spun code c endpowerpole", "four numbers");
	broken("powerpole 1 2 3 0 model m family steel code c endpowerpole", "family");
	broken("powerpole 1 2 3 0 model m family spun code c fitting hook h endpowerpole", "fitting");
	broken("powerpole 1 2 3 0 model m family spun code c lamp a l north endpowerpole", "heading");
	broken("powerpole 1 2 3 0 model m family spun code c tower 3 endpowerpole", "\"tower\"");
	broken("powerpole 1 2 3 0 family spun code c endpowerpole", "missing");
}
