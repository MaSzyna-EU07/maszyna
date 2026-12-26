#include "stdafx.h"
#include "doctest.h"

#include "scenery_directives.h"

#include "utilities/parser.h"
#include "world/powerline_poleentry.h"

#include <string>

// the entry of a pole of a power line in the scenery (world/powerline_poleentry.h): read with the parser of the game and
// written back the same

namespace
{

std::string const entry{"powerpole 12.5000 7.2500 -40.0000 90.0000 family spun code E12/10 depth 2.0000 fitting clamp ABC-bracket "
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

TEST_CASE("power pole entry: a steel pole is read and written with its family, without a depth when it has none")
{
	std::string const steel{"powerpole 1.0000 2.0000 3.0000 0.0000 family steel code S-80PC-3 lamp W1-150/5 BRP102-LED110 0.0000 lights 3 endpowerpole"};
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(steel, pole, error));
	CHECK(pole.spec.family == powerline::PoleFamily::steel);
	CHECK(pole.spec.code == "S-80PC-3");
	CHECK_FALSE(pole.spec.depth.has_value());
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == steel);
	CHECK(powerline::FamilyName(powerline::PoleFamily::steel) == "steel");
	// a family no release knows is told with the ones there are
	powerline::PoleEntry wrong;
	CHECK_FALSE(read("powerpole 1.0000 2.0000 3.0000 0.0000 family wooden code X endpowerpole", wrong, error));
	CHECK(error.find("steel") != std::string::npos);
}

TEST_CASE("power pole entry: the model an earlier editor named is read past and not written")
{
	std::string const named{"powerpole 12.5000 7.2500 -40.0000 90.0000 model generated/powerline/E12_10_d200_ABC-bracket.t3d family spun code E12/10 depth 2.0000 fitting clamp ABC-bracket "
	                        "lamp W1-150/5 SGS102-150 90.0000 material elektryczne/slup_beton lights 3 endpowerpole"};
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(named, pole, error));
	CHECK(pole.spec.code == "E12/10");
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == entry);
}

TEST_CASE("power pole entry: how a luminaire sits on its arm is read and written only where it's given")
{
	std::string const mounted{"powerpole 1.0000 2.0000 3.0000 0.0000 family lighting code EOP10,5/2,5 "
	                          "lamp W1-150/5 SET-0-15 0.0000 tilt 10.0000 roll -3.0000 lamp W1-150/5 SET-0-15 180.0000 turn 4.0000 "
	                          "lamp W1-150/5 SGS102-150 90.0000 lights 3 endpowerpole"};
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(mounted, pole, error));
	REQUIRE(pole.spec.lamps.size() == 3);
	auto const &first{pole.spec.lamps[0]};
	REQUIRE(first.tilt.has_value());
	CHECK(*first.tilt == doctest::Approx(10.0));
	CHECK(first.roll == doctest::Approx(-3.0));
	CHECK(first.turn == doctest::Approx(0.0));
	CHECK_FALSE(pole.spec.lamps[1].tilt.has_value());
	CHECK(pole.spec.lamps[1].turn == doctest::Approx(4.0));
	CHECK_FALSE(pole.spec.lamps[2].tilt.has_value());
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == mounted);
	// a mounting value that isn't a number
	CHECK_FALSE(read("powerpole 1 2 3 0 model m family spun code c lamp a l 0 tilt x endpowerpole", pole, error));
	CHECK(error.find("tilt") != std::string::npos);
}

TEST_CASE("power pole entry: the lean of a pole is read and written only when it leans")
{
	std::string const leaning{"powerpole 1.0000 2.0000 3.0000 45.0000 family spun code E10,5/4,3 lean 0.7500 -0.2500 lights 3 endpowerpole"};
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(leaning, pole, error));
	CHECK(pole.lean.x == doctest::Approx(0.75));
	CHECK(pole.lean.y == doctest::Approx(-0.25));
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}) == leaning);
	CHECK(test::DirectivesIn(leaning).empty());
	// upright, it isn't written
	pole.lean = glm::dvec2{0.0};
	CHECK(powerline::PoleText(pole, glm::dvec3{0.0}).find(" lean ") == std::string::npos);
	// a lean of one number only
	CHECK_FALSE(read("powerpole 1 2 3 0 family spun code c lean 1 endpowerpole", pole, error));
	CHECK(error.find("lean") != std::string::npos);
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
	broken("powerpole 1 2 3 0 model m family wooden code c endpowerpole", "family");
	broken("powerpole 1 2 3 0 model m family spun code c fitting hook h endpowerpole", "fitting");
	broken("powerpole 1 2 3 0 model m family spun code c lamp a l north endpowerpole", "heading");
	broken("powerpole 1 2 3 0 model m family spun code c tower 3 endpowerpole", "\"tower\"");
	broken("powerpole 1 2 3 0 family spun endpowerpole", "the code is missing");
}

TEST_CASE("power pole entry: one cut short ends at its own end, the next entry is read whole")
{
	// a value missing right before the end of the entry: the end isn't taken for the value, so skipping the broken entry
	// stops there and doesn't swallow the nodes after it
	auto const check = [](std::string const &Broken, std::string_view Reason)
	{
		INFO(Broken);
		cParser parser{Broken + " node -1 0 next " + entry};
		REQUIRE(parser.getToken<std::string>() == "powerpole");
		powerline::PoleEntry pole;
		std::string error;
		CHECK_FALSE(powerline::ReadPole(parser, glm::dvec3{0.0}, pole, error));
		CHECK(error.find(Reason) != std::string::npos);
		CHECK(parser.getToken<std::string>() == "node");
		CHECK(parser.getToken<std::string>() == "-1");
		CHECK(parser.getToken<std::string>() == "0");
		CHECK(parser.getToken<std::string>() == "next");
		REQUIRE(parser.getToken<std::string>() == "powerpole");
		powerline::PoleEntry next;
		CHECK(powerline::ReadPole(parser, glm::dvec3{0.0}, next, error));
		CHECK(next.spec.lamps.size() == 1);
	};
	std::string const start{"powerpole 1 2 3 0 model m family spun code c "};
	check(start + "lamp W1-50/5 SGS102-150 endpowerpole", "heading");
	check(start + "lamp W1-50/5 endpowerpole", "luminaire of the lamp");
	check(start + "lamp endpowerpole", "arm of the lamp");
	check(start + "fitting clamp endpowerpole", "code of the fitting");
	check(start + "fitting endpowerpole", "kind of the fitting");
	check(start + "depth endpowerpole", "depth");
	check(start + "lights endpowerpole", "lights");
	check("powerpole 1 2 3 0 model endpowerpole", "the model is missing");
	check("powerpole 1 2 3 0 model m family endpowerpole", "the family is missing");
	check("powerpole 1 2 3 0 model m code endpowerpole", "the code is missing");
	check("powerpole 1 2 3 0 family spun endpowerpole", "the code is missing");
	check("powerpole 1 2 3 endpowerpole", "four numbers");
	check(start + "lamp W1-50/5 SGS102-150 EndPowerPole", "heading");
}

TEST_CASE("power pole entry: one cut short by the end of the file is told and read no further")
{
	for (std::string const text : {"powerpole 1 2 3 0 model m family spun code c lamp a l", "powerpole 1 2", "powerpole 1 2 3 0 model"})
	{
		INFO(text);
		cParser parser{text};
		REQUIRE(parser.getToken<std::string>() == "powerpole");
		powerline::PoleEntry pole;
		std::string error;
		CHECK_FALSE(powerline::ReadPole(parser, glm::dvec3{0.0}, pole, error));
		CHECK(parser.getToken<std::string>().empty());
	}
}

TEST_CASE("power pole entry: no word of it is a directive of a release reading it as tokens between nodes")
{
	powerline::PoleEntry pole;
	std::string error;
	REQUIRE(read(entry, pole, error));
	pole.spec.lamps.front().tilt = 5.0;
	pole.spec.lamps.front().roll = 2.0;
	pole.spec.lamps.front().turn = -3.0;
	auto const text{powerline::PoleText(pole, glm::dvec3{0.0})};
	CHECK(text.find(" turn ") != std::string::npos);
	CHECK(test::DirectivesIn(text).empty());
}
