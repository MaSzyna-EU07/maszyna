#include "stdafx.h"
#include "doctest.h"

#include "scenery_directives.h"

#include "utilities/parser.h"
#include "world/powerline_line.h"
#include "world/powerline_span.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <string>

// the entry of a power line in the scenery (world/powerline_line.h): read with the parser of the game and written back the
// same; then the tube of the conductor of a span, hanging as the physics of the spans says

namespace
{

std::string const entry{"powerline conductor AsXSn4x70 diameter 31.2 mass 941 cores 4 section 70 modulus 59000 expansion 2.3e-05 stress 15.4 temperature -5 colour 30 30 30\n"
                        "point 10.0000 8.5000 -4.2500 pole s1\n"
                        "point 50.0000 8.7500 -4.2500 pole S2\n"
                        "point 88.5000 8.2000 2.0000\n"
                        "endpowerline"};

// reads an entry as the scenery has it, past "node ... <name> powerline"
bool read(std::string const &Text, powerline::LineDefinition &Line, std::string &Error, glm::dvec3 const &Offset = glm::dvec3{0.0})
{
	cParser parser{Text};
	REQUIRE(parser.getToken<std::string>() == "powerline");
	return powerline::ReadLine(parser, Offset, Line, Error);
}

} // namespace

TEST_CASE("power line entry: read as it's written, in the units of the simulator")
{
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(entry, line, error));
	CHECK(error.empty());
	CHECK(line.wire.info.code == "AsXSn4x70");
	CHECK(line.wire.diameter == doctest::Approx(0.0312));
	CHECK(line.wire.massPerMetre == doctest::Approx(0.941));
	CHECK(line.wire.cores == 4);
	CHECK(line.wire.area == doctest::Approx(70e-6));
	CHECK(line.wire.modulus == doctest::Approx(59e9));
	CHECK(line.wire.stress == doctest::Approx(15.4e6));
	CHECK(line.wire.temperature == doctest::Approx(-5.0));
	CHECK(line.wire.referenceLoad == doctest::Approx(1.0));
	CHECK(line.colour == glm::ivec3{30, 30, 30});
	REQUIRE(line.points.size() == 3);
	CHECK(line.points[0].pole == "s1");
	// the names of the poles keep their case, as the other entries refer to them
	CHECK(line.points[1].pole == "S2");
	CHECK(line.points[2].pole.empty());
	CHECK(line.points[2].position.x == doctest::Approx(88.5));
}

TEST_CASE("power line entry: written back byte for byte, and from an origin block")
{
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(entry, line, error));
	CHECK(powerline::LineText(line, glm::dvec3{0.0}) == entry);
	// read inside an origin block, written back for the same block: the same text
	powerline::LineDefinition moved;
	glm::dvec3 const origin{1000.0, 0.0, -2000.0};
	REQUIRE(read(entry, moved, error, origin));
	CHECK(moved.points[0].position.x == doctest::Approx(1010.0));
	CHECK(powerline::LineText(moved, origin) == entry);
	// a load other than the bare conductor's is written, and read back
	line.wire.referenceLoad = 3.0;
	powerline::LineDefinition iced;
	REQUIRE(read(powerline::LineText(line, glm::dvec3{0.0}), iced, error));
	CHECK(iced.wire.referenceLoad == doctest::Approx(3.0));
}

TEST_CASE("power line entry: an anchor point is read and written back, after its pole")
{
	std::string const anchored{"powerline conductor AsXSn4x70 diameter 31.2 mass 941 cores 4 section 70 modulus 59000 expansion 2.3e-05 stress 15.4 temperature -5 colour 30 30 30\n"
	                           "point 10.0000 8.5000 -4.2500 pole s1\n"
	                           "point 50.0000 8.7500 -4.2500 pole S2 anchor\n"
	                           "point 70.0000 8.7500 -4.2500 anchor\n"
	                           "point 88.5000 8.2000 2.0000\n"
	                           "endpowerline"};
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(anchored, line, error));
	REQUIRE(line.points.size() == 4);
	CHECK_FALSE(line.points[0].anchor);
	CHECK(line.points[1].anchor);
	CHECK(line.points[1].pole == "S2");
	CHECK(line.points[2].anchor);
	CHECK(line.points[2].pole.empty());
	CHECK(powerline::LineText(line, glm::dvec3{0.0}) == anchored);
	// an entry without anchors is written as it was
	REQUIRE(read(entry, line, error));
	CHECK(std::ranges::none_of(line.points, &powerline::LinePoint::anchor));
	CHECK(powerline::LineText(line, glm::dvec3{0.0}) == entry);
}

TEST_CASE("power line spans: one over 100 m is drawn with more points and from farther, a shorter one as before")
{
	for (auto const length : {0.0, 50.0, 100.0})
	{
		CHECK(powerline::SpanSamples(length, 24) == 24);
		CHECK(powerline::SpanReach(length) == 0.0);
	}
	CHECK(powerline::SpanSamples(450.0, 24) == 108);
	CHECK(powerline::SpanReach(450.0) == doctest::Approx(175.0));
	// no more points past 1000 m, but seen from its ends still
	CHECK(powerline::SpanSamples(5000.0, 24) == 240);
	CHECK(powerline::SpanReach(5000.0) == doctest::Approx(2450.0));
}

TEST_CASE("power line spans: one stress in a tension section, that of its ruling span")
{
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(entry, line, error));
	auto const at = [&line](std::initializer_list<double> const Along, std::initializer_list<bool> const Anchors) {
		line.points.clear();
		auto anchor{Anchors.begin()};
		for (auto const x : Along)
		{
			line.points.push_back({glm::dvec3{x, 8.0, 0.0}, {}, *anchor++});
		}
	};
	auto const stressOf = [&line](double const Length) { return powerline::StressAt(line.wire, Length, 15.0); };
	// no anchors: one section of spans 30, 40 and 50
	at({0.0, 30.0, 70.0, 120.0}, {false, false, false, false});
	auto const whole{powerline::RulingSpan(std::array{30.0, 40.0, 50.0}).value()};
	auto stresses{powerline::SpanStresses(line, 15.0)};
	REQUIRE(stresses.size() == 3);
	for (auto const stress : stresses)
	{
		CHECK(stress == doctest::Approx(stressOf(whole)));
	}
	// an anchor at the second point: the first span alone, then the other two
	at({0.0, 30.0, 70.0, 120.0}, {false, true, false, false});
	stresses = powerline::SpanStresses(line, 15.0);
	CHECK(stresses[0] == doctest::Approx(stressOf(30.0)));
	CHECK(stresses[1] == doctest::Approx(stressOf(powerline::RulingSpan(std::array{40.0, 50.0}).value())));
	CHECK(stresses[2] == stresses[1]);
	// anchors at the ends change nothing; every point anchored: each span its own
	at({0.0, 30.0, 70.0, 120.0}, {true, false, false, true});
	CHECK(powerline::SpanStresses(line, 15.0)[1] == doctest::Approx(stressOf(whole)));
	at({0.0, 30.0, 70.0, 120.0}, {true, true, true, true});
	stresses = powerline::SpanStresses(line, 15.0);
	CHECK(stresses[0] == doctest::Approx(stressOf(30.0)));
	CHECK(stresses[2] == doctest::Approx(stressOf(50.0)));
	// two points on one pole don't rule their section, nor hang: a section of them alone has no stress
	at({0.0, 30.0, 30.0, 70.0}, {false, false, false, false});
	stresses = powerline::SpanStresses(line, 15.0);
	CHECK(stresses[0] == doctest::Approx(stressOf(powerline::RulingSpan(std::array{30.0, 40.0}).value())));
	at({0.0, 30.0, 30.0, 70.0}, {false, true, true, false});
	CHECK(powerline::SpanStresses(line, 15.0)[1] == 0.0);
	// one point, no spans
	at({0.0}, {false});
	CHECK(powerline::SpanStresses(line, 15.0).empty());
}

TEST_CASE("power line entry: a broken one is told, and the parser left past its end")
{
	auto const check = [](std::string const &Text, std::string_view Reason)
	{
		cParser parser{Text + " node"};
		REQUIRE(parser.getToken<std::string>() == "powerline");
		powerline::LineDefinition line;
		std::string error;
		CHECK_FALSE(powerline::ReadLine(parser, glm::dvec3{0.0}, line, error));
		INFO(error);
		CHECK(error.find(Reason) != std::string::npos);
		// whatever comes after the entry is read as it would be
		CHECK(parser.getToken<std::string>() == "node");
	};
	check("powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature 0 point 0 0 0 endpowerline", "two points");
	check("powerline conductor x diameter 1 mass 1 cores 2.5 section 1 modulus 1 expansion 1 stress 1 temperature 0 point 0 0 0 point 1 0 0 endpowerline", "whole number");
	check("powerline conductor x diameter 1 mass 1 cores 1 point 0 0 0 point 1 0 0 endpowerline", "incomplete");
	check("powerline conductor x diameter 1 mass q cores 1 point 0 0 0 point 1 0 0 endpowerline", "isn't a number");
	check("powerline point 0 0 0 point 10 0 0 endpowerline", "conductor is missing");
	check("powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature 0 tower 3 point 0 0 0 point 1 0 0 endpowerline", "\"tower\"");
	check("powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature 0 point 0 x 0 point 1 0 0 endpowerline", "three numbers");
}

TEST_CASE("power line entry: one cut short ends at its own end, the next entry is read whole")
{
	// a value missing right before the end of the entry: the end isn't taken for the value, so skipping the broken entry
	// stops there and doesn't swallow the nodes after it
	auto const check = [](std::string const &Broken, std::string_view Reason)
	{
		INFO(Broken);
		cParser parser{Broken + " node -1 0 next " + entry};
		REQUIRE(parser.getToken<std::string>() == "powerline");
		powerline::LineDefinition line;
		std::string error;
		CHECK_FALSE(powerline::ReadLine(parser, glm::dvec3{0.0}, line, error));
		CHECK(error.find(Reason) != std::string::npos);
		CHECK(parser.getToken<std::string>() == "node");
		CHECK(parser.getToken<std::string>() == "-1");
		CHECK(parser.getToken<std::string>() == "0");
		CHECK(parser.getToken<std::string>() == "next");
		REQUIRE(parser.getToken<std::string>() == "powerline");
		powerline::LineDefinition next;
		CHECK(powerline::ReadLine(parser, glm::dvec3{0.0}, next, error));
		CHECK(next.points.size() == 3);
	};
	std::string const wire{"powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature 0 "};
	check(wire + "point 1 2 endpowerline", "three numbers");
	check(wire + "point 0 0 0 point 1 0 0 pole endpowerline", "pole of point 2");
	check(wire + "point 0 0 0 point 1 0 0 colour 1 2 endpowerline", "colour");
	check("powerline conductor endpowerline", "code of the conductor");
	check("powerline conductor x diameter endpowerline", "isn't a number");
	check("powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature endpowerline", "isn't a number");
	// the end keyword is told apart whatever its case
	check(wire + "point 1 2 EndPowerLine", "three numbers");
}

TEST_CASE("power line entry: one cut short by the end of the file is told and read no further")
{
	for (std::string const text : {"powerline conductor x diameter 1 mass 1 cores 1 section 1 modulus 1 expansion 1 stress 1 temperature 0 point 1 2", "powerline conductor", "powerline point"})
	{
		INFO(text);
		cParser parser{text};
		REQUIRE(parser.getToken<std::string>() == "powerline");
		powerline::LineDefinition line;
		std::string error;
		CHECK_FALSE(powerline::ReadLine(parser, glm::dvec3{0.0}, line, error));
		CHECK(parser.getToken<std::string>().empty());
	}
}

TEST_CASE("power line tube: from support to support, hanging as the span sags, as thick as the conductor")
{
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(entry, line, error));
	auto const &wire{line.wire};
	glm::dvec3 const start{0.0, 8.0, 0.0};
	glm::dvec3 const end{30.0, 9.0, 40.0}; // 50 m on the level, a metre up
	int const sides{6};
	int const samples{21};
	auto const stress{powerline::StressAt(wire, 50.0, 15.0)};
	auto const tube{powerline::SpanTube(wire, start, end, stress, sides, samples)};
	REQUIRE(tube.size() == static_cast<std::size_t>((samples - 1) * sides * 6));
	auto const radius{0.5 * wire.diameter};
	// the first ring around the start, the last around the end
	CHECK(glm::distance(tube[0].position, start) == doctest::Approx(radius));
	CHECK(glm::distance(tube[tube.size() - 2].position, end) == doctest::Approx(radius));
	// the middle of the span sags below the chord as much as the catenary does
	auto const sag{powerline::MidSag(50.0, 1.0, powerline::CatenaryParameter(wire, stress)).value()};
	auto lowest{1e9};
	for (auto const &vertex : tube)
	{
		// every point a radius off the axis, along its normal
		CHECK(glm::length(vertex.normal) == doctest::Approx(1.0).epsilon(1e-4));
		lowest = std::min(lowest, vertex.position.y);
	}
	CHECK(sag > 0.1);
	CHECK(lowest < 8.5 - sag + 0.1);
	CHECK(lowest > 8.5 - sag - 0.3);
	// faces turned out: the normal of a triangle points the way of its vertices'
	for (std::size_t i = 0; i < tube.size(); i += 3)
	{
		auto const face{glm::cross(tube[i + 1].position - tube[i].position, tube[i + 2].position - tube[i].position)};
		CHECK(glm::dot(face, glm::dvec3{tube[i].normal + tube[i + 1].normal + tube[i + 2].normal}) > 0.0);
	}
	// two points on one pole don't hang
	CHECK(powerline::SpanTube(wire, start, start + glm::dvec3{0.0, 0.5, 0.0}, stress, sides, samples).empty());
	// nor a span at a stress that can't hang it
	CHECK(powerline::SpanTube(wire, start, end, 0.0, sides, samples).empty());
	CHECK(powerline::SpanTube(wire, start, end, -stress, sides, samples).empty());
}

TEST_CASE("power line entry: no word of it is a directive of a release reading it as tokens between nodes")
{
	// a release without power lines reads the entry token by token: one of its words that's a directive would start it
	// there, an "area" reading on to an "endarea" past the rest of the scenery
	powerline::LineDefinition line;
	std::string error;
	REQUIRE(read(entry, line, error));
	line.points.front().anchor = true;
	auto const text{powerline::LineText(line, glm::dvec3{0.0})};
	CHECK(text.find(" section ") != std::string::npos);
	CHECK(text.find(" anchor") != std::string::npos);
	CHECK(test::DirectivesIn(text).empty());
	// the old name of the key is no key of the entry any more
	CHECK_FALSE(read("powerline conductor x diameter 1 mass 1 cores 1 area 1 modulus 1 expansion 1 stress 1 temperature 0 point 0 0 0 point 1 0 0 endpowerline", line, error));
}

TEST_CASE("power line: a word is a directive of an older release whatever its case")
{
	CHECK(powerline::IsSceneryDirective("area"));
	CHECK(powerline::IsSceneryDirective("Event"));
	CHECK(powerline::IsSceneryDirective("NODE"));
	CHECK_FALSE(powerline::IsSceneryDirective("pole_12"));
	CHECK_FALSE(powerline::IsSceneryDirective(""));
}

TEST_CASE("power line: a span crosses a segment in plan, whatever the heights; alongside or short of it doesn't")
{
	glm::dvec3 const a{0.0, 7.0, 0.0};
	glm::dvec3 const b{40.0, 7.0, 0.0};
	CHECK(powerline::CrossInPlan(a, b, {20.0, 5.8, -10.0}, {20.0, 5.8, 10.0}));
	// where: half the way of the first, a quarter of the second
	auto const crossing{powerline::CrossingInPlan(a, b, {20.0, 5.8, -5.0}, {20.0, 5.8, 15.0})};
	REQUIRE(crossing.has_value());
	CHECK(crossing->x == doctest::Approx((20.0 - a.x) / (b.x - a.x)));
	CHECK(crossing->y == doctest::Approx(0.25));
	CHECK(powerline::CrossInPlan(a, b, {20.0, 0.0, -10.0}, {20.0, 50.0, 10.0}));
	CHECK_FALSE(powerline::CrossInPlan(a, b, {50.0, 5.8, -10.0}, {50.0, 5.8, 10.0}));
	CHECK_FALSE(powerline::CrossInPlan(a, b, {0.0, 5.8, 3.0}, {40.0, 5.8, 3.0}));
	CHECK_FALSE(powerline::CrossInPlan(a, b, {20.0, 5.8, 1.0}, {20.0, 5.8, 10.0}));
	powerline::LineDefinition line;
	line.points.emplace_back(a, "", true);
	line.points.emplace_back(b, "", false);
	line.points.push_back({{40.0, 7.0, 40.0}, "", true});
	CHECK(powerline::CrossesInPlan(line, {30.0, 5.8, 20.0}, {50.0, 5.8, 20.0}));
	CHECK_FALSE(powerline::CrossesInPlan(line, {10.0, 5.8, 20.0}, {30.0, 5.8, 20.0}));
	line.wire.kind = powerline::ConductorKind::bundle;
	CHECK(powerline::IsLowVoltage(line));
	line.wire.kind = powerline::ConductorKind::bare;
	CHECK_FALSE(powerline::IsLowVoltage(line));
}
