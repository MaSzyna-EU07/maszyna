/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_line.h"

#include "utilities/parser.h"
#include "world/powerline_reader.h"
#include "world/powerline_span.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <limits>
#include <numbers>
#include <set>
#include <span>
#include <utility>

namespace powerline
{

namespace
{

double constexpr millimetre{0.001};
double constexpr perKilometre{0.001};
double constexpr squareMillimetre{1.0e-6};
double constexpr megapascal{1.0e6};
// a span shorter than this (level) doesn't hang: the points are on one pole
double constexpr shortestSpan{0.1};

std::string const endKeyword{"endpowerline"};

// SpanSamples() (metres)
double constexpr plainSpan{100.0};
double constexpr longestDrawn{1000.0};

// how far apart two points are on the level
double levelLength(glm::dvec3 const &Start, glm::dvec3 const &End)
{
	return glm::length(glm::dvec2{End.x - Start.x, End.z - Start.z});
}

bool readConductor(EntryReader &Reader, Conductor &Wire, std::string &Error)
{
	if (false == Reader.Word(Wire.info.code, false))
	{
		Error = "the code of the conductor is missing";
		return false;
	}
	std::vector<std::pair<std::string, double>> values;
	auto token{Reader.Next()};
	while (std::ranges::find(ConductorKeys, token) != ConductorKeys.end())
	{
		double value{0.0};
		if (false == Reader.Number(value))
		{
			Error = std::format("the value of \"{}\" of conductor {} isn't a number", token, Wire.info.code);
			return false;
		}
		values.emplace_back(std::move(token), value);
		token = Reader.Next();
	}
	Reader.Unread(std::move(token));
	Error = SetConductor(Wire, values);
	return Error.empty();
}

bool readPoint(EntryReader &Reader, glm::dvec3 const &Offset, LineDefinition &Line, std::string &Error)
{
	LinePoint point;
	if (false == Reader.Number(point.position.x) || false == Reader.Number(point.position.y) || false == Reader.Number(point.position.z))
	{
		Error = std::format("point {} isn't three numbers", Line.points.size() + 1);
		return false;
	}
	point.position += Offset;
	if (auto token{Reader.Next()}; token == "pole")
	{
		if (false == Reader.Word(point.pole, false))
		{
			Error = std::format("the pole of point {} is missing", Line.points.size() + 1);
			return false;
		}
	}
	else
	{
		Reader.Unread(std::move(token));
	}
	if (auto token{Reader.Next()}; token == "anchor")
	{
		point.anchor = true;
	}
	else
	{
		Reader.Unread(std::move(token));
	}
	Line.points.push_back(std::move(point));
	return true;
}

bool readColour(EntryReader &Reader, LineDefinition &Line, std::string &Error)
{
	glm::dvec3 colour{0.0};
	if (false == Reader.Number(colour.r) || false == Reader.Number(colour.g) || false == Reader.Number(colour.b))
	{
		Error = "colour isn't three numbers";
		return false;
	}
	SetColour(Line, colour);
	return true;
}

// one keyword of the entry and what follows it; false and Error set if it's broken
bool readPart(EntryReader &Reader, std::string const &Keyword, glm::dvec3 const &Offset, LineDefinition &Line, std::string &Error)
{
	if (Keyword == "conductor")
	{
		return readConductor(Reader, Line.wire, Error);
	}
	if (Keyword == "point")
	{
		return readPoint(Reader, Offset, Line, Error);
	}
	if (Keyword == "colour")
	{
		return readColour(Reader, Line, Error);
	}
	Error = std::format("\"{}\" isn't known", Keyword);
	return false;
}

std::string number(double const Value)
{
	return std::format("{:.4f}", std::abs(Value) < 0.00005 ? 0.0 : Value);
}

// the directions out of the axis of the tube to the points of a ring of it, square to Tangent, the first and the last the same
void ring(glm::dvec3 const &Tangent, int const Sides, std::vector<glm::dvec3> &Normals)
{
	glm::dvec3 const up{0.0, 1.0, 0.0};
	auto side{glm::cross(Tangent, up)};
	side = glm::length(side) > 1e-9 ? glm::normalize(side) : glm::dvec3{1.0, 0.0, 0.0};
	auto const rise{glm::normalize(glm::cross(side, Tangent))};
	Normals.clear();
	for (int k = 0; k <= Sides; ++k)
	{
		auto const angle{2.0 * std::numbers::pi * k / Sides};
		Normals.push_back(side * std::cos(angle) + rise * std::sin(angle));
	}
}

} // namespace

bool ReadLine(cParser &Input, glm::dvec3 const &Offset, LineDefinition &Line, std::string &Error)
{
	Line = LineDefinition{};
	EntryReader reader{Input, endKeyword};
	auto token{reader.Next()};
	while (false == token.empty() && token != endKeyword)
	{
		if (false == readPart(reader, token, Offset, Line, Error))
		{
			// the end of the entry is never taken for a value, so this stops at the end of this entry
			reader.SkipToEnd();
			return false;
		}
		token = reader.Next();
	}
	Error = LineProblem(Line);
	return Error.empty();
}

std::string SetConductor(Conductor &Wire, std::span<std::pair<std::string, double> const> const Values)
{
	std::set<std::string_view, std::less<>> given;
	for (auto const &[key, value] : Values)
	{
		given.insert(key);
		if (key == "diameter")
		{
			Wire.diameter = value * millimetre;
		}
		else if (key == "mass")
		{
			Wire.massPerMetre = value * perKilometre;
		}
		else if (key == "cores")
		{
			// a whole number, as in the catalogue: 2.5 cores aren't rounded into a conductor (0: told as incomplete below)
			Wire.cores = value == std::floor(value) && value >= 1.0 && value <= std::numeric_limits<int>::max() ? static_cast<int>(value) : 0;
		}
		else if (key == "section")
		{
			Wire.area = value * squareMillimetre;
		}
		else if (key == "modulus")
		{
			Wire.modulus = value * megapascal;
		}
		else if (key == "expansion")
		{
			Wire.expansion = value;
		}
		else if (key == "stress")
		{
			Wire.stress = value * megapascal;
		}
		else if (key == "temperature")
		{
			Wire.temperature = value;
		}
		else
		{
			Wire.referenceLoad = value;
		}
	}
	if (auto const complete{std::ranges::all_of(ConductorKeys, [&given](std::string_view const Key) { return Key == "load" || given.contains(Key); })}; false == complete || Wire.diameter <= 0.0 || Wire.massPerMetre <= 0.0 || Wire.cores <= 0 || Wire.area <= 0.0 || Wire.modulus <= 0.0 || Wire.stress <= 0.0 || Wire.referenceLoad < 1.0)
	{
		return std::format("conductor {} is incomplete: diameter, mass, cores, section, modulus, expansion, stress and temperature, all above 0, the cores a whole number", Wire.info.code);
	}
	return {};
}

void SetColour(LineDefinition &Line, glm::dvec3 const &Colour)
{
	Line.colour = glm::clamp(glm::ivec3{glm::round(Colour)}, glm::ivec3{0}, glm::ivec3{255});
}

std::string LineProblem(LineDefinition const &Line)
{
	if (Line.wire.info.code.empty())
	{
		return "the conductor is missing";
	}
	if (Line.points.size() < 2)
	{
		return "a line takes two points or more";
	}
	return {};
}

std::string LineText(LineDefinition const &Line, glm::dvec3 const &Offset)
{
	auto const &wire{Line.wire};
	std::string text{std::format("powerline conductor {} diameter {} mass {} cores {} section {} modulus {} expansion {} stress {} temperature {}", wire.info.code, wire.diameter / millimetre,
	                             wire.massPerMetre / perKilometre, wire.cores, wire.area / squareMillimetre, wire.modulus / megapascal, wire.expansion, wire.stress / megapascal, wire.temperature)};
	if (wire.referenceLoad != 1.0)
	{
		text += std::format(" load {}", wire.referenceLoad);
	}
	text += std::format(" colour {} {} {}\n", Line.colour.r, Line.colour.g, Line.colour.b);
	for (auto const &point : Line.points)
	{
		auto const position{point.position - Offset};
		text += std::format("point {} {} {}", number(position.x), number(position.y), number(position.z));
		if (false == point.pole.empty())
		{
			text += std::format(" pole {}", point.pole);
		}
		if (point.anchor)
		{
			text += " anchor";
		}
		text += "\n";
	}
	text += endKeyword;
	return text;
}

void RunOn(LineDefinition &Line, LinePoint Next, bool const Tied)
{
	if (false == Line.points.empty())
	{
		Line.points.back().anchor = Tied;
	}
	Line.points.push_back(std::move(Next));
}

std::vector<double> LastSection(LineDefinition const &Line)
{
	auto const &points{Line.points};
	std::vector<double> lengths;
	for (std::size_t i = 1; i < points.size(); ++i)
	{
		if (points[i - 1].anchor)
		{
			lengths.clear();
		}
		lengths.push_back(levelLength(points[i - 1].position, points[i].position));
	}
	return lengths;
}

std::vector<double> SpanStresses(LineDefinition const &Line, double const Temperature)
{
	auto const &points{Line.points};
	std::vector stresses(points.size() > 1 ? points.size() - 1 : 0, 0.0);
	std::size_t first{0};
	for (std::size_t i = 0; i < stresses.size(); ++i)
	{
		if (i + 1 < stresses.size() && false == points[i + 1].anchor)
		{
			continue;
		}
		// the spans first..i are a tension section: the ones long enough to hang rule it
		std::vector<double> lengths;
		for (auto span{first}; span <= i; ++span)
		{
			if (auto const length{levelLength(points[span].position, points[span + 1].position)}; length >= shortestSpan)
			{
				lengths.push_back(length);
			}
		}
		auto const ruling{RulingSpan(lengths)};
		std::ranges::fill(std::span{stresses}.subspan(first, i + 1 - first), ruling.has_value() ? StressAt(Line.wire, *ruling, Temperature) : 0.0);
		first = i + 1;
	}
	return stresses;
}

int SpanSamples(double const Length, int const Plain)
{
	return static_cast<int>(std::ceil(Plain * std::clamp(Length, plainSpan, longestDrawn) / plainSpan));
}

double SpanReach(double const Length)
{
	return 0.5 * (std::max(plainSpan, Length) - plainSpan);
}

std::vector<TubeVertex> SpanTube(Conductor const &Wire, glm::dvec3 const &Start, glm::dvec3 const &End, double const Stress, int const Sides, int const Samples)
{
	glm::dvec2 const level{End.x - Start.x, End.z - Start.z};
	auto const length{glm::length(level)};
	if (length < shortestSpan || Wire.diameter <= 0.0)
	{
		return {};
	}
	auto const parameter{CatenaryParameter(Wire, Stress)};
	if (false == std::isfinite(parameter) || parameter <= 0.0)
	{
		return {};
	}
	auto const curve{SpanCurve(length, End.y - Start.y, parameter, std::max(2, Samples))};
	if (curve.empty())
	{
		return {};
	}
	auto const way{level / length};
	std::vector<glm::dvec3> points;
	points.reserve(curve.size());
	for (auto const &point : curve)
	{
		points.emplace_back(Start.x + way.x * point.along, Start.y + point.up, Start.z + way.y * point.along);
	}
	auto const sides{std::max(3, Sides)};
	auto const radius{0.5 * Wire.diameter};
	std::vector<std::vector<glm::dvec3>> rings(points.size());
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		auto const &before{points[i == 0 ? 0 : i - 1]};
		auto const &after{points[std::min(i + 1, points.size() - 1)]};
		ring(glm::normalize(after - before), sides, rings[i]);
	}
	std::vector<TubeVertex> vertices;
	vertices.reserve((points.size() - 1) * sides * 6);
	auto const vertex = [&points, &rings, radius, sides, length](std::size_t const I, int const K)
	{
		auto const &normal{rings[I][K]};
		return TubeVertex{points[I] + normal * radius, glm::vec3{normal}, glm::vec2{static_cast<float>(K) / sides, static_cast<float>(length * I / (points.size() - 1))}};
	};
	for (std::size_t i = 0; i + 1 < points.size(); ++i)
	{
		for (int k = 0; k < sides; ++k)
		{
			// counter-clockwise seen from outside
			vertices.push_back(vertex(i, k));
			vertices.push_back(vertex(i + 1, k));
			vertices.push_back(vertex(i + 1, k + 1));
			vertices.push_back(vertex(i, k));
			vertices.push_back(vertex(i + 1, k + 1));
			vertices.push_back(vertex(i, k + 1));
		}
	}
	return vertices;
}

} // namespace powerline

namespace powerline
{

namespace
{

double crossOf(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

} // namespace

std::optional<glm::dvec2> CrossingInPlan(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D)
{
	glm::dvec2 const start{A.x, A.z};
	glm::dvec2 const way{B.x - A.x, B.z - A.z};
	glm::dvec2 const other{C.x, C.z};
	glm::dvec2 const otherWay{D.x - C.x, D.z - C.z};
	auto const across{crossOf(way, otherWay)};
	if (std::abs(across) < 1e-9)
	{
		return std::nullopt;
	}
	auto const along{crossOf(other - start, otherWay) / across};
	auto const alongOther{crossOf(other - start, way) / across};
	if (along < 0.0 || along > 1.0 || alongOther < 0.0 || alongOther > 1.0)
	{
		return std::nullopt;
	}
	return glm::dvec2{along, alongOther};
}

bool CrossInPlan(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D)
{
	return CrossingInPlan(A, B, C, D).has_value();
}

bool IsLowVoltage(LineDefinition const &Line)
{
	return Line.wire.kind == ConductorKind::bundle;
}

bool CrossesInPlan(LineDefinition const &Line, glm::dvec3 const &From, glm::dvec3 const &To)
{
	for (std::size_t i = 1; i < Line.points.size(); ++i)
	{
		if (CrossInPlan(Line.points[i - 1].position, Line.points[i].position, From, To))
		{
			return true;
		}
	}
	return false;
}

} // namespace powerline
