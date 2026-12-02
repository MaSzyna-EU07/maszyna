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
#include "world/powerline_span.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <numbers>
#include <set>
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

// what is read of an entry, a token at a time, with one token kept back for the next keyword
struct EntryReader
{
	cParser &input;
	std::string pending;

	std::string next(bool const ToLower = true)
	{
		if (false == pending.empty())
		{
			return std::exchange(pending, std::string{});
		}
		return input.getToken<std::string>(ToLower);
	}
	bool number(double &Value)
	{
		auto const text{next()};
		if (text.empty())
		{
			return false;
		}
		char *end{nullptr};
		Value = std::strtod(text.c_str(), &end);
		return end != text.c_str() && *end == '\0' && std::isfinite(Value);
	}
	// skips the rest of the entry, up to and including its closing keyword
	void skip()
	{
		auto token{next()};
		while (false == token.empty() && token != endKeyword)
		{
			token = next();
		}
	}
};

bool readConductor(EntryReader &Reader, Conductor &Wire, std::string &Error)
{
	Wire.info.code = Reader.next(false);
	static std::set<std::string, std::less<>> const keys{"diameter", "mass", "cores", "area", "modulus", "expansion", "stress", "temperature", "load"};
	std::set<std::string, std::less<>> given;
	auto token{Reader.next()};
	while (keys.contains(token))
	{
		double value{0.0};
		if (false == Reader.number(value))
		{
			Error = std::format("the value of \"{}\" of conductor {} isn't a number", token, Wire.info.code);
			return false;
		}
		given.insert(token);
		if (token == "diameter")
		{
			Wire.diameter = value * millimetre;
		}
		else if (token == "mass")
		{
			Wire.massPerMetre = value * perKilometre;
		}
		else if (token == "cores")
		{
			Wire.cores = static_cast<int>(std::lround(value));
		}
		else if (token == "area")
		{
			Wire.area = value * squareMillimetre;
		}
		else if (token == "modulus")
		{
			Wire.modulus = value * megapascal;
		}
		else if (token == "expansion")
		{
			Wire.expansion = value;
		}
		else if (token == "stress")
		{
			Wire.stress = value * megapascal;
		}
		else if (token == "temperature")
		{
			Wire.temperature = value;
		}
		else
		{
			Wire.referenceLoad = value;
		}
		token = Reader.next();
	}
	Reader.pending = token;
	auto const complete{std::ranges::all_of(keys, [&given](std::string const &Key) { return Key == "load" || given.contains(Key); })};
	if (false == complete || Wire.diameter <= 0.0 || Wire.massPerMetre <= 0.0 || Wire.cores <= 0 || Wire.area <= 0.0 || Wire.modulus <= 0.0 || Wire.stress <= 0.0 || Wire.referenceLoad < 1.0)
	{
		Error = std::format("conductor {} is incomplete: diameter, mass, cores, area, modulus, expansion, stress and temperature, all above 0", Wire.info.code);
		return false;
	}
	return true;
}

bool readPoint(EntryReader &Reader, glm::dvec3 const &Offset, LineDefinition &Line, std::string &Error)
{
	LinePoint point;
	if (false == Reader.number(point.position.x) || false == Reader.number(point.position.y) || false == Reader.number(point.position.z))
	{
		Error = std::format("point {} isn't three numbers", Line.points.size() + 1);
		return false;
	}
	point.position += Offset;
	if (auto const token{Reader.next()}; token == "pole")
	{
		point.pole = Reader.next(false);
	}
	else
	{
		Reader.pending = token;
	}
	Line.points.push_back(std::move(point));
	return true;
}

bool readColour(EntryReader &Reader, LineDefinition &Line, std::string &Error)
{
	glm::dvec3 colour{0.0};
	if (false == Reader.number(colour.r) || false == Reader.number(colour.g) || false == Reader.number(colour.b))
	{
		Error = "colour isn't three numbers";
		return false;
	}
	Line.colour = glm::clamp(glm::ivec3{glm::round(colour)}, glm::ivec3{0}, glm::ivec3{255});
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
	EntryReader reader{Input, {}};
	auto token{reader.next()};
	while (false == token.empty() && token != endKeyword)
	{
		if (false == readPart(reader, token, Offset, Line, Error))
		{
			reader.skip();
			return false;
		}
		token = reader.next();
	}
	if (Line.wire.info.code.empty())
	{
		Error = "the conductor is missing";
		return false;
	}
	if (Line.points.size() < 2)
	{
		Error = "a line takes two points or more";
		return false;
	}
	return true;
}

std::string LineText(LineDefinition const &Line, glm::dvec3 const &Offset)
{
	auto const &wire{Line.wire};
	std::string text{std::format("powerline conductor {} diameter {} mass {} cores {} area {} modulus {} expansion {} stress {} temperature {}", wire.info.code, wire.diameter / millimetre,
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
		text += "\n";
	}
	text += endKeyword;
	return text;
}

std::vector<TubeVertex> SpanTube(Conductor const &Wire, glm::dvec3 const &Start, glm::dvec3 const &End, double const Temperature, int const Sides, int const Samples)
{
	glm::dvec2 const level{End.x - Start.x, End.z - Start.z};
	auto const length{glm::length(level)};
	if (length < shortestSpan || Wire.diameter <= 0.0)
	{
		return {};
	}
	auto const stress{StressAt(Wire, length, Temperature)};
	auto const parameter{CatenaryParameter(Wire, stress)};
	if (false == std::isfinite(parameter) || parameter <= 0.0)
	{
		return {};
	}
	auto const curve{SpanCurve(length, End.y - Start.y, parameter, std::max(2, Samples))};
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
