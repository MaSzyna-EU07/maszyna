/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: a line of the scenery, a conductor (or a bundle of them) hung from point to point, and how it's drawn.
// Scenery entry:
//   node <max> <min> <name> powerline
//     conductor <code> diameter <mm> mass <kg/km> cores <n> section <mm2> modulus <MPa> expansion <1/K> stress <MPa>
//       temperature <C> [load <factor>]
//     [colour <r> <g> <b>]
//     point <x> <y> <z> [pole <name>] [anchor]
//     point <x> <y> <z> [pole <name>] [anchor]...
//   endpowerline
// The conductor is given in full, as the editor took it from the catalogue (world/powerline_catalog.h), so a scenery
// draws its lines without the catalogue. The points are where the conductor is fixed, each optionally on a pole of the
// scenery; between two of them it hangs in the catenary of its stress at the temperature of the air when the span is made.
// An anchor point ends a tension section (the first and the last point always do): the conductor has one horizontal stress in
// all the spans of a section, that of its ruling span (powerline::RulingSpan()). A line without anchors is one section.
// Inside an origin block the points are moved by its offset alone: a rotate or a scale around the entry isn't applied (the
// log says so); the editor writes the points where they are.
// The release before the power lines doesn't know the entry: it shows up only in sceneries where the editor made a line.

#include "world/powerline_catalog.h"

#include <array>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class cParser;

namespace powerline
{

struct LinePoint
{
	glm::dvec3 position{0.0};
	std::string pole; // the pole it's fixed to, empty: none named
	bool anchor{false}; // the conductor is tied off here: a tension section ends
};

struct LineDefinition
{
	Conductor wire;
	glm::ivec3 colour{40, 40, 40}; // 0..255
	std::vector<LinePoint> points;
};

// reads the content of an entry, past its keyword up to and including endpowerline. The points are moved by Offset.
// false and Error set when the entry is broken: the rest of it is skipped up to endpowerline
bool ReadLine(cParser &Input, glm::dvec3 const &Offset, LineDefinition &Line, std::string &Error);

// the rules of ReadLine(), which the loader of the records shares (world/worldloadtracks.h): the keys of a conductor after its code,
// the conductor of its values by their keys in their order (the error, or empty), the colour of its three numbers, and what is wrong
// with a line read whole (the error, or empty)
inline constexpr std::array<std::string_view, 9> ConductorKeys{"diameter", "mass", "cores", "section", "modulus", "expansion", "stress", "temperature", "load"};
std::string SetConductor(Conductor &Wire, std::span<std::pair<std::string, double> const> Values);
void SetColour(LineDefinition &Line, glm::dvec3 const &Colour);
std::string LineProblem(LineDefinition const &Line);

// the content of an entry: the keyword, the conductor, the colour, the points (less Offset) and endpowerline
std::string LineText(LineDefinition const &Line, glm::dvec3 const &Offset);

// the line goes on to Next, its new end. Tied: the conductor is tied off at the end it had, where a new tension section starts;
// otherwise it only hangs there and its section goes on
void RunOn(LineDefinition &Line, LinePoint Next, bool Tied);
// the level lengths (m) of the spans of the last tension section of the line
std::vector<double> LastSection(LineDefinition const &Line);

struct TubeVertex
{
	glm::dvec3 position{0.0};
	glm::vec3 normal{0.f, 1.f, 0.f};
	glm::vec2 uv{0.f};
};

// the horizontal stress (Pa) of the conductor in each span of the line at Temperature (C): that of the ruling span of its
// tension section. 0 for a span of a section that has none long enough to hang
std::vector<double> SpanStresses(LineDefinition const &Line, double Temperature);

// the triangles of the conductor of a span from Start to End as a tube of its diameter with Sides sides along Samples points
// of its catenary at the horizontal Stress (Pa, SpanStresses()). Empty when the span is too short to hang or the conductor
// can't be solved
std::vector<TubeVertex> SpanTube(Conductor const &Wire, glm::dvec3 const &Start, glm::dvec3 const &End, double Stress, int Sides, int Samples);

// a span longer than 100 m (one of a high voltage line) is drawn with as many times more points as it's longer than that, up to
// 1000 m (a line may be written with its poles kilometres apart). Plain: the points of a span up to 100 m
int SpanSamples(double Length, int Plain);
// m, and from as much farther from its middle, where the distance to it is counted from, as its ends are than those of 100 m
double SpanReach(double Length);

// where the segments A-B and C-D cross in plan (x and z), their ends included: how far along each, 0 to 1; running alongside isn't
// crossing
std::optional<glm::dvec2> CrossingInPlan(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D);
// whether the segments A-B and C-D cross in plan (x and z), their ends included; running alongside isn't crossing
bool CrossInPlan(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D);

// a line of the low voltage (nN): of an insulated bundle (AsXSn); the bare conductors (AFL) are of the lines of 15 kV and over
bool IsLowVoltage(LineDefinition const &Line);

// whether a span of the line crosses the segment From-To in plan
bool CrossesInPlan(LineDefinition const &Line, glm::dvec3 const &From, glm::dvec3 const &To);

} // namespace powerline
