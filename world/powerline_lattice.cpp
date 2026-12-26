/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_lattice.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace powerline
{

namespace
{

glm::ivec3 const galvanised{150, 155, 160};
glm::ivec3 const porcelain{120, 70, 45};
glm::ivec3 const footConcrete{168, 166, 160};

// the bars of a tower by its width at the foot: the legs, and what's between them (metres)
double constexpr legShare{0.028};
double constexpr thinnestLeg{0.10};
double constexpr thickestLeg{0.22};
double constexpr braceShare{0.5};
// the feet: blocks of concrete round the legs, a little over the ground and drawn a little into it (metres)
double constexpr footSide{0.7};
double constexpr footOver{0.25};
double constexpr footUnder{0.5};
// and deeper under a wide tower, by its width, so that none stands in the air on a slope: up to 1 in 5 across it
double constexpr footSlope{0.2};
// a string of insulators (metres): porcelain long rods LP 75/22/1250, a core of 75 mm with 22 sheds, 1250 mm between the ends of
// its two caps, as the lines of these voltages have them. The sheds are 150 mm wide: E.ON NUT-091021-019, table of the rods
// (https://www.eon.se/content/dam/eon-se/swe-documents/leverantorer/swe-tb-nut-091021-019-porcelain-longrod-insulators.pdf).
// The caps and the links between the rods are drawn by eye
double constexpr rodLength{1.25};
double constexpr rodCore{0.0375};
double constexpr rodShed{0.075};
int constexpr rodSheds{22};
double constexpr capLength{0.09};
double constexpr capRadius{0.055};
double constexpr linkRadius{0.018};
double constexpr leastLink{0.15};
// how much of a shed is its upper side, sloping out to the rim; the rest is the under side, back to the core
double constexpr shedSlope{0.7};
int constexpr rodSides{8};
int constexpr linkSides{4};
// farther than this from the camera a shed is a fraction of a pixel, and the rod is drawn plain
double constexpr shedsSeen{120.0};
double constexpr plainRadius{0.06};
int constexpr plainSides{6};
// the length of a bay of an arm or of a beam (metres)
double constexpr armBay{1.6};
// an arm is made for a phase this far out of the body (metres)
double constexpr leastArm{0.1};

std::array<double, 2> constexpr bothSides{-1.0, 1.0};

int baysOf(double const Length, double const Bay)
{
	return std::max(1, static_cast<int>(std::lround(Length / Bay)));
}

// the bars of the tower, of the two sizes it's made of
struct Bars
{
	t3d::Builder builder;
	double legWidth{0.1};
	double braceWidth{0.05};

	void leg(glm::dvec3 const &From, glm::dvec3 const &To) const
	{
		builder.Bar(From, To, legWidth, legWidth);
	}
	void brace(glm::dvec3 const &From, glm::dvec3 const &To) const
	{
		builder.Bar(From, To, braceWidth, braceWidth);
	}
	// the bars between two chords A and B running side by side: across, and slanting from one to the other, in Bays
	void lace(std::array<glm::dvec3, 2> const &A, std::array<glm::dvec3, 2> const &B, int const Bays) const
	{
		for (int i = 0; i < Bays; ++i)
		{
			auto const from{static_cast<double>(i) / Bays};
			auto const to{static_cast<double>(i + 1) / Bays};
			brace(glm::mix(A[0], A[1], from), glm::mix(B[0], B[1], to));
			// at the end the chords meet, or something else closes them
			if (i + 1 < Bays)
				brace(glm::mix(A[0], A[1], to), glm::mix(B[0], B[1], to));
		}
	}
};

// a square section of the body: how far its legs are from the axis at a height
struct Level
{
	double height{0.0};
	double half{0.0};
};

std::array<glm::dvec3, 4> cornersOf(Level const &At)
{
	return {glm::dvec3{-At.half, At.height, -At.half}, glm::dvec3{At.half, At.height, -At.half}, glm::dvec3{At.half, At.height, At.half}, glm::dvec3{-At.half, At.height, At.half}};
}

// a stretch of a square body from Low to High: its legs, crossed bars on its four sides, a frame at its top
void buildBody(Bars const &With, Level const &Low, Level const &High)
{
	auto const length{High.height - Low.height};
	if (length < 0.01)
		return;
	auto const low{cornersOf(Low)};
	auto const high{cornersOf(High)};
	auto const bays{baysOf(length, std::max(1.0, Low.half + High.half))};
	for (std::size_t side = 0; side < low.size(); ++side)
	{
		auto const next{(side + 1) % low.size()};
		With.leg(low[side], high[side]);
		With.brace(high[side], high[next]);
		for (int i = 0; i < bays; ++i)
		{
			auto const from{static_cast<double>(i) / bays};
			auto const to{static_cast<double>(i + 1) / bays};
			With.brace(glm::mix(low[side], high[side], from), glm::mix(low[next], high[next], to));
			With.brace(glm::mix(low[next], high[next], from), glm::mix(low[side], high[side], to));
		}
	}
}

void buildFeet(t3d::Model &Model, double const Half)
{
	t3d::Builder const builder{Model.Mesh("foundation", "pole", {}, footConcrete), 1.0};
	auto const half{0.5 * footSide};
	auto const under{std::max(footUnder, footSlope * (2.0 * Half + footSide))};
	for (auto const &corner : cornersOf({0.0, Half}))
	{
		auto const at = [&corner](double const X, double const Y, double const Z) { return corner + glm::dvec3{X, Y, Z}; };
		builder.Solid({at(-half, -under, -half), at(half, -under, -half), at(half, -under, half), at(-half, -under, half), at(-half, footOver, -half), at(half, footOver, -half),
		               at(half, footOver, half), at(-half, footOver, half)});
	}
}

// the arm of a mast to its Tip, from the body as it is at the arm (Low) and Depth over it (High)
void buildArm(Bars const &With, Level const &Low, Level const &High, glm::dvec3 const &Tip)
{
	auto const side{Tip.z < 0.0 ? -1.0 : 1.0};
	auto const bays{std::max(2, baysOf(std::abs(Tip.z) - Low.half, armBay))};
	std::array<std::array<glm::dvec3, 2>, 2> bottom;
	for (std::size_t face = 0; face < bothSides.size(); ++face)
	{
		bottom[face] = {glm::dvec3{bothSides[face] * Low.half, Low.height, side * Low.half}, Tip};
		std::array const top{glm::dvec3{bothSides[face] * High.half, High.height, side * High.half}, Tip};
		With.leg(bottom[face][0], Tip);
		With.leg(top[0], Tip);
		With.lace(top, bottom[face], bays);
	}
	With.lace(bottom[0], bottom[1], bays);
}

// the width of the body of a mast at a height
Level mastLevel(LatticePole const &Pole, double const Height, double const Top)
{
	if (Height <= Pole.hang)
		return {Height, 0.5 * std::lerp(Pole.base, Pole.waist, Height / Pole.hang)};
	return {Height, 0.5 * std::lerp(Pole.waist, Pole.top, (Height - Pole.hang) / (Top - Pole.hang))};
}

// the height of the body of a mast, that of the top of its highest arm
double mastTop(LatticePole const &Pole)
{
	return Pole.hang + std::ranges::max(Pole.phases, {}, &LatticePoint::up).up + Pole.armDepth;
}

// the phase of a mast hangs from an arm; otherwise it's at the body itself, whose section at its height is At
bool onArm(LatticePoint const &Phase, Level const &At)
{
	return std::abs(Phase.across) > At.half + leastArm;
}

void buildMast(Bars const &With, LatticePole const &Pole)
{
	auto const top{mastTop(Pole)};
	// the body in stretches, from arm to arm
	std::vector<double> heights{0.0, top};
	for (auto const &phase : Pole.phases)
	{
		heights.push_back(Pole.hang + phase.up);
		heights.push_back(Pole.hang + phase.up + Pole.armDepth);
	}
	std::ranges::sort(heights);
	for (std::size_t i = 1; i < heights.size(); ++i)
		buildBody(With, mastLevel(Pole, heights[i - 1], top), mastLevel(Pole, heights[i], top));
	for (auto const &phase : Pole.phases)
	{
		auto const height{Pole.hang + phase.up};
		if (auto const low{mastLevel(Pole, height, top)}; onArm(phase, low))
			buildArm(With, low, mastLevel(Pole, height + Pole.armDepth, top), {0.0, height, phase.across});
	}
	// the earth wires: on a peak over the body, or on two horns
	auto const crown{mastLevel(Pole, top, top)};
	for (auto const &wire : Pole.earth)
	{
		glm::dvec3 const tip{0.0, Pole.hang + wire.up, wire.across};
		for (auto const &corner : cornersOf(crown))
			With.leg(corner, tip);
	}
}

// a tower with a window under its beam: the body up to the waist, two legs apart from there to the beam, the beam with the
// phases hung in a level row, a peak at each end for the earth wires
void buildPortal(Bars const &With, LatticePole const &Pole)
{
	auto const &window{Pole.window};
	Level const waist{window.waist, 0.5 * Pole.waist};
	buildBody(With, {0.0, 0.5 * Pole.base}, waist);
	auto const beamHalf{0.5 * Pole.top};
	auto const reach{std::abs(std::ranges::max(Pole.phases, {}, [](LatticePoint const &Point) { return std::abs(Point.across); }).across)};
	auto const topReach{reach - Pole.armDepth};
	auto const beamTop{Pole.hang + Pole.armDepth};
	// how far from the axis along the line the two faces of the tower are, over the waist
	auto const face = [&waist, &window, &Pole, beamHalf](double const Height) { return std::lerp(waist.half, beamHalf, (Height - window.waist) / (Pole.hang - window.waist)); };
	// a point of a face, X one or the other
	auto const at = [&face](double const X, double const Height, double const Across) { return glm::dvec3{X * face(Height), Height, Across}; };
	for (auto const x : bothSides)
	{
		auto const crotch{at(x, window.crotch, 0.0)};
		for (auto const side : bothSides)
		{
			auto const foot{at(x, window.waist, side * waist.half)};
			auto const elbow{at(x, window.elbow, side * 0.5 * window.elbowWidth)};
			auto const outer{at(x, Pole.hang, side * 0.5 * window.headOuter)};
			auto const inner{at(x, Pole.hang, side * 0.5 * window.headInner)};
			With.leg(foot, elbow);
			With.leg(elbow, outer);
			With.leg(crotch, elbow);
			With.leg(elbow, inner);
			With.brace(foot, crotch);
			With.lace({foot, elbow}, {crotch, elbow}, 3);
			With.lace({elbow, outer}, {elbow, inner}, 3);
		}
		std::array const bottom{glm::dvec3{x * beamHalf, Pole.hang, -reach}, glm::dvec3{x * beamHalf, Pole.hang, reach}};
		std::array const top{glm::dvec3{x * beamHalf, beamTop, -topReach}, glm::dvec3{x * beamHalf, beamTop, topReach}};
		With.leg(bottom[0], bottom[1]);
		With.leg(top[0], top[1]);
		With.leg(bottom[0], top[0]);
		With.leg(bottom[1], top[1]);
		With.lace(bottom, top, baysOf(2.0 * reach, armBay));
	}
	// between the two faces: up the legs and the crotch, and along the beam
	for (auto const side : bothSides)
	{
		auto const between = [&With, &at, side](double const FromHeight, double const FromAcross, double const ToHeight, double const ToAcross) {
			With.lace({at(-1.0, FromHeight, side * FromAcross), at(-1.0, ToHeight, side * ToAcross)}, {at(1.0, FromHeight, side * FromAcross), at(1.0, ToHeight, side * ToAcross)}, 3);
		};
		between(window.waist, waist.half, window.elbow, 0.5 * window.elbowWidth);
		between(window.crotch, 0.0, window.elbow, 0.5 * window.elbowWidth);
		between(window.elbow, 0.5 * window.elbowWidth, Pole.hang, 0.5 * window.headOuter);
		With.brace({-beamHalf, Pole.hang, side * reach}, {beamHalf, Pole.hang, side * reach});
	}
	for (auto const &[height, half] : {std::pair{Pole.hang, reach}, std::pair{beamTop, topReach}})
		With.lace({glm::dvec3{-beamHalf, height, -half}, glm::dvec3{-beamHalf, height, half}}, {glm::dvec3{beamHalf, height, -half}, glm::dvec3{beamHalf, height, half}}, baysOf(2.0 * half, 2.0 * armBay));
	for (auto const &wire : Pole.earth)
	{
		glm::dvec3 const tip{0.0, Pole.hang + wire.up, wire.across};
		auto const side{wire.across < 0.0 ? -1.0 : 1.0};
		for (auto const x : bothSides)
		{
			With.leg({x * beamHalf, beamTop, side * topReach}, tip);
			With.leg({x * beamHalf, beamTop, side * (topReach - Pole.armDepth)}, tip);
		}
	}
}

// what the strings are made of: the sheds seen near by, the plain rods from afar, the steel between and at the ends of the rods
struct StringParts
{
	t3d::Builder sheds;
	t3d::Builder plain;
	t3d::Builder steel;
};

// a rod of insulators of the Length with its caps, From its end at the tower on along the Way
void buildRod(StringParts const &Parts, glm::dvec3 const &From, glm::dvec3 const &Way, double const Length)
{
	auto const cap{capLength * Length / rodLength};
	for (auto const at : {0.0, Length - cap})
		Parts.steel.Frustum({.base = From + Way * at, .axis = Way, .length = cap, .baseRadius = capRadius, .topRadius = capRadius, .segments = rodSides, .uRepeat = 1.0, .caps = true});
	auto const porcelainLength{Length - 2.0 * cap};
	Parts.plain.Frustum({.base = From + Way * cap, .axis = Way, .length = porcelainLength, .baseRadius = plainRadius, .topRadius = plainRadius, .segments = plainSides, .uRepeat = 1.0, .caps = false});
	auto const pitch{porcelainLength / rodSheds};
	for (int i = 0; i < rodSheds; ++i)
	{
		auto const start{From + Way * (cap + pitch * i)};
		Parts.sheds.Frustum({.base = start, .axis = Way, .length = shedSlope * pitch, .baseRadius = rodCore, .topRadius = rodShed, .segments = rodSides, .uRepeat = 1.0, .caps = false});
		Parts.sheds.Frustum({.base = start + Way * (shedSlope * pitch), .axis = Way, .length = (1.0 - shedSlope) * pitch, .baseRadius = rodShed, .topRadius = rodCore, .segments = rodSides, .uRepeat = 1.0, .caps = false});
	}
}

// a string of the Length: as many rods as go into it, one after another, with links of one length between them and at its ends
void buildString(StringParts const &Parts, glm::dvec3 const &From, glm::dvec3 const &Way, double const Length)
{
	Parts.steel.Frustum({.base = From, .axis = Way, .length = Length, .baseRadius = linkRadius, .topRadius = linkRadius, .segments = linkSides, .uRepeat = 1.0, .caps = true});
	auto const rods{std::max(1, static_cast<int>(Length / (rodLength + leastLink)))};
	// a string shorter than a rod with its links has a rod as much shorter
	auto const rod{std::min(rodLength, Length * rodLength / (rodLength + 2.0 * leastLink))};
	auto const link{(Length - rods * rod) / (rods + 1)};
	for (int i = 0; i < rods; ++i)
		buildRod(Parts, From + Way * (link + i * (rod + link)), Way, rod);
}

// the strings of a phase: one hanging, or one each way along the line, from Out of the axis of the tower
void buildStrings(StringParts const &Parts, LatticePole const &Pole, LatticePoint const &Phase, double const Out)
{
	glm::dvec3 const point{0.0, Pole.hang + Phase.up, Phase.across};
	if (false == Pole.tension)
	{
		buildString(Parts, point, {0.0, -1.0, 0.0}, Pole.insulator);
		return;
	}
	for (auto const way : bothSides)
		buildString(Parts, point + glm::dvec3{way * Out, 0.0, 0.0}, {way, 0.0, 0.0}, Pole.insulator);
}

// where the conductors of a phase are round its middle, across the line and up: one, two side by side, or three in a
// triangle standing on its point
std::vector<glm::dvec2> bundleOf(LatticePole const &Pole)
{
	auto const half{0.5 * Pole.spacing};
	if (Pole.bundle == 2)
		return {{-half, 0.0}, {half, 0.0}};
	if (Pole.bundle == 3)
		return {{-half, 0.0}, {half, 0.0}, {0.0, -half * std::sqrt(3.0)}};
	return {{0.0, 0.0}};
}

// the fixings of a phase, or an earth wire, by their indices, and where their middle is across the span and up
struct Group
{
	std::vector<std::size_t> members;
	glm::dvec2 middle{0.0};
};

// the phases (or the Earth wires) of a tower seen along the span: Across is the level unit vector square to it. Their
// middles are from the middle of them all, the members of each in their order across
std::vector<Group> groupsOf(std::span<LatticeFixing const> Fixings, bool const Earth, glm::dvec3 const &Across)
{
	std::vector<Group> groups;
	auto const seen = [&Fixings, &Across](std::size_t const Index) { return glm::dvec2{glm::dot(Fixings[Index].position, Across), Fixings[Index].position.y}; };
	for (std::size_t i = 0; i < Fixings.size(); ++i)
	{
		if (Fixings[i].earth != Earth)
			continue;
		groups.resize(std::max(groups.size(), static_cast<std::size_t>(Fixings[i].group) + 1));
		groups[static_cast<std::size_t>(Fixings[i].group)].members.push_back(i);
	}
	glm::dvec2 middle{0.0};
	for (auto &group : groups)
	{
		for (auto const index : group.members)
			group.middle += seen(index) / static_cast<double>(group.members.size());
		middle += group.middle / static_cast<double>(groups.size());
		std::ranges::sort(group.members, {}, [&seen](std::size_t const Index) { return seen(Index).x; });
	}
	for (auto &group : groups)
		group.middle -= middle;
	return groups;
}

// two orders whose offs (m2) are nearer to each other than this lie as near: phases one over the other go on to two side by side
// at one height either way
double constexpr sameOff{1e-6};

// the order of To which lies nearest to From, one for one; of those as near the first, in the order of the catalogue
std::vector<std::size_t> nearestOrder(std::vector<Group> const &From, std::vector<Group> const &To)
{
	std::vector<std::size_t> order(To.size());
	std::iota(order.begin(), order.end(), std::size_t{0});
	auto best{order};
	auto least{std::numeric_limits<double>::max()};
	do
	{
		auto off{0.0};
		for (std::size_t i = 0; i < From.size(); ++i)
		{
			auto const apart{To[order[i]].middle - From[i].middle};
			off += glm::dot(apart, apart);
		}
		if (off < least - sameOff)
		{
			least = off;
			best = order;
		}
	} while (std::ranges::next_permutation(order).found);
	return best;
}

} // namespace

std::vector<LatticeFixing> LatticeFixings(LatticePole const &Pole)
{
	std::vector<LatticeFixing> fixings;
	auto const bundle{bundleOf(Pole)};
	auto const drop{Pole.tension ? 0.0 : Pole.insulator};
	for (std::size_t i = 0; i < Pole.phases.size(); ++i)
	{
		auto const &phase{Pole.phases[i]};
		for (auto const &wire : bundle)
			fixings.emplace_back(glm::dvec3{0.0, Pole.hang + phase.up - drop + wire.y, phase.across + wire.x}, static_cast<int>(i), false);
	}
	for (std::size_t i = 0; i < Pole.earth.size(); ++i)
		fixings.emplace_back(glm::dvec3{0.0, Pole.hang + Pole.earth[i].up, Pole.earth[i].across}, static_cast<int>(i), true);
	return fixings;
}

double LatticeHeight(LatticePole const &Pole)
{
	return Pole.hang + std::ranges::max(Pole.earth, {}, &LatticePoint::up).up;
}

void BuildLattice(t3d::Model &Model, LatticePole const &Pole, std::string_view const Material)
{
	auto const leg{std::clamp(legShare * Pole.base, thinnestLeg, thickestLeg)};
	Bars const bars{t3d::Builder{Model.Mesh("pole", {}, Material, galvanised), 2.0}, leg, braceShare * leg};
	buildFeet(Model, 0.5 * Pole.base);
	auto const mast{Pole.shape == LatticeShape::mast};
	if (mast)
		buildMast(bars, Pole);
	else
		buildPortal(bars, Pole);
	auto &sheds{Model.Mesh("insulators", "pole", {}, porcelain)};
	sheds.maxDistance = shedsSeen;
	auto &plain{Model.Mesh("insulators_far", "pole", {}, porcelain)};
	plain.minDistance = shedsSeen;
	StringParts const strings{t3d::Builder{sheds, 1.0}, t3d::Builder{plain, 1.0}, t3d::Builder{Model.Mesh("fittings", "pole", {}, galvanised), 1.0}};
	for (auto const &phase : Pole.phases)
	{
		// a phase tied off at the body itself has its strings out of the faces of the body
		auto out{0.0};
		if (mast)
		{
			if (auto const body{mastLevel(Pole, Pole.hang + phase.up, mastTop(Pole))}; false == onArm(phase, body))
				out = body.half;
		}
		buildStrings(strings, Pole, phase, out);
	}
}

std::optional<std::vector<std::size_t>> MatchFixings(std::span<LatticeFixing const> const From, std::span<LatticeFixing const> const To)
{
	if (From.empty() || From.size() != To.size())
		return std::nullopt;
	glm::dvec3 way{0.0};
	for (std::size_t i = 0; i < From.size(); ++i)
		way += (To[i].position - From[i].position) / static_cast<double>(From.size());
	way.y = 0.0;
	if (glm::length(way) < 0.01)
		return std::nullopt;
	auto const across{glm::normalize(glm::dvec3{-way.z, 0.0, way.x})};
	std::vector<std::size_t> matched(From.size());
	for (auto const earth : {false, true})
	{
		auto const from{groupsOf(From, earth, across)};
		auto const to{groupsOf(To, earth, across)};
		if (from.size() != to.size())
			return std::nullopt;
		auto const order{nearestOrder(from, to)};
		for (std::size_t i = 0; i < from.size(); ++i)
		{
			auto const &next{to[order[i]].members};
			if (from[i].members.size() != next.size())
				return std::nullopt;
			for (std::size_t j = 0; j < next.size(); ++j)
				matched[from[i].members[j]] = next[j];
		}
	}
	return matched;
}

} // namespace powerline
