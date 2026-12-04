/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_model.h"

#include "world/powerline_profile.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <format>
#include <numbers>

namespace powerline
{

namespace
{

glm::ivec3 const concrete{168, 166, 160};
glm::ivec3 const steel{150, 155, 160};
glm::ivec3 const porcelain{120, 70, 45};
glm::ivec3 const housing{118, 122, 126};
glm::ivec3 const bowlUnlit{205, 205, 200};

// the part of the pole in the ground which is drawn too, so it doesn't float over a ground lower than where it stands
double constexpr buriedShown{0.5};
// sides of a round pole and of a tube of an arm
int constexpr poleSides{16};
int constexpr tubeSides{8};
// the straight pieces a bend of an arm is drawn with
int constexpr bendPieces{4};
// an arm of a pole of a line goes on its side this far below its top (a lighting pole takes it on its top)
double constexpr armBelowTop{0.6};
// the share of the side of a ZN pole, along the line, each of its two branches takes where it's open between them
double constexpr branchShare{0.3};
// the cone of a luminaire whose sheet gives none, the whole of it (degrees)
double constexpr defaultFalloff{120.0};
// how far the light reaches, for the renderers which want it (metres)
double constexpr lightReach{50.0};
// a little below the bowl, so the light isn't inside the luminaire
double constexpr belowBowl{0.01};

double radians(double const Degrees)
{
	return Degrees * std::numbers::pi / 180.0;
}

std::optional<PoleProfile> profileOf(Catalog const &Catalogue, PoleSpec const &Spec)
{
	switch (Spec.family)
	{
	case PoleFamily::spun:
		if (auto const *pole{Catalogue.FindSpun(Spec.code)}; pole != nullptr)
		{
			return PoleProfile::Of(*pole);
		}
		break;
	case PoleFamily::zn:
		if (auto const *pole{Catalogue.FindZn(Spec.code)}; pole != nullptr)
		{
			return PoleProfile::Of(*pole);
		}
		break;
	case PoleFamily::lighting:
		if (auto const *pole{Catalogue.FindLighting(Spec.code)}; pole != nullptr)
		{
			return PoleProfile::Of(*pole);
		}
		break;
	}
	return std::nullopt;
}

// a block of the pole between two heights (y from the ground), the section of each end given
void rectangleBlock(t3d::Builder const &Builder, double const Bottom, double const Top, Section const &Low, Section const &High, double const From, double const To)
{
	// From/To: the share of the side along the line (x) the block takes, from -1/2 to 1/2 of it
	auto const corner = [](double const Y, Section const &At, double const X, double const Z) { return glm::dvec3{X * At.along, Y, Z * At.across}; };
	Builder.Solid({corner(Bottom, Low, From, -0.5), corner(Bottom, Low, To, -0.5), corner(Bottom, Low, To, 0.5), corner(Bottom, Low, From, 0.5), corner(Top, High, From, -0.5),
	               corner(Top, High, To, -0.5), corner(Top, High, To, 0.5), corner(Top, High, From, 0.5)});
}

// the shaft of the pole, piece by piece between the heights its shape changes at
void buildShaft(t3d::Model &Model, PoleProfile const &Profile, double const Depth, std::string const &Material)
{
	t3d::Builder const builder{Model.Mesh("pole", {}, Material, concrete), 2.0};
	auto const lowest{Depth - std::min(Depth, buriedShown)};
	auto breaks{Profile.Breaks()};
	std::erase_if(breaks, [lowest](double const Height) { return Height < lowest; });
	breaks.insert(breaks.begin(), lowest);
	for (std::size_t i = 0; i + 1 < breaks.size(); ++i)
	{
		auto const from{breaks[i]};
		auto const to{breaks[i + 1]};
		if (to - from < 1e-4)
		{
			continue;
		}
		// the sections just inside the piece: a step or an opening starts right at its end
		auto const low{Profile.At(from + 1e-6)};
		auto const high{Profile.At(to - 1e-6)};
		auto const bottom{from - Depth};
		auto const top{to - Depth};
		if (low.shape == SectionShape::round)
		{
			builder.Frustum({.base = {0.0, bottom, 0.0},
			                 .axis = {0.0, 1.0, 0.0},
			                 .length = top - bottom,
			                 .baseRadius = 0.5 * low.across,
			                 .topRadius = 0.5 * high.across,
			                 .segments = poleSides,
			                 .uRepeat = 1.0,
			                 .caps = (i == 0 || i + 2 == breaks.size())});
			continue;
		}
		if (Profile.At(0.5 * (from + to)).open)
		{
			// the two branches, at the sides of the pole along the line
			rectangleBlock(builder, bottom, top, low, high, -0.5, -0.5 + branchShare);
			rectangleBlock(builder, bottom, top, low, high, 0.5 - branchShare, 0.5);
			continue;
		}
		rectangleBlock(builder, bottom, top, low, high, -0.5, 0.5);
	}
}

// the half width of the pole square to the line at a height above the ground
double halfAcross(PoleProfile const &Profile, double const Depth, double const Height)
{
	return 0.5 * Profile.At(Height + Depth).across;
}

bool buildClamp(t3d::Model &Model, Catalog const &Catalogue, std::string const &Code, PoleProfile const &Profile, double const Depth, BuiltPole &Pole)
{
	auto const *clamp{Catalogue.FindClamp(Code)};
	if (clamp == nullptr)
	{
		Pole.error = std::format("the clamp {} isn't in the catalogue", Code);
		return false;
	}
	auto const y{Pole.height - clamp->drop};
	auto const face{halfAcross(Profile, Depth, y)};
	t3d::Builder const builder{Model.Mesh("fittings", "pole", {}, steel), 1.0};
	auto const halfWidth{0.5 * clamp->width};
	auto const out{face + clamp->offset};
	builder.Solid({glm::dvec3{-halfWidth, y - clamp->height, face}, glm::dvec3{halfWidth, y - clamp->height, face}, glm::dvec3{halfWidth, y - clamp->height, out},
	               glm::dvec3{-halfWidth, y - clamp->height, out}, glm::dvec3{-halfWidth, y, face}, glm::dvec3{halfWidth, y, face}, glm::dvec3{halfWidth, y, out}, glm::dvec3{-halfWidth, y, out}});
	Pole.attachments.emplace_back(0.0, y - clamp->height, out);
	return true;
}

bool buildCrossarm(t3d::Model &Model, Catalog const &Catalogue, std::string const &Code, BuiltPole &Pole)
{
	auto const *arm{Catalogue.FindCrossarm(Code)};
	if (arm == nullptr)
	{
		Pole.error = std::format("the crossarm {} isn't in the catalogue", Code);
		return false;
	}
	auto const y{Pole.height - arm->drop};
	t3d::Builder const beam{Model.Mesh("fittings", "pole", {}, steel), 1.0};
	beam.Bar({0.0, y, -0.5 * arm->length}, {0.0, y, 0.5 * arm->length}, arm->section, arm->section);
	t3d::Builder const insulators{Model.Mesh("insulators", "pole", {}, porcelain), 1.0};
	auto const seat{y + arm->section};
	for (auto const position : arm->positions)
	{
		insulators.Frustum({.base = {0.0, seat, position},
		                    .axis = {0.0, 1.0, 0.0},
		                    .length = arm->insulatorHeight,
		                    .baseRadius = 0.5 * arm->insulatorDiameter,
		                    .topRadius = 0.3 * arm->insulatorDiameter,
		                    .segments = tubeSides,
		                    .uRepeat = 1.0,
		                    .caps = true});
		Pole.attachments.emplace_back(0.0, seat + arm->insulatorHeight, position);
	}
	return true;
}

// the axis of an arm, from its foot: up the head, round the bend, then out at its tilt to its reach
std::vector<glm::dvec3> armAxis(Arm const &Arm, glm::dvec3 const &Foot, glm::dvec3 const &Out)
{
	std::vector<glm::dvec3> points{Foot, Foot + glm::dvec3{0.0, Arm.vertical, 0.0}};
	auto const tilt{radians(Arm.tilt)};
	auto const turn{0.5 * std::numbers::pi - tilt};
	auto const piece{Arm.bend * turn / bendPieces};
	for (int i = 1; i <= bendPieces; ++i)
	{
		// the way of the piece, halfway through its turn
		auto const angle{0.5 * std::numbers::pi - turn * (i - 0.5) / bendPieces};
		points.push_back(points.back() + (Out * std::cos(angle) + glm::dvec3{0.0, std::sin(angle), 0.0}) * piece);
	}
	auto const reached{glm::dot(points.back() - Foot, Out)};
	if (auto const rest{Arm.reach - reached}; rest > 0.0)
	{
		points.push_back(points.back() + (Out * std::cos(tilt) + glm::dvec3{0.0, std::sin(tilt), 0.0}) * (rest / std::cos(tilt)));
	}
	return points;
}

// the corners of a box of the luminaire hanging from the end of the arm: its axis Along, its side Side, its height down
std::array<glm::dvec3, 8> luminaireBox(glm::dvec3 const &End, glm::dvec3 const &Along, glm::dvec3 const &Side, glm::dvec3 const &Up, Luminaire const &Lamp)
{
	auto const half{Side * (0.5 * Lamp.width)};
	auto const length{Along * Lamp.length};
	auto const height{Up * Lamp.height};
	return {End - height - half, End - height - half + length, End - height + half + length, End - height + half, End - half, End - half + length, End + half + length, End + half};
}

bool buildLamp(t3d::Model &Model, Catalog const &Catalogue, LampSpec const &Spec, std::size_t const Index, glm::dvec3 const &Foot, BuiltPole &Pole)
{
	auto const *arm{Catalogue.FindArm(Spec.arm)};
	auto const *lamp{Catalogue.FindLuminaire(Spec.luminaire)};
	if (arm == nullptr || lamp == nullptr)
	{
		Pole.error = std::format("the arm {} or the luminaire {} isn't in the catalogue", Spec.arm, Spec.luminaire);
		return false;
	}
	auto const heading{radians(Spec.heading)};
	glm::dvec3 const out{std::sin(heading), 0.0, std::cos(heading)};
	auto const axis{armAxis(*arm, Foot, out)};
	t3d::Builder const tube{Model.Mesh("arms", "pole", {}, steel), 1.0};
	for (std::size_t i = 0; i + 1 < axis.size(); ++i)
	{
		tube.Frustum({.base = axis[i],
		              .axis = glm::normalize(axis[i + 1] - axis[i]),
		              .length = glm::distance(axis[i], axis[i + 1]),
		              .baseRadius = 0.5 * arm->tube,
		              .topRadius = 0.5 * arm->tube,
		              .segments = tubeSides,
		              .uRepeat = 1.0,
		              .caps = (i + 2 == axis.size())});
	}
	// the luminaire sits on the end of the arm at its own tilt, or the arm's where its sheet gives none
	auto const pitch{radians(lamp->tilt > 0.0 ? lamp->tilt : arm->tilt)};
	glm::dvec3 const along{out * std::cos(pitch) + glm::dvec3{0.0, std::sin(pitch), 0.0}};
	glm::dvec3 const side{glm::normalize(glm::cross(glm::dvec3{0.0, 1.0, 0.0}, out))};
	auto const up{glm::cross(along, side)};
	auto const &end{axis.back()};
	t3d::Builder const body{Model.Mesh("luminaires", "pole", {}, housing), 1.0};
	body.Solid(luminaireBox(end, along, side, up, *lamp));
	// the bowl under the housing: lit with the light, grey without it
	auto const centre{end + along * (0.5 * lamp->length) - up * lamp->height};
	auto const halfLength{along * (0.4 * lamp->length)};
	auto const halfWidth{side * (0.4 * lamp->width)};
	auto const bowl = [&centre, &halfLength, &halfWidth, &up](t3d::MeshPart &Part)
	{
		t3d::Builder const face{Part, 1.0};
		face.Quad(centre - halfLength - halfWidth, centre + halfLength - halfWidth, centre + halfLength + halfWidth, centre - halfLength + halfWidth, -up);
	};
	auto const colour{ColourOf(lamp->cct)};
	auto &lit{Model.Mesh(t3d::LightOnName, "luminaires", {}, glm::ivec3{glm::round(colour)})};
	lit.selfIllum = t3d::SelfIllumAlways;
	bowl(lit);
	bowl(Model.Mesh(t3d::LightOffName, "luminaires", {}, bowlUnlit));
	auto const cone{ConeOf(*lamp)};
	auto const reference{Catalogue.Light().has_value() ? Catalogue.Light()->referenceIntensity : 0.0};
	Model.Light({.name = std::format("lamp{}.star", Index + 1),
	             .parent = std::string{t3d::LightOnName},
	             .position = centre - up * belowBowl,
	             .direction = -up,
	             .colour = colour,
	             .falloffAngle = cone.falloff,
	             .hotspotAngle = cone.hotspot,
	             .hotspotPower = HotspotPowerOf(*lamp, reference),
	             .farDecayRadius = lightReach,
	             .maxDistance = -1.0,
	             .minDistance = 0.0});
	return true;
}

std::string fileWord(std::string_view Text)
{
	std::string word;
	for (auto const letter : Text)
	{
		auto const plain{std::isalnum(static_cast<unsigned char>(letter)) != 0 || letter == '-' || letter == '.'};
		word += plain ? letter : '_';
	}
	return word;
}

} // namespace

BuiltPole BuildPole(Catalog const &Catalogue, PoleSpec const &Spec)
{
	BuiltPole pole;
	auto const profile{profileOf(Catalogue, Spec)};
	if (false == profile.has_value())
	{
		pole.error = std::format("the pole {} isn't in the catalogue", Spec.code);
		return pole;
	}
	auto const depth{Spec.depth.has_value() ? Spec.depth : Catalogue.EmbedmentDepth(Spec.family)};
	if (false == depth.has_value() || *depth <= 0.0 || *depth >= profile->Length())
	{
		pole.error = std::format("how deep the pole {} is set isn't known", Spec.code);
		return pole;
	}
	pole.height = HeightAboveGround(*profile, *depth);
	buildShaft(pole.model, *profile, *depth, Spec.material);
	auto fitted{true};
	if (Spec.fitting == Fitting::clamp)
	{
		fitted = buildClamp(pole.model, Catalogue, Spec.fittingCode, *profile, *depth, pole);
	}
	else if (Spec.fitting == Fitting::crossarm)
	{
		fitted = buildCrossarm(pole.model, Catalogue, Spec.fittingCode, pole);
	}
	if (false == fitted)
	{
		pole.model = t3d::Model{};
		return pole;
	}
	for (std::size_t i = 0; i < Spec.lamps.size(); ++i)
	{
		// a lighting pole takes the arm on its head, a pole of a line on its side, below the conductors
		auto const heading{radians(Spec.lamps[i].heading)};
		auto const y{Spec.family == PoleFamily::lighting ? pole.height : pole.height - armBelowTop};
		auto const face{Spec.family == PoleFamily::lighting ? 0.0 : halfAcross(*profile, *depth, y)};
		glm::dvec3 const foot{std::sin(heading) * face, y, std::cos(heading) * face};
		if (false == buildLamp(pole.model, Catalogue, Spec.lamps[i], i, foot, pole))
		{
			pole.model = t3d::Model{};
			return pole;
		}
	}
	return pole;
}

std::string ModelName(PoleSpec const &Spec, double const Depth)
{
	std::string name{fileWord(Spec.code)};
	name += std::format("_d{}", static_cast<int>(std::lround(Depth * 100.0)));
	if (Spec.fitting != Fitting::none)
	{
		name += "_" + fileWord(Spec.fittingCode);
	}
	for (auto const &lamp : Spec.lamps)
	{
		name += std::format("_{}-{}-{}", fileWord(lamp.arm), fileWord(lamp.luminaire), static_cast<int>(std::lround(lamp.heading)));
	}
	if (false == Spec.material.empty())
	{
		name += "_" + fileWord(Spec.material);
	}
	return name + ".t3d";
}

glm::dvec3 ColourOf(double const Kelvin)
{
	// the fit of the colours of the black body by Tanner Helland, good between 1000 and 40000 K
	auto const t{std::clamp(Kelvin, 1000.0, 40000.0) / 100.0};
	double red{255.0};
	double green{0.0};
	double blue{255.0};
	if (t > 66.0)
	{
		red = 329.698727446 * std::pow(t - 60.0, -0.1332047592);
		green = 288.1221695283 * std::pow(t - 60.0, -0.0755148492);
	}
	else
	{
		green = 99.4708025861 * std::log(t) - 161.1195681661;
		blue = (t <= 19.0 ? 0.0 : 138.5177312231 * std::log(t - 10.0) - 305.0447927307);
	}
	return glm::clamp(glm::dvec3{red, green, blue}, glm::dvec3{0.0}, glm::dvec3{255.0});
}

Cone ConeOf(Luminaire const &Lamp)
{
	auto const falloff{Lamp.beamWide.value_or(defaultFalloff)};
	return {falloff, Lamp.beamNarrow.value_or(0.5 * falloff)};
}

double HotspotPowerOf(Luminaire const &Lamp, double const ReferenceIntensity)
{
	if (ReferenceIntensity <= 0.0)
	{
		return 100.0;
	}
	// the flux spread evenly over the cone: its solid angle 2 pi (1 - cos of its half)
	auto const solidAngle{2.0 * std::numbers::pi * (1.0 - std::cos(radians(0.5 * ConeOf(Lamp).falloff)))};
	return 100.0 * Lamp.flux / solidAngle / ReferenceIntensity;
}

} // namespace powerline
