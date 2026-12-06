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

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <stdexcept>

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
// the plate at the foot of a steel pole on a flange: no maker gives it, so it's drawn round the anchor bolts of its foundation,
// this far past them each way, and this thick (metres)
double constexpr plateMargin{0.05};
double constexpr plateThickness{0.02};
// how far the top of the foundation of a flange pole stands over the ground, as such foundations do: not in its plane, where
// the two would flicker against each other (metres)
double constexpr foundationProud{0.02};
// sides of a round pole and of a tube of an arm
int constexpr poleSides{16};
int constexpr tubeSides{8};
// the straight pieces a bend of an arm is drawn with
int constexpr bendPieces{4};
// an arm of a pole of a line goes on its side this far below its top (a lighting pole takes it on its top), or lower to
// keep clear of the conductors
double constexpr armBelowTop{0.6};
// the clearances of the catalogue the fittings keep: an arm with its luminaire below the lowest conductor, and the lowest
// fixing of a conductor or an arm over the ground
std::string_view constexpr armClearance{"arm_conductors"};
std::string_view constexpr groundClearance{"fittings_ground"};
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

// Vector turned by Angle (radians) round the unit Axis, the right-hand way
glm::dvec3 turned(glm::dvec3 const &Vector, glm::dvec3 const &Axis, double const Angle)
{
	return Vector * std::cos(Angle) + glm::cross(Axis, Vector) * std::sin(Angle) + Axis * glm::dot(Axis, Vector) * (1.0 - std::cos(Angle));
}

// how far from the axis of the pole its face is, going out the way of Heading (radians) at a section
double faceDistance(Section const &At, double const Heading)
{
	if (At.shape == SectionShape::round)
	{
		return 0.5 * At.across;
	}
	// a rectangle: whichever of its sides the way meets first
	auto const alongWay{std::abs(std::sin(Heading))};
	auto const acrossWay{std::abs(std::cos(Heading))};
	auto const alongLimit{alongWay > 1e-9 ? 0.5 * At.along / alongWay : std::numeric_limits<double>::infinity()};
	auto const acrossLimit{acrossWay > 1e-9 ? 0.5 * At.across / acrossWay : std::numeric_limits<double>::infinity()};
	return std::min(alongLimit, acrossLimit);
}

// the round of an angle to the whole degree
double wholeDegrees(double const Degrees)
{
	return std::round(Degrees);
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
	case PoleFamily::steel:
		if (auto const *pole{Catalogue.FindSteel(Spec.code)}; pole != nullptr)
		{
			return PoleProfile::Of(*pole);
		}
		break;
	}
	return std::nullopt;
}

// the steel pole of the spec standing on a flange; null for any other
SteelPole const *flangePole(Catalog const &Catalogue, PoleSpec const &Spec)
{
	if (Spec.family != PoleFamily::steel)
	{
		return nullptr;
	}
	auto const *pole{Catalogue.FindSteel(Spec.code)};
	return pole != nullptr && pole->mount == SteelMount::flange ? pole : nullptr;
}

// how deep the pole is set when the spec doesn't say: the maker's own depth of a steel pole (0 on a flange: it stands on its
// foundation), the embedment of its family for the others
std::optional<double> defaultDepth(Catalog const &Catalogue, PoleSpec const &Spec)
{
	if (Spec.family == PoleFamily::steel)
	{
		auto const *pole{Catalogue.FindSteel(Spec.code)};
		return pole != nullptr ? std::optional{pole->depth} : std::nullopt;
	}
	return Catalogue.EmbedmentDepth(Spec.family);
}

// a square block Side wide round the axis of the pole, from Bottom up to Top (y from the ground)
void squareBlock(t3d::Builder const &Builder, double const Side, double const Bottom, double const Top)
{
	auto const half{0.5 * Side};
	Builder.Solid({glm::dvec3{-half, Bottom, -half}, glm::dvec3{half, Bottom, -half}, glm::dvec3{half, Bottom, half}, glm::dvec3{-half, Bottom, half}, glm::dvec3{-half, Top, -half},
	               glm::dvec3{half, Top, -half}, glm::dvec3{half, Top, half}, glm::dvec3{-half, Top, half}});
}

// the foot of a steel pole on a flange: the square top of its foundation a little over the ground, drawn down into it as far
// as the butt of a pole set in the ground is, and the plate on it round the bolts. The shaft still starts at the ground, inside
// the foundation, so the pole stands as high as its maker says
void buildFlange(t3d::Model &Model, SteelPole const &Pole)
{
	t3d::Builder const foundation{Model.Mesh("foundation", "pole", {}, concrete), 1.0};
	squareBlock(foundation, Pole.plinth, -buriedShown, foundationProud);
	t3d::Builder const plate{Model.Mesh("fittings", "pole", {}, steel), 1.0};
	squareBlock(plate, Pole.bolts + 2.0 * plateMargin, foundationProud, foundationProud + plateThickness);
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
	t3d::Builder const builder{Model.Mesh("pole", {}, Material, Profile.Family() == PoleFamily::steel ? steel : concrete), 2.0};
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

// the tilt the luminaire is set at on its arm: the asked one, in the range of its sheet, or the lowest of the range;
// nullopt when the asked one isn't in it
std::optional<double> lampTilt(Luminaire const &Lamp, LampSpec const &Spec)
{
	auto const tilt{Spec.tilt.value_or(Lamp.tiltFrom)};
	if (tilt < Lamp.tiltFrom || tilt > Lamp.tiltTo)
	{
		return std::nullopt;
	}
	return tilt;
}

// what's wrong with how the lamp is asked to sit on its arm; empty: nothing
std::string lampFault(Arm const &Arm, Luminaire const &Lamp, LampSpec const &Spec)
{
	auto const tilt{lampTilt(Lamp, Spec)};
	if (false == tilt.has_value())
	{
		return std::format("the luminaire {} is set at {} to {} degrees on its arm, not {}", Lamp.info.code, Lamp.tiltFrom, Lamp.tiltTo, Spec.tilt.value_or(0.0));
	}
	if (Arm.tilt + *tilt > SteepestLamp)
	{
		return std::format("the luminaire {} on the arm {} is tilted {} degrees, more than {}", Lamp.info.code, Arm.info.code, Arm.tilt + *tilt, SteepestLamp);
	}
	if (std::abs(Spec.roll) > MountingSlack || std::abs(Spec.turn) > MountingSlack)
	{
		return std::format("the luminaire {} is rolled {} and turned {} degrees, more than the {} of its mounting", Lamp.info.code, Spec.roll, Spec.turn, MountingSlack);
	}
	return {};
}

// the arm and the luminaire of a lamp, as found in the catalogue
struct LampParts
{
	Arm const *arm{nullptr};
	Luminaire const *luminaire{nullptr};
};

// the lamp on the arm from its foot; Index numbers its bowls and its light
void buildLamp(t3d::Model &Model, LampParts const &Parts, LampSpec const &Spec, std::size_t const Index, glm::dvec3 const &Foot, double const ReferenceIntensity)
{
	auto const &arm{*Parts.arm};
	auto const &lamp{*Parts.luminaire};
	auto const heading{radians(Spec.heading)};
	glm::dvec3 const out{std::sin(heading), 0.0, std::cos(heading)};
	auto const axis{armAxis(arm, Foot, out)};
	t3d::Builder const tube{Model.Mesh("arms", "pole", {}, steel), 1.0};
	for (std::size_t i = 0; i + 1 < axis.size(); ++i)
	{
		tube.Frustum({.base = axis[i],
		              .axis = glm::normalize(axis[i + 1] - axis[i]),
		              .length = glm::distance(axis[i], axis[i + 1]),
		              .baseRadius = 0.5 * arm.tube,
		              .topRadius = 0.5 * arm.tube,
		              .segments = tubeSides,
		              .uRepeat = 1.0,
		              .caps = (i + 2 == axis.size())});
	}
	// the luminaire on the end of the arm, tilted up by the arm and by itself, then as it's mounted: turned aside round
	// the upright and rolled about its own axis
	glm::dvec3 const upright{0.0, 1.0, 0.0};
	auto const pitch{radians(arm.tilt + lampTilt(lamp, Spec).value_or(lamp.tiltFrom))};
	auto along{out * std::cos(pitch) + upright * std::sin(pitch)};
	auto side{glm::normalize(glm::cross(upright, out))};
	along = turned(along, upright, radians(Spec.turn));
	side = turned(side, upright, radians(Spec.turn));
	side = turned(side, along, radians(Spec.roll));
	auto const up{glm::cross(along, side)};
	auto const &end{axis.back()};
	t3d::Builder const body{Model.Mesh("luminaires", "pole", {}, housing), 1.0};
	body.Solid(luminaireBox(end, along, side, up, lamp));
	// the bowl under the housing: lit with the light, grey without it. The meshes the lights switch hold the bowls of all
	// the lamps, each of its own colour
	auto const centre{end + along * (0.5 * lamp.length) - up * lamp.height};
	auto const halfLength{along * (0.4 * lamp.length)};
	auto const halfWidth{side * (0.4 * lamp.width)};
	auto const bowl = [&centre, &halfLength, &halfWidth, &up](t3d::MeshPart &Part)
	{
		t3d::Builder const face{Part, 1.0};
		face.Quad(centre - halfLength - halfWidth, centre + halfLength - halfWidth, centre + halfLength + halfWidth, centre - halfLength + halfWidth, -up);
	};
	auto const colour{ColourOf(lamp.cct)};
	Model.Mesh(t3d::LightOnName, "luminaires");
	Model.Mesh(t3d::LightOffName, "luminaires");
	auto &lit{Model.Mesh(std::format("bowl{}.on", Index + 1), t3d::LightOnName, {}, glm::ivec3{glm::round(colour)})};
	lit.selfIllum = t3d::SelfIllumAlways;
	bowl(lit);
	bowl(Model.Mesh(std::format("bowl{}.off", Index + 1), t3d::LightOffName, {}, bowlUnlit));
	auto const cone{ConeOf(lamp)};
	Model.Light({.name = std::format("lamp{}.star", Index + 1),
	             .parent = std::string{t3d::LightOnName},
	             .position = centre - up * belowBowl,
	             .direction = -up,
	             .colour = colour,
	             .falloffAngle = cone.falloff,
	             .hotspotAngle = cone.hotspot,
	             .hotspotPower = HotspotPowerOf(lamp, ReferenceIntensity),
	             .farDecayRadius = lightReach,
	             .maxDistance = -1.0,
	             .minDistance = 0.0});
}

// how high the arm with its luminaire reaches above its foot
double lampRise(LampParts const &Parts, LampSpec const &Spec)
{
	t3d::Model scratch;
	scratch.Mesh("pole");
	buildLamp(scratch, Parts, Spec, 0, glm::dvec3{0.0}, 1.0);
	auto top{0.0};
	for (auto const &part : scratch.Meshes())
	{
		for (auto const &point : part.points)
		{
			top = std::max(top, point.y);
		}
	}
	return top;
}

// the clearance of the catalogue, or the error saying it isn't there
std::optional<double> clearance(Catalog const &Catalogue, std::string_view Key, BuiltPole &Pole)
{
	auto const height{Catalogue.ClearanceHeight(Key)};
	if (false == height.has_value())
	{
		Pole.error = std::format("the clearance {} isn't in the catalogue", Key);
	}
	return height;
}

// the lamps stand on the head of the pole: a lighting or a steel pole carrying no conductors
bool lampsOnHead(PoleSpec const &Spec, BuiltPole const &Pole)
{
	return (Spec.family == PoleFamily::lighting || Spec.family == PoleFamily::steel) && Pole.attachments.empty();
}

// the lamps of the pole, each on its arm on the side of the pole (on its head when lampsOnHead()), clear
// below the conductors; false and the error of the pole set when one can't be
bool buildLamps(Catalog const &Catalogue, PoleSpec const &Spec, PoleProfile const &Profile, BuiltPole &Pole)
{
	if (Spec.lamps.empty())
	{
		return true;
	}
	if (false == Catalogue.Light().has_value())
	{
		Pole.error = "the photometry isn't in the catalogue";
		return false;
	}
	auto const onHead{lampsOnHead(Spec, Pole)};
	// the highest the top of an arm with its luminaire may be: clear below the lowest conductor
	std::optional<double> clearTop;
	if (false == Pole.attachments.empty())
	{
		auto const gap{clearance(Catalogue, armClearance, Pole)};
		if (false == gap.has_value())
		{
			return false;
		}
		clearTop = std::ranges::min(Pole.attachments, {}, [](glm::dvec3 const &Point) { return Point.y; }).y - *gap;
	}
	for (std::size_t i = 0; i < Spec.lamps.size(); ++i)
	{
		auto const &spec{Spec.lamps[i]};
		LampParts const parts{Catalogue.FindArm(spec.arm), Catalogue.FindLuminaire(spec.luminaire)};
		if (parts.arm == nullptr || parts.luminaire == nullptr)
		{
			Pole.error = std::format("the arm {} or the luminaire {} isn't in the catalogue", spec.arm, spec.luminaire);
			return false;
		}
		if (auto fault{lampFault(*parts.arm, *parts.luminaire, spec)}; false == fault.empty())
		{
			Pole.error = std::move(fault);
			return false;
		}
		auto const heading{radians(spec.heading)};
		// on the head, or on the side below the top, and lower while the arm would rise too close to the conductors
		auto y{onHead ? Pole.height : Pole.height - armBelowTop};
		if (clearTop.has_value())
		{
			y = std::min(y, *clearTop - lampRise(parts, spec));
		}
		auto const face{onHead ? 0.0 : faceDistance(Profile.At(y + Pole.depth), heading)};
		glm::dvec3 const foot{std::sin(heading) * face, y, std::cos(heading) * face};
		Pole.feet.push_back(foot);
		buildLamp(Pole.model, parts, spec, i, foot, Catalogue.Light()->referenceIntensity);
	}
	return true;
}

// nothing fixed to the pole is lower over the ground than the clearance of the catalogue. The lamps on the head of a pole
// carrying no conductors are left out: the clearance is for what hangs beside a pole over where things pass, and a park pole
// carries its lamp at 3 m
bool clearOfGround(Catalog const &Catalogue, PoleSpec const &Spec, BuiltPole &Pole)
{
	if (Pole.attachments.empty() && (Pole.feet.empty() || lampsOnHead(Spec, Pole)))
	{
		return true;
	}
	auto const lowest{clearance(Catalogue, groundClearance, Pole)};
	if (false == lowest.has_value())
	{
		return false;
	}
	auto const below = [&lowest](glm::dvec3 const &Point) { return Point.y < *lowest; };
	if (std::ranges::any_of(Pole.attachments, below) || std::ranges::any_of(Pole.feet, below))
	{
		Pole.error = std::format("the pole {} set {} m deep has its fittings lower than {} m over the ground", Spec.code, Pole.depth, *lowest);
		return false;
	}
	return true;
}

// the model has a text: no value of it is other than finite (ModelName() and the file are made of the text)
bool finiteText(BuiltPole &Pole)
{
	try
	{
		static_cast<void>(Pole.model.Text(glm::dvec3{0.0}));
		return true;
	}
	catch (std::invalid_argument const &Error)
	{
		Pole.error = Error.what();
		return false;
	}
}

// a word of a name of a file: in lower case, a decimal comma 'p', anything else not a letter or a digit '-'
std::string fileWord(std::string_view Text)
{
	std::string word;
	for (auto const letter : Text)
	{
		if (std::isalnum(static_cast<unsigned char>(letter)) != 0)
		{
			word += static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
			continue;
		}
		word += letter == ',' ? 'p' : '-';
	}
	return word;
}

// a 64-bit FNV-1a hash of the text, folded to 32 bits
std::uint32_t hashOf(std::string_view Text)
{
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const letter : Text)
	{
		hash ^= static_cast<unsigned char>(letter);
		hash *= 1099511628211ULL;
	}
	return static_cast<std::uint32_t>(hash ^ (hash >> 32));
}

} // namespace

PoleSpec Normalized(PoleSpec const &Spec)
{
	auto spec{Spec};
	if (spec.depth.has_value())
	{
		spec.depth = std::round(*spec.depth * 100.0) / 100.0;
	}
	for (auto &lamp : spec.lamps)
	{
		lamp.heading = wholeDegrees(lamp.heading - 360.0 * std::floor(lamp.heading / 360.0));
		if (lamp.heading >= 360.0)
		{
			lamp.heading -= 360.0;
		}
		if (lamp.tilt.has_value())
		{
			lamp.tilt = wholeDegrees(*lamp.tilt);
		}
		lamp.roll = wholeDegrees(lamp.roll);
		lamp.turn = wholeDegrees(lamp.turn);
	}
	return spec;
}

BuiltPole BuildPole(Catalog const &Catalogue, PoleSpec const &Asked)
{
	auto const spec{Normalized(Asked)};
	BuiltPole pole;
	auto const profile{profileOf(Catalogue, spec)};
	if (false == profile.has_value())
	{
		pole.error = std::format("the pole {} isn't in the catalogue", spec.code);
		return pole;
	}
	auto const *const flange{flangePole(Catalogue, spec)};
	// the depth to the centimetre (Normalized): anything from a centimetre on puts the pole in the ground
	if (flange != nullptr && std::abs(spec.depth.value_or(0.0)) >= 0.005)
	{
		pole.error = std::format("the pole {} stands on a flange: it isn't set in the ground", spec.code);
		return pole;
	}
	auto const depth{spec.depth.has_value() ? spec.depth : defaultDepth(Catalogue, spec)};
	if (false == depth.has_value() || (flange == nullptr && *depth <= 0.0) || *depth >= profile->Length())
	{
		pole.error = std::format("how deep the pole {} is set isn't known", spec.code);
		return pole;
	}
	pole.depth = *depth;
	pole.height = HeightAboveGround(*profile, *depth);
	buildShaft(pole.model, *profile, *depth, spec.material);
	if (flange != nullptr)
	{
		buildFlange(pole.model, *flange);
	}
	auto built{true};
	if (spec.fitting == Fitting::clamp)
	{
		built = buildClamp(pole.model, Catalogue, spec.fittingCode, *profile, *depth, pole);
	}
	else if (spec.fitting == Fitting::crossarm)
	{
		built = buildCrossarm(pole.model, Catalogue, spec.fittingCode, pole);
	}
	built = built && buildLamps(Catalogue, spec, *profile, pole) && clearOfGround(Catalogue, spec, pole) && finiteText(pole);
	if (false == built)
	{
		pole.model = t3d::Model{};
		pole.attachments.clear();
		pole.feet.clear();
	}
	return pole;
}

std::string ModelName(PoleSpec const &Spec, BuiltPole const &Pole)
{
	auto const spec{Normalized(Spec)};
	std::string name{fileWord(spec.code)};
	name += spec.fitting == Fitting::none ? std::string{"_bez-osprzetu"} : "_" + fileWord(spec.fittingCode);
	// the lamps as groups of the same arm and luminaire, in the order they first come
	std::vector<std::pair<std::string, int>> groups;
	for (auto const &lamp : spec.lamps)
	{
		auto const kind{fileWord(lamp.arm) + "-" + fileWord(lamp.luminaire)};
		if (auto const found{std::ranges::find(groups, kind, &std::pair<std::string, int>::first)}; found != groups.end())
		{
			++found->second;
			continue;
		}
		groups.emplace_back(kind, 1);
	}
	for (auto const &[kind, count] : groups)
	{
		name += std::format("_{}x-{}", count, kind);
	}
	if (groups.empty())
	{
		name += "_bez-opraw";
	}
	return name + std::format("_d{}_{:08x}.t3d", std::lround(Pole.depth * 100.0), hashOf(Pole.model.Text(glm::dvec3{0.0})));
}

std::optional<glm::dvec3> NearestFixing(std::vector<glm::dvec3> const &Fixings, glm::dvec3 const &Foot, double const Yaw, glm::dvec3 const &Point)
{
	// turned round the upright as TAnimModel::rotation_scale() turns the instance
	auto const turn{glm::rotate(glm::dmat4{1.0}, radians(Yaw), glm::dvec3{0.0, 1.0, 0.0})};
	std::optional<glm::dvec3> nearest;
	for (auto const &fixing : Fixings)
	{
		glm::dvec3 const placed{Foot + glm::dvec3{turn * glm::dvec4{fixing, 1.0}}};
		if (false == nearest.has_value() || glm::distance(placed, Point) < glm::distance(*nearest, Point))
		{
			nearest = placed;
		}
	}
	return nearest;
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
	return {falloff, 0.5 * falloff};
}

double HotspotPowerOf(Luminaire const &Lamp, double const ReferenceIntensity)
{
	if (ReferenceIntensity <= 0.0)
	{
		return 100.0;
	}
	// the flux the luminaire gives out: a lamp's less what the luminaire keeps, where its sheet says how much
	auto const flux{Lamp.fluxKind == FluxKind::lamp ? Lamp.flux * Lamp.lor.value_or(1.0) : Lamp.flux};
	// spread evenly over the cone: its solid angle 2 pi (1 - cos of its half), above 0 for a beam above 0 (the catalogue's)
	auto const solidAngle{2.0 * std::numbers::pi * (1.0 - std::cos(radians(0.5 * ConeOf(Lamp).falloff)))};
	return 100.0 * flux / solidAngle / ReferenceIntensity;
}

} // namespace powerline
