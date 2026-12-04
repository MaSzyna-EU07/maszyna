/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: a pole with what's on it, as one model of the simulator (model/t3dwriter.h), made from the catalogue
// (world/powerline_catalog.h): the concrete pole as its maker gives it, from a little below the ground to its top, the
// fitting the conductors are fixed with, and the arms with the luminaires, each luminaire with its light.
// The axes are those of the pole: y up from the ground, the line running along x, so a crossarm stands along z. The model
// of the same pole is the same, byte for byte, and its file is named from what it's made of and from its text.
// A luminaire sits on the end of its arm tilted up by the tilt of the arm and its own, the one its sheet gives or one of
// the range it's set in, together no more than SteepestLamp; mounted, it may be rolled about the arm or turned aside up to
// MountingSlack, never tilted more. An arm stays clear below the conductors by the catalogue's clearance arm_conductors,
// and nothing a conductor or an arm is fixed with is lower over the ground than its clearance fittings_ground.
// The light of a luminaire comes from its data sheet: the colour from its colour temperature, the cone from its light
// distribution (its wider beam; the default one where the sheet gives none), the power from its luminous intensity, the
// flux (times the light output ratio of a lamp's flux) spread over the cone, against the photometry of the catalogue.

#include "model/t3dwriter.h"
#include "world/powerline_catalog.h"

#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace powerline
{

enum class Fitting
{
	none,
	clamp, // a bracket with the clamp of a bundle (AsXSn)
	crossarm // a crossarm with pin insulators (bare conductors of a medium voltage line)
};

// the most a luminaire is tilted up, its arm's tilt and its own together (degrees)
double constexpr SteepestLamp{45.0};
// how far a luminaire may be rolled about its arm or turned aside as it's mounted (degrees, either way)
double constexpr MountingSlack{10.0};

struct LampSpec
{
	std::string arm; // of the catalogue
	std::string luminaire; // of the catalogue
	double heading{0.0}; // degrees around the pole the arm reaches out to, from +z towards +x
	std::optional<double> tilt; // degrees the luminaire is set up on the arm, in the range of its sheet; none: the lowest
	double roll{0.0}; // degrees about the arm, within MountingSlack
	double turn{0.0}; // degrees aside, round the upright, within MountingSlack
};

struct PoleSpec
{
	PoleFamily family{PoleFamily::spun};
	std::string code; // of the catalogue
	std::optional<double> depth; // m in the ground; the embedment of the family when not given
	Fitting fitting{Fitting::none};
	std::string fittingCode; // of the catalogue
	std::vector<LampSpec> lamps;
	std::string material; // the texture of the concrete; empty: its colour alone
};

struct BuiltPole
{
	t3d::Model model;
	double depth{0.0}; // m in the ground
	double height{0.0}; // m of the pole above the ground
	std::vector<glm::dvec3> attachments; // where the conductors are fixed, in the axes of the pole
	std::vector<glm::dvec3> feet; // where the arms stand on the pole
	std::string error; // why nothing was made, empty when the model is there
};

// the spec as the model is made of it: the angles to the whole degree (the headings from 0 up to 360), the depth to the
// centimetre, so poles set alike share a model
PoleSpec Normalized(PoleSpec const &Spec);

// the model of the pole (made of the Normalized() spec); an error when anything it names isn't in the catalogue or the pole
// can't be fitted as it's asked
BuiltPole BuildPole(Catalog const &Catalogue, PoleSpec const &Asked);

// the name of the file of the model of the pole: what it's made of, readable, and a hash of its text, so a model made
// otherwise (another catalogue, another generator, other headings) never takes the file of another:
//   <pole>_<fitting or bez-osprzetu>_<lamps or bez-opraw>_d<depth in cm>_<8 hex digits>.t3d
// the lamps as groups of the same arm and luminaire, <count>x-<arm>-<luminaire>, each a part; the codes in lower case,
// a decimal comma 'p', anything else not a letter or a digit '-'
std::string ModelName(PoleSpec const &Spec, BuiltPole const &Pole);

// of the Fixings of a pole (BuiltPole::attachments) standing at Foot turned by Yaw (degrees, as an instance of a model is
// turned), the one nearest to Point, in the axes of the scenery; nullopt when there are none
std::optional<glm::dvec3> NearestFixing(std::vector<glm::dvec3> const &Fixings, glm::dvec3 const &Foot, double Yaw, glm::dvec3 const &Point);

// the colour (0..255) of the light of a source of that colour temperature (K)
glm::dvec3 ColourOf(double Kelvin);

// the cone of the light of the luminaire, the whole of it: where it ends (the wider beam of its sheet) and where it's of the
// full intensity (half of it) (degrees)
struct Cone
{
	double falloff{0.0};
	double hotspot{0.0};
};
Cone ConeOf(Luminaire const &Lamp);

// the power of the light of the luminaire (percent of the reference intensity of the catalogue, above 0)
double HotspotPowerOf(Luminaire const &Lamp, double ReferenceIntensity);

} // namespace powerline
