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
// of the same pole is the same, byte for byte, and its file is named from what it's made of.
// The light of a luminaire comes from its data sheet: the colour from its colour temperature, the cone from its light
// distribution (the default one where the sheet gives none), the power from its luminous intensity, the flux spread over
// the cone, against the reference intensity of the catalogue.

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

struct LampSpec
{
	std::string arm; // of the catalogue
	std::string luminaire; // of the catalogue
	double heading{0.0}; // degrees around the pole the arm reaches out to, from +z towards +x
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
	double height{0.0}; // m of the pole above the ground
	std::vector<glm::dvec3> attachments; // where the conductors are fixed, in the axes of the pole
	std::string error; // why nothing was made, empty when the model is there
};

// the model of the pole; an error when anything it names isn't in the catalogue
BuiltPole BuildPole(Catalog const &Catalogue, PoleSpec const &Spec);

// the name of the file of the model, made of what the pole is made of: a pole made of the same is in the same file
std::string ModelName(PoleSpec const &Spec, double Depth);

// the colour (0..255) of the light of a source of that colour temperature (K)
glm::dvec3 ColourOf(double Kelvin);

// the cone of the light of the luminaire, the whole of it: where it ends and where it's of the full intensity (degrees)
struct Cone
{
	double falloff{0.0};
	double hotspot{0.0};
};
Cone ConeOf(Luminaire const &Lamp);

// the power of the light of the luminaire (percent of the reference intensity of the catalogue)
double HotspotPowerOf(Luminaire const &Lamp, double ReferenceIntensity);

} // namespace powerline
