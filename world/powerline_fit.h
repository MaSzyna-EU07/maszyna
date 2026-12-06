/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// A model of the game which isn't made as a module of a luminaire (a lamp a set of models has of its own) hung on the
// end of an arm: its text read for its parts and its points, measured as the fit of the catalogue hangs it (LampFit), and
// the text of a module made of it, which the model of a pole takes in as it takes the modules of
// models/elektryczne/latarnie_cnodax: under (p1), its names numbered by (p3), its lit part as light_on(p3).
//
// The axes are those of the text models: z up. Hung on the arm, x runs along the arm away from the pole, y across it.

#include "world/powerline_catalog.h"

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace powerline
{

// a part of a model read from its text
struct TextPart
{
	std::string name; // as the text writes it
	std::string parent;
	std::string type; // in lowercase: mesh, stars, freespotlight...
	glm::dmat4 placed{1.0}; // its transform after those of its parents
	glm::dmat4 parentPlaced{1.0}; // its parent's, placed
	std::vector<glm::dvec3> points; // its points, placed
	std::size_t index{0}; // of its parent in the parts read before it; its own where it's a root
	bool root{true};
	// where its text starts (its Parent:), where its name and the name of its parent are in the text
	std::size_t at{0};
	std::size_t nameAt{0};
	std::size_t nameSize{0};
	std::size_t parentAt{0};
	std::size_t parentSize{0};
};

struct ModelText
{
	std::vector<TextPart> parts;
};

// the parts of the model of the text; nullopt, with Error saying why, for a text it can't read: an include (a model
// taken in), a parameter where a number goes, a part named for a parent not read before it
std::optional<ModelText> ReadModelText(std::string_view Text, std::string &Error);

// the parts of the model the part is, itself and those under it (the part is a name, as a text writes it, of any case)
std::vector<std::size_t> PartsUnder(ModelText const &Model, std::string_view Part);

// the transform which hangs the model by the fit: from the axes of the model to those of the end of the arm
glm::dmat4 FitTransform(LampFit const &Fit);

// the model hung by the fit (m): its box, and its lamp, where the light comes out: the middle of the bottom of its lit
// part, or of the whole of it where it has none
struct FitMeasure
{
	glm::dvec3 low{0.0};
	glm::dvec3 high{0.0};
	glm::dvec3 lamp{0.0};
};

// nullopt where the model has no points
std::optional<FitMeasure> MeasureFit(ModelText const &Model, LampFit const &Fit);

// how the model is hung, guessed: along the longer of its x and y, from the end of its box nearer to its origin; its lit
// and unlit parts those named light_on... and light_off...
LampFit GuessFit(ModelText const &Model);

// the text of the module made of the model of the Text (read into Model), hung by the fit; nullopt, with Error saying why,
// where the fit names a part the model hasn't. The lights of the model itself (FreeSpotLight) are left out: the luminaire
// of the catalogue gives its light
std::optional<std::string> FittedText(std::string_view Text, ModelText const &Model, LampFit const &Fit, std::string &Error);

} // namespace powerline
