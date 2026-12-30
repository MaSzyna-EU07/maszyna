/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: a pole of the scenery, its entry.
//   node <max> <min> <name> powerpole <x> <y> <z> <yaw> family <spun|zn|lighting|steel|lattice> code <code> [depth <m>]
//     [fitting <clamp|crossarm> <code>] [lamp <arm> <luminaire> <heading> [tilt <deg>] [roll <deg>] [turn <deg>]]...
//     [material <texture>] [lean <x> <z>] [lights <state>]
//   endpowerpole
// The entry says what the pole is made of; the game makes its model of it from the catalogue (world/powerline_model.h),
// once, into models/generated/powerline/, named by ModelName(). A "model <file>" an earlier build of the editor wrote is read
// and passed over. lights is the state of the lights of the model as a lights event sets it (3: on when it's dark, the
// default).
// A lamp's tilt, roll and turn (world/powerline_model.h) are written only where they're given.
// lean is how far the pole stands off the upright, as no pole is set quite straight: degrees round its own x and z axes,
// as the angles of a model entry lean a model (powerline::PoleTurn()); written only when the pole leans. The model is the
// same, only its instance and the fixings of the conductors lean.
// Inside an origin block the pole is moved by its offset alone: a rotate or a scale around the entry isn't applied (the log
// says so).
// The release before the power lines doesn't know the entry: it shows up only in sceneries where the editor put a pole.

#include "world/powerline_model.h"

#include <string>
#include <string_view>

#include <glm/glm.hpp>

class cParser;

namespace powerline
{

struct PoleEntry
{
	glm::dvec3 position{0.0}; // the foot of the pole, on the ground
	double yaw{0.0}; // degrees, as the model entries turn their models
	glm::dvec2 lean{0.0}; // degrees round the pole's own x and z axes (powerline::PoleTurn())
	PoleSpec spec;
	double lights{3.0}; // the state of the lights of the model, ls_Dark
};

std::string FamilyName(PoleFamily Family);

// reads the content of an entry, past its keyword up to and including endpowerpole. The position is moved by Offset.
// false and Error set when the entry is broken: the rest of it is skipped up to endpowerpole
bool ReadPole(cParser &Input, glm::dvec3 const &Offset, PoleEntry &Pole, std::string &Error);

// the rules of ReadPole(), which the loader of the records shares (world/worldloadtracks.h): the family and the fitting of their words
// (lower case; the error, or empty), the setting of a lamp of its word (tilt, roll, turn; nullptr for another), and what is wrong with a
// pole read whole (the error, or empty)
std::string SetFamily(PoleEntry &Pole, std::string_view Name);
std::string SetFitting(PoleEntry &Pole, std::string_view Kind);
double *LampSetting(LampSpec &Lamp, std::string_view Setting);
std::string PoleProblem(PoleEntry const &Pole);

// the content of an entry: the keyword, the place (less Offset), what the pole is made of and endpowerpole
std::string PoleText(PoleEntry const &Pole, glm::dvec3 const &Offset);

} // namespace powerline
