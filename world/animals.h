/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string_view>
#include <glm/glm.hpp>

class TAnimModel;
class TTrack;

// what the animals the game puts at the tracks share (made in world/deer.cpp): the places along the paths (in the plan, see
// world_geometry::plan_point), the models put in the scenery (not parts of it) and the clips of their animations baked into textures (shader vat, vat_random -1: the game picks the clip and the moment of every instance)
namespace animals
{

// an animation of a model: models/ and the extension left out; frames a second, frames of a clip, clips one after another
struct Clip
{
	std::string_view model;
	double fps;
	double frames;
	int clips;
};

// a place on a path: the point of its axis (on the sleepers) and the way along it, level, of length 1
struct Place
{
	glm::dvec3 position{0.0};
	glm::dvec3 forward{0.0, 0.0, 1.0};
};

// the place Distance from Track at Offset along it, going Direction (1 towards its end, -1 towards its start), through the switches
// the way they're set; false where the paths end earlier, or reach a crossing of roads
bool PathAhead(TTrack *Track, double Offset, double Direction, double Distance, Place &Result);
// the turn about the vertical (degrees) of an instance looking along Heading which plays clip Index of Animation, at frame Frame
// at the time Time
float VatTurn(glm::dvec3 const &Heading, Clip const &Animation, int Index, double Frame, double Time);
// a model put at Position (in the world), turned by Turn and leaning by Pitch; Moving: the game moves it. nullptr where it can't
// be made
TAnimModel *MakeModel(Clip const &Animation, glm::dvec3 const &Position, float Turn, float Pitch, bool Moving);

} // namespace animals
