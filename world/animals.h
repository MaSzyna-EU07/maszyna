/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <string_view>
#include <vector>
#include <glm/glm.hpp>

class TAnimModel;
class TDynamicObject;
class TTrack;

// what the animals the game puts at the tracks share (made in world/deer.cpp and world/animals.cpp): the places along the paths (in the plan, see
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
bool PathAhead(TTrack const *Track, double Offset, double Direction, double Distance, Place &Result);
// the turn about the vertical (degrees) of an instance looking along Heading which plays clip Index of Animation, at frame Frame
// at the time Time
float VatTurn(glm::dvec3 const &Heading, Clip const &Animation, int Index, double Frame, double Time);
// a model put at Position (in the world), turned by Turn and leaning by Pitch; Moving: the game moves it. nullptr where it can't
// be made
TAnimModel *MakeModel(Clip const &Animation, glm::dvec3 const &Position, float Turn, float Pitch, bool Moving);

// the models of one animal (world/animals.cpp), made once and kept out of the scenery: taken for a flock and given back when it goes
class Pool
{
  public:
	// the model of Animation and its textures read, and Count models of it made (playing clip Index); false where the model isn't
	// there
	bool Fill(Clip const &Animation, int Index, std::size_t Count);
	// a model out of the pool, nullptr where all of them are taken
	TAnimModel *Take();
	// a model taken back, out of the scenery
	void Give(TAnimModel *Model);
	// the models went with the scenery they were made in
	void Forget()
	{
		m_models.clear();
	}
	std::size_t Size() const
	{
		return m_models.size();
	}

  private:
	std::vector<TAnimModel *> m_models;
};

// the birds fly: in the daytime, not in a heavy rain
bool FlyingWeather();
// the left of a level heading
glm::dvec3 LeftOf(glm::dvec3 const &Heading);
// the level vector Vector turned by Angle degrees about the vertical
glm::dvec3 Turned(glm::dvec3 const &Vector, double Angle);

// the front end of the train the way it goes (the cab occupied when it stands): its track, the place on it and the way along it
struct TrainFront
{
	TTrack *track{nullptr};
	double offset{0.0};
	double direction{1.0};
};
TrainFront FrontOf(TDynamicObject const &Vehicle);

} // namespace animals
