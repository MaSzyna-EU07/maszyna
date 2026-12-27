/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>

#include "world/JunctionSignals.h"
#include "world/Road.h"

// what stands beside the roads of a junction (junction_node): the traffic lights, a model made by the code, and the signs of the right
// of way, the models of the game (models/znaki). the instances belong to the junction: they're neither saved nor edited on their own.
namespace junction_furniture {

// a thing standing beside a road, facing the traffic coming in by it
struct Piece
{
	enum class Kind
	{
		lights, // on a post of their own
		mast, // with an arm over the road, without the lights
		sideLights, // a head on the pole of the mast
		laneLights, // a head on the arm, over a lane
		mainRoad, // D-1
		giveWay, // A-7
		stop // B-20
	};
	Kind kind{Kind::lights};
	std::size_t arm{0};
	glm::dvec3 position{0.0};
	bool onLights{false}; // a sign on the post of the lights rather than on its own
	bool left{false}; // lamps with an arrow, for the lanes only the left turn can be made from
	int lanes{0}; // the arm of the mast reaches over
	double laneWidth{0.0}; // [m]
	double heading{0.0}; // [degrees] the way it faces, the turn about the vertical from z to x
};

// whether the piece has the lamps
bool HasLamps(Piece::Kind Kind);
// what the junction asks to stand beside its roads
std::vector<Piece> PiecesOf(junction_node::state const &State);
// puts the pieces in the scene. the instances of the lights come with the numbers of their roads
std::vector<junction_node::furniture_data> Show(std::vector<Piece> const &Pieces);
void Hide(std::vector<junction_node::furniture_data> &Furniture);
// lights the lamps of the instance of the lights for what they show
void Light(TAnimModel &Lights, junction_signals::Aspect Aspect);

} // namespace junction_furniture
