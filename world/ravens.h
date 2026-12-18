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
#include <glm/glm.hpp>
#include "world/animals.h"

class TAnimModel;
namespace scene
{
class basic_region;
}

// ravens in the sky (Global.ravens, on unless eu07.ini turns it off), in the daytime and not in a heavy rain: loose flocks of
// ravens (1 up to Global.ravens_maxflocks of them at once, of 2 up to Global.ravens_flocksize, the next one in up to
// Global.ravens_interval seconds) fly over the trees and the buildings, 15-30 m over the track, across it ahead of the train,
// mostly slantwise going away from the train (over it while the front is still 150-300 m away), from 150-250 m aside, or now
// and then along it towards the train, a little to one side; out of sight past 600 m from the camera. nothing more: they don't
// care about the train.
// a raven beats its wings for 6-12 s and glides for 1.5-3.5 s (the model animals/kruk_lot, shader vat, vat_random -1: the
// clips of the beats and of the glide); the game moves it and picks the clip. the model, its textures and the models of the
// ravens are made once, when the ravens start, and kept: a flock takes them and gives them back. no ground is looked up while
// they fly. without the model there are no ravens (one line in the log). they aren't parts of the scenery
namespace simulation
{

class RavenFlocks
{
  public:
	// after the trains moved, Deltatime: the time of the simulation the frame took, seconds
	void Update(double Deltatime);

  private:
	struct Raven
	{
		TAnimModel *model{nullptr};
		glm::dvec3 offset{0.0}; // its place in the flock: across the way, up, back from the leader, metres
		double wobbleRate{0.0}; // its own weaving about its place, turns a second
		double wobblePhase{0.0};
		int clip{0}; // 0 the beats, 1 the glide
		double frame{0.0}; // of the clip at the time time
		double time{0.0};
		double until{0.0}; // the beats or the glide end at this time
	};
	struct Flock
	{
		glm::dvec3 leader{0.0}; // the plan
		glm::dvec3 heading{1.0, 0.0, 0.0}; // level, of length 1
		double speed{12.0}; // metres a second
		double turnRate{0.0}; // degrees a second, changed at nextTurn
		double nextTurn{0.0};
		double roll{0.0}; // banking into the turn, degrees
		double born{0.0};
		std::vector<Raven> ravens;
	};

	// the model and the textures read and the models of the ravens made, before any is needed
	void Preload();
	void Clear();
	// a flock across the track at Crossing (the plan), flying Speed metres a second from Aside metres aside; with Aside 0 along the
	// track from there towards the train
	void Spawn(animals::Place const &Crossing, double Speed, double Aside, double Slant, double Now);
	// the beats or the glide of the raven changed when their time is up
	static void Pace(Raven &Member, double Now);
	// the flock moved on by Deltatime; true once it's out of sight
	bool Tend(Flock &Group, glm::dvec3 const &Camera, double Deltatime, double Now) const;

	std::vector<Flock> m_flocks;
	animals::Pool m_pool; // the models of the ravens made and not flying, out of the scenery
	std::size_t m_wanted{0}; // flocks in the sky, picked anew at each new flock
	double m_nextSpawn{0.0}; // the next flock not before this time
	bool m_preloaded{false};
	bool m_found{false}; // the model of the raven is there
	bool m_toldPut{false}; // the log has the first flock of the scenery
	bool m_toldNotPut{false}; // the log has a flock not put for the end of the track
	scene::basic_region const *m_region{nullptr}; // of the scenery the flocks were put in
};

extern RavenFlocks Ravens;

} // namespace simulation
