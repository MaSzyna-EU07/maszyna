/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <deque>
#include <vector>
#include <glm/glm.hpp>
#include "world/animals.h"

class TAnimModel;
class TDynamicObject;
namespace scene
{
class basic_region;
}

// flocks of sparrows (Global.sparrows, on unless eu07.ini turns it off), in the daytime and not in a heavy rain:
// - the horn of the train of the player (Rp1) puts, with the chance Global.sparrows_flushchance, 15-30 sparrows on the contact
//   wire of the catenary over the track ahead of the train (or the one beside) and flushes them at once: they go up off the wire
//   steeply, this way and that, and fly away to a side, out of sight;
// - every Global.sparrows_crossinterval metres the train covers, with the chance Global.sparrows_crosschance, a flock flies across
//   the track ahead of the train, from one side to the other, and on away;
// a flock flies as sparrows do: after a leader which weaves its way, each bird a little later than another
// (the turn goes through the flock as a wave) and darting about on its own, keeping apart from the others, banking into the turns.
// the wings are an animation baked into textures (the model animals/wrobel_lot, shader vat, vat_random -1): the bounding flight
// (beats and the wings folded, the bird rising and falling in it) and the beats without a break, in a take-off and in a sharp
// turn; the game moves the birds and picks the clip. the model, its textures and the models of the birds are made once, when the
// sparrows start, and kept: a flock takes them and gives them back. without the model there are no sparrows (one line in the log).
// they aren't parts of the scenery
namespace simulation
{

class SparrowFlocks
{
  public:
	// after the trains moved, Deltatime: the time of the simulation the frame took, seconds
	void Update(double Deltatime);
	// sparrows about at the moment
	std::size_t Count() const;

  private:
	enum class FlockKind
	{
		flushed, // off the wires over the track, away from it
		crossing // across the track ahead of the train
	};
	// where the leader of a flock was at a moment: the birds follow it a little later each
	struct Sample
	{
		double time{0.0};
		glm::dvec3 position{0.0};
		glm::dvec3 velocity{0.0};
	};
	struct Bird
	{
		TAnimModel *model{nullptr};
		glm::dvec3 position{0.0}; // in the plan
		glm::dvec3 velocity{0.0};
		glm::dvec3 offset{0.0}; // its place in the flock, from the leader
		double delay{0.0}; // follows the leader this late, seconds
		std::array<double, 3> wobbleRate{}; // its own weaving about its place, turns a second
		std::array<double, 3> wobblePhase{};
		int clip{0}; // 0 the bounding flight, 1 the beats without a break
		double frame{0.0}; // of the clip at the time time
		double time{0.0};
		double roll{0.0}; // banking into the turn, degrees
		double placed{0.0}; // the time of the simulation it was placed at last
		double lateral{0.0}; // its sideways acceleration, m/s^2
		glm::dvec3 jitter{0.0}; // its own darting about, m/s^2, changed at nextJitter
		double nextJitter{0.0};
	};
	struct Flock
	{
		// std::deque moves without noexcept: say it here, so a std::vector of flocks moves them rather than copies
		Flock() = default;
		Flock(Flock const &) = default;
		Flock &operator=(Flock const &) = default;
		Flock(Flock &&) noexcept = default;
		Flock &operator=(Flock &&) noexcept = default;
		~Flock() = default;
		FlockKind kind{FlockKind::flushed};
		glm::dvec3 origin{0.0}; // the place on the track it's about (the plan)
		glm::dvec3 across{1.0, 0.0, 0.0}; // level, of length 1: towards the side of the track the flock keeps to (goes to)
		double ground{0.0}; // the height the flock flies over
		bool crossed{false}; // over the track (a crossing flock turns about only then)
		double born{0.0}; // the time of the simulation it was made at
		double closest{1e9}; // the train came this close, metres
		// the leader
		glm::dvec3 leader{0.0};
		glm::dvec3 leaderVelocity{0.0};
		glm::dvec3 heading{1.0, 0.0, 0.0}; // level, of length 1
		glm::dvec3 headingTarget{1.0, 0.0, 0.0};
		double altitude{3.0}; // over the ground, metres
		double nextTurn{0.0};
		std::deque<Sample> history;
		std::vector<Bird> birds;
	};

	// the models and the textures read and the models of the birds made, before any is needed
	void Preload();
	void Clear();
	// a model of a bird made before, nullptr when all are flying; given back out of the scenery
	// a flock flushed off the wires of the catenary ahead of the train; false where there are none
	bool Flush(TDynamicObject const &Vehicle);
	// a flock across the track ahead of the train; false where the path ahead isn't plain
	bool Cross(TDynamicObject const &Vehicle);
	// Count birds of a new flock at the leader, Takeoff: from where they sat
	void Populate(Flock &Group, int Count, bool Takeoff, double Now);
	// a step of the flock of Step seconds at the time Now
	void Fly(Flock &Group, double Step, double Now) const;
	void Steer(Flock &Group, Bird &Member, double Step, double Now) const;
	// the leader picks the way it turns to next
	static void Turn(Flock &Group, double Now);
	// the models of the birds moved to where they are
	void Place(Flock &Group, double Now) const;
	// the flock with the train at TrainPosition: true once the train is past it, or it flew far away
	bool Tend(Flock &Group, glm::dvec3 const &TrainPosition, double Deltatime, double Now);

	std::vector<Flock> m_flocks;
	animals::Pool m_pool; // the models of the birds made and not flying, out of the scenery
	double m_travelled{0.0}; // by the train since the last crossing, metres
	bool m_horn{false}; // the horn sounded in the frame before
	bool m_preloaded{false};
	bool m_found{false}; // the model of the sparrow is there
	scene::basic_region const *m_region{nullptr}; // of the scenery the flocks were put in
};

extern SparrowFlocks Sparrows;

} // namespace simulation
