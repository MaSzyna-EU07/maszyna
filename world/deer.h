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
#include <vector>
#include <glm/glm.hpp>

class TAnimModel;
class TDynamicObject;
class TTrack;
namespace scene
{
class basic_region;
}

// deer at the tracks (Global.deer, off unless eu07.ini turns it on): every Global.deer_interval metres the train of the player
// covers, a deer is put (with the chance Global.deer_chance) on the path the train goes along, Global.deer_distance metres ahead
// of it, grazing (the model animals/jelen_je, animated by textures). the horn of the train within Global.deer_hornrange of it, or
// the train coming closer than Global.deer_reactiontime seconds of its speed (Global.deer_reactiondistance at least), frightens it:
// it raises its head (animals/jelen_zryw), looks at the train and runs away from the tracks in bounds (animals/jelen_skok, moved by
// the game along with the hooves, over the ground, leaning up and down its slopes), and grazes again where it stopped. the game picks the clip and the moment of each of the models (shader vat, vat_random -1), so one hands over to the next
// in the very same pose. the deer go once the train is past them. they aren't parts of the scenery (not saved, not edited)
// every other time (at random) a herd of wild boars is put there instead of the deer: Boars of them, rooting on and about the track,
// each turned its own way (animals/dzik_ryje). frightened as the deer, they raise their heads (animals/dzik_zryw), look at the train,
// turn (the game turns the models) and gallop away along the track ahead of the train (animals/dzik_start, animals/dzik_galop);
// when the front of the train comes near (Veertime of its speed over theirs), each of them veers off the track to the side with ground
// to run over, slows down (animals/dzik_stop) and roots again where it stopped. the models and their textures are read before
// any is needed (when the deer are on), so nothing is read in the middle of the run
namespace simulation
{

class deer_herd
{
  public:
	// after the trains moved, Deltatime: the time of the simulation the frame took, seconds
	void update(double const Deltatime);
	// deer about at the moment
	std::size_t count() const
	{
		return m_deer.size() + m_herds.size() * Boars;
	}

  private:
	// the ground under the way the deer runs, at equal steps from its start to its end
	static constexpr std::size_t Groundsamples{17};
	enum class deer_state
	{
		grazing, // till it hears the horn or the train comes close (deer.reactiontime of its speed away)
		alarmed, // grazing still, till the moment of the grazing its startle starts from (time)
		startled, // raises its head (since time)
		fleeing, // looks at the train and runs away (since time)
		resting // grazes where it stopped, for good
	};
	struct deer
	{
		TAnimModel *model{nullptr};
		glm::dvec3 start{0.0}; // where it stood when it started to run, or stands
		glm::dvec3 heading{0.0, 0.0, 1.0}; // where its head points, level, of length 1
		deer_state state{deer_state::grazing};
		double frame{0.0}; // of the grazing at the time time
		double time{0.0}; // of the simulation (Timer::GetTime()), seconds; see deer_state
		int clip{0}; // of the startle: the moment of the grazing it starts from
		int look{0}; // the clip of the flight which looks at the train
		double closest{1e9}; // the train came this close, metres
		std::array<double, Groundsamples> ground{}; // heights of the ground along the way it runs
		double pitch{0.0}; // up the slope it runs on, degrees
		double moved{0.0}; // the time of the simulation it was last moved at, seconds
	};
	// the train at trainPosition going Speed (m/s), its horn sounding, at the time Now: the deer takes fright, runs, or goes (true) once the
	// train is past it
	bool tend(deer &Animal, glm::dvec3 const &trainPosition, double const Speed, bool const Horn, double const Now) const;
	// puts a deer on the path ahead of the train, where it's plain track (no switch) with ground beside it it can run over (slopes
	// of embankments and cuttings too) and no platform near;
	// false where there's none
	bool spawn(TDynamicObject const &Vehicle);
	// the deer took fright: when it starts, where it looks
	void alarm(deer &Animal, glm::dvec3 const &trainPosition, double const Now) const;
	// the deer starts to run
	void flee(deer &Animal) const;
	// moves a running deer, true when it stopped
	bool run(deer &Animal, double const Now) const;

	// the wild boars
	static constexpr std::size_t Boars{5};
	enum class boar_state
	{
		rooting, // till the herd hears the horn or the train comes close
		alarmed, // rooting still, till the moment of the rooting its startle starts from (time)
		startled, // raises its head (since time)
		starting, // looks at the train, turns along the track and sets off (since time)
		running, // gallops along the track ahead of the train (the gallop since time)
		veering, // off the track to the side, then slows down (since time, along the way veer)
		resting // roots where it stopped, for good
	};
	// the animations of a boar, each with a model of its own (world/deer.cpp, Boarmodels)
	enum class boar_clip
	{
		rooting,
		startle,
		start,
		gallop,
		stop
	};
	static constexpr std::size_t Boarclips{5};
	// the way of a boar off the track, every Veerstep seconds since the time of the boar
	struct boar_way
	{
		std::vector<glm::dvec3> places; // with the height of the ground
		std::vector<glm::dvec3> headings;
		std::vector<double> metres; // along the way
	};
	struct boar
	{
		TAnimModel *model{nullptr}; // the one shown, of models
		std::array<TAnimModel *, Boarclips> models{}; // made with the herd, out of the scenery but the one shown
		double along{0.0}; // where it roots: metres along the path from the place of the herd
		double aside{0.0}; // and metres from its axis, to the left of the way of the path
		glm::dvec3 heading{0.0, 0.0, 1.0}; // where its head points, level, of length 1
		glm::dvec3 rooted{0.0, 0.0, 1.0}; // the heading it rooted with
		boar_state state{boar_state::rooting};
		double frame{0.0}; // of the rooting at the time time
		double time{0.0}; // of the simulation, seconds; see boar_state
		int clip{0}; // of the startle: the moment of the rooting it starts from
		int look{0}; // the clip of the start which looks at the train
		double start{0.0}; // metres run along the path at the start of the gallop
		double closest{1e9}; // the train came this close, metres
		double pitch{0.0}; // up the slope it runs on, degrees
		double moved{0.0}; // the time of the simulation it was last moved at, seconds
		double retry{0.0}; // no way to veer: looked for again from this time on
		boar_way veer; // the slowing down from brake seconds on
		double brake{0.0};
		bool stopping{false};
	};
	struct boar_herd
	{
		TTrack *track{nullptr}; // the place of the herd: on this path, Offset along it, going Direction (the way the train goes)
		double offset{0.0};
		double direction{1.0};
		double side{1.0}; // the side with ground to run over (1 left of the way of the path, -1 right), tried first
		bool alarmed{false};
		bool planned{false}; // a boar of it looked for its way off the track this frame
		std::array<boar, Boars> boars;
	};
	// puts a herd of wild boars on the path ahead of the train, as spawn() puts a deer; false where there's none
	bool spawn_boars(TDynamicObject const &Vehicle);
	// a boar of the herd put at its place there, not too near those taken; Position, Forward: the place of the herd on the path, for one
	// whose own place is past the end of the track. false where its models can't be made
	static bool put_boar(boar_herd const &Herd, boar &Animal, glm::dvec3 const &Position, glm::dvec3 const &Forward, std::vector<glm::dvec2> &Taken, double const Now);
	// a deer or a herd of wild boars, half and half; false where there's none
	bool spawn_any(TDynamicObject const &Vehicle);
	// the herd takes fright, each boar a little later than another
	static void alarm_herd(boar_herd &Herd, glm::dvec3 const &Front, double const Now);
	// the herd with the front of the train at Front, going Speed, its horn sounding: true once the train is past all of them
	bool tend(boar_herd &Herd, glm::dvec3 const &Front, double const Speed, bool const Horn, double const Now) const;
	// a boar of the herd: true once the train is past it (it went)
	bool tend(boar_herd &Herd, boar &Animal, glm::dvec3 const &Front, double const Speed, double const Now) const;
	// the way off the track for the boar, to Side, from the bed of Track; false where it can't run there
	bool plan_veer(TTrack const &Track, boar &Animal, double const Side, double const Gallop) const;
	// steps of tend() of a boar: where it is along the track Way metres on from where it rooted and the lean with the track there, false
	// past the end of the track; the lean taken over by the boar till Now; setting off, galloping (true: it went) and veering off
	static bool along_track(boar_herd const &Herd, boar const &Animal, double const Way, glm::dvec3 &Position, glm::dvec3 &Forward, double &Slope);
	static float lean(boar &Animal, double const Slope, double const Now);
	static void set_off(boar_herd const &Herd, boar &Animal, double const Now);
	bool gallop(boar_herd &Herd, boar &Animal, double const Distance, double const Speed, double const Now) const;
	static void veer_off(boar &Animal, double const Now);
	// the models of a rooting boar at Position (in the world); false where one can't be made
	static bool makeBoar(boar &Animal, glm::dvec3 const &Position);
	// the boar goes on with clip Clip of its animation Kind, at frame Frame at the time Time, through its model of it
	static void showBoar(boar &Animal, boar_clip Kind, int Clip, double Frame, double Time);
	// the boar taken away, all its models
	static void removeBoar(boar &Animal);
	// all of them taken away
	void remove_all();
	// the models and the textures of the animals read, before any is needed
	void preload();

	std::vector<deer> m_deer;
	std::vector<boar_herd> m_herds;
	bool m_preloaded{false};
	bool m_boarsfound{false}; // the models of the boars are there
	double m_travelled{0.0}; // by the train since the last deer, metres
	scene::basic_region const *m_region{nullptr}; // of the scenery the deer were put in
};

extern deer_herd Deer;

} // namespace simulation
