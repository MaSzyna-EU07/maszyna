/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a signal tells a train, in words that belong to no country: the indication. the signalling system of a country
// (signalling/signallingsystem.h) knows the aspects, the lamps and the names (S10a, Ks1); the AI, the cab, the ETCS and
// the scripts read only this. docs/signalling.md describes the model

#pragma once

#include <optional>
#include <string>
#include <vector>

namespace signalling {

// a speed a signal or a restriction gives [km/h]; none: the highest speed the train is allowed on the line
struct SpeedLimit
{
	std::optional<int> kmh;

	static SpeedLimit Line() { return {}; }
	static SpeedLimit Of(int const Kmh) { return {Kmh}; }
	bool IsLine() const { return false == kmh.has_value(); }

	friend bool operator==(SpeedLimit const &, SpeedLimit const &) = default;
};

// the lower of two speeds; the line speed is higher than any number
SpeedLimit Lower(SpeedLimit const &Left, SpeedLimit const &Right);

// what the signal lets a train do
enum class Authority
{
	none, // the signal doesn't speak to trains (a shunting disc)
	stop, // stop before the signal
	proceed, // go on
	onSight, // go on at a speed it can stop at before an obstacle (the substitute signal)
	stopThenOnSight // stop, then go on on sight (a block signal of the automatic block at stop)
};

// how far the speed the signal gives holds
enum class Scope
{
	untilNextSignal, // until the next signal gives another
	untilSwitchesCleared, // until the end of the switches the signal protects, by the end of the train
	wholeRoute, // over the whole route the signal opens (a secondary main track, an entry at Sr3)
	untilSignalPassedAtProceed // until the head passes a signal giving a proceed aspect
};

// what the train is to expect at the next signal
enum class Expect
{
	unknown, // the signal doesn't say
	stop,
	proceed, // not at stop, its speed not told (Ie-1 § 19)
	speed, // Expectation::speed
	lineSpeed // the highest speed allowed on the line
};

struct Expectation
{
	Expect expect{Expect::unknown};
	int speed{0}; // [km/h] of Expect::speed
	int blocksFree{0}; // the blocks ahead the signal reports free, 0 where it doesn't say

	friend bool operator==(Expectation const &, Expectation const &) = default;
};

// what the signal lets a shunting movement do: a channel of its own, as a signal may stop the trains and let the shunting go
enum class Shunting
{
	notApplicable, // the signal doesn't speak to shunting
	forbidden,
	permitted
};

// what a hump disc bids the shunting movement pushing the wagons up the hump
enum class Hump
{
	pushForbidden, // no pushing beyond the disc (Ie-1 Rt1)
	pushSlowly, // Ie-1 Rt2
	pushModerately, // Ie-1 Rt3
	pullBack, // draw the wagons back off the hump (Ie-1 Rt4)
	closeUp // close the next train up to the hump while another is pushed over it (Ie-1 Rt5)
};

struct Indication
{
	Authority train{Authority::stop};
	// the speed from the signal on; none where the signal doesn't change the speed in force (a warning disc, a repeater)
	std::optional<SpeedLimit> speed;
	// the speed the signals in the rear announce, where an indicator raised the speed of the aspect without being announced
	// itself (Ie-1 W21): the signal in the rear tells the aspect, not the indicator
	std::optional<SpeedLimit> announced;
	Scope scope{Scope::untilNextSignal};
	Expectation ahead;
	Shunting shunting{Shunting::notApplicable};
	bool leftTrack{false}; // the route leads onto the track of the other direction (Ie-1 W24)
	bool freightMayPassAtStop{false}; // a heavy freight train may pass the signal at stop without stopping (Ie-1 W22)
	bool shortBlock{false}; // the block from the signal on is shorter than the braking distance (Ie-1 W20)
	bool shortBlockAfterNext{false}; // the block after the next signal is shorter than the braking distance (Ie-1 W19)
	// [km/h] the speed over the level crossing ahead, until the head passes it (Ie-1 Osp1, and the dark crossing disc)
	std::optional<int> crossingSpeed;
	// of a hump disc: what it bids, and the highest speed [km/h] of the shunting movement the signal gives
	std::optional<Hump> hump;
	std::optional<int> shuntingSpeed;

	friend bool operator==(Indication const &, Indication const &) = default;
};

// what the expectation of the signal in the rear is, when this indication is shown
Expectation ExpectationOf(Indication const &Next);

// what the one who sets the signal asks of it: the system makes the aspect of it
enum class IntentKind
{
	stop,
	proceed,
	substitute, // the substitute signal (Ie-1 Sz)
	shunting // let the shunting movement go
};

struct Intent
{
	IntentKind kind{IntentKind::stop};
	SpeedLimit speed; // of proceed: the speed of the route set
	bool leftTrack{false}; // of proceed: the route leads onto the track of the other direction
	bool absolute{false}; // of stop: no passing the signal at stop, not even on sight (Ie-1 S1a before a tunnel)
	std::optional<Hump> hump; // of shunting at a hump disc: what it is to bid
};

// what was asked of a signal showing the indication, but for what follows from the next signal
Intent IntentOf(Indication const &Shown);

// what a signal is
enum class SignalKind
{
	main, // an entry, exit, route or semi-automatic block signal
	block, // a signal of the automatic block
	distant, // a warning disc of a signal
	repeater, // a repeater of a signal
	shunting, // a shunting disc
	crossing, // a warning disc of a level crossing (Ie-1 Osp)
	blocking, // a disc closing a track to trains and to shunting alike (Ie-1 Z)
	hump // the disc at the crest of a hump (Ie-1 Rt)
};

// the state of a lamp
enum class LampState
{
	off,
	on,
	blink
};

// a signal head: what the signal is and what it can show
struct Head
{
	SignalKind kind{SignalKind::main};
	// the lamps from the top, one letter each in the system's own colours (Ie-1: z green, c red, p orange, b white, n blue,
	// x a chamber without a lamp)
	std::string lamps;
	// the colours of the light stripes under the lamps, as lamps (Ie-1: z green, p orange); empty without one
	std::string stripes;
	// of a semaphore with arms: 1 or 2; of a shaped warning disc: 1 for two positions (Ie-1 Od), 2 for three (Ot); of a
	// shaped shunting, blocking or hump disc: 1; 0 with lights, and for a disc fixed at its most restrictive aspect (On, a
	// blocking disc before a buffer stop)
	int arms{0};
	bool entry{false}; // an entry or a route signal
	bool exit{false}; // an exit signal
	bool exitToAutomaticBlock{false}; // an exit signal onto a line of the automatic block
	bool lastAutomatic{false}; // the last signal of the automatic block before an entry signal (Ie-1 W18)
	bool fourAspectBlock{false}; // a signal of the four aspect automatic block
	bool shunting{false}; // a main signal giving the shunting signals too (Ie-1 "m")
	bool freightMayPassAtStop{false}; // Ie-1 W22
	std::vector<int> speedIndicators; // [km/h] the speeds the speed indicator of the head can show (Ie-1 W21)
	// [km/h] a speed indicator as a plate, not lit: it raises every aspect of a lower speed (Ie-1 W21, § 17 pkt 23 lit. d)
	std::optional<int> speedPlate;
	bool leftTrackIndicator{false}; // Ie-1 W24
	// the signal is interlocked with the next one, so it tells what that shows (Ie-1 § 4 ust. 13 pkt 2); not, its warning
	// disc tells
	bool dependentOnNext{true};
	bool cancelled{false}; // out of use, dark, it doesn't apply (Ie-1 W31)
	bool shortBlock{false}; // Ie-1 W20
	bool shortBlockAfterNext{false}; // Ie-1 W19
};

// an aspect: its name in the system with the indicators shown with it
struct Aspect
{
	std::string name;
	std::optional<int> speedIndicator; // [km/h] the speed indicator lit with the aspect (Ie-1 W21)
	std::optional<int> speedIndicatorAhead; // [km/h] the speed announced for the next signal (Ie-1 W21a)
	bool leftTrack{false}; // the indicator of the track of the other direction lit (Ie-1 W24)

	friend bool operator==(Aspect const &, Aspect const &) = default;
};

// the lamps of a head showing an aspect: one state for each lamp of Head::lamps but those without one, and one for each
// stripe of Head::stripes
struct Lamps
{
	std::vector<LampState> lamps;
	std::vector<LampState> stripes;

	friend bool operator==(Lamps const &, Lamps const &) = default;
};

// what the restriction of the speed is, of the kinds of a country
enum class RestrictionKind
{
	lineSpeed, // the speed of the line from a place on (Ie-1 W27a)
	permanentWarning, // a permanent restriction (Ie-1 W8 and W9)
	temporaryWarning, // a temporary one (Ie-1 D6 and W14, the written order "O")
	crossing // a level crossing whose warning devices don't work (Ie-1 Osp1), until the head passes it: Release::head
};

// whose passing ends a restriction
enum class Release
{
	tail, // the end of the train
	head // the head (Ie-1 W9 and W14 with the letter C)
};

// a restriction of the speed along the route of a train: the places [m] are along that route
struct SpeedRestriction
{
	int speed{0}; // [km/h]
	double from{0.0}; // where it starts
	double to{0.0}; // where it ends, for the head; for the end of the train with Release::tail
	std::optional<double> announce; // where it is announced (Ie-1 W8, D6)
	RestrictionKind kind{RestrictionKind::permanentWarning};
	Release release{Release::tail};

	// in force for a train whose head is at HeadPlace [m], Length [m] long
	bool Holds(double HeadPlace, double Length) const;
};

// the speed in force for a train whose head is at HeadPlace [m], Length [m] long: the lowest of the track, the restrictions holding
// there, the signal passed last and the timetable
SpeedLimit InForce(SpeedLimit const &Track, std::vector<SpeedRestriction> const &Restrictions, double HeadPlace, double Length, SpeedLimit const &Signal, SpeedLimit const &Timetable);

} // namespace signalling
