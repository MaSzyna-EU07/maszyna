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
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

// a switch thrown under a train (forked running, "jazda widłowa"). the wheels past the tips of the blades stay on the
// way they ran onto, those that come to the points after the throw take the other way: the train is split between the
// two ways of the switch. an axle (TTrackFollower) keeps the way of the switch it ran onto and leaves the switch at the
// end of that way, not at the end of the way the switch is set to now; the axles behind it take the way set now. where
// two axles that follow each other in the train took two ways, the vehicle between them, or the coupling of two
// vehicles, runs forked, and it derails once the ways are too far apart for it (physics/derailment.h, physics.derailment
// new), or the log tells (monitor)
namespace switch_fork {

// ---- the way of a switch an axle keeps

// the way to leave a switch by [0, 1]: the axle ran onto the Path, the switch is set to the Set one now. -1 while the
// switch is set the way the axle ran onto it: it is left as it is set, as it always was
int leaving_path(int Path, int Set);

// the ways of the switches an axle ran over last, the newest last. the switch is a key only, never read
class path_memory {
public:
	static constexpr std::size_t size{4};
	// the axle ran onto the switch, the way Path; an older record of the switch is dropped
	void record(void const *Switch, int Path);
	// the way the axle ran over the switch the last time, none if it isn't remembered
	std::optional<int> path_of(void const *Switch) const;
	void clear() { m_count = 0; }
	std::size_t count() const { return m_count; }
	// the records, the oldest first: recorded in this order into an empty memory they give the same one (a simulation
	// snapshot keeps them so)
	std::span<std::pair<void const *, int> const> entries() const { return {m_entries.data(), m_count}; }

private:
	std::array<std::pair<void const *, int>, size> m_entries{};
	std::size_t m_count{0};
};

// an axle ran onto a switch from its points and took the Path. the axle ahead of it in the train (the other one of the
// vehicle, or the nearest one of the vehicle coupled ahead) ran over the same switch by the Ahead way, none if it
// didn't (or it isn't known): the two run on two ways, forked
bool forked(int Path, std::optional<int> Ahead);

// ---- how much forked running a vehicle takes

// the tightest curve a rail vehicle runs through [m], when its definition gives none (Wheels: Rmin): what every rail
// vehicle has to run through, TSI LOC&PAS (Regulation (EU) No 1302/2014) 4.2.3.6
inline constexpr double minimum_curve{150.0};
// the angle [rad] a bogie turns under the body by in the tightest curve the vehicle runs through, the Radius [m], with
// the bogie pivots (or the axles of a vehicle without bogies) the Pivots [m] apart: asin(a / 2R). in a curve the two bogies turn the opposite ways; forked, both
// turn the same way, by the angle of the body to the two tracks. the bogie isn't built to turn farther, its frame or the
// stops of the secondary suspension meet the body, and the body turns the wheelsets against the rails: the flange of
// the leading one climbs
double bogie_limit(double Pivots, double Radius = minimum_curve);
// the buffer heads of coaches and locomotives are 450 mm wide (UIC 527-1, EN 15551): two coupled ends further apart
// sideways than that have no buffer face against the other one, they lock or ride past each other, and the screw
// coupling pulls the end of the vehicle across [m]
inline constexpr double buffer_head_width{0.45};

// the angle [rad] the line of a track, the heading TrackHeading [rad], is turned by from the body along the heading
// BodyHeading, either way round (-pi/2, pi/2]: positive the way the heading grows. a track runs either way, so the
// angle is taken between the two lines, not between the two directions
double turn(double TrackHeading, double BodyHeading);

// the sideways distance [m] between the ends of two coupled vehicles, of the coupler at (x, z) and the one at
// (OtherX, OtherZ), across the mean of the directions of the two vehicles (the headings Heading and OtherHeading [rad],
// the lines either way round)
double end_offset(double X, double Z, double Heading, double OtherX, double OtherZ, double OtherHeading);

// the vehicle, or the coupling of two vehicles, running forked: what it went by and its limit
struct state {
	double value{0.0}; // how far the bogie turned [rad], or the ends are apart [m]
	double limit{0.0};
	bool past() const { return value > limit; }
};
// the bogies the Pivots [m] apart, turned by Front and Rear [rad] (turn()) under the body, of a vehicle built for curves
// down to the Radius [m]
state bogies(double Front, double Rear, double Pivots, double Radius = minimum_curve);
// the coupled ends the Offset [m] apart sideways (end_offset())
state coupling(double Offset);

// a heading (x, z) of the plane of the scenery as an angle [rad], the way DynObj and TTrackFollower have it:
// atan2(-x, z)
double heading(double X, double Z);

// ---- a switch run through ("rozprucie zwrotnicy")
//
// an axle coming onto a switch from its frog end by the way the switch isn't set to: its wheel flanges push the blades
// over to that way, against the drive and the lock. the blades follow the wheels, so the train goes on along the way it
// came by (TTrack::SwitchForced(), as it always did here), but the switch is damaged: its blades may be bent or no longer
// fit the stock rail, its lock and its drive broken, and the signal box loses the detection of its position. the rules
// of PKP PLK take such a switch out of use until it's been checked on site (Ir-1 § 5 ust. 14, Id-4 annex 17, Ie-10 (E-18)
// §29 ust. 5 and §30), and forbid the train that ran through it to back over it (Ir-9 § 9 ust. 10): the blades, locked no
// more, may gape or stand between the two ways, and a move from the points splits on them. here the switch stays damaged
// for the rest of the run. with physics.derailment new and physics.derailment.runthrough yes the damage acts: the throws
// of the events (the signaller's levers among them) are refused, and the flange of the leading wheel of each vehicle
// running onto it from its points pushes the loose blades over to the other way: the axles after it take that way, the
// vehicle runs forked and the limits of forked running above derail it (TDynamicObject::split_at()). monitor with
// physics.derailment.runthrough yes tells both in the log, once for a switch, and changes nothing. with
// physics.derailment.runthrough no (the default: existing sceneries trail through switches set against the train in
// ordinary play) the run-through is told in the log and kept as before, but nothing comes of it. old and off: the log
// line only. every switch is taken as trailable, as it always was here: it's thrown by the wheels, not left between the
// ways

// the axle came onto the switch from its frog end by the way Path [0, 1]; the switch is set the Set way: it runs through
bool runs_through(int Path, int Set);

// the way the loose blades of a switch run through before, set the Set way, go to under the flange of a wheel running
// onto it from its points: the other one
int pushed_over(int Set);

// the speed [km/h] above which running through a switch derails the vehicle that does it (physics.derailment new). no
// rule or report gives one. the run-throughs the Polish accident board looked into didn't derail the train that ran
// through: an SA138 at 35-39 km/h (PKBWK 2/2025, Gdynia Główna 2023), an EMU at about 53 km/h (PKBWK 6/2024,
// Skierniewice 2023), only the switch and its point machine were damaged. the limit is taken above them, so that none of
// those would derail here; a guess, to be replaced by a number from a source
inline constexpr double run_through_speed{60.0};
bool run_through_derails(double Speed);

// what physics.derailment does about a switch run through
enum class run_through_model {
	legacy, // old, off: the log line and the damage only
	monitor, // the log tells what new would do
	physical // new
};
struct run_through_rules {
	bool refuses_throws{false}; // the throws of the events are refused
	bool splits{false}; // a vehicle running onto the switch from its points pushes its loose blades over, and runs forked
	bool derails{false}; // a vehicle running through it too fast leaves the rails
	bool tells_damage{false}; // the log tells a throw new would refuse and a vehicle it would split
	bool tells_derail{false}; // the log tells a vehicle new would derail running through too fast
};
// the rules of a model. Damage, physics.derailment.runthrough: the damage of a switch run through acts (new) or is told
// (monitor), its throws refused and the vehicles running onto it from its points split. without it, only a run-through
// too fast derails (new) or is told (monitor)
run_through_rules rules_of(run_through_model Model, bool Damage);
// the rules of physics.derailment and physics.derailment.runthrough as eu07.ini set them (Global)
run_through_rules configured_rules();

// the log line of a run-through: "switch <name> run through by <vehicle> at <speed> km/h"
std::string run_through_text(std::string_view Switch, std::string_view Vehicle, double Speed);

} // namespace switch_fork
