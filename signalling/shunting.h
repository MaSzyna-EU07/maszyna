/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// shunting in words that belong to no country. a shunting movement needs two things: the permission of the one who sets
// the route (the signalman: a shunting signal, by hand or by radio) and the order of the one who leads the shunting (the
// shunting leader: by hand, by radio). the rules of the infrastructure manager (signalling/shuntingrules.h) give the speed,
// what may roll off on its own and what lets a movement onto the line. docs/signalling.md describes the model

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "signalling/indication.h"

namespace signalling {

// how a permission was given
enum class PermissionSource
{
	signal, // a shunting signal at proceed (Ie-1 Ms2, M2, Z2)
	hand, // an authorised worker by a hand signal, past a signal that can't show it (Ie-1 § 8 ust. 5)
	radio // by radio or telephone
};

// where a shunting permission ends (Ir-9 § 10 ust. 13, 14, § 15 ust. 4, 8)
enum class LimitKind
{
	signal, // the next signal valid for the movement
	clearancePoint, // the clearance marker of converging tracks (Ie-1 W17), or the joint before the points without a signal
	derailer, // the derailer of the next signalling area
	shuntingLimit, // the shunting limit board (Ie-1 W5), or the last points towards the line where there is none
	lineKilometre // a kilometre of the line the permission names, at most the next block post or automatic block signal
};

struct ShuntLimit
{
	LimitKind kind{LimitKind::signal};
	double place{0.0}; // [m] along the route of the movement

	friend bool operator==(ShuntLimit const &, ShuntLimit const &) = default;
};

// what a permission onto the line past the shunting limit needs (Ir-1 § 12 ust. 4, 5, Ir-9 § 15 ust. 4, 5)
enum class LineAccess
{
	none, // the movement stays in the station
	oral, // the oral permission of the dispatcher
	writtenOrder // a written order naming the track, the kilometre, the time of return and the signal to return at
};

// the track of the line the movement goes onto
enum class LineTrack
{
	single, // of a single track line
	againstDirection, // of a double or multiple track line, against its usual direction
	withDirectionBothWays, // in its usual direction, worked both ways
	withDirectionOneWay // in its usual direction, worked one way only
};

// the permission onto the line
struct LinePermission
{
	int track{0}; // the number of the track of the line
	double kilometre{0.0}; // the furthest kilometre
	int returnBy{0}; // [min] of the day, the latest return
	std::string returnSignal; // the signal of the system that lets the movement back in (Ie-1 Ms2, Sz)

	friend bool operator==(LinePermission const &, LinePermission const &) = default;
};

// the permission of the signalman for one shunting movement
struct ShuntPermission
{
	PermissionSource source{PermissionSource::signal};
	ShuntLimit limit;
	// for one route, given anew for each (Ir-9 § 10 ust. 16); not, for the sorting agreed with the points worker where the
	// points aren't locked in the route (§ 10 ust. 17)
	bool singleRoute{true};
	// without a shunting crew the permission of the signalman is the order to move too (Ir-9 § 6 ust. 2, § 10 ust. 8, 28)
	bool withoutCrew{false};
	std::optional<LinePermission> line;
	std::optional<int> validUntil; // [min] of the day the dispatcher allowed the shunting on a main track until (§ 15 ust. 7)

	friend bool operator==(ShuntPermission const &, ShuntPermission const &) = default;
};

// what the shunting leader orders, by hand, by whistle or by radio
enum class ShuntOrder
{
	towardsGiver, // move towards the one giving the order (Ie-1 Rm1)
	awayFromGiver, // move away from them (Ie-1 Rm2)
	slowDown, // Ie-1 Rm3
	stop, // Ie-1 Rm4, the signalman's or anyone's order to stop as well
	release, // fling the uncoupled wagons off: stop, so they roll on (Ie-1 Rm5)
	pressUp // press on the vehicles to couple or uncouple them (Ie-1 Rm6)
};

// a shunting movement may start: a permission covers it and an order bids it, or the permission comes without a crew
// (Ir-9 § 10 ust. 1, 15, 28). an order to stop or to slow down needs no permission and is obeyed whoever gives it (§ 9 ust. 6)
bool MayMove(std::optional<ShuntPermission> const &Permission, std::optional<ShuntOrder> const &Order);

// the shunting counts as broken off for a train to come, when the vehicles are off its route, stopped where they don't
// endanger it, the signals forbid the shunting, and the shunting leader reported it (Ir-1 § 12 ust. 2, Ir-9 § 15 ust. 2)
struct ShuntingBreak
{
	bool offTrainRoute{false};
	bool stoppedSafely{false};
	bool signalsForbid{false};
	bool reported{false};

	bool Done() const { return offTrainRoute && stoppedSafely && signalsForbid && reported; }
};

// a cut: a wagon or a group of wagons uncoupled to roll off a hump or to be flung, one line of the cut list (Ir-9 annex 1)
struct Cut
{
	int wagons{0};
	int loaded{0}; // of the wagons
	int handBrakes{0}; // the hand brakes to be manned
	bool twoSkids{false}; // to be braked with two skids
	bool noRelease{false}; // not to be rolled off or flung
	bool offBeforeCrest{false}; // not to go over the hump at all: out of the train before its crest
	bool longWagon{false}; // a long wagon: the points of the hump set by hand
	int grossTonnes{0};
	std::optional<int> track; // the sorting track it runs to; none for one taken out before the crest

	friend bool operator==(Cut const &, Cut const &) = default;
};

// a vehicle of a cut, as far as the rules of rolling it off care
struct CutVehicle
{
	bool passengers{false}; // with passengers, or a coach of a passenger train (Ir-9 § 11 ust. 8 pkt 1, 11)
	bool special{false}; // a saloon, measuring, crane, track machine, snow plough and the like (pkt 2, 7)
	bool inactiveTraction{false}; // pkt 3
	int grossTonnes{0};
	bool outOfGauge{false}; // the vehicle or its load (pkt 4, 5)
	bool heavyPiece{false}; // a load of over 60 t in one piece, or containers of 6 m and more (pkt 5)
	bool heatedOrDamaged{false}; // a heating van, a wagon with a fire, or one not fit to run on its wheels (pkt 6)
	bool loadAcrossWagons{false}; // a long load lying on two wagons or more without bolsters (pkt 8)
	bool noReleaseMark{false}; // the shunting mark forbidding flinging and the hump (RID 15, pkt 9)
	bool cautionMark{false}; // the shunting mark "shunt with care" (RID 13, ust. 9)
};

// where a cut rolls to
struct ReleaseTarget
{
	bool towardsUnprotectedTrainRoute{false}; // a train route without protecting points or derailer
	bool peopleWorking{false};
	double gradient{0.0}; // [‰] falling in the direction of the roll
	bool siding{false}; // a siding track, which may lie on 3.5 ‰ either way
	bool shortSandDrag{false}; // a sand drag shorter than 100 m
	bool repairTrack{false};
	bool loadingTrack{false};
	bool turntableOrBuilding{false}; // towards a turntable, a traverser, a weighbridge, a building or a gate
	bool unprotectedCrossing{false}; // over a level crossing without barriers or a road traffic guard
};

// may a cut be flung or rolled off a hump
enum class ReleaseVerdict
{
	allowed,
	braked, // only braked by a hand brake, or else by two skids
	forbidden
};

// the way the wagons go off on their own
enum class ReleaseWay
{
	fling, // flung off a moving shunting train
	hump // rolled off a hump
};

// a shunting movement, as far as the rules of its speed care
struct Movement
{
	bool pushing{false}; // the vehicles go ahead of the traction
	bool freeTrack{false}; // a light engine or a pulled train on a free track, the driver told so
	bool overPoints{false};
	bool unprotectedCrossing{false};
	bool passengers{false};
	bool steepMainTrack{false}; // a main track falling more than 2.5 ‰ with the traction not at its lower end
	bool precededOnFoot{false}; // pushed with a worker walking ahead
	bool approachingStanding{false}; // coming up to standing vehicles, to couple
	bool behindTrain{false}; // following a train sent onto the line
	bool roadVehicle{false}; // moved by a road vehicle
	bool mechanical{false}; // moved by a winch, a traverser or the like
	std::optional<Hump> hump; // what the hump disc bids
	std::optional<int> localLimit; // [km/h] the lower speed the rules of the station set
};

// a step of the work of shunting given to one driver, in place of the numbers of the commands `Shunt v1 v2` and
// `Loose_shunt v1 v2` and of the timetable tricks (docs/signalling.md)
enum class ShuntStepKind
{
	couple, // couple to the vehicles ahead, with the couplings given
	uncouple, // uncouple, keeping the vehicles given at the engine; with nothing coupled, stand where it is
	reverse, // change the direction of the movement
	move, // move by the permission given, up to its limit
	wait, // stand until a permission is given to this driver
	release, // fling or roll off the cuts of the list
	becomeTrain // the shunting ends, the driver goes on as a train; loose, as a banking engine
};

struct ShuntStep
{
	ShuntStepKind kind{ShuntStepKind::wait};
	int couplings{0}; // couple: the bits of the couplings, as `CouplingSet` (physics/vehicletypes.h)
	int keep{0}; // uncouple: the vehicles kept at the engine
	bool pushing{false}; // move: the vehicles go ahead of the engine
	bool loose{false}; // the pushed vehicles go uncoupled, their brakes released (`Loose_shunt`)
	std::optional<ShuntPermission> permission; // move: how far
	std::vector<Cut> cuts; // release

	friend bool operator==(ShuntStep const &, ShuntStep const &) = default;
};

// the steps the command `Shunt v1 v2` (or `Loose_shunt`) of a scenery or a script gives a driver today, read as
// TController::putCommandShunt does: v2 the couplings to couple with (negative: reverse after it), v1 the vehicles to keep
// (-1 all and go, -2 all and wait, -3 all, wait and become a train)
std::vector<ShuntStep> LegacyShunt(double Vehicles, double Couplings, bool Loose);

} // namespace signalling
