/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace physics {
struct PipeLock;
}

// a standing train starts only with its brakes charged, as a driver checks before setting off: the brake pipe and the
// auxiliary reservoir of every vehicle with a working brake close to the working pressure. released alone isn't enough:
// a train prepared from cold is released at once, its pipe still filling, and has no air to brake with
// (TController::PrepareEngine(), TController::determine_consist_state())
namespace brake_charge {

// [bar] below the working pressure the pipe and the reservoir count as charged: 4.5 of 5.0. the last wagon of a long
// train stays at about 4.6-4.7 for good, from what leaks along the pipe
constexpr auto margin{0.5};
// below this the pipe counts as near empty (after an emergency application): the next start waits for the charge
// whatever came before. well below what a service application leaves: the AI stops at a station with the handle past
// the full service position, the pipe at 3.0-3.5 bar, and wagons coupled from cold come with about 3 bar. waiting there
// only delays the train, and the scenery sets the routes of the others later (calkowo_v2_osoba_jar_poranek, l053_poranek)
auto const empty_level{2.5}; // [bar]
// a charge that rises by less than this in stall_time has stopped (a leak, a hose not connected, a pipe cock shut): the
// train goes all the same, rather than stand for good
auto const stall_gain{0.02}; // [bar]
auto const stall_time{60.0}; // [s]
// standing, the locomotive brake alone has to give this multiple of the grade force to hold the train while it charges
auto const holding_force{1.1};
// the share of a locomotive's weight its brake can hold the train with at most: what the wheels pass on to the rails,
// taken low (a wet rail). the force of the brake blocks alone is several times that
auto const adhesion{0.25};
// [bar] how far below the working pressure the pipe is at a full service application: with the train brake applied the
// train charges to what the head of the pipe has, but a pipe below this (emptied, or just being filled) is no charge
auto const service_drop{1.5};

struct state {
	double best{-1.0}; // the highest charge seen while it still rose [bar], -1 before the first look
	double best_time{0.0}; // when it was seen [s]
	bool stalled{false}; // the charge stopped rising short of charged
	// the train was let go: it stays so until the driver clears this, when the train is to stand again. otherwise a
	// charge rising again as the train starts (the pipe refilling behind the release) would stop it at a crawl
	bool going{false};
};

// Level: the lowest pressure of the brake pipes and auxiliary reservoirs among the vehicles with a working brake [bar];
// Reference: the pressure they charge to [bar]; Time: now [s]; Supplied: there is air to charge with (the engine
// prepared, the main reservoir above the reference): without it the charge can't rise, and that isn't a stall.
// true once the train may start, and from then on
bool charged(state &State, double Level, double Reference, double Time, bool Supplied = true);

// what the locomotive brake of a vehicle holds with at full application [N]: the force of its brake blocks (Blockforce),
// but no more than its wheels pass on to the rails, the adhesion share of its Weight [N]
double locomotive_brake_force(double Blockforce, double Weight);

// whether the locomotive brake, Locomotivebrakeforce at full application [N], holds the standing train against its
// Gradeforce [N] on its own; when it doesn't, the train brake is applied lightly while the train charges
bool locomotive_brake_holds(double Locomotivebrakeforce, double Gradeforce);

// the pressure the train is to be charged to [bar]: the working pressure with the train brake released; with it applied
// what the head of the pipe has (Headpipe), as the reservoirs get no more, though no less than a full service
// application leaves, or a pipe emptied by an emergency application would count as charged at once
double reference(double Headpipe, double Working, bool Trainbrakeapplied);

// whether a light application of the train brake (Position, up to the first service position) stays on: the train
// stands on it while it charges (Hold), the locomotive brake not holding it alone
bool holds_application(bool Hold, bool Charged, bool Standing, double Position);

// whether a release of the brakes waits for the charge: standing, a train not charged yet keeps its locomotive brake
// on. the train brake (Trainbrakeapplied) may come off all the same: released, it fills the pipe, which is what charges
// the train. the hint a human driver gets to release the brakes waits with it (driver_hint::waitbrakecharge instead)
bool release_waits(bool Charged, bool Standing, bool Trainbrakeapplied);

// whether the handle of the driver's valve stays in the charging position (Position) till the locked brake pipe is unlocked: only
// the handle there unlocks it, no button (Button) and not the running position (Running), as in the 6Dg. what the control
// reservoirs hold from before the pipe was emptied is no charge of the pipe then. Unlockposition: the highest position which
// unlocks the pipe (HandlePipeUnlockPos)
bool holds_unlocking(bool Locked, bool Button, double Position, double Unlockposition, double Running);

// what the driver does as the brake pipe is locked
struct intent {
	double acceleration{0.0}; // asked for [m/s2]
	bool standing{false};
	bool charging{false}; // the train charges before its start
};
// whether the driver presses the button which unlocks the brake pipe (Lock), once it's locked: asking for an acceleration,
// or standing to charge before the start or with a pipe only the button fills
bool presses_unlocking(physics::PipeLock const &Lock, intent const &Intent);

} // namespace brake_charge
