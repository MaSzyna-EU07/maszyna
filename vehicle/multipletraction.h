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
class Vehicle;
}

// what the AI driver looks after on every engine driven from its cab, the ones coupled by the control cable too, which may be
// of another kind than the one it drives from
namespace multiple_traction {

// whether every engine fed from the overhead wire goes on without it, once the driver has turned the traction selector to the
// genset: with a genset of its own which can run, or by the high voltage line from the genset of the Controlled one. the
// line breaker of any other stays open, and the train with it
bool runs_on_genset(physics::Vehicle const &Controlled);

// the drives of the induction motors before the driver asks for power: the shunting mode (ShuntVmax) left on by a player is
// switched off, as a train gets nowhere in it. true: the traction of one, cut off over a speed, comes back only for a controller
// at zero (TractionCutZero)
bool drives_wait_for_zero(physics::Vehicle &Controlled);

} // namespace multiple_traction
