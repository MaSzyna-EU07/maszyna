/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// downhill, the AI holds its speed below the limit from the speed it forecasts the train to have once the brake
// has responded (TController::adjust_desired_speed_for_current_speed)
namespace downhill_hold {

// acceleration [m/s2] along the track, positive downhill, that lasts while the brake responds, whatever is done
// with the handles now. the power is no part of it. with a pneumatic brake the braking is, as the brake takes long
// to release; an electro-pneumatic or electric brake lets go as quickly as the power, and what lasts with it is the
// pull of the gradient
double LastingAcceleration(double acceleration, double gravity, bool pneumaticBrake);

// time [s] the power takes to come off once the driver asks for none, with a controller that runs the power down
// rather than setting it: the delay before it acts [s], then power (the share of full power applied, 0 to 1) at
// rampRate [1/s]. none applied, or no rate known, it comes off after the delay
double HandOffTime(double power, double rampRate, double delay);

// speed [km/h] the train is forecast to have after horizon [s]: the lasting acceleration [m/s2] all the time, and
// what the power adds to it (the present acceleration above the lasting one) for as long as the power takes to come
// off, handOff [s]
double ForecastSpeed(double velocity, double acceleration, double lastingAcceleration, double horizon, double handOff);

} // namespace downhill_hold
