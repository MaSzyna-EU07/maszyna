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
// with the handles now: the present acceleration without the power, which the driver takes off in a moment, so at
// most the pull of the gradient; the braking lasts, as no brake changes what it does at once
double LastingAcceleration(double acceleration, double gravity);

// time [s] an electro-pneumatic or electric brake takes to act again: the electro-pneumatic brake of an EN57 builds
// 90 per cent of a step of its cylinder pressure in 1.0 to 1.9 s
inline constexpr double quickBrakeResponseTime{2.0};

// time [s] over which the lasting acceleration counts, of the horizon [s] the brake takes to respond: all of it with a
// pneumatic brake, which takes that long to change what it does; an electro-pneumatic or electric brake acts again
// within quickBrakeResponseTime. counted any longer, the braking such a brake holds the speed with shows the train as
// falling well short, and the pull of the gradient, with the brake off, as running well past: the first made the AI
// release and take power again every half second, the second moved the speed held down by as much
double LastingTime(double horizon, bool pneumaticBrake);

// time [s] the power takes to come off once the driver asks for none, with a controller that runs the power down
// rather than setting it: the delay before it acts [s], then power (the share of full power applied, 0 to 1) at
// rampRate [1/s]. none applied, or no rate known, it comes off after the delay
double HandOffTime(double power, double rampRate, double delay);

// what is left [s] of the delay [s] before the controller acts: none of it has passed while the controller still
// stands at a power position, as it starts once the controller is moved; moved already, the time since then
// [s] has passed
double RemainingDelay(double delay, double sinceSwitch, bool switched);

// speed [km/h] the train is forecast to have once the brake has responded: the lasting acceleration [m/s2] over
// lastingTime [s], and what the power adds to it (the present acceleration above the lasting one) for as long as the
// power takes to come off, handOff [s], but no longer than the brake takes to respond, horizon [s]
double ForecastSpeed(double velocity, double acceleration, double lastingAcceleration, double lastingTime, double horizon,
	double handOff);

} // namespace downhill_hold
