/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the brakes of a vehicle whose engine doesn't run. the AI driver works the controls only with the engine on
// (TController::Update()), and a tractor whose engine had stalled at 18 km/h rolled on for over a minute with its driver
// asking for up to 6 m/s² and the brake off, into the car ahead (tractor_1.fiz in tomaszewo_roj44212, issue 980). a train
// was no better: with the voltage of the overhead line gone and the line breaker open, it passed a signal at stop at
// 70 km/h with the brake off. neither the brake pedal nor the driver's brake valve needs the engine
namespace engineless_braking {

// whether the driver works the brakes of a vehicle going at Velocity [km/h] though its engine doesn't run. Drives: it has
// orders to drive by, a train being only prepared has none yet. one standing is left with the brakes it stands on until the
// engine runs again: let off with the wish to go, it would roll down a slope
constexpr bool DriverBrakes(bool const Aidriver, bool const Drives, bool const Slipping, double const Velocity)
{
	// [km/h] slower than this a vehicle stands (EU07_AI_NOMOVEMENT)
	auto constexpr standing{0.05};
	return Aidriver && Drives && (false == Slipping) && (Velocity > standing);
}

// what the driver of a train without its engine looks at before letting the brake off
struct release_conditions {
	double main_reservoir{0.0}; // [bar]
	bool worked_by_air{true}; // false for a vehicle with a hand brake alone (BrakeSystem=Individual), which has no main reservoir
	bool electro_pneumatic{false}; // the brake worked by the wire: the pipe stays filled
	bool slow_brake{false}; // the brake set to G: a release takes the better part of a minute
	bool stop_ahead{false}; // the train is to stop at the next point
	double distance{0.0}; // [m] to that point
};

// whether the brake is kept once it is on. no compressor gives back the air a release takes from the main reservoir: an ET22
// with 25 loaded wagons braking and letting go down 5 per mille had less than 5 bar left after six minutes, and ran on
// past a signal at stop at 98 km/h. so the last of the air is not spent on a release: the train comes to a stand and waits.
// nor is a slow brake let off right before a stop, to be put on again too late to act. a brake not worked by air has none to
// save, and the empty reservoir of its vehicle would keep it on to a stand
constexpr bool KeepsBrake(release_conditions const &State)
{
	// [bar] the pipe is filled to 5 bar. filling it after a release takes about 0.8 bar with a heavy train, one application of
	// the electro-pneumatic brake of a multiple unit about 0.1
	auto const reserve{State.electro_pneumatic ? 5.3 : 6.0};
	// [m]
	auto constexpr last_stretch{100.0};
	return State.worked_by_air && ((State.main_reservoir < reserve) || (State.slow_brake && State.stop_ahead && (State.distance < last_stretch)));
}

} // namespace engineless_braking
