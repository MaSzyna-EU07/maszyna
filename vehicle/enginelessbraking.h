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

} // namespace engineless_braking
