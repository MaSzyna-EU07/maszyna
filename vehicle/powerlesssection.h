/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// a section of the line a train runs without power on (the attribute overhead of the tracks, between the indicators We8 and We9, or
// We2 and We3 with the pantographs down), seen by the AI ahead: a driver shuts off the current before the indicator, not at it
namespace powerless_section {

// in the order of what they ask for, the least first
enum class Running {
	usual,
	coasting, // no current taken
	lowered // nor are the pantographs up
};

// what the attribute overhead of a track asks for: below zero nothing, zero no current, above it the pantographs down too
Running AskedBy( float Overhead );

// how the train is to run already, its head Distance [m] ahead of a section which asks for Section, or on it (0), at Speed [km/h]
Running Before( Running Section, double Distance, double Speed );

} // namespace powerless_section
