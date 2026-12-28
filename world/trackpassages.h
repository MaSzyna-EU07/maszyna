/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// what the vehicles going over a track leave on it, for TTrack and the snapshots of the simulation

// the snow on the track (TTrack::snow_at()): the snow brought (snow_cover::brought()) when the track was last cleared all along, and
// when the passage going on cleared the stretch from..to of it; that passage goes on while vehicles keep going over it
struct track_snow {
	double before{0.0};
	double now{0.0};
	double from{1.0};
	double to{0.0};
	double touched{-1.0e9}; // s of the time of the simulation

	bool operator==(track_snow const &) const = default;
};

// the wheels over the track (TTrack::since_wheels()): when they last went all along it, and when the passage going on went over the
// stretch from..to of it, s of the time of the simulation (negative: never)
struct track_wheels {
	double whole{-1.0};
	double from{1.0};
	double to{0.0};
	double touched{-1.0};

	bool operator==(track_wheels const &) const = default;
};
