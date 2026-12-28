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
#include <optional>

// what the player set in the cab and the vehicle knows nothing of: a simulation snapshot keeps it (TTrain::CabState())
struct cab_state {
	struct light {
		bool on{false};
		bool dimmed{false};

		bool operator==(light const &) const = default;
	};

	std::array<light, 3> lights; // of the engine room, the front cab and the rear one
	bool instruments{false};
	bool desk{false};
	bool timetable{false};
	float radio_volume{0.f}; // 0 to 1
	// the broadcast receiver
	bool fm_power{false};
	float fm_volume{0.f}; // 0 to 1
	std::optional<float> fm_dial; // 0 to 100, over the whole band; none until its knob is set for the first time

	bool operator==(cab_state const &) const = default;
};
