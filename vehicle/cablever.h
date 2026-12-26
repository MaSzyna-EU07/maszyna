/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "input/command.h"

class TGauge;

// a lever of the cab which can be taken by hand and moved (vr), with the command which sets it
struct cab_lever
{
	TGauge const *gauge{nullptr};
	// the values of the gauge at the ends of the lever, whole numbers when it has steps
	float low{0.f};
	float high{1.f};
	bool steps{false};
	// sets the lever, with the parameter Parameter() gives for a value of the gauge; released when the hand lets it go
	user_command command{user_command::none};
	// in place of it, the commands which take the lever a step up and down
	user_command up{user_command::none};
	user_command down{user_command::none};
	// the parameter at the value 0, and how fast it grows below and above it
	double centre{0.0};
	double below{1.0};
	double above{1.0};

	double Parameter(double const Value) const
	{
		return centre + Value * (Value < 0.0 ? below : above);
	}
};
