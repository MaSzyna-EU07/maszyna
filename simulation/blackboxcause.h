/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/derailment.h"
#include "vehicle/blackbox.h"
#include "vehicle/derailmotion.h"

#include <cstdint>

// the general cause of a derailment record of the black box (docs/blackbox_doc.md, 0x38), one of blackbox::derailment_causes
namespace blackbox
{

// the cause of the motion off the track closest to what derailed the vehicle: a buckle as the vehicle went
inline std::uint8_t cause_of(derailment::reason const Reason, derailment::outcome const Outcome)
{
	switch (Reason)
	{
	case derailment::reason::overturned:
		return derailment_causes::overturned;
	case derailment::reason::buckle:
		return Outcome == derailment::outcome::overturned ? derailment_causes::overturned : derailment_causes::flange_climbed;
	case derailment::reason::end_of_track:
		return derailment_causes::end_of_track;
	case derailment::reason::pulled_off:
		return derailment_causes::pulled_off;
	case derailment::reason::collision:
	case derailment::reason::overriding:
	case derailment::reason::pushed_off:
	case derailment::reason::flank_collision:
	case derailment::reason::road_collision:
		return derailment_causes::collision;
	default:
		return derailment_causes::flange_climbed;
	}
}

// of a vehicle moving off the track. Reason: what derailed it, a vehicle hit from the side moves as one pulled off
// (physics::Vehicle::DerailFlank())
inline std::uint8_t cause_of(derail_motion::cause const Cause, derailment::reason const Reason)
{
	switch (Cause)
	{
	case derail_motion::cause::overturned:
		return derailment_causes::overturned;
	case derail_motion::cause::end_of_track:
		return derailment_causes::end_of_track;
	case derail_motion::cause::pulled_off:
		return Reason == derailment::reason::flank_collision ? derailment_causes::collision : derailment_causes::pulled_off;
	case derail_motion::cause::collision:
	case derail_motion::cause::road:
		return derailment_causes::collision;
	default:
		return derailment_causes::flange_climbed;
	}
}

} // namespace blackbox
