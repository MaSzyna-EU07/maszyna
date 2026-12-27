/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/lowvoltage.h"

// the two-state heating switch of the cab (trainheating_sw:)
namespace heating_switch {

// whether the switch is shown on when a cab is entered: as it was switched, not whether the heating has power. with the line
// voltage gone, or the pantographs down, the switch stays on
inline bool shown_on(physics::TrainHeating const &Heating) { return Heating.IsAllowed(); }

} // namespace heating_switch
