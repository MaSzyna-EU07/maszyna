/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

#include "utilities/utilities.h"

// whether a submodel of the name is a place smoke comes from: smokesource_..., in any case, as the file of the smoke is looked for
// by the name in lower case (particle_manager::find())
inline bool NamesSmokeSource(std::string const &name) {
	return ToLower(name).starts_with("smokesource_");
}
