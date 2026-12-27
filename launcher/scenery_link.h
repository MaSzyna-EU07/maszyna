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

namespace ui
{

// what a link of a scenario (its line //$f) opens: the path of a document in the folder of the simulator, as it's named on the disk, or
// an address of a web page as given. empty for anything else
std::string link_target(std::string const &Link);

// opens the target of the link in the program the system has for it. false, told of in the log, when the
// link has no target or the system doesn't open it
bool open_link(std::string const &Link);

} // namespace ui
