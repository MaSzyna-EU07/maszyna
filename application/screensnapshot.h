/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/phoneserver.h"
#include "application/screenislands.h"
#include "vehicle/Train.h"

#include <cstdint>
#include <string>
#include <vector>

// the screens of the cab of the player, as the phones are given them. read from the game on the main thread
namespace screen_snapshot
{

// one monitor: the part of the image of a screen of the cab which it shows
struct Monitor
{
	std::string name;
	TTrain::shared_screen source;
	screen_islands::Part part;
};

// the monitors of the occupied cab
class Monitors
{
  public:
	// looks at the cab again. the meshes are read only when its screens have changed
	std::vector<Monitor> const &Current();

  private:
	std::vector<Monitor> monitors;
	std::vector<std::pair<void const *, void const *>> seen;
};

// their names as a json list; a monitor is told apart by its place on it
std::string List(std::vector<Monitor> const &monitors);
// the image the monitor shows now. false when it has none newer than serial, which is updated
bool Copy(Monitor const &monitor, std::uint64_t &serial, ScreenImage &image);
// a jpeg file of the image; touches nothing of the game, so any thread may call it
std::string Jpeg(ScreenImage const &image);

} // namespace screen_snapshot
