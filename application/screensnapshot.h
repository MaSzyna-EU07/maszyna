/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/screenislands.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

struct python_rt;
class script_screen;
class TModel3d;

// the screens of the cab of the player, as the phones are given them. read from the game on the main thread
namespace screen_snapshot
{

// one monitor: the part of the image of a screen of the cab which it shows. it doesn't keep the screen: the queue of the script
// screens takes one still held for the same screen of the next cab
struct Monitor
{
	std::string name;
	std::weak_ptr<python_rt> python;
	std::weak_ptr<script_screen> script;
	std::weak_ptr<std::vector<glm::vec2>> touches;
	screen_islands::Part part;
	// the cab it is in and the material which shows the image. only good until the cab changes: for one just got from Current()
	TModel3d const *model{nullptr};
	int material{0};
	// the display of a radiotelephone
	bool radio{false};
};

// the monitors of the occupied cab
class Monitors
{
  public:
	// looks at the cab again. the meshes are read only when its screens have changed
	std::vector<Monitor> const &Current();
	// changes when Current() finds other screens, those of another cab with the same names too
	int Generation() const { return generation; }

  private:
	std::vector<Monitor> monitors;
	// the lists of touches of the screens: every load of a cab makes new ones
	std::vector<std::weak_ptr<std::vector<glm::vec2>>> seen;
	int generation{0};
};

// makes a jpeg file of the image the monitor shows now; touches nothing of the game, so any thread may call it. empty when there
// is no image newer than serial, which is updated
std::function<std::string()> Take(Monitor const &monitor, std::uint64_t &serial);
// a click on the monitor, 0 to 1 from its top left corner: the control of the cab which lies over the image there is clicked, or
// the script is told of it when there is none
void Touch(Monitor const &monitor, float x, float y);

} // namespace screen_snapshot
