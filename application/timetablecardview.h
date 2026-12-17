/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/timetablecard.h"

#include <glm/glm.hpp>

#include <optional>

// draws the card of a timetable into the current window of the interface: its header in place, the rest scrolled. the card
// is as wide as the window, so making the window wider makes it larger
class TimetableCardView {
  public:
	// Station is the one the train makes for or stands at, from 1; its row is marked, with the color of the state the train
	// is in there if there is one, and the rows before it are dimmed
	void Render(timetable::Card const &Card, int Station, std::optional<glm::vec3> const &Statecolor);

  private:
	// what the view was scrolled to last: the next station scrolls it on, the player can scroll it in the meantime
	timetable::Card const *shownCard{nullptr};
	int shownStation{-1};
};
