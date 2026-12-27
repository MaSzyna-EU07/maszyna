/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorRoad.hpp"

// the history of the editor as the tool of the roads uses it; apart from application/editortool.h, so that the other tools don't take
// the headers of the roads
class editor_road_history
{
  public:
	// the pieces, the junctions and the points of the roads changed, made or removed: one step of the history
	virtual void push_road_snapshot(editor_road::record Record) = 0;

  protected:
	~editor_road_history() = default;
};
