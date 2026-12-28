/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editortool.h"

#include <string>
#include <vector>

// the tracks whose names have letters outside of ASCII, listed once the scenery is opened for editing and in a window of their
// own: nothing is renamed, the names the scenery has go on working as they did; the editor gives no new name outside of ASCII
class TrackNameList final : public editor_tool
{
  public:
	explicit TrackNameList(editor_workspace const &Workspace) : workspace{Workspace} {}
	// the list made anew; Report: told in the log and in the status bar too
	void Check(bool Report);
	void render_windows() override;
	bool IsOpen() const { return shown; }
	void Toggle() { shown = !shown; }

  private:
	struct Entry
	{
		std::string name; // as it reads (UTF-8)
		std::string ascii; // the name without the letters outside of ASCII
		bool clash{false}; // another path has that name already, or another name gives the same
		bool include{false}; // given by a parameter of an include, which names more than the track with it
		bool written{true}; // in a file the editor writes
	};

	editor_workspace const &workspace;
	std::vector<Entry> names;
	bool shown{false};
};
