/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines in the scenery: what the nodes of the power lines (a line, world/powerline_node.h, and a pole,
// world/powerline_pole.h) share, so the scenery is saved with them the same way.

#include "scene/scenenode.h"

#include <string>
#include <vector>

#include <glm/glm.hpp>

class powerline_entry : public scene::basic_node
{
  public:
	using basic_node::basic_node;

	// the text of the entry, its points given from Offset: what a scenery file holding it in an origin block takes
	std::string TextAt(glm::dvec3 const &Offset) const;

	// removed in the editor; kept around so the removal can be undone
	bool EditorRemoved() const
	{
		return editorRemoved;
	}
	void SetEditorRemoved(bool const Removed)
	{
		editorRemoved = Removed;
	}

  protected:
	// what the points are given from while the entry is written (export_as_text_ of the nodes)
	glm::dvec3 const &ExportOffset() const
	{
		return exportOffset;
	}

  private:
	bool editorRemoved{false};
	mutable glm::dvec3 exportOffset{0.0}; // set by TextAt() for the time the entry is written // NOSONAR: the scenery is saved on one thread
};

// the lines and the poles of the scenery, for its saving
std::vector<powerline_entry *> PowerlineEntries();
