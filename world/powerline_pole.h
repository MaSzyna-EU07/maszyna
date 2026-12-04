/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines in the scenery: a pole (world/powerline_poleentry.h for its entry) as a node of the scene. The node shows
// the model the editor made of the pole as an instance of a model of its own, named as the pole is, so a lights event
// naming the pole switches its luminaires. The instance belongs to the pole: it isn't saved nor edited by itself.

#include "utilities/Names.h"
#include "world/powerline_entry.h"
#include "world/powerline_poleentry.h"

#include <string>

class cParser;
class TAnimModel;

class powerpole_node : public powerline_entry
{
  public:
	explicit powerpole_node(scene::node_data const &Nodedata);

	// restores content of the node from provided input stream; reads up to and including the closing statement.
	// false when the entry is broken, its reason in the log
	bool ImportFrom(cParser &Input, glm::dvec3 const &Offset);
	powerline::PoleEntry const &Definition() const
	{
		return entry;
	}
	// replaces the pole; its model is shown anew
	void Define(powerline::PoleEntry const &Pole);
	// shows the model of the pole, or takes it away
	void Show();
	void Hide();
	TAnimModel *Model() const
	{
		return model;
	}

  private:
	float radius_() const override;
	void serialize_(std::ostream &Output) const override;
	void deserialize_(std::istream &Input) override;
	void export_as_text_(std::ostream &Output) const override;

	powerline::PoleEntry entry;
	TAnimModel *model{nullptr};
};

class powerpole_table : public basic_table<powerpole_node>
{
  public:
	// shows the models of the poles
	void CreateGeometry();
};
