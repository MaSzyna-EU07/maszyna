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
// the model of the pole (PoleModel()) as an instance of a model of its own, named as the pole is, so a lights event
// naming the pole switches its luminaires. The instance belongs to the pole: it isn't saved nor edited by itself.

#include "utilities/Names.h"
#include "world/powerline_entry.h"
#include "world/powerline_poleentry.h"

#include <string>

class cParser;
class TAnimModel;

// the file of the model of the pole, in models/, made from the catalogue of the game data (data/powerline_catalog.txt)
// into models/generated/powerline/ when it isn't there yet; the same pole asked for again in a session is the same file
// at once. Empty, and Error set, when the pole can't be made
std::string PoleModel(powerline::PoleSpec const &Spec, std::string &Error);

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
	// replaces the pole; Show() puts the new definition on its model
	void Define(powerline::PoleEntry const &Pole);
	// shows the model of the pole as the pole is defined: makes the instance the first time, refits it after Define().
	// The instance is named as the pole, so that a lights event naming the pole switches its lamps. It's made as the pole
	// is read, before the events of the scenery look for their targets, and it lives as long as the pole does
	void Show();
	// hides the instance; it isn't deleted, so the events bound to it keep their target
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
	bool fileOfModel();
	void makeInstance();
	void refitInstance();

	powerline::PoleEntry entry;
	std::string modelFile; // in models/, the one PoleModel() gives for the entry
	TAnimModel *model{nullptr};
};

// the poles show their models as they're read (state_serializer::deserialize_node), so the table needs nothing more
class powerpole_table : public basic_table<powerpole_node>
{
};
