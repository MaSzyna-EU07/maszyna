/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "model/eu07m/eu07m_model.h"

#include <cstdint>
#include <string>
#include <vector>

class TAnimModel;
namespace scene
{
class basic_node;
}

// the window of the EU07M model of the scenery instance selected in the editor: the tree of its nodes with their components, the fields
// of the common components to edit and save to the file, and the clips and the channels of the model to try on the instance. the
// geometry, the mapping and the materials aren't edited here
class eu07m_model_panel
{
  public:
	// shown while the selected node is a model instance loaded from an EU07M file
	void render(scene::basic_node *Node);

  private:
	bool load(TAnimModel &Instance);
	void render_file();
	void render_node(std::uint32_t Index);
	void render_component(std::uint32_t Index);
	void render_model_components();
	void render_clips(TAnimModel &Instance);
	void render_channels(TAnimModel &Instance);
	void save();

	bool m_open{true};
	TAnimModel const *m_instance{nullptr};
	std::string m_path; // of the .eu07m file, empty when the model has none
	eu07m::model m_model;
	bool m_dirty{false};
	std::string m_message;
	std::vector<float> m_cliptimes; // the times the clips are held at, seconds
	std::vector<float> m_channels; // the values the channels were set to
};
