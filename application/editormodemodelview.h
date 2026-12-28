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
#include "application/editoruimodel.h"

#include <array>
#include <cstddef>
#include <future>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

class TAnimModel;

// eu07 -model: the model shown, the skins to put on it, the scan of the sceneries for more, how the camera goes round it
class ModelViewer
{
  public:
	struct CameraPose
	{
		glm::dvec3 position{0.0};
		glm::vec3 angle{0.0f}; // pitch, yaw, roll
	};
	explicit ModelViewer(editor_workspace &Workspace) : workspace{Workspace} {}
	// the model of the file alone at the origin, the field of work of the models open on it; nullptr when it couldn't be read
	TAnimModel *Open();
	// the skins found in the sceneries taken in. returns: where the camera is to be, framing the model once its box is known, then
	// turning slowly around it until the mouse is used
	std::optional<CameraPose> Update(double Delta);
	// the model shown and its skin, at the top of the inspector; false when the model couldn't be read, so that the inspector shows
	// nothing more of it
	bool Render();
	// the model was taken out of the scenery
	void Forget(TAnimModel const *Model)
	{
		if (view.model == Model)
			view.model = nullptr;
	}

  private:
	struct View
	{
		TAnimModel *model{nullptr};
		std::optional<eu07m_model_panel::facts> facts; // of the model as it was loaded
		std::vector<std::string> skins; // from textures, or from the folder of the textures of the model
		std::size_t skin{0};
		bool neutral{false}; // the grey put on for want of a skin
		std::future<std::vector<std::string>> scan;
		std::array<char, 256> own{};
		bool framed{false};
		bool orbit{true};
		glm::dvec3 centre{0.0};
		double distance{10.0};
		double turn{0.0};
		double shown{0.0}; // seconds since it was framed
		std::vector<std::string> problems; // the errors its loading logged
		bool failed{false}; // it couldn't be read at all
	};

	editor_workspace &workspace;
	View view;
};
