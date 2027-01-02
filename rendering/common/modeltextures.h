/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "interfaces/ITexture.h"

#include <glm/glm.hpp>

#include <unordered_map>
#include <vector>

class material_manager;
class texture_bank;
class TAnimModel;
class TModel3d;

namespace gfx
{

// whether an instance within reach of the camera is to have its textures asked for again, by which they stay on the card
// (texture_bank::mark_as_needed()); the time of it is kept with the instance
bool textures_due(TAnimModel &Instance);

// the textures of the models, for the reading ahead of textures and for keeping those of what is within reach of the camera
class ModelTextures
{
  public:
	// the textures used by the materials of the submodels of Model, its replaceable skins excluded. gathered the first time
	std::vector<texture_handle> const &Of(TModel3d *Model, material_manager const &Materials);
	// keeps the textures of the vehicles within Range of the camera, and of the cabs which are loaded
	void KeepVehicles(texture_bank &Textures, material_manager const &Materials, glm::dvec3 const &Camera, double Range);

  private:
	// keeps the textures of Model, which may be none
	void keepModel(texture_bank &Textures, TModel3d *Model, material_manager const &Materials, glm::dvec3 const &Camera);

	std::unordered_map<TModel3d const *, std::vector<texture_handle>> found;
};

} // namespace gfx
