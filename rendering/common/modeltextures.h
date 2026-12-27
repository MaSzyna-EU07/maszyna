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
class TModel3d;

namespace gfx
{

// the textures of the models, for the reading ahead of textures (gfx.textures.streaming) and the release of those used only far away
class ModelTextures
{
  public:
	// the textures used by the materials of the submodels of Model, its replaceable skins excluded. gathered the first time
	std::vector<texture_handle> const &Of(TModel3d *Model, material_manager const &Materials);
	// lets go of the textures of Textures used only by vehicles farther than gfx.textures.releasedistance times Range, the draw range,
	// from Camera
	void ReleaseFar(texture_bank &Textures, material_manager const &Materials, glm::dvec3 const &Camera, float Range);

  private:
	// keeps the textures of Model, which may be none, from the release, or with Needed false leaves them to it
	void markModel(texture_bank &Textures, TModel3d *Model, material_manager const &Materials, bool Needed);

	std::unordered_map<TModel3d const *, std::vector<texture_handle>> found;
};

} // namespace gfx
