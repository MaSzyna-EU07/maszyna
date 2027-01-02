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
#include "model/Texture.h"
#include "rendering/common/texturelevels.h"
#include "utilities/Classes.h"

#include <glm/glm.hpp>

#include <chrono>
#include <limits>
#include <optional>
#include <unordered_map>
#include <vector>

class material_manager;
struct opengl_material;
class TAnimModel;
class TModel3d;

namespace gfx
{
class geometrybank_manager;

// whether an instance within reach of the camera is to have its textures asked for again, by which they stay on the card
// (texture_bank::mark_as_needed()); the time of it is kept with the instance
bool textures_due(TAnimModel &Instance, std::chrono::seconds Interval = texture_bank::needed_interval);

// the textures of the models, for the reading ahead of textures and for keeping those of what is within reach of the camera
// a material whose textures are needed whole (texture_bank::mark_levels())
void MarkWhole(texture_bank &Textures, opengl_material const &Material);

class ModelTextures
{
  public:
	// the textures used by the materials of the submodels of Model, its replaceable skins excluded. gathered the first time
	std::vector<texture_handle> const &Of(TModel3d *Model, material_manager const &Materials);
	// tells how much of its textures Instance needs, seen from Camera, which comes closer by Approach at most until it's told again
	// (texture_bank::mark_levels()). returns: false when that isn't known, as the geometry of its model wasn't read yet
	bool MarkLevels(texture_bank &Textures, TAnimModel &Instance, material_manager const &Materials, geometrybank_manager const &Geometry, glm::dvec3 const &Camera, double Approach);
	// the same of the vehicles within Range of the camera, but for their cabs, which are needed whole
	void MarkVehicles(texture_bank &Textures, material_manager const &Materials, geometrybank_manager const &Geometry, glm::dvec3 const &Camera, double Range);
	// the textures of the models which not only the instances of the scenery and the vehicles draw are needed whole, wherever they are
	void MarkOthers(texture_bank &Textures, material_manager const &Materials);
	// keeps the textures of the vehicles within Range of the camera, and of the cabs which are loaded
	void KeepVehicles(texture_bank &Textures, material_manager const &Materials, glm::dvec3 const &Camera, double Range);

  private:
	// keeps the textures of Model, which may be none
	void keepModel(texture_bank &Textures, TModel3d *Model, material_manager const &Materials, glm::dvec3 const &Camera);

	// a material of a model (below zero: the replaceable skin of the number) and what a repeat of its textures takes on the model
	struct MaterialSpan
	{
		material_handle material{null_handle};
		TextureSpan span;
		// the box around the parts of the material, in the space of the model; it has none where one of them moves
		glm::vec3 low{std::numeric_limits<float>::max()};
		glm::vec3 high{std::numeric_limits<float>::lowest()};
		bool moves{false};

		// a part of the model with the Mesh put in its place by Transform
		void Add(MeshSpan const &Mesh, glm::mat4 const &Transform, bool Moves);
	};
	// where a model is seen from
	struct ModelView
	{
		float distance{0.f}; // of the nearest of the model, by the sphere around it
		float approach{0.f}; // how much closer the camera comes until the textures are told of again and read
		float scale{1.f}; // of the model
		// the camera in the space of the model and that space in the world, for the boxes of its parts; the sphere alone without it
		bool boxes{false};
		glm::vec3 camera{0.f};
		glm::mat3 placement{1.f};
	};
	// tells how much of the textures of Model with the replaceable Skins is needed. returns: false when that isn't known yet
	bool markModel(texture_bank &Textures, TModel3d *Model, material_data const &Skins, material_manager const &Materials, geometrybank_manager const &Geometry, ModelView const &View);
	// those of the submodels of Model; nullptr until all of its geometry was read once, and while too much was worked out in this frame
	std::vector<MaterialSpan> const *spansOf(TModel3d *Model, geometrybank_manager const &Geometry);
	// the same worked out; nothing until all of the geometry was read once
	static std::optional<std::vector<MaterialSpan>> gatherSpans(TModel3d &Model, geometrybank_manager const &Geometry);

	std::unordered_map<TModel3d const *, std::vector<texture_handle>> found;
	std::unordered_map<TModel3d const *, std::vector<MaterialSpan>> spans;
	std::chrono::steady_clock::time_point worked; // spansOf() began working out the ones of this while
};

} // namespace gfx
