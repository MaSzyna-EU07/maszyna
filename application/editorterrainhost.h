/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorTerrain.hpp"

#include <cstdint>

#include <glm/glm.hpp>

// what the tools of the terrain ask of the editor; apart from application/editortool.h, so that the other tools don't take the headers
// of the terrain
class editor_terrain_host
{
  public:
	// of the chunks made, shared with the terrain model and the grade lines
	struct ChunkSettings
	{
		float &spacing; // m between the points of the grid
		float &baseheight; // m, where there's no ground
		int &around; // along a side, around the camera
	};
	virtual ChunkSettings chunk_settings() = 0;
	virtual bool ensure_terrain() = 0;
	virtual bool add_chunk_from_ground(heightmap::chunk_key const &Key, float const Spacing, std::uint16_t const Layer = 0) = 0;
	virtual void forget_ground_in(glm::dvec2 const &Min, glm::dvec2 const &Max) = 0;
	virtual bool cursor_on_ground(glm::dvec3 &World) = 0;
	virtual void render_terrain_conversion() = 0;
	// the model selected, taken in as terrain
	virtual bool can_capture_terrain() const = 0;
	virtual void capture_terrain() = 0;

  protected:
	~editor_terrain_host() = default;
};
