/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/geometrybank.h"

#include <vector>

class gfx_renderer;

namespace gfx
{

// the geometry of the lines the editor draws over the scene (EditorOverlay), a chunk for each batch of them
class OverlayLines
{
  public:
	// brings it up to date with the lines. Banks: the geometry of Renderer, which makes the bank for them
	void Update(gfx_renderer &Renderer, geometrybank_manager &Banks);
	// the chunks by the batches; null for one which never had a point
	std::vector<geometry_handle> const &Chunks() const
	{
		return chunks;
	}

  private:
	geometrybank_handle bank{};
	std::vector<geometry_handle> chunks;
	unsigned int revision{0};
};

} // namespace gfx
