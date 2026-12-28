/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/overlaylines.h"

#include "rendering/editoroverlay.h"
#include "rendering/renderer.h"

void gfx::OverlayLines::Update(gfx_renderer &Renderer, geometrybank_manager &Banks)
{
	if (revision == EditorOverlay().revision)
	{
		return;
	}
	revision = EditorOverlay().revision;
	if (bank == null_handle)
	{
		bank = Renderer.Create_Bank();
	}
	auto const &batches{EditorOverlay().batches};
	for (std::size_t i = 0; i < batches.size(); ++i)
	{
		vertex_array vertices;
		vertices.reserve(batches[i].points.size());
		for (auto const &point : batches[i].points)
		{
			vertices.emplace_back(point, glm::vec3(0.f, 1.f, 0.f), glm::vec2());
		}
		userdata_array userdata;
		if (i >= chunks.size())
		{
			chunks.emplace_back();
		}
		auto &chunk{chunks[i]};
		if (chunk != null_handle)
		{
			Banks.replace(vertices, userdata, chunk);
		}
		else if (false == vertices.empty())
		{
			chunk = Banks.create_chunk(vertices, userdata, bank, batches[i].type);
		}
	}
}
