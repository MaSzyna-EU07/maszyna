/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/uibackdrop.h"

#include "rendering/renderer.h"

#include <cstdint>

void draw_covering_picture(ImDrawList &List, ImTextureID const Picture, ImVec2 const &Size, ImVec2 const &View)
{
	auto const scale{View.x / View.y > Size.x / Size.y ? View.x / Size.x : View.y / Size.y};
	ImVec2 const scaled(Size.x * scale, Size.y * scale);
	// in the middle
	ImVec2 const start((View.x - scaled.x) * 0.5f, (View.y - scaled.y) * 0.5f);
	ImVec2 const end(start.x + scaled.x, start.y + scaled.y);
	// upside down, so the v coordinate is turned
	List.AddImage(Picture, start, end, ImVec2(0, 1), ImVec2(1, 0));
}

void ui_backdrop::set_background(std::string const &Filename)
{
	m_background = Filename.empty() ? null_handle : GfxRenderer->Fetch_Texture(Filename);
}

void ui_backdrop::draw_background(ImDrawList &List) const
{
	if (m_background == null_handle)
		return;

	auto &picture{GfxRenderer->Texture(m_background)};
	picture.create();
	draw_covering_picture(List, static_cast<ImTextureID>(picture.get_id()), {static_cast<float>(picture.get_width()), static_cast<float>(picture.get_height())}, ImGui::GetIO().DisplaySize);
}

void ui_backdrop::set_progress(float const Progress, float const Subtaskprogress)
{
	m_progress = Progress * 0.01f;
	m_subtaskprogress = Subtaskprogress * 0.01f;
}
