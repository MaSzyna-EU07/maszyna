/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/uipanel.h"

#include "utilities/Globals.h"
#include "utilities/translation.h"

#include <algorithm>
#include <cstddef>
#include <utility>

ui_panel::ui_panel(std::string Identifier, bool const Isopen) : is_open(Isopen), m_name(std::move(Identifier)) {}

void ui_panel::render()
{
	if (false == is_open)
		return;

	int flags = window_flags;
	if (flags == -1)
		flags = ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse;
	if (size.x > 0)
		flags |= ImGuiWindowFlags_NoResize;
	if (no_title_bar)
		flags |= ImGuiWindowFlags_NoTitleBar;

	if (pos.x != -1 && pos.y != -1)
		ImGui::SetNextWindowPos(ImVec2(static_cast<float>(pos.x), static_cast<float>(pos.y)), ImGuiCond_Always);
	if (size.x > 0)
		ImGui::SetNextWindowSize(ImVec2S(size.x, size.y), ImGuiCond_Always);
	else if (size_min.x == -1)
		ImGui::SetNextWindowSize(ImVec2(0, 0), ImGuiCond_FirstUseEver);

	if (size_min.x > 0)
		ImGui::SetNextWindowSizeConstraints(ImVec2S(size_min.x, size_min.y), ImVec2S(size_max.x, size_max.y));

	if (auto const panelname{(title.empty() ? m_name : title) + "###" + m_name}; ImGui::Begin(panelname.c_str(), &is_open, flags))
	{
		render_contents();

		popups.remove_if([](const std::unique_ptr<ui::popup> &popup) { return popup->render(); });
	}

	ImGui::End();
}

void ui_panel::render_contents()
{
	for (auto const &line : text_lines)
	{
		ImGui::TextColored(ImVec4(line.color.r, line.color.g, line.color.b, line.color.a), "%s", line.data.c_str());
	}
}

void ui_panel::register_popup(std::unique_ptr<ui::popup> &&popup)
{
	popups.push_back(std::move(popup));
}

void ui_expandable_panel::render_contents()
{
	ImGui::Checkbox(STR_C("expand"), &is_expanded);
	ui_panel::render_contents();
}

void ui_panel_list::clear_panels()
{
	m_panels.clear();
	m_ownedpanels.clear();
}

void ui_panel_list::add_owned_panel(std::unique_ptr<ui_panel> Panel)
{
	if (std::ranges::any_of(m_ownedpanels, [&Panel](auto const &Owned) { return Owned->name() == Panel->name(); }))
		return;

	Panel->is_open = true;
	m_ownedpanels.emplace_back(std::move(Panel));
}

void ui_panel_list::update_panels()
{
	for (auto *panel : m_panels)
		panel->update();

	for (auto i = m_ownedpanels.size(); i > 0; --i)
	{
		auto const place{std::next(m_ownedpanels.begin(), static_cast<std::ptrdiff_t>(i - 1))};
		(*place)->update();
		if (false == (*place)->is_open)
			m_ownedpanels.erase(place);
	}
}

void ui_panel_list::resize_panels(int const Width, int const Height) const
{
	for (auto *panel : m_panels)
		panel->on_window_resize(Width, Height);
}

void ui_panel_list::render_panels() const
{
	for (auto *panel : m_panels)
		panel->render();
	for (auto const &panel : m_ownedpanels)
		panel->render();
}
