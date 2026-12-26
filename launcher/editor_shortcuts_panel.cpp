/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "launcher/editor_shortcuts_panel.h"

#include "application/editorshortcuts.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"

namespace ui
{

editor_shortcuts_panel::editor_shortcuts_panel() : ui_panel(STR("Keyboard shortcuts"), false) {}

void editor_shortcuts_panel::render_contents()
{
	ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
	ImGui::InputTextWithHint("##shortcutfilter", STR_C("Find: a key or what it does"), m_filter.data(), m_filter.size());
	if (ImGui::BeginChild("##shortcuts"))
	{
		auto const wanted{editor_shortcuts::lower(m_filter.data())};
		editor_shortcuts::draw_commands(wanted);
		ImGui::SeparatorText(STR_C("The mouse and the keys inside the tools"));
		editor_shortcuts::draw(wanted);
	}
	ImGui::EndChild();
}

} // namespace ui
