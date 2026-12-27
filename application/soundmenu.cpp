/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/soundmenu.h"

#include <format>
#include <string>
#include <vector>

#include "imgui/imgui.h"

#include "audio/audiorenderer.h"
#include "audio/outputchoice.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"

namespace ui
{

void render_sound_menu()
{
	if (false == ImGui::BeginMenu(STR_C("Sound")))
	{
		return;
	}
	// asked for as the menu opens, not in every frame: the library looks for the devices each time
	static std::vector<std::string> devices;
	if (ImGui::IsWindowAppearing())
	{
		devices = audio::renderer.output_devices();
	}
	if (ImGui::MenuItem(STR_C("System default"), nullptr, Global.AudioRenderer.empty()))
	{
		audio::renderer.choose_output({});
	}
	ImGui::Separator();
	for (auto const &choice : audio::output_choices(devices, Global.AudioRenderer))
	{
		std::string const name{audio::bare_output_name(choice.name)};
		auto const label{choice.connected ? name : std::format("{} ({})", name, STR("not connected"))};
		// two devices may show the same name
		ImGui::PushID(choice.name.c_str());
		if (ImGui::MenuItem(label.c_str(), nullptr, choice.selected, choice.connected))
		{
			audio::renderer.choose_output(choice.name);
		}
		ImGui::PopID();
	}
	if (false == audio::renderer.can_switch_output())
	{
		ImGui::Separator();
		ImGui::TextDisabled("%s", STR_C("A change works from the next start"));
	}
	ImGui::EndMenu();
}

} // namespace ui
