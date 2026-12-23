/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/sessionlogin.h"

#include "imgui/imgui.h"
#include "network/mp_client.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"

#include <algorithm>
#include <format>
#include <string>

void ui::RenderSessionLogin(SessionPassword &Password)
{
	auto &client{network::mp_client::instance()};
	if (false == client.needs_password())
	{
		return;
	}
	ImGui::SetNextWindowSize(ImVec2(380, 140), ImGuiCond_Appearing);
	auto const title{std::format("{}###mp_login", STR("Multiplayer login"))};
	if (ImGui::Begin(title.c_str(), nullptr, ImGuiWindowFlags_NoCollapse))
	{
		ImGui::Text(STR_C("Password for the account %s:"), Global.multiplayer.login.c_str());
		if (client.is_unencrypted())
		{
			ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s", STR_C("Not encrypted: others on the network can read the password."));
		}
		ImGui::SetNextItemWidth(-1.0f);
		bool const entered{ImGui::InputText("##mp_password", Password.data(), Password.size(), ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue)};
		// drawn whether or not Enter was pressed
		bool const clicked{ImGui::Button(STR_C("Connect"))};
		if ((entered || clicked) && Password.front() != '\0')
		{
			client.submit_password(std::string(Password.data()));
			std::ranges::fill(Password, '\0');
		}
	}
	ImGui::End();
}
