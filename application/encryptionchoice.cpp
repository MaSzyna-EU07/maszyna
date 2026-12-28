/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/encryptionchoice.h"

#include "imgui/imgui.h"
#include "network/mp_protocol.h"
#include "utilities/globalsession.h"
#include "utilities/translation.h"

encryption_choice::encryption_choice() : accepted(Global.multiplayer.insecure) {}

void encryption_choice::Draw()
{
	auto &settings{Global.multiplayer};
	if (network::is_loopback_host(settings.host) || (settings.use_tls && false == settings.tls_optional))
	{
		return;
	}
	if (ImGui::Checkbox(STR_C("Connect without encryption"), &accepted) && settings.tls_optional)
	{
		settings.use_tls = false == accepted;
	}
	if (settings.use_tls)
	{
		ImGui::TextDisabled("%s", STR_C("For a server without a certificate, in the local network or a VPN."));
		return;
	}
	constexpr ImVec4 warningColour{1.0f, 0.45f, 0.45f, 1.0f};
	ImGui::TextColored(warningColour, "%s", STR_C("Not encrypted: others on the network can read the password."));
}

bool encryption_choice::Agreed() const
{
	return accepted || Global.multiplayer.use_tls || network::is_loopback_host(Global.multiplayer.host);
}
