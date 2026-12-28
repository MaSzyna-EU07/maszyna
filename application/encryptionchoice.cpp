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

EncryptionChoice::EncryptionChoice() : accepted(Global.multiplayer.insecure) {}

void EncryptionChoice::Draw()
{
	auto &settings{Global.multiplayer};
	if (network::IsLoopbackHost(settings.host) || (settings.useTls && false == settings.tls_optional))
	{
		return;
	}
	if (ImGui::Checkbox(STR_C("Connect without encryption"), &accepted) && settings.tls_optional)
	{
		settings.useTls = false == accepted;
	}
	if (settings.useTls)
	{
		ImGui::TextDisabled("%s", STR_C("For a server without a certificate, in the local network or a VPN."));
		return;
	}
	constexpr ImVec4 warningColour{1.0f, 0.45f, 0.45f, 1.0f};
	ImGui::TextColored(warningColour, "%s", STR_C("Not encrypted: others on the network can read the password."));
}

bool EncryptionChoice::Agreed() const
{
	return accepted || Global.multiplayer.useTls || network::IsLoopbackHost(Global.multiplayer.host);
}
