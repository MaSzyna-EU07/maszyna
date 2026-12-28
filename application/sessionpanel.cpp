/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/sessionpanel.h"

#include "imgui/imgui.h"
#include "network/mp_client.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"
#include "vehicle/Camera.h"

#include <cmath>
#include <format>
#include <optional>
#include <string>
#include <utility>

#include <glm/gtc/matrix_transform.hpp>

namespace
{

constexpr ImVec4 warningColour{1.0f, 0.45f, 0.45f, 1.0f};
constexpr ImVec4 noticeColour{1.0f, 0.78f, 0.25f, 1.0f};
constexpr double labelDistance{4000.0}; // [m]
constexpr double labelHeight{5.2}; // over the rails [m]

void renderMessage(network::ChatLine const &message)
{
	if (message.isSystem)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, noticeColour);
		ImGui::TextWrapped("[%s] %s", message.login.c_str(), message.text.c_str());
		ImGui::PopStyleColor();
		return;
	}
	std::string text;
	if (false == message.time.empty())
	{
		text += std::format("[{}] ", message.time);
	}
	if (message.role == "dispatcher")
	{
		text += std::format("[{}] ", STR("Dispatcher"));
	}
	text += std::format("{}: {}", message.login, message.text);
	ImGui::TextWrapped("%s", text.c_str());
}

// where the place of the world is on the screen, nothing when it isn't on it
std::optional<ImVec2> onScreen(glm::dmat4 const &transform, glm::dvec3 const &place, ImVec2 const &display)
{
	glm::dvec4 const clip{transform * glm::dvec4(place, 1.0)};
	if (clip.w <= 0.1)
	{
		return std::nullopt;
	}
	glm::dvec3 const ndc{glm::dvec3(clip) / clip.w};
	if (std::abs(ndc.x) > 1.0 || std::abs(ndc.y) > 1.0 || std::abs(ndc.z) > 1.0)
	{
		return std::nullopt;
	}
	return ImVec2(static_cast<float>((ndc.x * 0.5 + 0.5) * display.x), static_cast<float>((0.5 - ndc.y * 0.5) * display.y));
}

void drawLabel(ImDrawList &list, ImVec2 const &at, std::string const &label)
{
	constexpr ImVec2 pad{6.0f, 3.0f};
	auto const size{ImGui::CalcTextSize(label.c_str())};
	ImVec2 const least{at.x - size.x * 0.5f - pad.x, at.y - size.y - pad.y * 2.0f};
	ImVec2 const most{at.x + size.x * 0.5f + pad.x, at.y};
	list.AddRectFilled(least, most, IM_COL32(15, 23, 42, 195), 4.0f);
	list.AddRect(least, most, IM_COL32(56, 189, 248, 220), 4.0f);
	list.AddText(ImVec2(least.x + pad.x, least.y + pad.y), IM_COL32(248, 250, 252, 255), label.c_str());
}

// the names of the players over their trains
void renderLabels()
{
	ImVec2 const display{ImGui::GetIO().DisplaySize};
	if (display.x <= 1.0f || display.y <= 1.0f)
	{
		return;
	}
	glm::dmat4 view{1.0};
	Global.pCamera.SetMatrix(view);
	auto const projection{glm::perspective(glm::radians(static_cast<double>(Global.FieldOfView) / static_cast<double>(Global.ZoomFactor)), static_cast<double>(display.x) / static_cast<double>(display.y), 0.1, 10000.0)};
	glm::dmat4 const transform{projection * view};
	for (auto const &player : network::SessionClient::Instance().RemotePlayersSummary())
	{
		if (false == player.hasPosition || glm::distance(Global.pCamera.Pos, player.position) > labelDistance)
		{
			continue;
		}
		if (auto const place{onScreen(transform, player.position + glm::dvec3(0.0, labelHeight, 0.0), display)}; place.has_value())
		{
			drawLabel(*ImGui::GetBackgroundDrawList(), *place, std::format("{} ({:.0f} km/h)", player.login, std::abs(player.speedKmh)));
		}
	}
}

} // namespace

void ui::SessionPanel::Render()
{
	auto const &client{network::SessionClient::Instance()};
	if (false == client.IsActive())
	{
		return;
	}
	renderLogin();
	if (chatOpen)
	{
		renderChat();
	}
	if (client.IsAuthenticated())
	{
		renderLabels();
	}
}

void ui::SessionPanel::RenderMenuItem()
{
	if (network::SessionClient::Instance().IsActive())
	{
		ImGui::MenuItem(STR_C("Room chat"), "Ctrl+T", &chatOpen);
	}
}

bool ui::SessionPanel::OnKey(int const key, int const action)
{
	if (key != GLFW_KEY_T || false == Global.ctrlState || false == network::SessionClient::Instance().IsActive())
	{
		return false;
	}
	if (action == GLFW_PRESS)
	{
		chatOpen = !chatOpen;
		chatFocus = chatFocus || chatOpen;
	}
	return true;
}

void ui::SessionPanel::renderLogin()
{
	auto &client{network::SessionClient::Instance()};
	if (false == client.NeedsPassword())
	{
		return;
	}
	ImGui::SetNextWindowSize(ImVec2(380, 140), ImGuiCond_Appearing);
	if (ImGui::Begin(std::format("{}###mp_login", STR("Multiplayer login")).c_str(), nullptr, ImGuiWindowFlags_NoCollapse))
	{
		ImGui::Text(STR_C("Password for the account %s:"), Global.multiplayer.login.c_str());
		if (client.IsUnencrypted())
		{
			ImGui::TextColored(warningColour, "%s", STR_C("Not encrypted: others on the network can read the password."));
		}
		ImGui::SetNextItemWidth(-1.0f);
		bool const entered{password.Draw("##mp_password", "", ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue)};
		// drawn whether or not Enter was pressed
		bool const clicked{ImGui::Button(STR_C("Connect"))};
		if ((entered || clicked) && false == password.Empty())
		{
			client.SubmitPassword(password.Take());
		}
	}
	ImGui::End();
}

void ui::SessionPanel::renderChat()
{
	ImGui::SetNextWindowSize(ImVec2(440, 280), ImGuiCond_FirstUseEver);
	if (ImGui::Begin(std::format("{}###mp_chat", STR("Room chat")).c_str(), &chatOpen))
	{
		auto &client{network::SessionClient::Instance()};
		float const footer{ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y};
		if (ImGui::BeginChild("mp_chat_history", ImVec2(0, -footer), true))
		{
			for (auto const &message : client.ChatMessages())
			{
				renderMessage(message);
			}
			if (client.ConsumeChatScroll() || ImGui::GetScrollY() >= ImGui::GetScrollMaxY())
			{
				ImGui::SetScrollHereY(1.0f);
			}
		}
		ImGui::EndChild();
		renderChatInput();
	}
	ImGui::End();
}

void ui::SessionPanel::renderChatInput()
{
	auto &client{network::SessionClient::Instance()};
	if (false == client.IsAuthenticated())
	{
		ImGui::TextDisabled("%s", client.IsRejected() ? client.StatusText().c_str() : STR_C("Connecting to the server..."));
		return;
	}
	if (client.IsMuted())
	{
		ImGui::TextColored(warningColour, "%s", STR_C("Your account is muted: you can only read the messages."));
		return;
	}
	if (std::exchange(chatFocus, false))
	{
		ImGui::SetKeyboardFocusHere();
	}
	ImGui::SetNextItemWidth(-70.0f);
	bool const entered{line.Draw("##mp_chat_input", "", ImGuiInputTextFlags_EnterReturnsTrue)};
	ImGui::SameLine();
	bool const clicked{ImGui::Button(STR_C("Send"), ImVec2(-1.0f, 0.0f))};
	if ((entered || clicked) && false == line.Empty())
	{
		client.SendChat(line.Take());
		chatFocus = true;
	}
}
