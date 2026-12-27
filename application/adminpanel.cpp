/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/adminpanel.h"

#include "application/application.h"
#include "imgui/imgui.h"
#include "network/mp_protocol.h"
#include "network/mp_texts.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

#include <nlohmann/json.hpp>

namespace
{

constexpr float loginWidth{22.0f}; // [letters]
constexpr ImVec4 warningColour{1.0f, 0.45f, 0.45f, 1.0f};
constexpr ImVec4 noticeColour{1.0f, 0.78f, 0.25f, 1.0f};
constexpr ImGuiTableFlags tableFlags{ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable};

void text(std::string const &Text)
{
	ImGui::TextUnformatted(Text.c_str());
}

// the head of a table: the columns by the texts to translate
void columns(std::initializer_list<char const *> const Titles)
{
	ImGui::TableSetupScrollFreeze(0, 1);
	for (auto const *const title : Titles)
	{
		ImGui::TableSetupColumn(title[0] != '\0' ? STR_C(title) : "");
	}
	ImGui::TableHeadersRow();
}

void cell(std::string const &Text)
{
	ImGui::TableNextColumn();
	text(Text);
}

// the date and the time of "2026-01-02T03:04:05.678Z"
std::string shortTime(std::string const &Time)
{
	return Time.size() >= 16 && Time[10] == 'T' ? std::format("{} {}", Time.substr(0, 10), Time.substr(11, 5)) : Time;
}

std::string duration(std::int64_t const Seconds)
{
	return std::format("{}:{:02}:{:02}", Seconds / 3600, Seconds / 60 % 60, Seconds % 60);
}

} // namespace

adminpanel_ui::adminpanel_ui()
{
	m_logpanel.is_open = false;
	m_suppress_menu = true;
	login.Set(Global.multiplayer.login);
	password.Set(std::exchange(Global.multiplayer.password, {}));
	unencryptedAccepted = Global.multiplayer.insecure || Global.multiplayer.use_tls || network::is_loopback_host(Global.multiplayer.host);
}

void adminpanel_ui::render_()
{
	ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
	ImGui::SetNextWindowSize(ImVec2(static_cast<float>(Global.window_size.x), static_cast<float>(Global.window_size.y)));
	constexpr auto flags{ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus};
	if (ImGui::Begin(std::format("{}###adminpanel", STR("Administration of the server")).c_str(), nullptr, flags))
	{
		if (client.Current() == network::AdminClient::State::online)
		{
			renderPanel();
		}
		else
		{
			renderLogin();
		}
	}
	ImGui::End();
}

void adminpanel_ui::logIn()
{
	network::AdminClient::Server const server{Global.multiplayer.host, Global.multiplayer.port, Global.multiplayer.use_tls};
	notice.clear();
	if (firstAdmin)
	{
		client.SetUp(server, setupCode.Take(), login.Text(), password.Take());
	}
	else
	{
		client.LogIn(server, login.Text(), password.Take());
	}
}

bool adminpanel_ui::renderLoginFields()
{
	float const width{ImGui::GetFontSize() * loginWidth};
	ImGui::SetNextItemWidth(width);
	login.Draw("##login", STR_C("Login"));
	ImGui::SetNextItemWidth(width);
	bool const entered{password.Draw("##password", STR_C("Password"), ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue)};
	ImGui::Checkbox(STR_C("Create the first administrator of a new server"), &firstAdmin);
	if (firstAdmin)
	{
		ImGui::SetNextItemWidth(width);
		setupCode.Draw("##setup", STR_C("Setup code from the console of the server"));
	}
	if (false == Global.multiplayer.use_tls && false == network::is_loopback_host(Global.multiplayer.host))
	{
		ImGui::TextColored(warningColour, "%s", STR_C("Not encrypted: others on the network can read the password."));
		ImGui::Checkbox(STR_C("Connect without encryption"), &unencryptedAccepted);
	}
	bool const ready{false == login.Empty() && false == password.Empty() && unencryptedAccepted && (false == firstAdmin || false == setupCode.Empty())};
	ImGui::BeginDisabled(false == ready);
	bool const clicked{ImGui::Button(STR_C("Log in"), ImVec2(width, 0.0f))};
	ImGui::EndDisabled();
	return ready && (entered || clicked);
}

void adminpanel_ui::renderLogin()
{
	bool const connecting{client.Current() == network::AdminClient::State::connecting};
	text(STR("Administration of the server"));
	text(network::FormatText(STRN("Server: {}{}:{}"), Global.multiplayer.use_tls ? "wss://" : "ws://", Global.multiplayer.host, Global.multiplayer.port));
	ImGui::Separator();
	ImGui::BeginDisabled(connecting);
	bool const wanted{renderLoginFields()};
	ImGui::EndDisabled();
	if (wanted)
	{
		logIn();
		return;
	}
	if (ImGui::Button(connecting ? STR_C("Cancel") : STR_C("Quit"), ImVec2(ImGui::GetFontSize() * loginWidth, 0.0f)))
	{
		if (connecting)
		{
			client.LogOut();
		}
		else
		{
			Application.queue_quit(false);
		}
	}
	renderLoginState();
}

void adminpanel_ui::renderLoginState() const
{
	if (client.Current() == network::AdminClient::State::connecting)
	{
		text(STR("Logging in..."));
	}
	else if (auto const why{network::CodeText(client.Code())}; false == why.empty())
	{
		ImGui::TextColored(noticeColour, "%s", why.c_str());
	}
	else if (false == client.Code().empty() || false == client.Fault().empty())
	{
		ImGui::TextColored(noticeColour, "%s", network::FormatText(STRN("Disconnected: {}."), client.Code().empty() ? client.Fault() : client.Code()).c_str());
	}
}

void adminpanel_ui::renderPanel()
{
	if (auto const outcome{client.TakeOutcome()}; outcome.has_value())
	{
		auto const why{network::CodeText(outcome->code)};
		notice = outcome->code.empty() ? STR("Done.") : network::FormatText(STRN("Not done: {}"), why.empty() ? outcome->code : why);
	}
	renderSession();
	if (ImGui::BeginTabBar("tabs"))
	{
		if (ImGui::BeginTabItem(STR_C("Sessions")))
		{
			renderRooms();
			ImGui::EndTabItem();
		}
		if (ImGui::BeginTabItem(STR_C("Accounts of the players")))
		{
			renderAccounts();
			ImGui::EndTabItem();
		}
		if (ImGui::BeginTabItem(STR_C("Administrators")))
		{
			renderAdmins();
			ImGui::EndTabItem();
		}
		ImGui::EndTabBar();
	}
	renderQuestion();
}

void adminpanel_ui::renderSession()
{
	auto const &status{client.Status()};
	ImGui::AlignTextToFramePadding();
	text(network::FormatText(STRN("{}:{}   players: {}   accounts: {}   running for {}"), Global.multiplayer.host, Global.multiplayer.port, status.players, status.accounts, duration(status.uptime)));
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Log out")))
	{
		client.LogOut();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Quit")))
	{
		Application.queue_quit(false);
	}
	ImGui::TextColored(noticeColour, "%s", notice.c_str());
}

adminpanel_ui::Room const *adminpanel_ui::shownRoom()
{
	auto const &rooms{client.Status().rooms};
	if (rooms.empty())
	{
		return nullptr;
	}
	auto const chosen{std::ranges::find(rooms, scenery, &Room::scenery)};
	auto const &room{chosen != rooms.end() ? *chosen : rooms.front()};
	scenery = room.scenery;
	return &room;
}

void adminpanel_ui::renderRooms()
{
	auto const *const room{shownRoom()};
	if (room == nullptr)
	{
		ImGui::TextDisabled("%s", STR_C("Nobody is playing."));
		return;
	}
	std::string chosen{room->scenery};
	if (ImGui::BeginCombo(STR_C("Scenery"), room->scenery.c_str()))
	{
		for (auto const &one : client.Status().rooms)
		{
			if (ImGui::Selectable(std::format("{} ({})", one.scenery, one.players.size()).c_str(), one.scenery == room->scenery))
			{
				chosen = one.scenery;
			}
		}
		ImGui::EndCombo();
	}
	auto const space{ImGui::GetContentRegionAvail()};
	if (ImGui::BeginChild("players", ImVec2(space.x * 0.55f, space.y * 0.6f), ImGuiChildFlags_Borders))
	{
		renderPlayers(*room);
	}
	ImGui::EndChild();
	ImGui::SameLine();
	if (ImGui::BeginChild("map", ImVec2(0.0f, space.y * 0.6f), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
	{
		renderMap(*room);
	}
	ImGui::EndChild();
	if (ImGui::BeginChild("chat", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders))
	{
		renderChat(*room);
	}
	ImGui::EndChild();
	scenery = chosen;
}

void adminpanel_ui::renderPlayers(Room const &Shown)
{
	if (false == ImGui::BeginTable("players", 6, tableFlags))
	{
		return;
	}
	columns({STRN("Player"), STRN("Train"), STRN("Speed"), STRN("Address"), STRN("Since"), ""});
	for (auto const &player : Shown.players)
	{
		renderPlayer(player);
	}
	ImGui::EndTable();
}

void adminpanel_ui::renderPlayer(Player const &One)
{
	ImGui::PushID(One.id.c_str());
	ImGui::TableNextRow();
	std::string marks;
	marks += One.dispatcher ? std::format(" [{}]", STR("dispatcher")) : "";
	marks += One.muted ? std::format(" [{}]", STR("muted")) : "";
	marks += One.stopped ? std::format(" [{}]", STR("stopped")) : "";
	cell(One.login + marks);
	cell(One.vehicles > 1 ? std::format("{} + {}", One.lead, One.vehicles - 1) : One.lead);
	cell(std::format("{:.0f} km/h", One.speed));
	cell(One.address);
	cell(shortTime(One.connectedAt));
	ImGui::TableNextColumn();
	if (ImGui::SmallButton(One.stopped ? STR_C("Let go") : STR_C("Stop the train")))
	{
		client.Do("stop", {{"id", One.id}, {"active", false == One.stopped}});
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Disconnect")))
	{
		ask({network::FormatText(STRN("Disconnect {} from the server?"), One.login), "kick", One.id, true});
	}
	ImGui::PopID();
}

void adminpanel_ui::renderChat(Room const &Shown) const
{
	for (auto const &line : Shown.chat)
	{
		auto const time{line.time.size() >= 19 ? line.time.substr(11, 8) : line.time};
		ImGui::TextWrapped("%s", std::format("{} {}{}: {}", time, line.login, line.dispatcher ? std::format(" [{}]", STR("dispatcher")) : "", line.text).c_str());
	}
}

// the whole map into the window
void adminpanel_ui::fitMap(ImVec2 const &Size)
{
	constexpr auto furthest{std::numeric_limits<double>::max()};
	glm::dvec2 least{furthest};
	glm::dvec2 most{-furthest};
	for (auto const &segment : client.Map().segments)
	{
		for (auto const &end : {glm::dvec2{segment.x, segment.y}, glm::dvec2{segment.z, segment.w}})
		{
			least = glm::min(least, end);
			most = glm::max(most, end);
		}
	}
	middle = 0.5 * (least + most);
	auto const extent{glm::max(most - least, glm::dvec2{100.0})};
	scale = 0.95 * std::min(Size.x / extent.x, Size.y / extent.y);
	fitted = client.Map().scenery;
}

void adminpanel_ui::renderMap(Room const &Shown)
{
	if (Shown.hasMap)
	{
		client.WantMap(Shown.scenery);
	}
	auto const &map{client.Map()};
	if (map.scenery != Shown.scenery || map.segments.empty())
	{
		ImGui::TextDisabled("%s", STR_C("The map comes once a player has loaded the scenery."));
		return;
	}
	auto const corner{ImGui::GetCursorScreenPos()};
	auto const size{ImGui::GetContentRegionAvail()};
	if (fitted != map.scenery)
	{
		fitMap(size);
	}
	ImGui::InvisibleButton("##map", ImVec2(std::max(size.x, 1.0f), std::max(size.y, 1.0f)));
	auto const &io{ImGui::GetIO()};
	if (ImGui::IsItemActive())
	{
		middle += glm::dvec2{io.MouseDelta.x, io.MouseDelta.y} / scale;
	}
	if (ImGui::IsItemHovered() && io.MouseWheel != 0.0f)
	{
		scale = std::clamp(scale * std::pow(1.2, static_cast<double>(io.MouseWheel)), 0.0005, 10.0);
	}
	// as the map of the game: the x axis goes to the left, the z axis up
	auto const place{[this, &corner, &size](double const x, double const z) {
		return ImVec2(corner.x + size.x * 0.5f - static_cast<float>((x - middle.x) * scale), corner.y + size.y * 0.5f - static_cast<float>((z - middle.y) * scale));
	}};
	auto *const list{ImGui::GetWindowDrawList()};
	for (auto const &segment : map.segments)
	{
		list->AddLine(place(segment.x, segment.y), place(segment.z, segment.w), IM_COL32(150, 160, 170, 255));
	}
	for (auto const &player : Shown.players)
	{
		if (player.cars.empty())
		{
			continue;
		}
		auto const colour{player.stopped ? IM_COL32(255, 90, 90, 255) : IM_COL32(110, 230, 130, 255)};
		for (auto const &car : player.cars)
		{
			list->AddCircleFilled(place(car.x, car.y), 3.0f, colour);
		}
		auto const lead{place(player.cars.front().x, player.cars.front().y)};
		list->AddText(ImVec2(lead.x + 6.0f, lead.y - ImGui::GetTextLineHeight()), colour, player.login.c_str());
	}
}

void adminpanel_ui::renderAccounts()
{
	renderNewAccount();
	ImGui::Separator();
	ImGui::SetNextItemWidth(ImGui::GetFontSize() * 20.0f);
	search.Draw("##search", STR_C("Search..."));
	if (ImGui::BeginTable("accounts", 6, tableFlags))
	{
		columns({STRN("Login"), STRN("E-mail"), STRN("Created"), STRN("Dispatcher"), STRN("Muted"), ""});
		auto const wanted{ToLower(search.Text())};
		for (auto const &account : client.Accounts())
		{
			if (ToLower(account.login).find(wanted) != std::string::npos || ToLower(account.email).find(wanted) != std::string::npos)
			{
				renderAccount(account);
			}
		}
		ImGui::EndTable();
	}
	renderPasswordPopup();
}

void adminpanel_ui::renderAccount(Account const &One)
{
	ImGui::PushID(One.id.c_str());
	ImGui::TableNextRow();
	cell(One.login);
	cell(One.email);
	cell(shortTime(One.createdAt));
	ImGui::TableNextColumn();
	if (bool dispatcher{One.dispatcher}; ImGui::Checkbox("##dispatcher", &dispatcher))
	{
		client.Do("account_update", {{"id", One.id}, {"dispatcher", dispatcher}});
	}
	ImGui::TableNextColumn();
	if (bool muted{One.muted}; ImGui::Checkbox("##muted", &muted))
	{
		client.Do("account_update", {{"id", One.id}, {"muted", muted}});
	}
	ImGui::TableNextColumn();
	if (ImGui::SmallButton(STR_C("New password")))
	{
		changedAccount = One.id;
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Delete")))
	{
		ask({network::FormatText(STRN("Delete the account {}?"), One.login), "account_delete", One.id, false});
	}
	ImGui::PopID();
}

void adminpanel_ui::renderNewAccount()
{
	float const width{ImGui::GetFontSize() * 13.0f};
	ImGui::SetNextItemWidth(width);
	newLogin.Draw("##newlogin", STR_C("Login"));
	ImGui::SameLine();
	ImGui::SetNextItemWidth(width);
	newPassword.Draw("##newpassword", STR_C("Password"), ImGuiInputTextFlags_Password);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(width);
	newEmail.Draw("##newemail", STR_C("E-mail, if any"));
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Dispatcher"), &newDispatcher);
	ImGui::SameLine();
	ImGui::BeginDisabled(newLogin.Empty() || newPassword.Empty());
	if (ImGui::Button(STR_C("Create the account")))
	{
		client.Do("account_create", {{"login", newLogin.Take()}, {"password", newPassword.Take()}, {"email", newEmail.Take()}, {"dispatcher", std::exchange(newDispatcher, false)}});
	}
	ImGui::EndDisabled();
}

void adminpanel_ui::renderPasswordPopup()
{
	auto const &accounts{client.Accounts()};
	auto const account{std::ranges::find(accounts, changedAccount, &Account::id)};
	if (changedAccount.empty() || account == accounts.end())
	{
		return;
	}
	bool open{true};
	ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 24.0f, 0.0f), ImGuiCond_Appearing);
	if (ImGui::Begin(std::format("{}###changedpassword", network::FormatText(STRN("New password of {}"), account->login)).c_str(), &open, ImGuiWindowFlags_NoCollapse))
	{
		ImGui::SetNextItemWidth(-1.0f);
		changedPassword.Draw("##changed", STR_C("Password"), ImGuiInputTextFlags_Password);
		ImGui::TextWrapped("%s", STR_C("The player is disconnected and has to log in with the new password."));
		ImGui::BeginDisabled(changedPassword.Empty());
		if (ImGui::Button(STR_C("Change")))
		{
			client.Do("account_update", {{"id", changedAccount}, {"password", changedPassword.Take()}});
			open = false;
		}
		ImGui::EndDisabled();
	}
	ImGui::End();
	if (false == open)
	{
		changedAccount.clear();
		changedPassword.Clear();
	}
}

void adminpanel_ui::renderAdmins()
{
	float const width{ImGui::GetFontSize() * 16.0f};
	ImGui::SetNextItemWidth(width);
	newAdminLogin.Draw("##adminlogin", STR_C("Login"));
	ImGui::SameLine();
	ImGui::SetNextItemWidth(width);
	newAdminPassword.Draw("##adminpassword", STR_C("Password"), ImGuiInputTextFlags_Password);
	ImGui::SameLine();
	ImGui::BeginDisabled(newAdminLogin.Empty() || newAdminPassword.Empty());
	if (ImGui::Button(STR_C("Create the administrator")))
	{
		client.Do("admin_create", {{"login", newAdminLogin.Take()}, {"password", newAdminPassword.Take()}});
	}
	ImGui::EndDisabled();
	ImGui::SetNextItemWidth(width);
	ownPassword.Draw("##own", STR_C("Your password"), ImGuiInputTextFlags_Password);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(width);
	ownNewPassword.Draw("##ownnew", STR_C("Your new password"), ImGuiInputTextFlags_Password);
	ImGui::SameLine();
	ImGui::BeginDisabled(ownPassword.Empty() || ownNewPassword.Empty());
	if (ImGui::Button(STR_C("Change your password")))
	{
		client.Do("password", {{"current", ownPassword.Take()}, {"password", ownNewPassword.Take()}});
	}
	ImGui::EndDisabled();
	ImGui::Separator();
	if (false == ImGui::BeginTable("admins", 3, tableFlags))
	{
		return;
	}
	columns({STRN("Login"), STRN("Created"), ""});
	for (auto const &admin : client.Admins())
	{
		ImGui::PushID(admin.id.c_str());
		ImGui::TableNextRow();
		cell(admin.login);
		cell(shortTime(admin.createdAt));
		ImGui::TableNextColumn();
		if (admin.id != client.OwnId() && ImGui::SmallButton(STR_C("Delete")))
		{
			ask({network::FormatText(STRN("Delete the administrator {}?"), admin.login), "admin_delete", admin.id, false});
		}
		ImGui::PopID();
	}
	ImGui::EndTable();
}

void adminpanel_ui::ask(Question Asked)
{
	question = std::move(Asked);
	questionAsked = true;
	reason.Clear();
}

void adminpanel_ui::renderQuestion()
{
	// opened here, as the popup belongs to the window it's drawn in, not to the row of the table which asked
	if (std::exchange(questionAsked, false))
	{
		ImGui::OpenPopup("###question");
	}
	if (false == ImGui::BeginPopupModal(std::format("{}###question", STR("Are you sure?")).c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		return;
	}
	text(question.text);
	if (question.withReason)
	{
		ImGui::SetNextItemWidth(ImGui::GetFontSize() * 24.0f);
		reason.Draw("##reason", STR_C("The reason, for the player"));
	}
	if (ImGui::Button(STR_C("Yes")))
	{
		nlohmann::json fields{{"id", question.id}};
		if (question.withReason)
		{
			fields["reason"] = reason.Take();
		}
		client.Do(question.what, fields);
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("No")))
	{
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void adminpanel_mode::enter()
{
	Application.set_cursor(GLFW_CURSOR_NORMAL);
	Application.set_title(std::format("{} - {}", Global.AppName, STR("Administration of the server")));
	lastUpdate = std::chrono::steady_clock::now();
}

bool adminpanel_mode::update()
{
	auto const now{std::chrono::steady_clock::now()};
	static_cast<adminpanel_ui &>(*m_userinterface).Update(std::chrono::duration<double>(now - std::exchange(lastUpdate, now)).count());
	return true;
}
