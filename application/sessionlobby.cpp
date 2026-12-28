/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/sessionlobby.h"

#include "application/application.h"
#include "application/selfprocess.h"
#include "imgui/imgui.h"
#include "network/mp_client.h"
#include "network/mp_texts.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <format>
#include <utility>

namespace
{

constexpr char const *noVehicle{"ghostview"};
constexpr ImVec4 noticeColour{1.0f, 0.78f, 0.25f, 1.0f};

// whether the text holds the part, whatever the case of its letters of the alphabet
bool holds(std::string const &Text, std::string const &Part)
{
	return ToLower(Text).find(ToLower(Part)) != std::string::npos;
}

// the vehicle of the trainset the player gets, as the list of the scenarios has it: the first one with somebody in it
dynamic_desc const *drivenVehicle(trainset_desc const &Trainset)
{
	auto const driven{std::ranges::find_if(Trainset.vehicles, [](dynamic_desc const &Vehicle) { return false == Vehicle.drivertype.empty() && Vehicle.drivertype != "nobody"; })};
	return driven != Trainset.vehicles.end() ? &*driven : nullptr;
}

bool hasVehicle(scenery_desc const &Scenery, std::string const &Name)
{
	return std::ranges::any_of(Scenery.trainsets, [&Name](trainset_desc const &Trainset) {
		return std::ranges::any_of(Trainset.vehicles, [&Name](dynamic_desc const &Vehicle) { return ToLower(Vehicle.name) == Name; });
	});
}

std::string trainLabel(trainset_desc const &Trainset, dynamic_desc const &Driven)
{
	auto const others{Trainset.vehicles.size() - 1};
	auto label{data_text_to_utf8(Driven.name)};
	if (others > 0)
	{
		label += std::format(" + {}", others);
	}
	if (false == Trainset.name.empty() && Trainset.name != "none")
	{
		label += std::format("  ({})", data_text_to_utf8(Trainset.name));
	}
	return label;
}

void trainTooltip(trainset_desc const &Trainset)
{
	ImGui::BeginTooltip();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0f);
	if (false == Trainset.description.empty())
	{
		ImGui::TextUnformatted(Trainset.description.c_str());
		ImGui::Separator();
	}
	for (auto const &one : Trainset.vehicles)
	{
		ImGui::TextUnformatted(data_text_to_utf8(one.name).c_str());
	}
	ImGui::PopTextWrapPos();
	ImGui::EndTooltip();
}

} // namespace

SessionLobbyLayer::SessionLobbyLayer() : scanner(bank)
{
	login.Set(Global.multiplayer.login);
	password.Set(std::exchange(Global.multiplayer.password, {}));
	scanner.scan();
	m_logpanel.is_open = false;
	m_suppress_menu = true;
	selectGiven();
}

// what was given with -s and -v is chosen already
void SessionLobbyLayer::selectGiven()
{
	auto const wanted{ToLower(std::exchange(Global.SceneryFile, {}))};
	auto const found{std::ranges::find_if(scanner.scenarios, [&wanted](scenery_desc const &One) { return ToLower(One.path.generic_string()) == wanted; })};
	if (wanted.empty())
	{
		return;
	}
	if (found == scanner.scenarios.end())
	{
		message = network::FormatText(STRN("There is no scenery \"{}\" here. Choose one from the list."), data_text_to_utf8(wanted));
		return;
	}
	scenery = &*found;
	auto const train{ToLower(Global.local_start_vehicle)};
	if (train == noVehicle || hasVehicle(*scenery, train))
	{
		vehicle = train;
	}
	else if (train != ToLower(GlobalSession{}.local_start_vehicle)) // with none given there's nothing to say about it
	{
		message = network::FormatText(STRN("There is no train \"{}\" in this scenery. Choose one from the list."), data_text_to_utf8(train));
	}
	given = missing().empty();
}

std::string SessionLobbyLayer::missing() const
{
	if (login.Empty() || password.Empty())
	{
		return STR("Enter the login and the password.");
	}
	if (scenery == nullptr)
	{
		return STR("Choose the scenery.");
	}
	if (vehicle.empty())
	{
		return STR("Choose the train.");
	}
	if (false == encryption.Agreed())
	{
		return STR("Agree to the connection which isn't encrypted.");
	}
	return {};
}

void SessionLobbyLayer::connect()
{
	message.clear();
	Global.multiplayer.login = login.Text();
	Global.multiplayer.password = password.Take();
	Global.SceneryFile = scenery->path.generic_string();
	Global.local_start_vehicle = vehicle;
	auto &client{network::SessionClient::Instance()};
	client.Start();
	connecting = client.IsActive();
}

void SessionLobbyLayer::Update(double const Seconds)
{
	if (std::exchange(given, false))
	{
		connect();
	}
	if (false == connecting)
	{
		return;
	}
	auto &client{network::SessionClient::Instance()};
	client.Update(Seconds);
	if (client.IsAuthenticated())
	{
		connecting = false;
		Application.pop_mode();
		Application.push_mode(eu07_application::mode::scenarioloader);
		return;
	}
	if (client.IsRejected() || client.NeedsPassword())
	{
		message = client.StatusText();
		client.Stop();
		connecting = false;
	}
}

void SessionLobbyLayer::render_()
{
	ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
	ImGui::SetNextWindowSize(ImVec2(static_cast<float>(Global.window_size.x), static_cast<float>(Global.window_size.y)));
	constexpr auto flags{ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus};
	if (ImGui::Begin(std::format("{}###sessionlobby", STR("Multiplayer session")).c_str(), nullptr, flags))
	{
		ImGui::BeginDisabled(connecting);
		renderAccount();
		ImGui::Separator();
		float const footer{ImGui::GetFrameHeightWithSpacing() * 2.5f};
		float const half{ImGui::GetContentRegionAvail().x * 0.5f};
		if (ImGui::BeginChild("sceneries", ImVec2(half, -footer), ImGuiChildFlags_Borders))
		{
			renderSceneries();
		}
		ImGui::EndChild();
		ImGui::SameLine();
		if (ImGui::BeginChild("trains", ImVec2(0.0f, -footer), ImGuiChildFlags_Borders))
		{
			renderTrains();
		}
		ImGui::EndChild();
		ImGui::EndDisabled();
		renderConnect();
	}
	ImGui::End();
}

void SessionLobbyLayer::renderAccount()
{
	auto const &settings{Global.multiplayer};
	ImGui::TextUnformatted(network::FormatText(STRN("Server: {}{}:{}"), settings.useTls ? "wss://" : "ws://", settings.host, settings.port).c_str()); // NOSONAR(cpp:S5332): only shown, the player agrees to it beside the password
	float const width{ImGui::GetFontSize() * 18.0f};
	ImGui::SetNextItemWidth(width);
	login.Draw("##login", STR_C("Login"));
	ImGui::SameLine();
	ImGui::SetNextItemWidth(width);
	password.Draw("##password", STR_C("Password"), ImGuiInputTextFlags_Password);
	encryption.Draw();
}

void SessionLobbyLayer::renderSceneries()
{
	ImGui::TextUnformatted(STR_C("Scenery"));
	ImGui::SetNextItemWidth(-1.0f);
	search.Draw("##search", STR_C("Search..."));
	for (auto const &one : scanner.scenarios)
	{
		if (one.category.empty())
		{
			renderScenery(one);
		}
	}
	for (auto const &[category, sceneries] : scanner.categories)
	{
		if (std::ranges::none_of(sceneries, [this](scenery_desc const *One) { return sought(*One); }))
		{
			continue;
		}
		if (false == search.Empty())
		{
			ImGui::SetNextItemOpen(true);
		}
		if (false == ImGui::CollapsingHeader(category.c_str()))
		{
			continue;
		}
		for (auto const *const one : sceneries)
		{
			renderScenery(*one);
		}
	}
}

bool SessionLobbyLayer::sought(scenery_desc const &Scenery) const
{
	return search.Empty() || holds(Scenery.path.stem().string(), search.Text()) || holds(Scenery.name, search.Text());
}

void SessionLobbyLayer::renderScenery(scenery_desc const &Scenery)
{
	if (false == sought(Scenery))
	{
		return;
	}
	auto const file{Scenery.path.stem().string()};
	ImGui::PushID(&Scenery);
	auto const label{Scenery.name.empty() ? file : std::format("{}  ({})", Scenery.name, file)};
	if (ImGui::Selectable(label.c_str(), scenery == &Scenery) && scenery != &Scenery)
	{
		scenery = &Scenery;
		vehicle.clear();
		message.clear();
	}
	ImGui::PopID();
}

void SessionLobbyLayer::renderTrains()
{
	ImGui::TextUnformatted(STR_C("Train"));
	if (scenery == nullptr)
	{
		ImGui::TextDisabled("%s", STR_C("Choose the scenery."));
		return;
	}
	if (ImGui::Selectable(STR_C("No train: only look, or be the dispatcher"), vehicle == noVehicle))
	{
		vehicle = noVehicle;
	}
	for (auto const &trainset : scenery->trainsets)
	{
		auto const *const driven{drivenVehicle(trainset)};
		if (driven == nullptr)
		{
			continue;
		}
		ImGui::PushID(&trainset);
		auto const name{ToLower(driven->name)};
		if (ImGui::Selectable(trainLabel(trainset, *driven).c_str(), vehicle == name))
		{
			vehicle = name;
		}
		if (ImGui::IsItemHovered())
		{
			trainTooltip(trainset);
		}
		ImGui::PopID();
	}
	if (false == scenery->description.empty())
	{
		ImGui::Separator();
		ImGui::TextWrapped("%s", scenery->description.c_str());
	}
}

void SessionLobbyLayer::renderConnect()
{
	auto const lacking{missing()};
	auto const &client{network::SessionClient::Instance()};
	auto text{message.empty() ? lacking : message};
	if (connecting)
	{
		text = client.StatusText();
	}
	ImGui::TextColored(noticeColour, "%s", text.c_str());
	ImVec2 const size{ImGui::GetFontSize() * 12.0f, 0.0f};
	if (connecting)
	{
		if (ImGui::Button(STR_C("Cancel"), size))
		{
			network::SessionClient::Instance().Stop();
			connecting = false;
		}
		return;
	}
	if (simulation::State.scenery_begun())
	{
		renderRestart(size);
		return;
	}
	ImGui::BeginDisabled(false == lacking.empty());
	bool const chosen{ImGui::Button(STR_C("Connect"), size)};
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Quit"), size))
	{
		Application.queue_quit(false);
	}
	bool const entered{ImGui::IsKeyPressed(ImGuiKey_Enter, false) && lacking.empty()};
	if (chosen || entered)
	{
		connect();
	}
}

// a scenery whose loading was cut off leaves its vehicles, tracks and events behind, and a run of the program loads only one
void SessionLobbyLayer::renderRestart(ImVec2 const &Size)
{
	bool const again{ImGui::Button(STR_C("Start the game again"), Size)};
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Quit"), Size))
	{
		Application.queue_quit(true);
	}
	if (false == again)
	{
		return;
	}
	std::string error;
	auto const started{StartSelf(Global.test.arguments, false, error)};
	if (false == started.has_value())
	{
		ErrorLog(std::format("The game couldn't be started again: {}", error));
		message = STR("The game couldn't be started again. Close it and start it by yourself.");
		return;
	}
	ReleaseSelfProcess(*started);
	Application.queue_quit(true);
}

SessionLobbyMode::SessionLobbyMode() : MenuMode(std::make_shared<SessionLobbyLayer>()) {}

void SessionLobbyMode::enter()
{
	Application.set_cursor(GLFW_CURSOR_NORMAL);
	Application.set_title(Global.AppName);
	simulation::is_ready = false;
	lastUpdate = std::chrono::steady_clock::now();
	// back from the loading, which the server or a fault of the scenery ended
	if (auto &client{network::SessionClient::Instance()}; client.IsActive())
	{
		lobby().SetMessage(client.IsRejected() ? client.StatusText() : STR("The scenery couldn't be loaded, see the log."));
		client.Stop();
	}
}

bool SessionLobbyMode::update()
{
	auto const now{std::chrono::steady_clock::now()};
	lobby().Update(std::chrono::duration<double>(now - std::exchange(lastUpdate, now)).count());
	return true;
}
