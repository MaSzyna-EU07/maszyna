/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "launcher/saved_games.h"

#include "application/application.h"
#include "application/selfprocess.h"
#include "simulation/simulationautosave.h"
#include "simulation/simulationsnapshotworld.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <ctime>
#include <format>
#include <utility>

namespace
{

using simulation::snapshot::saved_game;
using simulation::snapshot::saved_scenery;

ImVec4 const warning_colour{0.95f, 0.75f, 0.3f, 1.f};
float constexpr window_width{500.f};
float constexpr button_width{130.f};

// the ids of the windows, whatever the language of their titles
constexpr auto delete_window{"###deletesavedgame"};
constexpr auto failure_window{"###savedgamefailed"};
constexpr auto refused_window{"###savedgamerefused"};
constexpr auto changed_window{"###savedgamechanged"};
constexpr auto leave_window{"###savedgameleave"};

// the date and the time the file was written, by the clock of the player
std::string saved_date(std::filesystem::file_time_type const Time)
{
	using std::chrono::system_clock;
	auto const written{system_clock::now() + std::chrono::duration_cast<system_clock::duration>(Time - std::filesystem::file_time_type::clock::now())};
	auto const seconds{system_clock::to_time_t(written)};
	std::tm local{};
#ifdef _WIN32
	localtime_s(&local, &seconds);
#else
	localtime_r(&seconds, &local);
#endif
	return std::format("{:02}.{:02}.{} {:02}:{:02}", local.tm_mday, local.tm_mon + 1, local.tm_year + 1900, local.tm_hour, local.tm_min);
}

std::string game_title(saved_game const &Game)
{
	return Game.vehicle.empty() ? Game.title : Game.title + ", " + Game.vehicle;
}

std::string game_time(saved_game const &Game)
{
	return std::format("{}:{:02}", Game.hour, Game.minute);
}

// "10:42 in the game, saved 24.12.2026 18:05"
std::string times(saved_game const &Game)
{
	auto text{game_time(Game) + STR(" in the game, saved ") + saved_date(Game.saved)};
	return simulation::snapshot::is_autosave(Game.file) ? text + ", " + STR("by itself") : text;
}

std::string driven(saved_game const &Game)
{
	auto const minutes{static_cast<int>(Game.driven / 60.0)};
	return minutes < 60 ? std::format("{} min", minutes) : std::format("{} h {} min", minutes / 60, minutes % 60);
}

// the saved game the player chose to load, for the window which tells that it wasn't
std::string &chosen_game()
{
	static std::string instance;
	return instance;
}

// what's wrong with the scenery, empty if nothing seems to be
std::string trouble(saved_game const &Game)
{
	using enum saved_scenery;
	if (Game.scenery == changed)
		return STR("The scenery has changed since it was saved");
	if (Game.scenery == missing)
		return STR("The files of this scenery aren't there");
	return {};
}

// a window in the middle of the screen. returns: true if it's open, ImGui::EndPopup() is to follow
bool begin_window(std::string const &Title, char const *Id)
{
	auto const &screen{ImGui::GetIO().DisplaySize};
	ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(window_width * Global.ui_scale, 0.f), ImGuiCond_Always);
	return ImGui::BeginPopupModal((Title + Id).c_str(), nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
}

// two buttons side by side, the first one as wide as the second leaves it. returns: the one pressed, 0 if none
int two_buttons(std::string const &First, std::string const &Second, bool const Enabled = true)
{
	auto const width{button_width * Global.ui_scale};
	auto pressed{0};
	ImGui::BeginDisabled(false == Enabled);
	if (ImGui::Button(First.c_str(), ImVec2(-width - ImGui::GetStyle().ItemSpacing.x, 0)))
		pressed = 1;
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(Second.c_str(), ImVec2(-1, 0)))
		pressed = 2;
	return pressed;
}

void detail(std::string const &Name, std::string const &Value)
{
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	ImGui::TextDisabled("%s", Name.c_str());
	ImGui::TableNextColumn();
	ImGui::TextWrapped("%s", Value.c_str());
}

// starts the game again with the list of the saved games, and ends this one: a scenery loads once in a run
bool back_to_list()
{
	auto const arguments{simulation::snapshot::list_arguments(Global.test.arguments)};
	// the list of the other one is read as it starts
	simulation::snapshot::finish_saving();
	std::string error;
	auto const started{StartSelf(arguments, false, error)};
	if (false == started.has_value())
	{
		ErrorLog(std::format("The game couldn't be started again: {}", error));
		return false;
	}
	ReleaseSelfProcess(*started);
	simulation::snapshot::leave_unsaved();
	Application.queue_quit(true);
	return true;
}

// "Last saved: 10:42 (8 min ago)", by the clock of the simulation and by that of the player
std::string last_saved()
{
	auto const &state{simulation::snapshot::saving()};
	if (false == state.saved.has_value())
		return STR("This game hasn't been saved since it was started.");
	auto const minutes{std::chrono::duration_cast<std::chrono::minutes>(std::chrono::steady_clock::now() - *state.saved).count()};
	return std::format("{} {}:{:02} ({} {})", STR("Last saved:"), state.hour, state.minute, minutes, STR("min ago"));
}

} // namespace

ui::savedgames_panel::savedgames_panel() : ui_panel(STR("Saved games"), false) {}

void ui::savedgames_panel::refresh()
{
	m_games = simulation::snapshot::saved_games();
	m_selected = 0;
}

simulation::snapshot::saved_game const *ui::savedgames_panel::selected() const
{
	return m_selected >= 0 && std::cmp_less(m_selected, m_games.size()) ? &m_games[m_selected] : nullptr;
}

void ui::savedgames_panel::draw_row(int const Index)
{
	auto const &game{m_games[Index]};
	auto const warning{trouble(game)};
	auto const line{ImGui::GetTextLineHeight()};
	auto const pad{0.3f * line};
	auto const corner{ImGui::GetCursorScreenPos()};
	ImGui::PushID(Index);
	if (ImGui::Selectable("##game", Index == m_selected, 0, ImVec2(0.f, line * (warning.empty() ? 2.f : 3.f) + 2.f * pad)))
		m_selected = Index;
	ImGui::PopID();
	auto *list{ImGui::GetWindowDrawList()};
	auto const write = [list, line, pad, corner](int const Row, ImU32 const Colour, std::string const &Text) {
		list->AddText(ImVec2(corner.x + pad, corner.y + pad + line * static_cast<float>(Row)), Colour, Text.c_str());
	};
	auto const grey{ImGui::GetColorU32(ImGuiCol_TextDisabled)};
	write(0, warning.empty() ? ImGui::GetColorU32(ImGuiCol_Text) : grey, game_title(game));
	write(1, grey, times(game));
	if (false == warning.empty())
		write(2, ImGui::GetColorU32(warning_colour), warning);
}

void ui::savedgames_panel::draw_list()
{
	if (m_games.empty())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", STR_C("There are no saved games yet. The keys Ctrl+Shift+F9 save the game while you drive."));
		ImGui::PopStyleColor();
		return;
	}
	for (int index{0}; std::cmp_less(index, m_games.size()); ++index)
		draw_row(index);
}

void ui::savedgames_panel::load(saved_game const &Game)
{
	if (false == simulation::snapshot::request_saved_game(Game.file))
	{
		m_failure = STR("This saved game can't be loaded. The file errors.txt tells why.");
		m_failed = true;
		return;
	}
	chosen_game() = game_title(Game) + ", " + times(Game);
	Application.pop_mode();
	Application.push_mode(eu07_application::mode::scenarioloader);
}

void ui::savedgames_panel::draw_details()
{
	auto const *game{selected()};
	if (game == nullptr)
		return;
	ImGui::TextWrapped("%s", game_title(*game).c_str());
	if (auto const warning{trouble(*game)}; false == warning.empty())
		ImGui::TextColored(warning_colour, "%s", warning.c_str());
	ImGui::Spacing();
	if (ImGui::BeginTable("details", 2))
	{
		ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed);
		ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
		detail(STR("Scenario file"), game->scenario);
		detail(STR("Vehicle of the player"), game->vehicle.empty() ? std::string{"-"} : game->vehicle);
		detail(STR("Time in the game"), game_time(*game));
		detail(STR("Time driven"), driven(*game));
		detail(STR("Saved on"), saved_date(game->saved));
		detail(STR("File"), game->file);
		ImGui::EndTable();
	}
	// the buttons at the bottom
	auto const bottom{ImGui::GetWindowHeight() - ImGui::GetFrameHeightWithSpacing() - ImGui::GetStyle().WindowPadding.y};
	ImGui::SetCursorPosY(std::max(ImGui::GetCursorPosY(), bottom));
	if (auto const pressed{two_buttons(STR("Load"), STR("Delete"), game->scenery != saved_scenery::missing)}; pressed == 1)
		load(*game);
	else if (pressed == 2)
		ImGui::OpenPopup(delete_window);
	draw_delete_window();
}

void ui::savedgames_panel::draw_delete_window()
{
	if (false == begin_window(STR("Delete the saved game?"), delete_window))
		return;
	auto const *game{selected()};
	if (game == nullptr)
	{
		ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
		return;
	}
	ImGui::TextWrapped("%s", (game_title(*game) + ", " + times(*game)).c_str());
	ImGui::Spacing();
	ImGui::TextWrapped("%s", STR_C("Only the file of this saved game is deleted. It can't be brought back."));
	ImGui::Spacing();
	auto const pressed{two_buttons(STR("Delete the saved game"), STR("Cancel"))};
	if (pressed != 0)
		ImGui::CloseCurrentPopup();
	if (pressed == 1)
	{
		auto const index{m_selected};
		if (auto const error{simulation::snapshot::delete_saved_game(*game)}; false == error.empty())
		{
			ErrorLog(std::format("snapshot: {}", error));
			m_failure = STR("This saved game can't be deleted. The file errors.txt tells why.");
			m_failed = true;
		}
		refresh();
		m_selected = std::clamp(index, 0, std::max(0, static_cast<int>(m_games.size()) - 1));
	}
	ImGui::EndPopup();
}

void ui::savedgames_panel::draw_failure_window()
{
	if (std::exchange(m_failed, false))
		ImGui::OpenPopup(failure_window);
	if (false == begin_window(STR("Saved games"), failure_window))
		return;
	ImGui::TextWrapped("%s", m_failure.c_str());
	ImGui::Spacing();
	if (ImGui::Button(STR_C("Back to the list"), ImVec2(-1, 0)))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void ui::savedgames_panel::render_contents()
{
	ImGui::Columns(2);
	if (ImGui::BeginChild("games"))
		draw_list();
	ImGui::EndChild();
	ImGui::NextColumn();
	if (ImGui::BeginChild("details"))
		draw_details();
	ImGui::EndChild();
	ImGui::Columns();
	draw_failure_window();
}

void ui::draw_refused_saved_game()
{
	if (false == ImGui::IsPopupOpen(refused_window))
		ImGui::OpenPopup(refused_window);
	if (false == begin_window(STR("The saved game can't be loaded"), refused_window))
		return;
	ImGui::TextWrapped("%s", chosen_game().c_str());
	ImGui::Spacing();
	ImGui::TextWrapped("%s", STR_C("The scenery has changed since this game was saved, so it can't be loaded."));
	ImGui::Spacing();
	auto const pressed{two_buttons(STR("Start the scenario from the beginning"), STR("Back to the list"))};
	if (pressed == 1 || (pressed == 2 && back_to_list()))
	{
		ImGui::CloseCurrentPopup();
		simulation::snapshot::saved_game_answered();
	}
	ImGui::EndPopup();
}

void ui::draw_changed_saved_game()
{
	if (false == ImGui::IsPopupOpen(changed_window))
		ImGui::OpenPopup(changed_window);
	if (false == begin_window(STR("The scenery has changed"), changed_window))
		return;
	ImGui::TextWrapped("%s", STR_C("The saved game is loaded, though the scenery has changed since it was made. What is new in it is as at the start of the scenario."));
	ImGui::Spacing();
	if (ImGui::Button(STR_C("Go on"), ImVec2(-1, 0)))
	{
		ImGui::CloseCurrentPopup();
		simulation::snapshot::saved_game_answered();
	}
	ImGui::EndPopup();
}

void ui::pause_saving::draw_state(float const Width) const
{
	auto const &state{simulation::snapshot::saving()};
	std::string text;
	if (Global.multiplayer.enabled)
		text = STR("A multiplayer session isn't saved, and no saved game is loaded in it.");
	else if (Application.is_client())
		text = STR("In a network game the server saves and loads.");
	else if (state.going_on)
		text = STR("Saving...");
	else if (state.failed)
		text = STR("The game couldn't be saved. The file errors.txt tells why.");
	else if (state.saved.has_value())
		text = std::format("{} {}:{:02}", STR("Saved, the clock was at"), state.hour, state.minute);
	if (text.empty())
		return;
	ImGui::PushStyleColor(ImGuiCol_Text, state.failed && false == state.going_on ? warning_colour : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + Width);
	ImGui::TextUnformatted(text.c_str());
	ImGui::PopTextWrapPos();
	ImGui::PopStyleColor();
}

void ui::pause_saving::draw(float const Width)
{
	auto const client{Application.is_client() || Global.multiplayer.enabled};
	ImGui::BeginDisabled(client || simulation::snapshot::saving().going_on);
	if (ImGui::Button(STR_C("Save the game"), ImVec2(Width, 0)))
		simulation::snapshot::ask_to_save();
	ImGui::EndDisabled();
	draw_state(Width);
	ImGui::BeginDisabled(client);
	if (ImGui::Button(STR_C("Load a game"), ImVec2(Width, 0)))
	{
		m_leaving = false;
		m_failed = false;
		ImGui::OpenPopup(leave_window);
	}
	ImGui::EndDisabled();
	draw_question();
}

void ui::pause_saving::draw_question()
{
	m_asking = begin_window(STR("Load another game?"), leave_window);
	if (false == m_asking)
		return;
	auto const &state{simulation::snapshot::saving()};
	ImGui::TextWrapped("%s", STR_C("The game you play now will be closed, and the list of the saved games opens."));
	ImGui::Spacing();
	ImGui::TextWrapped("%s", (state.going_on ? STR("Saving...") : last_saved()).c_str());
	if (state.failed && false == state.going_on)
		ImGui::TextColored(warning_colour, "%s", STR_C("The game couldn't be saved. The file errors.txt tells why."));
	if (m_failed)
		ImGui::TextColored(warning_colour, "%s", STR_C("The list couldn't be opened. The file errors.txt tells why."));
	ImGui::Spacing();

	auto leave{false};
	ImGui::BeginDisabled(m_leaving);
	if (ImGui::Button(STR_C("Save and go to the list"), ImVec2(-1, 0)))
	{
		m_leaving = true;
		simulation::snapshot::ask_to_save();
	}
	else if (m_leaving && false == state.going_on)
	{
		// one which couldn't be saved isn't left
		m_leaving = false;
		leave = false == state.failed;
	}
	auto const pressed{two_buttons(STR("Go without saving"), STR("Cancel"))};
	ImGui::EndDisabled();
	// the editor left for the driving may have something to ask about first, and comes back over it then
	if ((pressed == 1 || leave) && Application.hold_quit())
		ImGui::CloseCurrentPopup();
	else if (pressed == 1 || leave)
		m_failed = false == back_to_list();
	else if (pressed == 2 || (false == m_leaving && ImGui::IsKeyReleased(ImGuiKey_Escape)))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}
