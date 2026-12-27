/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/driveruilayer.h"

#include "utilities/Globals.h"
#include "application/application.h"
#include "simulation/simulationsnapshotworld.h"
#include "utilities/translation.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"
#include "model/AnimModel.h"
#include "rendering/renderer.h"
#include "vehicle/Camera.h"
#include "network/mp_client.h"
#include <format>
#include <glm/gtc/matrix_transform.hpp>

namespace
{

// whether the window of a saved game waits for the player: one which couldn't be loaded, or was loaded over a scenery which has changed
bool saved_game_window()
{
	return simulation::snapshot::saved_game_refused() || simulation::snapshot::saved_game_scenery_changed();
}

// 0: the panel closed, 1: open, 2: open and expanded
int panel_state(bool const Open, bool const Expanded)
{
	if (false == Open)
		return 0;
	return Expanded ? 2 : 1;
}

// tells the player of a network game joined under way that the game goes through what happened before, faster than time goes
void render_catching_up()
{
	auto const share{Application.catching_up()};
	if (false == share.has_value())
		return;

	auto const *viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + viewport->WorkSize.y * 0.1f), ImGuiCond_Always, ImVec2(0.5f, 0.f));
	ImGui::SetNextWindowViewport(viewport->ID);
	if (ImGui::Begin("network catching up", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize))
	{
		ImGui::TextUnformatted(STR_C("Catching up with the server"));
		ImGui::ProgressBar(*share, ImVec2(ImGui::GetFontSize() * 20.f, 0.f));
	}
	ImGui::End();
}

} // namespace

driver_ui::driver_ui()
{

	clear_panels();
	// bind the panels with ui object. maybe not the best place for this but, eh
	add_external_panel(&m_aidpanel);
	add_external_panel(&m_scenariopanel);
	add_external_panel(&m_timetablepanel);
	add_external_panel(&m_debugpanel);
	if (Global.gui_showtranscripts)
		add_external_panel(&m_transcriptspanel);

	add_external_panel(&m_trainingcardpanel);
	add_external_panel(&m_vehiclelist);
	add_external_panel(&m_timepanel);
	add_external_panel(&m_weatherphysicspanel);
	add_external_panel(&m_mappanel);
	add_external_panel(&m_logpanel);
	add_external_panel(&m_perfgraphpanel);
	add_external_panel(&m_cameraviewpanel);
	add_external_panel(&m_phonepanel);
	m_logpanel.is_open = false;

	m_aidpanel.title = STR("Driving Aid");

	m_scenariopanel.title = STR("Scenario");
	m_scenariopanel.size_min = {435, 85};
	m_scenariopanel.size_max = {static_cast<float>(Global.window_size.x) * 0.95f, Global.window_size.y * 0.95};

	m_timetablepanel.title = STR("%-*.*s    Time: %d:%02d:%02d");
	m_timetablepanel.size_min = {435, 70};
	m_timetablepanel.size_max = {435, Global.window_size.y * 0.95};

	m_transcriptspanel.title = STR("Transcripts");
	m_transcriptspanel.size_min = {435, 85};
	m_transcriptspanel.size_max = {Global.window_size.x * 0.95, Global.window_size.y * 0.95};

	if (Global.gui_defaultwindows)
	{
		m_aidpanel.is_open = true;
		m_scenariopanel.is_open = true;
	}

	if (Global.gui_trainingdefault)
	{
		m_mappanel.is_open = true;
		m_trainingcardpanel.is_open = true;
		m_vehiclelist.is_open = true;
	}
}

void driver_ui::render_menu_contents()
{
	ui_layer::render_menu_contents();

	if (ImGui::BeginMenu(STR_C("Mode windows")))
	{
		ImGui::MenuItem(m_aidpanel.title.c_str(), "F1", &m_aidpanel.is_open);
		ImGui::MenuItem(STR_C("Timetable"), "F2", &m_timetablepanel.is_open);
		ImGui::MenuItem(m_scenariopanel.title.c_str(), "F3", &m_scenariopanel.is_open);
		ImGui::MenuItem(m_debugpanel.name().c_str(), "Shift+F12", &m_debugpanel.is_open);
		ImGui::MenuItem(m_mappanel.name().c_str(), "Tab", &m_mappanel.is_open);
		ImGui::MenuItem(m_vehiclelist.name().c_str(), nullptr, &m_vehiclelist.is_open);
		ImGui::MenuItem(m_trainingcardpanel.name().c_str(), nullptr, &m_trainingcardpanel.is_open);
		ImGui::MenuItem(m_cameraviewpanel.name().c_str(), nullptr, &m_cameraviewpanel.is_open);
		if (network::mp_client::instance().is_active())
		{
			ImGui::MenuItem(STR_C("Room chat"), "Ctrl+T", &m_chat_open);
		}
		if (DebugModeFlag)
			ImGui::MenuItem(m_perfgraphpanel.name().c_str(), nullptr, &m_perfgraphpanel.is_open);

		if (ImGui::MenuItem(m_timepanel.name().c_str()))
			m_timepanel.open();
		ImGui::MenuItem(m_weatherphysicspanel.name().c_str(), nullptr, &m_weatherphysicspanel.is_open);
		ImGui::MenuItem(STR_C("Phone / tablet"), nullptr, &m_phonepanel.is_open);

		ImGui::EndMenu();
	}
}

void driver_ui::showDebugUI()
{
	m_debugpanel.is_open = !m_debugpanel.is_open;
}

// potentially processes provided input key. returns: true if key was processed, false otherwise
bool driver_ui::on_key(int const Key, int const Action)
{
	if (Key == GLFW_KEY_T && Global.ctrlState && network::mp_client::instance().is_active())
	{
		if (Action == GLFW_PRESS)
		{
			m_chat_open = !m_chat_open;
			if (m_chat_open)
			{
				m_chat_focus_input = true;
			}
		}
		return true;
	}

	if (ui_layer::on_key(Key, Action))
		return true;
	// the window of the saved game has to be answered first
	if (saved_game_window())
		return true;

	switch (Key)
	{
	case GLFW_KEY_TAB:
	case GLFW_KEY_F1:
	case GLFW_KEY_F2:
	case GLFW_KEY_F3:
	case GLFW_KEY_F10:
	case GLFW_KEY_F12:
	{ // ui mode selectors

		if (true == Global.ctrlState || true == Global.shiftState)
		{
			// only react to keys without modifiers
			return false;
		}

		if (Action != GLFW_PRESS)
		{
			return true;
		} // recognized, but ignored
	}

	default:
	{ // everything else
		break;
	}
	}

	switch (Key)
	{

	case GLFW_KEY_TAB:
	{
		m_mappanel.is_open = !m_mappanel.is_open;

		return true;
	}

	case GLFW_KEY_F1:
	{
		// basic consist info
		auto state = panel_state(m_aidpanel.is_open, m_aidpanel.is_expanded);
		state = clamp_circular(++state, 3);

		m_aidpanel.is_open = state > 0;
		m_aidpanel.is_expanded = state > 1;

		return true;
	}

	case GLFW_KEY_F2:
	{
		// timetable
		auto state = panel_state(m_timetablepanel.is_open, m_timetablepanel.is_expanded);
		state = clamp_circular(++state, 3);

		m_timetablepanel.is_open = state > 0;
		m_timetablepanel.is_expanded = state > 1;

		return true;
	}

	case GLFW_KEY_F3:
	{
		// debug panel
		m_scenariopanel.is_open = !m_scenariopanel.is_open;
		return true;
	}

	case GLFW_KEY_F12:
	{
		// debug panel
		if (Global.shiftState)
		{
			m_debugpanel.is_open = !m_debugpanel.is_open;
			return true;
		}
	}

	default:
	{
		break;
	}
	}

	return false;
}

// potentially processes provided mouse movement. returns: true if the input was processed, false otherwise
bool driver_ui::on_cursor_pos(double const Horizontal, double const Vertical)
{
	// intercept mouse movement when the pause window is on
	return m_paused;
}

// potentially processes provided mouse button. returns: true if the input was processed, false otherwise
bool driver_ui::on_mouse_button(int const Button, int const Action)
{
	// intercept mouse movement when the pause window is on
	return m_paused;
}

// updates state of UI elements
void driver_ui::update()
{

	auto const pausemask{1 | 2};
	// the window of a saved game waits for the player whatever the debug mode
	auto ispaused{(false == DebugModeFlag && (Global.iPause & pausemask) != 0) || saved_game_window()};
	if (ispaused != m_paused && false == Global.ControlPicking)
	{
		set_cursor(ispaused);
	}
	m_paused = ispaused;
	simulation::snapshot::poll_saving();

	ui_layer::update();
}

void driver_ui::set_cursor(bool const Visible) const
{

	if (Visible)
	{
		Application.set_cursor(GLFW_CURSOR_NORMAL);
		Application.set_cursor_pos(Global.window_size.x / 2, Global.window_size.y / 2);
	}
	else
	{
		Application.set_cursor(GLFW_CURSOR_DISABLED);
		Application.set_cursor_pos(0, 0);
	}
}

// render() subclass details
void driver_ui::render_()
{
	if (const std::string *rec_name = m_trainingcardpanel.is_recording(); rec_name && m_cameraviewpanel.set_state(true))
	{
		m_cameraviewpanel.name_recording(*rec_name);
		m_cameraviewpanel.is_open = true;
	}
	else if (!rec_name)
		m_cameraviewpanel.set_state(false);

	if (saved_game_window())
	{
		// in place of the window of the pause
		if (simulation::snapshot::saved_game_refused())
			ui::draw_refused_saved_game();
		else
			ui::draw_changed_saved_game();
		return;
	}

	// pause/quit modal
	auto const popupheader{STR_C("Simulation Paused")};

	ImGui::SetNextWindowSize(ImVec2(-1, -1));
	if (ImGui::BeginPopupModal(popupheader, nullptr, 0))
	{
		if (ImGui::Button(STR_C("Resume"), ImVec2(150, 0)) || (false == m_pausesaving.asking() && ImGui::IsKeyReleased(ImGuiKey_Escape)))
		{
			m_relay.post(user_command::pausetoggle, 0.0, 0.0, GLFW_RELEASE, 0);
		}
		m_pausesaving.draw(150.f);
		if (ImGui::Button(STR_C("Quit"), ImVec2(150, 0)))
		{
			Application.queue_quit(false);
		}
		if (!m_paused)
			ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}
	else if (m_paused)
	{
		ImGui::OpenPopup(popupheader);
	}

	render_catching_up();

	if (Global.desync != 0.0f)
	{
		ImGui::SetNextWindowSize(ImVec2(-1, -1));
		if (ImGui::Begin("network", nullptr, ImGuiWindowFlags_NoCollapse))
			ImGui::Text("desync: %0.2f", Global.desync);
		ImGui::End();
	}

	auto &mp = network::mp_client::instance();
	ui::RenderSessionLogin(m_mp_password_input);
	if (mp.is_active() && m_chat_open)
	{
		ImGui::SetNextWindowSize(ImVec2(440, 280), ImGuiCond_FirstUseEver);
		auto const title = std::format("{}###mp_chat", STR("Room chat"));
		if (ImGui::Begin(title.c_str(), &m_chat_open))
		{
			float const footer_h = ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y;
			if (ImGui::BeginChild("mp_chat_history", ImVec2(0, -footer_h), true))
			{
				for (auto const &msg : mp.chat_messages())
				{
					if (msg.is_system)
					{
						ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.25f, 1.0f), "[%s] %s", msg.login.c_str(), msg.text.c_str());
					}
					else
					{
						std::string const prefix = (msg.role == "dispatcher") ? std::format("[{}] ", STR("Dispatcher")) : std::string{};
						if (!msg.time.empty())
						{
							ImGui::TextWrapped("[%s] %s%s: %s", msg.time.c_str(), prefix.c_str(), msg.login.c_str(), msg.text.c_str());
						}
						else
						{
							ImGui::TextWrapped("%s%s: %s", prefix.c_str(), msg.login.c_str(), msg.text.c_str());
						}
					}
				}
				if (mp.consume_chat_scroll() || ImGui::GetScrollY() >= ImGui::GetScrollMaxY())
				{
					ImGui::SetScrollHereY(1.0f);
				}
			}
			ImGui::EndChild();

			if (!mp.is_authenticated())
			{
				ImGui::TextDisabled("%s", STR_C("Connecting to the server..."));
			}
			else if (mp.is_muted())
			{
				ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s", STR_C("Your account is muted: you can only read the messages."));
			}
			else
			{
				if (m_chat_focus_input)
				{
					ImGui::SetKeyboardFocusHere();
					m_chat_focus_input = false;
				}
				ImGui::SetNextItemWidth(-70.0f);
				bool const enter_pressed = ImGui::InputText(
				    "##mp_chat_input",
				    m_chat_input.data(),
				    m_chat_input.size(),
				    ImGuiInputTextFlags_EnterReturnsTrue);
				ImGui::SameLine();
				bool const btn_pressed = ImGui::Button(STR_C("Send"), ImVec2(-1.0f, 0.0f));
				if ((enter_pressed || btn_pressed) && m_chat_input[0] != '\0')
				{
					mp.send_chat(m_chat_input.data());
					m_chat_input[0] = '\0';
					m_chat_focus_input = true;
				}
			}
		}
		ImGui::End();
	}

	if (mp.is_active() && mp.is_authenticated())
	{
		ImVec2 const display = ImGui::GetIO().DisplaySize;
		if (display.x > 1.0f && display.y > 1.0f)
		{
			glm::dmat4 view{1.0};
			Global.pCamera.SetMatrix(view);
			glm::dmat4 const proj = glm::perspective(
			    glm::radians(static_cast<double>(Global.FieldOfView)),
			    static_cast<double>(display.x) / static_cast<double>(display.y),
			    0.1,
			    10000.0);
			glm::dmat4 const vp = proj * view;
			ImDrawList *draw_list = ImGui::GetBackgroundDrawList();
			for (auto const &rp : mp.remote_players_summary())
			{
				if (!rp.has_position)
				{
					continue;
				}
				double const dist = glm::distance(Global.pCamera.Pos, rp.position);
				if (dist > 4000.0)
				{
					continue;
				}
				glm::dvec4 const clip = vp * glm::dvec4(rp.position + glm::dvec3(0.0, 5.2, 0.0), 1.0);
				if (clip.w <= 0.1)
				{
					continue;
				}
				glm::dvec3 const ndc = glm::dvec3(clip) / clip.w;
				if (ndc.x < -1.0 || ndc.x > 1.0 || ndc.y < -1.0 || ndc.y > 1.0 || ndc.z < -1.0 || ndc.z > 1.0)
				{
					continue;
				}
				float const sx = static_cast<float>((ndc.x * 0.5 + 0.5) * display.x);
				float const sy = static_cast<float>((1.0 - (ndc.y * 0.5 + 0.5)) * display.y);
				std::string const label = std::format("{} ({:.0f} km/h)", rp.login, std::abs(rp.speed_kmh));
				ImVec2 const text_size = ImGui::CalcTextSize(label.c_str());
				float const pad_x = 6.0f;
				float const pad_y = 3.0f;
				ImVec2 const p_min(sx - text_size.x * 0.5f - pad_x, sy - text_size.y - pad_y * 2.0f);
				ImVec2 const p_max(sx + text_size.x * 0.5f + pad_x, sy);
				draw_list->AddRectFilled(p_min, p_max, IM_COL32(15, 23, 42, 195), 4.0f);
				draw_list->AddRect(p_min, p_max, IM_COL32(56, 189, 248, 220), 4.0f);
				draw_list->AddText(ImVec2(sx - text_size.x * 0.5f, sy - text_size.y - pad_y), IM_COL32(248, 250, 252, 255), label.c_str());
			}
		}
	}
}
