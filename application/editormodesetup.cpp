/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The norms of the scenery and what goes with them (editor-project-setup.md): set by the button of the top bar of
// the tracks in a scenery with none, or by the last step of the wizard of a new scenery, and changed later in a window of their own. Kept
// with the model of the tracks, in the file of the world source they are in, or in a scenery of text as //$j setup ...; the defaults of the tools from then on. A
// change of them checks the lines laid before against them, the report in the window of the norms; nothing laid is changed by it

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeselftest.h"
#include "application/editormodeshared.h"
#include "application/editorflow.h"
#include "application/editorsetupui.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/project/projectFile.hpp"
#include "editor/project/projectSession.hpp"
#include "scene/layerstore.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <map>
#include <sstream>

namespace
{

bool any_track()
{
	return std::ranges::any_of(simulation::Paths.sequence(), [](TTrack const *Track) { return Track != nullptr && false == Track->m_editorremoved && (Track->iCategoryFlag & 15) == 1; });
}

} // namespace

void editor_mode::setup_update()
{
	if (false == m_setup_read && Global.editor_session && false == scene::Layers.empty())
		setup_read();
	// the lines laid before checked against the assumptions changed: what it came to
	if (m_setup_checking && false == m_norms.checking())
	{
		m_setup_checking = false;
		auto const blocked{m_norms.lines_beyond(norms::tier::block)};
		auto const warned{m_norms.lines_beyond(norms::tier::warn)};
		m_setup_told = blocked + warned == 0 ? std::string{STR_C("The lines laid before meet the norms of these assumptions")}
		                                     : format(STR_C("%zu of the lines laid before don't meet these norms (%zu beyond the hard limits): the report is in the window of the norms. Nothing was changed"),
		                                              warned, blocked);
		WriteLog("Editor: the assumptions of the project changed: " + m_setup_told, logtype::generic);
	}
}

void editor_mode::setup_read()
{
	m_setup_read = true;
	std::optional<project_setup::setup> found;
	scene::Layers.before_store = [this](std::map<scene::basic_node const *, scene::layer_handle> const &Written) { return model_before_store(Written); };
	// the model kept with the tracks first, then the scenery
	if (auto const *store{scene::Layers.Store()}; store != nullptr)
		if (auto const kept{store->Model()}; false == kept.empty())
			if (auto const read{project::read(kept)}; read.project.has_value())
				found = read.project->setup;
	auto const marked{scene::Layers.marked(scene::layer_handle{1}, "//$j")};
	m_setup_marked = false == marked.empty();
	if (false == found.has_value())
		found = project_setup::read(marked);
	if (found.has_value())
	{
		setup_apply(*found, false);
		WriteLog("Editor: the assumptions of the project: " + project_setup::record(*found), logtype::generic);
	}
	else
		WriteLog("Editor: the scenery has no assumptions of the project yet, the defaults meanwhile", logtype::generic);
}

void editor_mode::setup_apply(project_setup::setup const &Setup, bool const Changed)
{
	// said for the first time, or changed: only a change checks the lines laid before
	auto const before{m_setup};
	m_setup = Setup;
	m_setup_edit = Setup;
	setup_defaults(Setup);
	model_setup();
	if (false == Changed)
		return;
	m_setup_changed = true;
	m_setup_told.clear();
	WriteLog("Editor: the assumptions of the project set: " + project_setup::record(Setup), logtype::generic);
	// the lines laid before: which of them don't meet the norms of these, nothing changed
	if (before.has_value() && *before != Setup && any_track())
	{
		m_norms.check_scenery();
		m_setup_checking = true;
	}
}

void editor_mode::setup_defaults(project_setup::setup const &Setup)
{
	// the speed of the laying and of the plan, the look and the gauge of the tracks laid, the norms
	m_lay.style.velocity = Setup.speed;
	m_lay.style.gauge = Setup.gauge / 1000.0;
	// a texture left empty is the lay tool's own: also where the field was cleared after another one was typed, which stayed
	editor_track::path_style const own;
	m_lay.style.rail = Setup.rails.empty() ? own.rail : Setup.rails;
	m_lay.style.ballast = Setup.ballast.empty() ? own.ballast : Setup.ballast;
	m_route.design.norms.gauge = project_setup::rail_axes(Setup);
	if (m_route.chain.tracks.empty())
		m_route.design.speed = Setup.speed;
	m_norms.defaults(Setup.profile, project_setup::line_class(Setup));
	// the switches: of the rail, the usual one for the speed of their diverging track
	auto &tool{m_switch};
	tool.rail_pick = Setup.rail;
	if (false == tool.collected)
	{
		tool.templates = editor_track::standard_switch_templates();
		tool.collected = true;
	}
	if (auto const usual{usual_switch(Setup.rail, project_setup::diverging_speed(Setup))}; usual >= 0)
	{
		tool.last = usual;
		if (tool.armed >= 0)
			tool.armed = usual;
	}
}

void editor_mode::setup_store()
{
	if (false == m_setup.has_value() || false == m_setup_changed || scene::Layers.empty())
		return;
	if (scene::Layers.Store() == nullptr)
	{
		// a scenery of text
		m_setup_changed = false;
		setup_keep_in_scenery();
		return;
	}
	// written with the model as the save goes (model_before_store()): the lines of the scenery go
	model_setup();
	if (m_setup_marked)
		scene::Layers.mark(scene::layer_handle{1}, "//$j", {});
	m_setup_marked = false;
}

void editor_mode::setup_keep_in_scenery()
{
	if (false == m_setup.has_value())
		return;
	scene::Layers.mark(scene::layer_handle{1}, "//$j", {"# the assumptions of the project: what the editor lays the tracks to", project_setup::record(*m_setup)});
	m_setup_marked = true;
}

void editor_mode::render_setup_button(float const Height)
{
	auto const unit{Height / 42.0f};
	auto const setup{setup_now()};
	auto const text{std::format("{} · {:.0f} km/h", setup_ui::profile_label(setup.profile), setup.speed)};
	auto const icon_side{std::min(editor_icons::size(), Height)};
	auto const pad{std::round(9.0f * unit)};
	auto const gap{std::round(7.0f * unit)};
	auto const arrow{std::round(8.0f * unit)};
	auto const width{setup_button_width(Height)};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton("##norms", ImVec2(width, Height))};
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	ImVec2 const end{at.x + width, at.y + Height};
	auto const middle{at.y + Height * 0.5f};
	auto field{ImGuiCol_FrameBg};
	if (m_setup_window)
		field = ImGuiCol_Header;
	else if (hovered)
		field = ImGuiCol_HeaderHovered;
	list->AddRectFilled(at, end, ImGui::GetColorU32(field), std::round(8.0f * unit));
	auto const colour{ImGui::GetColorU32(ImGuiCol_Text)};
	editor_icons::draw(list, editor_icons::icon::norms, ImVec2(at.x + pad + icon_side * 0.5f, middle), colour);
	list->AddText(ImVec2(at.x + pad + icon_side + gap, std::round(middle - ImGui::GetFontSize() * 0.5f)), colour, text.c_str());
	auto const tip{end.x - pad - arrow * 0.5f};
	list->AddTriangleFilled(ImVec2(tip - 4.0f * unit, middle - 2.0f * unit), ImVec2(tip + 4.0f * unit, middle - 2.0f * unit), ImVec2(tip, middle + 3.0f * unit), colour);
	ui::command_tooltip(editor_commands::command::project_setup);
	// the window opens under the button, beside the buttons of the gizmo where they'd be under it
	auto const beside{m_gizmo_right + std::round(8.0f * unit)};
	m_setup_corner = ImVec2(beside < end.x ? std::max(at.x, beside) : at.x, end.y + std::round(8.0f * unit));
	if (clicked)
		run_command(editor_commands::command::project_setup);
}

float editor_mode::setup_button_width(float const Height) const
{
	auto const unit{Height / 42.0f};
	auto const setup{setup_now()};
	auto const text{std::format("{} · {:.0f} km/h", setup_ui::profile_label(setup.profile), setup.speed)};
	return std::round(9.0f * unit) * 2.0f + std::min(editor_icons::size(), Height) + std::round(7.0f * unit) * 2.0f + std::round(8.0f * unit) + ImGui::CalcTextSize(text.c_str()).x;
}

void editor_mode::render_setup_window()
{
	if (false == m_setup_window)
		return;
	ImGui::SetNextWindowPos(m_setup_corner, ImGuiCond_Appearing);
	ImGui::SetNextWindowSize(ImVec2(std::round(ImGui::GetFontSize() * 31.0f), 0.0f), ImGuiCond_Always);
	if (ImGui::Begin((std::string{STR_C("Norms")} + "###setupwindow").c_str(), &m_setup_window, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoResize))
	{
		setup_ui::fields("window", m_setup_edit);
		// taken as it's set; a value being dragged or typed once it's let go
		if (false == ImGui::IsAnyItemActive() && m_setup_edit != setup_now())
			setup_apply(m_setup_edit, true);
		ImGui::PushTextWrapPos(0.0f);
		if (m_setup_checking)
			ImGui::TextDisabled("%s", STR_C("Checking the lines laid before against them..."));
		else if (false == m_setup_told.empty())
		{
			editor_flow::message_line(m_setup_told, m_norms.lines_beyond(norms::tier::warn) > 0 ? editor_flow::kBelow : editor_flow::kGood);
			if (m_norms.lines_beyond(norms::tier::warn) > 0 && ImGui::Button(STR_C("Show the report")))
				m_norms.set_open(true);
		}
		ImGui::TextDisabled("%s", STR_C("The tracks laid before stay as they are"));
		ImGui::PopTextWrapPos();
	}
	ImGui::End();
}

namespace
{

void expectation(bool const Passed, std::string const &What, std::string const &Got, std::string const &Wanted)
{
	++editor_selftest::expectations();
	if (Passed)
	{
		WriteLog("SELFTEST PASS " + What);
		return;
	}
	++editor_selftest::failures();
	WriteLog("SELFTEST FAIL " + What + ": got " + Got + ", expected " + Wanted);
}

std::string rest_of(std::istringstream &Words)
{
	std::string result;
	for (std::string word; Words >> word;)
		result += (result.empty() ? "" : " ") + word;
	return result;
}

// the value of the key in a record of the assumptions, - where the record hasn't got it
std::string value_of(std::string const &Record, std::string_view const Key)
{
	std::istringstream record{Record};
	std::string got{"-"};
	for (std::string word; record >> word;)
		if (word == Key)
			record >> got;
	return got;
}

} // namespace

// setup [<key> <value>]...                the assumptions of the project set as the window of the norms sets them, the keys of their record over the
//                                         ones there are (norms, speed, traffic, track, gauge, rail)
// setupwindow [close]                     the window of the assumptions of the project opened, as from the settings, or closed
// expect setup none | expect setup <key> <value>   the assumptions of the scenery, none said yet, or the value of a key
// expect setupmark <present|absent>       the scenery holds the line of the assumptions (//$j), or not
// expect layspeed <km/h>                  the speed the lay tool lays at
editor_mode::selftest_result editor_mode::selftest_setup(std::string const &command, std::istringstream &words)
{
	if (command == "setup")
	{
		auto setup{setup_now()};
		if (auto const line{project_setup::read(std::string_view{project_setup::record(setup) + " " + rest_of(words)})}; line.has_value())
			setup = *line;
		setup_apply(setup, true);
		WriteLog("SELFTEST setup: " + project_setup::record(setup));
		return selftest_result::handled;
	}
	if (command == "setupwindow")
	{
		std::string state;
		words >> state;
		m_setup_edit = setup_now();
		m_setup_window = state != "close";
		WriteLog(std::string{"SELFTEST setupwindow: "} + (m_setup_window ? "open" : "closed"));
		return selftest_result::handled;
	}
	if (command != "expect")
		return selftest_result::unhandled;
	auto const start{words.tellg()};
	std::string kind;
	words >> kind;
	auto what{words.str()};
	what.erase(0, std::min(what.size(), what.find("expect") + 6));
	what.erase(0, std::min(what.size(), what.find_first_not_of(' ')));
	auto const &lay{m_lay};
	if (kind == "setup")
	{
		std::string key;
		std::string wanted;
		words >> key >> wanted;
		if (key == "none")
		{
			expectation(false == m_setup.has_value(), what, m_setup.has_value() ? project_setup::record(*m_setup) : "none", "none");
			return selftest_result::handled;
		}
		if (false == m_setup.has_value())
		{
			expectation(false, what, "none", key + " " + wanted);
			return selftest_result::handled;
		}
		// the value of the key as the record writes it
		auto const got{value_of(project_setup::record(*m_setup), key)};
		expectation(got == wanted, what, got, wanted);
		return selftest_result::handled;
	}
	if (kind == "setupmark")
	{
		std::string wanted;
		words >> wanted;
		auto const marked{scene::Layers.empty() ? std::vector<std::string>{} : scene::Layers.marked(scene::layer_handle{1}, "//$j")};
		auto const present{std::ranges::any_of(marked, [](std::string_view const Line) { return Line.starts_with("setup"); })};
		expectation(present == (wanted == "present"), what, present ? "present" : "absent", wanted);
		return selftest_result::handled;
	}
	if (kind == "layspeed")
	{
		double wanted{0.0};
		words >> wanted;
		expectation(std::abs(lay.style.velocity - wanted) < 0.5, what, format("%.0f", lay.style.velocity), format("%.0f", wanted));
		return selftest_result::handled;
	}
	// another kind: the expectations of the other groups
	words.clear();
	words.seekg(start);
	return selftest_result::unhandled;
}
