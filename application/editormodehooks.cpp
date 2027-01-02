/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The fixed hooks editor_mode calls its catenary and its power line tools through. Apart from the tools, so that a change of
// editormode.h doesn't compile those again.

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editorhistorynodes.h"
#include "application/editormodeterraintools.h"
#include "application/editormodecatenary.h"
#include "application/editormodepower.h"
#include "application/editormoderoad.h"
#include "application/editoruilayer.h"
#include "model/AnimModel.h"
#include "scene/heightmapterrain.h"
#include "utilities/translation.h"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

// the catenary (application/editormodecatenary.h)

bool editor_mode::catenary_pick_part(scene::basic_node const *Node)
{
	return catenary_tool().catenary_pick_part(Node);
}

bool editor_mode::catenary_takes_typed() const
{
	return m_catenary_editor && m_catenary_editor->typed_span();
}

catenary_editor &editor_mode::catenary_tool()
{
	if (false == static_cast<bool>(m_catenary_editor))
		m_catenary_editor = std::make_shared<catenary_editor>(static_cast<editor_services &>(*this));
	return *m_catenary_editor;
}

void editor_mode::catenary_scan() { catenary_tool().catenary_scan(); }
bool editor_mode::catenary_intent(track_intent &Intent) { return catenary_tool().catenary_intent(Intent); }
void editor_mode::catenary_press(track_intent const &Intent) { catenary_tool().catenary_press(Intent); }
void editor_mode::catenary_release() { catenary_tool().catenary_release(); }
bool editor_mode::catenary_dragging() const { return m_catenary_editor && m_catenary_editor->m_catenary.dragging != 0; }
void editor_mode::catenary_drag_update() { catenary_tool().catenary_drag_update(); }
void editor_mode::draw_catenary_overlay() const
{
	if (m_catenary_editor)
		m_catenary_editor->draw_catenary_overlay();
}
void editor_mode::render_catenary_ui()
{
	render_catenary_follow();
	catenary_tool().render_catenary_ui();
}
void editor_mode::catenary_saved()
{
	if (m_catenary_editor)
		m_catenary_editor->catenary_conversion_forget();
}
bool editor_mode::catenary_delete_selected() { return catenary_tool().catenary_delete_selected(); }
bool editor_mode::catenary_undo() { return catenary_tool().catenary_undo(); }
bool editor_mode::catenary_redo() { return catenary_tool().catenary_redo(); }
bool editor_mode::catenary_can_redo() const { return m_catenary_editor && false == m_catenary_editor->m_catenary.redo.empty(); }
int editor_mode::catenary_page() { return catenary_tool().m_catenary.page; }
int editor_mode::catenary_gantry_page() { return catenary_tool().m_catenary.gantry_page; }
void editor_mode::catenary_choose_page(int const Page) { catenary_tool().catenary_choose_page(Page); }
bool editor_mode::catenary_on_key(int const Key, int const Action, int const Mods) { return catenary_tool().catenary_on_key(Key, Action, Mods); }
bool editor_mode::catenary_command(editor_commands::command const Id) { return catenary_tool().catenary_command(Id); }
std::string editor_mode::catenary_mode_name() const { return m_catenary_editor ? m_catenary_editor->catenary_mode_name() : STR_C("Catenary: LMB by the track places a pole on that side, LMB on a pole selects it"); }
void editor_mode::catenary_key_hints(std::vector<key_hint> &Hints) const
{
	if (m_catenary_editor)
		m_catenary_editor->catenary_key_hints(Hints);
}

// the power lines (application/editormodepower.h)

power_editor &editor_mode::power_tool()
{
	if (false == static_cast<bool>(m_power_editor))
		m_power_editor = std::make_shared<power_editor>(static_cast<editor_services &>(*this));
	return *m_power_editor;
}

void editor_mode::power_update()
{
	power_tool().update();
}

void editor_mode::power_click()
{
	power_tool().click();
}

void editor_mode::render_power_tool_options()
{
	power_tool().render_tool_options();
}

void editor_mode::render_power_selection()
{
	power_tool().render_selection();
}

bool editor_mode::power_delete_selected()
{
	return power_tool().delete_selected();
}

bool editor_mode::power_pick_instance(scene::basic_node const *Node)
{
	return power_tool().pick_instance(Node);
}

bool editor_mode::power_undo()
{
	return power_tool().undo();
}

bool editor_mode::power_has_undo() const
{
	return m_power_editor && m_power_editor->has_undo();
}

bool editor_mode::power_on_key(int const Key, int const Action, int const Mods)
{
	return power_tool().on_key(Key, Action, Mods);
}

bool editor_mode::power_command(editor_commands::command const Id)
{
	return power_tool().command(Id);
}

int editor_mode::power_page() const
{
	return m_power_editor ? static_cast<int>(m_power_editor->chosen_page()) : 0;
}

void editor_mode::power_choose_page(int const Page)
{
	power_tool().choose_page(static_cast<power_editor::page>(Page));
}

int editor_mode::power_tool_index() const
{
	return m_power_editor ? static_cast<int>(m_power_editor->chosen_tool()) : static_cast<int>(power_editor::tool::pole);
}

void editor_mode::power_choose_tool(int const Tool)
{
	power_tool().choose_tool(static_cast<power_editor::tool>(Tool));
}

void editor_mode::power_leave() const
{
	if (m_power_editor)
		m_power_editor->leave();
}

// the roads (application/editormoderoad.h): the history and the models they reach the editor for

void editor_mode::push_road_snapshot(editor_road::record Record)
{
	if (Record.empty())
		return;

	trim_history();

	// the entry is listed under the name of the first thing it's about
	scene::basic_node const *node{nullptr};
	if (false == Record.roads.empty())
		node = Record.roads.front().first;
	else if (false == Record.roads_created.empty())
		node = Record.roads_created.front();
	else if (false == Record.roads_removed.empty())
		node = Record.roads_removed.front();
	else if (false == Record.junctions.empty())
		node = Record.junctions.front().first;
	else if (false == Record.junctions_created.empty())
		node = Record.junctions_created.front();
	else if (false == Record.junctions_removed.empty())
		node = Record.junctions_removed.front();
	else if (false == Record.points.empty())
		node = Record.points.front().first;
	else if (false == Record.points_created.empty())
		node = Record.points_created.front();
	else
		node = Record.points_removed.front();
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::RoadEdit;
	snap.node_name = node->name();
	snap.position = node->location();
	snap.roads = std::move(Record);
	m_history.push_back(std::move(snap));
	g_redo.clear();
	// the roads changed are brought to the rails they cross, once the change is done
	crossings_changed(m_history.back().roads);
}

void editor_mode::restore_road_snapshot(EditorSnapshot const &Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo)
{
	if (Snapshot.roads.empty())
		return;
	EditorSnapshot opposite{Snapshot};
	opposite.roads = roadTool->Restore(Snapshot.roads, Undo);
	Opposite.push_back(std::move(opposite));
}

std::size_t editor_mode::history_room(std::size_t const Steps)
{
	// so many more steps fit without the oldest being dropped while they're made: the count kept stays a place in the history
	auto const most{static_cast<std::size_t>(std::max(0, m_max_history_size))};
	trim_history_to(most > Steps ? most - Steps : 0);
	m_history_room_from = m_history.size();
	m_history_room_to = m_history.size() + Steps;
	return m_history.size();
}

void editor_mode::history_join_since(std::size_t const Before)
{
	for (auto i = Before + 1; i < m_history.size(); ++i)
		m_history[i].joined = true;
}

std::set<std::string, std::less<>> editor_mode::history_names() const
{
	std::set<std::string, std::less<>> names;
	history_steps::add_names(m_history, names);
	history_steps::add_names(g_redo, names);
	return names;
}

void editor_mode::add_model(TAnimModel &Model)
{
	add_to_hierarchy(&Model);
}

void editor_mode::push_models_snapshot(std::vector<TAnimModel *> const &Made)
{
	if (Made.empty())
		return;
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	for (auto *model : Made)
	{
		EditorSnapshot::array_copy copy;
		copy.model = model;
		copy.uuid = model->uuid;
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
	}
	trim_history();
	m_history.push_back(std::move(step));
	g_redo.clear();
}

void editor_mode::model_changes(TAnimModel &Model)
{
	push_snapshot(&Model);
}

void editor_mode::model_added(TAnimModel &Model)
{
	add_to_hierarchy(&Model);
	push_snapshot(&Model, EditorSnapshot::Action::Add);
}

// whether the step on the end of the history gives a road other ways for the buses while it has vehicles on it
bool editor_mode::bus_paths_in_use(std::vector<EditorSnapshot> const &Steps, bool const Undo)
{
	for (auto step{Steps.rbegin()}; step != Steps.rend(); ++step)
	{
		// of the steps made together the ones done again have the mark of it from the second on, the ones taken back up to the last but one
		if (false == Undo && step != Steps.rbegin() && false == step->joined)
			break;
		if (auto const refusal{RoadTool::BusPathsInUse(step->roads)}; false == refusal.empty())
		{
			roadTool->Tell(refusal);
			// the panel of the roads is there only in its own area
			ui()->set_status(refusal, true);
			return true;
		}
		if (Undo && false == step->joined)
			break;
	}
	return false;
}

void editor_mode::remove_models(std::vector<TAnimModel *> const &Models)
{
	// the models go in a step of the history which keeps what puts each back
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	step.copies_removed = true;
	for (auto *model : Models)
	{
		if (m_node == model)
		{
			m_node = nullptr;
			ui()->set_node(nullptr);
		}
		EditorSnapshot::array_copy copy;
		copy.uuid = model->uuid;
		model->export_as_text(copy.serialized);
		copy.name = model->name();
		copy.position = model->location();
		copy.rotation = model->Angles();
		copy.scale = model->Scale();
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
		erase_model(model);
	}
	terrain_history_step();
	trim_history();
	m_history.push_back(std::move(step));
	g_redo.clear();
}

void editor_mode::shape_naturally(heightmap::modifier &Modifier) const
{
	Modifier.natural = terrainTool->NaturalShape();
}
