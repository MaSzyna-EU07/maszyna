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
#include "application/editormodecatenary.h"
#include "application/editormodepower.h"
#include "utilities/translation.h"

#include <memory>
#include <string>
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
void editor_mode::render_catenary_ui() { catenary_tool().render_catenary_ui(); }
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
