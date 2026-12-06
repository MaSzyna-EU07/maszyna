/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The power lines of the editor (energetyka, F7): its state and workings. The editor (editormode.h) holds it behind a
// pointer and calls it through a few fixed hooks, as it does the catenary, so a change here rebuilds only
// editormodepower.cpp. The tool is a friend of editor_mode and reaches the editor through `e`.
// The field of work has a page for each voltage: nN, the low voltage lines and the street lighting, whose poles and
// conductors are those of the catalogue (data/powerline_catalog.txt); SN and WN, the medium and the high voltage, empty yet.
// On nN the poles are put down from the catalogue and the conductors hung from pole to pole (world/powerline_pole.h,
// world/powerline_node.h); a change is taken back with Ctrl+Z, from the tool's own list of changes.

#pragma once

#include "application/editormode.h"
#include "world/powerline_line.h"
#include "world/powerline_poleentry.h"

#include <optional>
#include <string>
#include <vector>

class powerline_node;
class powerpole_node;

struct power_editor
{
	explicit power_editor(editor_mode &Editor) : e{Editor} {}
	editor_mode &e;

	// the pages of the field of work, by the voltage
	enum class page
	{
		low, // nN
		medium, // SN
		high // WN
	};
	// what the left button does on the nN page
	enum class tool
	{
		select,
		pole,
		wire
	};
	// a change of a pole or a line, as it was before: taken back with the others of its group
	struct change
	{
		int group{0};
		powerpole_node *pole{nullptr};
		powerline_node *line{nullptr};
		std::optional<powerline::PoleEntry> pole_before; // the pole as it was, when it was changed
		std::optional<powerline::LineDefinition> line_before; // the line as it was, when it was changed
		bool created{false}; // made by the change: taken back, it's removed
		bool removed{false}; // removed by the change: taken back, it's there again
	};
	// the pole put down next, as the tool options set it
	struct pole_choice
	{
		int family{0}; // powerline::PoleFamily
		int code{0}; // of the poles of the family in the catalogue
		int fitting{1}; // powerline::Fitting
		int clamp{0}; // of the clamps of the catalogue
		int crossarm{0}; // of the crossarms of the catalogue
		bool lamp{false}; // an arm with a luminaire
		int arm{0};
		int luminaire{0};
		bool other_side{false}; // the arm reaches out to the other side of the line
		bool yaw_follows{true}; // turned along the line from the pole before; otherwise by yaw
		float yaw{0.0f}; // degrees
	};

	page m_page{page::low};
	tool m_tool{tool::pole};
	pole_choice m_choice;
	bool m_carry{true}; // the pole tool hangs the conductor on from the pole put down before
	int m_conductor{0}; // of the conductors of the catalogue
	// the run being hung: the poles it went through, the lines of its conductors (one a fixing of its first pole)
	std::vector<powerpole_node *> m_run_poles;
	std::vector<powerline_node *> m_run;
	std::vector<powerpole_node *> m_run_placed; // the poles of the run put down by the tool, which it may turn along the line
	powerpole_node *m_selected_pole{nullptr};
	powerline_node *m_selected_line{nullptr};
	powerpole_node *m_hover_pole{nullptr};
	powerline_node *m_hover_line{nullptr};
	std::vector<change> m_undo;
	int m_group{0};
	// the check of the pole of the options: its spec as text and why it can't be made (empty: it can)
	std::string m_checked;
	std::string m_problem;
	std::vector<glm::dvec3> m_chosen_fixings; // where the conductors are fixed on it, in its own axes

	// what hanging the run on to a pole would do: why it can't be hung (empty: it can) and what it then holds against
	struct span_verdict
	{
		double length{0.0}; // m, level
		std::string problem;
		std::string warning;
	};
	// a pole put down at Foot (or one standing there), of the Spec turned by Yaw, its Fixings in the axes of the scenery
	struct span_target
	{
		glm::dvec3 foot{0.0};
		std::vector<glm::dvec3> fixings;
		powerline::PoleSpec spec;
		double yaw{0.0};
	};

	// --- the hooks of editor_mode ---
	void update();
	void click();
	void render_tool_options();
	void render_selection();
	bool delete_selected();
	bool undo();
	bool has_undo() const
	{
		return false == m_undo.empty();
	}
	bool on_key(int Key, int Action, int Mods);
	bool command(editor_commands::command Id);
	void choose_page(page Page);
	void choose_tool(tool Tool);
	// the run of the conductors ends: the next pole starts a new one
	void end_run();
	// the field of work is left: what's going on ends, the selection stays
	void leave();

  private:
	// the spec of the pole of the options, nullopt when the catalogue has nothing to make it of
	std::optional<powerline::PoleSpec> chosen_spec() const;
	powerline::Conductor const *chosen_conductor() const;
	// whether the pole of the options can be made, checked again when the options change
	void check_choice();
	void draw_overlay() const;
	// the span from the end of the run to the Target, checked: the conductors clear the ground in every state they sag in,
	// the pole before it bears what they pull with; the Target as an end of the line only warned of
	span_verdict check_span(span_target const &Target) const;
	// the pole of the options as it would stand at Foot
	span_target planned_pole(glm::dvec3 const &Foot) const;
	static span_target standing_pole(powerpole_node const &Pole);
	// the turn of a pole put down at Foot: along the line from the end of the run, or as the options set it
	double planned_yaw(glm::dvec3 const &Foot) const;
	void find_hover();
	powerpole_node *pole_at_cursor() const;
	powerline_node *line_at_cursor() const;

	powerpole_node *create_pole(powerline::PoleEntry const &Entry);
	powerline_node *create_line(powerline::LineDefinition const &Line);
	void redefine_pole(powerpole_node &Pole, powerline::PoleEntry const &Entry);
	void redefine_line(powerline_node &Line, powerline::LineDefinition const &Definition);
	// the lines naming the pole follow it: their points written where its fixings are now
	void lines_follow(powerpole_node const &Pole);
	void place_pole(glm::dvec3 const &Foot);
	// the run goes on to the pole: the conductors are hung on it from the pole before
	void run_to(powerpole_node &Pole);
	// the pole of the run put down by the tool turned along the line, between the poles before and after it
	void turn_along(std::size_t Index);
	void select(powerpole_node *Pole, powerline_node *Line);
	void remove_pole(powerpole_node &Pole);
	void remove_line(powerline_node &Line);
	void status(std::string const &Text, bool Error = false) const;

	void render_low_page();
	void render_pole_options();
	void render_wire_options();
	void render_pole_selection(powerpole_node &Pole);
	void render_line_selection(powerline_node &Line);
};
