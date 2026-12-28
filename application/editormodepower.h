/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The power lines of the editor (energetyka, F8): its state and workings. The editor (editormode.h) holds it behind a
// pointer and calls it through a few fixed hooks, as it does the catenary, so a change here rebuilds only
// editormodepower.cpp, and it reaches the editor through its services (`e`, application/editortool.h). The hooks are in
// application/editormodehooks.cpp.
// The field of work has a page for each voltage, whose poles and conductors are those of the catalogue
// (data/powerline_catalog.txt): nN, the low voltage lines and the street lighting; SN, the medium voltage, the poles with a
// crossarm and the bare conductors; WN, the high voltage, the lattice towers with their phases and earth wires.
// On each the poles are put down from the catalogue and the conductors hung from pole to pole (world/powerline_pole.h,
// world/powerline_node.h); a change is taken back with Ctrl+Z, from the tool's own list of changes.

#pragma once

#include "application/editorpowerwizard.h"
#include "application/editortool.h"
#include "editor/editorCommands.hpp"
#include "world/powerline_line.h"
#include "world/powerline_poleentry.h"

#include <array>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

class powerline_node;
class screen_projection; // application/editorprojection.h
class powerpole_node;

struct power_editor
{
	explicit power_editor(editor_services &Editor) : e{Editor}
	{
		draw_lean();
	}
	// the pages of the field of work, by the voltage
	enum class page
	{
		low, // nN
		medium, // SN
		high // WN
	};
	// what the left button does, on each page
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
		std::string luminaire_code; // of a choice kept while another page is shown: the catalogue may be read anew meanwhile
		bool other_side{false}; // the arm reaches out to the other side of the line
		bool yaw_follows{true}; // turned along the line from the pole before; otherwise by yaw
		float yaw{0.0f}; // degrees
		bool lean{true}; // set a little off the upright, at random, as no pole is set quite straight
		float most_lean{1.0f}; // degrees, the most it's off
		int conductor{0}; // of the conductors of the catalogue; of a tower, that of its phases
		int earth_wire{0}; // of the conductors of the catalogue: the earth wires of a tower
		// on WN: the conductor or the earth wire is the one chosen in the list, kept when another tower of the voltage is taken
		bool conductor_by_hand{false};
		bool earth_by_hand{false};
		int wires_voltage{0}; // kV, of the tower they were taken for, 0: none yet
	};

  private:
	editor_services &e;
	page m_page{page::low};
	tool m_tool{tool::pole};
	pole_choice m_choice; // of the page shown
	// the choices of the pages, each kept while another one is shown; none until the page is shown first
	std::array<std::optional<pole_choice>, 3> m_choices;
	bool m_carry{true}; // the pole tool hangs the conductor on from the pole put down before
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
	// for each conductor of the catalogue, why the pole of the options can't start or end a line of it (empty: it can)
	std::vector<std::string> m_end_problems;
	// for each pole of the family of the options, it's too weak to start or end a line of the chosen conductor; the check
	// it was worked out for
	std::vector<bool> m_weak_poles;
	std::string m_weak_checked;
	glm::dvec2 m_next_lean{0.0}; // how the next pole leans (powerline::PoleEntry::lean), drawn as the one before is put down
	// the lamp of the selected pole the next LMB on the ground points its arm to, -1: none
	int m_aiming{-1};
	// the arm and the luminaire a lamp added to the selected pole is made of
	int m_added_arm{0};
	int m_added_luminaire{0};
	// the luminaires drawn with the models of the scenery (powerline::Luminaire::model) are listed too
	bool m_model_luminaires{false};
	int m_dragged_lamp{-1}; // the lamp whose heading is being dragged, -1: none
	float m_heading_dragged{0.0f}; // degrees, its heading as it's dragged: the model is made once it's let go
	power_luminaire_wizard m_wizard; // the window adding a luminaire of a model of the game

  public:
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
		glm::dvec2 lean{0.0};
	};

	// --- the hooks of editor_mode ---
	void update();
	void click();
	void render_tool_options();
	void render_selection();
	// WholeLines: a pole goes with the whole lines hung on it, otherwise with its spans (a line through it parts in two)
	bool delete_selected(bool WholeLines = false);
	// with nothing selected, the pole or the conductor tool deletes the pole under the cursor, or the last one its line put
	// down; false when there's none
	bool delete_at_hand(bool WholeLines = false);
	// a click elsewhere in the editor met the model of a pole (made by the pole, not edited by itself): the power lines become
	// the field of work with the pole selected. False when the node isn't the model of a pole
	bool pick_instance(scene::basic_node const *Node);
	// Del has something to delete: the selected pole or line, or the pole at hand of the pole or the conductor tool
	bool can_delete() const
	{
		return m_selected_pole != nullptr || m_selected_line != nullptr || (m_tool != tool::select && (m_hover_pole != nullptr || false == m_run_placed.empty()));
	}
	bool undo();
	bool has_undo() const
	{
		return false == m_undo.empty();
	}
	bool on_key(int Key, int Action, int Mods);
	bool command(editor_commands::command Id);
	page chosen_page() const { return m_page; }
	tool chosen_tool() const { return m_tool; }
	void choose_page(page Page);
	void choose_tool(tool Tool);
	// the run of the conductors ends: the next pole starts a new one
	void end_run();
	// the field of work is left: what's going on ends, the selection stays
	void leave();
	// the commands of the editor's self test (EU07_EDITOR_SELFTEST) for the power lines, what the panels do:
	//   powerselect <x> <y> <z>   the pole nearest to the point selected
	//   powerlean <x> <z>         the selected pole leant so
	//   powerlamp add <arm> <luminaire> | turn <lamp> <deg> | remove <lamp> | aim <lamp>   (lamps from 1)
	//   powerpage <low|medium|high>   the page of the voltage
	//   powerdump                 the entry of the selected pole in the log
	// false when the command isn't one of them
	bool selftest(std::string const &Command, std::istringstream &Words);

  private:
	mutable std::string m_status; // the last status told, for the self-test. NOSONAR: told and read on the UI thread only
	// the parts of selftest(): the commands choosing things (false when the command isn't one of them), powerchoose,
	// the commands writing the state in the log (the same), and powerlamp <What> on the Pole (true when it's done)
	bool selftest_choice(std::string_view Command, std::istringstream &Words);
	void selftest_choose(std::istringstream &Words);
	bool selftest_state(std::string_view Command) const;
	bool selftest_lamp(powerpole_node &Pole, std::string_view What, std::istringstream &Words);
	// the spec of the pole of the options, nullopt when the catalogue has nothing to make it of
	std::optional<powerline::PoleSpec> chosen_spec() const;
	powerline::Conductor const *chosen_conductor() const;
	// the conductor hung from a fixing of a tower: the one of its phases, or the Earth wire
	powerline::Conductor const *chosen_conductor(bool Earth) const;
	// what a page starts with
	static pole_choice first_choice(page Page);
	// the conductors the Tower is made for, by its entry in the catalogue; those chosen by hand stay within a voltage. true when
	// ones chosen by hand were replaced
	bool take_wires_of(powerline::LatticePole const &Tower);
	// the options take the tower of the Index in the catalogue with its conductors, as take_wires_of()
	bool take_tower(int Index);
	// the conductors chosen, for the status; Replaced: they came instead of the ones chosen by hand
	std::string wires_text(bool Replaced) const;
	// how high the next pole is drawn over the view (m)
	double planned_height() const;
	// whether the pole of the options can be made, checked again when the options change
	void check_choice();
	void check_weak_poles(powerline::PoleSpec const &Spec);
	void draw_overlay() const;
	// the parts of the overlay: the lines and the poles near the Camera, and what the tool shows at the cursor
	void draw_lines(ImDrawList *Drawlist, screen_projection const &Projection, glm::dvec3 const &Camera, float Scale) const;
	void draw_poles(ImDrawList *Drawlist, screen_projection const &Projection, glm::dvec3 const &Camera, float Scale) const;
	void draw_at_cursor(ImDrawList *Drawlist, screen_projection const &Projection, float Scale) const;
	// the span from the end of the run to the Target, checked: the conductors clear the ground in every state they sag in,
	// the pole before it bears what they pull with; the Target as an end of the line only warned of
	span_verdict check_span(span_target const &Target) const;
	// the pole of the options as it would stand at Foot
	span_target planned_pole(glm::dvec3 const &Foot) const;
	static span_target standing_pole(powerpole_node const &Pole);
	// the page the pole belongs to; the one shown, unless it is WN, for a pole with neither a crossarm nor a clamp
	page page_of(powerline::PoleSpec const &Spec) const;
	// the turn of a pole put down at Foot: along the line from the end of the run, or as the options set it
	double planned_yaw(glm::dvec3 const &Foot) const;
	void find_hover();
	powerpole_node *pole_at_cursor() const;
	powerline_node *line_at_cursor() const;

	powerpole_node *create_pole(powerline::PoleEntry const &Entry);
	powerline_node *create_line(powerline::LineDefinition const &Line);
	void redefine_pole(powerpole_node &Pole, powerline::PoleEntry const &Entry);
	void redefine_line(powerline_node &Line, powerline::LineDefinition const &Definition);
	// the lines naming the pole follow it: their points written where its fixings are now, which were Before
	void lines_follow(powerpole_node const &Pole, std::vector<glm::dvec3> const &Before);
	void place_pole(glm::dvec3 const &Foot);
	// the lean of the next pole, at random within the options, or none
	void draw_lean();
	// the selected pole with its lamps as Lamps has them, when it can be made so (the model is made, the lamps don't run
	// into each other); otherwise false and the reason in the status
	bool refit_lamps(powerpole_node &Pole, std::vector<powerline::LampSpec> const &Lamps);
	// the arm of the lamp Index of the pole turned to reach out over Ground
	void aim_lamp(powerpole_node &Pole, int Index, glm::dvec3 const &Ground);
	// the lamp added to the pole where it has room (free_heading()); false and the reason in the status when it has none
	bool add_lamp(powerpole_node &Pole, powerline::LampSpec Lamp);
	// the arm of the lamp Index turned to Heading (degrees)
	bool turn_lamp(powerpole_node &Pole, int Index, double Heading);
	bool remove_lamp(powerpole_node &Pole, int Index);
	// the first heading of a lamp added to the pole its lamps leave room for, nullopt when there's none
	std::optional<double> free_heading(powerpole_node const &Pole, powerline::LampSpec Lamp) const;
	// the run goes on to the pole: the conductors are hung on it from the pole before
	void run_to(powerpole_node &Pole);
	// a run starting at the Pole is of the page of the pole (page_of(); one it has just put down is of the page shown) and, from a
	// tower, of its conductors; the pole put down next is the one chosen on that page. As take_wires_of()
	bool take_page_of(powerpole_node const &Pole);
	// why the line can't be given the conductor chosen on the page shown, empty when it can
	std::string other_page_problem(powerline::LineDefinition const &Line) const;
	// the pole of the run put down by the tool turned along the line, between the poles before and after it
	void turn_along(std::size_t Index);
	void select(powerpole_node *Pole, powerline_node *Line);
	void remove_pole(powerpole_node &Pole, bool WholeLines);
	void remove_line(powerline_node &Line);
	void status(std::string const &Text, bool Error = false) const;

	void render_page();
	void render_pole_options();
	void render_tower_options();
	// the rows of the turn and of the lean, in the table of the options
	void render_turn_options();
	void render_lean_options();
	// what's wrong with the pole of the options, and the switch of the conductor carried on
	void render_pole_check();
	void render_wire_options();
	void render_pole_selection(powerpole_node &Pole);
	void render_lean(powerpole_node &Pole);
	void render_lamps(powerpole_node &Pole);
	// true when the lamps of the pole changed, so the list is drawn again the next frame
	bool render_lamp(powerpole_node &Pole, int Index);
	void render_added_lamp(powerpole_node &Pole);
	// the luminaire of the catalogue chosen in a combo, those with models listed when m_model_luminaires is set, and the
	// switch of it beside it
	void luminaire_choice(char const *Id, int &Chosen) const;
	// the luminaire of the code, just added to the catalogue, chosen for the next pole and the lamp added
	void take_added_luminaire(std::string_view Code);
	void render_line_selection(powerline_node &Line);
};
