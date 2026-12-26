/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodepower.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "model/AnimModel.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/powerline_catalog.h"
#include "world/powerline_lattice.h"
#include "world/powerline_model.h"
#include "world/powerline_node.h"
#include "world/powerline_pole.h"
#include "world/powerline_run.h"
#include "world/powerline_span.h"
#include "world/Traction.h"
#include "imgui/imgui.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>
#include <initializer_list>
#include <numbers>
#include <set>
#include <string>
#include <utility>

namespace
{

// how far from the camera the poles and the lines are drawn over the view and can be picked (m)
double constexpr kRange{1500.0};
// how near the cursor a pole or a line is picked (pixels at the scale 1)
float constexpr kPick{10.0f};
// how high a pole without fixings is drawn over the view (m)
double constexpr kBarePole{8.0};

// the codes of the poles of a family (powerline::PoleFamily) in the catalogue, in its order
std::vector<std::string> family_codes(powerline::Catalog const &Catalogue, int const Family)
{
	std::vector<std::string> codes;
	auto const add = [&codes](auto const &List) {
		for (auto const &item : List)
			codes.push_back(item.info.code);
	};
	switch (static_cast<powerline::PoleFamily>(Family))
	{
	case powerline::PoleFamily::spun:
		add(Catalogue.SpunPoles());
		break;
	case powerline::PoleFamily::zn:
		add(Catalogue.ZnPoles());
		break;
	case powerline::PoleFamily::lighting:
		add(Catalogue.LightingPoles());
		break;
	case powerline::PoleFamily::steel:
		add(Catalogue.SteelPoles());
		break;
	case powerline::PoleFamily::lattice:
		add(Catalogue.LatticePoles());
		break;
	}
	return codes;
}

template <typename List> std::vector<std::string> codes_of(List const &Items)
{
	std::vector<std::string> codes;
	for (auto const &item : Items)
		codes.push_back(item.info.code);
	return codes;
}

// for each conductor of the catalogue, it's one of a high voltage line: some tower names it as its own
std::vector<bool> high_voltage_wires(powerline::Catalog const &Catalogue)
{
	std::vector<bool> high;
	for (auto const &wire : Catalogue.Conductors())
		high.push_back(std::ranges::any_of(Catalogue.LatticePoles(), [&wire](powerline::LatticePole const &Pole) { return Pole.phaseWire == wire.info.code || Pole.earthWire == wire.info.code; }));
	return high;
}

int index_of(std::vector<std::string> const &Codes, std::string_view const Code)
{
	auto const found{std::ranges::find(Codes, Code)};
	return found != Codes.end() ? static_cast<int>(std::distance(Codes.begin(), found)) : 0;
}

// a combo of the codes, of those Listed says (all when it's empty), those Marked says in the colour of what can't be done;
// true when another one is chosen. The one chosen is shown even when it isn't listed
bool code_combo(char const *Id, std::vector<std::string> const &Codes, int &Chosen, std::vector<bool> const &Listed = {}, std::vector<bool> const &Marked = {})
{
	if (Codes.empty())
	{
		ImGui::TextDisabled("%s", STR_C("none in the catalogue"));
		return false;
	}
	Chosen = std::clamp(Chosen, 0, static_cast<int>(Codes.size()) - 1);
	auto const marked = [&Marked](int const Index) { return static_cast<std::size_t>(Index) < Marked.size() && Marked[static_cast<std::size_t>(Index)]; };
	auto changed{false};
	if (marked(Chosen))
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(overlay_color::invalid));
	auto const open{ImGui::BeginCombo(Id, Codes[Chosen].c_str())};
	if (marked(Chosen))
		ImGui::PopStyleColor();
	if (open)
	{
		for (int index = 0; index < static_cast<int>(Codes.size()); ++index)
		{
			if (false == Listed.empty() && false == Listed[static_cast<std::size_t>(index)])
				continue;
			auto const chosen{index == Chosen};
			if (marked(index))
				ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(overlay_color::invalid));
			auto const picked{ImGui::Selectable(Codes[index].c_str(), chosen)};
			if (marked(index))
				ImGui::PopStyleColor();
			if (picked && false == chosen)
			{
				Chosen = index;
				changed = true;
			}
			if (chosen)
				ImGui::SetItemDefaultFocus();
		}
		ImGui::EndCombo();
	}
	return changed;
}

// the row of the switch listing the luminaires drawn with the models of the scenery; Label is "<name>##<id>" for field_row
void models_switch(char const *Label, bool &Models)
{
	field_row(Label);
	ImGui::Checkbox(std::strstr(Label, "##"), &Models);
	item_tooltip("The luminaires drawn with the models of the scenery are listed too: those of the PRL (models/elektryczne/latarnie_cnodax) and those a set of models brings in its catalogue. Where the game hasn't the model, the luminaire is a box of its size");
}

// the turn of a pole (degrees, as an instance is turned) which lays its x axis, the run of the line, along Direction
double yaw_along(glm::dvec3 const &Direction)
{
	return glm::degrees(std::atan2(-Direction.z, Direction.x));
}

glm::dvec3 plan(glm::dvec3 const &Vector)
{
	return {Vector.x, 0.0, Vector.z};
}

// the unit vector along Vector in plan, or none when Vector is under a centimetre long in plan
glm::dvec3 plan_direction(glm::dvec3 const &Vector)
{
	auto const flat{plan(Vector)};
	if (glm::length(flat) <= 0.01)
		return glm::dvec3{0.0};
	return glm::normalize(flat);
}

// the distance on the screen from Point to the segment from A to B
float segment_distance(ImVec2 const &Point, ImVec2 const &A, ImVec2 const &B)
{
	glm::vec2 const a{A.x, A.y};
	glm::vec2 const b{B.x, B.y};
	glm::vec2 const p{Point.x, Point.y};
	auto const along{b - a};
	auto const length2{glm::dot(along, along)};
	auto const t{length2 > 0.0f ? std::clamp(glm::dot(p - a, along) / length2, 0.0f, 1.0f) : 0.0f};
	return glm::distance(p, a + along * t);
}

// the top of a pole as it's drawn over the view: its highest fixing, or a little over the ground
glm::dvec3 pole_top(powerpole_node const &Pole)
{
	auto const &entry{Pole.Definition()};
	auto height{kBarePole};
	if (auto const fixings{Pole.Fixings()}; false == fixings.empty())
		height = std::ranges::max(fixings, {}, [](glm::dvec3 const &Fixing) { return Fixing.y; }).y - entry.position.y + 0.5;
	// up the pole as it leans
	return entry.position + glm::dvec3{powerline::PoleTurn(entry.yaw, entry.lean) * glm::dvec4{0.0, height, 0.0, 0.0}};
}

bool shown(powerpole_node const *Pole)
{
	return Pole != nullptr && false == Pole->editorRemoved;
}

bool shown(powerline_node const *Line)
{
	return Line != nullptr && false == Line->editorRemoved;
}

bool editable(scene::basic_node const &Node, std::string &Reason)
{
	if (simulation::Region == nullptr)
	{
		Reason = STR("No scenery is loaded");
		return false;
	}
	return scene::Layers.editable(&Node, &Reason);
}

// the lines hung on a pole
std::vector<powerline_node *> hungOn(powerpole_node const &Pole)
{
	std::vector<powerline_node *> hung;
	for (auto *line : simulation::PowerLines.sequence())
	{
		if (shown(line) && std::ranges::any_of(line->Definition().points, [&Pole](powerline::LinePoint const &Point) { return Point.pole == Pole.name(); }))
			hung.push_back(line);
	}
	return hung;
}

// of a pole and the lines hung on it, which deleting the pole changes, the first that can't be edited; nullptr if all can
scene::basic_node const *lockedOf(powerpole_node const &Pole, std::string &Reason)
{
	if (false == editable(Pole, Reason))
		return &Pole;
	for (auto const *line : hungOn(Pole))
	{
		if (false == editable(*line, Reason))
			return line;
	}
	return nullptr;
}

std::string end_problem(powerline::Conductor const &Wire, std::vector<glm::dvec3> const &Fixings, powerline::PoleSpec const &Spec);

} // namespace

// --- the choice of the tool options ---

std::optional<powerline::PoleSpec> power_editor::chosen_spec() const
{
	auto const &catalogue{PowerlineCatalogue()};
	auto const codes{family_codes(catalogue, m_choice.family)};
	if (codes.empty())
		return std::nullopt;
	powerline::PoleSpec spec;
	spec.family = static_cast<powerline::PoleFamily>(m_choice.family);
	spec.code = codes[std::clamp(m_choice.code, 0, static_cast<int>(codes.size()) - 1)];
	// a tower has its own arms and takes no lamp
	if (spec.family == powerline::PoleFamily::lattice)
		return spec;
	if (auto const fitting{static_cast<powerline::Fitting>(m_choice.fitting)}; fitting == powerline::Fitting::clamp && false == catalogue.Clamps().empty())
	{
		spec.fitting = fitting;
		spec.fittingCode = catalogue.Clamps()[std::clamp(m_choice.clamp, 0, static_cast<int>(catalogue.Clamps().size()) - 1)].info.code;
	}
	else if (fitting == powerline::Fitting::crossarm && false == catalogue.Crossarms().empty())
	{
		spec.fitting = fitting;
		spec.fittingCode = catalogue.Crossarms()[std::clamp(m_choice.crossarm, 0, static_cast<int>(catalogue.Crossarms().size()) - 1)].info.code;
	}
	if (m_choice.lamp && false == catalogue.Arms().empty() && false == catalogue.Luminaires().empty())
	{
		powerline::LampSpec lamp;
		lamp.arm = catalogue.Arms()[std::clamp(m_choice.arm, 0, static_cast<int>(catalogue.Arms().size()) - 1)].info.code;
		lamp.luminaire = catalogue.Luminaires()[std::clamp(m_choice.luminaire, 0, static_cast<int>(catalogue.Luminaires().size()) - 1)].info.code;
		lamp.heading = m_choice.other_side ? 180.0 : 0.0;
		spec.lamps.push_back(lamp);
	}
	return spec;
}

namespace
{

// the pole as a line goes over it
powerline::RunPole run_pole(powerline::PoleSpec const &Spec, std::vector<glm::dvec3> Fixings)
{
	return {Spec.family == powerline::PoleFamily::lattice ? PowerlineCatalogue().FindLattice(Spec.code) : nullptr, std::move(Fixings)};
}

} // namespace

powerline::Conductor const *power_editor::chosen_conductor() const
{
	return chosen_conductor(false);
}

powerline::Conductor const *power_editor::chosen_conductor(bool const Earth) const
{
	auto const &conductors{PowerlineCatalogue().Conductors()};
	if (conductors.empty())
		return nullptr;
	return &conductors[std::clamp(Earth ? m_choice.earth_wire : m_choice.conductor, 0, static_cast<int>(conductors.size()) - 1)];
}

power_editor::pole_choice power_editor::first_choice(page const Page)
{
	pole_choice choice;
	if (Page == page::medium)
	{
		// the bare conductors on a crossarm
		choice.fitting = static_cast<int>(powerline::Fitting::crossarm);
		auto const &wires{PowerlineCatalogue().Conductors()};
		if (auto const bare{std::ranges::find(wires, powerline::ConductorKind::bare, &powerline::Conductor::kind)}; bare != wires.end())
			choice.conductor = static_cast<int>(std::distance(wires.begin(), bare));
	}
	else if (Page == page::high)
	{
		choice.family = static_cast<int>(powerline::PoleFamily::lattice);
		choice.fitting = static_cast<int>(powerline::Fitting::none);
		choice.lean = false;
	}
	return choice;
}

bool power_editor::take_wires_of(powerline::LatticePole const &Tower)
{
	auto const by_hand{std::pair{m_choice.conductor_by_hand, m_choice.earth_by_hand}};
	auto const before{std::pair{m_choice.conductor, m_choice.earth_wire}};
	if (m_choice.wires_voltage != Tower.voltage)
	{
		// those chosen for a line of another voltage aren't for this one
		m_choice.wires_voltage = Tower.voltage;
		m_choice.conductor_by_hand = false;
		m_choice.earth_by_hand = false;
	}
	auto const wires{codes_of(PowerlineCatalogue().Conductors())};
	if (false == m_choice.conductor_by_hand)
		m_choice.conductor = index_of(wires, Tower.phaseWire);
	if (false == m_choice.earth_by_hand)
		m_choice.earth_wire = index_of(wires, Tower.earthWire);
	return (by_hand.first && before.first != m_choice.conductor) || (by_hand.second && before.second != m_choice.earth_wire);
}

bool power_editor::take_tower(int const Index)
{
	auto const &towers{PowerlineCatalogue().LatticePoles()};
	if (towers.empty())
		return false;
	m_choice.code = std::clamp(Index, 0, static_cast<int>(towers.size()) - 1);
	return take_wires_of(towers[static_cast<std::size_t>(m_choice.code)]);
}

std::string power_editor::wires_text(bool const Replaced) const
{
	auto const *const wire{chosen_conductor()};
	auto const *const earth{chosen_conductor(true)};
	if (wire == nullptr || earth == nullptr)
		return {};
	return format(Replaced ? STR_C("Those of this tower instead of the ones chosen: %s, earth wires: %s") : STR_C("Conductors: %s, earth wires: %s"), wire->info.code.c_str(), earth->info.code.c_str());
}

double power_editor::planned_height() const
{
	if (m_page != page::high || m_chosen_fixings.empty())
		return kBarePole;
	return std::ranges::max(m_chosen_fixings, {}, &glm::dvec3::y).y;
}

void power_editor::check_choice()
{
	auto const spec{chosen_spec()};
	if (false == spec.has_value())
	{
		m_checked.clear();
		m_chosen_fixings.clear();
		m_problem = STR("The catalogue has no poles of this kind");
		return;
	}
	if (auto const text{powerline::PoleText(powerline::PoleEntry{.spec = powerline::Normalized(*spec)}, glm::dvec3{0.0})}; text != m_checked)
	{
		m_checked = text;
		auto const built{powerline::BuildPole(PowerlineCatalogue(), *spec)};
		m_problem = built.error;
		m_chosen_fixings = built.attachments;
		m_end_problems.clear();
		for (auto const &wire : PowerlineCatalogue().Conductors())
			m_end_problems.push_back(end_problem(wire, m_chosen_fixings, *spec));
	}
	check_weak_poles(*spec);
}

void power_editor::check_weak_poles(powerline::PoleSpec const &Spec)
{
	auto const *wire{chosen_conductor()};
	auto const key{wire != nullptr && Spec.fitting != powerline::Fitting::none ? m_checked + wire->info.code : std::string{}};
	if (key == m_weak_checked)
		return;
	m_weak_checked = key;
	m_weak_poles.clear();
	if (key.empty())
		return;
	// each pole of the family, of the same fitting, as the end of a line of the conductor
	for (auto const &code : family_codes(PowerlineCatalogue(), m_choice.family))
	{
		auto other{Spec};
		other.code = code;
		other.lamps.clear();
		auto const built{powerline::BuildPole(PowerlineCatalogue(), other)};
		m_weak_poles.push_back(built.error.empty() && false == end_problem(*wire, built.attachments, other).empty());
	}
}

// --- the nodes ---

powerpole_node *power_editor::create_pole(powerline::PoleEntry const &Entry)
{
	static int counter{0};
	scene::node_data data;
	data.type = "powerpole";
	data.range_max = -1.0;
	data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
	// the instance of the model of a pole takes its name: a model of that name would be found by the events instead
	do
	{
		data.name = std::format("powerpole_{}", ++counter);
	} while (simulation::PowerPoles.find(data.name) != nullptr || simulation::Instances.find(data.name) != nullptr);
	auto *pole{new powerpole_node(data)};
	pole->Define(Entry);
	pole->mark_dirty();
	simulation::PowerPoles.insert(pole);
	pole->Show();
	m_undo.push_back({.group = m_group, .pole = pole, .created = true});
	return pole;
}

powerline_node *power_editor::create_line(powerline::LineDefinition const &Line)
{
	static int counter{0};
	scene::node_data data;
	data.type = "powerline";
	data.range_max = -1.0;
	data.layer = scene::Layers.active();
	do
	{
		data.name = std::format("powerline_{}", ++counter);
	} while (simulation::PowerLines.find(data.name) != nullptr);
	auto *line{new powerline_node(data)};
	line->Define(Line);
	line->mark_dirty();
	simulation::PowerLines.insert(line);
	line->Show(Global.AirTemperature);
	m_undo.push_back({.group = m_group, .line = line, .created = true});
	return line;
}

void power_editor::redefine_pole(powerpole_node &Pole, powerline::PoleEntry const &Entry)
{
	m_undo.push_back({.group = m_group, .pole = &Pole, .pole_before = Pole.Definition()});
	auto const before{Pole.Fixings()};
	Pole.Define(Entry);
	Pole.mark_dirty();
	Pole.Show();
	lines_follow(Pole, before);
}

void power_editor::redefine_line(powerline_node &Line, powerline::LineDefinition const &Definition)
{
	m_undo.push_back({.group = m_group, .line = &Line, .line_before = Line.Definition()});
	Line.Define(Definition);
	Line.mark_dirty();
	Line.Show(Global.AirTemperature);
}

void power_editor::lines_follow(powerpole_node const &Pole, std::vector<glm::dvec3> const &Before)
{
	auto const now{run_pole(Pole.Definition().spec, Pole.Fixings())};
	for (auto *line : simulation::PowerLines.sequence())
	{
		if (false == shown(line))
			continue;
		auto definition{line->Definition()};
		auto moved{false};
		for (auto &point : definition.points)
		{
			if (point.pole != Pole.name())
				continue;
			// a tower turned has the conductors on the fixings they were on, another pole on the nearest ones
			auto fixing{powerline::FollowedFixing(Before, now, point.position)};
			if (false == fixing.has_value())
				fixing = Pole.NearestFixing(point.position);
			if (fixing.has_value() && glm::distance(*fixing, point.position) > 0.001)
			{
				point.position = *fixing;
				moved = true;
			}
		}
		if (moved)
			redefine_line(*line, definition);
	}
}

// --- the run of the conductors ---

void power_editor::end_run()
{
	m_run_poles.clear();
	m_run.clear();
	m_run_placed.clear();
}

void power_editor::leave()
{
	end_run();
	m_hover_pole = nullptr;
	m_hover_line = nullptr;
}

void power_editor::turn_along(std::size_t const Index)
{
	auto *pole{m_run_poles[Index]};
	if (false == m_choice.yaw_follows || std::ranges::find(m_run_placed, pole) == m_run_placed.end())
		return;
	auto const here{pole->Definition().position};
	glm::dvec3 direction{0.0};
	if (Index > 0)
		direction += plan_direction(here - m_run_poles[Index - 1]->Definition().position);
	if (Index + 1 < m_run_poles.size())
		direction += plan_direction(m_run_poles[Index + 1]->Definition().position - here);
	// a line turning back on itself: along the way out
	if (glm::length(direction) < 0.01 && Index + 1 < m_run_poles.size())
		direction = plan(m_run_poles[Index + 1]->Definition().position - here);
	if (glm::length(direction) < 0.01)
		return;
	auto entry{pole->Definition()};
	auto const yaw{yaw_along(direction)};
	if (std::abs(entry.yaw - yaw) < 0.01)
		return;
	entry.yaw = yaw;
	redefine_pole(*pole, entry);
}

// --- how far a span can go ---

namespace
{

// the temperatures a conductor is checked at, as the design of a line takes them: the most sag at +40 C, the most pull at
// -25 C (and both under the ice, powerline::WireStates())
double constexpr kWarmest{40.0};
double constexpr kColdest{-25.0};
// m, the shortest span between two poles: closer they stand at the same place
double constexpr kLeastSpan{0.5};

// a conductor of the span: between its fixing on the pole before and the one on the next pole, of the tension section of
// those spans (the new one last)
struct span_wire
{
	powerline::Conductor wire;
	glm::dvec3 from{0.0};
	glm::dvec3 to{0.0};
	glm::dvec3 back{0.0}; // where it comes to the pole before from the pole before that, when it does
	bool goes_on{false}; // it does
	std::vector<double> section;
	std::optional<powerline::LowSpan> lowered; // the span hung before in the section which this one lets down too low
};

// why the conductor can't hang in the span over ground running straight between the feet of its poles: too low in some
// state, or not hanging at all; empty when it can
std::string sag_problem(span_wire const &Span, double const GroundFrom, double const GroundTo, double const Clearance)
{
	auto const ruling{powerline::RulingSpan(Span.section)};
	auto const length{glm::length(plan(Span.to - Span.from))};
	if (false == ruling.has_value() || length <= 0.0)
		return STR("The conductor can't hang in this span");
	for (auto const &state : powerline::WireStates(Span.wire, kWarmest))
	{
		auto const least{powerline::ClearanceIn(Span.wire, *ruling, state, length, Span.to.y - Span.from.y, GroundFrom - Span.from.y, GroundTo - Span.from.y)};
		if (false == least.has_value())
			return STR("The conductor can't hang in this span");
		if (*least >= Clearance)
			continue;
		if (state.load > 1.0)
			return format(STR_C("Under the ice at -5 C the conductor hangs %.2f m over the ground, %.2f m is the least: a shorter span or a higher pole"), *least, Clearance);
		return format(STR_C("At +40 C the conductor hangs %.2f m over the ground, %.2f m is the least: a shorter span or a higher pole"), *least, Clearance);
	}
	return {};
}

// N, the most the conductor pulls with in the span, in the state it's tightest in
double greatest_tension(span_wire const &Span)
{
	auto const ruling{powerline::RulingSpan(Span.section)};
	if (false == ruling.has_value())
		return 0.0;
	return powerline::GreatestTension(Span.wire, *ruling, kColdest);
}

powerline::Pull pull_toward(glm::dvec3 const &Fixing, glm::dvec3 const &Toward, double const Tension, double const Ground)
{
	auto way{plan(Toward - Fixing)};
	if (auto const length{glm::length(way)}; length > 0.0)
		way /= length;
	return {way.x, way.z, Tension, Fixing.y - Ground};
}

// the contact wires of the scenery by which the Spans may go in plan, those placed from a template (.inc) as well: their points
// are those of the scenery too
std::vector<TTraction const *> catenary_by(std::vector<span_wire> const &Spans)
{
	std::vector<TTraction const *> pieces;
	if (Spans.empty())
		return pieces;
	auto low{glm::min(Spans.front().from, Spans.front().to)};
	auto high{glm::max(Spans.front().from, Spans.front().to)};
	for (auto const &span : Spans)
	{
		low = glm::min(low, glm::min(span.from, span.to));
		high = glm::max(high, glm::max(span.from, span.to));
	}
	for (auto const *piece : simulation::Traction.sequence())
	{
		if (piece == nullptr || false == piece->visible())
			continue;
		auto const from{glm::min(piece->pPoint1, piece->pPoint2)};
		auto const to{glm::max(piece->pPoint1, piece->pPoint2)};
		if (from.x <= high.x && to.x >= low.x && from.z <= high.z && to.z >= low.z)
			pieces.push_back(piece);
	}
	return pieces;
}

// m, how high the conductor hangs at its lowest over the wires of the catenary it crosses, the contact wire and the one that
// carries it; nullopt when it crosses none
std::optional<double> height_over(span_wire const &Span, std::vector<TTraction const *> const &Pieces)
{
	std::optional<double> least;
	auto const ruling{powerline::RulingSpan(Span.section)};
	auto const length{glm::length(plan(Span.to - Span.from))};
	for (auto const *piece : Pieces)
	{
		auto const crossing{powerline::CrossingInPlan(Span.from, Span.to, piece->pPoint1, piece->pPoint2)};
		if (false == crossing.has_value())
			continue;
		auto const top{std::max(std::lerp(piece->pPoint1.y, piece->pPoint2.y, crossing->y), std::lerp(piece->pPoint3.y, piece->pPoint4.y, crossing->y))};
		auto low{std::lerp(Span.from.y, Span.to.y, crossing->x)};
		for (auto const &state : powerline::WireStates(Span.wire, kWarmest))
		{
			if (auto const up{powerline::HeightIn(Span.wire, ruling.value_or(length), state, length, Span.to.y - Span.from.y, crossing->x * length)}; up.has_value())
				low = std::min(low, Span.from.y + *up);
		}
		least = std::min(least.value_or(low - top), low - top);
	}
	return least;
}

// the span is of a medium or a high voltage line: between two towers, or two poles with a crossarm. Any other is of a low voltage
// one, whatever its conductor
bool over_low_voltage(powerline::PoleSpec const &Before, powerline::PoleSpec const &Next)
{
	auto const towers{Before.family == powerline::PoleFamily::lattice && Next.family == powerline::PoleFamily::lattice};
	return towers || (Before.fitting == powerline::Fitting::crossarm && Next.fitting == powerline::Fitting::crossarm);
}

// why the conductor can't cross the catenary Over (m, height_over()) its wires; empty when it can, or crosses none. High: the span is
// over_low_voltage()
std::string crossing_problem(powerline::Conductor const &Wire, bool const High, std::optional<double> const Over)
{
	if (false == Over.has_value())
		return {};
	// an overhead low voltage line doesn't cross the wires of the catenary (PKP PLK Iet-107, 2.4.2)
	if (false == High || Wire.kind == powerline::ConductorKind::bundle)
		return STR("An overhead low voltage line doesn't cross the catenary (Iet-107, 2.4.2): under an electrified track it goes as a cable");
	if (*Over <= 0.0)
		return STR("The conductor would hang as low as the wires of the catenary it crosses, or lower: higher poles are needed there");
	return {};
}

// what a pole of the Spec bears at its top as its maker gives it, from the catalogue
std::optional<powerline::PoleStrength> strength_of(powerline::PoleSpec const &Spec)
{
	auto const &catalogue{PowerlineCatalogue()};
	auto const depth{Spec.depth.has_value() ? *Spec.depth : catalogue.EmbedmentDepth(Spec.family).value_or(0.0)};
	using enum powerline::PoleFamily;
	switch (Spec.family)
	{
	case spun:
		if (auto const *pole{catalogue.FindSpun(Spec.code)}; pole != nullptr)
			return powerline::PoleStrength{pole->force, pole->force, pole->length - depth, true};
		break;
	case zn:
		if (auto const *pole{catalogue.FindZn(Spec.code)}; pole != nullptr)
			return powerline::PoleStrength{pole->forceAlong, pole->forceAcross, pole->length - depth, false};
		break;
	case lighting:
		if (auto const *pole{catalogue.FindLighting(Spec.code)}; pole != nullptr && pole->force > 0.0)
			return powerline::PoleStrength{pole->force, pole->force, pole->length - depth, true};
		break;
	case steel:
		// the moment it bears at the foot, as a force at its top
		if (auto const *pole{catalogue.FindSteel(Spec.code)}; pole != nullptr && pole->moment > 0.0 && pole->height > 0.0)
			return powerline::PoleStrength{pole->moment / pole->height, pole->moment / pole->height, pole->height, true};
		break;
	case lattice:
		// the sources of the towers don't give what they bear
		break;
	}
	return std::nullopt;
}

// how the pulls bend a pole of the Spec; nullopt when its maker gives no strength
std::optional<powerline::Bending> bending_of(std::vector<powerline::Pull> const &Pulls, powerline::PoleSpec const &Spec, double const Yaw)
{
	auto const strength{strength_of(Spec)};
	if (false == strength.has_value())
		return std::nullopt;
	return powerline::BendingOf(Pulls, *strength, Yaw);
}

// m, the spans a line is checked in for its ends: from the shortest to the longest of a low voltage line, by a step
int constexpr kShortestSpan{10};
int constexpr kLongestSpan{70};
int constexpr kSpanStep{5};

// why a line of the conductor can't start or end on a pole of the Spec, its conductor on each of its Fixings (in its own
// axes, from its foot): even in the span the conductor pulls the least in, the pole would be bent with more than it bears.
// Empty when it can, or when its maker gives no strength
std::string end_problem(powerline::Conductor const &Wire, std::vector<glm::dvec3> const &Fixings, powerline::PoleSpec const &Spec)
{
	if (Fixings.empty())
		return {};
	std::optional<powerline::Bending> least;
	for (int span = kShortestSpan; span <= kLongestSpan; span += kSpanStep)
	{
		span_wire const wire{Wire, glm::dvec3{0.0}, glm::dvec3{0.0}, glm::dvec3{0.0}, false, std::vector{static_cast<double>(span)}};
		auto const tension{greatest_tension(wire)};
		std::vector<powerline::Pull> pulls;
		for (auto const &fixing : Fixings)
			pulls.emplace_back(1.0, 0.0, tension, fixing.y);
		if (auto const bent{bending_of(pulls, Spec, 0.0)}; bent.has_value() && (false == least.has_value() || bent->force < least->force))
			least = bent;
	}
	if (false == least.has_value() || least->force <= least->bears)
		return {};
	return format(STR_C("At the end of a line this conductor bends the pole with %.2f kN even in the lightest span, it bears %.2f kN: a line of it can't start or end here, a stronger pole is needed there"),
	              least->force / 1000.0, least->bears / 1000.0);
}

powerline::LatticePole const *tower_of(powerline::PoleSpec const &Spec)
{
	return run_pole(Spec, {}).tower;
}

// the conductors are tied off at the pole: their tension section ends there
bool ties_off(powerline::PoleSpec const &Spec)
{
	auto const *const tower{tower_of(Spec)};
	return tower != nullptr && tower->tension;
}

// the lower of the two spans, when there are any
std::optional<powerline::LowSpan> lower_of(std::optional<powerline::LowSpan> const &One, std::optional<powerline::LowSpan> const &Other)
{
	if (false == One.has_value() || (Other.has_value() && Other->height < One->height))
		return Other;
	return One;
}

void add_warning(std::string &Warnings, std::string const &Warning)
{
	if (false == Warnings.empty())
		Warnings += ". ";
	Warnings += Warning;
}

// where the lines hung on the Pole, those of the Run left out, come to it from: the feet of their poles next to it
std::vector<glm::dvec3> ways_from(powerpole_node const &Pole, std::vector<powerline_node *> const &Run)
{
	std::vector<glm::dvec3> ways;
	auto const add = [&ways](powerline::LinePoint const &Point) {
		auto const *const pole{simulation::PowerPoles.find(Point.pole)};
		ways.push_back(pole != nullptr ? pole->Definition().position : Point.position);
	};
	for (auto const *line : hungOn(Pole))
	{
		if (std::ranges::find(Run, line) != Run.end())
			continue;
		auto const &points{line->Definition().points};
		for (std::size_t index = 1; index < points.size(); ++index)
		{
			if (points[index].pole == Pole.name())
				add(points[index - 1]);
			if (points[index - 1].pole == Pole.name())
				add(points[index]);
		}
	}
	return ways;
}

// the Pole is a tower only holding the conductors up, where the line starts, ends or turns on its way to Next from the Backs
bool wants_tension_tower(powerpole_node const &Pole, std::vector<glm::dvec3> const &Backs, glm::dvec3 const &Next)
{
	auto const *const tower{tower_of(Pole.Definition().spec)};
	return tower != nullptr && powerline::WantsTensionTower(PowerlineCatalogue(), *tower, powerline::LeastTurn(Backs, Pole.Definition().position, Next));
}

// m, the height of the foot of the pole of each point; of a point without its pole that of the point
std::vector<double> feet_of(std::vector<powerline::LinePoint> const &Points)
{
	std::vector<double> feet;
	for (auto const &point : Points)
	{
		auto const *const pole{simulation::PowerPoles.find(point.pole)};
		feet.push_back(pole != nullptr ? pole->Definition().position.y : point.position.y);
	}
	return feet;
}

// the lines of the Run gone on to the next pole over their Ends; Tied: tied off at the pole they end at now; Tower: the next
// pole, when it's a tower
std::vector<span_wire> run_wires(std::vector<powerline_node *> const &Run, std::vector<powerline::SpanEnd> const &Ends, bool const Tied, powerline::LatticePole const *Tower)
{
	std::vector<span_wire> wires;
	for (auto const *line : Run)
	{
		if (false == shown(line) || line->Definition().points.size() < 2)
			continue;
		auto const &points{line->Definition().points};
		auto const end{points.back().position};
		auto const next{powerline::GoesOnTo(Ends, end)};
		// the section the span is of: its own from here on, or the last one of the line gone on with
		auto section{Tied ? std::vector<double>{} : powerline::LastSection(line->Definition())};
		section.push_back(glm::length(plan(next - end)));
		auto const &wire{line->Definition().wire};
		std::optional<powerline::LowSpan> lowered;
		if (false == Tied)
			lowered = powerline::LoweredSpan(line->Definition(), feet_of(points), section.back(), kWarmest, powerline::GroundClearance(PowerlineCatalogue(), wire, Tower));
		wires.emplace_back(wire, end, next, points[points.size() - 2].position, true, std::move(section), lowered);
	}
	return wires;
}

} // namespace

power_editor::span_target power_editor::standing_pole(powerpole_node const &Pole)
{
	return {Pole.Definition().position, Pole.Fixings(), Pole.Definition().spec, Pole.Definition().yaw, Pole.Definition().lean};
}

double power_editor::planned_yaw(glm::dvec3 const &Foot) const
{
	if (m_carry && m_choice.yaw_follows && false == m_run_poles.empty())
	{
		if (auto const along{plan(Foot - m_run_poles.back()->Definition().position)}; glm::length(along) > 0.01)
			return yaw_along(along);
	}
	return m_choice.yaw;
}

power_editor::span_target power_editor::planned_pole(glm::dvec3 const &Foot) const
{
	span_target target{Foot, {}, chosen_spec().value_or(powerline::PoleSpec{}), planned_yaw(Foot), m_next_lean};
	// each fixing alone, turned as powerpole_node::Fixings() turns them
	for (auto const &fixing : m_chosen_fixings)
	{
		if (auto const placed{powerline::NearestFixing({fixing}, Foot, target.yaw, Foot, target.lean)}; placed.has_value())
			target.fixings.push_back(*placed);
	}
	return target;
}

power_editor::span_verdict power_editor::check_span(span_target const &Target) const
{
	span_verdict verdict;
	if (m_run_poles.empty())
		return verdict;
	auto const &before{*m_run_poles.back()};
	auto const ground_before{before.Definition().position.y};
	verdict.length = glm::length(plan(Target.foot - before.Definition().position));
	// two poles at the same place have no span between them to hang
	if (verdict.length < kLeastSpan)
	{
		verdict.problem = STR("This pole stands where the one before does: there is no span between them to hang");
		return verdict;
	}
	if (Target.fixings.empty() || chosen_conductor() == nullptr)
		return verdict;
	auto const ends{powerline::SpanEnds(run_pole(before.Definition().spec, before.Fixings()), run_pole(Target.spec, Target.fixings))};
	if (ends.empty())
	{
		verdict.problem = STR("These two poles don't carry the same conductors: a line of towers goes on over towers of its voltage, circuits, bundle and earth wires");
		return verdict;
	}
	auto const *const tower{tower_of(Target.spec)};
	// the conductors as run_to() hangs them: from each fixing of the first pole, or on from the end of each line of the run
	std::vector<span_wire> wires;
	if (m_run.empty())
	{
		for (auto const &end : ends)
			wires.emplace_back(*chosen_conductor(end.earth), end.from, end.to, glm::dvec3{0.0}, false, std::vector{verdict.length});
	}
	else
		wires = run_wires(m_run, ends, ties_off(before.Definition().spec), tower);
	auto const catenary{catenary_by(wires)};
	auto const high{over_low_voltage(before.Definition().spec, Target.spec)};
	std::optional<double> over_catenary; // m, the least height of the conductors over it
	std::optional<powerline::LowSpan> lowered;
	std::vector<powerline::Pull> on_before;
	std::vector<powerline::Pull> on_target;
	for (auto const &span : wires)
	{
		auto const over{height_over(span, catenary)};
		auto problem{crossing_problem(span.wire, high, over)};
		if (problem.empty())
			problem = sag_problem(span, ground_before, Target.foot.y, powerline::GroundClearance(PowerlineCatalogue(), span.wire, tower));
		if (false == problem.empty())
		{
			verdict.problem = std::move(problem);
			return verdict;
		}
		if (over.has_value())
			over_catenary = std::min(over_catenary.value_or(*over), *over);
		lowered = lower_of(lowered, span.lowered);
		auto const tension{greatest_tension(span)};
		on_before.push_back(pull_toward(span.from, span.to, tension, ground_before));
		if (span.goes_on)
			on_before.push_back(pull_toward(span.from, span.back, tension, ground_before));
		on_target.push_back(pull_toward(span.to, span.from, tension, Target.foot.y));
	}
	// the pole before stands as the span leaves it: it bears the pull of its conductors, or the span isn't hung
	if (auto const bent{bending_of(on_before, before.Definition().spec, before.Definition().yaw)}; bent.has_value() && bent->force > bent->bears)
	{
		verdict.problem = format(STR_C("The pole before would be bent with %.2f kN, it bears %.2f kN: a stronger pole there or a smaller turn of the line"), bent->force / 1000.0, bent->bears / 1000.0);
		return verdict;
	}
	// the new pole is the end of the line until the next span: only warned of
	if (auto const bent{bending_of(on_target, Target.spec, Target.yaw)}; bent.has_value() && bent->force > bent->bears)
		add_warning(verdict.warning, format(STR_C("As the end of the line this pole would be bent with %.2f kN, it bears %.2f kN: the line goes on from it, or the end needs a stronger pole"), bent->force / 1000.0, bent->bears / 1000.0));
	if (over_catenary.has_value())
		add_warning(verdict.warning, format(STR_C("The line goes over the catenary, %.2f m over its wires at the lowest: whether that is enough isn't checked"), *over_catenary));
	if (lowered.has_value())
		add_warning(verdict.warning, format(STR_C("With this span the one of %.1f m hung before comes down to %.2f m over the ground, which is too low: higher poles there, or spans nearer to each other in length"), lowered->length, lowered->height));
	// the run comes to the pole before from the one before that; where it starts, another line may go on from there
	auto const backs{m_run_poles.size() > 1 ? std::vector{m_run_poles[m_run_poles.size() - 2]->Definition().position} : ways_from(before, m_run)};
	if (wants_tension_tower(before, backs, Target.foot))
		add_warning(verdict.warning, STR("The tower before only holds the conductors up: at the end of a line and where it turns stands a tension tower (type M)"));
	return verdict;
}

bool power_editor::take_page_of(powerpole_node const &Pole)
{
	auto const *const tower{tower_of(Pole.Definition().spec)};
	// one just put down is of the page it was put down on, whatever its fitting
	if (std::ranges::find(m_run_placed, &Pole) == m_run_placed.end())
		choose_page(page_of(Pole.Definition().spec));
	return tower != nullptr && take_wires_of(*tower);
}

void power_editor::run_to(powerpole_node &Pole)
{
	if (false == m_run_poles.empty() && m_run_poles.back() == &Pole)
		return;
	auto const replaced{m_run_poles.empty() && take_page_of(Pole)};
	if (chosen_conductor() == nullptr)
	{
		status(STR("The catalogue has no conductors"), true);
		return;
	}
	if (Pole.Fixings().empty())
	{
		// a pole the conductor can't be fixed to ends the run, the next one starts it again
		end_run();
		status(STR("The pole has no fitting for a conductor: the run of the conductor ends here"), true);
		return;
	}
	// a span the conductors can't hang in, or whose pull the pole before can't bear, isn't hung: the run waits on the pole
	// before for another one
	auto const verdict{check_span(standing_pole(Pole))};
	if (false == verdict.problem.empty())
	{
		status(verdict.problem, true);
		return;
	}
	m_run_poles.push_back(&Pole);
	if (m_run_poles.size() < 2)
	{
		std::string text{STR("The conductor starts at this pole: click the next one")};
		if (tower_of(Pole.Definition().spec) != nullptr)
			text += ". " + wires_text(replaced);
		status(text);
		return;
	}
	// the pole before turned along the line now that its way on is known, and the new one along its span
	turn_along(m_run_poles.size() - 2);
	turn_along(m_run_poles.size() - 1);
	auto const &before{*m_run_poles[m_run_poles.size() - 2]};
	auto const ends{powerline::SpanEnds(run_pole(before.Definition().spec, before.Fixings()), run_pole(Pole.Definition().spec, Pole.Fixings()))};
	if (ends.empty())
		return;
	if (m_run.empty())
	{
		// a conductor from each fixing of the first pole, hung on the fixing of this one nearest to it; of a tower, on the
		// one of the same phase or earth wire
		for (auto const &end : ends)
		{
			powerline::LineDefinition line;
			line.wire = *chosen_conductor(end.earth);
			line.points.emplace_back(end.from, before.name(), true);
			line.points.emplace_back(end.to, Pole.name(), true);
			m_run.push_back(create_line(line));
		}
	}
	else
	{
		auto const tied{ties_off(before.Definition().spec)};
		for (auto *line : m_run)
		{
			if (false == shown(line))
				continue;
			auto definition{line->Definition()};
			// the pole before is no longer the end of the line: its tension section goes on, unless that pole ties it off
			powerline::RunOn(definition, {powerline::GoesOnTo(ends, definition.points.back().position), Pole.name(), true}, tied);
			redefine_line(*line, definition);
		}
	}
	auto const span{glm::length(plan(Pole.Definition().position - before.Definition().position))};
	auto text{format(STR_C("Span of %.1f m hung; the next pole goes on, Enter or Esc ends the line"), span)};
	if (false == verdict.warning.empty())
		text += ". " + verdict.warning;
	status(text, false == verdict.warning.empty());
}

void power_editor::place_pole(glm::dvec3 const &Foot)
{
	check_choice();
	auto const spec{chosen_spec()};
	if (false == spec.has_value() || false == m_problem.empty())
	{
		status(format(STR_C("This pole can't be made: %s"), m_problem.c_str()), true);
		return;
	}
	if (m_carry && false == m_run_poles.empty())
	{
		// with the conductor carried on, a pole the span to which can't be hung isn't put down at all
		if (auto const verdict{check_span(planned_pole(Foot))}; false == verdict.problem.empty())
		{
			status(verdict.problem, true);
			return;
		}
	}
	++m_group;
	powerline::PoleEntry entry;
	entry.position = Foot;
	entry.spec = *spec;
	entry.yaw = planned_yaw(Foot);
	entry.lean = m_next_lean;
	auto *pole{create_pole(entry)};
	draw_lean();
	if (pole->Model() == nullptr)
	{
		status(STR("The model of the pole can't be made, see the log"), true);
		return;
	}
	if (false == m_carry)
	{
		select(pole, nullptr);
		status(STR("Pole put down"));
		return;
	}
	m_run_placed.push_back(pole);
	run_to(*pole);
}

void power_editor::draw_lean()
{
	m_next_lean = glm::dvec2{0.0};
	if (false == m_choice.lean || m_choice.most_lean <= 0.0f)
		return;
	// how far off and which way, each as likely as any other
	auto const off{LocalRandom(0.0, static_cast<double>(m_choice.most_lean))};
	auto const toward{LocalRandom(0.0, 2.0 * std::numbers::pi)};
	// to a hundredth of a degree, as the entry is read by people too
	m_next_lean = glm::round(glm::dvec2{off * std::cos(toward), off * std::sin(toward)} * 100.0) / 100.0;
}

// --- the lamps of a standing pole ---

bool power_editor::refit_lamps(powerpole_node &Pole, std::vector<powerline::LampSpec> const &Lamps)
{
	auto entry{Pole.Definition()};
	entry.spec.lamps = Lamps;
	auto const &catalogue{PowerlineCatalogue()};
	auto const built{powerline::BuildPole(catalogue, entry.spec)};
	if (false == built.error.empty())
	{
		status(format(STR_C("The lamps can't stand so: %s"), built.error.c_str()), true);
		return false;
	}
	if (auto const clash{powerline::LampsClash(catalogue, entry.spec, built)}; clash.has_value())
	{
		status(format(STR_C("Lamps %d and %d would run into each other: turn one of them further from the other"), static_cast<int>(clash->first) + 1, static_cast<int>(clash->second) + 1), true);
		return false;
	}
	redefine_pole(Pole, entry);
	return true;
}

namespace
{

// degrees from 0 up to 360, to the whole one
double whole_heading(double const Heading)
{
	auto const whole{std::round(Heading)};
	return whole - 360.0 * std::floor(whole / 360.0);
}

} // namespace

void power_editor::aim_lamp(powerpole_node &Pole, int const Index, glm::dvec3 const &Ground)
{
	auto const &entry{Pole.Definition()};
	if (Index < 0 || Index >= static_cast<int>(entry.spec.lamps.size()))
		return;
	auto const way{plan(Ground - entry.position)};
	if (glm::length(way) < 0.1)
	{
		status(STR("Click the ground away from the pole: the arm reaches out over it"), true);
		return;
	}
	// into the axes of the pole, turned back by its yaw; the arm reaches out along (sin, cos) of its heading
	auto const local{glm::dvec3{glm::inverse(powerline::PoleTurn(entry.yaw, glm::dvec2{0.0})) * glm::dvec4{way, 0.0}}};
	auto const heading{whole_heading(glm::degrees(std::atan2(local.x, local.z)))};
	if (turn_lamp(Pole, Index, heading))
		status(format(STR_C("The arm of lamp %d turned to %.0f deg"), Index + 1, heading));
}

std::optional<double> power_editor::free_heading(powerpole_node const &Pole, powerline::LampSpec Lamp) const
{
	auto spec{Pole.Definition().spec};
	// the other side first, then across, then round the pole a step at a time
	std::vector<double> tries;
	auto const first{spec.lamps.empty() ? Lamp.heading : spec.lamps.front().heading};
	if (spec.lamps.empty())
		tries.push_back(first);
	for (auto const step : {180, 90, 270})
		tries.push_back(first + step);
	for (int step = 15; step < 360; step += 15)
		tries.push_back(first + step);
	spec.lamps.push_back(std::move(Lamp));
	auto const &catalogue{PowerlineCatalogue()};
	for (auto const heading : tries)
	{
		spec.lamps.back().heading = whole_heading(heading);
		if (auto const built{powerline::BuildPole(catalogue, spec)}; built.error.empty() && false == powerline::LampsClash(catalogue, spec, built).has_value())
			return spec.lamps.back().heading;
	}
	return std::nullopt;
}

// --- picking ---

powerpole_node *power_editor::pole_at_cursor() const
{
	screen_projection const projection;
	auto const mouse{ImGui::GetIO().MousePos};
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto best{kPick * Global.ui_scale};
	powerpole_node *found{nullptr};
	for (auto *pole : simulation::PowerPoles.sequence())
	{
		if (false == shown(pole))
			continue;
		auto const foot{pole->Definition().position};
		if (glm::distance(foot, camera) > kRange)
			continue;
		ImVec2 bottom;
		ImVec2 top;
		if (false == projection.project(foot, bottom) || false == projection.project(pole_top(*pole), top))
			continue;
		if (auto const distance{segment_distance(mouse, bottom, top)}; distance < best)
		{
			best = distance;
			found = pole;
		}
	}
	return found;
}

powerline_node *power_editor::line_at_cursor() const
{
	screen_projection const projection;
	auto const mouse{ImGui::GetIO().MousePos};
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto best{kPick * Global.ui_scale};
	powerline_node *found{nullptr};
	for (auto *line : simulation::PowerLines.sequence())
	{
		if (false == shown(line))
			continue;
		auto const &points{line->Definition().points};
		for (std::size_t index = 1; index < points.size(); ++index)
		{
			auto const &from{points[index - 1].position};
			auto const &to{points[index].position};
			ImVec2 a;
			ImVec2 b;
			if (glm::distance(from, camera) > kRange || false == projection.project(from, a) || false == projection.project(to, b))
				continue;
			if (auto const distance{segment_distance(mouse, a, b)}; distance < best)
			{
				best = distance;
				found = line;
			}
		}
	}
	return found;
}

void power_editor::find_hover()
{
	m_hover_pole = nullptr;
	m_hover_line = nullptr;
	if (ImGui::GetIO().WantCaptureMouse)
		return;
	m_hover_pole = pole_at_cursor();
	if (m_hover_pole == nullptr && m_tool == tool::select)
		m_hover_line = line_at_cursor();
}

// --- the hooks ---

void power_editor::update()
{
	// a node taken away by Ctrl+Z of the editor or by its own isn't kept selected
	if (false == shown(m_selected_pole))
	{
		m_selected_pole = nullptr;
		m_aiming = -1;
	}
	if (false == shown(m_selected_line))
		m_selected_line = nullptr;
	std::erase_if(m_run, [](powerline_node const *Line) { return false == shown(Line); });
	if (std::ranges::any_of(m_run_poles, [](powerpole_node const *Pole) { return false == shown(Pole); }))
		end_run();
	find_hover();
	draw_overlay();
}

void power_editor::click()
{
	if (m_aiming >= 0)
	{
		// the arm of the lamp asked for reaches out over the ground clicked
		if (m_selected_pole != nullptr)
			aim_lamp(*m_selected_pole, m_aiming, std::as_const(e).cursor_ground());
		m_aiming = -1;
		return;
	}
	switch (m_tool)
	{
	case tool::select:
		select(m_hover_pole, m_hover_pole == nullptr ? m_hover_line : nullptr);
		return;
	case tool::wire:
		if (m_hover_pole == nullptr)
		{
			status(STR("Click a pole: the conductor is hung from pole to pole"), true);
			return;
		}
		++m_group;
		run_to(*m_hover_pole);
		return;
	case tool::pole:
		if (m_hover_pole != nullptr)
		{
			// an existing pole: the line runs on to it, or starts at it
			if (m_carry)
			{
				++m_group;
				run_to(*m_hover_pole);
			}
			else
			{
				// the page of the pole, which forgets what's under the cursor
				auto *const pole{m_hover_pole};
				choose_page(page_of(pole->Definition().spec));
				select(pole, nullptr);
			}
			return;
		}
		place_pole(e.cursor_terrain(std::as_const(e).cursor_ground().y));
		return;
	}
}

bool power_editor::on_key(int const Key, int const Action, int const Mods)
{
	if (Action != GLFW_PRESS)
		return false;
	// Shift+Del: the pole goes with the whole lines hung on it
	if (Key == GLFW_KEY_DELETE && (Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SHIFT)) == GLFW_MOD_SHIFT)
	{
		if (m_selected_pole != nullptr)
			return delete_selected(true);
		return m_selected_line == nullptr && delete_at_hand(true);
	}
	if ((Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SHIFT)) != 0)
		return false;
	if (Key == GLFW_KEY_ESCAPE && m_aiming >= 0)
	{
		m_aiming = -1;
		status(STR("The arm stays as it was"));
		return true;
	}
	if ((Key == GLFW_KEY_ESCAPE || Key == GLFW_KEY_ENTER) && false == m_run_poles.empty())
	{
		std::string text{STR("The line ends; the next pole starts a new one. Esc once more: the select tool")};
		auto const count{m_run_poles.size()};
		auto const warned{count > 1 && wants_tension_tower(*m_run_poles[count - 1], ways_from(*m_run_poles[count - 1], m_run), m_run_poles[count - 2]->Definition().position)};
		if (warned)
			text += ". " + std::string{STR("The last tower only holds the conductors up: at the end of a line and where it turns stands a tension tower (type M)")};
		end_run();
		status(text, warned);
		return true;
	}
	// with no line going on, Esc puts the pole or the conductor away: the select tool picks the poles and the lines
	if (Key == GLFW_KEY_ESCAPE && m_tool != tool::select)
	{
		choose_tool(tool::select);
		status(STR("The select tool: LMB picks a pole or a line, Del deletes it"));
		return true;
	}
	return false;
}

bool power_editor::command(editor_commands::command const Id)
{
	using enum editor_commands::command;
	if (Id != power_pole && Id != power_wire)
		return false;
	// from a menu, elsewhere: the power lines become the field of work
	if (false == e.m_power_open)
		e.choose_work_area(editor_mode::work_area::power);
	switch (Id)
	{
	case power_pole:
		choose_tool(m_tool == tool::pole ? tool::select : tool::pole);
		return true;
	case power_wire:
		choose_tool(m_tool == tool::wire ? tool::select : tool::wire);
		return true;
	default:
		return false;
	}
}

void power_editor::choose_page(page const Page)
{
	if (Page == m_page)
		return;
	leave();
	auto const luminaires{codes_of(PowerlineCatalogue().Luminaires())};
	if (auto const index{static_cast<std::size_t>(std::max(m_choice.luminaire, 0))}; index < luminaires.size())
		m_choice.luminaire_code = luminaires[index];
	m_choices[static_cast<std::size_t>(m_page)] = m_choice;
	m_page = Page;
	if (auto const &kept{m_choices[static_cast<std::size_t>(Page)]}; kept.has_value())
	{
		m_choice = *kept;
		m_choice.luminaire = index_of(luminaires, m_choice.luminaire_code);
	}
	else
	{
		m_choice = first_choice(Page);
		if (Page == page::high)
			take_tower(m_choice.code);
	}
	draw_lean();
}

power_editor::page power_editor::page_of(powerline::PoleSpec const &Spec) const
{
	if (Spec.family == powerline::PoleFamily::lattice)
		return page::high;
	if (Spec.fitting == powerline::Fitting::crossarm)
		return page::medium;
	return m_page == page::high || Spec.fitting == powerline::Fitting::clamp ? page::low : m_page;
}

void power_editor::choose_tool(tool const Tool)
{
	if (Tool != m_tool)
		end_run();
	m_tool = Tool;
}

void power_editor::select(powerpole_node *Pole, powerline_node *Line)
{
	if (Pole != m_selected_pole)
	{
		m_aiming = -1;
		m_dragged_lamp = -1;
	}
	m_selected_pole = Pole;
	m_selected_line = Line;
	if (Pole != nullptr && false == Pole->Definition().spec.lamps.empty())
	{
		// a lamp added to it is like the one it has, until another is chosen
		auto const &lamp{Pole->Definition().spec.lamps.front()};
		auto const &catalogue{PowerlineCatalogue()};
		auto const arms{codes_of(catalogue.Arms())};
		auto const luminaires{codes_of(catalogue.Luminaires())};
		if (auto const arm{std::ranges::find(arms, lamp.arm)}; arm != arms.end())
			m_added_arm = static_cast<int>(std::distance(arms.begin(), arm));
		if (auto const luminaire{std::ranges::find(luminaires, lamp.luminaire)}; luminaire != luminaires.end())
			m_added_luminaire = static_cast<int>(std::distance(luminaires.begin(), luminaire));
	}
	if (Pole != nullptr && m_tool == tool::pole)
	{
		// the options take the pole picked, so the next ones are put down alike
		auto const &spec{Pole->Definition().spec};
		if ((spec.family == powerline::PoleFamily::lattice) != (m_page == page::high))
			choose_page(page_of(spec));
		auto const codes{family_codes(PowerlineCatalogue(), static_cast<int>(spec.family))};
		if (auto const found{std::ranges::find(codes, spec.code)}; found != codes.end())
		{
			m_choice.family = static_cast<int>(spec.family);
			auto const index{static_cast<int>(std::distance(codes.begin(), found))};
			if (m_page != page::high)
				m_choice.code = index;
			else if (take_tower(index))
				status(wires_text(true));
		}
	}
}

void power_editor::remove_line(powerline_node &Line)
{
	m_undo.push_back({.group = m_group, .line = &Line, .removed = true});
	Line.editorRemoved = true;
	Line.Hide();
}

namespace
{

// the points of the line apart from those fixed to the pole: the parts of it on either side of the pole, each of at least two
// points (a part of one point hangs no span)
std::vector<std::vector<powerline::LinePoint>> parts_without(std::vector<powerline::LinePoint> const &Points, std::string_view Pole)
{
	std::vector<std::vector<powerline::LinePoint>> parts(1);
	for (auto const &point : Points)
	{
		if (point.pole != Pole)
		{
			parts.back().push_back(point);
			continue;
		}
		if (false == parts.back().empty())
			parts.emplace_back();
	}
	std::erase_if(parts, [](std::vector<powerline::LinePoint> const &Part) { return Part.size() < 2; });
	// the ends of a part are where its conductor is tied off now
	for (auto &part : parts)
	{
		part.front().anchor = true;
		part.back().anchor = true;
	}
	return parts;
}

} // namespace

void power_editor::remove_pole(powerpole_node &Pole, bool const WholeLines)
{
	m_undo.push_back({.group = m_group, .pole = &Pole, .removed = true});
	Pole.editorRemoved = true;
	Pole.Hide();
	// the lines hung on it lose their spans to it: a line through it parts in two, one ending on it gets shorter, one left
	// without a span goes, a part split off staying in the layer of its line. WholeLines: the lines hung on it go as a whole
	for (auto *line : hungOn(Pole))
	{
		auto definition{line->Definition()};
		auto parts{WholeLines ? std::vector<std::vector<powerline::LinePoint>>{} : parts_without(definition.points, Pole.name())};
		if (parts.empty())
		{
			remove_line(*line);
			continue;
		}
		for (std::size_t part = 1; part < parts.size(); ++part)
		{
			auto other{definition};
			other.points = std::move(parts[part]);
			create_line(other)->layer(line->layer());
		}
		definition.points = std::move(parts.front());
		redefine_line(*line, definition);
	}
}

bool power_editor::delete_at_hand(bool const WholeLines)
{
	if (m_tool == tool::select)
		return false;
	auto *pole{m_hover_pole};
	if (pole == nullptr && false == m_run_placed.empty())
		pole = m_run_placed.back();
	if (pole == nullptr)
		return false;
	if (std::string reason; auto const *locked{lockedOf(*pole, reason)})
	{
		status(format(STR_C("\"%s\" can't be edited: %s"), locked->name().c_str(), reason.c_str()), true);
		return true;
	}
	++m_group;
	auto const last{false == WholeLines && false == m_run_poles.empty() && m_run_poles.back() == pole};
	remove_pole(*pole, WholeLines);
	if (false == last)
	{
		end_run();
		if (WholeLines)
			status(STR("The pole is deleted with the lines hung on it, Ctrl+Z brings them back"));
		else
			status(STR("The pole is deleted, its spans with it: a line through it parts in two. Ctrl+Z brings it back"));
		return true;
	}
	// the last pole of the run taken away: the run goes on from the pole before it, its lines as they're left
	m_run_poles.pop_back();
	if (false == m_run_placed.empty() && m_run_placed.back() == pole)
		m_run_placed.pop_back();
	std::erase_if(m_run, [](powerline_node const *Line) { return false == shown(Line); });
	if (m_run_poles.size() < 2)
		m_run.clear();
	status(STR("The last pole is deleted, Ctrl+Z brings it back; the line goes on from the pole before it"));
	return true;
}

bool power_editor::pick_instance(scene::basic_node const *Node)
{
	if (Node == nullptr || Node->m_generated == false)
		return false;
	auto const &poles{simulation::PowerPoles.sequence()};
	auto const found{std::ranges::find_if(poles, [Node](powerpole_node const *Pole) { return Pole->Model() == Node && false == Pole->editorRemoved; })};
	if (found == poles.end())
		return false;
	if (false == e.m_power_open)
		e.choose_work_area(editor_mode::work_area::power);
	choose_page(page_of((*found)->Definition().spec));
	choose_tool(tool::select);
	select(*found, nullptr);
	status(STR("A power pole: it's selected in the Power lines tool. Del deletes it with its spans, Shift+Del with its lines"));
	return true;
}

bool power_editor::delete_selected(bool const WholeLines)
{
	auto const *node{m_selected_pole != nullptr ? static_cast<scene::basic_node const *>(m_selected_pole) : static_cast<scene::basic_node const *>(m_selected_line)};
	if (node == nullptr)
		return delete_at_hand(WholeLines);
	// deleting a pole changes the lines hung on it too
	std::string reason;
	auto const *locked{m_selected_pole != nullptr ? lockedOf(*m_selected_pole, reason) : nullptr};
	if (m_selected_pole == nullptr && false == editable(*node, reason))
		locked = node;
	if (locked != nullptr)
	{
		status(format(STR_C("\"%s\" can't be edited: %s"), locked->name().c_str(), reason.c_str()), true);
		return true;
	}
	++m_group;
	end_run();
	auto const pole{m_selected_pole != nullptr};
	if (pole)
		remove_pole(*m_selected_pole, WholeLines);
	else
		remove_line(*m_selected_line);
	m_selected_pole = nullptr;
	m_selected_line = nullptr;
	if (pole && WholeLines)
		status(STR("The pole is deleted with the lines hung on it, Ctrl+Z brings them back"));
	else if (pole)
		status(STR("The pole is deleted, its spans with it: a line through it parts in two. Ctrl+Z brings it back"));
	else
		status(STR("Deleted; Ctrl+Z brings it back"));
	return true;
}

bool power_editor::undo()
{
	if (m_undo.empty())
		return false;
	auto const group{m_undo.back().group};
	std::set<std::string, std::less<>> poles;
	std::set<powerline_node const *> lines;
	while (false == m_undo.empty() && m_undo.back().group == group)
	{
		auto const step{m_undo.back()};
		m_undo.pop_back();
		if (auto *pole{step.pole}; pole != nullptr)
		{
			poles.insert(pole->name());
			pole->editorRemoved = step.created;
			if (step.pole_before.has_value())
				pole->Define(*step.pole_before);
			pole->mark_dirty();
			if (step.created)
				pole->Hide();
			else
				pole->Show();
		}
		if (auto *line{step.line}; line != nullptr)
		{
			line->editorRemoved = step.created;
			if (step.line_before.has_value())
				line->Define(*step.line_before);
			line->mark_dirty();
			line->Hide();
			lines.insert(line);
		}
	}
	// shown once all the poles are as they were: the lines taken back, and those on the poles brought back
	for (auto *line : simulation::PowerLines.sequence())
	{
		if (shown(line) && (lines.contains(line) || std::ranges::any_of(line->Definition().points, [&poles](powerline::LinePoint const &Point) { return poles.contains(Point.pole); })))
			line->Show(Global.AirTemperature);
	}
	end_run();
	status(STR("Taken back"));
	return true;
}

void power_editor::status(std::string const &Text, bool const Error) const
{
	m_status = Text;
	e.ui()->set_status(Text, Error);
}

// --- drawing over the view ---

namespace
{

struct span_preview
{
	glm::dvec3 from;
	glm::dvec3 to;
	double length;
	std::string problem; // why the span can't be hung: drawn in red under its length
};

// the span from the end of the run to the cursor with its length, red with the reason when it can't be hung
void draw_span(ImDrawList *Drawlist, screen_projection const &Projection, span_preview const &Span, float const Scale)
{
	auto const fails{false == Span.problem.empty()};
	auto const colour{fails ? overlay_color::invalid : overlay_color::marked};
	Projection.line(Drawlist, Span.from, Span.to, colour, (fails ? 2.5f : 1.5f) * Scale);
	if (ImVec2 point; Projection.project(Span.to, point))
	{
		auto text{format("%.1f m", Span.length)};
		if (fails)
			text += "\n" + Span.problem;
		// on a dark plate, readable over the sky and the ground alike
		auto const wrap{360.0f * Scale};
		ImVec2 const at{point.x + 10.0f * Scale, point.y - 20.0f * Scale};
		auto const size{ImGui::CalcTextSize(text.c_str(), nullptr, false, wrap)};
		auto const pad{4.0f * Scale};
		Drawlist->AddRectFilled({at.x - pad, at.y - pad}, {at.x + size.x + pad, at.y + size.y + pad}, IM_COL32(20, 22, 26, 210), 4.0f * Scale);
		Drawlist->AddText(nullptr, 0.0f, at, colour, text.c_str(), nullptr, wrap);
	}
}

} // namespace

void power_editor::draw_overlay() const
{
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto const scale{Global.ui_scale};
	draw_lines(drawlist, projection, camera, scale);
	draw_poles(drawlist, projection, camera, scale);
	if (ImGui::GetIO().WantCaptureMouse)
		return;
	draw_at_cursor(drawlist, projection, scale);
}

void power_editor::draw_lines(ImDrawList *Drawlist, screen_projection const &Projection, glm::dvec3 const &Camera, float const Scale) const
{
	ImU32 const line_colour{IM_COL32(255, 210, 60, 120)};
	for (auto const *line : simulation::PowerLines.sequence())
	{
		if (false == shown(line))
			continue;
		auto const &points{line->Definition().points};
		auto const marked{line == m_selected_line || line == m_hover_line};
		ImU32 colour{line_colour};
		if (line == m_selected_line)
			colour = overlay_color::selected;
		else if (marked)
			colour = overlay_color::highlight;
		for (std::size_t index = 1; index < points.size(); ++index)
		{
			if (glm::distance(points[index].position, Camera) < kRange)
				Projection.line(Drawlist, points[index - 1].position, points[index].position, colour, (marked ? 2.5f : 1.0f) * Scale);
		}
	}
}

void power_editor::draw_poles(ImDrawList *Drawlist, screen_projection const &Projection, glm::dvec3 const &Camera, float const Scale) const
{
	ImU32 const pole_colour{IM_COL32(255, 210, 60, 200)};
	for (auto const *pole : simulation::PowerPoles.sequence())
	{
		if (false == shown(pole) || glm::distance(pole->Definition().position, Camera) > kRange)
			continue;
		auto const marked{pole == m_selected_pole || pole == m_hover_pole};
		ImU32 colour{pole_colour};
		if (pole == m_selected_pole)
			colour = overlay_color::selected;
		else if (pole == m_hover_pole || std::ranges::find(m_run_poles, pole) != m_run_poles.end())
			colour = overlay_color::highlight;
		auto const foot{pole->Definition().position};
		Projection.line(Drawlist, foot, pole_top(*pole), colour, (marked ? 3.0f : 1.5f) * Scale);
		if (ImVec2 point; Projection.project(foot, point))
			Drawlist->AddCircleFilled(point, (marked ? 4.0f : 2.5f) * Scale, colour);
	}
}

void power_editor::draw_at_cursor(ImDrawList *Drawlist, screen_projection const &Projection, float const Scale) const
{
	if (m_aiming >= 0 && m_selected_pole != nullptr)
	{
		// the way the arm will reach out, from the pole to the cursor
		auto const foot{m_selected_pole->Definition().position};
		auto const cursor{std::as_const(e).cursor_ground()};
		Projection.line(Drawlist, foot, glm::dvec3{cursor.x, foot.y, cursor.z}, overlay_color::grip, 2.5f * Scale);
		return;
	}
	if (m_tool == tool::select)
		return;
	// where the next pole goes, and the span to it from the end of the run
	auto const cursor{m_hover_pole != nullptr ? m_hover_pole->Definition().position : std::as_const(e).cursor_ground()};
	if (false == m_run_poles.empty() && (m_tool == tool::wire || m_carry))
	{
		// the span checked as a click would check it: to the pole under the cursor, or to the one the pole tool puts there
		span_verdict verdict{glm::length(plan(cursor - m_run_poles.back()->Definition().position)), {}, {}};
		if (m_hover_pole != nullptr)
			verdict = check_span(standing_pole(*m_hover_pole));
		else if (m_tool == tool::pole && m_problem.empty())
			verdict = check_span(planned_pole(cursor));
		draw_span(Drawlist, Projection, {pole_top(*m_run_poles.back()), m_hover_pole != nullptr ? pole_top(*m_hover_pole) : cursor + glm::dvec3{0.0, planned_height(), 0.0}, verdict.length, verdict.problem}, Scale);
	}
	if (m_tool == tool::pole && m_hover_pole == nullptr)
		Projection.line(Drawlist, cursor, cursor + glm::dvec3{0.0, planned_height(), 0.0}, m_problem.empty() ? overlay_color::grip : overlay_color::invalid, 2.0f * Scale);
}

// --- the panels ---

void power_editor::render_tool_options()
{
	if (auto const added{m_wizard.render()}; false == added.empty())
		take_added_luminaire(added);
	render_page();
}

namespace
{

// the heading of a part of the options, as the page of the voltage names it
char const *page_text(power_editor::page const Page, char const *const Low, char const *const Medium, char const *const High)
{
	if (Page == power_editor::page::medium)
		return Medium;
	return Page == power_editor::page::high ? High : Low;
}

} // namespace

void power_editor::render_page()
{
	if (auto const &catalogue{PowerlineCatalogue()}; catalogue.Conductors().empty() && catalogue.SpunPoles().empty() && catalogue.SteelPoles().empty())
	{
		ImGui::TextWrapped("%s", STR_C("The catalogue of the power lines isn't loaded: data/powerline_catalog.txt is needed"));
		return;
	}
	switch (m_tool)
	{
	case tool::select:
		ImGui::SeparatorText(page_text(m_page, STR_C("nN: select"), STR_C("SN: select"), STR_C("WN: select")));
		ImGui::TextWrapped("%s", STR_C("LMB on a pole or a line selects it: its settings are in the inspector, Del deletes it."));
		return;
	case tool::pole:
		if (m_page == page::high)
			render_tower_options();
		else
			render_pole_options();
		render_wire_options();
		return;
	case tool::wire:
		render_wire_options();
		ImGui::TextWrapped("%s", STR_C("LMB on the poles one after another hangs the conductor between them; Enter or Esc ends the line, Esc once more takes the select tool; Del deletes the pole under the cursor."));
		return;
	}
}

void power_editor::render_pole_options()
{
	auto const &catalogue{PowerlineCatalogue()};
	ImGui::SeparatorText(m_page == page::medium ? STR_C("SN: the next pole") : STR_C("nN: the next pole"));
	if (begin_fields("##powerpole", 0.40f))
	{
		field_row("Kind##powerfamily");
		if (std::array<char const *, 4> const families{STR_C("Spun concrete (E)"), STR_C("Reinforced concrete (ZN)"), STR_C("Concrete lighting (EOP)"), STR_C("Steel lighting")}; ImGui::Combo("##powerfamily", &m_choice.family, families.data(), static_cast<int>(families.size())))
		{
			// a lighting pole carries a lamp and no conductor, a pole of the line its clamp, or its crossarm (SN)
			m_choice.code = 0;
			auto const line_fitting{m_page == page::medium ? powerline::Fitting::crossarm : powerline::Fitting::clamp};
			auto const lighting{m_choice.family >= static_cast<int>(powerline::PoleFamily::lighting)};
			m_choice.fitting = static_cast<int>(lighting ? powerline::Fitting::none : line_fitting);
			m_choice.lamp = lighting;
		}
		item_tooltip("The family of the pole, as its maker gives it: the spun prestressed E and the two-branch ZN poles carry the lines, the EOP and the steel poles the lamps");
		field_row("Pole##powercode");
		code_combo("##powercode", family_codes(catalogue, m_choice.family), m_choice.code, {}, m_weak_poles);
		item_tooltip("The type of the pole in the catalogue: its length in m and its strength. In red: too weak to start or end a line of the conductor below");
		field_row("Fitting##powerfitting");
		std::array<char const *, 3> const fittings{STR_C("None"), STR_C("Clamp of a bundle"), STR_C("Crossarm")};
		ImGui::Combo("##powerfitting", &m_choice.fitting, fittings.data(), static_cast<int>(fittings.size()));
		item_tooltip("What the conductors are fixed with: the bracket with the clamp of an insulated bundle (AsXSn), or a crossarm with the insulators of bare conductors (AFL). Without it no conductor hangs on the pole");
		if (m_choice.fitting == static_cast<int>(powerline::Fitting::clamp))
		{
			field_row("Clamp##powerclamp");
			code_combo("##powerclamp", codes_of(catalogue.Clamps()), m_choice.clamp);
		}
		else if (m_choice.fitting == static_cast<int>(powerline::Fitting::crossarm))
		{
			field_row("Crossarm##powercrossarm");
			code_combo("##powercrossarm", codes_of(catalogue.Crossarms()), m_choice.crossarm);
		}
		field_row("Lamp##powerlamp");
		ImGui::Checkbox("##powerlamp", &m_choice.lamp);
		item_tooltip("An arm with a luminaire on the pole: it lights when it's dark, as the lights of the models do");
		if (m_choice.lamp)
		{
			field_row("Arm##powerarm");
			code_combo("##powerarm", codes_of(catalogue.Arms()), m_choice.arm);
			item_tooltip("The arm: W1-<reach in cm>/<tilt in degrees>");
			models_switch("Also the models (nodes)##powermodels", m_model_luminaires);
			field_row("Luminaire##powerluminaire");
			luminaire_choice("##powerluminaire", m_choice.luminaire);
			field_row("Another model##powerwizardopen");
			if (ImGui::Button(STR_C("Add a luminaire of a model...")))
				m_wizard.open();
			item_tooltip("A window which adds a luminaire drawn with a model of the game which isn't one of the catalogue (a lamp of a set of models): it measures the model, hangs it on the arm and writes the luminaire to the catalogue beside the model");
			field_row("Other side##powerside");
			ImGui::Checkbox("##powerside", &m_choice.other_side);
			item_tooltip("The arm reaches out to the other side of the line");
		}
		render_turn_options();
		render_lean_options();
		ImGui::EndTable();
	}
	render_pole_check();
}

void power_editor::render_tower_options()
{
	auto const &catalogue{PowerlineCatalogue()};
	ImGui::SeparatorText(STR_C("WN: the next pole"));
	if (begin_fields("##powertower", 0.40f))
	{
		field_row("Tower##powertowercode");
		if (code_combo("##powertowercode", codes_of(catalogue.LatticePoles()), m_choice.code) && take_tower(m_choice.code))
			status(wires_text(true));
		item_tooltip("The tower of the catalogue: its series, its type and the height of its lowest arm in m. B2 is a 110 kV line of one circuit, C3 of two, H52 is 220 kV, Y52 and E33 are 400 kV. P, PS, PL and Pm hold the conductors up, M ties them off: at a turn and at the end of a line");
		if (false == catalogue.LatticePoles().empty())
		{
			auto const &tower{catalogue.LatticePoles()[std::clamp(m_choice.code, 0, static_cast<int>(catalogue.LatticePoles().size()) - 1)]};
			field_row("Voltage##powertowervoltage");
			ImGui::Text("%d kV", tower.voltage);
			field_row("Height##powertowerheight");
			ImGui::Text("%.1f m", powerline::LatticeHeight(tower));
			if (tower.span > 0.0)
			{
				field_row("Designed span##powertowerspan");
				ImGui::Text("%.0f m", tower.span);
			}
		}
		render_turn_options();
		ImGui::EndTable();
	}
	render_pole_check();
}

void power_editor::render_turn_options()
{
	field_row("Along the line##poweryawfollow");
	ImGui::Checkbox("##poweryawfollow", &m_choice.yaw_follows);
	item_tooltip("The pole is turned along the line, between the pole before it and the one after it; otherwise by the turn below");
	if (false == m_choice.yaw_follows)
	{
		field_row("Turn (deg)##poweryaw");
		ImGui::DragFloat("##poweryaw", &m_choice.yaw, 1.0f, -180.0f, 180.0f, "%.0f");
	}
}

void power_editor::render_lean_options()
{
	field_row("Lean (deg)##powerlean");
	auto lean_changed{ImGui::Checkbox("##powerlean", &m_choice.lean)};
	item_tooltip("No pole is set quite straight: each one put down leans a little, at random, up to the angle beside");
	ImGui::SameLine();
	ImGui::BeginDisabled(false == m_choice.lean);
	ImGui::SetNextItemWidth(-1.0f);
	auto const most_lean_before{m_choice.most_lean};
	lean_changed = ImGui::DragFloat("##powermostlean", &m_choice.most_lean, 0.05f, 0.0f, 3.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp) || lean_changed;
	// a value typed in can be nan, which the clamp lets through
	if (false == std::isfinite(m_choice.most_lean))
		m_choice.most_lean = most_lean_before;
	item_tooltip("The most a pole put down leans off the upright, in degrees");
	ImGui::EndDisabled();
	if (lean_changed)
		draw_lean();
}

void power_editor::render_pole_check()
{
	check_choice();
	if (false == m_problem.empty())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(overlay_color::invalid));
		ImGui::TextWrapped("%s", m_problem.c_str());
		ImGui::PopStyleColor();
	}
	ImGui::Checkbox(STR_C("Carry the conductor on"), &m_carry);
	item_tooltip("Each pole put down gets the conductor hung from the pole before it; LMB on an existing pole runs the line on to it. Enter or Esc ends the line, Esc once more takes the select tool; Del deletes the pole under the cursor, or the last one put down");
}

void power_editor::render_wire_options()
{
	auto const &catalogue{PowerlineCatalogue()};
	ImGui::SeparatorText(page_text(m_page, STR_C("nN: the conductor"), STR_C("SN: the conductor"), STR_C("WN: the conductors")));
	if (begin_fields("##powerwire", 0.40f))
	{
		field_row("Conductor##powerconductor");
		// the pole of the options is checked as the end of a line of each conductor: with the pole tool alone
		auto const ends{m_tool == tool::pole};
		std::vector<bool> weak;
		if (ends)
		{
			for (auto const &problem : m_end_problems)
				weak.push_back(false == problem.empty());
		}
		auto listed{high_voltage_wires(catalogue)};
		if (m_page != page::high)
			listed.flip();
		if (code_combo("##powerconductor", codes_of(catalogue.Conductors()), m_choice.conductor, listed, weak))
			m_choice.conductor_by_hand = true;
		if (m_page == page::high)
			item_tooltip("The conductor of the phases: AFL, the bare steel-aluminium one. Whether the tower bears it isn't checked, the sources of the catalogue don't give what the towers bear");
		else
			item_tooltip("The conductor of the catalogue: AsXSn, the insulated bundle of the low voltage lines (cores x section in mm2), or AFL, the bare steel-aluminium conductor. In red: the pole above can't start or end a line of it");
		if (auto const *wire{chosen_conductor()}; wire != nullptr)
		{
			field_row("Diameter##powerdiameter");
			ImGui::Text("%.1f mm, %.0f kg/km", wire->diameter * 1000.0, wire->massPerMetre * 1000.0);
		}
		if (m_page == page::high)
		{
			field_row("Earth wire##powerearthwire");
			if (code_combo("##powerearthwire", codes_of(catalogue.Conductors()), m_choice.earth_wire, listed))
				m_choice.earth_by_hand = true;
			item_tooltip("The conductor over the phases, on the top of the towers, which takes the lightning");
		}
		ImGui::EndTable();
	}
	if (auto const index{static_cast<std::size_t>(std::max(m_choice.conductor, 0))}; m_tool == tool::pole && index < m_end_problems.size() && false == m_end_problems[index].empty())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(overlay_color::invalid));
		ImGui::TextWrapped("%s", m_end_problems[index].c_str());
		ImGui::PopStyleColor();
	}
}

void power_editor::render_selection()
{
	if (m_selected_pole != nullptr)
		render_pole_selection(*m_selected_pole);
	else if (m_selected_line != nullptr)
		render_line_selection(*m_selected_line);
	else
		ImGui::TextDisabled("%s", STR_C("Nothing selected: the select tool picks a pole or a line"));
}

void power_editor::render_pole_selection(powerpole_node &Pole)
{
	auto const &entry{Pole.Definition()};
	ImGui::SeparatorText(STR_C("Pole"));
	ImGui::TextUnformatted(Pole.name().c_str());
	ImGui::Text("%s %s", powerline::FamilyName(entry.spec.family).c_str(), entry.spec.code.c_str());
	ImGui::Text(STR_C("Position: %.2f %.2f %.2f"), entry.position.x, entry.position.y, entry.position.z);
	std::string reason;
	// turning or leaning moves the end fixings of the lines hung on the pole: as for deleting, a locked line locks the pole
	auto const *locked{lockedOf(Pole, reason)};
	auto const can{locked == nullptr};
	if (false == can)
		ImGui::TextDisabled(STR_C("Read only: %s"), locked == &Pole ? reason.c_str() : format(STR_C("\"%s\" can't be edited: %s"), locked->name().c_str(), reason.c_str()).c_str());
	ImGui::BeginDisabled(false == can);
	auto yaw{static_cast<float>(entry.yaw)};
	auto const turned{ImGui::DragFloat(STR_C("Turn (deg)##selectedyaw"), &yaw, 1.0f, -360.0f, 360.0f, "%.0f")};
	// the whole drag is one change for Ctrl+Z: the group is opened as it starts
	if (ImGui::IsItemActivated())
		++m_group;
	if (turned)
	{
		auto changed{entry};
		changed.yaw = yaw;
		redefine_pole(Pole, changed);
	}
	auto const tower{entry.spec.family == powerline::PoleFamily::lattice};
	if (false == tower)
		render_lean(Pole);
	if (ImGui::Button(STR_C("Take its kind")))
		select(&Pole, nullptr);
	item_tooltip("The pole tool puts down the next poles of this kind");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete")))
		delete_selected();
	item_tooltip("The pole goes with its spans: a line through it parts in two (Del)");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete with its lines")))
		delete_selected(true);
	item_tooltip("The pole goes with the whole lines hung on it (Shift+Del)");
	if (false == tower)
		render_lamps(Pole);
	ImGui::EndDisabled();
}

void power_editor::render_lean(powerpole_node &Pole)
{
	auto const &entry{Pole.Definition()};
	glm::vec2 lean{entry.lean};
	auto const leant{ImGui::DragFloat2(STR_C("Lean (deg)##selectedlean"), &lean.x, 0.02f, -5.0f, 5.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp)};
	if (ImGui::IsItemActivated())
		++m_group;
	item_tooltip("How far the pole stands off the upright, round its own axes: across the line, then along it");
	if (leant && std::isfinite(lean.x) && std::isfinite(lean.y))
	{
		auto changed{entry};
		changed.lean = glm::round(glm::dvec2{lean} * 100.0) / 100.0;
		redefine_pole(Pole, changed);
	}
	if (entry.lean != glm::dvec2{0.0})
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Upright")))
		{
			++m_group;
			auto changed{entry};
			changed.lean = glm::dvec2{0.0};
			redefine_pole(Pole, changed);
		}
	}
}

void power_editor::render_lamps(powerpole_node &Pole)
{
	ImGui::SeparatorText(STR_C("Lamps"));
	if (Pole.Definition().spec.lamps.empty())
		ImGui::TextDisabled("%s", STR_C("No lamp on this pole"));
	for (int index = 0; index < static_cast<int>(Pole.Definition().spec.lamps.size()); ++index)
	{
		if (render_lamp(Pole, index))
			break;
	}
	if (m_aiming >= 0)
		ImGui::TextWrapped("%s", STR_C("LMB on the ground: the arm reaches out over it. Esc leaves it as it is."));
	render_added_lamp(Pole);
}

bool power_editor::render_lamp(powerpole_node &Pole, int const Index)
{
	auto const lamp{Pole.Definition().spec.lamps[Index]};
	ImGui::PushID(Index);
	ImGui::Text("%d. %s, %s", Index + 1, lamp.arm.c_str(), lamp.luminaire.c_str());
	// the heading dragged is shown as it goes, the model made once it's let go, not for each degree on the way
	auto value{m_dragged_lamp == Index ? m_heading_dragged : static_cast<float>(lamp.heading)};
	ImGui::SetNextItemWidth(6.0f * ImGui::GetFontSize());
	ImGui::DragFloat(STR_C("Heading (deg)##lampheading"), &value, 1.0f, -360.0f, 720.0f, "%.0f");
	item_tooltip("Where the arm reaches out to, round the pole from its own z axis: let go, the lamp is made so if it has room there");
	std::optional<double> heading;
	if (ImGui::IsItemActive())
	{
		m_dragged_lamp = Index;
		m_heading_dragged = value;
	}
	if (ImGui::IsItemDeactivated())
	{
		m_dragged_lamp = -1;
		if (ImGui::IsItemDeactivatedAfterEdit())
			heading = value;
	}
	if (ImGui::SmallButton("-15"))
		heading = lamp.heading - 15.0;
	ImGui::SameLine();
	if (ImGui::SmallButton("+15"))
		heading = lamp.heading + 15.0;
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Other side")))
		heading = lamp.heading + 180.0;
	item_tooltip("The arm turned half round, to the other side of the pole");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Aim")))
	{
		m_aiming = Index;
		status(STR("LMB on the ground: the arm reaches out over it. Esc leaves it as it is."));
	}
	item_tooltip("The next LMB on the ground turns the arm to reach out over the place clicked");
	ImGui::SameLine();
	auto changed{false};
	if (ImGui::SmallButton(STR_C("Remove")))
		changed = remove_lamp(Pole, Index);
	else if (heading.has_value())
		changed = turn_lamp(Pole, Index, *heading);
	ImGui::PopID();
	return changed;
}

void power_editor::luminaire_choice(char const *Id, int &Chosen) const
{
	auto const &luminaires{PowerlineCatalogue().Luminaires()};
	std::vector<bool> listed;
	for (auto const &luminaire : luminaires)
		listed.push_back(m_model_luminaires || luminaire.model.empty());
	code_combo(Id, codes_of(luminaires), Chosen, listed);
}


void power_editor::take_added_luminaire(std::string_view const Code)
{
	// the catalogue is read anew with the luminaire: the places of the luminaires in its list may have changed
	auto const &luminaires{PowerlineCatalogue().Luminaires()};
	auto const found{std::ranges::find(luminaires, Code, [](powerline::Luminaire const &Lamp) { return Lamp.info.code; })};
	auto const index{found == luminaires.end() ? 0 : static_cast<int>(std::distance(luminaires.begin(), found))};
	m_choice.luminaire = index;
	m_added_luminaire = index;
	m_model_luminaires = true;
	m_checked.clear();
	status(m_wizard.last_status());
}

void power_editor::render_added_lamp(powerpole_node &Pole)
{
	auto const &catalogue{PowerlineCatalogue()};
	if (catalogue.Arms().empty() || catalogue.Luminaires().empty())
		return;
	if (begin_fields("##addedlamp", 0.40f))
	{
		field_row("Arm##addedarm");
		code_combo("##addedarm", codes_of(catalogue.Arms()), m_added_arm);
		item_tooltip("The arm: W1-<reach in cm>/<tilt in degrees>");
		models_switch("Also the models (nodes)##addedmodels", m_model_luminaires);
		field_row("Luminaire##addedluminaire");
		luminaire_choice("##addedluminaire", m_added_luminaire);
		ImGui::EndTable();
	}
	auto const add{ImGui::Button(STR_C("Add the lamp"))};
	item_tooltip("An arm with the luminaire is added to the pole where it has room: on the other side, across, or round it");
	if (false == add)
		return;
	powerline::LampSpec lamp;
	lamp.arm = catalogue.Arms()[std::clamp(m_added_arm, 0, static_cast<int>(catalogue.Arms().size()) - 1)].info.code;
	lamp.luminaire = catalogue.Luminaires()[std::clamp(m_added_luminaire, 0, static_cast<int>(catalogue.Luminaires().size()) - 1)].info.code;
	add_lamp(Pole, std::move(lamp));
}

bool power_editor::add_lamp(powerpole_node &Pole, powerline::LampSpec Lamp)
{
	auto lamps{Pole.Definition().spec.lamps};
	auto const free{free_heading(Pole, Lamp)};
	// with no room anywhere, the other side is tried anyway, for the reason it can't be
	Lamp.heading = free.value_or(whole_heading((lamps.empty() ? 0.0 : lamps.front().heading) + 180.0));
	auto const heading{Lamp.heading};
	lamps.push_back(std::move(Lamp));
	++m_group;
	if (false == refit_lamps(Pole, lamps))
		return false;
	status(format(STR_C("Lamp %d added, its arm at %.0f deg: turn it in the list above"), static_cast<int>(lamps.size()), heading));
	return true;
}

bool power_editor::turn_lamp(powerpole_node &Pole, int const Index, double const Heading)
{
	auto lamps{Pole.Definition().spec.lamps};
	if (Index < 0 || Index >= static_cast<int>(lamps.size()))
		return false;
	lamps[Index].heading = whole_heading(Heading);
	++m_group;
	return refit_lamps(Pole, lamps);
}

bool power_editor::remove_lamp(powerpole_node &Pole, int const Index)
{
	auto lamps{Pole.Definition().spec.lamps};
	if (Index < 0 || Index >= static_cast<int>(lamps.size()))
		return false;
	lamps.erase(lamps.begin() + Index);
	++m_group;
	m_aiming = -1;
	return refit_lamps(Pole, lamps);
}

namespace
{

powerpole_node *pole_nearest(glm::dvec3 const &Point)
{
	powerpole_node *nearest{nullptr};
	for (auto *pole : simulation::PowerPoles.sequence())
	{
		if (shown(pole) && (nearest == nullptr || glm::distance(pole->Definition().position, Point) < glm::distance(nearest->Definition().position, Point)))
			nearest = pole;
	}
	return nearest;
}

} // namespace

bool power_editor::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "powerchoose")
	{
		selftest_choose(Words);
		return true;
	}
	if (selftest_choice(Command, Words) || selftest_state(Command))
		return true;
	if (Command != "powerlean" && Command != "powerlamp")
		return false;
	if (m_selected_pole == nullptr)
	{
		WriteLog(format("SELFTEST %s: no pole selected", Command.c_str()));
		return true;
	}
	auto &pole{*m_selected_pole};
	if (Command == "powerlean")
	{
		auto entry{pole.Definition()};
		Words >> entry.lean.x >> entry.lean.y;
		++m_group;
		redefine_pole(pole, entry);
		WriteLog(format("SELFTEST powerlean: %.2f %.2f", entry.lean.x, entry.lean.y));
		return true;
	}
	std::string what;
	Words >> what;
	auto const done{selftest_lamp(pole, what, Words)};
	WriteLog(format("SELFTEST powerlamp %s: %s", what.c_str(), done ? "done" : "refused"));
	return true;
}

bool power_editor::selftest_choice(std::string_view const Command, std::istringstream &Words)
{
	if (Command == "powerselect")
	{
		glm::dvec3 point{0.0};
		Words >> point.x >> point.y >> point.z;
		select(pole_nearest(point), nullptr);
		WriteLog(format("SELFTEST powerselect: %s", m_selected_pole != nullptr ? m_selected_pole->name().c_str() : "none"));
		return true;
	}
	if (Command == "powerfit")
	{
		std::string model;
		std::string code;
		Words >> model >> code;
		if (auto const added{m_wizard.add_guessed(model, code)}; false == added.empty())
			take_added_luminaire(added);
		return true;
	}
	if (Command == "powertool")
	{
		std::string name;
		Words >> name;
		auto chosen{tool::select};
		if (name == "pole")
			chosen = tool::pole;
		else if (name == "wire")
			chosen = tool::wire;
		choose_tool(chosen);
		WriteLog(format("SELFTEST powertool: %s", name.c_str()));
		return true;
	}
	if (Command == "powerpage")
	{
		std::string name;
		Words >> name;
		auto chosen{page::low};
		if (name == "medium")
			chosen = page::medium;
		else if (name == "high")
			chosen = page::high;
		choose_page(chosen);
		WriteLog(format("SELFTEST powerpage: %s", name.c_str()));
		return true;
	}
	if (Command == "powerpick")
	{
		// the model of the pole Back from the newest (1: the newest) as a click elsewhere in the editor meets it
		std::size_t back{1};
		Words >> back;
		auto const &poles{simulation::PowerPoles.sequence()};
		auto const *pole{back >= 1 && back <= poles.size() ? poles[poles.size() - back] : nullptr};
		auto const picked{pole != nullptr && e.power_pick_instance(pole->Model())};
		WriteLog(format("SELFTEST powerpick: %s, %s", pole != nullptr ? pole->name().c_str() : "none", picked ? "selected" : "not taken"));
		return true;
	}
	if (Command == "powerwizard")
	{
		std::string model;
		Words >> model;
		m_wizard.show(model);
		WriteLog(format("SELFTEST powerwizard: %s", model.c_str()));
		return true;
	}
	return false;
}

void power_editor::selftest_choose(std::istringstream &Words)
{
	// the family of the next pole (0 E, 1 ZN, 2 EOP, 3 steel, 4 lattice), its code and the conductor, by their codes
	std::string code;
	std::string conductor;
	Words >> m_choice.family >> code >> conductor;
	auto const codes{family_codes(PowerlineCatalogue(), m_choice.family)};
	if (auto const found{std::ranges::find(codes, code)}; found != codes.end())
		m_choice.code = static_cast<int>(std::distance(codes.begin(), found));
	auto const wires{codes_of(PowerlineCatalogue().Conductors())};
	if (m_page == page::high)
		take_tower(m_choice.code);
	if (auto const found{std::ranges::find(wires, conductor)}; found != wires.end())
	{
		m_choice.conductor = static_cast<int>(std::distance(wires.begin(), found));
		m_choice.conductor_by_hand = true;
	}
	if (m_page == page::low)
		m_choice.fitting = static_cast<int>(powerline::Fitting::clamp);
	m_choice.lamp = false;
	check_choice();
	WriteLog(format("SELFTEST powerchoose: %s %s", codes.empty() ? "-" : codes[static_cast<std::size_t>(m_choice.code)].c_str(), chosen_conductor() != nullptr ? chosen_conductor()->info.code.c_str() : "-"));
}

bool power_editor::selftest_state(std::string_view const Command) const
{
	if (Command == "powerstate")
	{
		auto const index{static_cast<std::size_t>(std::max(m_choice.conductor, 0))};
		WriteLog(format("SELFTEST powerstate: end problem [%s], weak poles %zu of %zu", index < m_end_problems.size() ? m_end_problems[index].c_str() : "-",
		                static_cast<std::size_t>(std::ranges::count(m_weak_poles, true)), m_weak_poles.size()));
		WriteLog(format("SELFTEST powerstate: status [%s]", m_status.c_str()));
		WriteLog(format("SELFTEST powerstate: tool %d, run %zu poles, %zu placed, hover %s, selected %s, poles %zu, lines %zu", static_cast<int>(m_tool), m_run_poles.size(), m_run_placed.size(),
		                m_hover_pole != nullptr ? m_hover_pole->name().c_str() : "none", m_selected_pole != nullptr ? m_selected_pole->name().c_str() : "none",
		                static_cast<std::size_t>(std::ranges::count_if(simulation::PowerPoles.sequence(), [](powerpole_node const *Pole) { return false == Pole->editorRemoved; })),
		                static_cast<std::size_t>(std::ranges::count_if(simulation::PowerLines.sequence(), [](powerline_node const *Line) { return shown(Line); }))));
		return true;
	}
	if (Command == "powerlayers")
	{
		// the lines shown, with their poles and the files of their layers
		for (auto const *line : simulation::PowerLines.sequence())
		{
			if (false == shown(line))
				continue;
			std::string poles;
			for (auto const &point : line->Definition().points)
				poles += format(" %s(%.0f,%.0f)", point.pole.c_str(), point.position.x, point.position.z);
			auto const layer{scene::Layers.resolve(line->layer())};
			WriteLog(format("SELFTEST powerlayers: %s [%s ] in \"%s\"", line->name().c_str(), poles.c_str(), scene::Layers.valid(layer) ? scene::Layers.layer(layer).name.c_str() : "-"));
		}
		return true;
	}
	if (Command == "powerdump")
	{
		WriteLog(format("SELFTEST powerdump: %s", m_selected_pole != nullptr ? powerline::PoleText(m_selected_pole->Definition(), glm::dvec3{0.0}).c_str() : "none"));
		return true;
	}
	return false;
}

bool power_editor::selftest_lamp(powerpole_node &Pole, std::string_view const What, std::istringstream &Words)
{
	if (What == "add")
	{
		powerline::LampSpec lamp;
		Words >> lamp.arm >> lamp.luminaire;
		return add_lamp(Pole, std::move(lamp));
	}
	int index{0};
	if (What == "turn")
	{
		double heading{0.0};
		Words >> index >> heading;
		return turn_lamp(Pole, index - 1, heading);
	}
	if (What == "remove")
	{
		Words >> index;
		return remove_lamp(Pole, index - 1);
	}
	if (What == "aim")
	{
		Words >> index;
		m_aiming = index - 1;
		return true;
	}
	return false;
}

namespace
{

// the pole the line starts at, as the line goes over it
powerline::RunPole start_pole(powerline::LineDefinition const &Line)
{
	auto const *const pole{Line.points.empty() ? nullptr : simulation::PowerPoles.find(Line.points.front().pole)};
	return pole != nullptr ? run_pole(pole->Definition().spec, pole->Fixings()) : powerline::RunPole{};
}

} // namespace

std::string power_editor::other_page_problem(powerline::LineDefinition const &Line) const
{
	if ((start_pole(Line).tower != nullptr) == (m_page == page::high))
		return {};
	return m_page == page::high ? STR("The conductor of this line is chosen on the page nN or SN") : STR("The conductor of this line is chosen on the page WN");
}

void power_editor::render_line_selection(powerline_node &Line)
{
	auto const &definition{Line.Definition()};
	ImGui::SeparatorText(STR_C("Line"));
	ImGui::TextUnformatted(Line.name().c_str());
	ImGui::Text(STR_C("Conductor: %s"), definition.wire.info.code.c_str());
	double length{0.0};
	for (std::size_t index = 1; index < definition.points.size(); ++index)
		length += glm::distance(definition.points[index - 1].position, definition.points[index].position);
	ImGui::Text(STR_C("%d spans, %.1f m"), static_cast<int>(definition.points.size()) - 1, length);
	std::string reason;
	auto const can{editable(Line, reason)};
	if (false == can)
		ImGui::TextDisabled(STR_C("Read only: %s"), reason.c_str());
	ImGui::BeginDisabled(false == can);
	auto const other_page{other_page_problem(definition)};
	ImGui::BeginDisabled(false == other_page.empty());
	if (ImGui::Button(STR_C("Give it the chosen conductor")))
	{
		auto const earth{false == definition.points.empty() && powerline::IsEarthWire(start_pole(definition), definition.points.front().position)};
		if (auto const *wire{chosen_conductor(earth)}; wire != nullptr)
		{
			++m_group;
			auto changed{definition};
			changed.wire = *wire;
			redefine_line(Line, changed);
		}
	}
	item_tooltip("The line gets the conductor chosen in the tool options");
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete")))
		delete_selected();
	ImGui::EndDisabled();
	if (can && false == other_page.empty())
		ImGui::TextWrapped("%s", other_page.c_str());
}

// --- editor_mode: the fixed hooks ---

power_editor &editor_mode::power_tool()
{
	if (false == static_cast<bool>(m_power_editor))
		m_power_editor = std::make_shared<power_editor>(*this);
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
	return m_power_editor ? static_cast<int>(m_power_editor->m_page) : 0;
}

void editor_mode::power_choose_page(int const Page)
{
	power_tool().choose_page(static_cast<power_editor::page>(Page));
}

int editor_mode::power_tool_index() const
{
	return m_power_editor ? static_cast<int>(m_power_editor->m_tool) : static_cast<int>(power_editor::tool::pole);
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
