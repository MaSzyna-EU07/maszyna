/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSwitchDesign.hpp"

#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <format>
#include <string_view>
#include <utility>


namespace
{

enum class part_kind
{
	straight,
	arc,
	transition
};

part_kind kind_of(switch_design::part const &Part)
{
	using enum part_kind;
	if (Part.radius1 == 0.0 && Part.radius2 == 0.0)
		return straight;
	return Part.radius1 == Part.radius2 ? arc : transition;
}

void set_kind(switch_design::part &Part, part_kind const Kind)
{
	auto const radius{[&] {
		if (Part.radius2 != 0.0)
			return Part.radius2;
		return Part.radius1 != 0.0 ? Part.radius1 : 300.0;
	}()};
	switch (Kind)
	{
	using enum part_kind;
	case straight:
		Part.radius2 = 0.0;
		Part.radius1 = Part.radius2;
		break;
	case arc:
		Part.radius2 = radius;
		Part.radius1 = Part.radius2;
		break;
	case transition:
		Part.radius1 = 0.0;
		Part.radius2 = radius;
		break;
	}
}

// which value of the template the mouse is over, for the drawing to show it
namespace value
{
int constexpr radius{1};
int constexpr ratio{2};
int constexpr a{3};
int constexpr b{4};
int constexpr lead{5};
int constexpr entry{6};
int constexpr tip{7};
int constexpr heel{8};
int constexpr blade_throw{9};
int constexpr main_track{10};
int constexpr stagger{11};
int constexpr part{100};
}

void mark(int &Pointing, int const Value)
{
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) || ImGui::IsItemActive())
		Pointing = Value;
}

bool add_parts(std::vector<switch_design::part> &Parts)
{
	bool changed{false};
	auto const radius{Parts.empty() ? 300.0 : std::max({std::abs(Parts.back().radius1), std::abs(Parts.back().radius2), 0.0})};
	if (ImGui::SmallButton(STR_C("+ Straight")))
	{
		Parts.emplace_back(5.0, 0.0, 0.0);
		changed = true;
	}
	item_tooltip("Adds a straight of 5 m at the end of the diverging track");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("+ Arc")))
	{
		auto const r{radius > 0.0 ? radius : 300.0};
		Parts.emplace_back(20.0, r, r);
		changed = true;
	}
	item_tooltip("Adds an arc of 20 m at the end of the diverging track, of the radius the last part ends with");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("+ Transition curve")))
	{
		Parts.emplace_back(10.0, 0.0, radius > 0.0 ? radius : 300.0);
		changed = true;
	}
	item_tooltip("Adds a transition curve of 10 m at the end of the diverging track, from a straight to the radius the last part ends with");
	return changed;
}

bool edit_part(switch_design::part &part, int const i, bool const Editable, int &Pointing, int const Pointed, int &up, int &erase)
{
	bool changed{false};
	std::array kinds{STR_C("Straight"), STR_C("Arc"), STR_C("Transition")};
	ImGui::PushID(i);
	ImGui::AlignTextToFramePadding();
	ImGui::Text("%d.", i + 1);
	mark(Pointing, Pointed + i);
	ImGui::SameLine();
	auto kind{static_cast<int>(kind_of(part))};
	ImGui::SetNextItemWidth(130.0f);
	if (ImGui::Combo("##kind", &kind, kinds.data(), 3))
	{
		set_kind(part, static_cast<part_kind>(kind));
		changed = true;
	}
	item_tooltip("What this part of the diverging track is: a straight, an arc or a transition curve");
	mark(Pointing, Pointed + i);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(90.0f);
	changed |= ImGui::InputDouble(STR_C("m##length"), &part.length, 0.0, 0.0, "%.3f");
	mark(Pointing, Pointed + i);
	item_tooltip("Length of the part, measured along it");
	switch (static_cast<part_kind>(kind))
	{
	case part_kind::arc:
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		if (ImGui::InputDouble(STR_C("R##radius"), &part.radius1, 0.0, 0.0, "%.1f"))
		{
			part.radius2 = part.radius1;
			changed = true;
		}
		mark(Pointing, Pointed + i);
		item_tooltip("Radius of the arc in m; negative turns back towards the main track");
		if (part.radius1 != 0.0)
		{
			ImGui::SameLine();
			ImGui::TextDisabled("%.3f°", glm::degrees(part.length / part.radius1));
		}
		break;
	case part_kind::transition:
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		changed |= ImGui::InputDouble(STR_C("R from##radius1"), &part.radius1, 0.0, 0.0, "%.1f");
		item_tooltip("Radius at the start of the transition curve in m, 0: from a straight");
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		changed |= ImGui::InputDouble(STR_C("to##radius2"), &part.radius2, 0.0, 0.0, "%.1f");
		item_tooltip("Radius at the end of the transition curve in m, 0: into a straight; the curvature changes evenly along it");
		break;
	default:
		break;
	}
	if (Editable)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton("^") && i > 0)
			up = i;
		item_tooltip("Move the part up");
		ImGui::SameLine();
		if (ImGui::SmallButton("x"))
			erase = i;
		item_tooltip("Remove the part");
	}
	ImGui::PopID();
	return changed;
}

// the parts of the diverging track as a table; true when something changed
bool edit_parts(std::vector<switch_design::part> &Parts, char const *Id, bool const Editable, int &Pointing, int const Pointed)
{
	bool changed{false};
	ImGui::PushID(Id);
	if (false == Editable)
		ImGui::BeginDisabled();
	int erase{-1};
	int up{-1};
	for (int i = 0; i < static_cast<int>(Parts.size()); ++i)
	{
		changed = edit_part(Parts[i], i, Editable, Pointing, Pointed, up, erase) || changed;
	}
	if (up > 0)
	{
		std::swap(Parts[up], Parts[up - 1]);
		changed = true;
	}
	if (erase >= 0)
	{
		Parts.erase(Parts.begin() + erase);
		changed = true;
	}
	if (Editable)
		changed = add_parts(Parts) || changed;
	if (false == Editable)
		ImGui::EndDisabled();
	ImGui::PopID();
	return changed;
}

// where the drawing of the switch lies in its box and how it's scaled, which value of it is pointed at
struct schematic_canvas
{
	static float constexpr kRow{17.0f};
	static float constexpr kMargin{14.0f};
	static ImU32 constexpr kActive{IM_COL32(255, 225, 60, 255)};
	static ImU32 constexpr kPlain{IM_COL32(200, 205, 215, 235)};

	ImDrawList *drawlist{nullptr};
	ImVec2 origin;
	float width{0.0f};
	int pointed{0};
	float scale{1.0f};
	float base{0.0f};
	float stretch{1.0f};

	ImVec2 screen(glm::dvec3 const &Point) const { return ImVec2{origin.x + kMargin + static_cast<float>(Point.z) * scale, base - static_cast<float>(Point.x) * scale * stretch}; }
	ImU32 shade(int const Value) const { return pointed == Value ? kActive : kPlain; }
	void label(ImVec2 const &At, std::string const &Text, ImU32 const Colour) const
	{
		auto const size{ImGui::CalcTextSize(Text.c_str())};
		ImVec2 const corner{std::clamp(At.x - size.x * 0.5f, origin.x + 2.0f, std::max(origin.x + 2.0f, origin.x + width - size.x - 12.0f)), At.y - size.y * 0.5f};
		drawlist->AddRectFilled({corner.x - 2.0f, corner.y}, {corner.x + size.x + 2.0f, corner.y + size.y}, IM_COL32(18, 22, 28, 235), 2.0f);
		drawlist->AddText(corner, Colour, Text.c_str());
	}
	void dimension(double const First, double const Second, int const Row, std::string const &Text, int const Value) const
	{
		auto const y{base + 16.0f + Row * kRow};
		auto const left{screen({0.0, 0.0, First}).x};
		auto const right{screen({0.0, 0.0, Second}).x};
		auto const colour{shade(Value)};
		drawlist->AddLine({left, y}, {right, y}, colour, pointed == Value ? 2.0f : 1.0f);
		for (auto const x : {left, right})
		{
			drawlist->AddLine({x, y - 3.0f}, {x, y + 3.0f}, colour, 1.0f);
			drawlist->AddLine({x, base + 2.0f}, {x, y}, pointed == Value ? kActive : IM_COL32(200, 205, 215, 45), 1.0f);
		}
		label({(left + right) * 0.5f, y}, Text, colour);
	}
};

// the diverging track sampled along its length, for the parts of it
struct schematic_sample
{
	ImVec2 at;
	double along;
};

// one piece of a track drawn; the samples of it added where they're wanted, the diverging track
void draw_piece(schematic_canvas const &Canvas, segment_data const &Piece, ImU32 const Colour, std::vector<schematic_sample> *Samples, double &Along)
{
	geometry::bezier const curve{Piece};
	auto last{curve.point(0.0)};
	auto previous{Canvas.screen(last)};
	if (Samples != nullptr && Samples->empty())
		Samples->push_back({previous, 0.0});
	for (int j = 1; j <= 24; ++j)
	{
		auto const point{curve.point(j / 24.0)};
		auto const next{Canvas.screen(point)};
		Canvas.drawlist->AddLine(previous, next, Colour, 2.0f);
		Along += glm::distance(point, last);
		if (Samples != nullptr)
			Samples->push_back({next, Along});
		last = point;
		previous = next;
	}
}

// the tracks of the switch drawn, the samples of the diverging one given back
std::vector<schematic_sample> draw_tracks(schematic_canvas const &Canvas, switch_design::shape const &Shape)
{
	std::array const colours{IM_COL32(200, 200, 200, 255), IM_COL32(90, 200, 255, 255), IM_COL32(200, 200, 200, 255), IM_COL32(255, 170, 60, 255)};
	std::vector<schematic_sample> diverging;
	for (std::size_t i = 0; i < Shape.paths.size(); ++i)
	{
		auto const &path{Shape.paths[i]};
		std::vector<segment_data> pieces{path.pieces};
		if (pieces.empty())
			pieces.push_back(path);
		auto along{0.0};
		for (auto const &piece : pieces)
			draw_piece(Canvas, piece, colours[i % 4], i == 1 ? &diverging : nullptr, along);
	}
	return diverging;
}

// the part of the diverging track from From as long as Length, drawn over as pointed at
void draw_part_pointed(schematic_canvas const &Canvas, std::vector<schematic_sample> const &Diverging, double const From, double const Length)
{
	for (std::size_t k = 1; k < Diverging.size(); ++k)
		if (Diverging[k].along >= From && Diverging[k - 1].along <= From + Length)
			Canvas.drawlist->AddLine(Diverging[k - 1].at, Diverging[k].at, schematic_canvas::kActive, 4.0f);
}

// where the first arc of the diverging track lies, its radius and its part; at below zero where there's none
struct schematic_arc
{
	double at{-1.0};
	double radius{0.0};
	int part{-1};
};

// the part of the diverging track pointed at drawn over, and where the first arc lies
schematic_arc draw_parts(schematic_canvas const &Canvas, switch_design::design const &Entry, std::vector<schematic_sample> const &Diverging)
{
	schematic_arc arc;
	auto from{Entry.lead};
	for (int i = 0; i < static_cast<int>(Entry.parts.size()); ++i)
	{
		auto const &part{Entry.parts[i]};
		if (arc.part < 0 && part.radius1 != 0.0 && part.radius1 == part.radius2)
		{
			arc.at = from + part.length * 0.5;
			arc.radius = part.radius1;
			arc.part = i;
		}
		if (Canvas.pointed == value::part + i)
			draw_part_pointed(Canvas, Diverging, from, part.length);
		from += part.length;
	}
	return arc;
}

// the radius of the first arc written by it
void draw_arc_label(schematic_canvas const &Canvas, std::vector<schematic_sample> const &Diverging, schematic_arc const &Arc, ImVec2 const &End)
{
	auto const near_arc{std::ranges::lower_bound(Diverging, Arc.at, std::less{}, &schematic_sample::along)};
	auto const at{near_arc != Diverging.end() ? near_arc->at : End};
	auto const active{Canvas.pointed == value::radius || Canvas.pointed == value::part + Arc.part};
	ImVec2 const text{at.x - 30.0f, at.y - 30.0f};
	Canvas.drawlist->AddLine(at, text, active ? schematic_canvas::kActive : IM_COL32(200, 205, 215, 140), 1.0f);
	Canvas.label(text, format("R %.0f", std::abs(Arc.radius)), active ? schematic_canvas::kActive : schematic_canvas::kPlain);
}

// the dimensions along the main track under the drawing, a row each
void draw_dimensions(schematic_canvas const &Canvas, switch_design::design const &Entry, switch_design::shape const &Shape)
{
	auto const kActive{schematic_canvas::kActive};
	auto row{0};
	if (Shape.a > 0.0)
		Canvas.dimension(0.0, Shape.a, row, format("a %.3f", Shape.a), value::a);
	if (Shape.b > 0.0)
		Canvas.dimension(Shape.a, Shape.a + Shape.b, row, format("b %.3f", Shape.b), value::b);
	++row;
	if (Entry.lead > 0.0)
		Canvas.dimension(0.0, Entry.lead, row++, format(STR_C("pre-blade %.3f"), Entry.lead), value::lead);
	if (Shape.tip > 0.0)
	{
		auto const at{Canvas.screen({0.0, 0.0, Shape.tip})};
		Canvas.drawlist->AddTriangleFilled({at.x, at.y}, {at.x - 4.0f, at.y + 8.0f}, {at.x + 4.0f, at.y + 8.0f}, IM_COL32(120, 255, 120, 220));
		Canvas.dimension(0.0, Shape.tip, row++, format(STR_C("blade tip %.3f"), Shape.tip), value::tip);
		if (Entry.entry > 0.0 || Canvas.pointed == value::entry)
			Canvas.label({at.x, at.y - 22.0f}, format(STR_C("blade angle %.3f deg"), Entry.entry), Canvas.shade(value::entry));
		if (Canvas.pointed == value::blade_throw)
		{
			Canvas.drawlist->AddLine({at.x, at.y - 18.0f}, {at.x, at.y}, kActive, 2.0f);
			Canvas.label({at.x, at.y - 22.0f}, format(STR_C("blade throw %.3f"), Entry.bladethrow > 0.0 ? Entry.bladethrow : 0.160), kActive);
		}
	}
	if (Entry.heel > 0.0)
		Canvas.dimension(0.0, Entry.heel, row++, format(STR_C("blade heel %.3f"), Entry.heel), value::heel);
	if (Shape.stagger > 0.0)
	{
		auto const second{Shape.paths.size() > 2 ? Shape.paths[2].points[segment_data::point::start] : glm::dvec3{0.0, 0.0, Shape.stagger}};
		Canvas.drawlist->AddCircleFilled(Canvas.screen(second), 4.0f, IM_COL32(255, 170, 60, 255));
		Canvas.dimension(0.0, second.z, row++, format(STR_C("second switch %.3f"), Shape.stagger), value::stagger);
	}
	Canvas.dimension(0.0, Shape.length, row++, format(STR_C("main track %.3f"), Shape.length), value::main_track);
}

// the switch in its own space with its dimensions, the one of the value pointed at in yellow: the main track along the width of the box
void draw_schematic(switch_design::design const &Entry, switch_design::shape const &Shape, int const Pointed, bool const Stretched)
{
	if (Shape.paths.empty() || Shape.length <= 0.0)
		return;
	auto const kRow{schematic_canvas::kRow};
	auto const rows{2 + (Entry.lead > 0.0 ? 1 : 0) + (Shape.tip > 0.0 ? 1 : 0) + (Entry.heel > 0.0 ? 1 : 0) + (Shape.stagger > 0.0 ? 1 : 0)};
	auto const height{130.0f + rows * kRow};
	auto const width{ImGui::GetContentRegionAvail().x};
	ImGui::BeginChild("##switchshape", ImVec2(0.0f, height), true, ImGuiWindowFlags_NoScrollbar);
	schematic_canvas canvas{ImGui::GetWindowDrawList(), ImGui::GetCursorScreenPos(), width, Pointed};
	auto *drawlist{canvas.drawlist};
	auto const &origin{canvas.origin};
	double reach{0.0};
	double across{0.0};
	for (auto const &path : Shape.paths)
	{
		reach = std::max(reach, path.points[segment_data::point::end].z);
		across = std::max(across, std::abs(path.points[segment_data::point::end].x));
	}
	canvas.scale = (width - schematic_canvas::kMargin * 2.0f - 50.0f) / static_cast<float>(std::max(1.0, reach));
	canvas.base = origin.y + height - static_cast<float>(rows) * kRow - 22.0f;
	auto const base{canvas.base};
	canvas.stretch = Stretched ? std::clamp((base - origin.y - 28.0f) / std::max(0.01f, static_cast<float>(across) * canvas.scale), 1.0f, 12.0f) : 1.0f;
	auto const diverging{draw_tracks(canvas, Shape)};
	if (diverging.empty())
	{
		ImGui::EndChild();
		return;
	}
	auto const arc{draw_parts(canvas, Entry, diverging)};
	auto const start{canvas.screen({0.0, 0.0, 0.0})};
	auto const end{diverging.back().at};
	drawlist->AddCircleFilled(start, 4.0f, IM_COL32(255, 255, 255, 255));
	// the tangents meeting at the centre of the switch
	if (Shape.a > 0.0)
	{
		auto const centre{canvas.screen({0.0, 0.0, Shape.a})};
		drawlist->AddLine(centre, end, IM_COL32(255, 255, 255, 110), 1.0f);
		drawlist->AddCircle(centre, 4.0f, IM_COL32(255, 255, 255, 220), 0, 1.5f);
	}
	if (arc.at >= 0.0)
		draw_arc_label(canvas, diverging, arc, end);
	if (Shape.ratio > 0.0)
		canvas.label({end.x + 8.0f, end.y - 14.0f}, format("1:%.2f", Shape.ratio), canvas.shade(value::ratio));
	// how far the end of the diverging track lies from the main one
	{
		ImVec2 const foot{end.x, base};
		drawlist->AddLine(end, foot, IM_COL32(200, 205, 215, 90), 1.0f);
		canvas.label({end.x + 26.0f, (end.y + base) * 0.5f}, format("%.2f m", Shape.offset), IM_COL32(200, 205, 215, 170));
	}
	draw_dimensions(canvas, Entry, Shape);
	if (canvas.stretch > 1.01f)
		drawlist->AddText({origin.x + 4.0f, origin.y + 2.0f}, IM_COL32(255, 255, 255, 120), format(STR_C("across x%.1f"), canvas.stretch).c_str());
	ImGui::EndChild();
}

// the name, with a number after it if a template of the catalogue or an own one has it already: the switch tool finds the template by
// its name
std::string freeName(std::vector<switch_design::design> const &Own, std::string const &Name)
{
	auto const catalogue{switch_design::catalogue()};
	auto const taken = [&Own, &catalogue](std::string const &Wanted) {
		auto const named = [&Wanted](switch_design::design const &Entry) { return Entry.name == Wanted; };
		return std::ranges::any_of(catalogue, named) || std::ranges::any_of(Own, named);
	};
	auto result{Name};
	auto number{2};
	while (taken(result))
	{
		result = std::format("{} {}", Name, number);
		++number;
	}
	return result;
}

// the name of a new template, the first number not taken
std::string newName(std::vector<switch_design::design> const &Own)
{
	auto number{Own.size() + 1};
	auto result{format("%s %zu", STR_C("Switch"), number)};
	while (freeName(Own, result) != result)
	{
		++number;
		result = format("%s %zu", STR_C("Switch"), number);
	}
	return result;
}

// the name typed for the template at the place, one which no other has
std::string typedName(std::vector<switch_design::design> Own, std::size_t const Index)
{
	auto name{Own[Index].name};
	Own.erase(Own.begin() + static_cast<std::ptrdiff_t>(Index));
	// as the file gives it back: it keeps a space as '_', and a template with no name isn't read
	std::ranges::replace(name, '_', ' ');
	return name.empty() ? newName(Own) : freeName(Own, name);
}
} // namespace

void editor_mode::switch_designs_load()
{
	auto &designer{m_switch_designer};
	if (designer.loaded)
		return;
	designer.loaded = true;
	designer.catalogue = switch_design::catalogue();
	// the ones saved under one name get names of their own, kept by the next save
	for (auto &entry : switch_design::own())
	{
		if (auto const name{freeName(designer.own, entry.name)}; name != entry.name)
		{
			entry.name = name;
			designer.dirty = true;
		}
		designer.own.push_back(entry);
	}
}

void editor_mode::switch_templates_refresh(std::string const &Arm)
{
	auto &tool{m_switch};
	std::vector<editor_track::switch_template> scenery;
	for (auto const &entry : tool.templates)
		if (entry.source != nullptr)
			scenery.push_back(entry);
	auto const armed{[&Arm, &tool]() {
		if (false == Arm.empty())
			return Arm;
		return tool.armed >= 0 && tool.armed < static_cast<int>(tool.templates.size()) ? tool.templates[tool.armed].label : std::string{};
	}()};
	tool.templates = editor_track::standard_switch_templates();
	tool.templates.insert(tool.templates.end(), scenery.begin(), scenery.end());
	tool.collected = true;
	for (int i = 0; i < static_cast<int>(tool.templates.size()); ++i)
		if (false == armed.empty() && tool.templates[i].label.rfind(armed, 0) == 0)
		{
			tool.last = i;
			if (tool.armed >= 0)
				tool.armed = i;
			break;
		}
}

void editor_mode::switch_designer_click(glm::dvec3 const &Point)
{
	m_switch_designer.clicks.push_back(Point);
	switch_designer_measure();
}

// what the points clicked so far make: the shape and the radius keeping closest to the points along the diverging track; too few of them:
// the shape chosen at the radius given
void editor_mode::switch_designer_measure()
{
	auto &designer{m_switch_designer};
	designer.measured_ready = false;
	designer.measured_text.clear();
	if (designer.clicks.size() < 4)
		return;
	std::vector<glm::dvec2> plan;
	for (auto const &click : designer.clicks)
		plan.push_back(geometry::plan_of(click));
	switch_design::measured found;
	std::string problem;
	if (false == switch_design::measure_clicks(plan, found, problem))
	{
		designer.measured_text = STR(problem);
		return;
	}
	switch_design::design entry;
	entry.own = true;
	entry.rail = "S42";
	if (plan.size() >= 7)
	{
		switch_design::clicks_fit fitted;
		std::array const shapes{STR_C("straights"), STR_C("transition curve"), STR_C("two arcs"), STR_C("arc, straight, arc")};
		if (switch_design::fit_clicks(entry, plan, static_cast<switch_design::tangent_fit>(designer.fit_kind), designer.quick_first, fitted, problem))
		{
			designer.quick_radius = std::round(fitted.radius);
			found.radius = 0.0;
			designer.fit_kind = static_cast<int>(fitted.kind);
			designer.measured_text = format(STR_C("Along the points clicked: %s, R %.0f m, off them %.2f m at most"), shapes[static_cast<int>(fitted.kind)], fitted.radius, fitted.worst);
		}
	}
	if (entry.parts.empty() && false == switch_design::fit_tangents(entry, found.radius > 0.0 ? found.radius : designer.quick_radius, found.ratio, found.a, found.b, static_cast<switch_design::tangent_fit>(designer.fit_kind), problem, designer.quick_first))
	{
		designer.measured_text = format(STR_C("Measured a %.2f m, b %.2f m, 1:%.2f: %s"), found.a, found.b, found.ratio, STR(problem).c_str());
		return;
	}
	entry.a = found.a;
	entry.b = found.main - found.a;
	entry.main = found.main;
	if (std::abs(found.past) > 0.5)
		designer.measured_text += (designer.measured_text.empty() ? "" : "\n") + format(STR_C("The end of the diverging track lies %+.2f m along the main track from its end: check points 2 and 3"), found.past);
	designer.quick_a = found.a;
	designer.quick_b = found.b;
	designer.quick_ratio = found.ratio;
	if (found.radius > 0.0)
		designer.quick_radius = found.radius;
	designer.measured = entry;
	designer.measured_ready = true;
}

void editor_mode::switch_designer_finish()
{
	auto &designer{m_switch_designer};
	switch_designs_load();
	switch_designer_measure();
	if (false == designer.measured_ready)
	{
		designer.status = designer.measured_text;
		return;
	}
	auto entry{designer.measured};
	entry.name = newName(designer.own);
	designer.own.push_back(entry);
	designer.from_catalogue = false;
	designer.selected = static_cast<int>(designer.own.size()) - 1;
	designer.dirty = true;
	designer.picking = false;
	first_step_done(first_step::template_clicked);
	designer.status = format(STR_C("Measured a %.2f m, b %.2f m, 1:%.2f"), designer.quick_a, designer.quick_b, designer.quick_ratio);
	if (false == designer.measured_text.empty())
		designer.status += "\n" + designer.measured_text;
}

namespace
{

// the template laid where it was clicked: the main track along the first two points, the diverging one to the side of the third
void draw_laid_template(screen_projection const &Projection, ImDrawList *Drawlist, std::vector<glm::dvec3> const &Clicks, switch_design::shape const &Shape)
{
	auto const way{geometry::plan_of(Clicks[1] - Clicks[0])};
	if (Shape.paths.empty() || false == (glm::dot(way, way) > 1e-6))
		return;
	auto const main{glm::normalize(way)};
	auto const beside{geometry::plan_of(Clicks[2] - Clicks[0])};
	auto const side{main.x * beside.y - main.y * beside.x < 0.0 ? -1.0 : 1.0};
	glm::dvec2 const across{-main.y * side, main.x * side};
	auto const placed = [&](glm::dvec3 const &Point) {
		auto const at{geometry::plan_of(Clicks[0]) + main * Point.z + across * Point.x};
		return glm::dvec3{at.x, Clicks[0].y + 0.2, at.y};
	};
	std::array const colours{IM_COL32(255, 255, 255, 240), IM_COL32(255, 90, 200, 255), IM_COL32(255, 255, 255, 240), IM_COL32(255, 170, 60, 255)};
	for (std::size_t i = 0; i < Shape.paths.size(); ++i)
	{
		std::vector<segment_data> pieces{Shape.paths[i].pieces};
		if (pieces.empty())
			pieces.push_back(Shape.paths[i]);
		for (auto const &piece : pieces)
		{
			geometry::bezier const curve{piece};
			auto previous{placed(curve.point(0.0))};
			for (int j = 1; j <= 16; ++j)
			{
				auto const next{placed(curve.point(j / 16.0))};
				Projection.line(Drawlist, previous, next, colours[i % 4], 2.0f);
				previous = next;
			}
		}
	}
	auto const mark_at = [&](double const Along, std::string const &Text) {
		ImVec2 at;
		if (Projection.project(placed({0.0, 0.0, Along}), at))
		{
			Drawlist->AddCircle(at, 5.0f, IM_COL32(255, 255, 255, 240), 0, 1.5f);
			if (false == Text.empty())
				Drawlist->AddText({at.x + 7.0f, at.y + 4.0f}, IM_COL32(255, 255, 255, 240), Text.c_str());
		}
	};
	if (Shape.a > 0.0)
		mark_at(Shape.a, format("a %.2f", Shape.a));
	mark_at(Shape.length, format(STR_C("length %.2f m"), Shape.length));
}

// the points clicked, numbered: the first four for the tracks, the rest for the template
void draw_click_marks(screen_projection const &Projection, ImDrawList *Drawlist, std::vector<glm::dvec3> const &Clicks)
{
	for (std::size_t i = 0; i < Clicks.size(); ++i)
	{
		ImVec2 at;
		if (false == Projection.project(Clicks[i], at))
			continue;
		Drawlist->AddCircleFilled(at, 4.0f, i < 4 ? IM_COL32(255, 225, 60, 255) : IM_COL32(120, 255, 120, 255));
		Drawlist->AddText({at.x + 6.0f, at.y - 16.0f}, IM_COL32(255, 255, 255, 255), std::to_string(i + 1).c_str());
	}
}

} // namespace

void editor_mode::draw_switch_designer_clicks() const
{
	auto const &designer{m_switch_designer};
	if (designer.open && designer.picking)
		draw_cursor_ring(designer.clicks.empty() ? cursor_ground() : cursor_level(designer.clicks.front().y));
	if (false == designer.open || designer.clicks.empty())
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const &clicks{designer.clicks};
	if (clicks.size() >= 2)
		projection.line(drawlist, clicks[0], clicks[1], IM_COL32(230, 230, 230, 230), 2.0f);
	if (clicks.size() >= 4)
		projection.line(drawlist, clicks[2], clicks[3], IM_COL32(90, 200, 255, 230), 2.0f);
	// the template laid where it was clicked: the one measured so far while clicking, then the one chosen on the list
	if (clicks.size() >= 3 && designer.on_view)
	{
		switch_design::design const *shown{nullptr};
		std::string problem;
		auto ready{false};
		if (designer.picking)
		{
			shown = &designer.measured;
			ready = designer.measured_ready;
		}
		else
		{
			auto const &list{designer.from_catalogue ? designer.catalogue : designer.own};
			if (designer.selected >= 0 && designer.selected < static_cast<int>(list.size()))
			{
				shown = &list[designer.selected];
				ready = true;
			}
		}
		auto const shape{ready ? switch_design::build(*shown, problem) : switch_design::shape{}};
		draw_laid_template(projection, drawlist, clicks, shape);
	}
	draw_click_marks(projection, drawlist, clicks);
}

namespace
{

// a field of the template with its name; true when its value changed
bool designInput(char const *Label, char const *Id, double &Value, char const *Format)
{
	field_row(Label);
	return ImGui::InputDouble(Id, &Value, 0.0, 0.0, Format);
}

// the name and the type of the template; true when one of them changed. Named: the typing of the name is over
bool editNameAndType(switch_design::design &Entry, bool &Named)
{
	if (false == begin_fields("##designfields", 0.5f))
		return false;
	bool changed{false};
	std::array<char, 96> name;
	*std::format_to_n(name.data(), sizeof(name) - 1, "{}", Entry.name).out = '\0';
	field_row("Name##designname");
	if (ImGui::InputText("##designname", name.data(), sizeof(name)))
	{
		Entry.name = name.data();
		changed = true;
	}
	Named = ImGui::IsItemDeactivatedAfterEdit();
	item_tooltip("The name of the template, as the switch tool lists it");
	std::array types{STR_C("Rz ordinary"), STR_C("Rpd double, to both sides"), STR_C("Rpj double, to one side"), STR_C("Rps double, symmetric")};
	std::array codes{"Rz", "Rpd", "Rpj", "Rps"};
	int type{0};
	if (auto const code{std::ranges::find(codes, std::string_view{Entry.type})}; code != codes.end())
		type = static_cast<int>(code - codes.begin());
	field_row("Type##designtype");
	if (ImGui::Combo("##designtype", &type, types.data(), 4))
	{
		Entry.type = codes[type];
		if (type > 0 && Entry.stagger <= 0.0)
			Entry.stagger = 5.0;
		Entry.branched = Entry.branched && Entry.type == "Rpj";
		changed = true;
	}
	item_tooltip("A double switch is laid as two switches: the first one with its diverging track and the main track up to the second one, which starts there with the other diverging track");
	ImGui::EndTable();
	return changed;
}

// the blades of the second switch of a double one, the ones of the first until they are given; true when one of the values changed
bool editSecondBlades(switch_design::design &Entry)
{
	if (false == begin_fields("##design2fields", 0.5f))
		return false;
	bool changed{false};
	if (auto lead2{Entry.lead2 >= 0.0 ? Entry.lead2 : Entry.lead}; designInput("Pre-blade stretch, m##designlead2", "##designlead2", lead2, "%.3f"))
	{
		Entry.lead2 = std::max(0.0, lead2);
		changed = true;
	}
	item_tooltip("Of the second switch: from its start to the tip of its blade, in m");
	if (auto entry2{Entry.entry2 >= 0.0 ? Entry.entry2 : Entry.entry}; designInput("Blade angle, deg##designentry2", "##designentry2", entry2, "%.4f"))
	{
		Entry.entry2 = std::max(0.0, entry2);
		changed = true;
	}
	item_tooltip("Of the second switch: the angle at which its blade meets the stock rail, in degrees; 0: tangential");
	if (auto tip2{Entry.tip2 >= 0.0 ? Entry.tip2 : Entry.tip}; designInput("Tip of a tangent blade, m##designtip2", "##designtip2", tip2, "%.3f"))
	{
		Entry.tip2 = std::max(0.0, tip2);
		changed = true;
	}
	item_tooltip("Of the second switch, with the blade angle 0: the tip of its blade from its start, in m");
	ImGui::EndTable();
	return changed;
}

// the second switch of a double one: where it starts and its diverging track; true when something changed
bool editSecondSwitch(switch_design::design &Entry, bool const Editable, int &Pointing)
{
	bool changed{false};
	ImGui::Separator();
	if (begin_fields("##staggerfields", 0.5f))
	{
		changed |= designInput("Second switch starts at, m##stagger", "##stagger", Entry.stagger, "%.3f");
		mark(Pointing, value::stagger);
		item_tooltip("Distance from the start of the first switch to the start of the second one, along the main track");
		ImGui::EndTable();
	}
	if (Entry.type == "Rpj")
	{
		if (ImGui::Checkbox(STR_C("The second switch is on the diverging track"), &Entry.branched))
		{
			if (Entry.branched && Entry.parts2.empty())
				Entry.parts2 = Entry.parts;
			changed = true;
		}
		item_tooltip("As Id-4 has the one-sided double switches: the parts above are the outer one of the two diverging tracks, the ones below the inner one, both from the start of the switch and the same up to the second switch");
	}
	if (Entry.branched)
	{
		int unused{-1};
		return edit_parts(Entry.parts2, "##parts2", Editable, unused, value::part) || changed;
	}
	bool own{false == Entry.parts2.empty() && Entry.type != "Rps"};
	if (Entry.type == "Rps")
		ImGui::TextDisabled("%s", STR_C("The second switch is the mirror image of the first one"));
	else if (ImGui::Checkbox(STR_C("The second switch has a diverging track of its own"), &own))
	{
		Entry.parts2 = own ? Entry.parts : std::vector<switch_design::part>{};
		changed = true;
	}
	if (Entry.type != "Rps")
		item_tooltip("Otherwise the second switch diverges the same way as the first, to the other side for Rpd, to the same side for Rpj");
	if (own)
	{
		changed |= editSecondBlades(Entry);
		int unused{-1};
		changed |= edit_parts(Entry.parts2, "##parts2", Editable, unused, value::part);
	}
	else if (Entry.lead2 >= 0.0 || Entry.entry2 >= 0.0 || Entry.tip2 >= 0.0)
	{
		Entry.tip2 = -1.0;
		Entry.entry2 = Entry.tip2;
		Entry.lead2 = Entry.entry2;
		changed = true;
	}
	return changed;
}

// the rail and the blades of the template; true when one of the values changed
bool editBlades(switch_design::design &Entry, int &Pointing)
{
	if (false == begin_fields("##designmorefields", 0.5f))
		return false;
	bool changed{false};
	std::array<char, 32> rail;
	*std::format_to_n(rail.data(), sizeof(rail) - 1, "{}", Entry.rail == "-" ? "" : Entry.rail.c_str()).out = '\0';
	field_row("Rail##designrail");
	if (ImGui::InputText("##designrail", rail.data(), sizeof(rail)))
	{
		Entry.rail = rail[0] != '\0' ? std::string{rail.data()} : std::string{"-"};
		changed = true;
	}
	item_tooltip("Rail of the switch kept in its record: 60E1, 49E1...");
	changed |= designInput("Pre-blade stretch, m##designlead", "##designlead", Entry.lead, "%.3f");
	mark(Pointing, value::lead);
	item_tooltip("From the start of the switch (the joint before the blades) to the tip of the blade; the diverging track runs along the main one there");
	changed |= designInput("Blade angle, deg##designentry", "##designentry", Entry.entry, "%.4f");
	mark(Pointing, value::entry);
	item_tooltip("The angle at which the blade meets the stock rail at its tip: the diverging track starts there at this angle instead of tangentially. Curved blades a fraction of a degree, straight blades 1 to 2 degrees; 0: tangential");
	changed |= designInput("Tip of a tangent blade, m##designtip", "##designtip", Entry.tip, "%.3f");
	mark(Pointing, value::tip);
	item_tooltip("With the blade angle 0: the tip of the blade from the start of the switch as its scheme gives it, the diverging track is broken there into pieces; 0: where the blade gets 3 mm thick, or 5 mm thick less the 125 mm its nose is planed over, whichever lies further");
	changed |= designInput("Blade heel, m##designheel", "##designheel", Entry.heel, "%.3f");
	mark(Pointing, value::heel);
	item_tooltip("Where the moving blades end, from the start of the switch, as its scheme gives it; the switch keeps it in the scenery. 0: as long as the flangeway of 58 mm behind them needs");
	changed |= designInput("Blade throw, m##designthrow", "##designthrow", Entry.bladethrow, "%.3f");
	mark(Pointing, value::blade_throw);
	item_tooltip("How far the tips of the blades move over between the two paths; 0: the usual 0.160 m");
	ImGui::EndTable();
	return changed;
}

// the length of the main track and a and b of the catalogue; true when one of the values changed
bool editMainTrack(switch_design::design &Entry, int &Pointing)
{
	if (false == begin_fields("##designmainfields", 0.5f))
		return false;
	bool changed{false};
	changed |= designInput("Main track, m##designmain", "##designmain", Entry.main, "%.3f");
	mark(Pointing, value::main_track);
	item_tooltip("Length of the main track, 0: as far as the diverging tracks reach");
	changed |= designInput("a##designa", "##designa", Entry.a, "%.3f");
	mark(Pointing, value::a);
	item_tooltip("From the start to the point where the tangents of both tracks meet, in m, as the catalogue gives it; 0: from the geometry");
	changed |= designInput("b##designb", "##designb", Entry.b, "%.3f");
	mark(Pointing, value::b);
	item_tooltip("From the point where the tangents meet to the end, in m, as the catalogue gives it; 0: the main track less a");
	ImGui::EndTable();
	return changed;
}

// what comes out of the template, or why it can't be made
void showOutcome(switch_design::design const &Entry, switch_design::shape const &Shape, std::string const &Error)
{
	if (false == Error.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.35f, 1.0f)), "%s", STR(Error).c_str());
	else
	{
		ImGui::Text(STR_C("Angle 1:%.3f (%.4f deg), sharpest R %.1f m, a %.3f m, b %.3f m"), Shape.ratio, glm::degrees(std::atan(1.0 / Shape.ratio)), Shape.radius, Shape.a, Shape.b);
		if (ImGui::IsItemHovered())
		{
			auto const length{format(STR_C("Length %.3f m, the diverging track ends %.3f m beside the main one, in %zu pieces"), Shape.length, Shape.offset, std::max<std::size_t>(1, Shape.paths[1].pieces.size()))};
			auto const tip{Entry.entry > 0.0 ? format(STR_C("Tip of the blade %.3f m from the start, the diverging track leaves there at %.4f deg"), Shape.tip, Entry.entry)
			                                 : format(STR_C("Tip of the blade %.3f m from the start, the diverging track leaves tangentially"), Shape.tip)};
			ImGui::SetTooltip("%s\n%s", length.c_str(), tip.c_str());
		}
	}
}

// the points to click off the view, the one to click now lit
void listClickSteps(std::size_t const Clicks)
{
	std::array const steps{STR_C("1. The start of the switch"), STR_C("2. The end of the switch on the main track"), STR_C("3. The end of the switch on the diverging track"), STR_C("4. A point further on the diverging track, for its way"), STR_C("5. Points along the diverging track, 3 at least, as laying a curve from clicks (optional)")};
	auto const at{std::min<std::size_t>(Clicks, 4)};
	for (std::size_t i = 0; i < 5; ++i)
		if (i == at)
			ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.88f, 0.25f, 1.0f)), "%s", steps[i]);
		else
			ImGui::TextDisabled("%s", steps[i]);
	if (at == 4)
		ImGui::TextDisabled(STR_C("On the arc: %zu"), Clicks - 4);
}

} // namespace

void editor_mode::render_switch_designer()
{
	auto &designer{m_switch_designer};
	draw_switch_designer_clicks();
	if (false == designer.open)
		return;
	first_step_done(first_step::template_open);
	switch_designs_load();
	ImGui::SetNextWindowSize(ImVec2(820.0f, 560.0f), ImGuiCond_FirstUseEver);
	if (false == ImGui::Begin((std::string(STR_C("Switch templates")) + "###switchdesigner").c_str(), &designer.open, ImGuiWindowFlags_NoCollapse))
	{
		ImGui::End();
		return;
	}
	ImGui::BeginChild("##designlist", ImVec2(230.0f, 0.0f), true);
	renderTemplateList();
	ImGui::EndChild();
	ImGui::SameLine();
	ImGui::BeginChild("##designedit", ImVec2(0.0f, 0.0f), false);
	renderTemplateEditor();
	ImGui::EndChild();
	ImGui::End();
}

void editor_mode::renderTemplateList()
{
	auto &designer{m_switch_designer};
	ImGui::TextDisabled("%s", STR_C("Catalogue (read only)"));
	item_tooltip("The catalogue switches start tangentially at the joint before the blades: without the pre-blade stretch and the angle of the blade, which a copy can be given");
	for (int i = 0; i < static_cast<int>(designer.catalogue.size()); ++i)
	{
		if (ImGui::Selectable(std::format("{}##catalogue{}", switch_name_translated(designer.catalogue[i].name), i).c_str(), designer.from_catalogue && designer.selected == i))
		{
			designer.from_catalogue = true;
			designer.selected = i;
		}
		item_tooltip("Shows this template of the catalogue on the right; copied to own templates, it can be changed");
	}
	ImGui::Separator();
	ImGui::TextDisabled("%s", STR_C("Own templates"));
	for (int i = 0; i < static_cast<int>(designer.own.size()); ++i)
	{
		if (ImGui::Selectable(std::format("{}##own{}", designer.own[i].name, i).c_str(), false == designer.from_catalogue && designer.selected == i))
		{
			designer.from_catalogue = false;
			designer.selected = i;
		}
		item_tooltip("Opens this own template on the right to be changed");
	}
	if (designer.own.empty())
		ImGui::TextDisabled("%s", STR_C("(none yet)"));
	if (ImGui::Button(STR_C("New")))
	{
		switch_design::design entry;
		entry.own = true;
		entry.name = newName(designer.own);
		auto const angle{std::atan(1.0 / 9.0)};
		entry.parts = {{190.0 * angle, 190.0, 190.0}, {6.0, 0.0, 0.0}};
		designer.own.push_back(entry);
		designer.from_catalogue = false;
		designer.selected = static_cast<int>(designer.own.size()) - 1;
		designer.dirty = true;
	}
	item_tooltip("A new own template, an Rz 1:9 R190 to start from");
	// the button on the right goes with an own template chosen: with one deleted none is, and the last one may be gone
	auto const chosen{designer.selected >= 0 && std::cmp_less(designer.selected, (designer.from_catalogue ? designer.catalogue : designer.own).size())};
	if (designer.dirty && (designer.from_catalogue || false == chosen))
	{
		if (ImGui::Button(STR_C("Save *")))
			listOwnTemplates();
		item_tooltip("Keeps the own templates in eu07_switch_templates.txt in the configuration directory of the simulator and puts them on the list of the switch tool");
	}
	// the right side tells of the saving under a template chosen, the last thing on it
	if (false == chosen && false == designer.status.empty())
		ImGui::TextWrapped("%s", designer.status.c_str());
	renderClickingButton();
}

void editor_mode::renderClickingButton()
{
	auto &designer{m_switch_designer};
	if (ImGui::Button(designer.picking ? STR_C("Stop clicking") : STR_C("Click off the view...")))
	{
		designer.picking = false == designer.picking;
		if (designer.picking)
			designer.clicks.clear();
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", format(STR_C("Measures a switch off the orthophoto: click its points in the view, in the top view (%s) they're best seen. The orthophoto is turned on in the layers"),
		                               editor_commands::key_text(editor_commands::command::top_view)).c_str());
	if (designer.clicks.size() >= 3)
	{
		ImGui::Checkbox(STR_C("Show on the view"), &designer.on_view);
		item_tooltip("The chosen template drawn in the view where the switch was clicked, as it changes: to be compared with the orthophoto under it");
	}
	if (designer.picking)
		renderTemplateClicking();
}

void editor_mode::renderTemplateClicking()
{
	auto &designer{m_switch_designer};
	listClickSteps(designer.clicks.size());
	ImGui::TextDisabled("%s", STR_C("Backspace: back, Esc: stop"));
	if (false == m_orthophoto.enabled())
	{
		if (ImGui::SmallButton(STR_C("Show the orthophoto")))
			choose_orthophoto(true);
		item_tooltip("The photo to click the switch off isn't turned on");
	}
	auto const back{ImGui::SmallButton(STR_C("Back"))};
	item_tooltip("Takes back the last point clicked; Backspace does the same");
	if (back && false == designer.clicks.empty())
	{
		designer.clicks.pop_back();
		switch_designer_measure();
	}
	if (false == designer.measured_text.empty())
		ImGui::TextWrapped("%s", designer.measured_text.c_str());
	ImGui::SameLine();
	if (designer.clicks.size() >= 4)
	{
		if (ImGui::SmallButton(STR_C("Make the template")))
			switch_designer_finish();
		item_tooltip("Makes a new own template of the switch measured from the points clicked");
	}
}

bool editor_mode::copyCatalogueTemplate(switch_design::design const &Entry)
{
	auto const copying{ImGui::Button(STR_C("Copy to own templates"))};
	item_tooltip("Makes a copy of this catalogue template among the own templates, where it can be changed");
	if (false == copying)
		return false;
	auto &designer{m_switch_designer};
	auto copy{Entry};
	copy.own = true;
	copy.note.clear();
	copy.name = freeName(designer.own, switch_name_translated(copy.name) + STR(" (copy)"));
	designer.own.push_back(copy);
	designer.from_catalogue = false;
	designer.selected = static_cast<int>(designer.own.size()) - 1;
	designer.dirty = true;
	return true;
}

bool editor_mode::renderQuickTemplate(switch_design::design &Entry, int &Pointing)
{
	if (false == begin_fields("##quickfields", 0.5f))
		return false;
	auto &designer{m_switch_designer};
	bool changed{false};
	designInput("R##quickradius", "##quickradius", designer.quick_radius, "%.0f");
	mark(Pointing, value::radius);
	item_tooltip("Radius of the diverging track in m, the sharpest of the curve; 10 at least");
	designInput("1:n##quickratio", "##quickratio", designer.quick_ratio, "%.2f");
	mark(Pointing, value::ratio);
	item_tooltip("The angle of the switch as 1:n, as 1:9 or 1:12: the diverging track leaves the main one by 1 m sideways for each n m along it");
	designInput("a, m##quicka", "##quicka", designer.quick_a, "%.3f");
	mark(Pointing, value::a);
	item_tooltip("From the start to the point where the tangents of both tracks meet; with a b differing the curve is made of two arcs; shorter than the tangent of the arc: the blade meets the stock rail at an angle. 0: the tangent of the arc");
	designInput("b, m##quickb", "##quickb", designer.quick_b, "%.3f");
	mark(Pointing, value::b);
	item_tooltip("From the point where the tangents meet to the end of the switch. 0: the tangent of the arc");
	std::array fits{STR_C("straights"), STR_C("transition curve"), STR_C("two arcs"), STR_C("arc, straight, arc")};
	field_row("Rest of the tangents##quickkind");
	ImGui::Combo("##quickkind", &designer.fit_kind, fits.data(), static_cast<int>(fits.size()));
	item_tooltip("What makes up where a or b is longer than the tangent of the arc");
	if (designer.fit_kind == static_cast<int>(switch_design::tangent_fit::arc_straight_arc))
	{
		designInput("R of the first arc##quickfirst", "##quickfirst", designer.quick_first, "%.0f");
		item_tooltip("The radius of the arc before the straight, when it isn't the one after it; 0: the R");
	}
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(1);
	if (ImGui::Button(STR_C("Fill in"), ImVec2(-FLT_MIN, 0.0f)) && designer.quick_radius >= 10.0 && designer.quick_ratio > 1.0)
	{
		std::string problem;
		if (switch_design::fit_tangents(Entry, designer.quick_radius, designer.quick_ratio, designer.quick_a, designer.quick_b, static_cast<switch_design::tangent_fit>(designer.fit_kind), problem, designer.quick_first))
		{
			designer.status.clear();
			changed = true;
		}
		else
			designer.status = problem;
	}
	item_tooltip("Replaces the parts with the curve from the start of the switch up to the angle 1:n fitted to a and b, R the sharpest of it: two arcs where a and b differ, else one arc with the straights they ask for");
	ImGui::EndTable();
	if (designer.quick_radius >= 10.0 && designer.quick_ratio > 1.0)
		ImGui::TextDisabled(STR_C("The tangent of the arc alone is %.3f m"), designer.quick_radius * std::tan(std::atan(1.0 / designer.quick_ratio) * 0.5));
	return changed;
}

bool editor_mode::renderStraightBlade(switch_design::design &Entry)
{
	ImGui::TextDisabled("%s", STR_C("Straight blade:"));
	if (false == begin_fields("##bladefields", 0.5f))
		return false;
	auto &designer{m_switch_designer};
	bool changed{false};
	designInput("l, m##bladelength", "##bladelength", designer.blade_length, "%.2f");
	item_tooltip("Length of the straight blade, in m");
	designInput("z, m##bladegap", "##bladegap", designer.blade_gap, "%.3f");
	item_tooltip("The gap between the running edges of the stock rail and the blade at its heel, in m");
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(1);
	if (ImGui::Button(STR_C("Angle from l and z"), ImVec2(-FLT_MIN, 0.0f)) && designer.blade_length > 0.1 && designer.blade_gap > 0.0 && designer.blade_gap < designer.blade_length)
	{
		Entry.entry = glm::degrees(std::asin(designer.blade_gap / designer.blade_length));
		changed = true;
	}
	item_tooltip("sin angle = z / l: l the length of a straight blade, z the gap between the running edges of the stock rail and the blade at its heel");
	ImGui::EndTable();
	return changed;
}

bool editor_mode::renderTemplateMore(switch_design::design &Entry, bool const Editable, int &Pointing)
{
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("The rail, the blades, the length of the main track and a and b of the catalogue");
	if (false == more)
		return false;
	if (false == Editable)
		ImGui::BeginDisabled();
	ImGui::SeparatorText(STR_C("Rail and blades"));
	item_tooltip("The rail of the switch and its blades: where they start, at what angle, where they end and how far they move");
	auto changed{editBlades(Entry, Pointing)};
	if (Editable)
		changed = renderStraightBlade(Entry) || changed;
	ImGui::SeparatorText(STR_C("Main track and catalogue lengths"));
	item_tooltip("The length of the main track, and a and b as the catalogue gives them where they differ from the geometry");
	changed = editMainTrack(Entry, Pointing) || changed;
	if (false == Editable)
		ImGui::EndDisabled();
	ImGui::TreePop();
	return changed;
}

bool editor_mode::saveOwnTemplates()
{
	auto &designer{m_switch_designer};
	std::string problem;
	if (switch_design::save_own(designer.own, problem))
	{
		designer.dirty = false;
		return true;
	}
	designer.status = problem;
	return false;
}

void editor_mode::listOwnTemplates()
{
	if (false == saveOwnTemplates())
		return;
	m_switch_designer.status = STR("Saved, the templates are on the list of the switch tool");
	switch_templates_refresh();
}

void editor_mode::renderTemplateKeeping()
{
	auto &designer{m_switch_designer};
	if (ImGui::Button(designer.dirty ? STR_C("Save *") : STR_C("Save")))
		listOwnTemplates();
	item_tooltip("Keeps the own templates in eu07_switch_templates.txt in the configuration directory of the simulator and puts them on the list of the switch tool");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete")))
	{
		designer.own.erase(designer.own.begin() + designer.selected);
		designer.selected = -1;
		designer.dirty = true;
		// what it says is of the template which is gone
		designer.status.clear();
	}
	item_tooltip("Removes the template; Save keeps the change");
}

void editor_mode::renderTemplatePlacing(switch_design::design const &Entry, bool const Editable)
{
	if (ImGui::Button(STR_C("Place this switch")))
	{
		if (m_switch_designer.dirty && Editable)
			saveOwnTemplates();
		switch_templates_refresh(Entry.name + "  ");
		show_track_tab(track_tab::turnout);
		arm_switch();
	}
	item_tooltip("Saves the own templates and chooses this one in the switch tool: then click a straight and drag to the side the switch goes");
}

void editor_mode::renderTemplateDrawing(switch_design::design const &Entry)
{
	auto &designer{m_switch_designer};
	std::string problem;
	ImGui::Checkbox(STR_C("Stretch across"), &designer.stretched);
	item_tooltip("Draws the offsets from the main track larger, so the shape of the diverging track can be seen");
	// what's being clicked while it's clicked: the template chosen isn't changed by it
	auto const &drawn{designer.picking && designer.measured_ready ? designer.measured : Entry};
	draw_schematic(drawn, switch_design::build(drawn, problem), designer.pointed, designer.stretched);
}

void editor_mode::renderTemplateEditor()
{
	auto &designer{m_switch_designer};
	if (auto const &list{designer.from_catalogue ? designer.catalogue : designer.own}; designer.selected < 0 || designer.selected >= static_cast<int>(list.size()))
	{
		ImGui::TextWrapped("%s", STR_C("Choose a template on the left; copy a catalogue one to own templates to change it"));
		item_tooltip("A template is a straight main track and the diverging track from the start of the switch as a chain of straights, arcs and transition curves; a double switch is two switches, the second one starting on the main track of the first");
		return;
	}
	bool const editable{false == designer.from_catalogue};
	auto &entry{designer.from_catalogue ? designer.catalogue[designer.selected] : designer.own[designer.selected]};
	bool changed{false};
	auto pointing{designer.pointed_test};
	if (false == editable)
	{
		if (copyCatalogueTemplate(entry))
			return;
		ImGui::SameLine();
		ImGui::TextDisabled("%s", STR_C("A catalogue template can't be changed"));
	}
	if (false == editable)
		ImGui::BeginDisabled();
	bool named{false};
	changed |= editNameAndType(entry, named);
	if (false == editable)
		ImGui::EndDisabled();
	else if (named)
		entry.name = typedName(designer.own, static_cast<std::size_t>(designer.selected));

	renderTemplateDrawing(entry);

	ImGui::Separator();
	ImGui::TextDisabled("%s", STR_C("Diverging track from the start of the switch"));
	if (editable)
		changed |= renderQuickTemplate(entry, pointing);
	changed |= edit_parts(entry.parts, "##parts", editable, pointing, value::part);
	bool const twofold{switch_design::double_switch(entry.type)};
	if (false == editable)
		ImGui::BeginDisabled();
	if (twofold)
		changed |= editSecondSwitch(entry, editable, pointing);
	if (false == editable)
		ImGui::EndDisabled();
	changed |= renderTemplateMore(entry, editable, pointing);

	std::string error;
	auto const shape{switch_design::build(entry, error)};
	ImGui::Separator();
	showOutcome(entry, shape, error);
	designer.pointed = pointing;
	if (changed)
		designer.dirty = true;
	if (editable)
		renderTemplateKeeping();
	if (error.empty())
	{
		if (editable)
			ImGui::SameLine();
		renderTemplatePlacing(entry, editable);
	}
	if (false == designer.status.empty())
		ImGui::TextWrapped("%s", designer.status.c_str());
}
