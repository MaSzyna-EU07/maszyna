/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormoderoad.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "application/uidescription.h"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "editor/editorContextClick.hpp"
#include "application/editorcommandmenu.h"
#include "editor/editorCommands.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorRoadLayout.hpp"

#include "utilities/globalgraphics.h"
#include "utilities/translation.h"
#include "rendering/renderer.h"
#include "world/Track.h"
#include "world/Road.h"
#include "world/RoadPoint.h"
#include "world/MemCell.h"
#include "world/Event.h"
#include "simulation/simulation.h"

#include "imgui/imgui.h"
#include "model/AnimModel.h"
#include "scene/scenelayers.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>
#include <array>
#include <span>
#include <string_view>

namespace
{

// the same helper the track tools use to draw over the viewport
class road_screen_projection
{
  public:
	road_screen_projection()
	{
		ImGuiIO const &io = ImGui::GetIO();
		m_size = io.DisplaySize;
		m_camera = GfxRenderer->Camera_Position();
		float const aspect = m_size.y > 0.0f ? m_size.x / m_size.y : 1.0f;
		m_viewprojection = EditorProjection(aspect) * GfxRenderer->Camera_View_Matrix();
	}

	glm::vec4 clip(glm::dvec3 const &Point) const
	{
		return m_viewprojection * glm::vec4(glm::vec3(Point - m_camera), 1.0f);
	}
	ImVec2 screen(glm::vec4 const &Clip) const
	{
		return ImVec2((Clip.x / Clip.w * 0.5f + 0.5f) * m_size.x, (0.5f - Clip.y / Clip.w * 0.5f) * m_size.y);
	}
	bool project(glm::dvec3 const &Point, ImVec2 &Screen) const
	{
		auto const c = clip(Point);
		if (c.w < kNear)
			return false;
		Screen = screen(c);
		return true;
	}
	// true while there's room in the draw list for more. the user interface is drawn with 16 bit indices, so a list
	// can't hold more than 65536 vertices; past that the lines come out as triangles strewn all over the screen,
	// which takes the frame rate down with it. the limit doesn't apply if the renderer can deal with larger lists
	bool room(ImDrawList const *Drawlist) const
	{
		return (Drawlist->Flags & ImDrawListFlags_AllowVtxOffset) != 0 || Drawlist->VtxBuffer.Size < m_limit;
	}
	// sets how many vertices the draw list can hold before the drawing stops
	void set_limit(int const Limit)
	{
		m_limit = Limit;
	}
	// true if a line between two points on the screen can't be seen
	bool outside(ImVec2 const &A, ImVec2 const &B) const
	{
		return (A.x < 0.0f && B.x < 0.0f) || (A.y < 0.0f && B.y < 0.0f) || (A.x > m_size.x && B.x > m_size.x) || (A.y > m_size.y && B.y > m_size.y);
	}
	void line(ImDrawList *Drawlist, glm::dvec3 const &A, glm::dvec3 const &B, ImU32 const Color, float const Thickness) const
	{
		if (false == room(Drawlist))
			return;
		glm::vec4 a = clip(A);
		glm::vec4 b = clip(B);
		if (a.w < kNear && b.w < kNear)
			return;
		if (a.w < kNear)
			a = glm::mix(a, b, (kNear - a.w) / (b.w - a.w));
		else if (b.w < kNear)
			b = glm::mix(b, a, (kNear - b.w) / (a.w - b.w));
		auto const from{screen(a)};
		auto const to{screen(b)};
		if (outside(from, to))
			return;
		Drawlist->AddLine(from, to, Color, Thickness);
	}

	static constexpr int kVertexLimit{56000}; // leaves room for what's drawn after the overlay
	static constexpr int kLaneVertexLimit{36000}; // the lanes give way to the tools, which are drawn after them

  private:
	static constexpr float kNear{0.1f};
	int m_limit{kVertexLimit};
	ImVec2 m_size;
	glm::dvec3 m_camera;
	glm::mat4 m_viewprojection;
};

glm::dvec3 path_point(segment_data const &Path, double const T)
{
	auto const &p0 = Path.points[segment_data::point::start];
	auto const &p3 = Path.points[segment_data::point::end];
	auto const &cp1 = Path.points[segment_data::point::control1];
	auto const &cp2 = Path.points[segment_data::point::control2];
	if (cp1 == glm::dvec3{0.0} && cp2 == glm::dvec3{0.0})
		return glm::mix(p0, p3, T);
	auto const p1 = p0 + cp1;
	auto const p2 = p3 + cp2;
	double const u = 1.0 - T;
	return u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3;
}

bool is_curved(segment_data const &Path)
{
	return Path.points[segment_data::point::control1] != glm::dvec3{0.0} || Path.points[segment_data::point::control2] != glm::dvec3{0.0};
}

void copy_text(char *Buffer, std::size_t const Size, std::string_view const Text)
{
	// as much of the text as fits, always terminated
	Buffer[Text.copy(Buffer, Size - 1)] = 0;
}

std::string lower_case(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return Text;
}

double const kSnapRadius{4.0}; // an end of a road this close to the cursor is what the click is taken to mean
double const kPointRadius{2.5}; // a point where pieces meet this close to the click is what gets selected, instead of the piece
double const kPointRange{400.0}; // the points are drawn for the roads this close to the camera
double const kSideMargin{1.0}; // how far past the edge of a road the cursor still counts as being on it
double const kMarkerRadius{2.0}; // a level crossing or a traffic point this close to the click is what gets selected
double const kRailReach{40.0}; // rails crossing the road this close to the cursor are taken for a single level crossing
double const kLaneReach{2.5}; // a lane with its middle this close to the cursor is the one a traffic point is put on
double const kFullTurn{2.0 * std::numbers::pi};
double const kJoinClearance{15.0}; // a road isn't led into the side of another this close to the point it's led from
double const kReach{3000.0}; // clicks landing further than this are taken for misses
double const kDragMinimum{0.3}; // a point moved less than this was clicked, not dragged
double const kLaneRange{600.0}; // lanes are drawn for the roads this close to the camera
double const kLongestStretch{2000.0}; // a single click doesn't lead a road further than this
// lengths of the pieces a road following the ground is tried with, from the longest; the first one to fit the ground is taken
std::array const kProfileSteps{50.0, 25.0, 12.5};
double const kSunkTolerance{0.05}; // how far under the height it's built at the road can get between the points it's led through
double const kRaisedTolerance{0.5}; // and how far over it

ImU32 const kForwardColor{IM_COL32(70, 230, 110, 230)};
ImU32 const kBackwardColor{IM_COL32(255, 170, 50, 230)};
ImU32 const kTurnColor{IM_COL32(210, 210, 210, 150)};
ImU32 const kWayColor{IM_COL32(120, 200, 255, 170)};
ImU32 const kBusColor{IM_COL32(200, 130, 255, 230)}; // of the ways only the buses take
ImU32 const kPointColor{IM_COL32(255, 255, 255, 200)};
ImU32 const kSelectedColor{IM_COL32(40, 220, 255, 230)};
ImU32 const kPreviewColor{IM_COL32(255, 210, 60, 255)};
ImU32 const kRefusedColor{IM_COL32(240, 60, 60, 255)};
ImU32 const kSnapColor{IM_COL32(255, 60, 255, 255)};
ImU32 const kCrossingColor{IM_COL32(255, 220, 60, 230)};
ImU32 const kSpawnColor{IM_COL32(90, 230, 120, 230)};
ImU32 const kDespawnColor{IM_COL32(255, 110, 110, 230)};
ImU32 const kCrosswalkColor{IM_COL32(235, 235, 235, 230)};
double const kBankReach{30.0}; // how far from the road the ground is looked for, for a bank to be led to it
double const kBankStep{0.5};

roadpoint_node::kind_type point_kind(int const Index)
{
	using enum roadpoint_node::kind_type;
	if (Index == 1)
	{
		return spawn;
	}
	if (Index == 2)
	{
		return despawn;
	}
	if (Index == 3)
	{
		return crosswalk;
	}
	return crossing;
}

char const *point_label(roadpoint_node::kind_type const Kind)
{
	using enum roadpoint_node::kind_type;
	switch (Kind)
	{
	case spawn: return STR_C("spawn point");
	case despawn: return STR_C("removal point");
	case crosswalk: return STR_C("pedestrian crossing");
	default: return STR_C("level crossing");
	}
}

// gathers new definitions for the pieces which meet or end at provided points.
// Change: receives a definition, which end of it is at the point, and the number of the point
template <class Change_>
std::vector<std::pair<road_node *, road_node::state>> point_changes(std::vector<glm::dvec3> const &Points, Change_ Change)
{
	std::vector<std::pair<road_node *, road_node::state>> changes;
	for (std::size_t index = 0; index < Points.size(); ++index)
	{
		for (auto const &end : editor_road::ends_at(Points[index]))
		{
			// a piece with both its ends among the points gets both changed
			auto entry{std::ranges::find_if(changes, [&end](std::pair<road_node *, road_node::state> const &Listed) { return Listed.first == end.road; })};
			if (entry == changes.end())
			{
				changes.emplace_back(end.road, end.road->definition());
				entry = std::prev(changes.end());
			}
			Change(entry->second, end.atend, index);
		}
	}
	return changes;
}

// where the dragged point would go: under the cursor, at the height it had
glm::dvec3 drag_target(glm::dvec3 const &From, glm::dvec3 const &Mouse)
{
	return {Mouse.x, From.y, Mouse.z};
}

// new definitions of the pieces meeting or ending at a dragged point, with the point moved to Target.
// only the ends move: the control points are relative to them, so each piece leaves the point in the direction it did
std::vector<std::pair<road_node *, road_node::state>> drag_changes(glm::dvec3 const &From, glm::dvec3 const &Target)
{
	return point_changes({From}, [&Target](road_node::state &State, bool const Atend, std::size_t const) {
		auto &point{State.axis.points[Atend ? segment_data::point::end : segment_data::point::start]};
		point.x = Target.x;
		point.z = Target.z;
	});
}

// how the axis of a piece bends at an end: radius, m (0 on a straight) and the side it bends to, +1 right, -1 left, going along it
std::pair<double, int> axis_bend(segment_data const &Path, double const T)
{
	auto const &p0 = Path.points[segment_data::point::start];
	auto const &p3 = Path.points[segment_data::point::end];
	auto const &cp1 = Path.points[segment_data::point::control1];
	auto const &cp2 = Path.points[segment_data::point::control2];
	if (cp1 == glm::dvec3{0.0} && cp2 == glm::dvec3{0.0})
		return {0.0, 0};
	auto const p1 = p0 + cp1;
	auto const p2 = p3 + cp2;
	double const u = 1.0 - T;
	auto const d1{3.0 * u * u * (p1 - p0) + 6.0 * u * T * (p2 - p1) + 3.0 * T * T * (p3 - p2)};
	auto const d2{6.0 * u * (p2 - 2.0 * p1 + p0) + 6.0 * T * (p3 - 2.0 * p2 + p1)};
	auto const speed{std::hypot(d1.x, d1.z)};
	auto const cross{d1.x * d2.z - d1.z * d2.x};
	if (speed < 1e-6 || std::abs(cross) < 1e-9)
		return {0.0, 0};
	auto const radius{speed * speed * speed / std::abs(cross)};
	if (radius > 20000.0)
		return {0.0, 0};
	// the right side, as the roads have it: the left one is (z, 0, -x) of the direction
	glm::dvec2 const right{-d1.z, d1.x};
	return {radius, glm::dot(right, glm::dvec2{d2.x, d2.z}) > 0.0 ? 1 : -1};
}

// direction of a path for specified value of its curve parameter. like path_point() it's cheap enough to be asked for a lot each frame
glm::dvec3 path_direction(segment_data const &Path, double const T)
{
	auto const &p0 = Path.points[segment_data::point::start];
	auto const &p3 = Path.points[segment_data::point::end];
	auto const &cp1 = Path.points[segment_data::point::control1];
	auto const &cp2 = Path.points[segment_data::point::control2];
	if (cp1 == glm::dvec3{0.0} && cp2 == glm::dvec3{0.0})
		return p3 - p0;
	auto const p1 = p0 + cp1;
	auto const p2 = p3 + cp2;
	double const u = 1.0 - T;
	return 3.0 * u * u * (p1 - p0) + 6.0 * u * T * (p2 - p1) + 3.0 * T * T * (p3 - p2);
}

// the tooltip of the item just drawn: Text, translated, with the key of the command put in for its %s
void key_tooltip(char const *Text, editor_commands::command const Id)
{
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", format(STR_C(Text), editor_commands::key_text(Id)).c_str());
}

// shows the memory cell of a level crossing, with the first value of it to be tried out right here
void renderCrossingCell(TMemCell &Cell, roadpoint_node const &Point)
{
	ImGui::Text("\"%s\": %g %g", Cell.name().c_str(), Cell.Value1(), Cell.Value2());
	ImGui::SameLine();
	ImGui::TextUnformatted(Point.closed() ? STR_C("The entry is closed") : STR_C("The entry is open"));
	// the value can be tried out right here; the scenery isn't changed by it
	int control{0};
	if (Cell.Value1() > 0.0)
		control = 1;
	else if (Cell.Value1() < 0.0)
		control = 2;
	auto const before{control};
	ImGui::RadioButton(STR_C("By the trains"), &control, 0);
	item_tooltip("First value 0: the crossing closes and opens by the trains coming. Tried out here only, it isn't saved with the scenery");
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("Closed"), &control, 1);
	item_tooltip("First value 1: the vehicles heading for the crossing are stopped, whatever the trains do. Tried out here only, it isn't saved with the scenery");
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("Kept open"), &control, 2);
	item_tooltip("Sets the first value of the memory cell, the way an event of the scenery would. It isn't saved with the scenery");
	if (control != before)
	{
		double value{0.0};
		if (control == 1)
			value = 1.0;
		else if (control == 2)
			value = -1.0;
		Cell.UpdateValues("", value, 0.0, basic_event::flags::value1);
	}
}

}

void RoadTool::forgetRemoved()
{
	auto &tool{toolState};
	if (tool.selected != nullptr && tool.selected->m_editorremoved)
		tool.selected = nullptr;
	if (tool.junction != nullptr && tool.junction->m_editorremoved)
		tool.junction = nullptr;
	if (tool.marker != nullptr && tool.marker->m_editorremoved)
		tool.marker = nullptr;
	if ((tool.branchroad != nullptr && tool.branchroad->m_editorremoved) || (tool.branchjunction != nullptr && tool.branchjunction->m_editorremoved))
	{
		// what the road was to be led out of is gone
		tool.branchroad = nullptr;
		tool.branchjunction = nullptr;
		tool.chain = false;
	}
}

void RoadTool::update()
{
	{
		// an Alt+drag of the heights is dropped once the window, the tool or the work area isn't its own any more, or its
		// release went elsewhere
		auto &lift{toolState};
		if (lift.lifting && (false == lift.window || lift.tool != 0 || services.ui()->mode() == nodebank_panel::TRACK || false == ImGui::IsMouseDown(ImGuiMouseButton_Left)))
			lift.lifting = false;
	}
	auto &tool{toolState};
	forgetRemoved();
	// so are the points whose pieces were removed or changed behind the back of the selection
	std::erase_if(tool.points, [](glm::dvec3 const &Point) { return editor_road::ends_at(Point).empty(); });
	tool.plan = Plan{};
	tool.hashover = false;
	if (false == tool.window || tool.tool != 2)
	{
		tool.hastarget = false;
		tool.aimedkind = -1;
	}
	if (false == tool.window || tool.tool != 0 || false == tool.held)
		tool.dragging = false;
	if (false == tool.window)
	{
		tool.chain = false;
		return;
	}
	glm::dvec3 const camera{Global.pCamera.Pos};
	tool.mouse = camera + GfxRenderer->Mouse_Position();
	if (glm::distance(tool.mouse, camera) > kReach)
	{
		tool.plan.error = STR_C("The cursor isn't over anything near enough");
		tool.hastarget = false;
		tool.aimedkind = -1;
		return;
	}
	if (tool.tool == 2)
	{
		// the point a click would make at the moment, to be drawn over the view
		roadpointAim(false);
		return;
	}
	if (tool.tool != 1)
		return;
	if (tool.ring)
	{
		// a click puts a roundabout around the cursor, there's nothing to lead from a point to another
		tool.chain = false;
		return;
	}
	if (tool.chain)
	{
		// what a click would make at the moment, to be drawn over the view
		tool.plan = planNext(false);
		return;
	}
	// where a click would lead a road out of the side of a road, or out of a junction
	if (editor_road::find_end(tool.mouse, kSnapRadius).valid())
		return;
	if (auto const *road{editor_road::nearest(tool.mouse, kSideMargin)}; road != nullptr)
	{
		tool.hover = road->definition().point(editor_road::nearest_parameter(road->definition(), tool.mouse));
		tool.hashover = true;
	}
	else if (auto const *junction{editor_road::nearest_junction(tool.mouse)}; junction != nullptr)
	{
		tool.hover = junction->definition().centre;
		tool.hashover = true;
	}
}

void RoadTool::selectRoad(road_node *Road)
{
	auto &tool{toolState};
	tool.selected = Road;
	if (Road != nullptr)
	{
		tool.junction = nullptr;
		tool.settings = Road->definition();
		std::string reason;
		tool.status = format(STR_C("Selected: %s"), Road->name().empty() ? STR_C("(unnamed road)") : Road->name().c_str());
		if (false == editor_road::can_edit(*Road, &reason))
			tool.status += ". " + format(STR_C("It can't be changed: %s"), STR(reason).c_str());
	}
	else
	{
		// the layout stays for the build tool, which makes pieces with the same lanes all the way
		tool.settings.missing = {};
	}
	tool.varied = tool.settings.changing();
}

void RoadTool::selectJunction(junction_node *Junction)
{
	auto &tool{toolState};
	tool.junction = Junction;
	if (Junction == nullptr)
		return;
	tool.selected = nullptr;
	std::string reason;
	tool.status = format(STR_C("Selected: %s"), Junction->name().c_str());
	if (false == editor_road::can_edit(*Junction, &reason))
		tool.status += ". " + format(STR_C("It can't be changed: %s"), STR(reason).c_str());
}

void RoadTool::selectRoadpoint(roadpoint_node *Point)
{
	auto &tool{toolState};
	tool.marker = Point;
	if (Point == nullptr)
		return;
	std::string reason;
	tool.status = format(STR_C("Selected: %s"), Point->name().c_str());
	if (false == editor_road::can_edit(*Point, &reason))
		tool.status += ". " + format(STR_C("It can't be changed: %s"), STR(reason).c_str());
}

// works out the point a click of the place tool would make with the cursor where it is
void RoadTool::roadpointAim(bool const Fresh)
{
	auto &tool{toolState};
	if (false == Fresh && tool.aimedkind == tool.placekind && glm::distance(tool.aimed, tool.mouse) < 0.1)
	{
		// the cursor didn't move, so neither did what it points at
		return;
	}
	tool.aimed = tool.mouse;
	tool.aimedkind = tool.placekind;
	auto const kind{point_kind(tool.placekind)};
	tool.target = tool.placing[tool.placekind];
	tool.target.kind = kind;
	tool.hastarget = false;
	tool.targetnote.clear();
	tool.targetdirection = glm::dvec3{0.0};
	if (kind == roadpoint_node::kind_type::crosswalk)
	{
		auto const *road{editor_road::nearest(tool.mouse, kSideMargin)};
		if (road == nullptr)
		{
			tool.targetnote = STR_C("Point at a road");
			return;
		}
		// the stripes go across the road, whichever part of it the cursor is over
		auto const t{editor_road::nearest_parameter(road->definition(), tool.mouse)};
		tool.target.position = road->definition().point(t);
		tool.targetdirection = road->definition().tangent(t);
		tool.hastarget = true;
		return;
	}
	if (kind == roadpoint_node::kind_type::crossing)
	{
		auto const *road{editor_road::nearest(tool.mouse, kSideMargin)};
		if (road == nullptr)
		{
			tool.targetnote = STR_C("Point at the place a road crosses the rails");
			return;
		}
		if (road->definition().changing())
		{
			tool.targetnote = STR_C("The road gains or loses lanes on this piece; a level crossing goes on a piece which keeps its lanes");
			return;
		}
		glm::dvec3 middle{0.0};
		if (double halfspan{0.0}; editor_road::rails_across(*road, tool.mouse, kRailReach, middle, halfspan))
		{
			// the crossing goes halfway between the outermost tracks. the distance is rounded up, so it reads well in the scenery file
			tool.target.position = middle;
			tool.target.clearance = static_cast<float>(std::ceil((halfspan + tool.stopmargin) * 2.0) * 0.5);
		}
		else
		{
			tool.target.position = road->definition().point(editor_road::nearest_parameter(road->definition(), tool.mouse));
			tool.target.clearance = std::max(tool.stopmargin, 2.0f);
			tool.targetnote = STR_C("No rails cross the road here; a crossing put here won't close until some do");
		}
		tool.hastarget = true;
		return;
	}
	if (false == editor_road::nearest_lane(tool.mouse, kLaneReach, tool.target.position, tool.targetdirection))
	{
		tool.targetnote = STR_C("Point at a lane of a road");
		return;
	}
	tool.hastarget = true;
}

// puts down the point the place tool is set for, as a step which can be taken back
void RoadTool::roadpointPlace()
{
	auto &tool{toolState};
	roadpointAim(true);
	if (false == tool.hastarget)
	{
		tool.status = tool.targetnote;
		return;
	}
	auto const created{editor_road::create(std::vector<roadpoint_node::state>{tool.target})};
	if (created.empty())
	{
		tool.status = STR_C("No scenery is loaded");
		return;
	}
	auto const *point{created.front()};
	auto const &state{point->definition()};
	editor_road::record record;
	record.points_created = created;
	history.push_road_snapshot(std::move(record));
	switch (state.kind)
	{
		using enum roadpoint_node::kind_type;
	case crossing:
	{
		tool.status = format(STR_C("Level crossing made, Ctrl+Z takes it back. Lanes stopping %.1f m from its middle: %d, tracks watched for trains: %d"), static_cast<double>(state.clearance),
		                     static_cast<int>(point->stops().size()), static_cast<int>(point->rails()));
		break;
	}
	case spawn:
	{
		tool.status = (state.vehicles.empty() ? std::string{STR_C("Spawn point made, with no vehicles: nothing appears there until it's given some (Select, click the point)")} :
		                                        format(STR_C("Spawn point made, Ctrl+Z takes it back. Vehicles on the roads at a time: up to %d. They appear while the simulation runs"), state.count));
		break;
	}
	case despawn:
	{
		tool.status = format(STR_C("Removal point made, Ctrl+Z takes it back. Lanes it takes vehicles from: %d"), static_cast<int>(point->lanes().size()));
		break;
	}
	case crosswalk:
	{
		tool.status = STR_C("Pedestrian crossing painted, Ctrl+Z takes it back");
		break;
	}
	}
	if (false == tool.targetnote.empty())
		tool.status += ". " + tool.targetnote;
}

// replaces the definition of a level crossing or a traffic point, as a step which can be taken back
void RoadTool::roadpointApply(roadpoint_node &Point, roadpoint_node::state const &State)
{
	auto &tool{toolState};
	if (std::string reason; false == editor_road::can_edit(Point, &reason))
	{
		tool.status = cannot_change(Point.name(), reason);
		return;
	}
	editor_road::record record;
	record.points.emplace_back(&Point, Point.definition());
	editor_road::apply(std::vector<std::pair<roadpoint_node *, roadpoint_node::state>>{{&Point, State}});
	history.push_road_snapshot(std::move(record));
	tool.status = STR_C("Changed, Ctrl+Z takes it back");
}

namespace
{

ImVec4 const kFaultColor{1.0f, 0.6f, 0.3f, 1.0f};

// draws controls for the memory cell of a level crossing. returns: true if another one was named
bool crossing_memcell_layout(roadpoint_node::state &State, roadpoint_node const *Point)
{
	bool changed{false};
	// what the scenery closes the entry onto the crossing with
	std::array<char, 128> memcell;
	copy_text(memcell.data(), memcell.size(), State.memcell);
	ImGui::SetNextItemWidth(200.0f);
	if (ImGui::InputTextWithHint(STR_C("Memory cell"), STR_C("(named after the crossing)"), memcell.data(), memcell.size(), ImGuiInputTextFlags_EnterReturnsTrue))
	{
		auto name{lower_case(memcell.data())};
		if (name == "none")
			name.clear();
		if (name.find(' ') == std::string::npos && name != State.memcell)
		{
			State.memcell = name;
			changed = true;
		}
	}
	item_tooltip("Events of the scenery close the entry onto the crossing with the first value of this memory cell:\n"
	             "above 0 the vehicles heading for the crossing are stopped, below 0 it's kept open whatever comes by the rails,\n"
	             "0 leaves it to the trains. The vehicles past the stops, on the crossing or leaving it, drive on.\n"
	             "The crossing sets the second value: 1 while the entry is closed, 0 while it's open.\n"
	             "Left empty, the cell is the one named after the crossing with \":block\" added, made if the scenery doesn't have it");
	if (Point != nullptr)
	{
		auto *cell{Point->memcell()};
		if (cell == nullptr)
		{
			ImGui::TextColored(ui_style::Ink(kFaultColor), "%s", STR_C("The crossing has no name, so there's no memory cell to tell it by"));
		}
		else
		{
			renderCrossingCell(*cell, *Point);
		}
	}
	return changed;
}

// draws controls for a level crossing. Stopmargin: distance from the outermost track to the places the vehicles stop at, for one about to be made.
// returns: true if something was changed
bool crossing_layout(roadpoint_node::state &State, roadpoint_node const *Point, float &Stopmargin, ImGuiInputTextFlags const Flags)
{
	bool changed{false};
	if (Point != nullptr)
	{
		ImGui::Text(STR_C("Lanes stopping here: %d, tracks watched for trains: %d"), static_cast<int>(Point->stops().size()), static_cast<int>(Point->rails()));
		if (Point->rails() == 0)
			ImGui::TextColored(ui_style::Ink(kFaultColor), "%s", STR_C("No rails pass through it, so it never closes"));
		// the crossing is tied to what's there when it's made or changed, and when the roads change
		if (ImGui::Button(STR_C("Look for the rails again")))
			changed = true;
		item_tooltip("For when the tracks were laid or changed after the crossing was made");
		if (number_field(STR_C("Stop distance from the middle [m]"), State.clearance, 0.5f, "%.1f", Flags))
			changed = true;
		item_tooltip("Where the vehicles stop, measured along the road from the middle of the crossing.\n"
		             "The crossing closes for the tracks passing within that distance from the middle");
	}
	else
	{
		if (number_field(STR_C("Stop distance from the track [m]"), Stopmargin, 0.5f, "%.1f", Flags))
			Stopmargin = std::clamp(Stopmargin, 2.0f, 50.0f);
		item_tooltip("Where the vehicles stop, measured along the road from the axis of the first track they'd get to");
	}
	if (number_field(STR_C("Closing distance [m]"), State.warning, 50.0f, "%.0f", Flags))
		changed = true;
	item_tooltip("How far a train is when the crossing closes. Measured along the tracks, both ways, with both ways of each switch counted.\n"
	             "A rail vehicle within that distance which gets nearer closes the crossing, and so does one right at it.\n"
	             "It opens a few seconds after the last one is gone");
	if (ImGui::Checkbox(STR_C("Paint the stop lines"), &State.stoplines))
		changed = true;
	item_tooltip("Lines are painted across the lanes where the vehicles stop while the crossing is closed");
	if (crossing_memcell_layout(State, Point))
		changed = true;
	return changed;
}

// draws controls for how the vehicles of a spawn point appear. returns: true if something was changed
bool spawn_layout(roadpoint_node::state &State, roadpoint_node const *Point, ImGuiInputTextFlags const Flags)
{
	bool changed{false};
	if (Point != nullptr)
	{
		if (Point->lanes().empty())
			ImGui::TextColored(ui_style::Ink(kFaultColor), "%s", STR_C("It isn't on a lane, so nothing appears here"));
		else if (Point->vehicles() == 0)
			ImGui::TextDisabled("%s", STR_C("The vehicles are made when the simulation runs"));
		else
			ImGui::Text(STR_C("Vehicles made: %d, waiting for their turn: %d"), static_cast<int>(Point->vehicles()), static_cast<int>(Point->waiting()));
	}
	if (number_field(STR_C("A vehicle every [s]"), State.interval, 1.0f, "%.0f", Flags))
		changed = true;
	item_tooltip("Seconds from one vehicle put on the road here to the next, on average (1 to 3600 s); Randomness spreads it");
	if (number_field(STR_C("Randomness [0-1]"), State.variation, 0.1f, "%.2f", Flags))
		changed = true;
	item_tooltip("Part of the time between vehicles which is drawn at random each time.\n"
	             "0: they come like clockwork, 1: anything from one right after another to twice the time");
	if (number_field(STR_C("Speed [km/h]"), State.velocity, 5.0f, "%.0f", Flags))
		changed = true;
	item_tooltip("The speed the vehicles appear with. From there on the drivers go by the speed limits of the lanes");
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputInt(STR_C("Vehicles at a time"), &State.count, 1, 5, Flags))
		changed = true;
	item_tooltip("How many vehicles of this point can be on the scenery at once. That many are made along with the scenery,\n"
	             "drawn from the listed ones in turn; one of those which wait is put on the road each time its turn comes,\n"
	             "until all of them are out. A vehicle taken by a removal point goes back to wait for its next turn,\n"
	             "and so does one which stood still for 15 seconds, other than at a closed level crossing, or went backwards");
	return changed;
}

}

// draws controls for the set of vehicles of a spawn point. returns: true if the set was changed
bool RoadTool::renderSpawnSet(roadpoint_node::state &State)
{
	auto &tool{toolState};
	bool changed{false};
	ImGui::Separator();
	ImGui::Text(STR_C("Vehicles of the set: %d"), static_cast<int>(State.vehicles.size()));
	int removed{-1};
	for (std::size_t index = 0; index < State.vehicles.size(); ++index)
	{
		auto const &vehicle{State.vehicles[index]};
		ImGui::PushID(static_cast<int>(index));
		if (ImGui::SmallButton("x"))
			removed = static_cast<int>(index);
		item_tooltip("Remove from the set");
		ImGui::SameLine();
		if (vehicle.load > 0)
			ImGui::Text("%s / %s, %s, %d %s", vehicle.folder.c_str(), vehicle.type.c_str(), vehicle.skin.c_str(), vehicle.load, vehicle.loadtype.c_str());
		else
			ImGui::Text("%s / %s, %s", vehicle.folder.c_str(), vehicle.type.c_str(), vehicle.skin.c_str());
		ImGui::PopID();
	}
	if (removed >= 0)
	{
		State.vehicles.erase(State.vehicles.begin() + removed);
		changed = true;
	}
	if (State.vehicles.empty())
		ImGui::TextColored(ui_style::Ink(kFaultColor), "%s", STR_C("No vehicles, so nothing appears here"));
	ImGui::InputTextMultiline("##vehicles", tool.vehicles.data(), tool.vehicles.size(), ImVec2(-1.0f, ImGui::GetTextLineHeight() * 5.0f));
	item_tooltip("node -1 0 none dynamic <folder> <skin> <type> <path>\n"
	             "  <offset> <driver> <velocity> <load> enddynamic\n"
	             "or <folder> <skin> <type>, one vehicle a line.\n"
	             "The path, the offset, the driver and the velocity don't matter");
	auto const adding{ImGui::Button(STR_C("Add to the set"))};
	item_tooltip("Reads the vehicles out of the text above, adds them to the set and empties the text");
	if (adding)
	{
		auto const parsed{roadpoint_node::parse_vehicles(tool.vehicles.data())};
		if (parsed.empty())
		{
			tool.status = STR_C("No vehicle found in the text");
		}
		else
		{
			State.vehicles.insert(State.vehicles.end(), parsed.begin(), parsed.end());
			tool.vehicles[0] = 0;
			changed = true;
		}
	}
	ImGui::SameLine();
	auto const emptying{ImGui::Button(STR_C("Empty the set"))};
	item_tooltip("Takes all the vehicles out of the set: nothing appears here until it's given some");
	if (emptying && false == State.vehicles.empty())
	{
		State.vehicles.clear();
		changed = true;
	}
	ImGui::TextDisabled("%s", STR_C("Paste the vehicles above the way a scenery lists them"));
	item_tooltip("node -1 0 none dynamic <folder> <skin> <type> <path>\n"
	             "  <offset> <driver> <velocity> <load> enddynamic\n"
	             "or <folder> <skin> <type>, one vehicle a line.\n"
	             "The path, the offset, the driver and the velocity don't matter");
	return changed;
}

// draws controls for a level crossing or a traffic point. returns: true if something was changed
bool RoadTool::renderRoadpointLayout(roadpoint_node::state &State, roadpoint_node const *Point)
{
	bool changed{false};
	// values typed for a point which is there already are taken when confirmed, so the point isn't made anew with each digit
	auto const flags{Point != nullptr ? ImGuiInputTextFlags_EnterReturnsTrue : ImGuiInputTextFlags_None};
	switch (State.kind)
	{
	case roadpoint_node::kind_type::crossing:
	{
		changed = crossing_layout(State, Point, toolState.stopmargin, flags);
		break;
	}
	case roadpoint_node::kind_type::spawn:
	{
		changed = spawn_layout(State, Point, flags);
		if (renderSpawnSet(State))
			changed = true;
		break;
	}
	case roadpoint_node::kind_type::despawn:
	{
		if (Point != nullptr)
			ImGui::Text(STR_C("Lanes it takes vehicles from: %d"), static_cast<int>(Point->lanes().size()));
		if (number_field(STR_C("Reach [m]"), State.radius, 0.5f, "%.1f", flags))
			changed = true;
		item_tooltip("Road vehicles on the lanes passing within this distance from the point are taken off the road when they get here,\n"
		             "except for the one the user drives. Vehicles which came from a spawn point go back to wait for their next turn.\n"
		             "The distance it starts with takes in a single lane");
		break;
	}
	case roadpoint_node::kind_type::crosswalk:
	{
		if (number_field(STR_C("Length along the road [m]"), State.length, 0.5f, "%.1f", flags))
			changed = true;
		item_tooltip("How much of the road the stripes take along it, in metres (1 to 20 m)");
		ImGui::TextDisabled("%s", STR_C("Stripes across the whole road"));
		item_tooltip("The drivers don't stop for it: there's nobody to cross");
		break;
	}
	}
	if (changed && Point != nullptr)
		State.normalize();
	return changed;
}

// replaces the definition of a junction, as a step which can be taken back
void RoadTool::junctionApply(junction_node &Junction, junction_node::state const &State)
{
	auto &tool{toolState};
	if (std::string reason; false == editor_road::can_edit(Junction, &reason))
	{
		tool.status = cannot_change(Junction.name(), reason);
		// what the window shows goes back to what the junction is like
		selectJunction(&Junction);
		tool.status = cannot_change(Junction.name(), reason);
		return;
	}
	editor_road::record record;
	record.junctions.emplace_back(&Junction, Junction.definition());
	editor_road::apply(std::vector<std::pair<junction_node *, junction_node::state>>{{&Junction, State}});
	history.push_road_snapshot(std::move(record));
	tool.status = STR_C("Changed, Ctrl+Z takes it back");
}

namespace
{

// what's chosen in the lists of the windows for a value of a layout, and the value for what's chosen
int marking_choice(road_node::marking_colour const Markings)
{
	using enum road_node::marking_colour;
	if (Markings == white)
		return 1;
	if (Markings == orange)
		return 2;
	return 0;
}

road_node::marking_colour marking_chosen(int const Choice)
{
	using enum road_node::marking_colour;
	if (Choice == 1)
		return white;
	if (Choice == 2)
		return orange;
	return none;
}

int side_choice(road_node::side_type const Type)
{
	using enum road_node::side_type;
	if (Type == shoulder)
		return 1;
	if (Type == sidewalk)
		return 2;
	return 0;
}

road_node::side_type side_chosen(int const Choice)
{
	using enum road_node::side_type;
	if (Choice == 1)
		return shoulder;
	if (Choice == 2)
		return sidewalk;
	return none;
}

int median_choice(road_node::median_type const Type)
{
	using enum road_node::median_type;
	if (Type == gap)
		return 0;
	if (Type == island)
		return 2;
	return 1;
}

road_node::median_type median_chosen(int const Choice)
{
	using enum road_node::median_type;
	if (Choice == 0)
		return gap;
	if (Choice == 2)
		return island;
	return painted;
}

// the choice of what tells the drivers at a junction who goes first. returns: true if it was changed
bool trafficControlChoice(junction_node::traffic_control &Control)
{
	// the entries are in the order of the stored values
	std::array const controls{STR_C("without signs"), STR_C("with signs"), STR_C("with traffic lights")};
	auto control{static_cast<int>(Control)};
	ImGui::SetNextItemWidth(180.0f);
	if (false == ImGui::Combo(STR_C("Junction kind"), &control, controls.data(), static_cast<int>(controls.size())))
		return false;
	Control = static_cast<junction_node::traffic_control>(std::clamp(control, 0, 2));
	return true;
}

// the signs or the lights of a junction
bool junctionControlLayout(junction_node::state &State)
{
	bool changed{false};
	if (auto control{State.control}; trafficControlChoice(control))
	{
		editor_road::regulate(State, control);
		changed = true;
	}
	item_tooltip("Without signs: nothing stands beside the roads; who goes first is what is set for each road below.\nWith signs: the main road goes first, and the signs stand beside the roads.\nWith traffic lights: the lights and the stop lines are put at each road, the roads facing each other get the green light together. Of more lanes than one the inner one is for turning left, with an arrow and a green light of its own. The stop lines, the lanes and who goes first stay when the lights or the signs are taken away.\nWho goes first can be changed for each road below");
	if (State.control == junction_node::traffic_control::lights)
	{
		if (number_field(STR_C("Green light [s]"), State.green, 1.0f, "%.0f"))
		{
			State.green = std::clamp(State.green, junction_signals::shortestGreen, junction_signals::longestGreen);
			changed = true;
		}
		item_tooltip("How long the green light lasts for the roads in turn, 5 to 120 seconds");
	}
	return changed;
}

// the parts of the controls for what a junction is like. each returns: true if something was changed

bool junction_speed_layout(junction_node::state &State)
{
	bool changed{false};
	ImGui::SeparatorText(STR_C("Speed and height"));
	if (auto limit{State.velocity > 0.f ? State.velocity : 0.f}; number_field(STR_C("Speed limit [km/h]"), limit, 5.0f, "%.0f"))
	{
		State.velocity = (limit > 0.f ? limit : -1.f);
		changed = true;
	}
	item_tooltip("0: no limit");
	if (auto centre{static_cast<float>(State.centre.y)}; number_field(STR_C("Height of the middle [m]"), centre, 0.1f, "%.2f"))
	{
		State.centre.y = centre;
		changed = true;
	}
	item_tooltip("The surface is spanned between the ends of the roads and this point.\nThe ends of the roads are raised or lowered as points: select the white dot at the end of a road");
	return changed;
}

// what closes a sidewalk, or a shoulder, beside the corners
bool junction_side_edge_layout(junction_node::state &State)
{
	bool changed{false};
	if (State.side.type == road_node::side_type::sidewalk)
	{
		if (number_field(STR_C("Kerb height [m]"), State.kerbheight, 0.01f, "%.2f"))
		{
			State.kerbheight = std::clamp(State.kerbheight, 0.0f, 1.0f);
			changed = true;
		}
		item_tooltip("How high the sidewalk and its kerb stand over the surface, in metres (0 to 1 m)");
	}
	else
	{
		if (number_field(STR_C("Bank width [m]"), State.slope.x, 0.25f, "%.2f"))
		{
			State.slope.x = std::clamp(State.slope.x, 0.0f, 20.0f);
			changed = true;
		}
		item_tooltip("How far out from the edge of the shoulder the bank which closes it reaches, in metres (0 to 20 m)");
		if (number_field(STR_C("Bank height [m]"), State.slope.y, 0.1f, "%.2f"))
		{
			State.slope.y = std::clamp(State.slope.y, 0.0f, 20.0f);
			changed = true;
		}
		item_tooltip("How far below the edge of the shoulder the bank which closes it ends, in metres (0 to 20 m)");
	}
	return changed;
}

// the stop line and the pedestrian crossing at a road of a junction
bool junction_arm_crossing_layout(junction_node::arm_data &Data)
{
	bool changed{false};
	ImGui::SameLine();
	if (ImGui::Checkbox(STR_C("Stop line"), &Data.stopline))
		changed = true;
	item_tooltip("A line is painted across the lanes of this road leading into the junction");
	// stripes for the pedestrians, across the whole road where it meets the junction
	ImGui::SameLine();
	bool zebra{Data.crosswalk > 0.f};
	if (ImGui::Checkbox(STR_C("Pedestrian crossing"), &zebra))
	{
		Data.crosswalk = (zebra ? 4.f : 0.f);
		changed = true;
	}
	item_tooltip("Stripes across the whole road where it meets the junction, 4 m long to start with");
	if (zebra)
	{
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		if (ImGui::InputFloat("m##crosswalk", &Data.crosswalk, 0.5f, 1.0f, "%.1f", ImGuiInputTextFlags_EnterReturnsTrue))
		{
			Data.crosswalk = std::clamp(Data.crosswalk, 1.0f, 20.0f);
			changed = true;
		}
		item_tooltip("Length of the pedestrian crossing along the road");
	}
	return changed;
}

// the right of way of the traffic coming in from a road of a junction, and where its lanes go
bool junction_arm_traffic_layout(junction_node::arm_data &Data)
{
	bool changed{false};
	ImGui::Indent();
	// the entries are in the order of the stored values
	std::array const priorities{STR_C("no sign: gives way to the right"), STR_C("has the right of way"), STR_C("gives way"), STR_C("stops, then gives way")};
	int priority{static_cast<int>(Data.priority)};
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::Combo("##priority", &priority, priorities.data(), 4))
	{
		Data.priority = static_cast<junction_node::right_of_way>(std::clamp(priority, 0, 3));
		changed = true;
	}
	item_tooltip("Right of way of the traffic coming in from this road");
	// ways each lane can be left by
	std::array const ways{STR_C("automatic"), STR_C("left"), STR_C("straight on"), STR_C("left, straight on"), STR_C("right"), STR_C("left, right"), STR_C("straight on, right"), STR_C("any way")};
	for (int lane = 0; lane < Data.incoming; ++lane)
	{
		ImGui::PushID(100 + lane);
		int turns{static_cast<std::size_t>(lane) < Data.turns.size() ? Data.turns[lane] & 7 : 0};
		auto const label{format(STR_C("Lane %d goes"), lane + 1)};
		ImGui::SetNextItemWidth(140.0f);
		if (ImGui::Combo(label.c_str(), &turns, ways.data(), 8))
		{
			Data.turns.resize(std::max(Data.turns.size(), static_cast<std::size_t>(lane) + 1), 0);
			Data.turns[lane] = turns;
			changed = true;
		}
		item_tooltip("The ways a vehicle in this lane may leave the junction by; lanes are counted from the middle of the road.\n"
		             "Automatic: the inner lane turns left, the outer one right, all go straight on");
		ImGui::PopID();
	}
	ImGui::Unindent();
	return changed;
}

bool junction_arm_layout(junction_node::state &State, std::size_t const Arm)
{
	bool changed{false};
	ImGui::PushID(static_cast<int>(Arm));
	auto &data{State.arms[Arm]};
	ImGui::Text(STR_C("%d: %d in, %d out, lanes %.2f m wide"), static_cast<int>(Arm) + 1, data.incoming, data.outgoing, data.width);
	if (State.arms.size() > 2 && junction_arm_crossing_layout(data))
		changed = true;
	if (data.incoming > 0 && State.arms.size() > 2 && junction_arm_traffic_layout(data))
		changed = true;
	ImGui::PopID();
	return changed;
}

bool junction_arms_layout(junction_node::state &State)
{
	auto const armsopen{ImGui::CollapsingHeader(STR_C("Roads of the junction##arms"), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("Each road which meets the junction, numbered as in the view: its stop line, its pedestrian crossing, its right of way and where its lanes go");
	if (false == armsopen)
		return false;
	bool changed{false};
	ImGui::TextDisabled("%s", STR_C("Lanes come from the roads: change them on the road"));
	item_tooltip("The junction follows the roads. The roads are numbered in the view. Lanes are counted from the middle of the road;\n"
	             "automatic: the inner lane turns left, the outer one right, all go straight on");
	for (std::size_t arm = 0; arm < State.arms.size(); ++arm)
	{
		if (junction_arm_layout(State, arm))
			changed = true;
	}
	return changed;
}

}

bool RoadTool::renderJunctionSurface(junction_node::state &State)
{
	bool changed{false};
	ImGui::SeparatorText(STR_C("Surface and markings"));
	std::array const colours{STR_C("no markings"), STR_C("white"), STR_C("orange")};
	int colour{marking_choice(State.markings)};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Markings"), &colour, colours.data(), 3))
	{
		State.markings = marking_chosen(colour);
		changed = true;
	}
	item_tooltip("The colour of the lines painted on the junction, such as the edge lines carried around the corners; no markings: none are painted");
	if (renderMaterial("Surface", State.surface))
		changed = true;
	item_tooltip("The texture of the surface of the junction");
	if (number_field(STR_C("Texture length [m]"), State.texturelength, 0.5f, "%.2f"))
	{
		State.texturelength = std::max(0.1f, State.texturelength);
		changed = true;
	}
	item_tooltip("How many metres of the surface one copy of the texture covers");
	if (renderTextureAngle(State.textureangle))
		changed = true;
	return changed;
}

bool RoadTool::renderJunctionKerb(junction_node::state &State)
{
	bool changed{false};
	ImGui::SeparatorText(STR_C("Corners"));
	if (ImGui::Checkbox(STR_C("Kerb around the corners"), &State.kerbs))
		changed = true;
	item_tooltip("A kerb runs around the corners between the roads, the way it runs along the edges of a road");
	if (State.kerbs)
	{
		ImGui::Indent();
		if (number_field(STR_C("Kerb width [m]"), State.kerbwidth, 0.05f, "%.2f"))
		{
			State.kerbwidth = std::clamp(State.kerbwidth, 0.05f, 2.0f);
			changed = true;
		}
		item_tooltip("Width of the kerb, in metres (0.05 to 2 m)");
		if (renderMaterial("Kerb material", State.kerbmaterial))
			changed = true;
		item_tooltip("The texture of the kerb; no texture: the kerb isn't drawn");
		if (State.side.type != road_node::side_type::sidewalk && number_field(STR_C("Kerb height [m]"), State.kerbheight, 0.01f, "%.2f"))
		{
			State.kerbheight = std::clamp(State.kerbheight, 0.0f, 1.0f);
			changed = true;
		}
		if (State.side.type != road_node::side_type::sidewalk)
			item_tooltip("How high the kerb stands over the surface, in metres (0 to 1 m)");
		ImGui::Unindent();
	}
	return changed;
}

bool RoadTool::renderJunctionSide(junction_node::state &State)
{
	bool changed{false};
	std::array const sidetypes{STR_C("no side"), STR_C("shoulder"), STR_C("sidewalk")};
	int type{side_choice(State.side.type)};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Beside the corners"), &type, sidetypes.data(), 3))
	{
		State.side.type = side_chosen(type);
		if (State.side.type != road_node::side_type::none && State.side.width <= 0.0f)
			State.side.width = 1.5f;
		changed = true;
	}
	item_tooltip("What lines the corners between the roads: a shoulder level with the surface and closed with a bank, or a sidewalk raised on a kerb");
	if (State.side.type != road_node::side_type::none)
	{
		ImGui::Indent();
		if (number_field(STR_C("Width [m]"), State.side.width, 0.25f, "%.2f"))
		{
			State.side.width = std::clamp(State.side.width, 0.1f, 20.0f);
			changed = true;
		}
		item_tooltip("Width of the shoulder or of the sidewalk around the corners, in metres (0.1 to 20 m)");
		if (renderMaterial("Material", State.side.material))
			changed = true;
		item_tooltip("The texture of the shoulder or of the sidewalk; no texture: it isn't drawn");
		if (State.side.material.empty() || State.side.material == "none")
			ImGui::TextDisabled("%s", STR_C("Pick a material to have the sides drawn"));
		if (junction_side_edge_layout(State))
			changed = true;
		ImGui::Unindent();
	}
	return changed;
}

// Changed: whether the layout shown was changed so far. returns: true if the banks were led to the ground, which takes the layout with it
bool RoadTool::renderJunctionBanks(junction_node &Junction, junction_node::state &State, bool &Changed)
{
	auto &tool{toolState};
	auto const banksopen{ImGui::CollapsingHeader(STR_C("Banks to the ground##banks"))};
	item_tooltip("Slopes from the corners of the junction to the ground, led there by the button inside");
	if (false == banksopen)
		return false;
	if (renderMaterial("Bank material", State.bankmaterial))
		Changed = true;
	item_tooltip("What the banks are covered with next to a sidewalk, a kerb or the bare edge.\nA bank of a shoulder is covered with the material of the shoulder");
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Bank slope 1:n"), &tool.bankgrade, 0.25f, 0.5f, "%.2f"))
		tool.bankgrade = std::clamp(tool.bankgrade, 0.25f, 10.0f);
	item_tooltip("n: metres across for a metre of height; 1.5 is a usual embankment");
	if (ImGui::Button(STR_C("Lead the banks to the ground")))
	{
		if (Changed)
			junctionApply(Junction, State);
		junctionBankToGround(Junction);
		return true;
	}
	item_tooltip("Looks for the ground past each corner, at both roads the corner runs between,\n"
	             "and sets the bank of the corner to reach it. Done for the roads too, the banks meet at the ends of the roads");
	auto banked{false};
	for (auto const &arm : State.arms)
		banked = banked || arm.bank.set;
	if (banked)
	{
		ImGui::SameLine();
		auto const removed{ImGui::Button(STR_C("Remove the banks"))};
		item_tooltip("Takes the banks of all the corners of the junction away; Ctrl+Z brings them back");
		if (removed)
		{
			for (auto &arm : State.arms)
				arm.bank = road_node::bank_data{};
			Changed = true;
		}
	}
	return false;
}

// where a road changes its lanes: what's between its two directions, if the roads keep them apart
bool RoadTool::renderJunctionMedian(junction_node::state &State)
{
	bool changed{false};
	ImGui::Separator();
	std::array const mediantypes{STR_C("nothing, the ground shows"), STR_C("surface closed to the traffic"), STR_C("island")};
	int median{median_choice(State.median)};
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::Combo(STR_C("Between the directions"), &median, mediantypes.data(), 3))
	{
		State.median = median_chosen(median);
		changed = true;
	}
	item_tooltip("Shows where a road which keeps its two directions apart meets this stretch:\n"
	             "what's between the directions is led on to the other road, where it closes or carries on");
	if (State.median == road_node::median_type::island && renderMaterial("Island material", State.medianmaterial))
		changed = true;
	if (State.median == road_node::median_type::island)
		item_tooltip("The texture the top of the island is covered with");
	return changed;
}

// draws controls for what a junction is like, and makes the changes as they're made
void RoadTool::renderJunctionLayout(junction_node &Junction)
{
	auto state{Junction.definition()};
	bool changed{false};

	if (state.arms.size() > 2 && junctionControlLayout(state))
		changed = true;
	if (junction_speed_layout(state))
		changed = true;

	// appearance
	if (renderJunctionSurface(state))
		changed = true;
	// what the corners between the roads are lined with
	if (renderJunctionKerb(state))
		changed = true;
	if (renderJunctionSide(state))
		changed = true;

	// banks leading from the corners to the ground
	if (renderJunctionBanks(Junction, state, changed))
		return;
	if (state.arms.size() == 2 && renderJunctionMedian(state))
		changed = true;

	// the roads
	if (junction_arms_layout(state))
		changed = true;
	if (changed)
		junctionApply(Junction, state);
}

RoadTool::RoadTool(editor_services &Services, editor_road_history &History) : services{Services}, history{History}
{
	toolState.settings.normalize();
	selectRoad(nullptr);
}

void RoadTool::Escape(bool const ToolToo)
{
	auto const &road{toolState};
	auto const next{editor_road::tool_after_escape(road.tool, road.chain || road.branchroad != nullptr || road.branchjunction != nullptr, road.lifting)};
	cancel();
	if (road.window && ToolToo)
		Choose(next);
}

void RoadTool::Release()
{
	toolState.held = false;
	dragEnd();
}

void RoadTool::cancel()
{
	auto &tool{toolState};
	// Esc in the middle of Alt+drag: the heights stay as they were
	tool.lifting = false;
	tool.chain = false;
	tool.branchroad = nullptr;
	tool.branchjunction = nullptr;
}

// a road being led from the point to build from to the cursor: where it goes to, and how it has to leave and to arrive
struct RoadTool::Lead
{
	explicit Lead(ToolState const &Tool) : tool{Tool} {}

	// works out where the road is led to. returns: false if it can't be led there, with the reason in plan.error
	bool arrive();
	// the same for a road led into the side of a road or into a junction, if there's one under the cursor
	bool arrive_at_side();
	// works out where the road starts. returns: false if it can't be led from there, with the reason in plan.error
	bool leave();
	// true if the junctions at both ends of the road would take the same piece of road
	bool junctions_shared() const;

	ToolState const &tool;
	road_node::state const &layout{tool.settings};
	Plan plan;
	// lanes of the road being built which lead to its far end, and the ones leading back from there
	int arriving{tool.reversed ? layout.backward : layout.forward};
	int leaving{tool.reversed ? layout.forward : layout.backward};
	float lanewidth{0.f};
	bool evenlanes{editor_road::lane_width(layout, 0.0, lanewidth)};
	char const *unevenlanes{STR_C("Lanes of the road being built differ in width, and a junction takes roads with lanes of the same width")};
	// where the road is led to
	glm::dvec3 target{tool.mouse + glm::dvec3{0.0, tool.offset, 0.0}};
	glm::dvec2 enddirection{0.0, 1.0};
	double endgrade{0.0};
	bool tied{false}; // the road has to arrive at the target in set direction, with set slope
	// where the road starts
	glm::dvec3 start{tool.point};
	glm::dvec2 direction{tool.direction};
	bool hasdirection{tool.hasdirection};
	double startgrade{tool.grade};
	bool hasgrade{tool.hasgrade};
};

bool RoadTool::Lead::arrive()
{
	// where the road is led to. a loose end of a road or an arm of a junction near the cursor comes first
	plan.snap = editor_road::find_end(tool.mouse, kSnapRadius);
	// the end the road is being drawn from isn't somewhere to lead it to
	if (plan.snap.valid() && glm::distance(plan.snap.position, tool.point) < 0.5)
		plan.snap = {};
	if (plan.snap.valid())
	{
		glm::dvec2 const outwards{plan.snap.outwards.x, plan.snap.outwards.z};
		if (glm::length(outwards) > 1e-6)
		{
			target = plan.snap.position;
			enddirection = -glm::normalize(outwards);
			endgrade = -plan.snap.outwards.y / glm::length(outwards);
			tied = true;
		}
		else
		{
			plan.snap = {};
		}
	}
	if (plan.snap.junction != nullptr || plan.snap.half != 0)
	{
		// the junction has its ways through made for a set of lanes at each arm; a single roadway of a road takes the lanes it has
		if (false == evenlanes || arriving != plan.snap.backward || leaving != plan.snap.forward || std::abs(lanewidth - plan.snap.width) > 0.01f)
		{
			plan.error = format(plan.snap.junction != nullptr ? STR_C("This arm of the junction takes a road with lanes: %d leading to it and %d away from it, %.2f m wide each") :
			                                                    STR_C("This roadway takes a road with lanes: %d leading to it and %d away from it, %.2f m wide each"),
			                    plan.snap.backward, plan.snap.forward, static_cast<double>(plan.snap.width));
			return false;
		}
	}
	else if (false == plan.snap.valid() && glm::distance(tool.mouse, tool.point) > kJoinClearance)
	{
		return arrive_at_side();
	}
	return true;
}

bool RoadTool::Lead::arrive_at_side()
{
	// then the side of a road, or a junction between its roads: the road is taken in with a junction made there, or with another arm of the one which is there
	auto *road{editor_road::nearest(tool.mouse, kSideMargin)};
	auto *junction{road == nullptr ? editor_road::nearest_junction(tool.mouse) : nullptr};
	if (road != nullptr && road == tool.branchroad)
		road = nullptr;
	if (junction != nullptr && junction == tool.branchjunction)
		junction = nullptr;
	if (road != nullptr || junction != nullptr)
	{
		if (false == evenlanes)
		{
			plan.error = unevenlanes;
			return false;
		}
		auto const t{road != nullptr ? editor_road::nearest_parameter(road->definition(), tool.mouse) : 0.0};
		auto const centre{road != nullptr ? road->definition().point(t) : junction->definition().centre};
		// seen from the junction the road comes from where it's being led from
		if (glm::dvec2 const from{tool.point.x - centre.x, tool.point.z - centre.z}; false == (road != nullptr ? editor_road::branch_from(*road, t, from, arriving, leaving, lanewidth, layout.surfacetype, plan.end, plan.error) :
		                                editor_road::branch_from(*junction, from, arriving, leaving, lanewidth, layout.surfacetype, plan.end, plan.error)))
			return false;
		plan.hasend = true;
		auto const &arm{plan.end.layout.arms[plan.end.arm]};
		target = arm.position;
		enddirection = -arm.direction;
		tied = true;
	}
	return true;
}

bool RoadTool::Lead::leave()
{
	if (tool.branchroad != nullptr || tool.branchjunction != nullptr)
	{
		// out of the side of a road, or out of a junction, in the direction of where it's led to
		if (false == evenlanes)
		{
			plan.error = unevenlanes;
			return false;
		}
		glm::dvec2 const away{target.x - tool.point.x, target.z - tool.point.z};
		if (glm::length(away) < 1.0)
		{
			plan.error = STR_C("Move the cursor to where the road is to go");
			return false;
		}
		// the axis of the road goes away from the junction, so the lanes going against it are the ones leading into the junction
		if (false == (tool.branchroad != nullptr ?
		                  editor_road::branch_from(*tool.branchroad, tool.branchat, away, layout.backward, layout.forward, lanewidth, layout.surfacetype, plan.start, plan.error) :
		                  editor_road::branch_from(*tool.branchjunction, away, layout.backward, layout.forward, lanewidth, layout.surfacetype, plan.start, plan.error)))
			return false;
		plan.hasstart = true;
		auto const &arm{plan.start.layout.arms[plan.start.arm]};
		start = arm.position;
		direction = arm.direction;
		hasdirection = true;
		startgrade = 0.0;
		hasgrade = true;
	}
	return true;
}

bool RoadTool::Lead::junctions_shared() const
{
	// the two junctions are laid out for the roads as they are now, which stops being true for the second once the first is made
	bool shared{plan.start.junction != nullptr && plan.start.junction == plan.end.junction};
	auto const touches = [](editor_road::branch const &Branch, road_node const *Road) {
		return std::ranges::any_of(Branch.changes, [Road](std::pair<road_node *, road_node::state> const &Change) { return Change.first == Road; }) ||
		       std::ranges::find(Branch.removed, Road) != Branch.removed.end();
	};
	for (auto const &[road, state] : plan.start.changes)
		shared = shared || touches(plan.end, road);
	for (auto const *road : plan.start.removed)
		shared = shared || touches(plan.end, road);
	return shared;
}

// works out what a click of the build tool would make with the cursor where it is
RoadTool::Plan RoadTool::planNext(bool const Fresh)
{
	Lead lead{toolState};
	auto &plan{lead.plan};
	if (false == lead.arrive() || false == lead.leave())
		return std::move(plan);
	if (plan.hasstart && plan.hasend && lead.junctions_shared())
	{
		plan.error = STR_C("The junctions at both ends would take the same piece of road; lead the road somewhere else first");
		return std::move(plan);
	}
	if (glm::distance(lead.start, lead.target) > kLongestStretch)
	{
		plan.error = STR_C("Too far from the last point");
		return std::move(plan);
	}
	plan.pieces = editor_road::plan(lead.start, lead.hasdirection ? &lead.direction : nullptr, lead.target, lead.tied ? &lead.enddirection : nullptr, Global.ctrlState, lead.layout.surfacetype,
	                                0.5 * std::max(lead.layout.span(0.0), lead.layout.span(1.0)), plan.error, Global.altState && false == Global.ctrlState);
	leadOverGround(plan.pieces, lead.hasgrade ? &lead.startgrade : nullptr, lead.tied ? &lead.endgrade : nullptr, Fresh);
	return std::move(plan);
}

namespace
{

// shorter pieces are called for if the ground shows through the road, or the road hangs over it.
// the pieces attached to something are let off, as they have to get to its height one way or another
// Ground: height of the ground under the ends of the pieces, then under the middle of each; Startattached, Endattached: whether the ends are attached.
// returns: true if the pieces are fine as they are
bool fits_ground(std::span<segment_data const> Pieces, std::span<double const> Ground, bool const Startattached, bool const Endattached)
{
	auto const count{Pieces.size()};
	for (std::size_t i = 0; i < count; ++i)
	{
		if ((i == 0 && Startattached) || (i + 1 == count && Endattached))
			continue;
		auto const over{path_point(Pieces[i], 0.5).y - Ground[count + 1 + i]};
		if (over < -kSunkTolerance || over > kRaisedTolerance)
			return false;
	}
	return true;
}

}

// gives the pieces laid out by the planner their heights: over the ground if the road is to follow it, with the slopes
// of the pieces matched where they meet, and with what the road is attached to
void RoadTool::leadOverGround(std::vector<segment_data> &Pieces, double const *Firstgrade, double const *Lastgrade, bool const Fresh) const
{
	auto const &tool{toolState};
	if (Pieces.empty())
		return;
	if (false == tool.follow)
	{
		// straight from a point to the next one, the way a ramp or a viaduct goes
		std::vector<double> heights;
		for (auto const &piece : Pieces)
			heights.emplace_back(piece.points[segment_data::point::start].y);
		heights.emplace_back(Pieces.back().points[segment_data::point::end].y);
		editor_road::profile(Pieces, heights, Firstgrade, Lastgrade);
		return;
	}
	auto const planned{Pieces};
	for (auto const step : kProfileSteps)
	{
		Pieces = editor_road::refine(planned, step);
		auto const count{Pieces.size()};
		// the ground is looked up where the pieces meet, and in the middle of each to see how the result fits it
		std::vector<glm::dvec3> points;
		points.reserve(2 * count + 1);
		for (auto const &piece : Pieces)
			points.emplace_back(piece.points[segment_data::point::start]);
		points.emplace_back(Pieces.back().points[segment_data::point::end]);
		for (auto const &piece : Pieces)
			points.emplace_back(path_point(piece, 0.5));
		// the planner leads the road between its ends, which are over the ground already
		for (auto &point : points)
			point.y -= tool.offset;
		auto ground{services.ground_heights(points, Fresh)};
		for (auto &height : ground)
			height += tool.offset;
		std::vector<double> heights(ground.begin(), ground.begin() + count + 1);
		// the ends are where they were put
		heights.front() = Pieces.front().points[segment_data::point::start].y;
		heights.back() = Pieces.back().points[segment_data::point::end].y;
		editor_road::profile(Pieces, heights, Firstgrade, Lastgrade);
		if (fits_ground(Pieces, ground, Firstgrade != nullptr, Lastgrade != nullptr))
			break;
	}
}

bool RoadTool::jointOnScreen(glm::dvec3 &Joint) const
{
	road_screen_projection const projection;
	auto const mouse{ImGui::GetIO().MousePos};
	glm::dvec3 const camera{Global.pCamera.Pos};
	// no farther than what is under the cursor and a bit beyond it (a point in a cutting, under an embankment), so nothing far
	// behind the ground or a model shown there is picked through it
	auto reach{kReach};
	if (GfxRenderer->Mouse_Hit())
		reach = std::min(reach, glm::length(GfxRenderer->Mouse_Position()) * 1.1 + 15.0);
	// the nearest on the screen, by whole pixels; of those as near, the one nearer to the camera
	auto best_pixels{std::numeric_limits<int>::max()};
	auto best_range{std::numeric_limits<double>::max()};
	bool found{false};
	editor_road::each_joint([&camera, &reach, &projection, &mouse, &best_pixels, &best_range, &Joint, &found](glm::dvec3 const &Point) {
		auto const cameraDistance{glm::distance(Point, camera)};
		ImVec2 screen;
		if (cameraDistance > reach || false == projection.project(Point, screen))
			return;
		auto const dx{screen.x - mouse.x};
		auto const dy{screen.y - mouse.y};
		auto const pixels{static_cast<int>(std::sqrt(dx * dx + dy * dy))};
		if (pixels > 12 || pixels > best_pixels || (pixels == best_pixels && cameraDistance >= best_range))
			return;
		best_pixels = pixels;
		best_range = cameraDistance;
		Joint = Point;
		found = true;
	});
	return found;
}

bool RoadTool::LiftStart()
{
	auto &tool{toolState};
	glm::dvec3 joint;
	if (tool.tool != 0 || false == jointOnScreen(joint))
		return false;
	if (auto const listed{std::ranges::find_if(tool.points, [&joint](glm::dvec3 const &Point) { return glm::distance(Point, joint) < 0.25; })}; listed == tool.points.end())
		tool.points.assign(1, joint);
	tool.selected = nullptr;
	tool.junction = nullptr;
	tool.marker = nullptr;
	auto const &io{ImGui::GetIO()};
	auto const height{std::max(1.0f, io.DisplaySize.y)};
	if (Global.EditorOrtho)
		tool.lift_scale = 2.0 * static_cast<double>(Global.EditorOrthoExtent) / height;
	else
		tool.lift_scale = glm::distance(joint, glm::dvec3{Global.pCamera.Pos}) * 2.0 * std::tan(glm::radians(Global.FieldOfView / Global.ZoomFactor) * 0.5) / height;
	tool.lift_mouse = io.MousePos.y;
	tool.lift_from.clear();
	for (auto const &point : tool.points)
		tool.lift_from.push_back(point.y);
	tool.lifting = true;
	tool.status = STR_C("Drag up or down, let go to set the heights. Ctrl while dragging: by centimetres");
	return true;
}

double RoadTool::liftOffset() const
{
	auto const &tool{toolState};
	auto offset{(tool.lift_mouse - ImGui::GetIO().MousePos.y) * tool.lift_scale};
	// with Ctrl it's slower, for the fine part
	if (Global.ctrlState)
		offset *= 0.1;
	return std::round(offset * 100.0) / 100.0;
}

void RoadTool::LiftFinish()
{
	auto &tool{toolState};
	if (false == tool.lifting)
		return;
	tool.lifting = false;
	auto const offset{liftOffset()};
	if (std::abs(offset) < 0.005 || tool.lift_from.size() != tool.points.size())
		return;
	std::vector<double> heights;
	for (auto const height : tool.lift_from)
		heights.push_back(height + offset);
	pointHeights(heights);
}

// a point where pieces meet or end was clicked with the select tool
void RoadTool::clickJoint(glm::dvec3 const &Joint)
{
	auto &tool{toolState};
	// a point where pieces meet or end. with Shift it's added to the selected ones, or taken out of them
	auto const listed{std::ranges::find_if(tool.points, [&Joint](glm::dvec3 const &Point) { return glm::distance(Point, Joint) < 0.25; })};
	if (false == Global.shiftState)
	{
		tool.points.assign(1, Joint);
		// held down it's dragged to another place; an arm of a junction stays where the junction has it
		if (tool.held && tool.dragpoints)
		{
			if (editor_road::arms_at(Joint).empty())
			{
				tool.dragging = true;
				tool.dragfrom = Joint;
			}
			else
			{
				tool.selected = nullptr;
				tool.junction = nullptr;
				tool.status = STR_C("An arm of a junction can't be dragged, move the junction instead");
				return;
			}
		}
	}
	else if (listed != tool.points.end())
		tool.points.erase(listed);
	else
		tool.points.emplace_back(Joint);
	tool.selected = nullptr;
	tool.junction = nullptr;
	tool.status = format(STR_C("Points selected: %d"), static_cast<int>(tool.points.size()));
}

// a click of the select tool
void RoadTool::clickSelect(glm::dvec3 const &Ground)
{
	auto &tool{toolState};
	if (auto *marker{editor_road::nearest_point(Ground, kMarkerRadius)}; marker != nullptr)
	{
		// a level crossing or a traffic point
		tool.points.clear();
		tool.junction = nullptr;
		selectRoad(nullptr);
		selectRoadpoint(marker);
		return;
	}
	tool.marker = nullptr;
	glm::dvec3 joint;
	// the point by the ground clicked first, then the piece or the junction under the cursor; the point nearest on the screen
	// only when there's none of them (a point under the terrain, in a cutting, can't be got near by the ground clicked)
	auto *under{editor_road::nearest(Ground, 1.5)};
	auto *junction_under{under == nullptr ? editor_road::nearest_junction(Ground) : nullptr};
	if (editor_road::nearest_joint(Ground, kPointRadius, joint) || (under == nullptr && junction_under == nullptr && jointOnScreen(joint)))
	{
		clickJoint(joint);
		return;
	}
	tool.points.clear();
	if (under == nullptr && junction_under == nullptr)
		tool.status = STR_C("No road here");
	selectRoad(under);
	selectJunction(junction_under);
}

// a road is started from a loose end of a road or from an arm of a junction, with the lanes these have. returns: false if it can't be
bool RoadTool::carryOn(editor_road::loose_end const &End, glm::dvec2 const &Outwards)
{
	// there's a road or a junction at the end, the caller has checked it
	if (false == End.valid())
		return false;
	auto &tool{toolState};
	// started from a loose end of a road it carries that road on, started from an arm of a junction it's the road the junction is made for there
	if (std::string reason; false == editor_road::can_join(End, &reason))
	{
		tool.status = format(STR_C("Can't build from here: %s"), STR(reason).c_str());
		return false;
	}
	tool.point = End.position;
	tool.direction = glm::normalize(Outwards);
	tool.hasdirection = true;
	tool.grade = End.outwards.y / glm::length(Outwards);
	tool.hasgrade = true;
	if (End.road != nullptr && End.half == 0)
	{
		// carried on from its start the road keeps the direction of its axis, so the lanes stay what they were
		tool.reversed = (false == End.atend);
		// with the lanes it has at that end
		tool.settings = End.road->definition().section(End.atend ? 1 : 0);
		// and it stays as wide as it is at that end, with its directions as far apart
		auto const scale{tool.settings.taper[End.atend ? 1 : 0]};
		tool.settings.taper = {scale, scale};
		auto const gap{tool.settings.median.width[End.atend ? 1 : 0]};
		tool.settings.median.width = {gap, gap};
		// the banks were made for the ground where they are
		tool.settings.banks = {};
		tool.status = format(STR_C("Carrying on \"%s\" with its layout"), End.road->name().c_str());
	}
	else
	{
		tool.reversed = false;
		if (End.road != nullptr)
		{
			// one of the roadways of a road which keeps its directions apart is carried on as a road of its own, which looks like the road it leaves
			tool.settings = End.road->definition();
			tool.settings.sides[End.half > 0 ? 0 : 1] = road_node::side_data{};
			tool.settings.banks = {};
			tool.settings.missing = {};
		}
		tool.settings.forward = End.forward;
		tool.settings.backward = End.backward;
		tool.settings.lanewidth = End.width;
		tool.settings.taper = {1.f, 1.f};
		tool.settings.median.width = {0.f, 0.f};
		tool.settings.lanes.clear();
		tool.settings.changes.clear();
		tool.settings.normalize();
		tool.status = (End.junction != nullptr ? format(STR_C("Leading a road out of \"%s\", with the lanes the junction has there"), End.junction->name().c_str()) :
		                                         format(STR_C("Carrying on one of the roadways of \"%s\" as a one-way road"), End.road->name().c_str()));
	}
	selectRoad(nullptr);
	return true;
}

// a road is started from the side of a road, from a junction, or from the ground. returns: false if it can't be
bool RoadTool::startOff(glm::dvec3 const &Ground)
{
	auto &tool{toolState};
	tool.hasdirection = false;
	tool.hasgrade = false;
	tool.reversed = false;
	tool.settings.taper = {1.f, 1.f};
	if (auto *road{editor_road::nearest(Ground, kSideMargin)}; road != nullptr)
	{
		// started from the side of a road it leaves that road at a junction, made along with its first piece
		tool.branchroad = road;
		tool.branchat = editor_road::nearest_parameter(road->definition(), Ground);
		tool.point = road->definition().point(tool.branchat);
		tool.status = format(STR_C("Leading a road out of the side of \"%s\": click where it goes"), road->name().c_str());
	}
	else if (auto *junction{editor_road::nearest_junction(Ground)}; junction != nullptr)
	{
		// started from a junction it's another road of that junction
		if (junction->definition().arms.size() >= 4)
		{
			tool.status = format(STR_C("\"%s\" has four roads already"), junction->name().c_str());
			return false;
		}
		tool.branchjunction = junction;
		tool.point = junction->definition().centre;
		tool.status = format(STR_C("Leading another road out of \"%s\": click where it goes"), junction->name().c_str());
	}
	else
	{
		tool.point = Ground + glm::dvec3{0.0, tool.offset, 0.0};
		tool.status = STR_C("Start set: click the next points, Esc finishes");
	}
	return true;
}

// first click sets where the road starts
void RoadTool::clickStart(glm::dvec3 const &Ground)
{
	auto &tool{toolState};
	tool.branchroad = nullptr;
	tool.branchjunction = nullptr;
	tool.selected = nullptr;
	tool.junction = nullptr;
	tool.points.clear();
	auto const end{editor_road::find_end(Ground, kSnapRadius)};
	if (glm::dvec2 const outwards{end.outwards.x, end.outwards.z}; end.valid() && glm::length(outwards) > 1e-6)
	{
		if (false == carryOn(end, outwards))
			return;
	}
	else if (false == startOff(Ground))
	{
		return;
	}
	tool.chain = true;
}

namespace
{

// lays the pieces of a road the other way round
void turn_round(std::vector<segment_data> &Pieces)
{
	for (auto &piece : Pieces)
	{
		std::swap(piece.points[segment_data::point::start], piece.points[segment_data::point::end]);
		std::swap(piece.points[segment_data::point::control1], piece.points[segment_data::point::control2]);
	}
	std::ranges::reverse(Pieces);
}

// makes the junction a road starts or ends with, with specified speed limit if it's a new one
void make_junction(editor_road::branch &Branch, float const Speed, junction_node::traffic_control const Control, editor_road::record &Record)
{
	if (Branch.junction == nullptr)
	{
		Branch.layout.velocity = Speed;
		// without signs the right of way stays as the junction got it, which on a roundabout belongs to the traffic going around
		if (Control != junction_node::traffic_control::none)
			editor_road::regulate(Branch.layout, Control);
	}
	editor_road::carry_out(Branch, Record);
}

// definitions of the pieces about to be built with specified layout
std::vector<road_node::state> spread_layout(std::span<segment_data const> Pieces, road_node::state const &Settings)
{
	std::vector<road_node::state> states;
	// what changes from the start of a piece to its end is spread over the whole stretch being built,
	// so the pieces don't each go through all of it
	std::vector stations{0.0};
	for (auto const &piece : Pieces)
		stations.emplace_back(stations.back() + editor_road::planar_length(piece));
	auto const along = [&stations](std::size_t const Index) {
		auto const fraction{stations.back() > 0.0 ? stations[Index] / stations.back() : 0.0};
		return static_cast<float>(fraction * fraction * (3.0 - 2.0 * fraction));
	};
	for (std::size_t index = 0; index < Pieces.size(); ++index)
	{
		auto state{Settings};
		state.axis = Pieces[index];
		state.missing = {};
		// barriers are put along a road which is there; the ones of the piece the layout was taken from stay with that piece
		state.barriers.clear();
		state.busbays.clear();
		state.bridges.clear();
		auto const from{along(index)};
		auto const to{along(index + 1)};
		auto const &median{Settings.median};
		state.median.width = {glm::mix(median.width[0], median.width[1], from), glm::mix(median.width[0], median.width[1], to)};
		// an island is rounded where the stretch starts and ends
		state.median.round = {index == 0 ? median.round[0] : 0.f, index + 1 == Pieces.size() ? median.round[1] : 0.f};
		for (std::size_t side = 0; side < state.banks.size(); ++side)
		{
			auto const &bank{Settings.banks[side]};
			state.banks[side].width = {glm::mix(bank.width[0], bank.width[1], from), glm::mix(bank.width[0], bank.width[1], to)};
			state.banks[side].drop = {glm::mix(bank.drop[0], bank.drop[1], from), glm::mix(bank.drop[0], bank.drop[1], to)};
		}
		states.emplace_back(state);
	}
	return states;
}

// what's told about a road led to a loose end, or into the side of a road or a junction
std::string joined_status(editor_road::loose_end const &Snap, editor_road::branch const &End)
{
	if (Snap.valid())
		return format(STR_C("Joined with \"%s\", Ctrl+Z takes it back"), (Snap.road != nullptr ? Snap.road->name() : Snap.junction->name()).c_str());
	if (End.junction != nullptr)
		return format(STR_C("Led into \"%s\" as another of its roads, Ctrl+Z takes it back"), End.junction->name().c_str());
	return std::string{STR_C("Led into the side of the road, with a junction made there, Ctrl+Z takes it back")};
}

}

// a click which leads the road being built to the cursor
void RoadTool::clickBuild()
{
	auto &tool{toolState};
	std::string reason;
	auto plan{planNext(true)};
	if (plan.pieces.empty())
	{
		tool.status = format(STR_C("Can't build this: %s"), STR(plan.error).c_str());
		return;
	}
	if (plan.snap.valid() && false == editor_road::can_join(plan.snap, &reason))
	{
		tool.status = format(STR_C("Can't join here: %s"), STR(reason).c_str());
		return;
	}
	auto pieces{plan.pieces};
	// where the next piece is going to carry on from
	auto const &last{pieces.back()};
	auto const endpoint{last.points[segment_data::point::end]};
	auto const tangent{last.points[segment_data::point::control2] != glm::dvec3{0.0} ? -last.points[segment_data::point::control2] : last.points[segment_data::point::end] - last.points[segment_data::point::start]};
	auto const grade{editor_road::end_grade(last)};
	if (tool.reversed)
		turn_round(pieces);
	// the junctions the road starts or ends with are made first, so the road finds them when it's made
	editor_road::record record;
	if (plan.hasstart)
		make_junction(plan.start, tool.crossingspeed, tool.crossingcontrol, record);
	if (plan.hasend)
		make_junction(plan.end, tool.crossingspeed, tool.crossingcontrol, record);
	auto const created{editor_road::create(spread_layout(pieces, tool.settings))};
	record.roads_created.insert(record.roads_created.end(), created.begin(), created.end());
	editor_road::slow_attached(record);
	history.push_road_snapshot(std::move(record));
	tool.branchroad = nullptr;
	tool.branchjunction = nullptr;
	if (created.empty())
	{
		tool.chain = false;
		tool.status = STR_C("The road wasn't created");
		return;
	}
	if (plan.snap.valid() || plan.hasend)
	{
		tool.chain = false;
		tool.status = joined_status(plan.snap, plan.end);
		return;
	}
	glm::dvec2 const planar{tangent.x, tangent.z};
	tool.point = endpoint;
	if (glm::length(planar) > 1e-6)
	{
		tool.direction = glm::normalize(planar);
		tool.hasdirection = true;
	}
	tool.grade = grade;
	tool.hasgrade = true;
	tool.status = format(STR_C("Pieces added: %d"), static_cast<int>(created.size()));
	if (plan.hasstart)
		tool.status += (plan.start.junction != nullptr ? STR_C(", as another road of the junction") : STR_C(", with a junction where the road leaves"));
	tool.status += STR_C(", Ctrl+Z takes them back");
}

void RoadTool::Click()
{
	auto &tool{toolState};
	glm::dvec3 const camera{Global.pCamera.Pos};
	glm::dvec3 const ground{camera + GfxRenderer->Mouse_Position()};
	if (glm::distance(ground, camera) > kReach)
	{
		tool.status = STR_C("The click didn't land on anything near enough");
		return;
	}
	ClickAt(ground);
}

void RoadTool::ClickAt(glm::dvec3 const &Ground)
{
	auto &tool{toolState};
	tool.mouse = Ground;
	if (tool.tool == 2)
	{
		roadpointPlace();
		return;
	}
	if (tool.tool == 0)
	{
		clickSelect(Ground);
		return;
	}

	if (std::string reason; false == editor_road::available(&reason))
	{
		tool.status = STR(reason);
		return;
	}
	if (tool.ring)
	{
		makeRoundabout(Ground);
		return;
	}
	if (false == tool.chain)
	{
		clickStart(Ground);
		return;
	}
	clickBuild();
}

void RoadTool::applySettings()
{
	auto &tool{toolState};
	if (tool.selected == nullptr)
		return;
	tool.settings.normalize();
	// other lanes at the end are something the selected piece has for itself; the rest of the road keeps the lanes it has
	auto const pieces{tool.whole && false == tool.settings.changing() ? editor_road::chain(*tool.selected) : std::vector<road_node *>{tool.selected}};
	editor_road::record record;
	std::vector<std::pair<road_node *, road_node::state>> changes;
	// the other pieces get what was changed, not the whole layout of the selected one: a road needn't be the same all the way
	auto const before{tool.selected->definition()};
	// the barriers of a piece are changed on their own, see barriersApply()
	tool.settings.barriers = before.barriers;
	// and so are its bays for the buses and its bridges, see busbaysApply() and bridgesEdit()
	tool.settings.busbays = before.busbays;
	tool.settings.bridges = before.bridges;
	for (auto *road : pieces)
	{
		if (std::string reason; false == editor_road::can_edit(*road, &reason))
		{
			// what the window shows goes back to what the road is like
			selectRoad(tool.selected);
			tool.status = cannot_change(road->name(), reason);
			return;
		}
		auto state{road == tool.selected ? tool.settings : road_layout::carried_over(before, tool.settings, road->definition())};
		state.axis = road->definition().axis;
		// how wide the road is at its points is set at these points, for each piece on its own
		state.taper = road->definition().taper;
		record.roads.emplace_back(road, road->definition());
		changes.emplace_back(road, state);
	}
	editor_road::apply(changes);
	// what's next to the changed pieces is fitted to them: junctions take the lanes they have now, the pieces of the road
	// which stay as they were get wider or narrower towards them, or give up their ends for the lanes to change
	std::string notes;
	for (auto const *road : pieces)
		editor_road::settle(*road, record, notes);
	auto const fitted{record.roads.size() + record.roads_removed.size() + record.junctions.size() + record.junctions_created.size() - pieces.size()};
	history.push_road_snapshot(std::move(record));
	tool.settings = tool.selected->definition();
	tool.status = (pieces.size() == 1 ? std::string{STR_C("Changed, Ctrl+Z takes it back")} : format(STR_C("Pieces changed: %d, Ctrl+Z takes it back"), static_cast<int>(pieces.size())));
	if (fitted > 0)
		tool.status += std::string{". "} + STR_C("What's next to it was fitted to it");
	if (false == notes.empty())
		tool.status += ". " + notes;
}

bool RoadTool::Delete()
{
	auto &tool{toolState};
	if (false == tool.window)
		return false;
	std::string reason;
	editor_road::record record;
	if (tool.marker != nullptr)
	{
		auto *point{tool.marker};
		if (false == editor_road::can_edit(*point, &reason))
		{
			tool.status = format(STR_C("Can't delete: %s"), STR(reason).c_str());
			return true;
		}
		editor_road::remove(std::vector<roadpoint_node *>{point});
		record.points_removed.emplace_back(point);
		history.push_road_snapshot(std::move(record));
		tool.marker = nullptr;
		tool.status = format(STR_C("\"%s\" deleted, Ctrl+Z brings it back"), point->name().c_str());
		return true;
	}
	if (false == tool.points.empty())
		return pointsDelete();
	if (tool.selected == nullptr && tool.junction == nullptr)
		return false;
	if (tool.junction != nullptr)
	{
		auto *junction{tool.junction};
		if (false == editor_road::can_edit(*junction, &reason))
		{
			tool.status = format(STR_C("Can't delete: %s"), STR(reason).c_str());
			return true;
		}
		editor_road::remove(std::vector<junction_node *>{junction});
		record.junctions_removed.emplace_back(junction);
		history.push_road_snapshot(std::move(record));
		tool.junction = nullptr;
		tool.status = format(STR_C("\"%s\" deleted, Ctrl+Z brings it back"), junction->name().c_str());
		return true;
	}
	auto *road{tool.selected};
	if (false == editor_road::can_edit(*road, &reason))
	{
		tool.status = format(STR_C("Can't delete: %s"), STR(reason).c_str());
		return true;
	}
	// the shelters of its bays go with it, in the same step
	auto const &bays{road->definition().busbays};
	auto const before{services.history_room(bays.size() + 1)};
	editor_road::remove(std::vector<road_node *>{road});
	record.roads_removed.emplace_back(road);
	history.push_road_snapshot(std::move(record));
	auto locked{false};
	for (auto const &bay : bays)
	{
		auto *model{busbayModel(bay)};
		if (model == nullptr)
			continue;
		if (scene::Layers.editable(model))
			services.delete_model(model, false);
		else
			locked = true;
	}
	services.history_join_since(before);
	tool.selected = nullptr;
	tool.status = format(locked ? STR_C("\"%s\" deleted, but a shelter of its bus bays is on a locked layer and stays") : STR_C("\"%s\" deleted, Ctrl+Z brings it back"), road->name().c_str());
	return true;
}

// puts a roundabout around specified point
void RoadTool::makeRoundabout(glm::dvec3 const &Ground)
{
	auto &tool{toolState};
	if (std::string reason; false == editor_road::available(&reason))
	{
		tool.status = STR(reason);
		return;
	}
	auto const states{editor_road::roundabout(Ground + glm::dvec3{0.0, tool.offset, 0.0}, tool.ringradius, tool.settings, tool.island)};
	if (states.empty())
	{
		tool.status = STR_C("The roundabout is too small for its lanes: give it a larger radius");
		return;
	}
	for (auto const &state : states)
	{
		for (auto const t : {0.0, 0.5})
		{
			if (editor_road::nearest(state.point(t), 0.0) != nullptr || editor_road::nearest_junction(state.point(t)) != nullptr)
			{
				tool.status = STR_C("There's a road in the way. Make the roundabout next to it, then lead the road into its side");
				return;
			}
		}
	}
	auto const created{editor_road::create(states)};
	if (created.empty())
	{
		tool.status = STR_C("The roundabout wasn't created");
		return;
	}
	editor_road::record record;
	record.roads_created = created;
	history.push_road_snapshot(std::move(record));
	tool.status = STR_C("Roundabout made, Ctrl+Z takes it back. Untick Roundabout and lead roads out of its side, or into it: the traffic joining it gives way to the traffic going around");
}

// how far from specified point, and how far down, a slope of the grade set for the banks gets to the ground
std::pair<float, float> RoadTool::bankReach(glm::dvec3 const &Edge, glm::dvec3 const &Outwards) const
{
	auto const grade{std::clamp(static_cast<double>(toolState.bankgrade), 0.25, 10.0)};
	auto const steps{static_cast<int>(kBankReach / kBankStep)};
	// the ground further and further from the edge, without the roads themselves
	std::vector<glm::dvec3> probes;
	for (int step = 1; step <= steps; ++step)
		probes.emplace_back(Edge + Outwards * (step * kBankStep));
	auto const ground{services.ground_heights(probes, true)};
	// the bank ends where a slope of the set grade, going down or up, gets to the ground
	auto const rising{ground.front() > Edge.y};
	auto width{kBankReach};
	auto drop{Edge.y - ground.back()};
	for (int step = 1; step <= steps; ++step)
	{
		auto const reach{step * kBankStep};
		if (auto const height{ground[step - 1]}; rising ? height <= Edge.y + reach / grade : height >= Edge.y - reach / grade)
		{
			width = reach;
			drop = Edge.y - height;
			break;
		}
	}
	return {static_cast<float>(width), static_cast<float>(drop)};
}

// leads the banks of the corners of a junction to the ground beside it
void RoadTool::junctionBankToGround(junction_node &Junction)
{
	auto state{Junction.definition()};
	auto const order{state.arm_order()};
	auto const sided{state.side.type != road_node::side_type::none && state.side.width > 0.f};
	// where the banks start: past the kerb and whatever lines the corners
	auto const lining{(state.kerbs ? state.kerbwidth : 0.f) + (sided ? state.side.width : 0.f)};
	auto const raised{sided && state.side.type == road_node::side_type::sidewalk ? state.kerbheight : 0.f};
	for (std::size_t idx = 0; idx < order.size(); ++idx)
	{
		// a corner starts at the left edge of a road, seen from the junction, and ends at the right edge of the next one
		auto &arm{state.arms[order[idx]]};
		auto const &next{state.arms[order[(idx + 1) % order.size()]]};
		std::array<glm::dvec3, 2> const outwards{glm::dvec3{arm.direction.y, 0.0, -arm.direction.x}, -glm::dvec3{next.direction.y, 0.0, -next.direction.x}};
		std::array<glm::dvec3, 2> const edges{arm.position + outwards[0] * (0.5 * state.arm_width(order[idx]) + lining) + glm::dvec3{0.0, raised, 0.0},
		                          next.position + outwards[1] * (0.5 * state.arm_width(order[(idx + 1) % order.size()]) + lining) + glm::dvec3{0.0, raised, 0.0}};
		arm.bank.set = true;
		for (int end = 0; end < 2; ++end)
		{
			auto const [width, drop]{bankReach(edges[end], outwards[end])};
			arm.bank.width[end] = width;
			arm.bank.drop[end] = drop;
		}
	}
	junctionApply(Junction, state);
	auto &tool{toolState};
	if (tool.status == STR_C("Changed, Ctrl+Z takes it back"))
	{
		tool.status = STR_C("Banks of the junction led to the ground, Ctrl+Z takes it back");
		if ((false == sided || state.side.type != road_node::side_type::shoulder) && (state.bankmaterial.empty() || state.bankmaterial == "none"))
			tool.status += std::string{". "} + STR_C("Pick a bank material to have them drawn");
	}
}

// leads the banks of a side (0: left, 1: right) of a piece with specified layout to the ground beside it
void RoadTool::bankSide(road_node::state &State, int const Side, std::vector<road_busbay::span> const &Bays) const
{
	auto const &data{State.sides[Side]};
	auto const sided{data.type != road_node::side_type::none && data.width > 0.f};
	for (int end = 0; end < 2; ++end)
	{
		auto const t{static_cast<double>(end)};
		// where the bank starts: past the roadway, a bay for the buses there, the kerb and whatever lies beside it
		auto const tangent{State.tangent(t)};
		glm::dvec3 across{tangent.z, 0.0, -tangent.x};
		if (glm::length(across) < 1e-9)
			continue;
		across = glm::normalize(across) * (Side == 0 ? 1.0 : -1.0);
		auto edge{State.point(t) + across * (0.5 * State.span(t) + road_busbay::push(Bays, Side == 0, end == 0 ? 0.0 : State.length()) + (State.kerbs[Side] ? State.kerbwidth : 0.f) + (sided ? data.width : 0.f))};
		if (sided && data.type == road_node::side_type::sidewalk)
			edge.y += State.kerbheight;
		auto const [width, drop]{bankReach(edge, across)};
		State.banks[Side].set = true;
		State.banks[Side].width[end] = width;
		State.banks[Side].drop[end] = drop;
	}
}

// leads the banks of the selected piece, or of the whole road, to the ground beside it
void RoadTool::bankToGround()
{
	auto &tool{toolState};
	if (tool.selected == nullptr)
		return;
	auto const pieces{tool.whole ? editor_road::chain(*tool.selected) : std::vector<road_node *>{tool.selected}};
	std::string reason;
	for (auto const *road : pieces)
	{
		if (false == editor_road::can_edit(*road, &reason))
		{
			tool.status = cannot_change(road->name(), reason);
			return;
		}
	}
	std::vector<std::pair<road_node *, road_node::state>> changes;
	for (auto *road : pieces)
	{
		auto state{road->definition()};
		auto const bays{road->bays()};
		for (int side = 0; side < 2; ++side)
			bankSide(state, side, bays);
		changes.emplace_back(road, state);
	}
	editor_road::record record;
	for (auto const &[road, state] : changes)
		record.roads.emplace_back(road, road->definition());
	editor_road::apply(changes);
	history.push_road_snapshot(std::move(record));
	selectRoad(tool.selected);
	tool.status = format(STR_C("Banks led to the ground, pieces: %d, Ctrl+Z takes it back"), static_cast<int>(changes.size()));
	auto const &layout{tool.selected->definition()};
	if ((layout.sides[0].type != road_node::side_type::shoulder || layout.sides[1].type != road_node::side_type::shoulder) && (layout.bankmaterial.empty() || layout.bankmaterial == "none"))
		tool.status += std::string{". "} + STR_C("Pick a bank material to have them drawn where the road has no shoulder");
}

// takes the selected points out of their roads
bool RoadTool::pointsDelete()
{
	auto &tool{toolState};
	editor_road::record record;
	std::string notes;
	int taken{0};
	for (auto const &point : tool.points)
	{
		std::string error;
		if (editor_road::dissolve(point, record, error))
			++taken;
		else if (auto const note{". " + format(STR_C("A point was left: %s"), STR(error).c_str())}; notes.find(note) == std::string::npos)
			notes += note;
	}
	history.push_road_snapshot(std::move(record));
	// the points which stayed are still selected, so it's clear which ones these are
	std::erase_if(tool.points, [](glm::dvec3 const &Point) { return editor_road::ends_at(Point).empty(); });
	if (taken == 0)
		tool.status = STR_C("Nothing deleted");
	else if (taken == 1)
		tool.status = STR_C("Point deleted, Ctrl+Z brings it back");
	else
		tool.status = format(STR_C("Points deleted: %d, Ctrl+Z brings them back"), taken);
	tool.status += notes;
	return true;
}

bool RoadTool::Split()
{
	auto &tool{toolState};
	if (false == tool.window || tool.selected == nullptr)
		return false;
	auto *road{tool.selected};
	if (std::string reason; false == editor_road::can_edit(*road, &reason))
	{
		tool.status = format(STR_C("Can't split: %s"), STR(reason).c_str());
		return true;
	}
	if (road->definition().changing())
	{
		tool.status = STR_C("Can't split a piece which gains or loses lanes; give it the same lanes at both ends first");
		return true;
	}
	editor_road::record record;
	record.roads.emplace_back(road, road->definition());
	auto *created{editor_road::split(*road, editor_road::nearest_parameter(road->definition(), tool.mouse))};
	if (created == nullptr)
	{
		tool.status = STR_C("Can't split this close to the end");
		return true;
	}
	record.roads_created.emplace_back(created);
	history.push_road_snapshot(std::move(record));
	selectRoad(road);
	tool.status = format(STR_C("Split in two: \"%s\" and \"%s\", Ctrl+Z takes it back. Click the point between them to set the width or the height of the road there"), road->name().c_str(),
	                     created->name().c_str());
	return true;
}

// the left button let go: a dragged point is put where the cursor is
void RoadTool::dragEnd()
{
	auto &tool{toolState};
	if (false == tool.dragging)
		return;
	tool.dragging = false;
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto const mouse{camera + GfxRenderer->Mouse_Position()};
	if (glm::distance(mouse, camera) > kReach)
	{
		tool.status = STR_C("The point stays where it was, the cursor isn't over anything near enough");
		return;
	}
	auto const target{drag_target(tool.dragfrom, mouse)};
	if (glm::distance(target, tool.dragfrom) < kDragMinimum)
		return; // a click, not a drag
	if (pointsApply(drag_changes(tool.dragfrom, target), {}))
		tool.points.assign(1, target);
}

// makes the changes gathered for the selected points. returns: true if they were made
bool RoadTool::pointsApply(std::vector<std::pair<road_node *, road_node::state>> const &Changes, std::vector<std::pair<junction_node *, junction_node::state>> const &Junctions)
{
	auto &tool{toolState};
	if (Changes.empty() && Junctions.empty())
	{
		tool.status = STR_C("There's nothing to change at the selected points");
		return false;
	}
	editor_road::record record;
	std::string reason;
	for (auto const &[road, state] : Changes)
	{
		if (false == editor_road::can_edit(*road, &reason))
		{
			tool.status = cannot_change(road->name(), reason);
			return false;
		}
		record.roads.emplace_back(road, road->definition());
	}
	for (auto const &[junction, state] : Junctions)
	{
		if (false == editor_road::can_edit(*junction, &reason))
		{
			tool.status = cannot_change(junction->name(), reason);
			return false;
		}
		record.junctions.emplace_back(junction, junction->definition());
	}
	editor_road::apply(Changes);
	editor_road::apply(Junctions);
	// junctions the changed pieces lead to are made for the roads as they are now
	std::string notes;
	for (auto const &[road, state] : Changes)
		editor_road::settle(*road, record, notes);
	history.push_road_snapshot(std::move(record));
	tool.status = format(STR_C("Pieces changed: %d, Ctrl+Z takes it back"), static_cast<int>(Changes.size()));
	if (false == notes.empty())
		tool.status += ". " + notes;
	return true;
}

void RoadTool::pointWidth(float const Width)
{
	// the pieces on both sides of a point get to that width there, and from there go back to their own along their length
	auto const changes{point_changes(toolState.points, [Width](road_node::state &State, bool const Atend, std::size_t const) {
		if (auto const width{State.width(Atend ? 1 : 0)}; width > 0.0)
			State.taper[Atend ? 1 : 0] = std::clamp(static_cast<float>(Width / width), 0.25f, 4.f);
	})};
	pointsApply(changes, {});
}

// Heights: one for each of the selected points
void RoadTool::pointHeights(std::vector<double> const &Heights)
{
	auto &tool{toolState};
	if (Heights.size() != tool.points.size())
		return;
	// the control points are kept relative to the ends, so the slopes the pieces have at a point stay what they are
	auto const changes{point_changes(tool.points, [&Heights](road_node::state &State, bool const Atend, std::size_t const Point) { State.axis.points[Atend ? segment_data::point::end : segment_data::point::start].y = Heights[Point]; })};
	// an arm of a junction goes up or down with the end of the road it's made for
	std::vector<std::pair<junction_node *, junction_node::state>> junctions;
	for (std::size_t index = 0; index < tool.points.size(); ++index)
	{
		for (auto const &[junction, arm] : editor_road::arms_at(tool.points[index]))
		{
			auto entry{std::ranges::find_if(junctions, [wanted = junction](std::pair<junction_node *, junction_node::state> const &Listed) { return Listed.first == wanted; })};
			if (entry == junctions.end())
			{
				junctions.emplace_back(junction, junction->definition());
				entry = std::prev(junctions.end());
			}
			entry->second.arms[arm].position.y = Heights[index];
		}
	}
	if (false == pointsApply(changes, junctions))
		return;
	// the selection follows what it's made of
	for (std::size_t index = 0; index < tool.points.size(); ++index)
		tool.points[index].y = Heights[index];
}

namespace
{

// the roll, % of the width, a bend calls for. Velocity: speed limit of the road, none if it isn't positive; Radius, Side: as axis_bend() gives them
double bend_roll(float const Velocity, double const Radius, int const Side)
{
	// what the bend calls for at the speed of the road, less what the tyres hold by themselves; one way at least 2 % on
	// a bend, as for the water to run off, at most 7 %; on a straight none
	auto const speed{Velocity > 0.f ? static_cast<double>(Velocity) : 60.0};
	auto const grip{std::clamp(0.19 - 0.0008 * speed, 0.08, 0.16)};
	return Side == 0 || Radius > 5000.0 ? 0.0 : std::clamp(100.0 * (speed * speed / (127.0 * Radius) - grip), 2.0, 7.0);
}

// sets the roll, degrees, of the pieces at the point they meet at. Along: the way it's told for
void roll_ends(std::span<editor_road::piece_end const> Ends, glm::dvec3 const &Along, double const Roll, std::vector<std::pair<road_node *, road_node::state>> &Changes)
{
	for (auto const &end : Ends)
	{
		auto entry{std::ranges::find_if(Changes, [&end](std::pair<road_node *, road_node::state> const &Listed) { return Listed.first == end.road; })};
		if (entry == Changes.end())
		{
			Changes.emplace_back(end.road, end.road->definition());
			entry = std::prev(Changes.end());
		}
		// a piece laid the other way round has the sides swapped
		auto const direction{path_direction(end.road->definition().axis, end.atend ? 1.0 : 0.0)};
		auto const same{glm::dot(glm::dvec2{direction.x, direction.z}, glm::dvec2{Along.x, Along.z}) >= 0.0};
		entry->second.axis.rolls[end.atend ? 1 : 0] = static_cast<float>(same ? Roll : -Roll);
	}
}

}

void RoadTool::pointRoll(double const Percent, bool const Auto)
{
	auto &tool{toolState};
	std::vector<std::pair<road_node *, road_node::state>> changes;
	std::size_t refused{0};
	for (auto const &point : tool.points)
	{
		// a junction is level across: the roads are led into it level
		if (false == editor_road::arms_at(point).empty())
		{
			++refused;
			continue;
		}
		auto const ends{editor_road::ends_at(point)};
		if (ends.empty())
			continue;
		// the first piece at the point says which way is along, and which side the bend goes to
		auto const &first{ends.front().road->definition()};
		auto const t0{ends.front().atend ? 1.0 : 0.0};
		auto const along{path_direction(first.axis, t0)};
		auto const [radius, side]{axis_bend(first.axis, t0)};
		double percent{Percent};
		if (Auto)
			percent = bend_roll(first.velocity, radius, side);
		// positive roll lowers the right side going along the axis
		auto const roll{glm::degrees(std::atan(percent / 100.0)) * (side < 0 ? -1.0 : 1.0)};
		roll_ends(ends, along, roll, changes);
	}
	if (changes.empty())
	{
		tool.status = refused > 0 ? STR_C("A road is led into a junction level across: there's no roll where it meets one") : STR_C("There's nothing to change at the selected points");
		return;
	}
	if (pointsApply(changes, {}) && refused > 0)
		tool.status += std::string{". "} + STR_C("A road is led into a junction level across: there's no roll where it meets one");
}

std::string RoadTool::BusPathsInUse(editor_road::record const &Record)
{
	if (false == Record.look_only)
		return {};
	for (auto const &[road, state] : Record.roads)
	{
		if (std::string reason; editor_road::moves_bus_paths(*road, state) && false == editor_road::can_edit(*road, &reason))
			return cannot_change(road->name(), reason);
	}
	return {};
}

editor_road::record RoadTool::Restore(editor_road::record const &Record, bool const Undo)
{
	// what the roads are like now is what the opposite operation brings back
	auto opposite{Record};
	for (auto &[entryFirst, entrySecond] : opposite.roads)
		entrySecond = entryFirst->definition();
	for (auto &[entryFirst, entrySecond] : opposite.junctions)
		entrySecond = entryFirst->definition();
	for (auto &[entryFirst, entrySecond] : opposite.points)
		entrySecond = entryFirst->definition();

	// things are taken out before the rest is changed and put in after it, so nothing gets joined with what's on its way out
	if (Undo)
	{
		editor_road::remove(Record.roads_created);
		editor_road::remove(Record.junctions_created);
		editor_road::remove(Record.points_created);
	}
	else
	{
		editor_road::remove(Record.roads_removed);
		editor_road::remove(Record.junctions_removed);
		editor_road::remove(Record.points_removed);
	}
	// a change of what stands along the roads goes back the way it was made, with the lanes left alone but where the ways of the buses change
	if (Record.look_only)
		editor_road::apply_look(Record.roads);
	else
		editor_road::apply(Record.roads);
	editor_road::apply(Record.junctions);
	editor_road::apply(Record.points);
	if (Undo)
	{
		editor_road::revive(Record.roads_removed);
		editor_road::revive(Record.junctions_removed);
		editor_road::revive(Record.points_removed);
	}
	else
	{
		editor_road::revive(Record.roads_created);
		editor_road::revive(Record.junctions_created);
		editor_road::revive(Record.points_created);
	}

	auto &tool{toolState};
	cancel();
	if (tool.selected != nullptr)
		selectRoad(tool.selected->m_editorremoved ? nullptr : tool.selected);
	if (tool.junction != nullptr)
		selectJunction(tool.junction->m_editorremoved ? nullptr : tool.junction);
	if (tool.marker != nullptr && tool.marker->m_editorremoved)
		tool.marker = nullptr;
	tool.aimedkind = -1;
	return opposite;
}

// what goes with a change of the type of a road: a dirt one is made uneven, a paved one even. The pieces the road tool lays next
// also get a grade three times steeper and the radii of the vertical curves a third, a paved one goes back to the limits it had
void RoadTool::surfaceTypeChanged(road_node::state &State)
{
	auto const dirt{State.surfacetype == road_surface_type::dirt};
	if (dirt && State.rough <= 0.f)
		State.rough = 0.05f;
	if (false == dirt)
		State.rough = 0.f;
	auto &tool{toolState};
	if (&State != &tool.settings)
		return;
	// the limits of a paved road are kept and given back as they were, so going to dirt and back doesn't change them
	if (dirt)
	{
		if (false == tool.pavedlimits.has_value())
			tool.pavedlimits = std::array{tool.maxgrade, tool.crest, tool.sag};
		auto const &[grade, crest, sag]{*tool.pavedlimits};
		tool.maxgrade = std::clamp(grade * 3.0f, 0.5f, 20.0f);
		tool.crest = std::clamp(crest / 3.0f, 50.0f, 50000.0f);
		tool.sag = std::clamp(sag / 3.0f, 50.0f, 50000.0f);
	}
	else if (tool.pavedlimits.has_value())
	{
		tool.maxgrade = (*tool.pavedlimits)[0];
		tool.crest = (*tool.pavedlimits)[1];
		tool.sag = (*tool.pavedlimits)[2];
		tool.pavedlimits.reset();
	}
}

// how uneven a road is, shown for a dirt one or one made uneven. returns: true if that was changed
bool RoadTool::renderUnevenness(road_node::state &State) const
{
	if (State.surfacetype != road_surface_type::dirt && State.rough <= 0.f)
		return false;
	auto changed{false};
	auto even{State.rough <= 0.f};
	if (ImGui::Checkbox(STR_C("Even as a table##roadkind"), &even))
	{
		State.rough = even ? 0.f : 0.05f;
		changed = true;
	}
	if (even)
		return changed;
	auto centimetres{State.rough * 100.0f};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::SliderFloat(STR_C("Up and down by (cm)##roadkind"), &centimetres, 1.0f, 25.0f, "%.0f"))
		State.rough = centimetres / 100.0f;
	// the road is made anew once the slider is let go, not with each step of it
	if (ImGui::IsItemDeactivatedAfterEdit())
		changed = true;
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Waves about (m)##roadkind"), &State.roughscale, 1.0f, 30.0f, "%.0f");
	if (ImGui::IsItemDeactivatedAfterEdit())
		changed = true;
	item_tooltip(STR_C("What's seen of the road rises and falls, the same way over the same ground, so its pieces meet; the vehicles go by its axis. "
	                   "Where it meets an even road or a junction there's a step of up to that much"));
	return changed;
}

// whether the image of the surface of a road or a junction is laid flat over the world, and turned by how much.
// returns: true if that was changed
bool RoadTool::renderTextureAngle(std::optional<float> &Angle)
{
	auto changed{false};
	if (auto flat{Angle.has_value()}; ImGui::Checkbox(STR_C("Surface image laid over the world"), &flat))
	{
		Angle = flat ? std::optional<float>{0.f} : std::nullopt;
		changed = true;
	}
	item_tooltip(STR_C("The image of the surface is laid flat over the world, the same way at every road and junction which has this on, so nothing shows where they meet.\n"
	                   "Off: the image goes along the road, as it always did"));
	if (false == Angle.has_value())
		return changed;
	ImGui::SetNextItemWidth(120.0f);
	if (auto turned{*Angle}; ImGui::InputFloat(STR_C("Texture turned by [deg]"), &turned, 5.0f, 15.0f, "%.0f", ImGuiInputTextFlags_EnterReturnsTrue))
	{
		Angle = std::fmod(turned, 360.0f);
		changed = true;
	}
	item_tooltip(STR_C("Turns the image laid over the world, for a surface with a grain (ruts, slabs) to go along the road"));
	return changed;
}

namespace
{

// a number typed in, taken when confirmed
bool barrier_number(char const *Label, float &Value, char const *Format)
{
	ImGui::SetNextItemWidth(120.0f);
	return ImGui::InputFloat(Label, &Value, 0.0f, 0.0f, Format, ImGuiInputTextFlags_EnterReturnsTrue);
}

// what an end of a barrier is like where the barrier really ends, and the length it takes
bool barrier_ending(char const *Label, char const *Lengthlabel, road_barrier::ending &Ending, float &Length)
{
	std::array<char const *, 3> const endings{STR_C("Led down into the ground##ending"), STR_C("Led down and away from the road##ending"), STR_C("Cut short##ending")};
	auto choice{static_cast<int>(Ending)};
	ImGui::SetNextItemWidth(220.0f);
	auto changed{ImGui::Combo(Label, &choice, endings.data(), static_cast<int>(endings.size()))};
	Ending = static_cast<road_barrier::ending>(std::clamp(choice, 0, 2));
	if (Ending != road_barrier::ending::cap && barrier_number(Lengthlabel, Length, "%.1f"))
		changed = true;
	return changed;
}

// a barrier of the selected piece. returns: true if it was changed
bool render_road_barrier(road_barrier::entry &Barrier, double const Length)
{
	auto changed{false};
	if (Barrier.where == road_barrier::side::middle || Barrier.type != road_barrier::kind::wbeam)
	{
		ImGui::TextDisabled("%s", STR_C("A barrier of a kind which isn't drawn yet; it's kept as it is"));
		return changed;
	}
	std::array<char const *, 2> const sides{STR_C("Left side##barrier"), STR_C("Right side##barrier")};
	auto side{Barrier.where == road_barrier::side::left ? 0 : 1};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Side##barrier"), &side, sides.data(), static_cast<int>(sides.size())))
	{
		Barrier.where = (side == 0 ? road_barrier::side::left : road_barrier::side::right);
		changed = true;
	}
	item_tooltip("Left and right are told facing along the axis of the piece, as its sides are");
	if (barrier_number(STR_C("From the edge of the lanes [m]##barrier"), Barrier.offset, "%.2f"))
		changed = true;
	// a barrier shorter than the shortest one isn't kept: its start is held back that far from its end, and its end that far past
	// its start, rather than the barrier gone without a word
	auto const shortest{static_cast<float>(road_barrier::shortest)};
	auto const end{Barrier.to < 0.f ? static_cast<float>(Length) : Barrier.to};
	if (barrier_number(STR_C("Starts at [m]##barrier"), Barrier.from, "%.1f"))
	{
		Barrier.from = std::clamp(Barrier.from, 0.f, std::max(0.f, end - shortest));
		changed = true;
	}
	auto whole{Barrier.to < 0.f};
	if (ImGui::Checkbox(STR_C("Up to the end of the piece##barrier"), &whole))
	{
		// an end this near the end of the piece would be taken for it again: the barrier ends a little before
		Barrier.to = (whole ? -1.f : std::max(Barrier.from + shortest, static_cast<float>(Length - 2.0 * road_barrier::snap)));
		changed = true;
	}
	if (false == whole && barrier_number(STR_C("Ends at [m]##barrier"), Barrier.to, "%.1f"))
	{
		Barrier.to = std::max(Barrier.from + shortest, Barrier.to);
		changed = true;
	}
	if (barrier_ending(STR_C("Start##barrier"), STR_C("over [m]##barrierstart"), Barrier.endings[0], Barrier.lengths[0]))
		changed = true;
	if (barrier_ending(STR_C("End##barrier"), STR_C("over [m]##barrierend"), Barrier.endings[1], Barrier.lengths[1]))
		changed = true;
	return changed;
}

// the barrier a side of a piece gets to begin with: clear of the shoulder, its ends as long as the speed of the road calls for
road_barrier::entry fresh_barrier(road_node::state const &Road, bool const Left)
{
	road_barrier::entry barrier;
	barrier.where = (Left ? road_barrier::side::left : road_barrier::side::right);
	auto const &side{Road.sides[Left ? 0 : 1]};
	barrier.offset = (side.type == road_node::side_type::shoulder ? side.width + 0.5f : 1.f);
	auto const length{Road.velocity >= 90.f ? 16.f : 12.f};
	barrier.lengths = {length, length};
	return barrier;
}

}

// the barriers standing along the selected piece. they're changed apart from its layout: a change is made to that piece alone,
// and it leaves the lanes as they are, so vehicles on the road don't stand in its way
void RoadTool::renderBarriers(bool const Bare)
{
	auto const &tool{toolState};
	// Bare: inside the menu of the right click, which is the header already
	if (tool.selected == nullptr || (false == Bare && false == ImGui::CollapsingHeader(STR_C("Safety barriers##barriers"))))
		return;
	auto const &road{tool.selected->definition()};
	auto barriers{road.barriers};
	auto changed{false};
	std::size_t removed{barriers.size()};
	for (std::size_t index = 0; index < barriers.size(); ++index)
	{
		ImGui::PushID(static_cast<int>(index));
		if (render_road_barrier(barriers[index], road.length()))
			changed = true;
		// each barrier has a button of its own: Del takes the selected road
		if (ImGui::Button(STR_C("Remove the barrier##barrier")))
			removed = index;
		ImGui::PopID();
		ImGui::Separator();
	}
	if (removed < barriers.size())
	{
		barriers.erase(barriers.begin() + static_cast<std::ptrdiff_t>(removed));
		changed = true;
	}
	if (ImGui::Button(STR_C("Add on the left##barrier")))
	{
		barriers.emplace_back(fresh_barrier(road, true));
		changed = true;
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add on the right##barrier")))
	{
		barriers.emplace_back(fresh_barrier(road, false));
		changed = true;
	}
	item_tooltip("A steel rail on posts along the whole piece. Where the barriers of two pieces meet they're one barrier:\nit's led down into the ground only where it really ends, and it ends short of a junction");
	if (changed)
		barriersApply(barriers);
}

void RoadTool::barriersApply(std::vector<road_barrier::entry> const &Barriers)
{
	auto &tool{toolState};
	auto *road{tool.selected};
	if (road == nullptr)
		return;
	if (std::string reason; false == editor_road::can_restyle(*road, &reason))
	{
		tool.status = cannot_change(road->name(), reason);
		return;
	}
	auto state{road->definition()};
	state.barriers = Barriers;
	state.normalize();
	if (state.barriers == road->definition().barriers)
		return;
	editor_road::record record;
	record.look_only = true;
	record.roads.emplace_back(road, road->definition());
	editor_road::apply_look(std::vector<std::pair<road_node *, road_node::state>>{{road, state}});
	history.push_road_snapshot(std::move(record));
	tool.settings.barriers = road->definition().barriers;
	tool.status = STR_C("Barriers changed, Ctrl+Z takes it back");
}

// a field of the material of a part of a road or of a junction. returns: true if the material was changed
bool RoadTool::renderMaterial(char const *Label, std::string &Value)
{
	ImGui::PushID(Label);
	auto const picked{services.texture_field(STR_C(Label), 200.0f, Value, {STR_C("On the roads of this scenery:"), [this]() { return texturesUsed(); }, STR_C("No texture"), "none"})};
	ImGui::PopID();
	if (picked)
		Value = lower_case(Value);
	return picked;
}

std::vector<TextureUse> RoadTool::texturesUsed() const
{
	std::map<std::string, int, std::less<>> counted;
	auto const count = [&counted](std::set<std::string, std::less<>> const &Names) {
		for (auto const &name : Names)
			if (false == name.empty() && name != "none")
				++counted[name];
	};
	for (auto const *road : simulation::Roads.sequence())
		if (road != nullptr && false == road->m_editorremoved)
		{
			auto const &state{road->definition()};
			count({state.surface, state.sides[0].material, state.sides[1].material, state.kerbmaterial, state.bankmaterial, state.median.material});
			std::set<std::string, std::less<>> bridges;
			for (auto const &bridge : state.bridges)
				bridges.emplace(bridge.material);
			count(bridges);
		}
	for (auto const *junction : simulation::Junctions.sequence())
		if (junction != nullptr && false == junction->m_editorremoved)
		{
			auto const &state{junction->definition()};
			count({state.surface, state.side.material, state.kerbmaterial, state.bankmaterial, state.medianmaterial});
		}
	std::vector<TextureUse> list;
	for (auto const &[name, number] : counted)
		list.emplace_back(null_handle, name, number, format(STR_P("On %d road or junction", "On %d roads or junctions", static_cast<long long>(number)), number));
	std::ranges::stable_sort(list, [](auto const &Left, auto const &Right) { return Left.count > Right.count; });
	return list;
}

namespace
{

// the parts of the controls for the layout of a road. each returns: true if something was changed

bool road_traffic_layout(road_node::state &State)
{
	bool changed{false};
	if (number_field(STR_C("Lane width [m]"), State.lanewidth, 0.25f, "%.2f"))
	{
		State.lanewidth = std::clamp(State.lanewidth, 1.0f, 10.0f);
		for (auto &lane : State.lanes)
			lane.width = State.lanewidth;
		changed = true;
	}
	item_tooltip("Width of each lane, in metres (1 to 10 m); it replaces the widths set for single lanes below");
	if (float limit{State.velocity > 0.0f ? State.velocity : 0.0f}; number_field(STR_C("Speed limit [km/h]"), limit, 10.0f, "%.0f"))
	{
		State.velocity = (limit > 0.0f ? limit : -1.0f);
		for (auto &lane : State.lanes)
			lane.velocity = State.velocity;
		changed = true;
	}
	item_tooltip("0: no limit");
	// traffic, out of the settings it was in
	if (number_field(STR_C("Traffic share"), State.weight, 10.0f, "%.0f"))
	{
		State.weight = std::clamp(State.weight, 0.0f, 10000.0f);
		changed = true;
	}
	item_tooltip("How willing the drivers are to take this road when they leave a junction, next to the other roads they can take there.\n"
	             "100: like any other. With 100 for the main road and 20 for a dirt road leaving it, one vehicle in six turns into the dirt road.\n"
	             "0: nobody takes it, unless there's no other way");
	if (ImGui::Checkbox(STR_C("Part of a roundabout"), &State.roundabout))
		changed = true;
	item_tooltip("A junction made on this road gives the right of way to the traffic going along it,\nand tells the traffic of the road joining it to give way");
	return changed;
}

// the bank every shoulder of the road is closed with
bool road_shoulder_layout(road_node::state &State)
{
	bool changed{false};
	if (State.sides[0].type == road_node::side_type::shoulder || State.sides[1].type == road_node::side_type::shoulder)
	{
		if (number_field(STR_C("Bank width [m]"), State.slope.x, 0.25f, "%.2f"))
		{
			State.slope.x = std::clamp(State.slope.x, 0.0f, 20.0f);
			changed = true;
		}
		item_tooltip("The bank every shoulder of the road is closed with, unless the side has a bank of its own set below");
		if (number_field(STR_C("Bank height [m]"), State.slope.y, 0.1f, "%.2f"))
		{
			State.slope.y = std::clamp(State.slope.y, 0.0f, 20.0f);
			changed = true;
		}
		item_tooltip("How far below the edge of a shoulder its bank ends, in metres (0 to 20 m)");
	}
	return changed;
}

// a bank of its own for a side of the road. Slope: width and drop of the bank which closes a shoulder, for the bank to start with
bool road_bank_layout(char const *Label, road_node::bank_data &Bank, glm::vec2 const &Slope)
{
	bool changed{false};
	if (ImGui::Checkbox(Label, &Bank.set))
	{
		if (Bank.set && Bank.width[0] <= 0.f && Bank.width[1] <= 0.f)
		{
			Bank.width = {Slope.x, Slope.x};
			Bank.drop = {Slope.y, Slope.y};
		}
		changed = true;
	}
	item_tooltip("This side gets a bank of its own, set below; off: a shoulder gets the bank set for all the shoulders, anything else none");
	if (Bank.set)
	{
		ImGui::Indent();
		if (number_field(STR_C("Width at the start [m]"), Bank.width[0], 0.5f, "%.2f"))
			changed = true;
		item_tooltip("How far out from the edge the bank reaches at the start of the piece, in metres (0 to 100 m)");
		if (number_field(STR_C("Drop at the start [m]##Height at the start [m]"), Bank.drop[0], 0.25f, "%.2f"))
			changed = true;
		item_tooltip("How far below the edge of the road the bank ends at the start of the piece, in metres (-100 to 100 m); less than 0: it rises");
		if (number_field(STR_C("Width at the end [m]"), Bank.width[1], 0.5f, "%.2f"))
			changed = true;
		item_tooltip("How far out from the edge the bank reaches at the end of the piece, in metres (0 to 100 m)");
		if (number_field(STR_C("Drop at the end [m]##Height at the end [m]"), Bank.drop[1], 0.25f, "%.2f"))
			changed = true;
		item_tooltip("How far below the edge of the road the bank ends at the end of the piece, in metres (-100 to 100 m); less than 0: it rises");
		ImGui::Unindent();
	}
	return changed;
}

// a single lane, and the rule for changing between it and the next one
bool road_lane_layout(road_node::state &State, std::size_t const Lane)
{
	bool changed{false};
	ImGui::PushID(static_cast<int>(Lane));
	auto &data{State.lanes[Lane]};
	auto const id{State.lane_id(Lane)};
	ImGui::TextColored(ui_style::Ink(Lane >= static_cast<std::size_t>(State.backward) ? ImVec4(0.3f, 0.9f, 0.45f, 1.0f) : ImVec4(1.0f, 0.67f, 0.2f, 1.0f)), "%-3s", id.c_str());
	ImGui::SameLine();
	if (number_field("m##width", data.width, 0.25f, "%.2f"))
	{
		data.width = std::clamp(data.width, 1.0f, 10.0f);
		changed = true;
	}
	item_tooltip("Width of the lane");
	ImGui::SameLine();
	if (float lanelimit{data.velocity > 0.0f ? data.velocity : 0.0f}; number_field("km/h##velocity", lanelimit, 10.0f, "%.0f"))
	{
		data.velocity = (lanelimit > 0.0f ? lanelimit : -1.0f);
		changed = true;
	}
	item_tooltip("Speed limit of the lane, 0: no limit");
	if (Lane + 1 < State.lanes.size() && Lane < State.changes.size())
	{
		// the entries are in the order of the stored values: none, to the right, to the left, both
		auto const next{State.lane_id(Lane + 1)};
		auto const toright{format(STR_C("only %s to %s"), id.c_str(), next.c_str())};
		auto const toleft{format(STR_C("only %s to %s"), next.c_str(), id.c_str())};
		std::array const modes{STR_C("no lane change"), toright.c_str(), toleft.c_str(), STR_C("lane change both ways")};
		ImGui::Indent();
		ImGui::SetNextItemWidth(200.0f);
		if (ImGui::Combo("##change", &State.changes[Lane], modes.data(), 4))
			changed = true;
		item_tooltip("Which way a vehicle may change between these two lanes");
		ImGui::Unindent();
	}
	ImGui::PopID();
	return changed;
}

bool road_lanes_layout(road_node::state &State)
{
	auto const lanesopen{ImGui::CollapsingHeader(STR_C("Lanes and lane changes##lanes"))};
	item_tooltip("The width and the speed limit of each lane on its own, and which way the vehicles may change between two lanes side by side");
	if (false == lanesopen)
		return false;
	bool changed{false};
	ImGui::TextDisabled("%s", STR_C("Left to right, facing along the axis"));
	item_tooltip("f: a lane along the axis, b: against it");
	for (std::size_t lane = 0; lane < State.lanes.size(); ++lane)
	{
		if (road_lane_layout(State, lane))
			changed = true;
	}
	return changed;
}

}

// lanes of a piece at its end, where it can have other ones than at its start. Counts: of the ones going along the axis, and against it.
// returns: true if the piece is to get another set of lanes
bool RoadTool::renderEndLanes(road_node::state const &State, std::array<int, 2> &Counts)
{
	auto &tool{toolState};
	bool relaned{false};
	// ticked it only shows the lanes of the end to be set; unticked it gives the end the lanes of the start
	if (ImGui::Checkbox(STR_C("Other lanes at the end of the piece"), &tool.varied) && false == tool.varied && State.changing())
		relaned = true;
	key_tooltip("The road gains or loses lanes along this piece: it gets wider or narrower, a lane it gains branches off the outermost lane\n"
	            "of its direction (two at most), a lane it loses joins the outermost one left.\n"
	            "What's next to the piece is fitted to the lanes the piece has at that end.\n"
	            "The axis goes the way the lanes drawn in green do: the start of the piece is where these come from.\n"
	            "Split the piece (%s) first to have the lanes change over a part of it",
	            editor_commands::command::roads_split);
	if (tool.varied)
	{
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::InputInt(STR_C("Lanes along the axis, at the end"), &Counts[0]))
			relaned = true;
		item_tooltip("Lanes going the way the road was built, at the end of the piece (0 to 8)");
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::InputInt(STR_C("Lanes against the axis, at the end"), &Counts[1]))
			relaned = true;
		item_tooltip("Lanes going back towards the start of the road, at the end of the piece (0 to 8)");
	}
	return relaned;
}

// lanes. a piece of a road which is there already can end with other lanes than it starts with
bool RoadTool::renderLaneCounts(road_node::state &State)
{
	auto const &tool{toolState};
	auto const selecting{tool.tool == 0 && tool.selected != nullptr};
	std::array<std::array<int, 2>, 2> counts{{{State.lanes_at(0, true), State.lanes_at(0, false)}, {State.lanes_at(1, true), State.lanes_at(1, false)}}};
	bool relaned{false};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputInt(selecting && tool.varied ? STR_C("Lanes along the axis, at the start") : STR_C("Lanes along the axis"), &counts[0][0]))
		relaned = true;
	item_tooltip("Lanes going the way the road was built, from its start to its end; drawn green with Show lanes");
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputInt(selecting && tool.varied ? STR_C("Lanes against the axis, at the start") : STR_C("Lanes against the axis"), &counts[0][1]))
		relaned = true;
	item_tooltip("Lanes going back, from the end of the road to its start; drawn orange with Show lanes");
	if (selecting && renderEndLanes(State, counts[1]))
		relaned = true;
	// the traffic going along the axis gets on the piece at its start, the one going against it at its end
	if (State.lanes_at(1, true) - State.lanes_at(0, true) > 2 || State.lanes_at(0, false) - State.lanes_at(1, false) > 2)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.5f, 0.3f, 1.0f)), "%s", STR_C("A lane forks into three at most: lanes past the second one gained can't be got on"));
	if (relaned)
	{
		if (false == selecting || false == tool.varied)
		{
			counts[1][0] = counts[0][0];
			counts[1][1] = counts[0][1];
		}
		// a different set of lanes starts with the common width and speed limit, and the default rules for changing lanes
		State.lanes_between(counts[0][0], counts[0][1], counts[1][0], counts[1][1]);
	}
	return relaned;
}

// what the road is made of sets how tight it can be laid out, and a road made dirt gets the look of a field road
bool RoadTool::renderSurfaceType(road_node::state &State)
{
	bool changed{false};
	std::array const surfacetypes{STR_C("paved"), STR_C("dirt")};
	int surfacetype{State.surfacetype == road_surface_type::dirt ? 1 : 0};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Road type"), &surfacetype, surfacetypes.data(), 2))
	{
		using enum road_surface_type;
		auto const previous{State.surfacetype};
		State.surfacetype = (surfacetype == 1 ? dirt : paved);
		if (State.surfacetype != previous)
		{
			// a surface left as the other type has it goes with the type, a surface picked by hand stays
			if (State.surface == road_surface::default_material(previous))
				State.surface = road_surface::default_material(State.surfacetype);
			if (State.surfacetype == dirt && State.markings == road_node::marking_colour::white)
				State.markings = road_node::marking_colour::none;
			surfaceTypeChanged(State);
			changed = true;
		}
	}
	item_tooltip("Paved: asphalt, concrete or setts, with the bends and the junction angles of a built road.\n"
	             "Dirt: a track between fields or through a forest. It bends tighter (3 m radius instead of 6 m), can be shorter (1 m instead of 2 m),\n"
	             "leaves other roads at sharper angles (15 degrees instead of 30) and can turn back in a hairpin.\n"
	             "Made dirt, a road with the default asphalt gets the field road texture and loses the white lines");
	return changed;
}

bool RoadTool::renderSurface(road_node::state &State)
{
	bool changed{false};
	if (renderSurfaceType(State))
		changed = true;
	if (renderUnevenness(State))
		changed = true;
	std::array const colours{STR_C("no markings"), STR_C("white"), STR_C("orange")};
	int colour{marking_choice(State.markings)};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Markings"), &colour, colours.data(), 3))
	{
		State.markings = marking_chosen(colour);
		changed = true;
	}
	item_tooltip("The colour of the lines painted along the road: its edges and between its lanes; no markings: none are painted");
	if (renderMaterial("Surface", State.surface))
		changed = true;
	item_tooltip("The texture of the surface of the road");
	if (number_field(STR_C("Texture length [m]"), State.texturelength, 0.5f, "%.2f"))
	{
		State.texturelength = std::max(0.1f, State.texturelength);
		changed = true;
	}
	item_tooltip("How many metres of the surface one copy of the texture covers");
	if (renderTextureAngle(State.textureangle))
		changed = true;
	return changed;
}

// what runs along a side of the road
bool RoadTool::renderSide(char const *Label, road_node::side_data &Data)
{
	bool changed{false};
	std::array const sidetypes{STR_C("no side"), STR_C("shoulder"), STR_C("sidewalk")};
	int type{side_choice(Data.type)};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(Label, &type, sidetypes.data(), 3))
	{
		Data.type = side_chosen(type);
		if (Data.type != road_node::side_type::none && Data.width <= 0.0f)
			Data.width = 1.5f;
		changed = true;
	}
	item_tooltip("What runs along this edge of the road, facing along its axis: a shoulder level with the surface and closed with a bank,\n"
	             "or a sidewalk raised on a kerb as high as the kerbs");
	if (Data.type != road_node::side_type::none)
	{
		ImGui::Indent();
		if (number_field(STR_C("Width [m]"), Data.width, 0.25f, "%.2f"))
		{
			Data.width = std::clamp(Data.width, 0.1f, 20.0f);
			changed = true;
		}
		item_tooltip("Width of the shoulder or of the sidewalk on this side, in metres (0.1 to 20 m)");
		if (renderMaterial("Material", Data.material))
			changed = true;
		item_tooltip("The texture of the shoulder or of the sidewalk; no texture: it isn't drawn");
		if (Data.material.empty() || Data.material == "none")
			ImGui::TextDisabled("%s", STR_C("Pick a material to have the side drawn"));
		ImGui::Unindent();
	}
	return changed;
}

bool RoadTool::renderKerbs(road_node::state &State)
{
	bool changed{false};
	if (ImGui::Checkbox(STR_C("Kerb on the left"), &State.kerbs[0]))
		changed = true;
	item_tooltip("A kerb runs along the left edge of the surface, facing along the axis, as high as the kerb of a sidewalk");
	ImGui::SameLine();
	if (ImGui::Checkbox(STR_C("on the right##kerb"), &State.kerbs[1]))
		changed = true;
	item_tooltip("A kerb runs along the right edge of the surface, facing along the axis, as high as the kerb of a sidewalk");
	auto const island{State.divided() && State.median.type == road_node::median_type::island};
	if (State.kerbs[0] || State.kerbs[1] || island)
	{
		ImGui::Indent();
		if (renderMaterial("Kerb material", State.kerbmaterial))
			changed = true;
		item_tooltip("The texture of the kerbs, those of an island too; no texture: the kerbs aren't drawn");
		if ((State.kerbs[0] || State.kerbs[1]) && (State.kerbmaterial.empty() || State.kerbmaterial == "none"))
			ImGui::TextDisabled("%s", STR_C("Pick a material to have the kerbs drawn"));
		if (number_field(STR_C("Kerb width [m]"), State.kerbwidth, 0.05f, "%.2f"))
		{
			State.kerbwidth = std::clamp(State.kerbwidth, 0.05f, 2.0f);
			changed = true;
		}
		item_tooltip("Width of the kerb, in metres (0.05 to 2 m)");
		ImGui::Unindent();
	}
	if (State.kerbs[0] || State.kerbs[1] || island || State.sides[0].type == road_node::side_type::sidewalk || State.sides[1].type == road_node::side_type::sidewalk)
	{
		if (number_field(STR_C("Kerb height [m]"), State.kerbheight, 0.01f, "%.2f"))
		{
			State.kerbheight = std::clamp(State.kerbheight, 0.0f, 1.0f);
			changed = true;
		}
		item_tooltip("How high the kerbs, the sidewalks and an island stand over the surface, in metres (0 to 1 m)");
	}
	return changed;
}

// leads the banks of the selected piece, or of the whole road, to the ground. returns: true if it was done
bool RoadTool::renderBankLead()
{
	auto &tool{toolState};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Bank slope 1:n"), &tool.bankgrade, 0.25f, 0.5f, "%.2f"))
		tool.bankgrade = std::clamp(tool.bankgrade, 0.25f, 10.0f);
	item_tooltip("n: metres across for a metre of height; 1.5 is a usual embankment");
	if (ImGui::Button(STR_C("Lead the banks to the ground")))
	{
		bankToGround();
		// the layout shown was replaced with what the road is like now
		return true;
	}
	item_tooltip("Looks for the ground on both sides of the road, at the start and at the end of each piece,\n"
	             "and sets the banks to reach it with the slope given above: down where the road is over the ground, up where it's cut into it.\n"
	             "Done for the selected piece, or for every piece of the road if the changes go to the whole road");
	return false;
}

// Changed: set if the layout was changed. returns: true if the banks were led to the ground, which takes the layout with it
bool RoadTool::renderBanks(road_node::state &State, bool &Changed)
{
	auto const banksopen{ImGui::CollapsingHeader(STR_C("Banks to the ground##banks"))};
	item_tooltip("Slopes from the edges of the road to the ground, set for each side or led there by the button inside");
	if (false == banksopen)
		return false;
	ImGui::TextDisabled("%s", STR_C("A slope from the edge of the road to the ground"));
	item_tooltip("It goes down, or up, to the ground. Set here it goes to every piece the changes go to;\nthe button below works out each piece on its own");
	std::array banknames{STR_C("Bank on the left"), STR_C("Bank on the right")};
	for (int side = 0; side < 2; ++side)
	{
		ImGui::PushID(100 + side);
		if (road_bank_layout(banknames[side], State.banks[side], State.slope))
			Changed = true;
		ImGui::PopID();
	}
	if (renderMaterial("Bank material", State.bankmaterial))
		Changed = true;
	item_tooltip("What a bank is covered with next to a sidewalk, a kerb or the bare edge of the road.\nA bank of a shoulder is covered with the material of the shoulder");
	return toolState.selected != nullptr && renderBankLead();
}

// the two directions kept apart
bool RoadTool::renderMedian(road_node::state &State)
{
	auto medianopen{false};
	if (State.forward > 0 && State.backward > 0)
	{
		medianopen = ImGui::CollapsingHeader(STR_C("Between the directions##median"));
		item_tooltip("The two directions of the road led apart, and what's between them");
	}
	if (false == medianopen)
		return false;
	bool changed{false};
	std::array const mediantypes{STR_C("nothing, the ground shows"), STR_C("surface closed to the traffic"), STR_C("island")};
	int type{median_choice(State.median.type)};
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::Combo("##median", &type, mediantypes.data(), 3))
	{
		State.median.type = median_chosen(type);
		changed = true;
	}
	item_tooltip("What's between the two directions where they're led apart: the ground, the surface marked as closed to the traffic, or an island raised on a kerb");
	char const *apart{"How far apart the two directions are led at each end of the piece; 0 at one end and more at the other makes them part along it.\n"
	                  "Set for each piece on its own. The pieces next to it follow it where they meet, and so do the junctions.\n"
	                  "A road with its directions apart can be carried on as two one-way roads: start the Build tool\n"
	                  "on the middle of one of its roadways, at an end of the road with nothing attached"};
	if (number_field(STR_C("Apart at the start [m]"), State.median.width[0], 0.5f, "%.2f"))
		changed = true;
	item_tooltip(apart);
	if (number_field(STR_C("Apart at the end [m]"), State.median.width[1], 0.5f, "%.2f"))
		changed = true;
	item_tooltip(apart);
	if (State.median.type == road_node::median_type::island)
	{
		if (renderMaterial("Island material", State.median.material))
			changed = true;
		item_tooltip("The island is as high as the kerbs; with a kerb material set it gets kerbs of its own");
		char const *rounded{"Length of the rounded end of the island at that end of the piece; half of the width of the island makes it a half circle.\n"
		                    "0: the island is cut straight, with a face. Use it where the next piece has no island"};
		if (number_field(STR_C("Rounded at the start [m]"), State.median.round[0], 0.5f, "%.2f"))
			changed = true;
		item_tooltip(rounded);
		if (number_field(STR_C("Rounded at the end [m]"), State.median.round[1], 0.5f, "%.2f"))
			changed = true;
		item_tooltip(rounded);
	}
	return changed;
}

// draws controls for the layout of a road. returns: true if the layout was changed in a way which calls for the road to be made anew
bool RoadTool::renderLayout(road_node::state &State)
{
	bool changed{false};
	ImGui::SeparatorText(STR_C("Lanes and traffic"));
	if (renderLaneCounts(State))
		changed = true;
	if (road_traffic_layout(State))
		changed = true;

	// appearance
	ImGui::SeparatorText(STR_C("Surface and markings"));
	if (renderSurface(State))
		changed = true;
	ImGui::SeparatorText(STR_C("Sides and kerbs"));
	std::array const sidenames{STR_C("Left side"), STR_C("Right side")};
	for (int side = 0; side < 2; ++side)
	{
		ImGui::PushID(side);
		if (renderSide(sidenames[side], State.sides[side]))
			changed = true;
		ImGui::PopID();
	}
	// kerbs
	if (renderKerbs(State))
		changed = true;
	if (road_shoulder_layout(State))
		changed = true;

	// banks leading to the ground
	if (renderBanks(State, changed))
		return false;
	if (renderMedian(State))
		changed = true;

	// single lanes, and the rules for changing between them
	if (road_lanes_layout(State))
		changed = true;
	return changed;
}

void RoadTool::ContextPress()
{
	auto &context{contextMenu};
	auto const &io{ImGui::GetIO()};
	glm::dvec3 const camera{Global.pCamera.Pos};
	context.ground = camera + GfxRenderer->Mouse_Position();
	context.armed = glm::distance(context.ground, camera) <= kReach;
	context.pressed = std::chrono::steady_clock::now();
	context.angle = services.camera_angle();
	context.mouse = {io.MousePos.x, io.MousePos.y};
}

void RoadTool::ContextRelease()
{
	auto &context{contextMenu};
	if (false == context.armed)
		return;
	context.armed = false;
	// a click by the time and the turn of the camera alone, as the menu of the tracks
	if (editor_context::IsClick({std::chrono::steady_clock::now() - context.pressed, glm::length(services.camera_angle() - context.angle), 0.0}))
		context.pending = true;
}

void RoadTool::RenderContext()
{
	auto &tool{toolState};
	auto &context{contextMenu};
	// what the actions of the menu say is in the options of the tool, which can be closed: the status bar says it too
	auto const report{[this, before = tool.status]() {
		if (toolState.status != before)
			services.ui()->set_status(toolState.status, false);
	}};
	if (context.pending)
	{
		context.pending = false;
		if (tool.window && tool.tool == 0)
		{
			tool.mouse = context.ground;
			if (auto *under{editor_road::nearest(context.ground, 1.5)}; under != nullptr)
			{
				tool.points.clear();
				tool.marker = nullptr;
				selectRoad(under);
				selectJunction(nullptr);
				ImGui::OpenPopup("##roadcontext");
				ImGui::SetNextWindowPos(ImVec2(context.mouse.x, context.mouse.y));
			}
			else
				tool.status = STR_C("No road here");
		}
	}
	if (false == ImGui::BeginPopup("##roadcontext"))
	{
		report();
		return;
	}
	auto const *road{tool.selected};
	if (road == nullptr || false == tool.window)
	{
		ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
		return;
	}
	std::string reason;
	bool const editable{editor_road::can_edit(*road, &reason)};
	auto const &layout{road->definition()};
	ImGui::TextDisabled("%s  (%.1f m, %d + %d)", road->name().c_str(), layout.length(), layout.forward, layout.backward);
	ImGui::Separator();
	// the properties of the piece clicked, to be taken over by another one
	if (ImGui::MenuItem(STR_C("Take the properties")))
		copiedLayout = layout;
	item_tooltip("Remembers the lanes, the surface, the kerbs and the rest of the layout of this piece, not its course nor its banks");
	if (ImGui::MenuItem(STR_C("Paste the properties"), nullptr, false, editable && copiedLayout.has_value()))
	{
		tool.settings = road_layout::pasted(*copiedLayout, layout);
		applySettings();
		tool.varied = tool.settings.changing();
	}
	item_tooltip("Gives the piece clicked the remembered layout; when the changes go to the whole road, the rest of it gets what this changed in the piece");
	ImGui::Separator();
	// the sections of the layout, each on its own and as the road window has it
	auto const section = [this, &tool](char const *Name, char const *Description, auto const &Draw) {
		auto const open{ImGui::BeginMenu(Name)};
		ui::rest_description(Description);
		if (false == open)
			return;
		ImGui::Dummy(ImVec2(360.0f, 0.0f)); // the width the fields need
		if (Draw(tool.settings))
			applySettings();
		ImGui::EndMenu();
	};
	section(STR_C("Surface"), STR_C("The material of the surface of the piece, its type, the texture and the markings."), [this](road_node::state &State) { return renderSurface(State); });
	section(STR_C("Lanes"), STR_C("How many lanes the piece has in each direction, and the rules of the traffic on them."), [this](road_node::state &State) {
		auto changed{renderLaneCounts(State)};
		return road_traffic_layout(State) || changed;
	});
	section(STR_C("Sides, kerbs and banks"), STR_C("What lies beside the surface: the shoulders, the kerbs and the banks led to the ground."), [this](road_node::state &State) {
		bool changed{false};
		std::array const sidenames{STR_C("Left side"), STR_C("Right side")};
		for (int side = 0; side < 2; ++side)
		{
			ImGui::PushID(side);
			changed = renderSide(sidenames[side], State.sides[side]) || changed;
			ImGui::PopID();
		}
		changed = renderKerbs(State) || changed;
		changed = road_shoulder_layout(State) || changed;
		// a bank led to the ground by its button is made on its own
		return renderBanks(State, changed) ? false : changed;
	});
	auto const barriers{ImGui::BeginMenu(STR_C("Barriers"))};
	ui::rest_description(STR_C("The safety barriers which stand along the piece."));
	if (barriers)
	{
		ImGui::Dummy(ImVec2(360.0f, 0.0f));
		renderBarriers(true);
		ImGui::EndMenu();
	}
	ImGui::Separator();
	if (ui::command_menu_item(editor_commands::command::roads_split, editable))
	{
		tool.mouse = context.ground; // update() has moved it to what's under the entry
		Split();
	}
	if (ui::command_menu_item(editor_commands::command::roads_profile, true))
		profileWindowOpen();
	if (ImGui::MenuItem(STR_C("Terrain to the road")))
		leadSelected(); // this road only, also with all the roads chosen in the window
	item_tooltip("The terrain shaped to the road: flat under the roadway and its shoulders, with slopes to the ground beside");
	if (ImGui::MenuItem(STR_C("Build from here")))
	{
		Choose(1);
		tool.ring = false; // a road starts here, not a roundabout
		clickStart(context.ground);
	}
	item_tooltip("Takes the build tool and starts a road at this spot, from the end of the road if it is the end that was clicked");
	ImGui::Separator();
	if (ImGui::MenuItem(STR_C("Look at it")))
	{
		auto const &axis{layout.axis};
		auto const middle{(axis.points[segment_data::point::start] + axis.points[segment_data::point::end]) * 0.5};
		services.focus_sphere(middle, std::max(20.0, layout.length() * 0.6));
	}
	if (ImGui::MenuItem(STR_C("Copy the name"), nullptr, false, false == road->name().empty()))
		ImGui::SetClipboardText(road->name().c_str());
	ImGui::Separator();
	if (ImGui::MenuItem(STR_C("Delete"), "Del", false, editable))
		Delete();
	report();
	ImGui::EndPopup();
}

void RoadTool::Choose(int const Tool)
{
	auto &tool{toolState};
	if (Tool == tool.tool)
		return;
	tool.tool = Tool;
	cancel();
	if (tool.tool != 0)
	{
		tool.junction = nullptr;
		tool.points.clear();
		tool.marker = nullptr;
		// the fields for the names of materials show the layout for the roads to be built again
		selectRoad(nullptr);
	}
}

// what the build tool makes and how it leads it
void RoadTool::renderBuildOptions()
{
	auto &tool{toolState};
	ImGui::SeparatorText(STR_C("Building"));
	if (ImGui::Checkbox(STR_C("Roundabout"), &tool.ring))
		cancel();
	item_tooltip("A one-way road going around, with the lanes set below as the lanes along the axis.\nThen untick this and lead the roads out of its side, or into it");
	if (tool.ring)
	{
		gesture_rows({{"LMB", "a roundabout around the cursor"}});
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::InputFloat(STR_C("Radius [m]##ring"), &tool.ringradius, 1.0f, 5.0f, "%.1f"))
			tool.ringradius = std::clamp(tool.ringradius, 8.0f, 200.0f);
		item_tooltip("Radius of the middle of the road going around");
		renderMaterial("Island in the middle", tool.island);
		item_tooltip("What the middle is covered with; it's raised on a kerb as high as the kerbs of the road.\nNo texture: the middle is left as it is");
	}
	else
	{
		gesture_rows({{"LMB", "the start, then each next point"},
		              {"Ctrl", "straight ahead"},
		              {"Alt", "a gentle arc as it is, not straightened"},
		              {"Esc", "finish the road"},
		              {"LMB on a road or a junction", "the new road is joined to it there"}});
	}
	if (tool.chain)
	{
		if (ImGui::Button(STR_C("Finish (Esc)")))
			cancel();
		item_tooltip("Stops building the road here; the pieces built so far stay");
	}
	// what tells the drivers who goes first at the junctions the road makes
	trafficControlChoice(tool.crossingcontrol);
	item_tooltip("What the junctions made by the new roads get: nothing, the signs of who goes first, or the traffic lights with the stop lines");
	// how the road is put on the ground
	ImGui::Checkbox(STR_C("Follow the ground"), &tool.follow);
	item_tooltip("On: the road is led over the ground between the clicked points, in pieces as short as the ground calls for,\nwith the profile rounded so the slope doesn't change abruptly.\nOff: the road goes straight from a point to the next one, like a ramp or a viaduct");
	ImGui::PushID("build");
	auto const moreopen{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("How high over the ground the points of the road are put, and the speed limit of the junctions it makes");
	if (moreopen)
	{
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::InputFloat(STR_C("Height above the ground [m]"), &tool.offset, 0.05f, 0.25f, "%.2f"))
			tool.offset = std::clamp(tool.offset, -10.0f, 100.0f);
		item_tooltip("How far over the ground under the cursor the points are put.\nA few centimetres keep the surface from flickering where it lies on the ground");
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::InputFloat(STR_C("Junction speed limit [km/h]"), &tool.crossingspeed, 5.0f, 10.0f, "%.0f"))
			tool.crossingspeed = std::clamp(tool.crossingspeed, 5.0f, 200.0f);
		item_tooltip("The speed limit the junctions made by the new roads get.\nThe last 40 m of the roads attached to them get 30 km/h, unless their own limit is lower.\nA piece which gains or loses lanes can't be cut, it gets the limit all the way");
		ImGui::TreePop();
	}
	ImGui::PopID();
	// what's set here is what the next pieces get
	ImGui::Spacing();
	renderLayout(tool.settings);
}

// the road tools and what the next pieces get, in the tool options window; the selection is drawn in the inspector by RenderSelection()
void RoadTool::render_options()
{
	auto &tool{toolState};
	if (std::string reason; false == editor_road::available(&reason))
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.4f, 0.4f, 1.0f)), "%s", STR(reason).c_str());

	// the tools and what the place tool puts are chosen in the toolbar

	if (tool.tool == 1)
	{
		renderBuildOptions();
	}
	else if (tool.tool == 2)
	{
		tool.placekind = std::clamp(tool.placekind, 0, 3);
		switch (tool.placekind)
		{
		case 0: gesture_rows({{"LMB on a road", "where the rails cross it; the vehicles stop ahead of the rails while a train is coming"}}); break;
		case 1: gesture_rows({{"LMB on a lane", "the vehicles of the set appear there one by one and drive the way the lane goes"}}); break;
		case 3: gesture_rows({{"LMB on a road", "stripes are painted across it there"}}); break;
		default: gesture_rows({{"LMB on a lane", "the vehicles getting there are taken off the road; put one where the road leaves the scenery"}}); break;
		}
		ImGui::Separator();
		// what's set here is what the next points get
		auto &placing{tool.placing[tool.placekind]};
		placing.kind = point_kind(tool.placekind);
		renderRoadpointLayout(placing, nullptr);
	}
	else
	{
		ImGui::TextDisabled("%s", STR_C("The selected road is set up in the inspector"));
		ImGui::Checkbox(STR_C("Drag the points"), &tool.dragpoints);
		item_tooltip("On: a point where the pieces meet or end is moved by dragging it with LMB.\nOff: a click only selects, so the settings of the road can be clicked through without moving anything by chance");
	}
	if (false == tool.status.empty())
	{
		ImGui::Separator();
		ImGui::TextWrapped("%s", tool.status.c_str());
	}
}

// a level crossing or a traffic point picked
void RoadTool::renderRoadpointSelection()
{
	auto const &tool{toolState};
	auto &point{*tool.marker};
	auto state{point.definition()};
	ImGui::Text("%s, %s", point.name().c_str(), point_label(state.kind));
	if (renderRoadpointLayout(state, &point))
		roadpointApply(point, state);
	if (ImGui::Button(STR_C("Delete (Del)")))
		Delete();
	item_tooltip("Deletes the selected level crossing or traffic point; Ctrl+Z brings it back");
}

// heights of the selected points: set outright, moved by a step, or taken from the ground
void RoadTool::renderHeights()
{
	auto &tool{toolState};
	if (auto height{static_cast<float>(tool.points.front().y)}; number_field(STR_C("Height [m]"), height, 0.1f, "%.2f"))
		pointHeights(std::vector<double>(tool.points.size(), height));
	item_tooltip("Height of the axis of the road at the point; with several points selected all are put at this height.\nThe slopes of the pieces at the point are kept, so the road stays smooth");
	std::vector<double> heights;
	for (auto const &point : tool.points)
		heights.emplace_back(point.y);
	auto const lowering{ImGui::Button(STR_C("Lower"))};
	item_tooltip("Each selected point goes down from where it is by the step beside, so the shape of the road between them is kept");
	auto const moved{lowering ? -1.0 : 0.0};
	ImGui::SameLine();
	auto const raising{ImGui::Button(STR_C("Raise"))};
	item_tooltip("Each selected point goes up from where it is by the step beside, so the shape of the road between them is kept");
	auto const raised{raising ? 1.0 : 0.0};
	ImGui::SameLine();
	ImGui::SetNextItemWidth(80.0f);
	if (ImGui::InputFloat(STR_C("by [m]##heightstep"), &tool.heightstep, 0.0f, 0.0f, "%.2f"))
		tool.heightstep = std::clamp(tool.heightstep, 0.01f, 50.0f);
	item_tooltip("The step Lower and Raise move the points by, in metres (0.01 to 50 m)");
	if (moved + raised != 0.0)
	{
		// each point moves from where it is, so the shape of the road between them is kept
		for (auto &entry : heights)
			entry += (moved + raised) * tool.heightstep;
		pointHeights(heights);
	}
	if (ImGui::Button(STR_C("Put on the ground")))
	{
		// a point with nothing under it comes back with the height it has, and is left where it is
		auto const ground{services.ground_heights(tool.points, true)};
		for (std::size_t index = 0; index < heights.size(); ++index)
			if (ground[index] != tool.points[index].y)
				heights[index] = ground[index] + tool.offset;
		pointHeights(heights);
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip(STR_C("Puts each point %.2f m over the ground under it; the height above the ground is set in the Build tool"), tool.offset);
}

// the road at the selected points. End: the end of the first piece at the first of them
void RoadTool::renderPointShape(editor_road::piece_end const &End)
{
	auto const &layout{End.road->definition()};
	if (auto width{static_cast<float>(layout.width(End.atend ? 1 : 0) * layout.taper[End.atend ? 1 : 0])}; number_field(STR_C("Road width here [m]"), width, 0.25f, "%.2f"))
		pointWidth(std::clamp(width, 1.0f, 100.0f));
	item_tooltip("Combined width of the lanes at this point; each lane takes its share of it.\nThe pieces on both sides get wider or narrower along their length to meet it.\nSelect several points to keep the width over the pieces between them");
	renderHeights();
	// the roll: shown as the first piece has it, in % of the width, positive toward the inside of the bend
	auto const t0{End.atend ? 1.0 : 0.0};
	auto const side{axis_bend(layout.axis, t0).second};
	if (auto roll{static_cast<float>(std::tan(glm::radians(static_cast<double>(layout.axis.rolls[End.atend ? 1 : 0]))) * 100.0 * (side < 0 ? -1.0 : 1.0))}; number_field(STR_C("Roll [%]"), roll, 0.5f, "%.1f"))
		pointRoll(std::clamp(static_cast<double>(roll), -12.0, 12.0), false);
	item_tooltip("How much the road leans across at the point, in % of its width: positive lowers the inside of the bend,\nnegative the outside; on a straight positive lowers the right side going the way the first piece there goes.\nThe pieces lean over from the roll at one of their ends to the one at the other; a junction stays level");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("By the bend")))
		pointRoll(0.0, true);
	item_tooltip("The roll the bend at each selected point calls for at the speed limit of the road (60 km/h where it has none):\nv² / 127 R less what the tyres hold, at least 2 % on a bend and at most 7 %; none on a straight");
}

// points where pieces meet or end picked
void RoadTool::renderPointsSelection()
{
	auto &tool{toolState};
	// the road at the selected points
	ImGui::Text(STR_C("Points selected: %d"), static_cast<int>(tool.points.size()));
	gesture_rows({{"Shift+LMB", "adds a point, or takes it out"}, {editor_commands::key_text(editor_commands::command::roads_split), "on a selected piece: a point at the cursor"}});
	ImGui::Checkbox(STR_C("Drag the points"), &tool.dragpoints);
	if (auto const ends{editor_road::ends_at(tool.points.front())}; false == ends.empty())
		renderPointShape(ends.front());
	if (ImGui::Button(tool.points.size() == 1 ? STR_C("Delete the point (Del)") : STR_C("Delete the points (Del)")))
		pointsDelete();
	item_tooltip("Takes the point out of the road: the pieces on its two sides become one piece,\n"
	             "led from the far end of one to the far end of the other the way the road goes there.\n"
	             "A point the road ends at takes the last piece of the road with it");
}

void RoadTool::renderJunctionSelection()
{
	auto const &tool{toolState};
	auto &junction{*tool.junction};
	if (junction.definition().arms.size() == 2)
	{
		ImGui::Text(STR_C("%s, a stretch where the road changes its lanes"), junction.name().c_str());
		ImGui::TextDisabled("%s", STR_C("A part of the road, leading the lanes of one side to the other"));
	}
	else
	{
		ImGui::Text(STR_C("%s, roads: %d, ways through: %d"), junction.name().c_str(), static_cast<int>(junction.definition().arms.size()), static_cast<int>(junction.movements().size()));
		ImGui::TextDisabled("%s", STR_C("The ways through follow the roads attached now"));
		item_tooltip("Build tool, LMB on the junction: lead another road out of it");
	}
	renderJunctionLayout(junction);
	if (ImGui::Button(STR_C("Delete (Del)")))
		Delete();
	item_tooltip("Deletes the selected junction; Ctrl+Z brings it back");
}

void RoadTool::renderPieceSelection()
{
	auto &tool{toolState};
	auto const &road{*tool.selected};
	if (auto const &layout{road.definition()}; layout.changing())
		ImGui::Text(STR_C("%s, %.1f m, lanes %d + %d to %d + %d"), road.name().c_str(), layout.length(), layout.lanes_at(0, true), layout.lanes_at(0, false), layout.lanes_at(1, true),
		            layout.lanes_at(1, false));
	else
		ImGui::Text(STR_C("%s, %.1f m, lanes %d + %d"), road.name().c_str(), layout.length(), layout.forward, layout.backward);
	if (ImGui::Button(STR_C("Delete (Del)")))
		Delete();
	item_tooltip("Deletes the selected piece of the road; Ctrl+Z brings it back");
	ImGui::SameLine();
	ImGui::TextDisabled("%s", format(STR_C("%s: split at the cursor"), editor_commands::key_text(editor_commands::command::roads_split)).c_str());
	if (tool.settings.changing())
		ImGui::TextDisabled("%s", STR_C("This piece has lanes of its own at its end, so it's changed alone"));
	else
		ImGui::Checkbox(STR_C("Changes go to the whole road"), &tool.whole);
	key_tooltip("A road is a string of pieces. With this on a change of the layout is made to all of them,\nexcept for the lane change rules, which are always set for the selected piece alone.\nWith this off the selected piece alone is changed, and the road next to it is fitted to it:\nmade wider or narrower towards it, or given a stretch where the lanes change if their number differs.\nSplit a piece (%s) to get a piece of the length you need",
	            editor_commands::command::roads_split);
	ImGui::Separator();
	if (tool.selected != nullptr && renderLayout(tool.settings))
		applySettings();
	// what's put up along the road, each kind under a header of its own
	ImGui::SeparatorText(STR_C("Structures and equipment"));
	renderSigns();
	renderBusbays();
	renderBarriers();
	renderBridges();
}

// what the select tool of the roads picked, in the inspector
void RoadTool::RenderSelection()
{
	auto const &tool{toolState};
	if (tool.tool != 0)
		ImGui::TextDisabled("%s", STR_C("The Select tool shows the road picked in the view here"));
	else if (tool.marker != nullptr)
		renderRoadpointSelection();
	else if (false == tool.points.empty())
		renderPointsSelection();
	else if (tool.junction != nullptr)
		renderJunctionSelection();
	else if (tool.selected != nullptr)
		renderPieceSelection();
	else
		gesture_rows({{"LMB", "a road piece, a junction, a point where pieces meet, a level crossing or a traffic point"}});
}

// what the road tools draw over the view
struct RoadTool::Overlay
{
	explicit Overlay(RoadTool const &Editor) : editor{Editor} {}

	// pieces of a line needed to draw a path: one for a straight, more the longer a bend is and the nearer it is
	int pieces(segment_data const &Path, glm::dvec3 const &Location) const;
	void drawpath(segment_data const &Path, ImU32 const Color, float const Thickness, int const Samples) const;
	// outline of a road piece: its axis and the edges of its surface
	void drawroad(road_node::state const &State, ImU32 const Color) const;
	void drawpoint(glm::dvec3 const &Point, ImU32 const Color, float const Radius, bool const Filled) const;
	// outline of a junction: the edge of its surface, with the ends of the roads it's made for
	void drawjunction(junction_node::state const &State, ImU32 const Color) const;
	// a circle lying on the ground
	void drawring(glm::dvec3 const &Centre, double const Radius, ImU32 const Color) const;
	void drawlabel(glm::dvec3 const &Point, ImU32 const Color, char const *Text) const;
	// a level crossing or a traffic point. Point: the node it's drawn for, nullptr for one which isn't made yet
	void drawmarker(roadpoint_node::state const &State, roadpoint_node const *Point, ImU32 const Color) const;
	void drawcrossing(roadpoint_node::state const &State, roadpoint_node const *Point, ImU32 const Color, bool const Labelled) const;
	ImU32 marker_color(roadpoint_node const &Point) const;

	// lanes, as the vehicles see them: a line for each, with an arrow pointing where the traffic goes
	void draw_lanes();
	void draw_road_lanes(road_node const &Road, double const Distance) const;
	// Slot: twice the number of the lane, with 1 added for its path at the end of the axis
	void draw_road_lane(road_node const &Road, std::size_t const Slot, double const Distance) const;
	void draw_markers() const;
	void draw_selection() const;

	// what the tools show at the cursor, along with the hint for them
	void draw_roundabout();
	void draw_building();
	void draw_starting();
	void draw_placing();
	void draw_picking();
	// the pieces as they'd go with the dragged point let go here
	void draw_dragging() const;
	// where the lifted points go: a line up or down to each, and the change by the cursor
	void draw_lifting() const;
	char const *building_hint() const;
	std::string picking_hint() const;
	void draw_hint() const;

	RoadTool const &editor;
	ToolState const &tool{editor.toolState};
	road_screen_projection projection;
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 camera{Global.pCamera.Pos};
	std::string hint;
};

int RoadTool::Overlay::pieces(segment_data const &Path, glm::dvec3 const &Location) const
{
	auto const locationDistance{glm::distance(Location, camera)};
	auto const length{glm::distance(Path.points[segment_data::point::start], Path.points[segment_data::point::end])};
	auto step{20.0};
	if (locationDistance < 100.0)
		step = 3.0;
	else if (locationDistance < 300.0)
		step = 8.0;
	return std::clamp(static_cast<int>(length / step), 2, 12);
}

void RoadTool::Overlay::drawpath(segment_data const &Path, ImU32 const Color, float const Thickness, int const Samples) const
{
	auto previous{path_point(Path, 0.0)};
	for (int i = 1; i <= Samples; ++i)
	{
		auto const next{path_point(Path, static_cast<double>(i) / Samples)};
		projection.line(drawlist, previous, next, Color, Thickness);
		previous = next;
	}
}

void RoadTool::Overlay::draw_road_lane(road_node const &Road, std::size_t const Slot, double const Distance) const
{
	auto const against{static_cast<std::size_t>(Road.definition().backward)};
	auto const lane{Slot / 2};
	auto const *track{Road.lane_track(lane, static_cast<int>(Slot % 2))};
	if (track == nullptr || track->m_paths.empty() || (Slot % 2 == 1 && track == Road.lane_track(lane, 0)))
		return;
	auto const &path{track->m_paths.front()};
	auto const color{lane >= against ? kForwardColor : kBackwardColor};
	drawpath(path, color, 2.0f, is_curved(path) ? pieces(path, Road.location()) : 1);
	if (Distance > 300.0 || Road.definition().changing())
		return;
	auto const middle{path_point(path, 0.5)};
	auto direction{path_point(path, 0.52) - middle};
	if (glm::length(direction) < 1e-6)
		return;
	direction = glm::normalize(direction);
	glm::dvec3 const across{direction.z, 0.0, -direction.x};
	auto const tip{middle + direction * 1.2};
	projection.line(drawlist, tip, middle - direction * 0.6 + across * 0.6, color, 2.0f);
	projection.line(drawlist, tip, middle - direction * 0.6 - across * 0.6, color, 2.0f);
}

void RoadTool::Overlay::draw_road_lanes(road_node const &Road, double const Distance) const
{
	// a lane of a piece which gains or loses lanes is a path at each end of the piece; the ways between these are drawn below
	auto const lanecount{Road.definition().lanes.size()};
	auto const parts{Road.lane_parts()};
	for (std::size_t slot = 0; slot < 2 * lanecount; ++slot)
		draw_road_lane(Road, slot, Distance);
	// everybody but the buses goes straight on along these
	auto const against{static_cast<std::size_t>(Road.definition().backward)};
	for (auto const &[lane, path] : parts)
		drawpath(path, lane >= against ? kForwardColor : kBackwardColor, 2.0f, is_curved(path) ? pieces(path, Road.location()) : 1);
	for (auto const *turn : Road.turns())
	{
		if (turn != nullptr && false == turn->m_paths.empty() && Distance < 300.0)
			drawpath(turn->m_paths.front(), kTurnColor, 1.5f, 8);
	}
	// ways from the lanes at one end to the lanes at the other, or the ones of the buses through the bays
	auto const buses{false == parts.empty()};
	for (auto const &way : Road.ways())
		drawpath(way, buses ? kBusColor : kWayColor, 1.5f, pieces(way, Road.location()));
	if (false == buses || Distance > 300.0)
		return;
	for (auto const &way : Road.definition().bay_ways())
	{
		if (ImVec2 screen; projection.project(path_point(Road.definition().bay_path(way, 1), 0.5), screen))
			drawlist->AddText(ImVec2(screen.x + 6.0f, screen.y - 8.0f), kBusColor, "BUS");
	}
}

void RoadTool::Overlay::draw_lanes()
{
	projection.set_limit(road_screen_projection::kLaneVertexLimit);
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		auto const roadDistance{glm::distance(road->location(), camera)};
		if (roadDistance > kLaneRange + 0.5 * glm::distance(road->definition().axis.points[segment_data::point::start], road->definition().axis.points[segment_data::point::end]))
			continue;
		if (false == projection.room(drawlist))
			break;
		draw_road_lanes(*road, roadDistance);
	}
	// ways through the junctions
	for (auto const *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved || glm::distance(junction->location(), camera) > kLaneRange)
			continue;
		for (auto const &way : junction->movements())
			drawpath(way, kWayColor, 1.5f, pieces(way, junction->location()));
	}
	projection.set_limit(road_screen_projection::kVertexLimit);
}

void RoadTool::Overlay::drawroad(road_node::state const &State, ImU32 const Color) const
{
	auto const samples{is_curved(State.axis) || State.taper[0] != State.taper[1] ? pieces(State.axis, State.axis.points[segment_data::point::start]) : 1};
	drawpath(State.axis, Color, 3.0f, samples);
	std::array<glm::dvec3, 2> previous;
	for (int i = 0; i <= samples; ++i)
	{
		auto const t{static_cast<double>(i) / samples};
		auto const position{path_point(State.axis, t)};
		auto const tangent{path_direction(State.axis, t)};
		glm::dvec3 across{tangent.z, 0.0, -tangent.x};
		if (glm::length(across) > 1e-6)
			across = glm::normalize(across);
		auto const halfwidth{0.5 * State.span(t)};
		std::array<glm::dvec3, 2> const edges{position + across * halfwidth, position - across * halfwidth};
		if (i > 0)
		{
			projection.line(drawlist, previous[0], edges[0], Color, 1.5f);
			projection.line(drawlist, previous[1], edges[1], Color, 1.5f);
		}
		previous[0] = edges[0];
		previous[1] = edges[1];
	}
}

void RoadTool::Overlay::drawpoint(glm::dvec3 const &Point, ImU32 const Color, float const Radius, bool const Filled) const
{
	ImVec2 screen;
	if (false == projection.room(drawlist) || false == projection.project(Point, screen) || projection.outside(screen, screen))
		return;
	if (Filled)
		drawlist->AddCircleFilled(screen, Radius, Color);
	else
		drawlist->AddCircle(screen, Radius, Color, 20, 3.0f);
}

void RoadTool::Overlay::drawjunction(junction_node::state const &State, ImU32 const Color) const
{
	auto const outline{State.outline()};
	for (std::size_t i = 0; i < outline.size(); ++i)
		projection.line(drawlist, outline[i], outline[(i + 1) % outline.size()], Color, 2.0f);
	for (auto const &arm : State.arms)
		drawpoint(arm.position, Color, 5.0f, true);
}

void RoadTool::Overlay::drawring(glm::dvec3 const &Centre, double const Radius, ImU32 const Color) const
{
	int const segmentCount{24};
	glm::dvec3 previous{Centre + glm::dvec3{Radius, 0.0, 0.0}};
	for (int i = 1; i <= segmentCount; ++i)
	{
		auto const angle{kFullTurn * i / segmentCount};
		glm::dvec3 const next{Centre + glm::dvec3{Radius * std::cos(angle), 0.0, Radius * std::sin(angle)}};
		projection.line(drawlist, previous, next, Color, 2.0f);
		previous = next;
	}
}

void RoadTool::Overlay::drawlabel(glm::dvec3 const &Point, ImU32 const Color, char const *Text) const
{
	ImVec2 screen;
	if (false == projection.room(drawlist) || false == projection.project(Point, screen) || projection.outside(screen, screen))
		return;
	drawlist->AddText(ImVec2(screen.x + 14.0f, screen.y - 8.0f), Color, Text);
}

void RoadTool::Overlay::drawcrossing(roadpoint_node::state const &State, roadpoint_node const *Point, ImU32 const Color, bool const Labelled) const
{
	// the tracks within the circle are the ones it's closed for, the lines are where the vehicles stop
	drawring(State.position, State.clearance, Color);
	auto const closed{Point != nullptr && Point->closed()};
	if (Point != nullptr)
	{
		for (auto const &stop : Point->stops())
		{
			glm::dvec3 across{stop.direction.z, 0.0, -stop.direction.x};
			if (glm::length(across) < 1e-6)
				continue;
			across = glm::normalize(across) * (0.5 * stop.width);
			projection.line(drawlist, stop.position - across, stop.position + across, closed ? kRefusedColor : Color, 4.0f);
		}
	}
	if (Labelled)
		drawlabel(State.position, Color, closed ? STR_C("crossing, closed") : STR_C("crossing"));
}

void RoadTool::Overlay::drawmarker(roadpoint_node::state const &State, roadpoint_node const *Point, ImU32 const Color) const
{
	drawpoint(State.position, Color, 6.0f, true);
	auto const labelled{glm::distance(State.position, camera) < 200.0};
	switch (State.kind)
	{
	case roadpoint_node::kind_type::crossing:
	{
		drawcrossing(State, Point, Color, labelled);
		break;
	}
	case roadpoint_node::kind_type::spawn:
	{
		drawpoint(State.position, Color, 11.0f, false);
		if (labelled)
			drawlabel(State.position, Color, STR_C("spawn"));
		break;
	}
	case roadpoint_node::kind_type::despawn:
	{
		drawring(State.position, State.radius, Color);
		if (labelled)
			drawlabel(State.position, Color, STR_C("removal"));
		break;
	}
	case roadpoint_node::kind_type::crosswalk:
	{
		drawpoint(State.position, Color, 11.0f, false);
		if (labelled)
			drawlabel(State.position, Color, STR_C("pedestrians"));
		break;
	}
	}
}

ImU32 RoadTool::Overlay::marker_color(roadpoint_node const &Point) const
{
	using enum roadpoint_node::kind_type;
	if (&Point == tool.marker)
		return kSelectedColor;
	switch (Point.definition().kind)
	{
	case spawn:
		return kSpawnColor;
	case despawn:
		return kDespawnColor;
	case crosswalk:
		return kCrosswalkColor;
	default:
		return kCrossingColor;
	}
}

void RoadTool::Overlay::draw_markers() const
{
	for (auto const *point : simulation::Roadpoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || glm::distance(point->location(), camera) > kPointRange)
			continue;
		drawmarker(point->definition(), point, marker_color(*point));
		if (point == tool.marker)
			drawpoint(point->definition().position, kSelectedColor, 15.0f, false);
	}
}

void RoadTool::Overlay::draw_selection() const
{
	if (tool.selected != nullptr && false == tool.selected->m_editorremoved)
	{
		auto const &state{tool.selected->definition()};
		drawroad(state, kSelectedColor);
		drawpoint(state.axis.points[segment_data::point::start], kSelectedColor, 6.0f, true);
		drawpoint(state.axis.points[segment_data::point::end], kSelectedColor, 6.0f, true);
	}
	if (tool.junction != nullptr && false == tool.junction->m_editorremoved)
	{
		drawjunction(tool.junction->definition(), kSelectedColor);
		// the roads are numbered the way the window lists them
		auto const &arms{tool.junction->definition().arms};
		for (std::size_t arm = 0; arm < arms.size(); ++arm)
			drawlabel(arms[arm].position, kSelectedColor, std::to_string(arm + 1).c_str());
	}
}

void RoadTool::Overlay::draw_roundabout()
{
	// the road going around, as wide as its lanes
	auto layout{tool.settings};
	layout.backward = 0;
	layout.forward = std::max(1, layout.forward);
	layout.lanes.clear();
	layout.normalize();
	auto const centre{tool.mouse + glm::dvec3{0.0, tool.offset, 0.0}};
	drawring(centre, tool.ringradius + 0.5 * layout.width(), kPreviewColor);
	drawring(centre, std::max(0.0, tool.ringradius - 0.5 * layout.width()), kPreviewColor);
	hint = STR_C("LMB: put a roundabout here");
}

char const *RoadTool::Overlay::building_hint() const
{
	if (tool.branchroad != nullptr)
		return STR_C("LMB: lead the road out to the cursor, with a junction where it leaves   Esc: give up");
	if (tool.branchjunction != nullptr)
		return STR_C("LMB: lead the road out to the cursor, as another road of the junction   Esc: give up");
	return STR_C("LMB: build up to the cursor   Ctrl: straight ahead   Alt: a gentle arc, not straightened   Esc: finish   Ctrl+Z: undo the last piece");
}

void RoadTool::Overlay::draw_building()
{
	auto const &plan{tool.plan};
	drawpoint(tool.point, kPreviewColor, 6.0f, true);
	if (plan.pieces.empty())
	{
		projection.line(drawlist, tool.point, tool.mouse, kRefusedColor, 2.0f);
		hint = STR(plan.error) + "   ";
	}
	else
	{
		// junctions the road would start or end with
		if (plan.hasstart)
			drawjunction(plan.start.layout, kPreviewColor);
		if (plan.hasend)
			drawjunction(plan.end.layout, kPreviewColor);
	}
	for (auto const &piece : plan.pieces)
	{
		auto state{tool.settings};
		state.axis = piece;
		drawroad(state, kPreviewColor);
	}
	if (plan.snap.valid())
		drawpoint(plan.snap.position, kSnapColor, 14.0f, false);
	hint += building_hint();
}

void RoadTool::Overlay::draw_starting()
{
	auto const end{editor_road::find_end(tool.mouse, kSnapRadius)};
	if (end.valid())
	{
		drawpoint(end.position, kSnapColor, 14.0f, false);
		hint = STR_C("LMB: carry on from this end");
	}
	else if (tool.hashover)
	{
		drawpoint(tool.hover, kSnapColor, 5.0f, true);
		drawpoint(tool.hover, kSnapColor, 14.0f, false);
		hint = STR_C("LMB: lead a road out of here, with a junction");
	}
	else
	{
		hint = STR_C("LMB: set where the road starts; on a loose end of a road to carry it on, on the side of a road or on a junction to lead a road out of it");
	}
}

void RoadTool::Overlay::draw_placing()
{
	if (tool.hastarget)
	{
		drawmarker(tool.target, nullptr, kPreviewColor);
		if (glm::length(tool.targetdirection) > 1e-6)
		{
			// the way the traffic goes on the lane
			auto const direction{glm::normalize(tool.targetdirection)};
			glm::dvec3 const across{direction.z, 0.0, -direction.x};
			auto const tip{tool.target.position + direction * 5.0};
			projection.line(drawlist, tool.target.position, tip, kPreviewColor, 2.0f);
			projection.line(drawlist, tip, tip - direction * 1.2 + across * 0.8, kPreviewColor, 2.0f);
			projection.line(drawlist, tip, tip - direction * 1.2 - across * 0.8, kPreviewColor, 2.0f);
		}
		hint = format(STR_C("LMB: put a %s here"), point_label(tool.target.kind));
		if (false == tool.targetnote.empty())
			hint += "   " + tool.targetnote;
	}
	else
	{
		hint = (tool.targetnote.empty() ? format(STR_C("LMB: put a %s on a road"), point_label(point_kind(tool.placekind))) : tool.targetnote);
	}
}

void RoadTool::Overlay::draw_dragging() const
{
	auto const target{drag_target(tool.dragfrom, tool.mouse)};
	if (glm::distance(target, tool.dragfrom) >= kDragMinimum)
	{
		for (auto const &[road, state] : drag_changes(tool.dragfrom, target))
			drawpath(state.axis, kSelectedColor, 2.5f, is_curved(state.axis) ? 24 : 1);
		drawpoint(target, kSelectedColor, 6.0f, true);
		drawpoint(target, kSelectedColor, 11.0f, false);
	}
}

void RoadTool::Overlay::draw_lifting() const
{
	auto const offset{editor.liftOffset()};
	ImU32 const lifted{IM_COL32(255, 210, 60, 255)};
	for (auto const &point : tool.points)
	{
		glm::dvec3 const target{point.x, point.y + offset, point.z};
		projection.line(drawlist, point, target, lifted, 2.0f);
		drawpoint(target, lifted, 6.0f, true);
	}
	auto const mouse{ImGui::GetIO().MousePos};
	std::array<char, 64> label;
	std::snprintf(label.data(), label.size(), STR_C("%+.2f m, to %.2f m"), offset, tool.points.empty() ? 0.0 : tool.points.front().y + offset);
	drawlist->AddRectFilled(ImVec2(mouse.x + 14.0f, mouse.y - 4.0f), ImVec2(mouse.x + 22.0f + ImGui::CalcTextSize(label.data()).x, mouse.y + 18.0f), IM_COL32(0, 0, 0, 170), 3.0f);
	drawlist->AddText(ImVec2(mouse.x + 18.0f, mouse.y - 2.0f), lifted, label.data());
}

std::string RoadTool::Overlay::picking_hint() const
{
	if (tool.lifting)
		return STR_C("Drag up or down: the height of the selected points   Ctrl: finer   let go: set");
	if (tool.marker != nullptr)
		return STR_C("LMB: select a piece, a junction, a point or a marker   Del: delete   Ctrl+Z: undo");
	if (false == tool.points.empty())
	{
		if (tool.dragging)
			return STR_C("Let go of LMB to put the point here, the pieces keep leaving it in their directions");
		if (tool.dragpoints)
			return STR_C("LMB: select a point (under the terrain too), drag it to move it   Shift+LMB: add a point or take it out   Alt+LMB drag: the height   Del: delete the points   Ctrl+Z: undo");
		return STR_C("LMB: select a point (under the terrain too)   Shift+LMB: add a point or take it out   Alt+LMB drag: the height   Del: delete the points   Ctrl+Z: undo");
	}
	if (tool.selected != nullptr)
		return format(STR_C("LMB: select a piece, a junction or a point (white dot)   %s: split at the cursor   Del: delete   Ctrl+Z: undo"), editor_commands::key_text(editor_commands::command::roads_split));
	if (tool.junction != nullptr)
		return STR_C("LMB: select a piece, a junction or a point (white dot)   Del: delete   Ctrl+Z: undo");
	return tool.dragpoints ? STR_C("LMB: select a piece, a junction, a point (white dot) or a marker; drag a point to move it") : STR_C("LMB: select a piece, a junction, a point (white dot) or a marker");
}

void RoadTool::Overlay::draw_picking()
{
	// points where the pieces meet or end, to pick from
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved || glm::distance(road->location(), camera) > kPointRange)
			continue;
		drawpoint(road->definition().axis.points[segment_data::point::start], kPointColor, 3.5f, true);
		drawpoint(road->definition().axis.points[segment_data::point::end], kPointColor, 3.5f, true);
	}
	if (tool.dragging)
		draw_dragging();
	for (auto const &point : tool.points)
	{
		drawpoint(point, kSelectedColor, 6.0f, true);
		drawpoint(point, kSelectedColor, 11.0f, false);
	}
	if (tool.lifting)
		draw_lifting();
	hint = picking_hint();
}

void RoadTool::Overlay::draw_hint() const
{
	// shown above the place the track tools put their hints at
	ImVec2 const position{editor_ui::view_min().x + 12.0f, editor_ui::view_max().y - 56.0f};
	auto const size{ImGui::CalcTextSize(hint.c_str())};
	drawlist->AddRectFilled(ImVec2(position.x - 6.0f, position.y - 4.0f), ImVec2(position.x + size.x + 6.0f, position.y + size.y + 4.0f), IM_COL32(0, 0, 0, 150), 4.0f);
	drawlist->AddText(position, IM_COL32(255, 255, 255, 230), hint.c_str());
}

void RoadTool::draw_overlay() const
{
	auto const &tool{toolState};
	if (false == tool.lanes && false == tool.window)
		return;

	Overlay overlay{*this};
	if (tool.lanes)
		overlay.draw_lanes();
	if (false == tool.window)
		return;

	overlay.draw_markers();
	overlay.draw_selection();
	if (tool.tool == 1 && tool.ring)
		overlay.draw_roundabout();
	else if (tool.tool == 1)
	{
		if (tool.chain)
			overlay.draw_building();
		else
			overlay.draw_starting();
	}
	else if (tool.tool == 2)
		overlay.draw_placing();
	else
		overlay.draw_picking();
	overlay.draw_hint();
}
