/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the points of the train protection on the tracks, placed and edited in the scenery editor

#include "stdafx.h"
#include "application/editormodeatp.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"

#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "world/Segment.h"
#include "world/Track.h"
#include "world/TrackPoint.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <format>
#include <map>

namespace
{

double constexpr kOverlayRange{1500.0}; // [m] from the camera, the points drawn
double constexpr kLabelRange{250.0}; // [m] the names of the points drawn
float constexpr kPickRadius{14.f}; // [px] of the mouse, a point taken for the one clicked
double constexpr kStake{1.6}; // [m] the height of the mark of a point
double constexpr kArrow{3.0}; // [m] the length of the arrow of the way the trains it faces run

ImU32 constexpr kShp{IM_COL32(255, 170, 40, 255)};
ImU32 constexpr kSelected{IM_COL32(40, 220, 255, 255)};
ImU32 constexpr kHovered{IM_COL32(255, 255, 255, 255)};
ImU32 constexpr kTarget{IM_COL32(255, 170, 40, 140)};

// a rail track a point can be put on
bool usable(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && Track.eType == tt_Normal && false == Track.m_editorremoved && Track.CurrentSegment() != nullptr;
}

glm::dvec3 pointAt(TTrack const &Track, double const Offset)
{
	glm::dvec3 point{0.0};
	glm::vec3 angles{0.f};
	Track.CurrentSegment()->RaPositionGet(Offset, point, angles);
	return point;
}

// [m] from the start of the path of the track, of its place nearest to the point
double offsetOf(TTrack const &Track, glm::dvec3 const &Point)
{
	auto const &segment{*Track.CurrentSegment()};
	auto const length{segment.GetLength()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(length * 2.0)))};
	auto best{0.0};
	auto nearest{glm::distance(pointAt(Track, 0.0), Point)};
	for (int i = 1; i <= steps; ++i)
	{
		auto const offset{length * i / steps};
		if (auto const distance{glm::distance(pointAt(Track, offset), Point)}; distance < nearest)
		{
			nearest = distance;
			best = offset;
		}
	}
	return best;
}

// the way the path of the track goes at the place, towards its end, a unit in the plan
glm::dvec3 wayAt(TTrack const &Track, double const Offset)
{
	auto const length{Track.CurrentSegment()->GetLength()};
	auto way{pointAt(Track, std::min(length, Offset + 0.25)) - pointAt(Track, std::max(0.0, Offset - 0.25))};
	way.y = 0.0;
	return glm::length(way) > 1e-9 ? glm::normalize(way) : glm::dvec3{0.0, 0.0, 1.0};
}

char const *facingLabel(TrackPointFacing const Facing)
{
	switch (Facing)
	{
	case TrackPointFacing::along: return "The trains running towards the end of the track";
	case TrackPointFacing::against: return "The trains running towards the start of the track";
	default: return "The trains running both ways";
	}
}

void drawLabel(ImDrawList *Drawlist, ImVec2 const &At, ImU32 const Colour, std::string const &Text)
{
	auto const size{ImGui::CalcTextSize(Text.c_str())};
	ImVec2 const from{At.x - size.x * 0.5f - 3.f, At.y - size.y - 4.f};
	ImVec2 const to{At.x + size.x * 0.5f + 3.f, At.y};
	Drawlist->AddRectFilled(from, to, IM_COL32(16, 18, 22, 200), 3.f);
	Drawlist->AddText({from.x + 3.f, from.y + 2.f}, Colour, Text.c_str());
}

// an arrow along the plan from the point, the way given
void drawArrow(screen_projection const &Projection, ImDrawList *Drawlist, glm::dvec3 const &From, glm::dvec3 const &Way, ImU32 const Colour)
{
	auto const tip{From + Way * kArrow};
	glm::dvec3 const side{Way.z, 0.0, -Way.x};
	Projection.line(Drawlist, From, tip, Colour, 2.5f);
	Projection.line(Drawlist, tip, tip - Way * 0.8 + side * 0.5, Colour, 2.5f);
	Projection.line(Drawlist, tip, tip - Way * 0.8 - side * 0.5, Colour, 2.5f);
}

// the mark of a point: a stake with the arrows of the ways the trains it faces run
void drawPoint(screen_projection const &Projection, ImDrawList *Drawlist, glm::dvec3 const &Place, glm::dvec3 const &Way, TrackPointFacing const Facing, ImU32 const Colour)
{
	auto const top{Place + glm::dvec3{0.0, kStake, 0.0}};
	Projection.line(Drawlist, Place, top, Colour, 3.f);
	if (Facing != TrackPointFacing::against)
		drawArrow(Projection, Drawlist, top, Way, Colour);
	if (Facing != TrackPointFacing::along)
		drawArrow(Projection, Drawlist, top, -Way, Colour);
}

// a name for a point placed now, of its system, one no other point has
std::string pointName(physics::AtpSystem const System)
{
	static int counter{0};
	std::string name;
	do
	{
		name = std::format("{}_{}", physics::AtpSystemName(System), ++counter);
	} while (simulation::TrackPoints.find(name) != nullptr);
	return name;
}

bool vectorField(char const *Label, glm::dvec3 &Value)
{
	std::array<float, 3> values{static_cast<float>(Value.x), static_cast<float>(Value.y), static_cast<float>(Value.z)};
	ImGui::InputFloat3(Label, values.data(), "%.2f");
	if (false == ImGui::IsItemDeactivatedAfterEdit())
		return false;
	Value = {values[0], values[1], values[2]};
	return true;
}

bool textField(char const *Label, std::string &Value)
{
	std::array<char, 128> buffer{};
	Value.copy(buffer.data(), std::min(Value.size(), buffer.size() - 1));
	ImGui::InputText(Label, buffer.data(), buffer.size(), ImGuiInputTextFlags_CharsNoBlank);
	if (false == ImGui::IsItemDeactivatedAfterEdit())
		return false;
	Value = buffer.data();
	return true;
}

} // namespace

void AtpTool::update()
{
	// a point taken away by a step of the history isn't selected any more
	if (selected != nullptr && selected->m_editorremoved)
		select(nullptr);
}

void AtpTool::forget(scene::basic_node const *Node)
{
	if (Node != nullptr && Node == selected)
		select(nullptr);
}

void AtpTool::select(TrackPoint *Point)
{
	selected = Point;
	if (Point == nullptr)
		return;
	draft = Point->Definition();
	draftOffset = Point->Offset();
}

void AtpTool::AfterHistory()
{
	hovered = nullptr;
	if (selected != nullptr && selected->m_editorremoved)
		selected = nullptr;
	select(selected);
}

void AtpTool::refuse(std::string Text)
{
	status = std::move(Text);
	refused = true;
}

TrackPointFacing AtpTool::facingOf(glm::dvec3 const &Way) const
{
	if (towards == 0)
		return TrackPointFacing::both;
	// the trains running away from the camera run the way from it to the point
	auto toward{targetPlace - view.camera_position()};
	toward.y = 0.0;
	auto const away{glm::dot(toward, Way) >= 0.0};
	return away == (towards == 1) ? TrackPointFacing::along : TrackPointFacing::against;
}

std::string AtpTool::Hover(TTrack const *Track, glm::dvec3 const &Point, bool &Valid)
{
	Valid = false;
	hovered = nullptr;
	target = nullptr;
	// a point near the mouse is selected rather than another put by it
	screen_projection const projection;
	auto best{kPickRadius * kPickRadius};
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->Track() == nullptr)
			continue;
		if (auto const distance{projection.mouse_distance2(point->Place() + glm::dvec3{0.0, kStake, 0.0})}; distance < best)
		{
			best = distance;
			hovered = point;
		}
	}
	if (hovered != nullptr)
	{
		Valid = true;
		return format(STR_C("Click: select the point %s"), hovered->name().c_str());
	}
	if (Track == nullptr)
		return STR("Click a rail track to put an SHP point on it");
	if (false == usable(*Track))
		return STR("An SHP point goes on a plain rail track, not on a switch nor a road");
	auto const offset{offsetOf(*Track, Point)};
	target = Track;
	targetPlace = pointAt(*Track, offset);
	targetWay = wayAt(*Track, offset);
	Valid = true;
	return format(STR_C("Click: an SHP point here, %.1f m from the start of the track"), offset);
}

void AtpTool::Click()
{
	refused = false;
	if (hovered != nullptr)
	{
		select(hovered);
		status.clear();
		return;
	}
	if (target == nullptr)
		return;
	if (auto *point{place(*target, targetPlace, facingOf(targetWay))}; point != nullptr)
		status = format(STR_C("The SHP point %s placed. Ctrl+Z takes it back"), point->name().c_str());
}

TrackPoint *AtpTool::place(TTrack const &Track, glm::dvec3 const &Point, TrackPointFacing const Facing)
{
	if (simulation::Region == nullptr)
		return nullptr;
	TrackPointDefinition definition;
	definition.position = Point;
	if (false == Track.name().empty() && Track.name() != "none")
		definition.track = Track.name();
	definition.facing = Facing;
	definition.system = physics::AtpSystem::shp;
	if (withModel)
		definition.model = ShpResonatorModel();
	auto *point{create(definition)};
	if (point == nullptr)
		return nullptr;
	if (point->Track() == nullptr)
	{
		// the place is on the track, so this doesn't happen; the point stays, to be seen in the list
		refuse(STR("The point lies on no track"));
	}
	TrackPointChanges changes;
	changes.created.push_back(point);
	history.push_trackpoint_snapshot(std::move(changes));
	select(point);
	return point;
}

void AtpTool::commit()
{
	if (selected == nullptr || selected->m_editorremoved || draft == selected->Definition())
		return;
	std::string reason;
	if (false == scene::Layers.editable(selected, &reason))
	{
		refuse(format(STR_C("The point can't be changed: %s"), reason.c_str()));
		select(selected);
		return;
	}
	TrackPointChanges changes;
	changes.changed.emplace_back(selected, selected->Definition());
	apply(*selected, draft);
	history.push_trackpoint_snapshot(std::move(changes));
	select(selected);
	refused = false;
	status.clear();
}

void AtpTool::removeSelected()
{
	if (selected == nullptr)
		return;
	std::string reason;
	if (false == scene::Layers.editable(selected, &reason))
	{
		refuse(format(STR_C("The point can't be removed: %s"), reason.c_str()));
		return;
	}
	TrackPointChanges changes;
	changes.removed.push_back(selected);
	remove(changes.removed);
	history.push_trackpoint_snapshot(std::move(changes));
	status = format(STR_C("The point %s removed. Ctrl+Z takes it back"), selected->name().c_str());
	refused = false;
	selected = nullptr;
}

void AtpTool::focus(TrackPoint const &Point)
{
	if (Point.Track() == nullptr)
		return;
	// from behind the trains it faces, looking the way they run
	auto const facing{Point.Facing()};
	view.fly_to(Point.Place() + glm::dvec3{0.0, 2.0, 0.0}, glm::normalize(glm::dvec3{facing.x, -0.4, facing.z}), 35.0);
}

void AtpTool::TracksChanged(std::vector<TTrack *> const &Tracks)
{
	auto changed{false};
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		auto *track{point->Track()};
		// a point follows a track changed, and one whose track is gone looks for another where it was
		if (track != nullptr && false == Tracks.empty() && false == track->m_editorremoved && std::ranges::find(Tracks, track) == Tracks.end())
			continue;
		point->Hide();
		point->Bind();
		if (point->Track() != nullptr && glm::distance(point->Place(), point->Definition().position) > 0.01)
		{
			// the point goes where its track took it, and is saved there
			auto definition{point->Definition()};
			definition.position = point->Place();
			point->Define(definition);
			point->mark_dirty();
		}
		point->Show();
		changed = true;
	}
	if (changed)
		simulation::TrackPoints.Reindex();
	select(selected);
}

TrackPoint *AtpTool::create(TrackPointDefinition const &Definition)
{
	scene::node_data data;
	data.type = "trackpoint";
	data.range_max = -1.0;
	data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
	data.name = pointName(Definition.system);
	auto *point{new TrackPoint(data)};
	point->Define(Definition);
	point->mark_dirty();
	simulation::TrackPoints.insert(point);
	scene::Layers.count(point->layer(), scene::layer_item::track);
	point->Bind();
	point->Show();
	simulation::TrackPoints.Reindex();
	return point;
}

void AtpTool::apply(TrackPoint &Point, TrackPointDefinition const &Definition)
{
	Point.Hide();
	Point.Define(Definition);
	Point.mark_dirty();
	Point.Bind();
	Point.Show();
	simulation::TrackPoints.Reindex();
}

void AtpTool::remove(std::vector<TrackPoint *> const &Points)
{
	for (auto *point : Points)
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		point->Hide();
		point->Unbind();
		point->m_editorremoved = true;
		scene::Layers.count(point->layer(), scene::layer_item::track, -1);
	}
	simulation::TrackPoints.Reindex();
}

void AtpTool::revive(std::vector<TrackPoint *> const &Points)
{
	for (auto *point : Points)
	{
		if (point == nullptr || false == point->m_editorremoved)
			continue;
		point->m_editorremoved = false;
		point->mark_dirty();
		scene::Layers.count(point->layer(), scene::layer_item::track);
		point->Bind();
		point->Show();
	}
	simulation::TrackPoints.Reindex();
}

void AtpTool::Restore(TrackPointChanges const &Changes, bool const Undo, TrackPointChanges &Opposite)
{
	// what the points are like now is what the opposite step brings back
	Opposite = Changes;
	for (auto &entry : Opposite.changed)
		entry.second = entry.first->Definition();
	remove(Undo ? Changes.created : Changes.removed);
	for (auto const &[point, definition] : Changes.changed)
		apply(*point, definition);
	revive(Undo ? Changes.removed : Changes.created);
}

void AtpTool::draw_overlay() const
{
	if (false == open)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const camera{view.camera_position()};
	for (auto const *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->Track() == nullptr)
			continue;
		auto const distance{glm::distance(point->Place(), camera)};
		if (false == Global.EditorOrtho && distance > kOverlayRange)
			continue;
		auto colour{kShp};
		if (point == selected)
			colour = kSelected;
		else if (point == hovered)
			colour = kHovered;
		drawPoint(projection, drawlist, point->Place(), point->Way(), point->Definition().facing, colour);
		ImVec2 screen;
		if ((point == selected || distance < kLabelRange) && projection.project(point->Place() + glm::dvec3{0.0, kStake + 0.4, 0.0}, screen))
			drawLabel(drawlist, screen, colour, point->name());
	}
	if (target != nullptr && hovered == nullptr)
		drawPoint(projection, drawlist, targetPlace, targetWay, facingOf(targetWay), kTarget);
}

void AtpTool::render_options()
{
	ImGui::TextWrapped("%s", STR_C("The points of the train protection (ATP) on the tracks. LMB on a rail track puts an SHP point there, the track resonator which sets off the cab signal; LMB on a point selects it. "
	                               "A scenery saved with them can't be opened by a simulator older than this one"));
	renderNew();
	renderSelected();
	renderList();
	if (false == status.empty())
	{
		if (refused)
			ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%s", status.c_str());
		else
			ImGui::TextWrapped("%s", status.c_str());
	}
}

void AtpTool::renderNew()
{
	ImGui::SeparatorText(STR_C("New points"));
	ImGui::TextUnformatted(STR_C("System: SHP"));
	std::array<char const *, 3> const choices{STR_C("Both ways"), STR_C("Running away from the camera"), STR_C("Running towards the camera")};
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::Combo("##atptowards", &towards, choices.data(), static_cast<int>(choices.size()));
	item_tooltip("The trains which read the point placed: both ways, or only those running one way. The arrows at the mouse show it");
	ImGui::Checkbox(STR_C("With the model of the resonator"), &withModel);
	item_tooltip("The point gets the model of the SHP resonator (pkp/rezonator.t3d), as rezonator.inc puts it. Its place, rotation and scale are set for the point selected");
}

void AtpTool::renderSelected()
{
	ImGui::SeparatorText(STR_C("Selected point"));
	if (selected == nullptr)
	{
		ImGui::TextDisabled("%s", STR_C("None: LMB on a point selects it"));
		return;
	}
	auto *track{selected->Track()};
	ImGui::Text("%s (%s)", selected->name().c_str(), physics::AtpSystemName(draft.system).data());
	if (track == nullptr)
		ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%s", STR_C("It lies on no track"));
	else
		ImGui::TextUnformatted(format(STR_C("On the track %s, %.1f m from its start"), track->name().empty() ? STR_C("(no name)") : track->name().c_str(), selected->Offset()).c_str());
	auto changed{false};
	if (track != nullptr)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputDouble(STR_C("m from the start of the track"), &draftOffset, 1.0, 10.0, "%.1f");
		if (ImGui::IsItemDeactivatedAfterEdit())
		{
			draftOffset = std::clamp(draftOffset, 0.0, track->CurrentSegment()->GetLength());
			draft.position = pointAt(*track, draftOffset);
			changed = true;
		}
	}
	auto facing{static_cast<int>(draft.facing)};
	std::array<char const *, 3> const facings{STR_C(facingLabel(TrackPointFacing::both)), STR_C(facingLabel(TrackPointFacing::along)), STR_C(facingLabel(TrackPointFacing::against))};
	ImGui::SetNextItemWidth(-1.0f);
	if (ImGui::Combo("##atpfacing", &facing, facings.data(), static_cast<int>(facings.size())))
	{
		draft.facing = static_cast<TrackPointFacing>(facing);
		changed = true;
	}
	if (draft.facing != TrackPointFacing::both && ImGui::Button(STR_C("Turn about")))
	{
		draft.facing = draft.facing == TrackPointFacing::along ? TrackPointFacing::against : TrackPointFacing::along;
		changed = true;
	}
	ImGui::SetNextItemWidth(180.0f);
	changed = textField(STR_C("Memory cell"), draft.memcell) || changed;
	item_tooltip("A cell the scenery switches the point by, read as a train runs over it: what it holds goes to the train with the point. Empty for a point which always acts, as an SHP resonator does");
	ImGui::SetNextItemWidth(180.0f);
	changed = textField(STR_C("Kind"), draft.kind) || changed;
	item_tooltip("What the point is within its system, for a system of points of more kinds. Empty for SHP");
	changed = renderData(draft.data) || changed;
	auto modelled{draft.model.has_value()};
	if (ImGui::Checkbox(STR_C("Model"), &modelled))
	{
		draft.model = modelled ? std::optional<TrackPointModel>{ShpResonatorModel()} : std::nullopt;
		changed = true;
	}
	if (draft.model.has_value())
		changed = renderModel(*draft.model) || changed;
	if (changed)
		commit();
	if (ImGui::Button(STR_C("Show")))
		focus(*selected);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Remove")))
		removeSelected();
}

bool AtpTool::renderData(std::vector<std::pair<std::string, std::string>> &Data)
{
	auto changed{false};
	if (false == ImGui::TreeNode(STR_C("Data of the point")))
		return false;
	item_tooltip("What the point tells the trains beside its system: pairs of a key and a value, as the system takes them. SHP takes none");
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Data.size()); ++i)
	{
		ImGui::PushID(i);
		ImGui::SetNextItemWidth(110.0f);
		changed = textField("##key", Data[i].first) || changed;
		ImGui::SameLine();
		ImGui::SetNextItemWidth(140.0f);
		changed = textField("##value", Data[i].second) || changed;
		ImGui::SameLine();
		if (ImGui::SmallButton("x"))
			erased = i;
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Data.erase(Data.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Add an entry")))
	{
		Data.emplace_back(std::format("key{}", Data.size() + 1), "0");
		changed = true;
	}
	ImGui::TreePop();
	return changed;
}

bool AtpTool::renderModel(TrackPointModel &Model)
{
	auto changed{false};
	ImGui::SetNextItemWidth(220.0f);
	changed = textField(STR_C("File"), Model.file) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = textField(STR_C("Skin"), Model.skin) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = vectorField(STR_C("Offset (m)"), Model.offset) || changed;
	item_tooltip("From the point on the axis of the track: x to the right of the trains it faces, y up, z towards them");
	ImGui::SetNextItemWidth(220.0f);
	changed = vectorField(STR_C("Rotation (degrees)"), Model.rotation) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = vectorField(STR_C("Scale"), Model.scale) || changed;
	return changed;
}

void AtpTool::renderList()
{
	std::size_t count{0};
	for (auto const *point : simulation::TrackPoints.sequence())
		if (point != nullptr && false == point->m_editorremoved)
			++count;
	if (false == ImGui::CollapsingHeader(format(STR_C("The points of the scenery (%zu)###atplist"), count).c_str()))
		return;
	if (count == 0)
	{
		ImGui::TextDisabled("%s", STR_C("None yet"));
		return;
	}
	if (false == ImGui::BeginChild("##atppoints", ImVec2(0.0f, 180.0f), ImGuiChildFlags_Borders))
	{
		ImGui::EndChild();
		return;
	}
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		auto const label{point->Track() == nullptr ? std::format("{} ({})", point->name(), STR("on no track")) : std::format("{} ({}, {})", point->name(), physics::AtpSystemName(point->Definition().system), TrackPointFacingName(point->Definition().facing))};
		if (ImGui::Selectable(label.c_str(), point == selected))
		{
			select(point);
			focus(*point);
		}
	}
	ImGui::EndChild();
}

namespace
{

// a value of a selftest command, empty if it isn't given
std::string selftestValue(std::map<std::string, std::string> const &Values, std::string const &Key)
{
	auto const found{Values.find(Key)};
	return found != Values.end() ? found->second : std::string{};
}

std::string pointText(TrackPoint const &Point)
{
	std::string track{"-"};
	if (Point.Track() != nullptr)
		track = Point.Track()->name();
	return std::format("{} on {} at {:.2f} facing {} model {}", Point.name(), track, Point.Offset(), TrackPointFacingName(Point.Definition().facing), Point.Definition().model.has_value() ? 1 : 0);
}

} // namespace

void AtpTool::selftestPlace(std::map<std::string, std::string> const &Values)
{
	// atpplace track=<name> at=<m from its start> [facing=both|along|against] [model=0]: a point placed there
	auto const *track{simulation::Paths.find(selftestValue(Values, "track"))};
	if (track == nullptr || false == usable(*track))
	{
		WriteLog("SELFTEST atpplace: no such rail track");
		return;
	}
	auto const offset{std::clamp(std::atof(selftestValue(Values, "at").c_str()), 0.0, track->CurrentSegment()->GetLength())};
	withModel = selftestValue(Values, "model") != "0";
	auto const facing{TrackPointFacingNamed(selftestValue(Values, "facing")).value_or(TrackPointFacing::both)};
	if (auto const *point{place(*track, pointAt(*track, offset), facing)}; point != nullptr)
		WriteLog("SELFTEST atpplace: " + pointText(*point));
	else
		WriteLog("SELFTEST atpplace: not placed");
}

void AtpTool::selftestSet(std::map<std::string, std::string> const &Values)
{
	// atpset [at=<m>] [facing=<f>] [memcell=<name>] [kind=<kind>] [model=0|1]: the selected point changed, one step of the history
	if (selected == nullptr)
	{
		WriteLog("SELFTEST atpset: nothing selected");
		return;
	}
	if (auto const at{selftestValue(Values, "at")}; false == at.empty() && selected->Track() != nullptr)
		draft.position = pointAt(*selected->Track(), std::atof(at.c_str()));
	if (auto const facing{TrackPointFacingNamed(selftestValue(Values, "facing"))}; facing.has_value())
		draft.facing = *facing;
	if (Values.contains("memcell"))
		draft.memcell = selftestValue(Values, "memcell");
	if (Values.contains("kind"))
		draft.kind = selftestValue(Values, "kind");
	if (Values.contains("model"))
	{
		draft.model.reset();
		if (selftestValue(Values, "model") == "1")
			draft.model = ShpResonatorModel();
	}
	commit();
	WriteLog("SELFTEST atpset: " + pointText(*selected));
}

void AtpTool::selftestCount() const
{
	std::size_t live{0};
	std::size_t bound{0};
	for (auto const *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		++live;
		if (point->Track() != nullptr)
			++bound;
	}
	WriteLog(std::format("SELFTEST atpcount: {} points, {} on tracks, index {}", live, bound, simulation::TrackPoints.Active() ? 1 : 0));
}

editor_selftest_result AtpTool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (false == Command.starts_with("atp"))
		return editor_selftest_result::unhandled;
	auto const values{selftest_values(Words)};
	if (Command == "atpplace")
		selftestPlace(values);
	else if (Command == "atpselect")
	{
		// atpselect name=<point>
		select(simulation::TrackPoints.find(selftestValue(values, "name")));
		WriteLog("SELFTEST atpselect: " + (selected != nullptr ? selected->name() : std::string{"none"}));
	}
	else if (Command == "atpset")
		selftestSet(values);
	else if (Command == "atpremove")
	{
		removeSelected();
		WriteLog("SELFTEST atpremove: " + status);
	}
	else if (Command == "atpcount")
		selftestCount();
	else
		return editor_selftest_result::unhandled;
	return editor_selftest_result::handled;
}
