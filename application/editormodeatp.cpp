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
#include "application/editormodeatpetcs.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "editor/editorTrack.hpp"

#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "vehicle/etcstrackside.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Segment.h"
#include "world/Track.h"
#include "world/TrackPoint.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string_view>

namespace
{

double constexpr kOverlayRange{1500.0}; // [m] from the camera, the points drawn
double constexpr kLabelRange{250.0}; // [m] the names of the points drawn
float constexpr kPickRadius{10.f}; // [px] of the mouse from the foot of a point, the point taken for the one clicked
float constexpr kDragStart{6.f}; // [px] the mouse goes with the button held before a press is a drag
double constexpr kStake{1.6}; // [m] the height of the mark of a point
double constexpr kPost{0.07}; // [m] half the width of its post
double constexpr kArrow{2.6}; // [m] the length of the arrow of the way the trains it faces run
double constexpr kHead{0.9}; // [m] the length of its head
double constexpr kShaft{0.11}; // [m] half the width of its shaft
double constexpr kBarb{0.42}; // [m] half the width of its head
double constexpr kThick{0.12}; // [m] half its thickness

// [m] the overlap of the route a group at a signal on the track gives: 100 m entered faster than 60 km/h, 50 m slower, Ie-4 § 13
double overlapAt(TTrack const &Track)
{
	auto const speed{Track.velocity_limit()};
	return speed <= 0.0 || speed > 60.0 ? 100.0 : 50.0;
}
double constexpr kBindReach{1500.0}; // [m] ahead of a point, the farthest the signal it's bound to is looked for
double constexpr kCrossingReach{1000.0}; // [m] from the event a crossing warning disc is read by, the farthest the disc is looked for

// the balise groups the tool places: the first four as they were (the panel and the selftests keep their numbers), then the ones
// placed most besides them
enum class BalisePreset
{
	signal, // the authority of the route of the signal ahead
	level, // the order of a level transition
	announcements, // filled in once placed
	marker, // a stop marker of level 2
	infill, // the authority of the signal ahead, 600 m or more before it (Ie-4 § 59)
	shuntingDisc, // the aspect of a shunting disc (Tm) for a train in shunting (packet 132)
	shuntingBorder, // stop in shunting at the border of shunting, the sign W 5 (Ie-1)
	shuntingArea, // a train enters shunting: the mode profile SH
	restriction, // a temporary speed restriction
	neutralSection, // the main circuit breaker open (We 8 - We 9)
	lowerPantographs, // the pantographs down (We 1 - We 3)
	horn, // the horn (W 6, W 6b, W 7)
	crossingDisc, // the crossing as the crossing warning disc (Osp) shows (packet 88), required at the discs (Ir-1a § 3.7)
	count
};
double constexpr kPresetStart{100.0}; // [m] ahead of the group, where what a preset announces starts, picked on the track after

// what a preset of announcements or of shunting tells, the places of its stretches to be picked once it's placed
void presetContent(BalisePreset const Preset, EtcsBaliseContent &Content)
{
	using enum BalisePreset;
	using Condition = physics::EtcsTrackConditionKind;
	auto const condition = [&Content](Condition const Kind, double const Length) { Content.conditions.emplace_back(Kind, kPresetStart, Length, 0); };
	switch (Preset)
	{
	case shuntingDisc: Content.shunting = EtcsBaliseShunting::signal; break;
	case shuntingBorder: Content.shunting = EtcsBaliseShunting::stop; break;
	case shuntingArea: Content.modeAreas.emplace_back(physics::EtcsMode::shunting, kPresetStart, 500.0, physics::etcsvalues::shuntingSpeed); break;
	case restriction: Content.restrictions.emplace_back(kPresetStart, 500.0, 40.0, 0); break;
	case neutralSection: condition(Condition::mainSwitchOff, 50.0); break;
	case lowerPantographs: condition(Condition::lowerPantograph, 50.0); break;
	case horn: condition(Condition::soundHorn, 0.0); break;
	case crossingDisc: Content.crossingDisc = true; break;
	default: break;
	}
}

// the presets as the selftests name them, in their order
std::array<std::string_view, static_cast<std::size_t>(BalisePreset::count)> constexpr kPresetNames{
    "signal", "level", "announcements", "marker", "infill", "shuntingdisc", "shuntingborder", "shuntingarea", "tsr", "neutral", "pantographs", "horn", "crossingdisc"};
double constexpr kShiftReach{60.0}; // [m] a point placed at a signal goes farther back, off a switch, at most
// [m] the place of a signal, the place of the route nearest to its cell found a metre at a time, may be so far off where it stands
double constexpr kPlaceSlack{0.5};
double constexpr kSignalsPeriod{2.0}; // [s] the signals are looked at again after

ImU32 constexpr kShp{IM_COL32(255, 170, 40, 255)};
ImU32 constexpr kEtcs{IM_COL32(250, 225, 40, 255)}; // as yellow as a Eurobalise
ImU32 constexpr kSelected{IM_COL32(40, 220, 255, 255)};
ImU32 constexpr kHovered{IM_COL32(255, 255, 255, 255)};
ImU32 constexpr kTarget{IM_COL32(255, 170, 40, 140)};

// the kinds of the signals an SHP point goes with, in the order of the switches of the panel
std::array<std::string_view, 4> constexpr kSignalKinds{"main", "block", "warning", "crossing"};

// a rail track a point can be put on
bool usable(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && Track.eType == tt_Normal && false == Track.m_editorremoved && Track.CurrentSegment() != nullptr;
}

// a rail track a train runs on to a point or a signal: a plain one or a switch
bool runnable(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && (Track.eType == tt_Normal || Track.eType == tt_Switch) && false == Track.m_editorremoved && Track.CurrentSegment() != nullptr;
}

// the path of the track: of a switch the one given, the one it's set to for none
TSegment const *segmentOf(TTrack const &Track, int const Path)
{
	if (Path >= 0 && Path < 2 && Track.eType == tt_Switch && Track.SwitchExtension != nullptr && Track.SwitchExtension->Segments[Path] != nullptr)
		return Track.SwitchExtension->Segments[Path].get();
	return Track.CurrentSegment().get();
}

glm::dvec3 pointOn(TSegment const &Segment, double const Offset)
{
	glm::dvec3 point{0.0};
	glm::vec3 angles{0.f};
	Segment.RaPositionGet(Offset, point, angles);
	return point;
}

glm::dvec3 pointAt(TTrack const &Track, double const Offset)
{
	return pointOn(*Track.CurrentSegment(), Offset);
}

// [m] from the start of the path, of its place nearest to the point
double offsetOn(TSegment const &Segment, glm::dvec3 const &Point)
{
	auto const length{Segment.GetLength()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(length * 2.0)))};
	auto best{0.0};
	auto nearest{glm::distance(pointOn(Segment, 0.0), Point)};
	for (int i = 1; i <= steps; ++i)
	{
		auto const offset{length * i / steps};
		if (auto const distance{glm::distance(pointOn(Segment, offset), Point)}; distance < nearest)
		{
			nearest = distance;
			best = offset;
		}
	}
	return best;
}

double offsetOf(TTrack const &Track, glm::dvec3 const &Point)
{
	return offsetOn(*Track.CurrentSegment(), Point);
}

// the way the path of the track goes at the place, towards its end, a unit in the plan
glm::dvec3 wayAt(TTrack const &Track, double const Offset)
{
	auto const length{Track.CurrentSegment()->GetLength()};
	auto way{pointAt(Track, std::min(length, Offset + 0.25)) - pointAt(Track, std::max(0.0, Offset - 0.25))};
	way.y = 0.0;
	return glm::length(way) > 1e-9 ? glm::normalize(way) : glm::dvec3{0.0, 0.0, 1.0};
}

// [degrees] the turn of a model of a point about its z axis which tilts it with the cant of the track at the place. the path is
// rolled about the way it goes, its side (-way.z, 0, way.x) down for a positive roll (TSegment::roll_vertex), and a turn of a
// model about its z axis lifts its side x; the frame of a point turns its models as a signal facing the trains it faces
// (TrackPoint), then by their own turn about y
double cantRotation(TTrack const &Track, double const Offset, TrackPointFacing const Facing, double const RotationY)
{
	auto const &segment{*Track.CurrentSegment()};
	auto const roll{glm::degrees(static_cast<double>(segment.GetRoll(std::clamp(Offset, 0.0, segment.GetLength()))))};
	auto const way{wayAt(Track, Offset)};
	auto const facing{Facing == TrackPointFacing::against ? -way : way};
	auto const axis{glm::rotateY(-facing, glm::radians(RotationY))};
	return glm::dot(axis, way) > 0.0 ? roll : -roll;
}

// the names of the items which hold the filter, in any case: at most so many, for a list to pick one from
template <typename Items_> std::vector<std::string> namesHolding(Items_ const &Items, std::string_view const Filter)
{
	std::size_t constexpr limit{200};
	auto const filter{ToLower(std::string{Filter})};
	std::vector<std::string> names;
	for (auto const *item : Items)
	{
		if (names.size() >= limit)
			break;
		if (item == nullptr || item->name().empty() || (false == filter.empty() && ToLower(item->name()).find(filter) == std::string::npos))
			continue;
		names.push_back(item->name());
	}
	return names;
}

// the signals a point may be bound to by name, the nearest to Point first: those the editor knows from the described templates, and
// those known only by their memory cell <name>_sem_mem (the templates of the signals and the discs name it so), Filter a part of
// the name
std::vector<std::string> signalsNamed(std::vector<standing_signal> const &Known, glm::dvec3 const &Point, std::string_view const Filter)
{
	std::size_t constexpr limit{60};
	std::string_view constexpr cellSuffix{"_sem_mem"};
	auto const filter{ToLower(std::string{Filter})};
	auto const wanted = [&filter](std::string const &Name) { return false == Name.empty() && (filter.empty() || ToLower(Name).find(filter) != std::string::npos); };
	std::map<std::string, double, std::less<>> found;
	for (auto const &signal : Known)
		if (wanted(signal.name))
			found.try_emplace(signal.name, glm::distance(signal.position, Point));
	for (auto const *cell : simulation::Memory.sequence())
	{
		if (cell == nullptr || false == cell->name().ends_with(cellSuffix))
			continue;
		auto name{cell->name().substr(0, cell->name().size() - cellSuffix.size())};
		if (wanted(name))
			found.try_emplace(std::move(name), glm::distance(cell->location(), Point));
	}
	std::vector<std::pair<double, std::string>> nearest;
	for (auto const &[name, distance] : found)
		nearest.emplace_back(distance, name);
	std::ranges::sort(nearest);
	std::vector<std::string> names;
	for (auto const &[distance, name] : nearest)
	{
		if (names.size() >= limit)
			break;
		names.push_back(name);
	}
	return names;
}

// the name of a variant as typed, made one the data takes: lower case, without spaces, @ and colons; "off" and "hide" aren't
// ones, they switch the point off
std::string variantName(std::string_view const Typed)
{
	std::string name;
	for (auto const letter : Typed)
	{
		auto const lower{static_cast<char>(std::tolower(static_cast<unsigned char>(letter)))};
		name += std::isalnum(static_cast<unsigned char>(lower)) != 0 || lower == '-' ? lower : '_';
	}
	return name == "off" || name == "hide" ? std::string{} : name;
}

// the model a point of the system gets when it's given one
TrackPointModel defaultModel(physics::AtpSystem const System)
{
	return System == physics::AtpSystem::etcs ? EtcsBaliseModel() : ShpResonatorModel();
}

// the model of an ETCS balise of the definition tilted with the cant at the place it's put to; other models are left as they are
void fitToCant(TrackPointDefinition &Definition, TTrack const &Track, double const Offset)
{
	if (false == Definition.model.has_value() || Definition.model->file != EtcsBaliseModel().file)
		return;
	Definition.model->rotation.z = cantRotation(Track, Offset, Definition.facing, Definition.model->rotation.y);
}

TrackPointFacing facingFor(int const Way)
{
	return Way > 0 ? TrackPointFacing::along : TrackPointFacing::against;
}

// the facing of a point on a track going the way given there, read by the trains running the way Before in the plan
TrackPointFacing facingKept(TrackPointFacing const Facing, glm::dvec3 const &Before, glm::dvec3 const &Way)
{
	if (Facing == TrackPointFacing::both)
		return Facing;
	return facingFor(glm::dot(Before, Way) >= 0.0 ? 1 : -1);
}

bool sameName(std::string const &A, std::string const &B)
{
	return A.size() == B.size() && ToLower(A) == ToLower(B);
}

// a place on the tracks, with the way a train runs there
struct Walker
{
	TTrack *track{nullptr};
	int path{-1}; // of a switch, the path it runs; -1 on a plain track
	double offset{0.0}; // [m] along the path from its start
	int way{1}; // 1 towards the end of the path, -1 towards its start
};

double lengthOf(Walker const &At)
{
	return segmentOf(*At.track, At.path)->GetLength();
}

// the walker onto the track joined at the end it runs to. returns: false where it can't go on: the line ends, a crossing, or a
// switch run onto from its blades, whose path depends on how it's set
bool stepOn(Walker &At)
{
	auto direction{static_cast<double>(At.way)};
	auto *next{At.track->Connected(At.way, direction, At.track->eType == tt_Switch ? At.path : -1)};
	if (next == nullptr || false == runnable(*next))
		return false;
	auto path{-1};
	if (next->eType == tt_Switch)
	{
		if (direction > 0.0 || next->SwitchExtension == nullptr)
			return false;
		auto const &nexts{next->SwitchExtension->pNexts};
		auto const found{std::ranges::find(nexts, At.track)};
		if (found == std::end(nexts))
			return false;
		path = static_cast<int>(found - std::begin(nexts));
	}
	At.track = next;
	At.path = path;
	At.way = direction > 0.0 ? 1 : -1;
	At.offset = At.way > 0 ? 0.0 : lengthOf(At);
	return true;
}

// what is looked for along a stretch of a path the walker runs, from where it is to To; Walked: [m] from the start of the walk to
// it. returns: true once it's found, the walk stops there
using StretchVisit = std::function<bool(Walker const &At, double const To, double const Walked)>;

// the walker run Distance along the tracks, the stretches passed handed to Visit. returns: [m] how far it went, less than Distance
// where the tracks end or split or Visit found what it looked for
double walk(Walker &At, double const Distance, StretchVisit const &Visit)
{
	auto walked{0.0};
	while (true)
	{
		auto const room{At.way > 0 ? lengthOf(At) - At.offset : At.offset};
		auto const run{std::clamp(Distance - walked, 0.0, std::max(0.0, room))};
		auto const to{At.offset + At.way * run};
		if (Visit && Visit(At, to, walked))
			return walked;
		walked += run;
		At.offset = to;
		if (walked >= Distance - 1e-9 || false == stepOn(At))
			return walked;
	}
}

// where the trains reading the signal meet it, the way they run: the place of the route nearest to the signal, from the track they
// read it on, and past an end of that track where the signal stands beyond it, as the AI and the ETCS stop at it
std::optional<Walker> signalPlace(standing_signal const &Signal)
{
	if (Signal.track == nullptr || Signal.facing == 0 || Signal.track->CurrentSegment() == nullptr)
		return std::nullopt;
	// a crossing warning disc of the older templates is read far before it (Tomaszewo: some 460 m), a signal at its cell
	auto const reach{Signal.kind == "crossing" ? kCrossingReach : etcstrackside::kSignalSearch};
	auto const nearest{etcstrackside::NearestOnRoute({Signal.track, -1, offsetOf(*Signal.track, Signal.position), Signal.facing}, Signal.position, reach)};
	Walker const place{nearest.place.track, nearest.place.path, nearest.place.offset, nearest.place.way};
	// at the end of its track the trains run to, it's the start of the track joined there too: a point standing at the joint, on
	// that track, has the signal ahead of it
	auto next{place};
	if (auto const room{place.way > 0 ? lengthOf(place) - place.offset : place.offset}; room < 1e-3 && stepOn(next))
		return next;
	return place;
}

// the walker back from where the trains reading it meet the signal, Distance against the way they run, onto a plain track.
// Passed: the tracks it went over. returns: false where the tracks end or split before
bool walkBack(standing_signal const &Signal, double const Distance, Walker &At, std::vector<TTrack *> &Passed)
{
	Passed.clear();
	if (Signal.track == nullptr || false == runnable(*Signal.track))
		return false;
	auto const place{signalPlace(Signal)};
	if (false == place.has_value())
		return false;
	At = *place;
	At.way = -At.way;
	auto const visit = [&Passed](Walker const &Stretch, double, double) {
		if (Passed.empty() || Passed.back() != Stretch.track)
			Passed.push_back(Stretch.track);
		return false;
	};
	if (walk(At, Distance, visit) < Distance - 1e-6)
		return false;
	// a point lies on a plain track: off a switch it goes farther back
	auto shifted{0.0};
	while (At.track->eType != tt_Normal)
	{
		if (shifted >= kShiftReach || walk(At, 1.0, visit) < 1.0 - 1e-6)
			return false;
		shifted += 1.0;
	}
	return usable(*At.track);
}

// the place of the signal lies on the stretch of the walker, to To, or Behind before its start at most
bool onStretch(Walker const &Stretch, double const To, double const At, double const Behind = 1e-6)
{
	if (Stretch.way > 0)
		return At >= Stretch.offset - Behind && At <= To + 1e-6;
	return At <= Stretch.offset + Behind && At >= To - 1e-6;
}

// [m] along the tracks from the place on, the way given, to where the trains running that way meet the signal; none past Reach
std::optional<double> distanceTo(Walker At, standing_signal const &Signal, double const Reach)
{
	auto const place{signalPlace(Signal)};
	if (false == place.has_value())
		return std::nullopt;
	std::optional<double> result;
	walk(At, Reach, [&place, &result](Walker const &Stretch, double const To, double const Walked) {
		if (auto const behind{Walked > 0.0 ? 1e-6 : kPlaceSlack}; Stretch.track != place->track || place->way != Stretch.way || false == onStretch(Stretch, To, place->offset, behind))
			return false;
		result = Walked + std::max(0.0, (place->offset - Stretch.offset) * Stretch.way);
		return true;
	});
	return result;
}

// the ways the trains reading a point run, 1 towards the end of the path of its track, -1 towards its start
std::vector<int> waysOf(TrackPointFacing const Facing)
{
	switch (Facing)
	{
	case TrackPointFacing::along: return {1};
	case TrackPointFacing::against: return {-1};
	default: return {1, -1};
	}
}

// an older SHP resonator on the track: an event of rezonator.inc, named <name>_shp
bool olderResonator(TTrack &Track)
{
	for (int list = 0; list < 6; ++list)
		for (auto const &[name, handler] : editor_track::events(Track, list))
			if (ToLower(name).ends_with("_shp"))
				return true;
	return false;
}

// a point of the SHP on the track, which the trains running to the signal read within the reach before it
bool shpPointBefore(TTrack &Track, standing_signal const &Signal, double const Reach)
{
	auto const *points{simulation::TrackPoints.On(&Track)};
	return points != nullptr && std::ranges::any_of(*points, [&Track, &Signal, Reach](TrackPoint const *Point) {
		       return Point->Definition().system == physics::AtpSystem::shp &&
		              std::ranges::any_of(waysOf(Point->Definition().facing), [&](int const Way) { return distanceTo({&Track, -1, Point->Offset(), Way}, Signal, Reach).has_value(); });
	       });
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

// a face of the mark of a point, a convex polygon
struct Face
{
	std::array<glm::dvec3, 4> corners{};
	int count{4};
	double shade{1.0}; // of its colour, by the way it faces the light
};

// a prism standing on the convex outline given in the plan, from Low to High
void addPrism(std::vector<Face> &Faces, std::array<glm::dvec3, 4> const &Outline, int const Count, double const Low, double const High)
{
	glm::dvec3 const light{glm::normalize(glm::dvec3{0.45, 0.0, 0.8})};
	glm::dvec3 middle{0.0};
	for (int i = 0; i < Count; ++i)
		middle += Outline[i];
	middle /= static_cast<double>(Count);
	Face top;
	Face bottom;
	top.count = Count;
	bottom.count = Count;
	bottom.shade = 0.4;
	for (int i = 0; i < Count; ++i)
	{
		top.corners[i] = {Outline[i].x, High, Outline[i].z};
		bottom.corners[i] = {Outline[i].x, Low, Outline[i].z};
		auto const &from{Outline[i]};
		auto const &to{Outline[(i + 1) % Count]};
		Face side;
		side.corners = {glm::dvec3{from.x, Low, from.z}, glm::dvec3{to.x, Low, to.z}, glm::dvec3{to.x, High, to.z}, glm::dvec3{from.x, High, from.z}};
		auto outward{0.5 * (from + to) - middle};
		outward.y = 0.0;
		if (glm::length(outward) > 1e-9)
			outward = glm::normalize(outward);
		side.shade = 0.55 + 0.35 * std::max(0.0, glm::dot(outward, light));
		Faces.push_back(side);
	}
	Faces.push_back(top);
	Faces.push_back(bottom);
}

// an arrow in the plan from the point the way given, Height over it: a shaft and a head, both with some thickness
void addArrow(std::vector<Face> &Faces, glm::dvec3 const &From, glm::dvec3 const &Way, double const Height)
{
	glm::dvec3 const side{Way.z, 0.0, -Way.x};
	auto const start{From + Way * (kPost + 0.05)};
	auto const neck{From + Way * (kArrow - kHead)};
	auto const tip{From + Way * kArrow};
	auto const low{Height - kThick};
	auto const high{Height + kThick};
	addPrism(Faces, {start - side * kShaft, neck - side * kShaft, neck + side * kShaft, start + side * kShaft}, 4, low, high);
	addPrism(Faces, {neck - side * kBarb, tip, neck + side * kBarb, glm::dvec3{0.0}}, 3, low, high);
}

// the mark of a point: a post with the arrows of the ways the trains it faces run on its top
std::vector<Face> markOf(glm::dvec3 const &Place, glm::dvec3 const &Way, TrackPointFacing const Facing)
{
	std::vector<Face> faces;
	glm::dvec3 const side{Way.z, 0.0, -Way.x};
	auto const top{Place.y + kStake};
	addPrism(faces, {Place - Way * kPost - side * kPost, Place + Way * kPost - side * kPost, Place + Way * kPost + side * kPost, Place - Way * kPost + side * kPost}, 4, Place.y, top - kThick);
	if (Facing != TrackPointFacing::against)
		addArrow(faces, glm::dvec3{Place.x, 0.0, Place.z}, Way, top);
	if (Facing != TrackPointFacing::along)
		addArrow(faces, glm::dvec3{Place.x, 0.0, Place.z}, -Way, top);
	return faces;
}

// the face on the screen; false if a corner of it is behind the camera
bool projected(screen_projection const &Projection, Face const &Face, std::array<ImVec2, 4> &Screen)
{
	for (int i = 0; i < Face.count; ++i)
		if (false == Projection.project(Face.corners[i], Screen[i]))
			return false;
	return true;
}

ImU32 shaded(ImU32 const Colour, double const Shade)
{
	auto const channel = [Colour, Shade](unsigned const Shift) { return static_cast<ImU32>(std::clamp(static_cast<double>((Colour >> Shift) & 0xFFu) * Shade, 0.0, 255.0)) << Shift; };
	return channel(IM_COL32_R_SHIFT) | channel(IM_COL32_G_SHIFT) | channel(IM_COL32_B_SHIFT) | (Colour & IM_COL32_A_MASK);
}

double faceDepth(Face const &Face, glm::dvec3 const &Camera)
{
	glm::dvec3 middle{0.0};
	for (int i = 0; i < Face.count; ++i)
		middle += Face.corners[i];
	return glm::distance(middle / static_cast<double>(Face.count), Camera);
}

// the polygon of the screen turned clockwise, as the smoothed fill of ImGui takes it
void clockwise(std::array<ImVec2, 4> &Screen, int const Count)
{
	auto area{0.f};
	for (int i = 0; i < Count; ++i)
	{
		auto const &a{Screen[i]};
		auto const &b{Screen[(i + 1) % Count]};
		area += a.x * b.y - b.x * a.y;
	}
	if (area < 0.f)
		std::reverse(Screen.begin(), Screen.begin() + Count);
}

void drawMark(screen_projection const &Projection, ImDrawList *Drawlist, glm::dvec3 const &Place, glm::dvec3 const &Way, TrackPointFacing const Facing, ImU32 const Colour)
{
	auto faces{markOf(Place, Way, Facing)};
	// the farthest first, so the nearer ones cover them
	glm::dvec3 const camera{Global.pCamera.Pos};
	std::ranges::sort(faces, std::greater<>{}, [&camera](Face const &Face) { return faceDepth(Face, camera); });
	auto const outline{shaded(Colour, 0.3)};
	for (auto const &face : faces)
	{
		std::array<ImVec2, 4> screen;
		if (false == projected(Projection, face, screen))
			continue;
		clockwise(screen, face.count);
		Drawlist->AddConvexPolyFilled(screen.data(), face.count, shaded(Colour, face.shade));
		Drawlist->AddPolyline(screen.data(), face.count, outline, ImDrawFlags_Closed, 1.f);
	}
}

// the point of the screen is Margin or less from the edge of the convex polygon
bool nearEdge(std::array<ImVec2, 4> const &Polygon, int const Count, ImVec2 const &Point, float const Margin)
{
	for (int i = 0; i < Count; ++i)
	{
		auto const &a{Polygon[i]};
		auto const &b{Polygon[(i + 1) % Count]};
		ImVec2 const edge{b.x - a.x, b.y - a.y};
		auto const length2{edge.x * edge.x + edge.y * edge.y};
		auto const t{length2 > 1e-6f ? std::clamp(((Point.x - a.x) * edge.x + (Point.y - a.y) * edge.y) / length2, 0.f, 1.f) : 0.f};
		auto const dx{a.x + edge.x * t - Point.x};
		auto const dy{a.y + edge.y * t - Point.y};
		if (dx * dx + dy * dy <= Margin * Margin)
			return true;
	}
	return false;
}

// the point of the screen lies within the convex polygon, or within Margin of its edges
bool inside(std::array<ImVec2, 4> const &Polygon, int const Count, ImVec2 const &Point, float const Margin)
{
	auto positive{false};
	auto negative{false};
	for (int i = 0; i < Count; ++i)
	{
		auto const &a{Polygon[i]};
		auto const &b{Polygon[(i + 1) % Count]};
		auto const cross{(b.x - a.x) * (Point.y - a.y) - (b.y - a.y) * (Point.x - a.x)};
		positive = positive || cross > 0.f;
		negative = negative || cross < 0.f;
	}
	return (false == (positive && negative)) || nearEdge(Polygon, Count, Point, Margin);
}

// the mouse is over the mark of the point or by its foot, where its model stands
bool marked(screen_projection const &Projection, TrackPoint const &Point, ImVec2 const &Mouse)
{
	if (Projection.mouse_distance2(Point.Place()) <= kPickRadius * kPickRadius)
		return true;
	auto const faces{markOf(Point.Place(), Point.Way(), Point.Definition().facing)};
	return std::ranges::any_of(faces, [&Projection, &Mouse](Face const &Face) {
		std::array<ImVec2, 4> screen;
		return projected(Projection, Face, screen) && inside(screen, Face.count, Mouse, 3.f);
	});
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

// three numbers dragged with the mouse, or typed after a double click. Live: they changed while being dragged. returns: they were
// changed and let go
bool dragField(char const *Label, glm::dvec3 &Value, float const Speed, char const *Format, bool &Live)
{
	if (ImGui::DragScalarN(Label, ImGuiDataType_Double, &Value.x, 3, Speed, nullptr, nullptr, Format) && ImGui::IsItemActive())
		Live = true;
	auto const done{ImGui::IsItemDeactivatedAfterEdit()};
	item_tooltip("Drag to change, double click to type a value");
	return done;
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

// a field which can't be left empty, as an empty key, value or file can't be written into the scenery: cleared, it keeps what it had
bool requiredField(char const *Label, std::string &Value)
{
	auto edited{Value};
	if (false == textField(Label, edited) || edited.empty())
		return false;
	Value = std::move(edited);
	return true;
}

// a balise group which gives the authority of the route ahead belongs to the signal it stands at; one ordering level 1 takes
// the train in from a border, which needn't be at a signal
bool needsSignal(TrackPointDefinition const &Definition)
{
	if (Definition.system != physics::AtpSystem::etcs || Definition.kind == kEtcsMarkerKind || false == Definition.signal.empty())
		return false;
	auto const content{ReadEtcsBalise(Definition)};
	auto const level1{content.levelOrder.has_value() && content.levelOrder->Orders(physics::EtcsLevel::level1)};
	return content.authority && false == level1;
}

// a line of the list of the groups the autobind left: the group, the signal nearest to it and why it isn't bound to it
std::string unboundLabel(AtpUnbound const &Entry)
{
	if (Entry.signal.empty())
		return format(STR_C("%s: no signal known"), Entry.point->name().c_str());
	auto label{format(STR_C("%s: %s %.1f m away"), Entry.point->name().c_str(), Entry.signal.c_str(), Entry.distance)};
	if (Entry.locked)
		label += STR(", its layer is locked");
	if (false == Entry.read)
		label += STR(", no track reads the signal: the trains don't see it");
	return label;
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
	std::erase_if(checked, [Node](auto const &Entry) { return Entry.first == Node; });
	if (Node != nullptr && Node == selected)
		select(nullptr);
}

void AtpTool::select(TrackPoint *Point)
{
	// another point is edited from what it always sends, nothing of it picked
	if (Point != selected)
	{
		etcsVariant.clear();
		pick.reset();
	}
	selected = Point;
	if (Point == nullptr)
		return;
	draft = Point->Definition();
	etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
	draftOffset = Point->Offset();
}

void AtpTool::SelectPoint(TrackPoint *Point)
{
	select(Point);
	status.clear();
	refused = false;
	if (Point != nullptr)
		focus(*Point);
}

void AtpTool::AfterHistory()
{
	hovered = nullptr;
	grab = {};
	if (selected != nullptr && selected->m_editorremoved)
		selected = nullptr;
	select(selected);
	// the points came back, went or changed: the problems listed are those of now
	if (checkedAll)
		checkAll();
}

void AtpTool::refuse(std::string Text)
{
	status = std::move(Text);
	refused = true;
}

TrackPointFacing AtpTool::facingOf(glm::dvec3 const &Way) const
{
	using enum TrackPointFacing;
	if (towards == 0)
		return both;
	// the trains running away from the camera run the way from it to the point
	auto toward{targetPlace - view.camera_position()};
	toward.y = 0.0;
	auto const away{glm::dot(toward, Way) >= 0.0};
	return away == (towards == 1) ? along : against;
}

TrackPoint *AtpTool::pointUnderMouse() const
{
	screen_projection const projection;
	auto const &mouse{ImGui::GetIO().MousePos};
	glm::dvec3 const camera{Global.pCamera.Pos};
	TrackPoint *found{nullptr};
	auto nearest{std::numeric_limits<double>::max()};
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->Track() == nullptr)
			continue;
		auto const distance{glm::distance(point->Place(), camera)};
		if ((false == Global.EditorOrtho && distance > kOverlayRange) || distance >= nearest || false == marked(projection, *point, mouse))
			continue;
		nearest = distance;
		found = point;
	}
	return found;
}

std::string AtpTool::Hover(TTrack const *Track, glm::dvec3 const &Point, bool &Valid)
{
	Valid = false;
	target = nullptr;
	pickAt.reset();
	pickTrack.clear();
	if (pick.has_value() && pick->list == EtcsPick::List::routeVia && selected != nullptr)
	{
		// the track a variant of the route is for, one a route from the group can reach
		hovered = nullptr;
		if (Track == nullptr)
			return STR("Click a track the routes ahead of the selected group run over: the variant is sent when the route set runs over it");
		if (false == reachableVia(*Track))
			return format(STR_C("No route from the group runs over the track %s"), Track->name().c_str());
		pickTrack = Track->name();
		Valid = true;
		return format(STR_C("Click: a variant for the routes over the track %s"), pickTrack.c_str());
	}
	if (pick.has_value() && selected != nullptr)
	{
		// a place of the content of the selected group picked on the route ahead of it
		hovered = nullptr;
		pickAt = Track != nullptr ? pickDistance(Track, Point) : std::nullopt;
		Valid = pickAt.has_value();
		if (Valid)
			return format(STR_C("Click: %.0f m ahead of the group %s"), *pickAt, selected->name().c_str());
		return STR("Pick a place on the route ahead of the selected group, as its switches are set; the button again gives it up");
	}
	// a point under the mouse is selected rather than another put by it
	hovered = pointUnderMouse();
	if (hovered != nullptr)
	{
		Valid = true;
		return format(STR_C("Click: select the point %s, drag: move it along the tracks"), hovered->name().c_str());
	}
	if (Track == nullptr)
		return newSystem == physics::AtpSystem::shp ? STR("Click a rail track to put an SHP point on it") : STR("Click a rail track to put an ETCS balise group on it");
	if (false == usable(*Track))
		return STR("A point of the train protection goes on a plain rail track, not on a switch nor a road");
	targetOffset = offsetOf(*Track, Point);
	target = Track;
	targetPlace = pointAt(*Track, targetOffset);
	targetWay = wayAt(*Track, targetOffset);
	Valid = true;
	if (newSystem == physics::AtpSystem::etcs)
		return format(STR_C("Click: an ETCS balise group here, %.1f m from the start of the track"), targetOffset);
	return format(STR_C("Click: an SHP point here, %.1f m from the start of the track"), targetOffset);
}

void AtpTool::Click()
{
	refused = false;
	if (pick.has_value() && pick->list == EtcsPick::List::routeVia)
	{
		if (false == pickTrack.empty() && selected != nullptr)
		{
			etcsVariant = EtcsRouteVariant(pickTrack);
			etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
			pick.reset();
		}
		return;
	}
	if (pick.has_value())
	{
		if (pickAt.has_value() && selected != nullptr)
		{
			ApplyEtcsPick(etcsDraft, *pick, std::round(*pickAt));
			WriteEtcsBalise(etcsDraft, draft, etcsVariant);
			pick.reset();
			commit();
		}
		return;
	}
	if (hovered != nullptr)
	{
		select(hovered);
		status.clear();
		auto const &mouse{ImGui::GetIO().MousePos};
		grab = {};
		grab.active = true;
		grab.pressed = {mouse.x, mouse.y};
		return;
	}
	if (target == nullptr)
		return;
	auto const *point{place(*target, targetOffset, facingOf(targetWay))};
	if (point == nullptr)
		return;
	if (point->Definition().signal.empty())
		status = format(STR_C("The point %s placed. Ctrl+Z takes it back"), point->name().c_str());
	else
		status = format(STR_C("The point %s placed, it belongs to the signal %s. Ctrl+Z takes it back"), point->name().c_str(), point->Definition().signal.c_str());
}

void AtpTool::Drag(TTrack const *Track, glm::dvec3 const &Point)
{
	if (false == grab.active || selected == nullptr)
		return;
	if (auto const &mouse{ImGui::GetIO().MousePos}; false == grab.moved && glm::distance(glm::dvec2{mouse.x, mouse.y}, grab.pressed) <= kDragStart)
		return;
	grab.moved = true;
	// off the rail tracks it stays where it was over one last
	if (Track == nullptr || false == usable(*Track))
		return;
	grab.track = Track;
	grab.offset = offsetOf(*Track, Point);
	grab.place = pointAt(*Track, grab.offset);
	grab.way = wayAt(*Track, grab.offset);
}

void AtpTool::Release()
{
	auto const dropped{grab};
	grab = {};
	if (false == dropped.moved || dropped.track == nullptr || selected == nullptr || dropped.track->m_editorremoved)
		return;
	moveSelected(*dropped.track, dropped.offset);
}

void AtpTool::bindMoved(TTrack const &Track, double const Offset)
{
	if (false == bindNew && draft.signal.empty())
		return;
	std::string_view kind;
	if (draft.system == physics::AtpSystem::etcs)
	{
		// a group which gives no authority isn't given one by a signal it comes to stand before
		auto const content{ReadEtcsBalise(draft)};
		if (draft.kind == kEtcsMarkerKind || (draft.signal.empty() && false == content.authority && false == content.crossingDisc))
			return;
		// the group of a crossing warning disc belongs to the disc ahead, whatever kinds of the signals are chosen
		if (content.crossingDisc)
			kind = "crossing";
	}
	auto bound{draft};
	bind(bound, Track, Offset, kind);
	// a signal the editor doesn't know was given by its name: it stays, unless there's one ahead to take its place
	if (bound.signal.empty() && false == draft.signal.empty() && signalNamed(draft.signal) == nullptr)
		return;
	setSignal(bound.signal);
}

void AtpTool::moveSelected(TTrack const &Track, double const Offset)
{
	if (selected == nullptr)
		return;
	refused = false;
	refreshSignals(false);
	auto const before{selected->Facing()};
	draft = selected->Definition();
	draft.position = pointAt(Track, Offset);
	draft.track = Track.name() != "none" ? Track.name() : std::string{};
	draft.facing = facingKept(draft.facing, before, wayAt(Track, Offset));
	bindMoved(Track, Offset);
	fitToCant(draft, Track, Offset);
	commit();
	if (refused)
		return;
	if (selected->Definition().signal.empty())
		status = format(STR_C("The point %s moved. Ctrl+Z takes it back"), selected->name().c_str());
	else
		status = format(STR_C("The point %s moved, it belongs to the signal %s. Ctrl+Z takes it back"), selected->name().c_str(), selected->Definition().signal.c_str());
}

TrackPoint *AtpTool::place(TTrack const &Track, double const Offset, TrackPointFacing const Facing)
{
	if (simulation::Region == nullptr)
		return nullptr;
	refreshSignals(false);
	TrackPointDefinition definition;
	definition.position = pointAt(Track, Offset);
	if (false == Track.name().empty() && Track.name() != "none")
		definition.track = Track.name();
	definition.facing = Facing;
	definition.system = newSystem;
	if (withModel)
		definition.model = defaultModel(newSystem);
	if (newSystem == physics::AtpSystem::etcs)
		defineBalise(definition, Track, Offset);
	else if (bindNew)
		bind(definition, Track, Offset);
	fitToCant(definition, Track, Offset);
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
	if (std::string reason; false == scene::Layers.editable(selected, &reason))
	{
		refuse(format(STR_C("The point can't be changed: %s"), reason.c_str()));
		select(selected);
		selected->Show();
		return;
	}
	TrackPointChanges changes;
	changes.changed.emplace_back(selected, selected->Definition());
	apply(*selected, draft);
	history.push_trackpoint_snapshot(std::move(changes));
	select(selected);
	checkChanged(*selected);
	refused = false;
	status.clear();
}

void AtpTool::removeSelected()
{
	if (selected == nullptr)
		return;
	if (std::string reason; false == scene::Layers.editable(selected, &reason))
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
		// a point follows a track changed, and one whose track is gone looks for another where it was
		if (auto *track{point->Track()}; track != nullptr && false == Tracks.empty() && false == track->m_editorremoved && std::ranges::find(Tracks, track) == Tracks.end())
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

void AtpTool::refreshSignals(bool const Force)
{
	auto const now{ImGui::GetTime()};
	if (false == Force && now - knownTime < kSignalsPeriod)
		return;
	knownTime = now;
	signals.standing_signals(known, Force);
	knownOn.clear();
	knownPlaces.assign(known.size(), {});
	for (std::size_t i = 0; i < known.size(); ++i)
		if (auto const place{signalPlace(known[i])}; place.has_value())
		{
			knownPlaces[i] = {place->offset, place->way};
			knownOn[place->track].push_back(i);
		}
}

bool AtpTool::takes(standing_signal const &Signal) const
{
	for (std::size_t i = 0; i < kSignalKinds.size(); ++i)
		if (kinds[i] && Signal.kind == kSignalKinds[i])
			return true;
	return false;
}

std::optional<AtpTool::SignalAhead> AtpTool::signalAhead(TTrack const &Track, double const Offset, TrackPointFacing const Facing, std::string_view const Kind) const
{
	auto const wanted = [this, Kind](standing_signal const &Signal) { return Kind.empty() ? takes(Signal) : Signal.kind == Kind; };
	std::optional<SignalAhead> best;
	for (auto const way : waysOf(Facing))
	{
		Walker at{const_cast<TTrack *>(&Track), -1, Offset, way}; // NOSONAR: the walker only reads the tracks, Connected() hands them out non-const
		walk(at, kBindReach, [this, way, &best, &wanted](Walker const &Stretch, double const To, double const Walked) {
			auto const found{knownOn.find(Stretch.track)};
			if (found == knownOn.end())
				return false;
			for (auto const index : found->second)
			{
				auto const &signal{known[index]};
				auto const &place{knownPlaces[index]};
				// a signal where the point stands is ahead of it, though the place found for it be a little behind (kPlaceSlack)
				if (auto const behind{Walked > 0.0 ? 1e-6 : kPlaceSlack}; place.way != Stretch.way || false == wanted(signal) || false == onStretch(Stretch, To, place.offset, behind))
					continue;
				if (auto const distance{Walked + std::max(0.0, (place.offset - Stretch.offset) * Stretch.way)}; false == best.has_value() || distance < best->distance)
					best = SignalAhead{&signal, distance, way};
			}
			return best.has_value() && best->way == way;
		});
	}
	return best;
}

standing_signal const *AtpTool::signalNamed(std::string const &Name) const
{
	if (Name.empty())
		return nullptr;
	auto const found{std::ranges::find_if(known, [&Name](standing_signal const &Signal) { return sameName(Signal.name, Name); })};
	return found != known.end() ? std::to_address(found) : nullptr;
}

void AtpTool::bind(TrackPointDefinition &Definition, TTrack const &Track, double const Offset, std::string_view const Kind) const
{
	auto const ahead{signalAhead(Track, Offset, Definition.facing, Kind)};
	Definition.signal = ahead.has_value() ? ahead->signal->name : std::string{};
}

TrackPointChanges AtpTool::FollowSignal(standing_signal const &Before, standing_signal const &After)
{
	TrackPointChanges changes;
	if (Before.name.empty())
		return changes;
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->Track() == nullptr || false == sameName(point->Definition().signal, Before.name) || false == scene::Layers.editable(point))
			continue;
		// as far before the signal as it stood, the way the trains reading the signal run
		std::optional<double> distance;
		for (auto const way : waysOf(point->Definition().facing))
			if (false == distance.has_value())
				distance = distanceTo({point->Track(), -1, point->Offset(), way}, Before, kBindReach);
		Walker at;
		if (std::vector<TTrack *> passed; false == distance.has_value() || false == walkBack(After, *distance, at, passed))
			continue;
		auto definition{point->Definition()};
		definition.position = pointAt(*at.track, at.offset);
		definition.track = at.track->name() != "none" ? at.track->name() : std::string{};
		if (definition.facing != TrackPointFacing::both)
			definition.facing = facingFor(-at.way);
		definition.signal = After.name;
		if (definition == point->Definition())
			continue;
		changes.changed.emplace_back(point, point->Definition());
		apply(*point, definition);
	}
	select(selected);
	return changes;
}

void AtpTool::defineBalise(TrackPointDefinition &Definition, TTrack const &Track, double const Offset) const
{
	using enum BalisePreset;
	EtcsBaliseContent content;
	auto const preset{static_cast<BalisePreset>(baliseKind)};
	if (preset == signal || preset == infill)
	{
		// at a signal, or the infill before it: the authority of the route it opens
		content.authority = true;
		content.overlap = overlapAt(Track);
		bind(Definition, Track, Offset);
	}
	else if (preset == level)
	{
		using enum physics::EtcsLevel;
		std::array const levels{level0, level1, level2, ntc};
		EtcsBaliseLevelOrder order;
		order.level = levels[std::clamp(transitionLevel, 0, 3)];
		order.distance = transitionDistance;
		order.rbc = transitionRbc;
		content.levelOrder = order;
		// into level 1 the train takes the authority before the border, from this group
		content.authority = order.level == level1;
	}
	else
		presetContent(preset, content);
	// the group of a crossing warning disc belongs to the disc ahead, whatever kinds of the signals are chosen
	if (preset == crossingDisc)
		bind(Definition, Track, Offset, "crossing");
	WriteEtcsBalise(content, Definition);
	if (preset == marker)
		Definition.kind = kEtcsMarkerKind;
}

void AtpTool::placeAtSignals()
{
	refreshSignals(true);
	if (known.empty())
	{
		refuse(STR("No signals found: the signal templates are still being looked for, or the scenery has no signals of the templates"));
		return;
	}
	TrackPointChanges changes;
	std::size_t bound{0};
	std::size_t older{0};
	std::size_t blocked{0};
	for (auto const &signal : known)
	{
		switch (placeAtSignal(signal, changes))
		{
		case Placing::bound: ++bound; break;
		case Placing::blocked: ++blocked; break;
		case Placing::older: ++older; break;
		case Placing::placed:
		case Placing::skipped: break;
		}
	}
	if (newSystem == physics::AtpSystem::shp)
		status = format(STR_C("SHP points placed at %zu signals. Left out: %zu with their point already, %zu with an SHP resonator before them, %zu whose track ends or splits before them"), changes.created.size(), bound, older,
		                blocked);
	else
		status = format(STR_C("ETCS balise groups placed at %zu signals. Left out: %zu with their group already, %zu whose track ends or splits before them"), changes.created.size(), bound, blocked);
	refused = false;
	if (changes.empty())
		return;
	history.push_trackpoint_snapshot(std::move(changes));
}

AtpTool::Placing AtpTool::placeAtSignal(standing_signal const &signal, TrackPointChanges &changes) const
{
	if (false == takes(signal) || signal.track == nullptr || signal.facing == 0)
		return Placing::skipped;
	if (auto const owned = [this, &signal](TrackPoint const *Point) {
		    return Point != nullptr && false == Point->m_editorremoved && Point->Definition().system == newSystem && sameName(Point->Definition().signal, signal.name);
	    };
	    std::ranges::any_of(simulation::TrackPoints.sequence(), owned))
	{
		return Placing::bound;
	}
	Walker at;
	std::vector<TTrack *> passed;
	auto const shp{newSystem == physics::AtpSystem::shp};
	if (false == walkBack(signal, shp ? approach : baliseApproach, at, passed))
	{
		return Placing::blocked;
	}
	if (shp && std::ranges::any_of(passed, [this, &signal](TTrack *Track) { return olderResonator(*Track) || shpPointBefore(*Track, signal, approach + kShiftReach); }))
	{
		return Placing::older;
	}
	TrackPointDefinition definition;
	definition.position = pointAt(*at.track, at.offset);
	definition.track = at.track->name() != "none" ? at.track->name() : std::string{};
	definition.facing = facingFor(-at.way);
	definition.system = newSystem;
	definition.signal = signal.name;
	if (false == shp)
	{
		// a crossing warning disc gives no authority: its group tells the crossing as the disc shows
		EtcsBaliseContent content;
		content.crossingDisc = signal.kind == "crossing";
		content.authority = false == content.crossingDisc;
		if (content.authority)
			content.overlap = overlapAt(*at.track);
		WriteEtcsBalise(content, definition);
	}
	if (withModel)
		definition.model = defaultModel(newSystem);
	fitToCant(definition, *at.track, at.offset);
	changes.created.push_back(create(definition));
	return Placing::placed;
}

void AtpTool::Restore(TrackPointChanges const &Changes, bool const Undo, TrackPointChanges &Opposite)
{
	// what the points are like now is what the opposite step brings back
	Opposite = Changes;
	for (auto &[point, definition] : Opposite.changed)
		definition = point->Definition();
	remove(Undo ? Changes.created : Changes.removed);
	for (auto const &[point, definition] : Changes.changed)
		apply(*point, definition);
	revive(Undo ? Changes.removed : Changes.created);
}

TrackPoint *AtpTool::create(TrackPointDefinition const &Definition)
{
	scene::node_data data;
	data.type = "trackpoint";
	data.range_max = -1.0;
	data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
	data.name = pointName(Definition.system);
	auto made{std::make_unique<TrackPoint>(data)};
	made->Define(Definition);
	made->mark_dirty();
	auto *point{made.release()};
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
		auto colour{point->Definition().system == physics::AtpSystem::etcs ? kEtcs : kShp};
		if (point == selected)
			colour = kSelected;
		else if (point == hovered)
			colour = kHovered;
		drawMark(projection, drawlist, point->Place(), point->Way(), point->Definition().facing, colour);
		ImVec2 screen;
		if ((point == selected || distance < kLabelRange) && projection.project(point->Place() + glm::dvec3{0.0, kStake + 0.5, 0.0}, screen))
			drawLabel(drawlist, screen, colour, point->name());
	}
	drawSpans(drawlist);
	// the selected point is tied to its signal by a line
	if (auto const *signal{selected != nullptr && selected->Track() != nullptr ? signalNamed(selected->Definition().signal) : nullptr}; signal != nullptr)
		projection.line(drawlist, selected->Place() + glm::dvec3{0.0, kStake, 0.0}, signal->position + glm::dvec3{0.0, 3.0, 0.0}, kSelected, 1.5f);
	if (grab.active && grab.moved && grab.track != nullptr && selected != nullptr)
		drawMark(projection, drawlist, grab.place, grab.way, facingKept(selected->Definition().facing, selected->Facing(), grab.way), kTarget);
	else if (target != nullptr && hovered == nullptr && false == grab.active)
		drawMark(projection, drawlist, targetPlace, targetWay, facingOf(targetWay), kTarget);
}

void AtpTool::render_options()
{
	if (selected != nullptr)
		refreshSignals(false);
	renderNew();
	renderSignals();
	renderSelected();
	renderList();
	if (false == status.empty())
	{
		if (refused)
			ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.35f, 1.0f)), "%s", status.c_str());
		else
			ImGui::TextWrapped("%s", status.c_str());
	}
}

void AtpTool::autobind()
{
	refreshSignals(true);
	unbound.clear();
	TrackPointChanges changes;
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->Track() == nullptr || false == needsSignal(point->Definition()))
			continue;
		auto definition{point->Definition()};
		bind(definition, *point->Track(), point->Offset());
		if (auto const editable{scene::Layers.editable(point)}; definition.signal.empty() || false == editable)
		{
			auto &entry{unbound.emplace_back(nearestSignal(*point))};
			entry.locked = false == definition.signal.empty();
			continue;
		}
		changes.changed.emplace_back(point, point->Definition());
		apply(*point, definition);
	}
	auto const bound{static_cast<int>(changes.changed.size())};
	if (false == changes.empty())
		history.push_trackpoint_snapshot(std::move(changes));
	autobound = true;
	select(selected);
	refused = false;
	status = format(STR_C("Balise groups bound to their signals: %d, not bound: %d"), bound, static_cast<int>(unbound.size()));
}

AtpUnbound AtpTool::nearestSignal(TrackPoint &Point) const
{
	AtpUnbound entry;
	entry.point = &Point;
	auto best{std::numeric_limits<double>::max()};
	for (auto const &signal : known)
	{
		auto const distance{glm::distance(signal.position, Point.Place())};
		if (distance >= best)
			continue;
		best = distance;
		entry.signal = signal.name;
		entry.distance = distance;
		entry.read = signal.track != nullptr;
	}
	return entry;
}

void AtpTool::renderAutobind()
{
	if (ImGui::Button(STR_C("Try autobind")))
		autobind();
	item_tooltip("Each balise group which gives the authority of the route ahead and belongs to no signal is bound to the nearest signal of the kinds chosen ahead of it, for the trains it faces. One step of the history. "
	             "The groups it can't bind are listed with the signal nearest to them in a straight line");
	if (false == autobound || unbound.empty())
		return;
	ImGui::TextWrapped("%s", STR_C("Not bound, with the signal nearest in a straight line (LMB: select the group and show it):"));
	for (auto const &entry : unbound)
	{
		if (entry.point->m_editorremoved)
			continue;
		ImGui::PushID(entry.point);
		if (ImGui::Selectable(unboundLabel(entry).c_str(), entry.point == selected))
		{
			select(entry.point);
			focus(*entry.point);
		}
		ImGui::PopID();
	}
}

void AtpTool::renderNew()
{
	ImGui::SeparatorText(STR_C("New points"));
	auto system{static_cast<int>(newSystem)};
	std::array<char const *, 2> const systems{STR_C("SHP: a track resonator"), STR_C("ETCS: a balise group")};
	ImGui::SetNextItemWidth(-1.0f);
	if (ImGui::Combo("##atpsystem", &system, systems.data(), static_cast<int>(systems.size())))
		newSystem = static_cast<physics::AtpSystem>(system);
	if (newSystem == physics::AtpSystem::etcs)
		renderBalise();
	if (false == ImGui::TreeNode(format("%s##atpnew", STR_C("More settings")).c_str()))
		return;
	std::array<char const *, 3> const choices{STR_C("Both ways"), STR_C("Running away from the camera"), STR_C("Running towards the camera")};
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::Combo("##atptowards", &towards, choices.data(), static_cast<int>(choices.size()));
	item_tooltip("The trains which read the point placed: both ways, or only those running one way. The arrows at the mouse show it");
	if (newSystem == physics::AtpSystem::shp)
	{
		ImGui::Checkbox(STR_C("With the model of the resonator"), &withModel);
		item_tooltip("The point gets the model of the SHP resonator (pkp/rezonator.t3d), as rezonator.inc puts it. Its place, rotation and scale are set for the point selected");
	}
	else
	{
		ImGui::Checkbox(STR_C("With the model of the balise"), &withModel);
		item_tooltip("The balise group gets the model of a balise (przytorowe/etcs_balisa) in the middle of the track, 0.17 m down, tilted with the cant of the track. Its place, rotation and scale are set for the point selected");
	}
	ImGui::Checkbox(STR_C("Belongs to the signal ahead"), &bindNew);
	item_tooltip("A point placed or dragged by hand belongs to the nearest signal ahead of it for the trains it faces, of the kinds chosen below. Moved, the signal takes its points along");
	ImGui::TreePop();
}

void AtpTool::renderBalise()
{
	std::array<char const *, static_cast<std::size_t>(BalisePreset::count)> const presets{
	    STR_C("At a signal: the authority of its route"),
	    STR_C("The order of a level transition"),
	    STR_C("Announcements of the track ahead"),
	    STR_C("A stop marker of level 2 (W ETCS 10, 11)"),
	    STR_C("Infill: the authority, 600 m or more before the signal"),
	    STR_C("At a shunting disc (Tm): its aspect for shunting"),
	    STR_C("Border of shunting (W 5): stop in shunting"),
	    STR_C("Into a shunting area: the mode SH"),
	    STR_C("Temporary speed restriction (TSR)"),
	    STR_C("Neutral section (We 8 - We 9)"),
	    STR_C("Lowering the pantographs (We 1 - We 3)"),
	    STR_C("Sound the horn (W 6, W 6b, W 7)"),
	    STR_C("At a crossing warning disc (Osp): its crossing")};
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::Combo("##atpbalise", &baliseKind, presets.data(), static_cast<int>(presets.size()));
	item_tooltip("A balise group at a signal belongs to the signal ahead of it and gives the trains in level 1 the authority of the route the signal opens; the infill is the same group 600 m or more before the signal. One with an order tells the trains to change to a level after the distance given. "
	             "One of announcements tells the trains of the track ahead: track conditions (neutral sections, lowering the pantographs, the horn), speed restrictions, a text; they are filled in once it's placed and selected. "
	             "A stop marker is no balise group: the radio block centre of level 2 ends the authority at the last one before a block with a vehicle on it, where the line has them.\n"
	             "At a shunting disc the group tells a train in shunting the aspect of the disc: Ms1 trips it. At the sign W 5, the border of shunting, facing the trains running out to the line, it trips a train in shunting always. "
	             "Into a shunting area asks the driver to acknowledge the mode SH. The neutral section, the pantographs, the horn and the restriction start 100 m ahead: pick their places on the track once the group is placed");
	if (static_cast<BalisePreset>(baliseKind) != BalisePreset::level)
		return;
	std::array<char const *, 4> const levels{STR_C("Level 0"), STR_C("Level 1"), STR_C("Level 2"), STR_C("SHP (national system)")};
	ImGui::SetNextItemWidth(160.0f);
	ImGui::Combo(STR_C("Level"), &transitionLevel, levels.data(), static_cast<int>(levels.size()));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputInt(STR_C("m to the border"), &transitionDistance, 10, 100);
	transitionDistance = std::clamp(transitionDistance, 0, 5000);
	if (transitionLevel != 2)
		return;
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputInt(STR_C("Radio block centre"), &transitionRbc, 1, 10);
	transitionRbc = std::max(transitionRbc, 1);
}

void AtpTool::renderSignals()
{
	ImGui::SeparatorText(STR_C("At the signals"));
	renderPlaceAtSignals();
	if (false == ImGui::TreeNode(format("%s##atpsignals", STR_C("More settings")).c_str()))
		return;
	ImGui::SetNextItemWidth(120.0f);
	if (newSystem == physics::AtpSystem::shp)
	{
		ImGui::InputDouble(STR_C("m before the signal"), &approach, 10.0, 50.0, "%.0f");
		approach = std::clamp(approach, 10.0, 1000.0);
		item_tooltip("How far before a signal its SHP point goes, along the tracks: 200 m by the rules, 180 to 300 m");
	}
	else
	{
		ImGui::InputDouble(STR_C("m before the signal##balise"), &baliseApproach, 1.0, 10.0, "%.0f");
		baliseApproach = std::clamp(baliseApproach, 10.0, 200.0);
		item_tooltip("How far before a signal its balise group goes, along the tracks: a few metres, so the train reads the signal it passes");
	}
	std::array<char const *, 4> const labels{STR_C("Main signals"), STR_C("Block signals"), STR_C("Warning discs"), STR_C("Crossing discs")};
	toggle_chips("atpkinds", {{labels[0], &kinds[0]}, {labels[1], &kinds[1]}, {labels[2], &kinds[2]}, {labels[3], &kinds[3]}});
	ImGui::TreePop();
}

void AtpTool::renderPlaceAtSignals()
{
	if (newSystem == physics::AtpSystem::shp)
	{
		if (main_button(STR_C("Place SHP points at the signals"), ImVec2(-1.0f, tall_button_height())))
			placeAtSignals();
		item_tooltip("Each signal of the kinds chosen gets an SHP point the distance given before it, unless it has one already or an older SHP resonator (an event of rezonator.inc) stands before it. One step of the history");
		return;
	}
	if (main_button(STR_C("Place ETCS balise groups at the signals"), ImVec2(-1.0f, tall_button_height())))
		placeAtSignals();
	item_tooltip("Each signal of the kinds chosen gets a balise group of level 1 the distance given before it, unless it has one already: it gives the trains the authority of the route the signal opens. One step of the history");
}

std::optional<double> AtpTool::distanceToSignal(TrackPoint const &Point, standing_signal const &Signal) const
{
	if (Point.Track() == nullptr)
		return std::nullopt;
	for (auto const way : waysOf(Point.Definition().facing))
		if (auto const distance{distanceTo({Point.Track(), -1, Point.Offset(), way}, Signal, kBindReach)}; distance.has_value())
			return distance;
	return std::nullopt;
}

void AtpTool::renderBinding()
{
	if (draft.signal.empty())
	{
		ImGui::TextDisabled("%s", STR_C("It belongs to no signal"));
	}
	else if (auto const *signal{signalNamed(draft.signal)}; signal == nullptr)
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.35f, 1.0f)), "%s", format(STR_C("It belongs to the signal %s, which isn't found"), draft.signal.c_str()).c_str());
	}
	else
	{
		std::optional<double> distance;
		for (auto const way : waysOf(draft.facing))
			if (false == distance.has_value())
				distance = distanceTo({selected->Track(), -1, selected->Offset(), way}, *signal, kBindReach);
		if (distance.has_value())
			ImGui::TextUnformatted(format(STR_C("It belongs to the signal %s, %.0f m ahead"), signal->name.c_str(), *distance).c_str());
		else
			ImGui::TextUnformatted(format(STR_C("It belongs to the signal %s, not ahead of it on the tracks"), signal->name.c_str()).c_str());
	}
	if (auto name{draft.signal}; signalField(name))
	{
		setSignal(name);
		commit();
	}
	if (ImGui::Button(STR_C("Bind to the signal ahead")))
	{
		auto const disc{draft.system == physics::AtpSystem::etcs && ReadEtcsBalise(draft).crossingDisc};
		auto bound{draft};
		bind(bound, *selected->Track(), selected->Offset(), disc ? std::string_view{"crossing"} : std::string_view{});
		setSignal(bound.signal);
		// with no signal templates described the editor knows no signals, though the trains still read them by the events
		if (draft.signal.empty())
			refuse(known.empty() ? STR("No signals found: the signal templates are still being looked for, or the scenery has no signals of the templates") : STR("No signal of the kinds chosen ahead of the point"));
		commit();
	}
	if (false == draft.signal.empty())
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Unbind")))
		{
			setSignal({});
			commit();
		}
	}
}

void AtpTool::renderSelected()
{
	if (selected == nullptr)
		return;
	ImGui::SeparatorText(STR_C("Selected point"));
	auto const *track{selected->Track()};
	ImGui::Text("%s (%s)", selected->name().c_str(), physics::AtpSystemName(draft.system).data());
	if (track == nullptr)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.35f, 1.0f)), "%s", STR_C("It lies on no track"));
	else
		ImGui::TextUnformatted(format(STR_C("On the track %s, %.1f m from its start"), track->name().empty() ? STR_C("(no name)") : track->name().c_str(), selected->Offset()).c_str());
	renderProblems();
	auto changed{false};
	if (track != nullptr)
	{
		changed = renderOffset(*track);
	}
	changed = renderFacing() || changed;
	// the model turned with the point keeps leaning with the cant
	if (changed && track != nullptr)
		fitToCant(draft, *track, draftOffset);
	changed = nameField(STR_C("Memory cell"), draft.memcell, false) || changed;
	item_tooltip(R"(A cell the scenery switches the point by with its events (UpdateValues), read as a train runs over it. Its text "off" switches the point off, "hide" switches it off and hides its model; of a balise group of the ETCS, the text selects the variant of its content sent. Empty for a point which always acts the same)");
	changed = renderEvents() || changed;
	changed = renderSystemFields() || changed;
	changed = renderModelOptions(track) || changed;
	if (changed)
		commit();
	if (ImGui::Button(STR_C("Show")))
		focus(*selected);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Remove")))
		removeSelected();
}

bool AtpTool::renderOffset(TTrack const &track)
{
	auto changed{false};
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputDouble(STR_C("m from the start of the track"), &draftOffset, 1.0, 10.0, "%.1f");
	if (ImGui::IsItemDeactivatedAfterEdit())
	{
		draftOffset = std::clamp(draftOffset, 0.0, track.CurrentSegment()->GetLength());
		draft.position = pointAt(track, draftOffset);
		fitToCant(draft, track, draftOffset);
		changed = true;
	}
	renderBinding();
	return changed;
}

bool AtpTool::renderFacing()
{
	auto changed{false};
	auto facing{static_cast<int>(draft.facing)};
	using enum TrackPointFacing;
	std::array<char const *, 3> const facings{STR_C(facingLabel(both)), STR_C(facingLabel(along)), STR_C(facingLabel(against))};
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
	return changed;
}

bool AtpTool::renderSystemFields()
{
	auto changed{false};
	if (draft.system == physics::AtpSystem::etcs)
	{
		changed = renderVariants() || changed;
		RenderEtcsBaliseGroup(draft);
		renderPreview();
		// the telegram field by field: the data of the point follow it
		if (RenderEtcsBalise(etcsDraft, false == draft.signal.empty(), false == etcsVariant.empty(), pick))
		{
			WriteEtcsBalise(etcsDraft, draft, etcsVariant);
			changed = true;
		}
	}
	else
	{
		ImGui::SetNextItemWidth(180.0f);
		changed = textField(STR_C("Kind"), draft.kind) || changed;
		item_tooltip("What the point is within its system, for a system of points of more kinds. Empty for SHP");
		changed = renderData(draft.data) || changed;
	}
	return changed;
}

bool AtpTool::renderModelOptions(TTrack const *track)
{
	auto changed{false};
	if (auto modelled{draft.model.has_value()}; ImGui::Checkbox(STR_C("Model"), &modelled))
	{
		draft.model = modelled ? std::optional<TrackPointModel>{defaultModel(draft.system)} : std::nullopt;
		if (track != nullptr)
			fitToCant(draft, *track, draftOffset);
		changed = true;
	}
	if (draft.model.has_value())
	{
		changed = renderModel(*draft.model) || changed;
		if (track != nullptr && ImGui::Button(STR_C("Tilt with the cant")))
		{
			draft.model->rotation.z = cantRotation(*track, draftOffset, draft.facing, draft.model->rotation.y);
			changed = true;
		}
		item_tooltip("The rotation about z set to the cant of the track at the point, so the model leans as the track does on a curve. A balise of the ETCS gets it by itself as it's placed or moved");
	}
	return changed;
}

bool AtpTool::nameField(char const *Label, std::string &Value, bool const Events)
{
	ImGui::PushID(Label);
	ImGui::SetNextItemWidth(180.0f);
	auto changed{textField("##name", Value)};
	ImGui::SameLine();
	if (ImGui::SmallButton("..."))
	{
		pickFilter = {};
		ImGui::OpenPopup("pick");
	}
	item_tooltip("Pick one of the scenery, by a part of its name");
	ImGui::SameLine();
	ImGui::TextUnformatted(Label);
	if (auto const present{Value.empty() || (Events ? simulation::Events.FindEvent(Value) != nullptr : simulation::Memory.find(Value) != nullptr)}; false == present)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.35f, 1.0f)), "%s", format(STR_C("%s isn't in the scenery"), Value.c_str()).c_str());
	if (ImGui::BeginPopup("pick"))
	{
		ImGui::SetNextItemWidth(220.0f);
		if (ImGui::IsWindowAppearing())
			ImGui::SetKeyboardFocusHere();
		ImGui::InputTextWithHint("##filter", STR_C("A part of the name"), pickFilter.data(), pickFilter.size());
		auto const names{Events ? namesHolding(simulation::Events.sequence(), pickFilter.data()) : namesHolding(simulation::Memory.sequence(), pickFilter.data())};
		if (names.empty())
			ImGui::TextDisabled("%s", STR_C("None"));
		for (auto const &name : names)
		{
			if (false == ImGui::Selectable(name.c_str()))
				continue;
			Value = name;
			changed = true;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}
	ImGui::PopID();
	return changed;
}

void AtpTool::setSignal(std::string_view const Name)
{
	if (draft.system != physics::AtpSystem::etcs)
	{
		draft.signal = Name;
		return;
	}
	auto const always{ReadEtcsBalise(draft)};
	draft.signal = Name;
	WriteEtcsBalise(always, draft);
	etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
}

bool AtpTool::signalField(std::string &Value)
{
	ImGui::PushID("signal");
	ImGui::SetNextItemWidth(180.0f);
	auto changed{textField("##name", Value)};
	ImGui::SameLine();
	if (ImGui::SmallButton("..."))
	{
		pickFilter = {};
		ImGui::OpenPopup("pick");
	}
	item_tooltip("Picks a signal of the scenery, the nearest first, by a part of its name: those the editor knows from the described templates, and those known only by their memory cell <name>_sem_mem");
	ImGui::SameLine();
	ImGui::TextUnformatted(STR_C("Signal"));
	item_tooltip("The name of the signal the point belongs to, typed or picked where the search for the signal ahead doesn't find it; a group of a crossing warning disc reads the cell <name>_sem_mem of the disc");
	if (ImGui::BeginPopup("pick"))
	{
		ImGui::SetNextItemWidth(220.0f);
		if (ImGui::IsWindowAppearing())
			ImGui::SetKeyboardFocusHere();
		ImGui::InputTextWithHint("##filter", STR_C("A part of the name"), pickFilter.data(), pickFilter.size());
		auto const names{signalsNamed(known, selected->Definition().position, pickFilter.data())};
		if (names.empty())
			ImGui::TextDisabled("%s", STR_C("None"));
		for (auto const &name : names)
		{
			if (false == ImGui::Selectable(name.c_str()))
				continue;
			Value = name;
			changed = true;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}
	ImGui::PopID();
	return changed;
}

bool AtpTool::renderEvents()
{
	auto const any{false == draft.event.empty() || false == draft.eventAlong.empty() || false == draft.eventAgainst.empty()};
	ImGui::SetNextItemOpen(any, ImGuiCond_Appearing);
	if (false == ImGui::TreeNode(STR_C("Events as a train runs over it")))
		return false;
	item_tooltip("The events of the scenery run for a train as it runs over the point: to switch a signal, a memory cell, a sound, a message of the scenario");
	auto changed{nameField(STR_C("Either way"), draft.event, true)};
	changed = nameField(STR_C("Towards the end of the track"), draft.eventAlong, true) || changed;
	changed = nameField(STR_C("Towards its start"), draft.eventAgainst, true) || changed;
	std::array<char const *, 2> const conditions{STR_C("Every train driven from a cab"), STR_C("Only a train whose train protection reads the point")};
	auto condition{draft.eventIfRead ? 1 : 0};
	ImGui::SetNextItemWidth(-1.0f);
	if (ImGui::Combo("##eventif", &condition, conditions.data(), static_cast<int>(conditions.size())))
	{
		draft.eventIfRead = condition == 1;
		changed = true;
	}
	item_tooltip("Every train: whatever way the point faces and whatever train protection the train has. Only a train which reads it: one with the system of the point, running the way it faces, the point not switched off");
	ImGui::TreePop();
	return changed;
}

bool AtpTool::renderVariants()
{
	ImGui::SeparatorText(STR_C("Variants of the content"));
	auto variants{EtcsBaliseVariants(draft)};
	if (false == etcsVariant.empty() && std::ranges::find(variants, etcsVariant) == variants.end())
		variants.push_back(etcsVariant);
	std::vector<std::string> names{STR("Always sent")};
	for (auto const &variant : variants)
		names.push_back(VariantLabel(variant));
	std::vector<char const *> labels;
	for (auto const &name : names)
		labels.push_back(name.c_str());
	auto current{0};
	if (auto const found{std::ranges::find(variants, etcsVariant)}; false == etcsVariant.empty() && found != variants.end())
		current = static_cast<int>(found - variants.begin()) + 1;
	ImGui::SetNextItemWidth(200.0f);
	if (ImGui::Combo("##variant", &current, labels.data(), static_cast<int>(labels.size())))
	{
		etcsVariant = current == 0 ? std::string{} : variants[current - 1];
		etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
	}
	item_tooltip("The content edited below: what the group always sends, or a variant, sent besides it while the text of the memory cell of the point is the name of the variant (UpdateValues <cell> <variant> 0 0), or while the route set ahead runs over the track of a variant of the route. A variant adds its conditions, restrictions and areas, and gives its level order and text instead");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Add a variant")))
	{
		newVariant = {};
		ImGui::OpenPopup("newvariant");
	}
	auto changed{false};
	if (false == etcsVariant.empty())
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Remove the variant")))
		{
			RemoveEtcsBaliseVariant(draft, etcsVariant);
			etcsVariant.clear();
			etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
			changed = true;
		}
	}
	renderNewVariantPopup();
	if (pick.has_value() && pick->list == EtcsPick::List::routeVia)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.3f, 1.0f)), "%s", STR_C("Click the track of the route on the scene"));
	if (auto const byCell{std::ranges::any_of(variants, [](std::string const &Variant) { return EtcsRouteVariantTrack(Variant).empty(); })}; byCell && draft.memcell.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.3f, 1.0f)), "%s", STR_C("Without a memory cell the group sends only what it always sends"));
	return changed;
}

void AtpTool::renderNewVariantPopup()
{
	if (ImGui::BeginPopup("newvariant"))
	{
		if (ImGui::IsWindowAppearing())
			ImGui::SetKeyboardFocusHere();
		ImGui::SetNextItemWidth(160.0f);
		ImGui::TextUnformatted(STR_C("Sent by the text of the memory cell:"));
		auto const entered{ImGui::InputTextWithHint("##name", STR_C("works, closed..."), newVariant.data(), newVariant.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
		ImGui::SameLine();
		if (auto const name{variantName(newVariant.data())}; (ImGui::Button(STR_C("Add")) || entered) && false == name.empty())
		{
			etcsVariant = name;
			etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
			ImGui::CloseCurrentPopup();
		}
		ImGui::Separator();
		if (ImGui::Button(STR_C("Sent by the route: pick its track")))
		{
			pick = EtcsPick{EtcsPick::List::routeVia, 0, false};
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("The variant is sent when the route set ahead of the group runs over the track clicked next: the platforms of the track the route leads to, say. Several of them may be sent at once");
		ImGui::EndPopup();
	}
}

bool AtpTool::renderData(std::vector<std::pair<std::string, std::string>> &Data) const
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
		changed = requiredField("##key", Data[i].first) || changed;
		ImGui::SameLine();
		ImGui::SetNextItemWidth(140.0f);
		changed = requiredField("##value", Data[i].second) || changed;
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
	auto live{false};
	ImGui::SetNextItemWidth(220.0f);
	changed = requiredField(STR_C("File"), Model.file) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = textField(STR_C("Skin"), Model.skin) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = dragField(STR_C("Offset (m)"), Model.offset, 0.01f, "%.2f", live) || changed;
	item_tooltip("From the point on the axis of the track: x to the right of the trains it faces, y up, z towards them");
	ImGui::SetNextItemWidth(220.0f);
	changed = dragField(STR_C("Rotation (degrees)"), Model.rotation, 0.5f, "%.1f", live) || changed;
	ImGui::SetNextItemWidth(220.0f);
	changed = dragField(STR_C("Scale"), Model.scale, 0.01f, "%.2f", live) || changed;
	// the model follows the fields while they're dragged; let go, the change is one step of the history
	if (live && false == changed && selected != nullptr)
		selected->Preview(Model);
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
		renderListEntry(point);
	}
	ImGui::EndChild();
	renderAutobind();
	renderCheckAll();
}

void AtpTool::renderListEntry(TrackPoint *point)
{
	auto const &definition{point->Definition()};
	auto label{point->Track() == nullptr ? std::format("{} ({})", point->name(), STR("on no track")) : std::format("{} ({}, {})", point->name(), physics::AtpSystemName(definition.system), TrackPointFacingName(definition.facing))};
	if (false == definition.signal.empty())
		label += std::format(" - {}", definition.signal);
	if (definition.system == physics::AtpSystem::etcs)
		label += std::format(": {}", EtcsBaliseSummary(definition));
	// the points found with problems as they were checked last: red with an error, orange with warnings
	auto const found{std::ranges::find(checked, point, [](auto const &Entry) { return Entry.first; })};
	auto const marked{checkedAll && found != checked.end()};
	if (marked)
	{
		auto const error{std::ranges::any_of(found->second, &AtpProblem::error)};
		ImGui::PushStyleColor(ImGuiCol_Text, error ? ImVec4(1.0f, 0.45f, 0.35f, 1.0f) : ImVec4(1.0f, 0.7f, 0.3f, 1.0f));
	}
	if (ImGui::Selectable(label.c_str(), point == selected))
	{
		select(point);
		focus(*point);
	}
	if (marked)
		ImGui::PopStyleColor();
}

namespace
{

// a value of a selftest command, empty if it isn't given
std::string selftestValue(std::map<std::string, std::string, std::less<>> const &Values, std::string const &Key)
{
	auto const found{Values.find(Key)};
	return found != Values.end() ? found->second : std::string{};
}

std::string pointText(TrackPoint const &Point)
{
	std::string track{"-"};
	if (Point.Track() != nullptr)
		track = Point.Track()->name();
	auto const &definition{Point.Definition()};
	return std::format("{} on {} at {:.2f} facing {} model {} signal {}", Point.name(), track, Point.Offset(), TrackPointFacingName(definition.facing), definition.model.has_value() ? 1 : 0,
	                   definition.signal.empty() ? std::string{"-"} : definition.signal);
}

} // namespace

void AtpTool::selftestPlace(std::map<std::string, std::string, std::less<>> const &Values)
{
	// atpplace track=<name> at=<m from its start> [facing=both|along|against] [model=0] [bind=0]: a point placed there
	auto const *track{simulation::Paths.find(selftestValue(Values, "track"))};
	if (track == nullptr || false == usable(*track))
	{
		WriteLog("SELFTEST atpplace: no such rail track");
		return;
	}
	auto const offset{std::clamp(std::atof(selftestValue(Values, "at").c_str()), 0.0, track->CurrentSegment()->GetLength())};
	withModel = selftestValue(Values, "model") != "0";
	bindNew = selftestValue(Values, "bind") != "0";
	selftestSystem(Values);
	refreshSignals(true);
	auto const facing{TrackPointFacingNamed(selftestValue(Values, "facing")).value_or(TrackPointFacing::both)};
	if (auto const *point{place(*track, offset, facing)}; point != nullptr)
		WriteLog("SELFTEST atpplace: " + pointText(*point));
	else
		WriteLog("SELFTEST atpplace: not placed");
}

void AtpTool::selftestSystem(std::map<std::string, std::string, std::less<>> const &Values)
{
	// system=shp|etcs [kind=signal|level|announcements|marker|infill|shuntingdisc|shuntingborder|shuntingarea|tsr|neutral|pantographs|horn]
	// [level=0|1|2|shp] [distance=<m>] [rbc=<n>]: what is placed next
	newSystem = physics::AtpSystemNamed(selftestValue(Values, "system")).value_or(physics::AtpSystem::shp);
	auto const named{std::ranges::find(kPresetNames, selftestValue(Values, "kind"))};
	baliseKind = named == kPresetNames.end() ? 0 : static_cast<int>(named - kPresetNames.begin());
	auto const level{selftestValue(Values, "level")};
	transitionLevel = level == "shp" ? 3 : std::clamp(std::atoi(level.c_str()), 0, 2);
	if (auto const distance{selftestValue(Values, "distance")}; false == distance.empty() && static_cast<BalisePreset>(baliseKind) == BalisePreset::level)
		transitionDistance = std::atoi(distance.c_str());
	if (auto const rbc{selftestValue(Values, "rbc")}; false == rbc.empty())
		transitionRbc = std::atoi(rbc.c_str());
}

void AtpTool::selftestPick(std::map<std::string, std::string, std::less<>> const &Values)
{
	// atppick list=condition|tsr|mode|border index=<n> end=0|1 track=<name> at=<m along it>: the place of the content of the selected
	// group picked there, as a click on the track does
	auto const *track{simulation::Paths.find(selftestValue(Values, "track"))};
	if (selected == nullptr || track == nullptr)
	{
		WriteLog("SELFTEST atppick: no point selected or no such track");
		return;
	}
	using enum EtcsPick::List;
	std::map<std::string, EtcsPick::List, std::less<>> const lists{
	    {"condition", condition}, {"tsr", restriction}, {"mode", modeArea}, {"border", levelBorder}, {"disc", crossingDisc}};
	auto const list{lists.find(selftestValue(Values, "list"))};
	pick = EtcsPick{list != lists.end() ? list->second : condition, std::atoi(selftestValue(Values, "index").c_str()), selftestValue(Values, "end") == "1"};
	pickAt = pickDistance(track, pointAt(*track, std::atof(selftestValue(Values, "at").c_str())));
	WriteLog(pickAt.has_value() ? std::format("SELFTEST atppick: {:.1f} m ahead of {}", *pickAt, selected->name()) : std::string{"SELFTEST atppick: off the route ahead"});
	Click();
	WriteLog("SELFTEST atppick: " + TrackPointText(selected->Definition()));
}

void AtpTool::selftestSet(std::map<std::string, std::string, std::less<>> const &Values)
{
	// atpset [at=<m>] [facing=<f>] [memcell=<name>] [signal=<name>] [kind=<kind>] [event=<name>] [eventalong=<name>] [eventagainst=<name>]
	// [eventif=any|read] [variant=<name>] [routevia=<track>] [model=0|1] [offset=x,y,z]: the selected point changed, one step; the
	// variant of a balise group (of the cell, or of the route over the track) is the one edited from then on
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
	if (Values.contains("signal"))
		setSignal(selftestValue(Values, "signal"));
	if (Values.contains("kind"))
		draft.kind = selftestValue(Values, "kind");
	for (auto const &[key, field] : {std::pair{"event", &draft.event}, std::pair{"eventalong", &draft.eventAlong}, std::pair{"eventagainst", &draft.eventAgainst}})
		if (Values.contains(key))
			*field = selftestValue(Values, key);
	if (Values.contains("eventif"))
		draft.eventIfRead = selftestValue(Values, "eventif") == "read";
	if (Values.contains("variant"))
	{
		etcsVariant = variantName(selftestValue(Values, "variant"));
		etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
	}
	if (Values.contains("routevia"))
	{
		etcsVariant = EtcsRouteVariant(selftestValue(Values, "routevia"));
		etcsDraft = ReadEtcsBaliseVariant(draft, etcsVariant);
	}
	if (Values.contains("model"))
	{
		draft.model.reset();
		if (selftestValue(Values, "model") == "1")
			draft.model = defaultModel(draft.system);
	}
	if (auto const offset{selftestValue(Values, "offset")}; false == offset.empty() && draft.model.has_value())
	{
		glm::dvec3 value{0.0};
		if (std::sscanf(offset.c_str(), "%lf,%lf,%lf", &value.x, &value.y, &value.z) == 3) // NOSONAR: a selftest argument, three numbers
			draft.model->offset = value;
	}
	commit();
	WriteLog("SELFTEST atpset: " + pointText(*selected));
}

void AtpTool::selftestMove(std::map<std::string, std::string, std::less<>> const &Values)
{
	// atpmove track=<name> at=<m from its start>: the selected point dragged there
	auto const *track{simulation::Paths.find(selftestValue(Values, "track"))};
	if (selected == nullptr || track == nullptr || false == usable(*track))
	{
		WriteLog("SELFTEST atpmove: nothing selected or no such rail track");
		return;
	}
	refreshSignals(true);
	moveSelected(*track, std::clamp(std::atof(selftestValue(Values, "at").c_str()), 0.0, track->CurrentSegment()->GetLength()));
	WriteLog("SELFTEST atpmove: " + pointText(*selected));
}

void AtpTool::selftestCount() const
{
	std::size_t live{0};
	std::size_t bound{0};
	std::size_t signalled{0};
	for (auto const *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		++live;
		if (point->Track() != nullptr)
			++bound;
		if (false == point->Definition().signal.empty())
			++signalled;
	}
	WriteLog(std::format("SELFTEST atpcount: {} points, {} on tracks, {} of signals, index {}", live, bound, signalled, simulation::TrackPoints.Active() ? 1 : 0));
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
		selftestSelect(values);
	}
	else if (Command == "atpset")
		selftestSet(values);
	else if (Command == "atpmove")
		selftestMove(values);
	else if (Command == "atpsignals")
	{
		selftestSignals(values);
	}
	else if (Command == "atpremove")
	{
		removeSelected();
		WriteLog("SELFTEST atpremove: " + status);
	}
	else if (Command == "atpcount")
		selftestCount();
	else if (Command == "atpmessage")
		selftestMessage();
	else if (Command == "atpsignalnames")
	{
		selftestSignalNames(values);
	}
	else if (Command == "atpcheck")
		selftestCheck();
	else if (Command == "atpautobind")
	{
		selftestAutobind();
	}
	else if (Command == "atppick")
		selftestPick(values);
	else
		return editor_selftest_result::unhandled;
	return editor_selftest_result::handled;
}

void AtpTool::selftestSelect(std::map<std::string, std::string, std::less<>> const &values)
{
// atpselect name=<point>
select(simulation::TrackPoints.find(selftestValue(values, "name")));
WriteLog("SELFTEST atpselect: " + (selected != nullptr ? pointText(*selected) : std::string{"none"}));
}

void AtpTool::selftestSignals(std::map<std::string, std::string, std::less<>> const &values)
{
// atpsignals [system=shp|etcs] [distance=<m>] [crossing=1]: the SHP points or the balise groups placed at the signals, at the
// crossing warning discs too with crossing=1
selftestSystem(values);
kinds[3] = selftestValue(values, "crossing") == "1";
if (auto const distance{selftestValue(values, "distance")}; false == distance.empty())
	(newSystem == physics::AtpSystem::shp ? approach : baliseApproach) = std::atof(distance.c_str());
placeAtSignals();
WriteLog("SELFTEST atpsignals: " + status);
}

void AtpTool::selftestSignalNames(std::map<std::string, std::string, std::less<>> const &values) const
{
// atpsignalnames [filter=<part>]: the first signals the selected point may be bound to by name, the nearest first
auto const names{selected != nullptr ? signalsNamed(known, selected->Definition().position, selftestValue(values, "filter")) : std::vector<std::string>{}};
std::string text;
for (std::size_t i = 0; i < names.size() && i < 5; ++i)
	text += (i > 0 ? ", " : "") + names[i];
WriteLog(std::format("SELFTEST atpsignalnames: {} found: {}", names.size(), text));
}

void AtpTool::selftestAutobind()
{
// atpautobind: Try autobind, what it bound and the list of the groups it left
autobind();
WriteLog("SELFTEST atpautobind: " + status);
for (auto const &entry : unbound)
	WriteLog("SELFTEST atpautobind: " + unboundLabel(entry));
}
