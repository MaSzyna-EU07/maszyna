/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http:
*/

#include "stdafx.h"
#include "editor/editorTrack.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorAlignmentStore.hpp"

#include "world/Track.h"
#include "vehicle/DynObj.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "editor/editorIncludeInfo.hpp"
#include "world/Event.h"
#include "world/MemCell.h"
#include "rendering/renderer.h"
#include "utilities/utilities.h"
#include "utilities/parser.h"
#include "utilities/Logs.h"
#include "utilities/asciiname.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <deque>
#include <format>
#include <map>
#include <numeric>
#include <functional>
#include <cstdlib>
#include <sstream>
#include <string_view>
#include <tuple>
#include <unordered_set>

namespace
{

using geometry::bezier;
using geometry::chord_length;
using geometry::cross;
using geometry::plan_of;
using geometry::reversed;
using geometry::signed_angle;
using geometry::turned;

double const kSamePoint{geometry::same_point};

segment_data::point point_index(editor_track::point_kind const Kind)
{
	switch (Kind)
	{
	case editor_track::point_kind::start: return segment_data::point::start;
	case editor_track::point_kind::control1: return segment_data::point::control1;
	case editor_track::point_kind::control2: return segment_data::point::control2;
	default: return segment_data::point::end;
	}
}

bool has_switch_paths(TTrack const &Track)
{
	return Track.SwitchExtension != nullptr && (Track.eType == tt_Switch || Track.eType == tt_Cross);
}

void add_unique(std::vector<TTrack *> &Tracks, TTrack *Track)
{
	if (Track != nullptr && std::ranges::find(Tracks, Track) == Tracks.end())
		Tracks.emplace_back(Track);
}

// how much longer than a third of the chord a first control vector is made to keep the bend of the second one, past the 2 cm the
// simulator takes for a straight
double const kBentOff{0.025};

// whether the simulator draws the path bent: it takes one with its first control vector within 2 cm of a third of the chord for a
// straight
bool drawn_bent(segment_data const &Path)
{
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	return (control1 != glm::dvec3{} || control2 != glm::dvec3{}) && false == TTrack::straightened(Path.points[segment_data::point::start], control1, Path.points[segment_data::point::end]);
}

// how far a second control vector stands off the chord of the path, sideways and in height; off by this much it bends the path
double off_chord(segment_data const &Path, glm::dvec3 const &Control2)
{
	auto const chord{Path.points[segment_data::point::end] - Path.points[segment_data::point::start]};
	auto const length{glm::length(chord)};
	if (length < 1e-6)
		return 0.0;
	auto const axis{chord / length};
	return glm::length(Control2 - axis * glm::dot(Control2, axis));
}
double const kOffChord{0.02};

// whether an edit at the end of a path, which set its second vector, is what took that vector off the chord: a path drawn straight is
// kept bent only then, one whose second vector was off the chord already is left to the simulator as it is
bool took_off_chord(double const Before, segment_data const &Path)
{
	return Before < kOffChord && off_chord(Path, Path.points[segment_data::point::control2]) >= kOffChord;
}

// a path the simulator would draw straight, its first control vector lying along the chord, though the second one is off it: the
// first one made longer by just past the tolerance, so the bend is drawn, saved and read back as one. Its direction is kept, so is
// the tangent at the start and the joint there; the path moves along itself by under a centimetre. Called where an edit sets the
// second vector, or keeps a path drawn bent so. Undo: the second one back along the chord, a first one made longer here goes back to
// a third of the chord, its direction kept too
void keep_bent(TTrack const &Track, segment_data &Path, bool const Undo)
{
	if (Track.eType == tt_Cross)
		return;
	auto const &start{Path.points[segment_data::point::start]};
	auto const &end{Path.points[segment_data::point::end]};
	auto &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	auto const length{glm::distance(start, end)};
	if (length < 1e-6 || control1 == glm::dvec3{} || control2 == glm::dvec3{})
		return;
	if (off_chord(Path, control2) < kOffChord)
	{
		if (auto const third{glm::normalize(control1) * (length / 3.0)}; Undo && std::abs(glm::length(control1) - (length / 3.0 + kBentOff)) < 0.005 && TTrack::straightened(start, third, end))
			control1 = third;
		return;
	}
	if (TTrack::straightened(start, control1, end))
		control1 = glm::normalize(control1) * (length / 3.0 + kBentOff);
}

glm::dvec3 path_tangent(segment_data const &Path, bool const Atend)
{
	auto const &start{Path.points[segment_data::point::start]};
	auto const &end{Path.points[segment_data::point::end]};
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	if (false == Atend)
		return control1 != glm::dvec3{} ? control1 : (end + control2) - start;
	return control2 != glm::dvec3{} ? -control2 : end - (start + control1);
}

double path_radius(segment_data const &Path, double const T)
{
	if (Path.points[segment_data::point::control1] == glm::dvec3{} && Path.points[segment_data::point::control2] == glm::dvec3{})
		return 0.0;
	auto const curvature{std::abs(bezier{Path}.plan_curvature(T))};
	return curvature > 1e-7 ? 1.0 / curvature : 0.0;
}

// the direction, the radius and the side of the turn a chain has at the end of the path, leaving a joint there or coming to it
void courseAtEnd(segment_data const &Path, bool const Atend, bool const Leaving, glm::dvec3 &Direction, double &Radius, int &Turn)
{
	// measured on the piece at the end where the path has them: the path only approximates them, its curvature off at its ends,
	// R 300.9 at the end of the diverging track of a switch of R 300
	auto const *end{&Path};
	if (false == Path.pieces.empty())
		end = Atend ? &Path.pieces.back() : &Path.pieces.front();
	auto const tangent{glm::normalize(path_tangent(*end, Atend))};
	auto const along{Leaving != Atend};
	Direction = along ? tangent : -tangent;
	Radius = path_radius(*end, Atend ? 1.0 : 0.0);
	// the side it turns to as the chain runs, the path gone against its points turning the other way
	Turn = 0;
	if (Radius > 0.0)
	{
		auto const curvature{bezier{*end}.plan_curvature(Atend ? 1.0 : 0.0)};
		Turn = (curvature > 0.0) == along ? 1 : -1;
	}
}

bool adjoining_direction(TTrack const *Neighbour, glm::dvec3 const &Joint, bool const Leaving, glm::dvec3 &Direction, double &Radius, int &Turn)
{
	if (Neighbour == nullptr)
		return false;
	for (auto const &path : Neighbour->m_paths)
	{
		for (auto const atend : {false, true})
		{
			if (auto const &point{path.points[atend ? segment_data::point::end : segment_data::point::start]}; glm::distance(point, Joint) > kSamePoint)
				continue;
			courseAtEnd(path, atend, Leaving, Direction, Radius, Turn);
			return true;
		}
	}
	return false;
}

// the element of a stored design a regular track lies along from end to end: its curvature as designed rather than as the path
// approximates it, an arc of its radius however short it is, or a transition. None where the track lies along no design, or across
// the joint of two of its elements
std::optional<alignment::element> designed_element(TTrack const &Track)
{
	if (Track.eType != tt_Normal || Track.m_paths.empty())
		return std::nullopt;
	auto const found{alignment_store::on_track(Track)};
	if (false == found.has_value())
		return std::nullopt;
	bezier const curve{Track.m_paths.front()};
	for (auto const t : {0.1, 0.9})
		if (auto const at{alignment_store::on_record(found->record, curve.point(t), 0.05)}; false == at.has_value() || at->element != found->element)
			return std::nullopt;
	auto const &elements{alignment_store::records()[static_cast<std::size_t>(found->record)].result.elements};
	if (found->element < 0 || found->element >= static_cast<int>(elements.size()))
		return std::nullopt;
	return elements[static_cast<std::size_t>(found->element)];
}

// a stretch of a curve along the run of its paths: its length, its curvature at its start and at its end, unsigned
struct curve_piece
{
	double length{0.0};
	double from{0.0};
	double to{0.0};
};

// the curvature of an element of a design at its start and at its end, unsigned
std::pair<double, double> element_curvatures(alignment::element const &Element)
{
	auto const [start, end]{alignment::end_curvatures(Element)};
	return {std::abs(start), std::abs(end)};
}

// 1 for a turn to the one side, -1 to the other, 0 for none
int turn_sign(double const Turn)
{
	if (Turn > 1e-9)
		return 1;
	return Turn < -1e-9 ? -1 : 0;
}

// the piece of a path lying along no design, its curvature as at its middle where it barely changes along it
void addOwnPiece(segment_data const &Path, bool const Forward, double const Length, std::vector<curve_piece> &Pieces)
{
	auto const curvature_at = [&Path, Forward](double const T) {
		auto const radius{path_radius(Path, Forward ? T : 1.0 - T)};
		return radius > 0.0 ? 1.0 / radius : 0.0;
	};
	auto const start{curvature_at(0.0)};
	if (auto const end{curvature_at(1.0)}; std::abs(start - end) <= 0.1 * std::max(start, end))
		Pieces.emplace_back(Length, curvature_at(0.5), curvature_at(0.5));
	else
		Pieces.emplace_back(Length, start, end);
}

// the pieces of the elements of a design between two chainages of it, in the order of the run
std::vector<curve_piece> elementPieces(std::vector<alignment::element> const &Elements, double const First, double const Last)
{
	auto const low{std::min(First, Last)};
	auto const high{std::max(First, Last)};
	std::vector<curve_piece> own;
	for (auto const &element : Elements)
	{
		auto const from{std::max(low, element.chainage)};
		auto const to{std::min(high, element.chainage + element.length)};
		if (to - from < 1e-6)
			continue;
		auto const [start, end]{element_curvatures(element)};
		auto const at = [&element, begin = start, finish = end](double const Chainage) { return element.length > 1e-9 ? begin + (finish - begin) * (Chainage - element.chainage) / element.length : begin; };
		own.emplace_back(to - from, at(from), at(to));
	}
	// the design running against the run
	if (Last < First)
	{
		std::ranges::reverse(own);
		for (auto &piece : own)
			std::swap(piece.from, piece.to);
	}
	return own;
}

// the pieces of a curve along the run of its paths: of the elements of the stored design a path lies along, of the path itself where
// it lies along none, its curvature as at its middle where it barely changes along it. False where no path lies along a design
bool designed_pieces(std::vector<std::pair<TTrack *, bool>> const &Run, std::vector<curve_piece> &Pieces)
{
	Pieces.clear();
	auto designed{false};
	for (auto const &[track, forward] : Run)
	{
		auto const &path{track->m_paths.front()};
		auto const length{track->eType == tt_Switch ? bezier{path}.plan_length() : track->Length()};
		auto const &begin{path.points[forward ? segment_data::point::start : segment_data::point::end]};
		auto const &finish{path.points[forward ? segment_data::point::end : segment_data::point::start]};
		std::optional<alignment_store::hit> first;
		std::optional<alignment_store::hit> last;
		if (auto const found{track->eType == tt_Normal ? alignment_store::on_track(*track) : std::nullopt})
		{
			first = alignment_store::on_record(found->record, begin, 0.05);
			last = alignment_store::on_record(found->record, finish, 0.05);
		}
		if (false == first.has_value() || false == last.has_value() || first->record != last->record || std::abs(last->chainage - first->chainage) < 1e-3)
		{
			addOwnPiece(path, forward, length, Pieces);
			continue;
		}
		designed = true;
		auto const &elements{alignment_store::records()[static_cast<std::size_t>(first->record)].result.elements};
		auto const own{elementPieces(elements, first->chainage, last->chainage)};
		Pieces.insert(Pieces.end(), own.begin(), own.end());
	}
	return designed;
}

}

editor_track::observer *editor_track::s_observer{nullptr};

editor_track::state editor_track::capture(TTrack const &Track)
{
	if (s_observer != nullptr)
		s_observer->track_captured(Track);
	state result;
	result.paths = Track.m_paths;
	result.velocity = Track.fVelocity;
	result.switchvelocity = Track.SwitchExtension ? Track.SwitchExtension->fVelocity : -1.f;
	result.switchstraight = Track.SwitchExtension ? Track.SwitchExtension->straightVelocity : -1.f;
	result.width = Track.fTrackWidth;
	result.friction = Track.fFriction;
	result.sounddistance = Track.fSoundDistance;
	result.quality = Track.iQualityFlag;
	result.damage = Track.iDamageFlag;
	result.environment = static_cast<int>(Track.eEnvironment);
	result.material1 = Track.m_material1;
	result.material2 = Track.m_material2;
	result.unloadedMaterials = Track.unloadedMaterials;
	result.material3 = Track.SwitchExtension ? Track.SwitchExtension->m_material3 : null_handle;
	result.frogs = Track.SwitchExtension && Track.SwitchExtension->m_frogs;
	result.movablenose = Track.SwitchExtension && Track.SwitchExtension->m_movablenose;
	result.bladeheel = Track.SwitchExtension ? Track.SwitchExtension->m_bladeheel : 0.0;
	result.bladethrow = Track.SwitchExtension ? Track.SwitchExtension->m_bladethrow : 0.0;
	result.texlength = Track.fTexLength;
	result.texheight = texture_height(Track);
	result.texwidth = Track.fTexWidth;
	result.texslope = Track.fTexSlope;
	for (auto const *isolated : Track.Isolated)
		result.isolated.push_back(isolated->asName);
	result.overhead = Track.fOverhead;
	result.uneven = Track.m_uneven;
	result.sleepers = Track.m_sleeper_enabled;
	result.sleeper_frequency = Track.m_sleeper_frequency;
	result.sleeper_model = Track.m_sleeper_model_name;
	result.sleeper_skin = Track.m_sleeper_skin_name;
	result.sleeper_offset = Track.m_sleeper_offset;
	result.sleeper_ballast = Track.m_sleeper_ballast_z;
	result.timber_model = Track.m_timber_model_name;
	result.timber_skin = Track.m_timber_skin_name;
	result.blend = Track.m_blend;
	result.rail_profile = Track.m_profile1;
	for (int i = 0; i < 6; ++i)
		result.events[i] = events(const_cast<TTrack &>(Track), i);
	result.name = Track.name();
	return result;
}

std::vector<std::pair<std::string, basic_event *>> &editor_track::events(TTrack &Track, int const Index)
{
	switch (Index)
	{
	case 1: return Track.m_events1;
	case 2: return Track.m_events2;
	case 3: return Track.m_events0all;
	case 4: return Track.m_events1all;
	case 5: return Track.m_events2all;
	default: return Track.m_events0;
	}
}

char const *editor_track::event_keyword(int const Index)
{
	std::array<char const *, 6> const keywords{"event0", "event1", "event2", "eventall0", "eventall1", "eventall2"};
	return keywords[std::clamp(Index, 0, 5)];
}

void editor_track::bind_events(TTrack &Track, std::string &Missing)
{
	Missing.clear();
	Track.m_events = false;
	for (int i = 0; i < 6; ++i)
		for (auto &[trackEventFirst, trackEventSecond] : events(Track, i))
		{
			// the ones bound by the name of the path have no name of their own
			if (false == trackEventFirst.empty())
				trackEventSecond = simulation::Events.FindEvent(trackEventFirst);
			if (trackEventSecond != nullptr)
				Track.m_events = true;
			else
				Missing += (Missing.empty() ? "" : ", ") + trackEventFirst;
		}
}

void editor_track::isolated(TTrack &Track, std::vector<std::string> const &Names)
{
	Track.Isolated.clear();
	for (auto const &name : Names)
	{
		if (name.empty())
			continue;
		auto *existing{TIsolated::Root()};
		while (existing != nullptr && existing->asName != name)
			existing = existing->Next();
		bool const known{existing != nullptr};
		auto *isolated{TIsolated::Find(name)};
		if (false == known)
			isolated->AssignEvents();
		Track.Isolated.push_back(isolated);
	}
	Track.mark_dirty();
}

void editor_track::overhead(TTrack &Track, float const Overhead)
{
	Track.fOverhead = Overhead;
	if (Overhead > 0.f)
		Track.iAction |= 0x40;
	else
		Track.iAction &= ~0x40;
}

void editor_track::apply(TTrack &Track, state const &State)
{
	Track.m_paths = State.paths;
	Track.fVelocity = State.velocity;
	if (Track.SwitchExtension)
	{
		Track.SwitchExtension->fVelocity = State.switchvelocity;
		Track.SwitchExtension->straightVelocity = State.switchstraight;
		Track.SwitchExtension->m_material3 = State.material3;
		Track.SwitchExtension->m_frogs = State.frogs;
		Track.SwitchExtension->m_movablenose = State.movablenose;
		Track.SwitchExtension->m_bladeheel = State.bladeheel;
		Track.SwitchExtension->m_bladethrow = State.bladethrow;
	}
	Track.fTrackWidth = State.width;
	Track.fTrackWidth2 = State.width;
	Track.fFriction = State.friction;
	Track.fSoundDistance = State.sounddistance;
	Track.iQualityFlag = State.quality;
	damage(Track, State.damage);
	Track.eEnvironment = static_cast<TEnvironmentType>(State.environment);
	Track.m_material1 = State.material1;
	Track.m_material2 = State.material2;
	Track.unloadedMaterials = State.unloadedMaterials;
	Track.fTexLength = State.texlength;
	texture_height(Track, State.texheight);
	Track.fTexWidth = State.texwidth;
	Track.fTexSlope = State.texslope;
	isolated(Track, State.isolated);
	overhead(Track, State.overhead);
	Track.m_uneven = State.uneven;
	Track.m_sleeper_enabled = State.sleepers;
	Track.m_sleeper_frequency = State.sleeper_frequency;
	Track.m_sleeper_model_name = State.sleeper_model;
	Track.m_sleeper_skin_name = State.sleeper_skin;
	Track.m_sleeper_offset = State.sleeper_offset;
	Track.m_sleeper_ballast_z = State.sleeper_ballast;
	Track.m_timber_model_name = State.timber_model;
	Track.m_timber_skin_name = State.timber_skin;
	Track.m_blend = State.blend;
	Track.m_profile1 = State.rail_profile;
	for (int i = 0; i < 6; ++i)
		events(Track, i) = State.events[i];
	Track.m_events = std::ranges::any_of(State.events, [](auto const &Events) {
		return std::ranges::any_of(Events, [](auto const &Event) { return Event.second != nullptr; });
	});
	if (State.name != Track.name())
		rename(Track, State.name);
}

namespace
{

std::string lower_name(std::string Name)
{
	for (auto &character : Name)
		if (character >= 'A' && character <= 'Z')
			character = static_cast<char>(character - 'A' + 'a');
	return Name;
}

int track_parameter(scene::instance_handle const Instance, std::string &File, std::vector<std::string> &Values)
{
	if (false == scene::Layers.tracked(Instance))
		return -1;
	auto const &included{scene::Layers.instance(Instance)};
	if (included.removed || included.dead || included.file == nullptr)
		return -1;
	static std::map<std::string, include_info, std::less<>> descriptions;
	auto found{descriptions.find(*included.file)};
	if (found == descriptions.end())
	{
		include_info info;
		std::string error;
		editor_includes::load(*included.file, info, error);
		found = descriptions.try_emplace(*included.file, std::move(info)).first;
	}
	auto const index{editor_includes::parameter_with_role(found->second, "track") - 1};
	if (index < 0 || false == editor_includes::parse_directive(scene::Layers.directive(Instance), File, Values) || index >= static_cast<int>(Values.size()))
		return -1;
	return index;
}

} // namespace

bool editor_track::name_valid(TTrack const &Track, std::string &Name, std::string &Reason, TTrack **Owner)
{
	Name = lower_name(Name);
	if (Name.empty() || Name == "none")
	{
		Reason = "The path needs a name";
		return false;
	}
	if (Name.find_first_of(" \t\r\n\"';") != std::string::npos || Name.find("//") != std::string::npos)
	{
		Reason = "The name can't hold blanks, quotes, semicolons or //";
		return false;
	}
	// the names the editor gives are plain ASCII: the code page of a scenery file decides what other letters turn into
	if (false == ascii_name::plain(Name))
	{
		Reason = "The name can hold ASCII only: no Polish letters or other characters outside of it";
		return false;
	}
	if (auto *owner{simulation::Paths.find(Name)}; owner != nullptr && owner != &Track && false == owner->m_editorremoved)
	{
		if (Owner != nullptr)
			*Owner = owner;
		Reason = "Another path has this name";
		return false;
	}
	Reason.clear();
	return true;
}

editor_track::name_uses editor_track::uses_of_name(TTrack const &Track)
{
	name_uses result;
	auto const &name{Track.name()};
	if (name.empty() || name == "none")
		return result;
	for (auto const *cell : simulation::Memory.sequence())
		result.cells += (cell != nullptr && cell->Track == &Track) ? 1 : 0;
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		std::string file;
		std::vector<std::string> values;
		auto const index{track_parameter(handle, file, values)};
		result.includes += (index >= 0 && lower_name(values[index]) == name) ? 1 : 0;
	}
	static std::array<char const *, 6> const kinds{"event0", "event1", "event2", "eventall0", "eventall1", "eventall2"};
	for (auto const *sequenceEvent : simulation::Events.sequence())
	{
		if (sequenceEvent == nullptr)
			continue;
		auto const &eventname{sequenceEvent->name()};
		if (std::ranges::any_of(kinds, [&](char const *Kind) { return eventname == name + ':' + Kind; }))
		{
			result.loose.push_back(eventname);
			continue;
		}
		if (result.includes > 0 && eventname.compare(0, name.size(), name) == 0)
			continue;
		auto const targets{sequenceEvent->target_nodes()};
		if (std::ranges::find(targets, &Track) != targets.end())
			result.events.push_back(eventname);
	}
	return result;
}

void editor_track::rename(TTrack &Track, std::string const &Name, std::vector<scene::instance_handle> const &Kept)
{
	auto const old{Track.name()};
	if (old == Name)
		return;
	simulation::Paths.rename(&Track, Name);
	Track.m_name = Name;
	Track.mark_dirty();
	for (auto *cell : simulation::Memory.sequence())
		if (cell != nullptr && cell->Track == &Track)
		{
			cell->asTrackName = Name;
			cell->mark_dirty();
		}
	if (s_observer != nullptr)
		s_observer->track_renamed(Track, old);
	if (old.empty() || old == "none")
		return;
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		std::string file;
		std::vector<std::string> values;
		auto const index{track_parameter(handle, file, values)};
		if (index < 0 || lower_name(values[index]) != old || std::ranges::find(Kept, handle) != Kept.end())
			continue;
		values[index] = Name;
		scene::Layers.modify(handle, editor_includes::compose_directive(file, values));
	}
}

bool editor_track::is_supported(TTrack const &Track)
{
	if ((Track.iCategoryFlag & 0x80) != 0)
		return false;
	// lanes are generated from their road, and change only along with it
	if (Track.m_road != nullptr)
		return false;
	if (Track.eType == tt_Normal)
		return Track.Segment != nullptr;
	if (Track.eType == tt_Switch)
		return Track.SwitchExtension != nullptr && Track.m_paths.size() >= 2;
	return false;
}

bool editor_track::can_edit_geometry(TTrack const &Track, std::string &Reason)
{
	if (false == is_supported(Track))
	{
		Reason = "Editing of this path type isn't supported";
		return false;
	}
	if (std::string why; false == scene::Layers.editable(&Track, &why))
	{
		Reason = "The path can't be changed: " + why;
		return false;
	}
	Reason.clear();
	return true;
}

void editor_track::commit(std::vector<TTrack *> const &Tracks, bool const Dragging)
{
	if (Tracks.empty())
		return;

	std::vector<TTrack *> affected;
	for (auto *track : Tracks)
	{
		add_unique(affected, track);
		for (auto *neighbour : neighbours(*track))
			add_unique(affected, neighbour);
	}
	for (auto *track : Tracks)
	{
		disconnect(*track);
		simulation::Region->erase_and_unregister(track);
	}
	for (auto *track : Tracks)
	{
		for (auto &path : track->m_paths)
			if (false == path.pieces.empty() &&
			    (glm::distance(path.pieces.front().points[segment_data::point::start], path.points[segment_data::point::start]) > 0.02 ||
			     glm::distance(path.pieces.back().points[segment_data::point::end], path.points[segment_data::point::end]) > 0.02))
				path.pieces.clear();
		track->init_segments(false);
		track->update_location();
		track->m_area.radius = -1.f;
		simulation::Region->insert_and_register(track);
	}
	for (auto *track : Tracks)
		join(*track);
	for (auto const *track : Tracks)
		for (auto *neighbour : neighbours(*track))
			add_unique(affected, neighbour);
	for (auto *track : affected)
		update_transition(*track);
	if (false == Dragging)
		add_followers(affected);
	for (auto *track : affected)
		rebuild_geometry(*track);
	for (auto *track : Tracks)
		track->mark_dirty();
	for (auto const *track : affected)
	{
		auto const vehicles{track->Dynamics};
		for (auto *vehicle : vehicles)
			vehicle->Move(0.000001);
	}
	if (s_observer != nullptr)
		s_observer->tracks_committed(Tracks);
}

void editor_track::commit_parameters(TTrack &Track)
{
	Track.fTrackWidth2 = Track.fTrackWidth;
	Track.init_segments(false);

	std::vector affected{&Track};
	for (auto *neighbour : neighbours(Track))
		add_unique(affected, neighbour);
	for (auto *track : affected)
		update_transition(*track);
	add_followers(affected);
	for (auto *track : affected)
		rebuild_geometry(*track);
	Track.mark_dirty();
}

glm::dvec3 editor_track::point_position(TTrack const &Track, point_ref const &Point)
{
	if (Point.path < 0 || Point.path >= static_cast<int>(Track.m_paths.size()))
		return Track.location();

	auto const &path{Track.m_paths[Point.path]};
	auto const &start{path.points[segment_data::point::start]};
	auto const &end{path.points[segment_data::point::end]};
	switch (Point.kind)
	{
	case point_kind::start: return start;
	case point_kind::end: return end;
	case point_kind::control1:
	{
		auto const &control{path.points[segment_data::point::control1]};
		return control == glm::dvec3{} ? start + (end - start) / 3.0 : start + control;
	}
	case point_kind::control2:
	{
		auto const &control{path.points[segment_data::point::control2]};
		return control == glm::dvec3{} ? end + (start - end) / 3.0 : end + control;
	}
	}
	return start;
}

namespace
{

// the ends of the other paths lying where the end of the path was go along with it
void moveSharedEnds(TTrack &Track, segment_data const &Moved, glm::dvec3 const &From, glm::dvec3 const &To)
{
	for (auto &otherpath : Track.m_paths)
	{
		if (&otherpath == &Moved)
			continue;
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			if (glm::distance(otherpath.points[index], From) < kSamePoint)
				otherpath.points[index] = To;
	}
}

// Path: one of the track
void moveEnd(TTrack &Track, segment_data &Path, editor_track::point_kind const Kind, glm::dvec3 const &Position)
{
	// the paths drawn bent are kept so, a new chord can bring a first control vector back within the tolerance; the ones drawn
	// straight are left to the simulator as they are
	std::vector<bool> bent;
	for (auto const &each : Track.m_paths)
		bent.push_back(drawn_bent(each));
	auto &point{Path.points[point_index(Kind)]};
	auto const oldposition{point};
	point = Position;
	moveSharedEnds(Track, Path, oldposition, Position);
	for (std::size_t index = 0; index < Track.m_paths.size(); ++index)
		if (bent[index])
			keep_bent(Track, Track.m_paths[index], false);
}

} // namespace

void editor_track::move_point(TTrack &Track, point_ref const &Point, glm::dvec3 const &Position)
{
	if (Point.path < 0 || Point.path >= static_cast<int>(Track.m_paths.size()))
		return;

	auto &path{Track.m_paths[Point.path]};
	path.pieces.clear();
	switch (Point.kind)
	{
	case point_kind::start:
	case point_kind::end:
		moveEnd(Track, path, Point.kind, Position);
		break;
	case point_kind::control1:
	{
		auto control{Position - path.points[segment_data::point::start]};
		path.points[segment_data::point::control1] = (glm::length(control) < 0.01 ? glm::dvec3{} : control);
		keep_bent(Track, path, false);
		break;
	}
	case point_kind::control2:
	{
		auto control{Position - path.points[segment_data::point::end]};
		path.points[segment_data::point::control2] = (glm::length(control) < 0.01 ? glm::dvec3{} : control);
		keep_bent(Track, path, true);
		break;
	}
	}
}

void editor_track::translate(TTrack &Track, glm::dvec3 const &Offset)
{
	for (auto &path : Track.m_paths)
		path.translate(Offset);
}

void editor_track::rotate_y(TTrack &Track, glm::dvec3 const &Pivot, double const Angle)
{
	auto const c{std::cos(Angle)};
	auto const s{std::sin(Angle)};
	auto const rotate = [&](glm::dvec3 const &Vector) { return glm::dvec3{Vector.x * c + Vector.z * s, Vector.y, -Vector.x * s + Vector.z * c}; };

	for (auto &path : Track.m_paths)
		path.transform([&Pivot, &rotate](glm::dvec3 const &Point) { return Pivot + rotate(Point - Pivot); }, rotate);
}

glm::dvec3 editor_track::pivot(TTrack const &Track)
{
	return Track.location();
}

std::vector<TTrack *> editor_track::neighbours(TTrack const &Track)
{
	std::vector<TTrack *> result;
	add_unique(result, Track.trPrev);
	add_unique(result, Track.trNext);
	if (has_switch_paths(Track))
	{
		for (int i = 0; i < 2; ++i)
		{
			add_unique(result, Track.SwitchExtension->pPrevs[i]);
			add_unique(result, Track.SwitchExtension->pNexts[i]);
		}
	}
	std::erase(result, &Track);
	return result;
}

namespace
{

// the ends of the paths of the track which lie at the position
void addEndsAt(TTrack *Track, glm::dvec3 const &Position, std::vector<std::pair<TTrack *, editor_track::point_ref>> &Ends)
{
	for (int i = 0; i < static_cast<int>(Track->m_paths.size()); ++i)
	{
		for (auto const kind : {editor_track::point_kind::start, editor_track::point_kind::end})
		{
			if (glm::distance(Track->m_paths[i].points[point_index(kind)], Position) < kSamePoint)
				Ends.emplace_back(Track, editor_track::point_ref{i, kind});
		}
	}
}

} // namespace

std::vector<std::pair<TTrack *, editor_track::point_ref>> editor_track::connected_points(TTrack const &Track, glm::dvec3 const &Position)
{
	std::vector<std::pair<TTrack *, point_ref>> result;
	for (auto *neighbour : neighbours(Track))
		addEndsAt(neighbour, Position, result);
	return result;
}

glm::dvec2 editor_track::end_direction(segment_data const &Path, point_kind const Kind)
{
	bool const start{Kind == point_kind::start};
	auto const &point{Path.points[start ? segment_data::point::start : segment_data::point::end]};
	auto const &control{Path.points[start ? segment_data::point::control1 : segment_data::point::control2]};
	auto const &opposite{Path.points[start ? segment_data::point::end : segment_data::point::start]};
	auto const direction{plan_of(control != glm::dvec3{} ? control : opposite - point)};
	return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{0.0, 1.0};
}

namespace
{

// the joint of the end of the track with the end of another one, unless the editor can't change that one or has the joint already
void addJoint(TTrack const &Track, editor_track::point_ref const &Own, TTrack *Other, editor_track::point_ref const &Theirs, std::vector<editor_track::joint> &Joints)
{
	if (std::string reason; has_switch_paths(*Other) || false == editor_track::can_edit_geometry(*Other, reason))
		return;
	if (std::ranges::any_of(Joints, [Other, &Theirs](editor_track::joint const &Joint) { return Joint.other == Other && Joint.theirs == Theirs; }))
		return;
	auto const &path{Other->m_paths[Theirs.path]};
	bool const start{Theirs.kind == editor_track::point_kind::start};
	auto control{path.points[start ? segment_data::point::control1 : segment_data::point::control2]};
	if (control == glm::dvec3{})
		control = (path.points[start ? segment_data::point::end : segment_data::point::start] - path.points[start ? segment_data::point::start : segment_data::point::end]) / 3.0;
	Joints.emplace_back(Own, Other, Theirs, editor_track::end_direction(Track.m_paths[Own.path], Own.kind), control);
}

} // namespace

std::vector<editor_track::joint> editor_track::joints(TTrack const &Track)
{
	std::vector<joint> result;
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		for (auto const kind : {point_kind::start, point_kind::end})
		{
			point_ref const own{i, kind};
			for (auto const &[other, theirs] : connected_points(Track, point_position(Track, own)))
				addJoint(Track, own, other, theirs, result);
		}
	}
	return result;
}

void editor_track::follow(TTrack const &Track, std::vector<joint> const &Joints)
{
	for (auto const &joint : Joints)
	{
		if (joint.own.path >= static_cast<int>(Track.m_paths.size()) || joint.theirs.path >= static_cast<int>(joint.other->m_paths.size()))
			continue;
		auto &path{joint.other->m_paths[joint.theirs.path]};
		auto &control{path.points[joint.theirs.kind == point_kind::start ? segment_data::point::control1 : segment_data::point::control2]};
		bool const straight{path.points[segment_data::point::control1] == glm::dvec3{} && path.points[segment_data::point::control2] == glm::dvec3{}};
		bool const bent{drawn_bent(path)};
		auto const wasoff{off_chord(path, path.points[segment_data::point::control2])};
		auto const fixed{path.points[joint.theirs.kind == point_kind::start ? segment_data::point::end : segment_data::point::start]};
		auto const before{plan_of(path.points[point_index(joint.theirs.kind)] - fixed)};
		auto const target{point_position(Track, joint.own)};
		move_point(*joint.other, joint.theirs, target);
		auto const angle{signed_angle(joint.direction, end_direction(Track.m_paths[joint.own.path], joint.own.kind))};
		if (straight && std::abs(angle) < 1e-6 && glm::length(before) > 1e-6)
		{
			auto const after{plan_of(target - fixed)};
			auto const axis{glm::normalize(before)};
			if (std::abs(axis.x * after.y - axis.y * after.x) < 1e-3 && glm::dot(axis, after) > 0.0)
				continue;
		}
		auto const moved{turned(plan_of(joint.control), angle)};
		control = {moved.x, joint.control.y, moved.y};
		// a path drawn bent is kept bent, and so is one drawn straight whose second vector the turn took off the chord; a neighbour
		// whose second vector was off the chord already is left as the simulator draws it
		if (bent || (joint.theirs.kind == point_kind::end && took_off_chord(wasoff, path)))
			keep_bent(*joint.other, path, false);
	}
}

void editor_track::follow_grade(TTrack const &Track, std::vector<joint> const &Joints)
{
	for (auto const &joint : Joints)
	{
		if (joint.own.path >= static_cast<int>(Track.m_paths.size()) || joint.theirs.path >= static_cast<int>(joint.other->m_paths.size()))
			continue;
		geometry::bezier const own{Track.m_paths[joint.own.path]};
		auto const outward{joint.own.kind == point_kind::start ? -own.first(0.0) : own.first(1.0)};
		auto &path{joint.other->m_paths[joint.theirs.path]};
		bool const bent{drawn_bent(path)};
		auto &control{path.points[joint.theirs.kind == point_kind::start ? segment_data::point::control1 : segment_data::point::control2]};
		auto const wasoff{off_chord(path, path.points[segment_data::point::control2])};
		control.y = geometry::grade_of(outward) * glm::length(geometry::plan_of(control));
		// as in follow: a path drawn straight only where the grade took its second vector off the chord
		if (bent || (joint.theirs.kind == point_kind::end && took_off_chord(wasoff, path)))
			keep_bent(*joint.other, path, false);
	}
}

namespace
{

struct surface_foot
{
	double t{0.0};
	double along{0.0};
	double lateral{0.0};
	glm::dvec3 base{0.0};
	glm::dvec2 direction{0.0, 1.0};
	double grade{0.0};
};

surface_foot foot_on(segment_data const &Path, glm::dvec3 const &Position)
{
	bezier const curve{Path};
	auto const distance = [&](double const T) { return glm::distance(plan_of(curve.point(T)), plan_of(Position)); };
	int constexpr samples{200};
	double best{std::numeric_limits<double>::max()};
	int nearest{0};
	for (int i = 0; i <= samples; ++i)
		if (auto const d{distance(static_cast<double>(i) / samples)}; d < best)
		{
			best = d;
			nearest = i;
		}
	auto low{std::max(0, nearest - 1) / static_cast<double>(samples)};
	auto high{std::min(samples, nearest + 1) / static_cast<double>(samples)};
	for (int i = 0; i < 40; ++i)
	{
		auto const a{low + (high - low) / 3.0};
		auto const b{high - (high - low) / 3.0};
		if (distance(a) < distance(b))
			high = b;
		else
			low = a;
	}
	surface_foot foot;
	foot.t = std::clamp((low + high) * 0.5, 0.0, 1.0);
	foot.base = curve.point(foot.t);
	auto const tangent{curve.first(foot.t)};
	auto const plan{plan_of(tangent)};
	if (auto const run{glm::length(plan)}; run > 1e-9)
	{
		foot.direction = plan / run;
		foot.grade = tangent.y / run;
	}
	auto const offset{plan_of(Position) - plan_of(foot.base)};
	foot.along = glm::dot(offset, foot.direction);
	foot.lateral = glm::dot(offset, glm::dvec2{-foot.direction.y, foot.direction.x});
	return foot;
}

double foot_roll(segment_data const &Path, surface_foot const &Foot)
{
	return Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * Foot.t;
}

double surface_height(segment_data const &Path, surface_foot const &Foot)
{
	return Foot.base.y + Foot.along * Foot.grade - Foot.lateral * std::tan(glm::radians(foot_roll(Path, Foot)));
}

double heightOn(segment_data const &Main, glm::dvec3 const &Point)
{
	return surface_height(Main, foot_on(Main, Point));
}

// how much the control vector rises along the surface of the main track
double riseOn(segment_data const &Main, glm::dvec3 const &Point, glm::dvec3 const &Control)
{
	auto const plan{plan_of(Control)};
	auto const run{glm::length(plan)};
	if (run < 1e-9)
		return 0.0;
	double constexpr step{0.05};
	glm::dvec3 const offset{plan.x / run * step, 0.0, plan.y / run * step};
	return (4.0 * heightOn(Main, Point + offset) - 3.0 * heightOn(Main, Point) - heightOn(Main, Point + 2.0 * offset)) / (2.0 * step) * run;
}

// lays the path on the surface of the main track
void conformPath(segment_data const &Main, segment_data &Path)
{
	auto &start{Path.points[segment_data::point::start]};
	auto &end{Path.points[segment_data::point::end]};
	auto &control1{Path.points[segment_data::point::control1]};
	auto &control2{Path.points[segment_data::point::control2]};
	if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
	{
		control1 = (end - start) / 3.0;
		control2 = (start - end) / 3.0;
	}
	start.y = heightOn(Main, start);
	end.y = heightOn(Main, end);
	control1.y = riseOn(Main, start, control1);
	control2.y = riseOn(Main, end, control2);
	bezier const curve{Path};
	for (int i = 0; i < 2; ++i)
	{
		auto const foot{foot_on(Main, i == 0 ? start : end)};
		auto const along{glm::dot(plan_of(curve.first(i)), foot.direction) >= 0.0 ? 1.0 : -1.0};
		Path.rolls[i] = static_cast<float>(foot_roll(Main, foot) * along);
	}
}

} // namespace

void editor_track::conform_switch(TTrack &Track)
{
	if (Track.eType != tt_Switch || Track.m_paths.size() != 2)
		return;
	auto const &main{Track.m_paths[0]};
	auto &path{Track.m_paths[1]};
	conformPath(main, path);
	for (auto &piece : path.pieces)
		conformPath(main, piece);
}

double editor_track::switch_station(TTrack const &Track, glm::dvec3 const &Position)
{
	if (Track.m_paths.empty())
		return 0.0;
	auto const &main{Track.m_paths[0]};
	auto const foot{foot_on(main, Position)};
	bezier const curve{main};
	int constexpr steps{64};
	double length{0.0};
	auto previous{plan_of(curve.point(0.0))};
	for (int i = 1; i <= steps; ++i)
	{
		auto const next{plan_of(curve.point(foot.t * i / steps))};
		length += glm::distance(previous, next);
		previous = next;
	}
	return length + foot.along;
}

std::vector<int> editor_track::hold_controls(TTrack &Track)
{
	std::vector<int> result;
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		auto &path{Track.m_paths[i]};
		auto &control1{path.points[segment_data::point::control1]};
		auto &control2{path.points[segment_data::point::control2]};
		if (control1 != glm::dvec3{} || control2 != glm::dvec3{})
			continue;
		auto const chord{path.points[segment_data::point::end] - path.points[segment_data::point::start]};
		if (glm::length(chord) < 1e-6)
			continue;
		control1 = chord / 3.0;
		control2 = -chord / 3.0;
		result.push_back(i);
	}
	return result;
}

void editor_track::settle_controls(TTrack &Track, std::vector<int> const &Paths)
{
	for (auto const index : Paths)
	{
		if (index < 0 || index >= static_cast<int>(Track.m_paths.size()))
			continue;
		auto &path{Track.m_paths[index]};
		auto const chord{path.points[segment_data::point::end] - path.points[segment_data::point::start]};
		auto const length{glm::length(chord)};
		if (length < 1e-6)
			continue;
		auto const axis{chord / length};
		auto const &control1{path.points[segment_data::point::control1]};
		auto const &control2{path.points[segment_data::point::control2]};
		if (auto const off = [&](glm::dvec3 const &Control) { return glm::length(Control - axis * glm::dot(Control, axis)); }; glm::dot(control1, axis) <= 0.0 || glm::dot(control2, axis) >= 0.0 || off(control1) > 1e-3 || off(control2) > 1e-3)
			continue;
		path.points[segment_data::point::control1] = glm::dvec3{};
		path.points[segment_data::point::control2] = glm::dvec3{};
	}
}

editor_track::point_ref editor_track::end_of(point_ref const &Control)
{
	using enum point_kind;
	switch (Control.kind)
	{
	case control1: return {Control.path, start};
	case control2: return {Control.path, end};
	default: return Control;
	}
}

std::vector<std::pair<TTrack *, editor_track::point_ref>> editor_track::partners(TTrack &Track, point_ref const &End)
{
	auto const position{point_position(Track, End)};
	auto result{connected_points(Track, position)};
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		if (i == End.path)
			continue;
		for (auto const kind : {point_kind::start, point_kind::end})
			if (glm::distance(Track.m_paths[i].points[point_index(kind)], position) < kSamePoint)
				result.emplace_back(&Track, point_ref{i, kind});
	}
	return result;
}

void editor_track::align_controls(TTrack const &Track, point_ref const &Control, std::vector<std::pair<TTrack *, point_ref>> const &Partners)
{
	auto const own{point_position(Track, Control) - point_position(Track, end_of(Control))};
	if (glm::length(own) < 1e-6)
		return;
	auto const direction{glm::normalize(own)};
	for (auto const &[partnerFirst, partnerSecond] : Partners)
	{
		auto &path{partnerFirst->m_paths[partnerSecond.path]};
		bool const start{partnerSecond.kind == point_kind::start};
		auto &control{path.points[start ? segment_data::point::control1 : segment_data::point::control2]};
		auto const length{control != glm::dvec3{} ? glm::length(control) : glm::distance(path.points[segment_data::point::start], path.points[segment_data::point::end]) / 3.0};
		auto const same{partnerFirst == &Track && partnerSecond.kind == end_of(Control).kind};
		bool const bent{drawn_bent(path)};
		control = (same ? direction : -direction) * length;
		if (bent || false == start)
			keep_bent(*partnerFirst, path, false);
	}
}

bool editor_track::is_connected(TTrack const &Track, point_ref const &Point)
{
	if (false == editor_track::is_end(Point.kind))
		return false;
	return false == connected_points(Track, point_position(Track, Point)).empty();
}

editor_track::snap_target editor_track::find_free_end(TTrack const *Self, int const Category, glm::dvec3 const &Position, double const Radius, std::vector<TTrack const *> const &Exclude)
{
	auto const found{free_ends(Self, Category, Position, Radius, Exclude)};
	return found.empty() ? snap_target{} : found.front();
}

namespace
{

// the way the path leaves its end, into it
glm::dvec3 leavingDirection(segment_data const &Path, editor_track::point_kind const Kind)
{
	auto const &point{Path.points[point_index(Kind)]};
	if (Kind == editor_track::point_kind::start)
	{
		auto const &control{Path.points[segment_data::point::control1]};
		return control != glm::dvec3{} ? control : Path.points[segment_data::point::end] - point;
	}
	auto const &control{Path.points[segment_data::point::control2]};
	return control != glm::dvec3{} ? control : Path.points[segment_data::point::start] - point;
}

// the search for the ends of paths which nothing else joins
struct FreeEndSearch
{
	TTrack const *self{nullptr};
	int category{0};
	glm::dvec3 position{0.0};
	double radius{0.0};
	std::span<TTrack const *const> exclude;
	std::vector<editor_track::snap_target> found;

	bool excluded(TTrack const *Other) const { return std::ranges::find(exclude, Other) != exclude.end(); }
	void addTrack(TTrack *Other);
	void addEnd(TTrack *Other, editor_track::point_ref const &End);
};

void FreeEndSearch::addTrack(TTrack *Other)
{
	if (Other == self || excluded(Other) || Other->m_editorremoved || (Other->iCategoryFlag & 15) != category || false == editor_track::is_supported(*Other))
		return;
	for (int i = 0; i < static_cast<int>(Other->m_paths.size()); ++i)
		for (auto const kind : {editor_track::point_kind::start, editor_track::point_kind::end})
			addEnd(Other, editor_track::point_ref{i, kind});
}

void FreeEndSearch::addEnd(TTrack *Other, editor_track::point_ref const &End)
{
	auto const &path{Other->m_paths[End.path]};
	auto const &point{path.points[point_index(End.kind)]};
	auto const distance{glm::distance(point, position)};
	if (distance > radius)
		return;
	if (std::ranges::any_of(found, [Other, &End](editor_track::snap_target const &Found) { return Found.track == Other && Found.point == End; }))
		return;
	if (auto const connections{editor_track::connected_points(*Other, point)}; std::ranges::any_of(connections, [this](auto const &Connection) { return false == excluded(Connection.first); }))
		return;

	auto const direction{leavingDirection(path, End.kind)};
	if (glm::length(direction) < 1e-6)
		return;

	editor_track::snap_target target;
	target.track = Other;
	target.point = End;
	target.position = point;
	target.direction = glm::normalize(direction);
	target.distance = distance;
	found.push_back(target);
}

} // namespace

std::vector<editor_track::snap_target> editor_track::free_ends(TTrack const *Self, int const Category, glm::dvec3 const &Position, double const Radius, std::span<TTrack const *const> const Exclude)
{
	FreeEndSearch search{Self, Category, Position, Radius, Exclude, {}};
	auto const sections{simulation::Region->sections(Position, static_cast<float>(Radius))}; // copy, the result is a scratchpad
	for (auto const *section : sections)
		for (auto const &cell : section->m_cells)
			for (auto *other : cell.m_directories.paths)
				search.addTrack(other);
	std::ranges::sort(search.found, [](snap_target const &A, snap_target const &B) { return A.distance < B.distance; });
	return std::move(search.found);
}

void editor_track::snap_point(TTrack &Track, point_ref const &Point, snap_target const &Target, bool const Aligntangent)
{
	if (Target.track == nullptr || false == editor_track::is_end(Point.kind) || Point.path < 0 || Point.path >= static_cast<int>(Track.m_paths.size()))
		return;

	bool const bent{drawn_bent(Track.m_paths[Point.path])};
	move_point(Track, Point, Target.position);
	if (false == Aligntangent)
		return;

	auto &path{Track.m_paths[Point.path]};
	auto const &start{path.points[segment_data::point::start]};
	auto const &end{path.points[segment_data::point::end]};
	auto &control{path.points[Point.kind == point_kind::start ? segment_data::point::control1 : segment_data::point::control2]};
	auto const length{control != glm::dvec3{} ? glm::length(control) : glm::distance(start, end) / 3.0};
	control = -Target.direction * length;
	// the end turned to the neighbour's tangent, or a path drawn bent: kept bent
	if (bent || Point.kind == point_kind::end)
		keep_bent(Track, path, false);
}

std::string editor_track::material_name(material_handle const Material)
{
	if (Material == null_handle)
		return "none";
	auto name{GfxRenderer->Material(Material)->GetName()};
	if (name.find(paths::textures) == 0)
		name.erase(0, std::string{paths::textures}.size());
	return name;
}

material_handle editor_track::fetch_material(std::string const &Name)
{
	if (Name.empty() || Name == "none")
		return null_handle;
	auto name{Name};
	replace_slashes(name);
	return GfxRenderer->Fetch_Material(name);
}

float editor_track::texture_height(TTrack const &Track)
{
	return (Track.fTexHeight1 - Track.fTexHeightOffset) * (Track.iCategoryFlag & 4 ? -1.f : 1.f);
}

void editor_track::texture_height(TTrack &Track, float const Height)
{
	Track.fTexHeight1 = Height * (Track.iCategoryFlag & 4 ? -1.f : 1.f) + Track.fTexHeightOffset;
}

double editor_track::velocity(TTrack const &Track)
{
	if (Track.SwitchExtension && Track.eType == tt_Switch)
		return Track.SwitchExtension->fVelocity;
	return Track.fVelocity;
}

void editor_track::velocity(TTrack &Track, double const Velocity)
{
	if (Track.SwitchExtension && Track.eType == tt_Switch)
	{
		// one limit of the whole switch: of both paths, or of the diverging one when negative
		Track.SwitchExtension->fVelocity = static_cast<float>(Velocity);
		Track.SwitchExtension->straightVelocity = -1.f;
		if (Velocity <= -2.0)
			Track.fVelocity = Track.SwitchExtension->CurrentIndex ? -Velocity : -1.0;
		else
			Track.fVelocity = Velocity;
		return;
	}
	Track.fVelocity = Velocity;
}

double editor_track::path_velocity(TTrack const &Track, int const Path)
{
	if (Track.SwitchExtension == nullptr || Track.eType != tt_Switch)
		return Track.fVelocity;
	return switch_speed::PathLimit(Track.SwitchExtension->Speeds(), Path);
}

void editor_track::path_velocities(TTrack &Track, double const Main, double const Diverging)
{
	if (Track.SwitchExtension == nullptr || Track.eType != tt_Switch)
		return;
	auto const limit = [](double const Velocity) { return Velocity < 0.0 ? -1.f : std::max(2.f, static_cast<float>(Velocity)); };
	auto const entries{switch_speed::EntriesFor(limit(Main), limit(Diverging))};
	Track.SwitchExtension->fVelocity = entries.velocity;
	Track.SwitchExtension->straightVelocity = entries.straight;
	Track.fVelocity = switch_speed::PathLimit(entries, Track.SwitchExtension->CurrentIndex);
}

void editor_track::damage(TTrack &Track, int const Damage)
{
	Track.iDamageFlag = Damage;
	if (Damage & 128)
		Track.iAction |= 0x80;
	else
		Track.iAction &= ~0x80;
}

namespace
{

// takes the track off the ends of both paths of the switch
void detachFrom(TSwitchExtension &Extension, TTrack const *Track)
{
	for (int i = 0; i < 2; ++i)
	{
		if (Extension.pPrevs[i] == Track)
			Extension.pPrevs[i] = nullptr;
		if (Extension.pNexts[i] == Track)
			Extension.pNexts[i] = nullptr;
	}
}

} // namespace

void editor_track::disconnect(TTrack &Track)
{
	for (auto *neighbour : neighbours(Track))
	{
		if (has_switch_paths(*neighbour))
		{
			auto &extension{*neighbour->SwitchExtension};
			detachFrom(extension, &Track);
			bind_switch_path(*neighbour, extension.CurrentIndex);
		}
		else
		{
			if (neighbour->trPrev == &Track)
				neighbour->trPrev = nullptr;
			if (neighbour->trNext == &Track)
				neighbour->trNext = nullptr;
		}
	}
	Track.trPrev = nullptr;
	Track.trNext = nullptr;
	if (has_switch_paths(Track))
	{
		auto &extension{*Track.SwitchExtension};
		for (int i = 0; i < 2; ++i)
		{
			extension.pPrevs[i] = nullptr;
			extension.pNexts[i] = nullptr;
		}
	}
}

void editor_track::join(TTrack &Track)
{
	TTrack *other;
	int endpointid;
	switch (Track.eType)
	{
	case tt_Normal:
	{
		if (Track.trPrev == nullptr)
		{
			std::tie(other, endpointid) = simulation::Region->find_path(Track.Segment->FastGetPoint_0(), &Track);
			connect(Track, true, other, endpointid);
		}
		if (Track.trNext == nullptr)
		{
			std::tie(other, endpointid) = simulation::Region->find_path(Track.Segment->FastGetPoint_1(), &Track);
			connect(Track, false, other, endpointid);
		}
		break;
	}
	case tt_Switch:
		joinSwitch(Track);
		break;
	default:
		break;
	}
}

// the regular paths ending at the ends of the paths of the switch joined to it
void editor_track::joinSwitch(TTrack &Switch)
{
	for (int i = 0; i < 2; ++i)
	{
		auto const &segment{Switch.SwitchExtension->Segments[i]};
		for (auto const &point : {segment->FastGetPoint_0(), segment->FastGetPoint_1()})
		{
			auto *other{std::get<0>(simulation::Region->find_path(point, &Switch))};
			if (other != nullptr && other->eType == tt_Normal)
				join(*other);
		}
	}
	// and a switch right after another one
	Switch.join_switches();
}

namespace
{

// connects the start or the end of the track to the end given of the other one: 0 its start, 1 its end, 2 and 3 those of the
// second path of a switch
void connectEnd(TTrack &Track, bool const Prevside, TTrack *Other, int const End)
{
	if (End % 2 != 0)
	{
		if (Prevside)
			Track.ConnectPrevNext(Other, End);
		else
			Track.ConnectNextNext(Other, End);
	}
	else
	{
		if (Prevside)
			Track.ConnectPrevPrev(Other, End);
		else
			Track.ConnectNextPrev(Other, End);
	}
}

} // namespace

void editor_track::connect(TTrack &Track, bool const Prevside, TTrack *Other, int const Endpointid)
{
	if (Other == nullptr)
		return;

	switch (Endpointid)
	{
	case 0:
	case 1:
		connectEnd(Track, Prevside, Other, Endpointid);
		break;
	case 2:
	case 3:
	case 4:
	case 5:
	{
		if (false == has_switch_paths(*Other))
			break;
		auto const path{(Endpointid - 2) / 2};
		bind_switch_path(*Other, path);
		connectEnd(Track, Prevside, Other, Endpointid - 2);
		store_switch_path(*Other, path);
		bind_switch_path(*Other, Other->SwitchExtension->CurrentIndex);
		break;
	}
	default:
		break;
	}
}

void editor_track::update_transition(TTrack &Track)
{
	Track.iTrapezoid &= ~2;
	auto const *next{Track.trNext};
	if (next == nullptr || Track.iNextDirection != 0)
		return;
	if (Track.m_visible && next->m_visible && Track.eType == tt_Normal && next->eType == tt_Normal &&
	    (Track.fTrackWidth != next->fTrackWidth || Track.fTexHeight1 != next->fTexHeight1 || Track.fTexWidth != next->fTexWidth || Track.fTexSlope != next->fTexSlope))
		Track.iTrapezoid |= 2;
}

void editor_track::bind_switch_path(TTrack &Switch, int const Path)
{
	auto &extension{*Switch.SwitchExtension};
	auto const path{Path & 1};
	Switch.Segment = extension.Segments[path];
	Switch.trNext = extension.pNexts[path];
	Switch.trPrev = extension.pPrevs[path];
	Switch.iNextDirection = extension.iNextDirection[path];
	Switch.iPrevDirection = extension.iPrevDirection[path];
}

void editor_track::store_switch_path(TTrack &Switch, int const Path)
{
	auto &extension{*Switch.SwitchExtension};
	auto const path{Path & 1};
	extension.pNexts[path] = Switch.trNext;
	extension.pPrevs[path] = Switch.trPrev;
	extension.iNextDirection[path] = Switch.iNextDirection;
	extension.iPrevDirection[path] = Switch.iPrevDirection;
	if (Switch.eType == tt_Switch)
	{
		extension.pPrevs[path ^ 1] = Switch.trPrev;
		extension.iPrevDirection[path ^ 1] = Switch.iPrevDirection;
	}
}

namespace
{

bool isRegular(TTrack const &Track)
{
	return Track.eType == tt_Normal && editor_track::is_supported(Track);
}

// whether a run of tracks can go on through the track along the main track of a switch
bool isPassable(TTrack const &Track)
{
	return Track.eType == tt_Switch && has_switch_paths(Track) && editor_track::is_supported(Track);
}

// takes the switch met after the previous track into the chain; the track behind it, none where the chain can't go on through it
TTrack *chainThrough(TTrack *Switch, TTrack const *Previous, editor_track::chain &Chain)
{
	// only along the main track, the way in decides the way out
	auto const &extension{*Switch->SwitchExtension};
	bool const atstart{extension.pPrevs[0] == Previous};
	if (atstart == (extension.pNexts[0] == Previous))
		return nullptr;
	Chain.switches.emplace_back(Switch, atstart, Chain.tracks.size());
	return atstart ? extension.pNexts[0] : extension.pPrevs[0];
}

// walks from the first track out through its end or its start; false when the last one isn't met on the way
bool walkChain(TTrack *From, TTrack const *To, bool const Throughend, bool const Switches, editor_track::chain &Chain)
{
	Chain.tracks = {From};
	Chain.forward = {Throughend};
	Chain.switches.clear();
	TTrack const *previous{From};
	TTrack *current{Throughend ? From->trNext : From->trPrev};
	while (current != nullptr && current != From && Chain.tracks.size() + Chain.switches.size() < 10000)
	{
		if (Switches && isPassable(*current))
		{
			auto *beyond{chainThrough(current, previous, Chain)};
			previous = current;
			current = beyond;
			continue;
		}
		if (false == isRegular(*current))
			return false;
		auto const entersatstart{current->trPrev == previous};
		Chain.tracks.push_back(current);
		Chain.forward.push_back(entersatstart);
		if (current == To)
			return true;
		previous = current;
		current = entersatstart ? current->trNext : current->trPrev;
	}
	return false;
}

} // namespace

bool editor_track::find_chain(TTrack *From, TTrack const *To, chain &Chain, std::string &Error, bool const Switches)
{
	Chain = {};
	if (From == nullptr || To == nullptr)
	{
		Error = "Select the first and the last path of the fragment";
		return false;
	}
	if (false == isRegular(*From) || false == isRegular(*To))
	{
		Error = "The fragment has to consist of regular paths, without switches";
		return false;
	}

	Chain.tracks = {From};
	Chain.forward = {true};
	if (From != To && false == walkChain(From, To, true, Switches, Chain) && false == walkChain(From, To, false, Switches, Chain))
	{
		Chain = {};
		Error = Switches ? "The selected paths aren't connected along the main tracks of the switches" : "The selected paths aren't connected by a chain of regular paths (switches end the chain)";
		return false;
	}
	for (auto const &passage : Chain.switches)
	{
		if ((passage.track->iCategoryFlag & 15) != (From->iCategoryFlag & 15))
		{
			Error = "The fragment mixes different kinds of paths";
			Chain = {};
			return false;
		}
		Chain.length += bezier{passage.track->m_paths.front()}.plan_length();
	}

	return complete_chain(Chain, Error);
}

bool editor_track::complete_chain(chain &Chain, std::string &Error)
{
	auto *from{Chain.tracks.front()};
	auto *to{Chain.tracks.back()};
	auto const category{from->iCategoryFlag & 15};
	for (auto const *track : Chain.tracks)
	{
		if ((track->iCategoryFlag & 15) != category)
		{
			Error = "The fragment mixes different kinds of paths";
			Chain = {};
			return false;
		}
		Chain.length += track->Length();
		Chain.velocity = std::max(Chain.velocity, velocity(*track));
		auto radius{path_radius(track->m_paths.front(), 0.5)};
		if (radius == 0.0 && track->m_paths.front().radius != 0.f)
			radius = std::abs(track->m_paths.front().radius);
		if (radius > 0.0 && (Chain.radius == 0.0 || radius < Chain.radius))
			Chain.radius = radius;
	}

	auto const &first{from->m_paths.front()};
	auto const firstforward{Chain.forward.front()};
	Chain.start = first.points[firstforward ? segment_data::point::start : segment_data::point::end];
	Chain.start_direction = firstforward ? path_tangent(first, false) : -path_tangent(first, true);
	adjoining_direction(firstforward ? from->trPrev : from->trNext, Chain.start, false, Chain.start_direction, Chain.start_radius, Chain.start_turn);
	Chain.start_direction = glm::normalize(Chain.start_direction);

	auto const &last{to->m_paths.front()};
	auto const lastforward{Chain.forward.back()};
	Chain.end = last.points[lastforward ? segment_data::point::end : segment_data::point::start];
	Chain.end_direction = lastforward ? path_tangent(last, true) : -path_tangent(last, false);
	adjoining_direction(lastforward ? to->trNext : to->trPrev, Chain.end, true, Chain.end_direction, Chain.end_radius, Chain.end_turn);
	Chain.end_direction = glm::normalize(Chain.end_direction);

	Error.clear();
	return true;
}

std::vector<editor_track::chain> editor_track::chain_parts(chain const &Chain)
{
	std::vector<chain> parts;
	std::size_t first{0};
	auto const add = [&](std::size_t const End) {
		if (End <= first)
			return;
		chain part;
		part.tracks.assign(Chain.tracks.begin() + first, Chain.tracks.begin() + End);
		part.forward.assign(Chain.forward.begin() + first, Chain.forward.begin() + End);
		if (std::string error; complete_chain(part, error))
			parts.push_back(std::move(part));
		first = End;
	};
	for (auto const &passage : Chain.switches)
		add(passage.before);
	add(Chain.tracks.size());
	return parts;
}

namespace
{

bool plan_straight(segment_data const &Path, editor_track::straight_tolerance const &Tolerance)
{
	auto const chord{plan_of(Path.points[segment_data::point::end] - Path.points[segment_data::point::start])};
	auto const length{glm::length(chord)};
	if (length < 1e-3)
		return false;
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	if (Path.radius != 0.f && std::abs(Path.radius) < Tolerance.radius)
		return false;
	if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
		return true;
	auto const direction{chord / length};
	for (auto const index : {segment_data::point::control1, segment_data::point::control2})
		if (std::abs(cross(direction, plan_of(Path.points[index]))) > Tolerance.offset)
			return false;
	auto const tangentstart{plan_of(path_tangent(Path, false))};
	auto const tangentend{plan_of(path_tangent(Path, true))};
	if (glm::length(tangentstart) < 1e-9 || glm::length(tangentend) < 1e-9)
		return false;
	auto const a{glm::normalize(tangentstart)};
	auto const b{glm::normalize(tangentend)};
	auto const turn{std::abs(std::atan2(cross(a, b), glm::dot(a, b)))};
	auto const deviation{std::max(std::abs(cross(direction, a)), std::abs(cross(direction, b)))};
	return turn * Tolerance.radius <= length && deviation * Tolerance.radius <= length;
}

glm::dvec2 direction_at(TTrack const &Track, glm::dvec3 const &Joint, bool const Arriving, bool &Found)
{
	Found = false;
	for (auto const &path : Track.m_paths)
	{
		for (auto const atend : {false, true})
		{
			if (glm::distance(path.points[atend ? segment_data::point::end : segment_data::point::start], Joint) > kSamePoint)
				continue;
			auto const tangent{plan_of(path_tangent(path, atend))};
			if (glm::length(tangent) < 1e-9)
				continue;
			Found = true;
			auto const unit{glm::normalize(tangent)};
			return (atend == Arriving) ? unit : -unit;
		}
	}
	return {0.0, 1.0};
}

TTrack *neighbour_at(TTrack const &Track, int const Path, bool const Atend)
{
	if (has_switch_paths(Track))
		return Atend ? Track.SwitchExtension->pNexts[Path & 1] : Track.SwitchExtension->pPrevs[Path & 1]; // NOSONAR
	return Atend ? Track.trNext : Track.trPrev;
}

void rigid_move(TTrack &Track, glm::dvec3 const &Pivot, glm::dvec3 const &Target, double const Angle)
{
	for (auto &path : Track.m_paths)
	{
		for (auto const index : {segment_data::point::start, segment_data::point::end})
		{
			auto &point{path.points[index]};
			auto const moved{plan_of(Target) + turned(plan_of(point - Pivot), Angle)};
			point = {moved.x, point.y + Target.y - Pivot.y, moved.y};
		}
		for (auto const index : {segment_data::point::control1, segment_data::point::control2})
		{
			auto &control{path.points[index]};
			auto const moved{turned(plan_of(control), Angle)};
			control = {moved.x, control.y, moved.y};
		}
	}
}

void follow_joint(TTrack &Track, glm::dvec3 const &From, glm::dvec3 const &To, double const Angle)
{
	for (auto &path : Track.m_paths)
	{
		for (auto const atend : {false, true})
		{
			auto &point{path.points[atend ? segment_data::point::end : segment_data::point::start]};
			if (glm::distance(point, From) > kSamePoint)
				continue;
			point = To;
			auto &control{path.points[atend ? segment_data::point::control2 : segment_data::point::control1]};
			auto const moved{turned(plan_of(control), Angle)};
			control = {moved.x, control.y, moved.y};
		}
	}
}

} // namespace

void editor_track::place(TTrack &Track, glm::dvec3 const &From, glm::dvec3 const &To, double const Angle)
{
	rigid_move(Track, From, To, Angle);
}

bool editor_track::is_straight(TTrack const &Track, straight_tolerance const &Tolerance)
{
	if (false == is_supported(Track) || Track.m_editorremoved)
		return false;
	if (false == std::ranges::any_of(Track.m_paths, [&](segment_data const &Path) { return plan_straight(Path, Tolerance); }))
		return false;
	if (Track.eType != tt_Normal || Track.trPrev == nullptr || Track.trNext == nullptr)
		return true;
	auto const &path{Track.m_paths.front()};
	auto const &start{path.points[segment_data::point::start]};
	auto const &end{path.points[segment_data::point::end]};
	auto const length{glm::length(plan_of(end - start))};
	auto const direction{glm::normalize(plan_of(end - start))};
	bool foundbefore;
	bool foundafter;
	auto const before{direction_at(*Track.trPrev, start, true, foundbefore)};
	auto const after{direction_at(*Track.trNext, end, false, foundafter)};
	if (false == foundbefore || false == foundafter)
		return true;
	auto const kinkbefore{signed_angle(before, direction)};
	auto const kinkafter{signed_angle(direction, after)};
	if (std::abs(kinkbefore) <= Tolerance.angle || std::abs(kinkafter) <= Tolerance.angle || (kinkbefore > 0.0) != (kinkafter > 0.0))
		return true;
	return length / ((std::abs(kinkbefore) + std::abs(kinkafter)) * 0.5) >= Tolerance.radius;
}

namespace
{

// paths of tracks in line, in order along it
using StraightMembers = std::deque<std::pair<TTrack *, int>>;

// the line in the plan the paths of a straight lie along
struct StraightLine
{
	glm::dvec3 origin{0.0};
	glm::dvec2 direction{0.0, 1.0};
	editor_track::straight_tolerance tolerance;

	double lateral(glm::dvec3 const &Point) const { return std::abs(cross(direction, plan_of(Point - origin))); }
	// the path of the track which goes on along the line from the joint, -1 for none
	int pathFrom(TTrack const *Other, glm::dvec3 const &Joint) const;
	// adds the paths going on along the line from the first one, out of its end or out of its start
	void extend(StraightMembers &Members, TTrack *First, int const Firstpath, bool const Forward) const;
	// the paths and the ends of the straight, its length and grade
	void measure(StraightMembers const &Members, editor_track::straight &Result) const;
};

int StraightLine::pathFrom(TTrack const *Other, glm::dvec3 const &Joint) const
{
	if (Other == nullptr || false == editor_track::is_supported(*Other) || Other->m_editorremoved)
		return -1;
	for (int i = 0; i < static_cast<int>(Other->m_paths.size()); ++i)
	{
		auto const &path{Other->m_paths[i]};
		if (false == plan_straight(path, tolerance))
			continue;
		auto const &start{path.points[segment_data::point::start]};
		auto const &end{path.points[segment_data::point::end]};
		if (glm::distance(start, Joint) > kSamePoint && glm::distance(end, Joint) > kSamePoint)
			continue;
		if (auto const otherdirection{glm::normalize(plan_of(end - start))}; std::abs(cross(direction, otherdirection)) > tolerance.angle)
			continue;
		if (lateral(start) > tolerance.offset || lateral(end) > tolerance.offset)
			continue;
		return i;
	}
	return -1;
}

void StraightLine::extend(StraightMembers &Members, TTrack *First, int const Firstpath, bool const Forward) const
{
	TTrack const *current{First};
	int path{Firstpath};
	bool atend{Forward};
	while (true)
	{
		auto const &exit{current->m_paths[path].points[atend ? segment_data::point::end : segment_data::point::start]};
		auto *next{neighbour_at(*current, path, atend)};
		if (std::ranges::any_of(Members, [next](auto const &Member) { return Member.first == next; }))
			return;
		auto const nextpath{pathFrom(next, exit)};
		if (nextpath < 0)
			return;
		if (Forward)
			Members.emplace_back(next, nextpath);
		else
			Members.emplace_front(next, nextpath);
		atend = glm::distance(next->m_paths[nextpath].points[segment_data::point::start], exit) <= kSamePoint;
		current = next;
		path = nextpath;
	}
}

void StraightLine::measure(StraightMembers const &Members, editor_track::straight &Result) const
{
	double low{0.0};
	double high{0.0};
	glm::dvec3 lowpoint{origin};
	glm::dvec3 highpoint{origin};
	for (auto const &[track, path] : Members)
	{
		Result.tracks.push_back(track);
		Result.paths.push_back(path);
		for (auto const index : {segment_data::point::start, segment_data::point::end})
		{
			auto const &point{track->m_paths[path].points[index]};
			auto const along{glm::dot(plan_of(point - origin), direction)};
			if (along < low)
			{
				low = along;
				lowpoint = point;
			}
			if (along > high)
			{
				high = along;
				highpoint = point;
			}
		}
	}
	Result.start = lowpoint;
	Result.end = highpoint;
	Result.direction = direction;
	Result.length = high - low;
	Result.grade = Result.length > 0.0 ? (highpoint.y - lowpoint.y) / Result.length : 0.0;
}

} // namespace

editor_track::straight editor_track::find_straight(TTrack &Track, straight_tolerance const &Tolerance)
{
	straight result;
	if (false == is_straight(Track, Tolerance))
		return result;

	int firstpath{0};
	while (false == plan_straight(Track.m_paths[firstpath], Tolerance))
		++firstpath;
	auto const &first{Track.m_paths[firstpath]};
	auto const origin{first.points[segment_data::point::start]};
	auto const direction{glm::normalize(plan_of(first.points[segment_data::point::end] - origin))};
	StraightLine const line{origin, direction, Tolerance};
	StraightMembers run{{&Track, firstpath}};
	for (auto const forward : {true, false})
		line.extend(run, &Track, firstpath, forward);
	line.measure(run, result);
	auto azimuth{glm::degrees(std::atan2(direction.x, direction.y))};
	if (azimuth < 0.0)
		azimuth += 360.0;
	result.azimuth = azimuth;
	return result;
}

std::vector<editor_track::straight> editor_track::find_straights(double const Minimumlength, straight_tolerance const &Tolerance)
{
	std::vector<straight> result;
	std::unordered_set<TTrack const *> visited;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || visited.contains(track) || false == is_straight(*track, Tolerance))
			continue;
		auto line{find_straight(*track, Tolerance)};
		for (auto const *member : line.tracks)
			visited.insert(member);
		if (line.length >= Minimumlength)
			result.push_back(std::move(line));
	}
	std::ranges::sort(result, [](straight const &A, straight const &B) { return A.length > B.length; });
	return result;
}

namespace
{

// a track too short to tell its bend from a straight is a part of the curve where it lies along an arc or a transition of a design
bool hasDesignedBend(TTrack const &Track)
{
	auto const element{designed_element(Track)};
	return element.has_value() && element->kind != alignment::element_kind::straight;
}

// how far the first path of the track turns in the plan, run from its start or from its end
double ownTurn(TTrack const &Track, bool const Forward)
{
	auto const &path{Track.m_paths.front()};
	auto const begin{plan_of(path_tangent(path, false))};
	auto const finish{plan_of(path_tangent(path, true))};
	if (glm::length(begin) < 1e-9 || glm::length(finish) < 1e-9)
		return 0.0;
	auto const turn{signed_angle(glm::normalize(begin), glm::normalize(finish))};
	return Forward ? turn : -turn;
}

// the tracks of a curve walked both ways from one of them, each with the flag of being run from its start
struct CurveWalk
{
	editor_track::straight_tolerance tolerance;
	double side{0.0}; // the turn of the track walked from
	std::deque<std::pair<TTrack *, bool>> run;

	bool curved(TTrack const *Other) const;
	bool known(TTrack const *Other) const;
	bool reversing(TTrack const &Other, bool const Forward) const { return ownTurn(Other, Forward) * side < 0.0 && std::abs(ownTurn(Other, Forward)) > 1e-4; }
	void add(TTrack *Track, bool const Forward, bool const Throughend);
	// the track, or the switch, met after the previous one added; what follows it, none where the curve ends before it
	TTrack *takeTrack(TTrack *Track, TTrack const *Previous, bool const Throughend);
	TTrack *takeSwitch(TTrack *Switch, TTrack const *Previous, bool const Throughend);
	void walk(TTrack const &Track, bool const Throughend);
};

bool CurveWalk::curved(TTrack const *Other) const
{
	return Other != nullptr && Other->eType == tt_Normal && editor_track::is_supported(*Other) && false == Other->m_editorremoved && (false == editor_track::is_straight(*Other, tolerance) || hasDesignedBend(*Other));
}

bool CurveWalk::known(TTrack const *Other) const
{
	return std::ranges::any_of(run, [Other](auto const &Member) { return Member.first == Other; });
}

void CurveWalk::add(TTrack *Track, bool const Forward, bool const Throughend)
{
	if (Throughend)
		run.emplace_back(Track, Forward);
	else
		run.emplace_front(Track, false == Forward);
}

TTrack *CurveWalk::takeTrack(TTrack *Track, TTrack const *Previous, bool const Throughend)
{
	if (false == curved(Track))
		return nullptr;
	auto const entersatstart{Track->trPrev == Previous};
	if (reversing(*Track, Throughend == entersatstart))
		return nullptr;
	add(Track, entersatstart, Throughend);
	return entersatstart ? Track->trNext : Track->trPrev;
}

TTrack *CurveWalk::takeSwitch(TTrack *Switch, TTrack const *Previous, bool const Throughend)
{
	auto const &extension{*Switch->SwitchExtension};
	bool const atstart{extension.pPrevs[0] == Previous};
	if (atstart == (extension.pNexts[0] == Previous))
		return nullptr;
	auto *beyond{atstart ? extension.pNexts[0] : extension.pPrevs[0]};
	if (false == curved(beyond) || known(beyond) || reversing(*Switch, Throughend == atstart))
		return nullptr;
	add(Switch, atstart, Throughend);
	return beyond;
}

void CurveWalk::walk(TTrack const &Track, bool const Throughend)
{
	TTrack const *previous{&Track};
	TTrack *current{Throughend ? Track.trNext : Track.trPrev};
	while (current != nullptr && false == known(current))
	{
		auto *next{isPassable(*current) && false == current->m_editorremoved ? takeSwitch(current, previous, Throughend) : takeTrack(current, previous, Throughend)};
		previous = current;
		current = next;
	}
}

} // namespace

bool editor_track::find_curve(TTrack &Track, straight_tolerance const &Tolerance, double const Gauge, curve &Curve)
{
	Curve = {};
	CurveWalk way{Tolerance, 0.0, {}};
	if (false == way.curved(&Track))
		return false;

	way.run.emplace_back(&Track, true);
	way.side = ownTurn(Track, true);
	for (auto const throughend : {true, false})
		way.walk(Track, throughend);
	return analyse_curve({way.run.begin(), way.run.end()}, Gauge, Curve);
}

namespace
{

double curvatureOf(double const Radius)
{
	return Radius > 0.0 ? 1.0 / Radius : 0.0;
}

// reads the curve the paths of a run make by the turn, the length and the curvature of each
class CurveReader
{
  public:
	CurveReader(std::vector<std::pair<TTrack *, bool>> const &Run, double const Gauge) : run{Run}, gauge{Gauge} {}

	void read(editor_track::curve &Curve)
	{
		auto const kinks{findKinks()};
		for (std::size_t i = 0; i < run.size(); ++i)
			readPath(i, kinks[i], kinks[i + 1], Curve);
		auto const peak{*std::ranges::max_element(curvatures)};
		markTransitions(peak);
		auto const smallest{smallestRadius(peak)};
		countReversals(Curve);
		measureTransitions(Curve);
		Curve.radius = smallest;
		readArcs(Curve);
	}

  private:
	glm::dvec2 incoming(std::size_t const Index) const
	{
		auto const &path{run[Index].first->m_paths.front()};
		return glm::normalize(plan_of(run[Index].second ? path_tangent(path, false) : -path_tangent(path, true)));
	}

	glm::dvec2 outgoing(std::size_t const Index) const
	{
		auto const &path{run[Index].first->m_paths.front()};
		return glm::normalize(plan_of(run[Index].second ? path_tangent(path, true) : -path_tangent(path, false)));
	}

	glm::dvec3 joint(std::size_t const Index, bool const Atend) const
	{
		auto const &path{run[Index].first->m_paths.front()};
		return path.points[(run[Index].second == Atend) ? segment_data::point::end : segment_data::point::start];
	}

	// the angles between the paths at their joints, those at the ends of the run with the tracks beyond it
	std::vector<double> findKinks() const
	{
		std::vector kinks(run.size() + 1, 0.0);
		auto const *before{run.front().second ? run.front().first->trPrev : run.front().first->trNext};
		bool found{false};
		if (before != nullptr)
		{
			auto const direction{direction_at(*before, joint(0, false), true, found)};
			if (found)
				kinks.front() = signed_angle(direction, incoming(0));
		}
		if (auto const *after{run.back().second ? run.back().first->trNext : run.back().first->trPrev}; after != nullptr)
		{
			auto const direction{direction_at(*after, joint(run.size() - 1, true), false, found)};
			if (found)
				kinks.back() = signed_angle(outgoing(run.size() - 1), direction);
		}
		for (std::size_t i = 1; i < run.size(); ++i)
			kinks[i] = signed_angle(outgoing(i - 1), incoming(i));
		return kinks;
	}

	// the turn of the path with a half of the kinks at its ends, its length and curvature, the cant it takes
	void readPath(std::size_t const Index, double const Kinkbefore, double const Kinkafter, editor_track::curve &Curve)
	{
		auto const &path{run[Index].first->m_paths.front()};
		auto const length{run[Index].first->eType == tt_Switch ? bezier{path}.plan_length() : run[Index].first->Length()};
		auto const internal{signed_angle(incoming(Index), outgoing(Index))};
		turns.push_back(internal + Kinkbefore * 0.5 + Kinkafter * 0.5);
		lengths.push_back(length);
		auto const curvaturestart{curvatureOf(path_radius(path, 0.0))};
		auto const curvatureend{curvatureOf(path_radius(path, 1.0))};
		double curvature{curvatureOf(path_radius(path, 0.5))};
		if (curvature == 0.0 && path.radius != 0.f)
			curvature = 1.0 / std::abs(path.radius);
		if (curvature == 0.0 && length > 1e-3)
			curvature = std::abs(turns.back()) / length;
		curvatures.push_back(curvature);
		varying.push_back(std::abs(curvaturestart - curvatureend) > 0.1 * std::max(curvaturestart, curvatureend));
		for (auto const roll : path.rolls)
			Curve.cant = std::max(Curve.cant, gauge * std::sin(std::abs(glm::radians(static_cast<double>(roll)))));
	}

	// old sceneries make a transition of short arcs of growing radius, a longer arc of a larger radius is a part of a compound curve
	void markTransitions(double const Peak)
	{
		constexpr double kShortestCompoundArc{30.0};
		std::size_t first{0};
		while (first < run.size())
		{
			auto last{first + 1};
			while (last < run.size() && false == varying[first] && false == varying[last] && std::abs(curvatures[last] - curvatures[first]) <= 0.05 * curvatures[first])
				++last;
			if (auto const length{std::accumulate(lengths.begin() + first, lengths.begin() + last, 0.0)}; curvatures[first] < 0.9 * Peak && (varying[first] || length < kShortestCompoundArc || curvatures[first] < 0.1 * Peak))
				for (auto i = first; i < last; ++i)
					varying[i] = true;
			first = last;
		}
	}

	double smallestRadius(double const Peak) const
	{
		double smallest{0.0};
		for (std::size_t i = 0; i < run.size(); ++i)
			if (false == varying[i] && curvatures[i] > 0.0 && (smallest == 0.0 || 1.0 / curvatures[i] < smallest))
				smallest = 1.0 / curvatures[i];
		if (smallest == 0.0 && Peak > 0.0)
			smallest = 1.0 / Peak;
		return smallest;
	}

	void countReversals(editor_track::curve &Curve) const
	{
		int sign{0};
		for (auto const turn : turns)
		{
			Curve.turn += turn;
			int const current{turn_sign(turn)};
			if (current != 0 && sign != 0 && current != sign)
				++Curve.reversals;
			if (current != 0)
				sign = current;
		}
	}

	void measureTransitions(editor_track::curve &Curve) const
	{
		for (std::size_t i = 0; i < run.size() && varying[i]; ++i)
			Curve.transition_in += lengths[i];
		for (std::size_t i = run.size(); i > 0 && varying[i - 1]; --i)
			Curve.transition_out += lengths[i - 1];
		if (Curve.transition_in + Curve.transition_out >= std::accumulate(lengths.begin(), lengths.end(), 0.0))
		{
			Curve.transition_in = 0.0;
			Curve.transition_out = 0.0;
		}
	}

	// the arcs of the curve, when they make a compound one
	void readArcs(editor_track::curve &Curve) const
	{
		using arc_part = editor_track::curve::arc_part;
		std::vector<arc_part> arcs;
		double between{0.0};
		for (std::size_t i = 0; i < run.size(); ++i)
		{
			if (varying[i] || curvatures[i] <= 0.0)
			{
				if (false == arcs.empty())
					between += lengths[i];
				continue;
			}
			if (auto const radius{1.0 / curvatures[i]}; false == arcs.empty() && std::abs(arcs.back().radius - radius) < 0.05 * radius)
				arcs.back().turn += (lengths[i] + between) / radius;
			else
				arcs.emplace_back(radius, lengths[i] / radius, arcs.empty() ? 0.0 : between);
			between = 0.0;
		}
		if (arcs.size() < 2 || Curve.reversals != 0)
			return;
		auto const [low, high]{std::ranges::minmax_element(arcs, [](arc_part const &A, arc_part const &B) { return A.radius < B.radius; })};
		if (high->radius - low->radius > 0.1 * low->radius)
		{
			Curve.compound = true;
			Curve.radius = arcs.front().radius;
			Curve.arcs = arcs;
		}
	}

	std::vector<std::pair<TTrack *, bool>> const &run;
	double gauge;
	std::vector<double> turns; // of each path
	std::vector<double> lengths;
	std::vector<bool> varying; // the curvature changes along the path, or it's a part of a transition
	std::vector<double> curvatures;
};

// the arcs of the pieces of a curve, the transitions before the first one, between them and after the last one
struct PieceArcs
{
	std::vector<editor_track::curve::arc_part> arcs;
	double in{0.0};
	double between{0.0}; // after the last arc
	bool inside{false}; // a straight between two arcs: no curve of one vertex
};

PieceArcs arcsOf(std::vector<curve_piece> const &Pieces)
{
	PieceArcs result;
	auto &arcs{result.arcs};
	auto straight{false};
	for (auto const &piece : Pieces)
	{
		auto const even{std::abs(piece.from - piece.to) <= 0.02 * std::max(piece.from, piece.to)};
		if (even && piece.from < 1e-6)
		{
			straight = false == arcs.empty();
			continue;
		}
		if (false == even)
		{
			(arcs.empty() ? result.in : result.between) += piece.length;
			continue;
		}
		result.inside = result.inside || straight;
		if (auto const radius{2.0 / (piece.from + piece.to)}; false == arcs.empty() && result.between < 1e-6 && std::abs(arcs.back().radius - radius) <= 0.02 * radius)
			arcs.back().turn += piece.length / radius;
		else
			arcs.emplace_back(radius, piece.length / radius, arcs.empty() ? 0.0 : result.between);
		result.between = 0.0;
	}
	return result;
}

// along the stored designs the curve is read from their elements, as it was laid, the paths along none by their own curvature: the
// curve of two lines laid one after another made of the arcs and the transitions of both, however short they are
void takePieces(editor_track::curve &Curve, std::vector<curve_piece> const &Pieces)
{
	auto const designed{arcsOf(Pieces)};
	if (designed.arcs.empty() || designed.inside)
		return;
	Curve.laid = true;
	Curve.transition_in = designed.in;
	Curve.transition_out = designed.between;
	Curve.radius = designed.arcs.front().radius;
	Curve.compound = designed.arcs.size() > 1;
	Curve.arcs.clear();
	if (Curve.compound)
		Curve.arcs = designed.arcs;
}

// the curve as the vertex of its alignment has it
void takeVertex(editor_track::curve &Curve, alignment::vertex const &Shape)
{
	Curve.designed = Shape;
	Curve.radius = Shape.radius;
	Curve.transition_in = Shape.transition_in;
	Curve.transition_out = Shape.transition_out;
	Curve.cant = Shape.cant;
	Curve.compound = Shape.compound && false == Shape.arcs.empty();
	Curve.arcs.clear();
	if (Curve.compound)
	{
		Curve.arcs.emplace_back(Shape.radius, Shape.share, 0.0);
		for (auto const &arc : Shape.arcs)
			Curve.arcs.emplace_back(arc.radius, arc.share, arc.transition);
	}
}

} // namespace

bool editor_track::analyse_curve(std::vector<std::pair<TTrack *, bool>> const &Run, double const Gauge, curve &Curve)
{
	Curve = {};
	if (Run.empty())
		return false;
	CurveReader{Run, Gauge}.read(Curve);
	if (std::vector<curve_piece> pieces; Curve.reversals == 0 && designed_pieces(Run, pieces))
		takePieces(Curve, pieces);
	if (Curve.reversals == 0)
		if (auto const designed{alignment_store::vertex_of(Run)})
			takeVertex(Curve, designed->shape);
	Curve.from = Run.front().first;
	Curve.to = Run.back().first;
	return true;
}

bool editor_track::find_run(TTrack &Track, double const Limit, chain &Chain, std::string &Error)
{
	auto const category{Track.iCategoryFlag & 15};
	auto const regular = [&](TTrack const *Other) { return Other != nullptr && Other->eType == tt_Normal && is_supported(*Other) && false == Other->m_editorremoved && (Other->iCategoryFlag & 15) == category; };
	if (false == regular(&Track))
	{
		Error = "A line is made of regular paths, a switch ends it";
		return false;
	}
	straight_tolerance const tolerance;
	std::array<TTrack *, 2> ends{&Track, &Track};
	std::vector<TTrack const *> visited{&Track};
	for (int side = 0; side < 2; ++side)
	{
		TTrack const *previous{&Track};
		TTrack *current{side == 0 ? Track.trNext : Track.trPrev};
		double length{0.0};
		// past the limit the line goes on to the next straight, so it doesn't end inside a curve
		while (regular(current) && std::ranges::find(visited, current) == visited.end() && (length < Limit || (length < 3.0 * Limit && false == is_straight(*ends[side], tolerance))))
		{
			visited.push_back(current);
			ends[side] = current;
			length += current->Length();
			auto const entersatstart{current->trPrev == previous};
			previous = current;
			current = entersatstart ? current->trNext : current->trPrev;
		}
	}
	return find_chain(ends[1], ends[0], Chain, Error);
}

namespace
{

// reads the curves of a chain into the vertices of a line
class LineReader
{
  public:
	LineReader(editor_track::chain const &Chain, editor_track::straight_tolerance const &Tolerance, double const Gauge, alignment::transition_shape const Shape)
	    : chain{Chain}, gauge{Gauge}, transition{Shape}, count{Chain.tracks.size()}, straight(count), turns(count)
	{
		for (std::size_t i = 0; i < count; ++i)
		{
			straight[i] = editor_track::is_straight(*chain.tracks[i], Tolerance);
			turns[i] = signed_angle(tangentIn(i), tangentOut(i));
		}
	}

	std::vector<editor_track::line_vertex> read()
	{
		std::size_t i{0};
		while (i < count)
		{
			if (straight[i])
			{
				addKink(i);
				++i;
				continue;
			}
			auto const first{i};
			i = curveEnd(first);
			addCurves(first, i);
		}
		return std::move(result);
	}

  private:
	segment_data const &path(std::size_t const Index) const
	{
		return chain.tracks[Index]->m_paths.front();
	}

	glm::dvec2 tangentIn(std::size_t const Index) const
	{
		return glm::normalize(plan_of(chain.forward[Index] ? path_tangent(path(Index), false) : -path_tangent(path(Index), true)));
	}

	glm::dvec2 tangentOut(std::size_t const Index) const
	{
		return glm::normalize(plan_of(chain.forward[Index] ? path_tangent(path(Index), true) : -path_tangent(path(Index), false)));
	}

	glm::dvec2 pointIn(std::size_t const Index) const
	{
		return plan_of(path(Index).points[chain.forward[Index] ? segment_data::point::start : segment_data::point::end]);
	}

	glm::dvec2 pointOut(std::size_t const Index) const
	{
		return plan_of(path(Index).points[chain.forward[Index] ? segment_data::point::end : segment_data::point::start]);
	}

	double curvature(std::size_t const Index, double const T) const
	{
		return curvatureOf(path_radius(path(Index), T));
	}

	// the curvature of the path fades out at its end along the chain
	bool eases(std::size_t const Index, bool const Atend) const
	{
		double peak{0.0};
		for (auto const t : {0.0, 0.25, 0.5, 0.75, 1.0})
			peak = std::max(peak, curvature(Index, t));
		return peak > 0.0 && curvature(Index, chain.forward[Index] == Atend ? 1.0 : 0.0) < 0.05 * peak;
	}

	double turnOf(std::size_t const From, std::size_t const To) const
	{
		return std::abs(std::accumulate(turns.begin() + From, turns.begin() + To + 1, 0.0));
	}

	// the length of a transition of the turn into the radius
	double transitionLength(double const Radius, double const Turn) const
	{
		return transition == alignment::transition_shape::clothoid ? 2.0 * Radius * Turn : 2.0 * Radius * std::tan(Turn);
	}

	// how many of the paths from First to Last the length takes from the start of them, or from their end
	std::size_t pathsAlong(double const Length, std::size_t const First, std::size_t const Last, bool const Fromstart) const
	{
		std::size_t taken{0};
		double covered{0.0};
		while (covered < Length - 1e-6 && taken <= Last - First)
		{
			covered += chain.tracks[Fromstart ? First + taken : Last - taken]->Length();
			++taken;
		}
		return taken;
	}

	// a curve of two transitions with no arc between them
	void refineEased(editor_track::line_vertex &Vertex, std::size_t const First, std::size_t const Last) const
	{
		auto &shape{Vertex.shape};
		auto joint{First};
		for (auto k = First; k < Last; ++k)
			if (curvature(k, chain.forward[k] ? 1.0 : 0.0) > curvature(joint, chain.forward[joint] ? 1.0 : 0.0))
				joint = k;
		double tangentin;
		double tangentout;
		if (alignment::spiral_tangents(transition, turnOf(First, joint), turnOf(joint + 1, Last), tangentin, tangentout))
		{
			shape.radius = 0.5 * (glm::distance(Vertex.position, pointIn(First)) / tangentin + glm::distance(pointOut(Last), Vertex.position) / tangentout);
			shape.transition_in = transitionLength(shape.radius, turnOf(First, joint));
			shape.transition_out = transitionLength(shape.radius, turnOf(joint + 1, Last));
		}
	}

	// a curve of an arc between its transitions, of In and Out paths
	void refineArc(editor_track::curve &Curve, std::size_t const First, std::size_t const Last, std::size_t const In, std::size_t const Out) const
	{
		auto const arc{turnOf(First + In, Last - Out)};
		if (false == (arc > 1e-6 && arc < 2.0 * glm::pi<double>() - 1e-3))
			return;
		Curve.radius = glm::distance(pointIn(First + In), pointOut(Last - Out)) / (2.0 * std::sin(arc * 0.5));
		if (In > 0)
			Curve.transition_in = transitionLength(Curve.radius, turnOf(First, First + In - 1));
		if (Out > 0)
			Curve.transition_out = transitionLength(Curve.radius, turnOf(Last - Out + 1, Last));
	}

	// the radius and the transitions of a simple curve by the ends of its paths
	void refine(editor_track::line_vertex &Vertex, std::size_t const First, std::size_t const Last) const
	{
		auto &shape{Vertex.shape};
		if (shape.designed.has_value() || shape.compound || shape.reversals != 0)
			return;
		auto const in{shape.transition_in > 0.0 ? pathsAlong(shape.transition_in, First, Last, true) : 0};
		auto const out{shape.transition_out > 0.0 ? pathsAlong(shape.transition_out, First, Last, false) : 0};
		if (Last > First && shape.transition_in <= 0.0 && shape.transition_out <= 0.0 && eases(First, false) && eases(Last, true))
			refineEased(Vertex, First, Last);
		else if (in + out <= Last - First)
			refineArc(shape, First, Last, in, out);
	}

	// the curve of the paths from First to Last as a vertex where the tangents at its ends meet
	void addCurve(std::size_t const First, std::size_t const Last)
	{
		auto const a{pointIn(First)};
		auto const b{pointOut(Last)};
		auto const directionin{tangentIn(First)};
		auto const directionout{tangentOut(Last)};
		auto const determinant{cross(directionin, directionout)};
		if (std::abs(determinant) < 1e-6)
			return;
		editor_track::line_vertex vertex;
		vertex.position = a + directionin * (cross(b - a, directionout) / determinant);
		std::vector<std::pair<TTrack *, bool>> run;
		for (auto i = First; i <= Last; ++i)
			run.emplace_back(chain.tracks[i], chain.forward[i]);
		editor_track::analyse_curve(run, gauge, vertex.shape);
		refine(vertex, First, Last);
		result.push_back(vertex);
	}

	// a vertex without a curve where the straight path meets the next one at an angle
	void addKink(std::size_t const Index)
	{
		if (Index + 1 < count && straight[Index + 1] && std::abs(signed_angle(tangentOut(Index), tangentIn(Index + 1))) > 1e-3)
		{
			editor_track::line_vertex vertex;
			vertex.position = pointOut(Index);
			vertex.kink = true;
			result.push_back(vertex);
		}
	}

	// the path the curve from the first one ends before
	std::size_t curveEnd(std::size_t const First) const
	{
		auto i{First};
		int sign{0};
		while (i < count && false == straight[i])
		{
			int const current{turn_sign(turns[i])};
			// a reverse curve: the next one starts here
			if (current != 0 && sign != 0 && current != sign)
				return i;
			if (i > First && (eases(i - 1, true) || eases(i, false)))
				return i;
			if (current != 0)
				sign = current;
			++i;
		}
		return i;
	}

	// the curve of the paths from First to before End, parted where it turns too much for one vertex
	void addCurves(std::size_t const First, std::size_t const End)
	{
		auto const kLongestTurn{0.85 * glm::pi<double>()};
		auto const total{std::abs(std::accumulate(turns.begin() + First, turns.begin() + End, 0.0))};
		auto const parts{std::max(1.0, std::ceil(total / kLongestTurn))};
		auto start{First};
		double turned{0.0};
		double part{1.0};
		for (auto k = First; k + 1 < End; ++k)
		{
			if (part >= parts)
				break;
			turned += std::abs(turns[k]);
			if (turned >= total * part / parts)
			{
				addCurve(start, k);
				start = k + 1;
				part += 1.0;
			}
		}
		addCurve(start, End - 1);
	}

	editor_track::chain const &chain;
	double gauge;
	alignment::transition_shape transition;
	std::size_t count;
	std::vector<bool> straight; // of each path
	std::vector<double> turns;
	std::vector<editor_track::line_vertex> result;
};

} // namespace

std::vector<editor_track::line_vertex> editor_track::recognize_line(chain const &Chain, straight_tolerance const &Tolerance, double const Gauge, alignment::transition_shape const Shape)
{
	return LineReader{Chain, Tolerance, Gauge, Shape}.read();
}

namespace
{

// shorter remainders of a straight path are absorbed by moving the joint instead of splitting the path
double split_margin(double const Length)
{
	return std::max(0.5, 0.002 * Length);
}

// whether the track can go on a run of straights beyond an end of the chain
bool isRunnable(TTrack const *Track, editor_track::chain const &Chain, editor_track::straight_run const &Run, editor_track::straight_tolerance const &Tolerance)
{
	if (std::string reason; Track->eType != tt_Normal || Track->m_editorremoved || false == editor_track::can_edit_geometry(*Track, reason))
		return false;
	if (std::ranges::find(Chain.tracks, Track) != Chain.tracks.end() || std::ranges::find(Run.tracks, Track) != Run.tracks.end())
		return false;
	return plan_straight(Track->m_paths.front(), Tolerance);
}

// the head of a run of straights beyond an end of a chain
struct RunHead
{
	TTrack *next{nullptr};
	glm::dvec3 joint{0.0};
	glm::dvec2 origin{0.0};
	glm::dvec2 direction{0.0, 1.0};

	// adds the next track to the run; false when it doesn't go on in line
	bool advance(editor_track::straight_run &Run, editor_track::straight_tolerance const &Tolerance);
};

RunHead runHead(editor_track::chain const &Chain, bool const Atend)
{
	auto const *edge{Atend ? Chain.tracks.back() : Chain.tracks.front()};
	bool const forward{Atend ? Chain.forward.back() : Chain.forward.front()};
	RunHead head;
	head.next = forward == Atend ? edge->trNext : edge->trPrev;
	head.joint = Atend ? Chain.end : Chain.start;
	head.origin = plan_of(head.joint);
	head.direction = glm::normalize(plan_of(Atend ? Chain.end_direction : -Chain.start_direction));
	return head;
}

bool RunHead::advance(editor_track::straight_run &Run, editor_track::straight_tolerance const &Tolerance)
{
	auto const &path{next->m_paths.front()};
	bool const outward{glm::distance(path.points[segment_data::point::start], joint) <= kSamePoint};
	if (false == outward && false == (glm::distance(path.points[segment_data::point::end], joint) <= kSamePoint))
		return false;
	auto const &opposite{path.points[outward ? segment_data::point::end : segment_data::point::start]};
	if (Run.tracks.empty())
	{
		auto const own{glm::normalize(plan_of(opposite - joint))};
		if (std::abs(cross(direction, own)) > 0.01 || glm::dot(direction, own) <= 0.0)
			return false;
		direction = own;
	}
	auto const offset{plan_of(opposite) - origin};
	auto const along{glm::dot(offset, direction)};
	if (along <= Run.length + 1e-3 || std::abs(cross(direction, offset)) > Tolerance.offset)
		return false;
	Run.tracks.push_back(next);
	Run.outward.push_back(outward);
	Run.length = along;
	joint = opposite;
	next = outward ? next->trNext : next->trPrev;
	return true;
}

} // namespace

editor_track::straight_run editor_track::straight_beyond(chain const &Chain, bool const Atend, straight_tolerance const &Tolerance)
{
	straight_run run;
	if (Chain.tracks.empty())
		return run;
	auto head{runHead(Chain, Atend)};
	while (head.next != nullptr && run.tracks.size() < 1000 && isRunnable(head.next, Chain, run, Tolerance))
	{
		if (false == head.advance(run, Tolerance))
			break;
	}
	return run;
}

double editor_track::run_reserve(straight_run const &Run)
{
	if (Run.tracks.empty())
		return 0.0;
	return std::max(0.0, Run.length - split_margin(chord_length(Run.tracks.back()->m_paths.front())) - 0.01);
}

namespace
{

// the track split at the share of its chord from its near end, and its near part; none when it can't be split
TTrack *splitNear(TTrack &Track, bool const Outward, double const Share, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created)
{
	auto const &path{Track.m_paths.front()};
	auto const &nearpoint{path.points[Outward ? segment_data::point::start : segment_data::point::end]};
	auto const &farpoint{path.points[Outward ? segment_data::point::end : segment_data::point::start]};
	auto const t{editor_track::nearest_parameter(Track, nearpoint + (farpoint - nearpoint) * Share)};
	auto const before{editor_track::capture(Track)};
	auto *created{editor_track::split_path(Track, t)};
	if (created == nullptr)
		return nullptr;
	States.emplace_back(&Track, before);
	Created.push_back(created);
	return Outward ? &Track : created;
}

} // namespace

TTrack *editor_track::take_straight(straight_run const &Run, TTrack *Edge, glm::dvec3 const &Joint, glm::dvec3 const &Cut, std::vector<std::pair<TTrack *, state>> &States, std::vector<TTrack *> &Created)
{
	auto const length{glm::length(plan_of(Cut - Joint))};
	auto *edge{Edge};
	double covered{0.0};
	for (std::size_t i = 0; i < Run.tracks.size(); ++i)
	{
		auto *track{Run.tracks[i]};
		auto const outward{Run.outward[i]};
		auto const &path{track->m_paths.front()};
		auto const pathlength{chord_length(path)};
		auto const margin{split_margin(pathlength)};
		auto const remaining{length - covered};
		if (remaining <= margin)
		{
			if (std::abs(remaining) > 1e-4)
			{
				States.emplace_back(track, capture(*track));
				move_point(*track, {0, outward ? point_kind::start : point_kind::end}, Cut);
				commit({track});
			}
			return edge;
		}
		if (remaining < pathlength - margin)
		{
			auto *part{splitNear(*track, outward, remaining / pathlength, States, Created)};
			return part != nullptr ? part : edge;
		}
		edge = track;
		covered += pathlength;
	}
	return edge;
}

namespace
{

using route_node = std::tuple<TTrack *, int, bool>;

std::vector<route_node> route_next(route_node const &Node)
{
	std::vector<route_node> result;
	auto *track{std::get<0>(Node)};
	auto const path{std::get<1>(Node)};
	auto const forward{std::get<2>(Node)};
	auto const &exit{track->m_paths[path].points[forward ? segment_data::point::end : segment_data::point::start]};
	auto *next{neighbour_at(*track, path, forward)};
	if (next == nullptr || next == track || next->m_editorremoved || false == editor_track::is_supported(*next) || (next->iCategoryFlag & 15) != (track->iCategoryFlag & 15))
		return result;
	for (int i = 0; i < static_cast<int>(next->m_paths.size()); ++i)
	{
		auto const &candidate{next->m_paths[i]};
		if (geometry::plan_distance(candidate.points[segment_data::point::start], exit) <= kSamePoint)
			result.emplace_back(next, i, true);
		else if (geometry::plan_distance(candidate.points[segment_data::point::end], exit) <= kSamePoint)
			result.emplace_back(next, i, false);
	}
	return result;
}

} // namespace

bool editor_track::find_route(TTrack *From, TTrack const *To, route &Route, std::string &Error)
{
	Route = {};
	if (From == nullptr || To == nullptr || false == is_supported(*From) || false == is_supported(*To))
	{
		Error = "Select the first and the last path of the route";
		return false;
	}
	if (From == To)
	{
		Route.spans.emplace_back(From, 0, true);
		Error.clear();
		return true;
	}
	std::vector<route_node> nodes;
	std::vector<int> parents;
	std::map<route_node, int> visited;
	for (int i = 0; i < static_cast<int>(From->m_paths.size()); ++i)
		for (auto const forward : {true, false})
		{
			route_node const node{From, i, forward};
			visited.try_emplace(node, static_cast<int>(nodes.size()));
			nodes.push_back(node);
			parents.push_back(-1);
		}
	int goal{-1};
	std::size_t walked{0};
	while (walked < nodes.size() && goal < 0 && nodes.size() < 200000)
	{
		for (auto const &next : route_next(nodes[walked]))
		{
			if (std::get<0>(next) == From || visited.contains(next))
				continue;
			visited.try_emplace(next, static_cast<int>(nodes.size()));
			nodes.push_back(next);
			parents.push_back(static_cast<int>(walked));
			if (std::get<0>(next) == To)
			{
				goal = static_cast<int>(nodes.size()) - 1;
				break;
			}
		}
		++walked;
	}
	if (goal < 0)
	{
		Error = "No route connects the selected paths";
		return false;
	}
	for (int index = goal; index >= 0; index = parents[index])
		Route.spans.emplace_back(std::get<0>(nodes[index]), std::get<1>(nodes[index]), std::get<2>(nodes[index]));
	std::ranges::reverse(Route.spans);
	Error.clear();
	return true;
}

namespace
{

// a path of a way, how long the way is past it, and the paths it can go on along
struct RouteStep
{
	route_node node;
	double after{0.0};
	std::vector<route_node> next;
	std::size_t index{0};
};

// the search for a way to a track as long as given, passing the middle given
struct RouteSearch
{
	static double constexpr kSlack{1.0}; // m
	static double constexpr kMiddle{2.0}; // m, the length along a path being measured on its curve only roughly
	static std::size_t constexpr kMost{200000}; // paths walked

	TTrack const *to{nullptr};
	double length{0.0};
	glm::dvec3 middle{0.0};
	std::size_t walked{0};

	// how long the way is past the path, below 0 when the way can't go on along it
	double along(route_node const &Node, double const Before) const;
	bool walk(route_node const &First, editor_track::route &Route);
};

double RouteSearch::along(route_node const &Node, double const Before) const
{
	auto const half{length * 0.5};
	bezier const curve{std::get<0>(Node)->m_paths[std::get<1>(Node)]};
	auto const own{curve.plan_length(16)};
	auto const after{Before + own};
	if (after > length + kSlack)
		return -1.0;
	if (Before <= half && after >= half && own > 1e-6)
	{
		auto const share{(half - Before) / own};
		if (geometry::plan_distance(curve.point(std::get<2>(Node) ? share : 1.0 - share), middle) > kMiddle + own * 0.02)
			return -1.0;
	}
	return after;
}

void addSpan(editor_track::route &Route, route_node const &Node)
{
	auto const &[track, path, forward]{Node};
	Route.spans.emplace_back(track, path, forward);
}

// depth first, a way given up as it gets longer than the route, or passes the half of it away from the middle; a line of some
// thousand paths is walked without the depth of calls
bool RouteSearch::walk(route_node const &First, editor_track::route &Route)
{
	auto const start{along(First, 0.0)};
	if (start < 0.0)
		return false;
	std::vector<RouteStep> way{{First, start, route_next(First)}};
	std::unordered_set<TTrack const *> on_way{std::get<0>(First)};
	while (false == way.empty() && walked < kMost)
	{
		auto &top{way.back()};
		if (top.index >= top.next.size())
		{
			on_way.erase(std::get<0>(top.node));
			way.pop_back();
			continue;
		}
		auto const node{top.next[top.index++]};
		auto const *track{std::get<0>(node)};
		if (on_way.contains(track))
			continue;
		++walked;
		auto const after{along(node, top.after)};
		if (after < 0.0)
			continue;
		if (track == to)
		{
			if (std::abs(after - length) > kSlack)
				continue;
			for (auto const &done : way)
				addSpan(Route, done.node);
			addSpan(Route, node);
			return true;
		}
		on_way.insert(track);
		way.emplace_back(node, after, route_next(node));
	}
	return false;
}

} // namespace

bool editor_track::find_route_along(TTrack *From, TTrack const *To, double const Length, glm::dvec3 const &Middle, route &Route)
{
	Route = {};
	if (From == nullptr || To == nullptr || From == To || false == is_supported(*From) || false == is_supported(*To))
		return false;
	RouteSearch search{To, Length, Middle};
	for (int i = 0; i < static_cast<int>(From->m_paths.size()); ++i)
		for (auto const forward : {true, false})
			if (search.walk({From, i, forward}, Route))
				return true;
	return false;
}

namespace
{

bool bends(TTrack const &Of, int const Path)
{
	bezier const curve{Of.m_paths[Path]};
	auto const from{plan_of(curve.first(0.0))};
	auto const to{plan_of(curve.first(1.0))};
	return glm::length(from) > 1e-9 && glm::length(to) > 1e-9 && std::abs(std::atan2(from.x * to.y - from.y * to.x, glm::dot(from, to))) > 0.002;
}

// through a switch the run goes along its first path, the main one; but where that one bends and the other runs straight,
// as in the quarters of a double slip, straight on
int mainPathOf(TTrack const &Of)
{
	for (int i = 1; i < static_cast<int>(Of.m_paths.size()); ++i)
		if (bends(Of, 0) && false == bends(Of, i))
			return i;
	return 0;
}

// the paths a run goes on along from the one given, up to the length
std::vector<route_node> runFrom(route_node const &Start, double const Maximum)
{
	std::vector<route_node> nodes;
	auto last{Start};
	double length{0.0};
	while (nodes.size() < 5000 && length < Maximum)
	{
		auto const candidates{route_next(last)};
		if (candidates.empty())
			return nodes;
		auto chosen{candidates.front()};
		for (auto const &candidate : candidates)
			if (std::get<1>(candidate) == mainPathOf(*std::get<0>(candidate)))
				chosen = candidate;
		auto const *track{std::get<0>(chosen)};
		if (track == std::get<0>(Start) || std::ranges::any_of(nodes, [track](route_node const &Other) { return std::get<0>(Other) == track; }))
			return nodes;
		nodes.push_back(chosen);
		length += bezier(track->m_paths[std::get<1>(chosen)]).plan_length(8);
		last = chosen;
	}
	return nodes;
}

} // namespace

editor_track::route editor_track::run_route(TTrack &Track, double const Maximum, int const Path)
{
	route result;
	if (false == is_supported(Track))
		return result;
	auto const own{Path >= 0 && Path < static_cast<int>(Track.m_paths.size()) ? Path : mainPathOf(Track)};
	auto const ahead{runFrom({&Track, own, true}, Maximum)};
	auto const behind{runFrom({&Track, own, false}, Maximum)};
	for (auto node = behind.rbegin(); node != behind.rend(); ++node)
		if (std::ranges::none_of(ahead, [&](route_node const &Other) { return std::get<0>(Other) == std::get<0>(*node); }))
			result.spans.emplace_back(std::get<0>(*node), std::get<1>(*node), false == std::get<2>(*node));
	result.spans.emplace_back(&Track, own, true);
	for (auto const &[track, path, forward] : ahead)
		result.spans.emplace_back(track, path, forward);
	return result;
}

editor_track::route editor_track::route_of(chain const &Chain)
{
	route result;
	for (std::size_t i = 0; i < Chain.tracks.size(); ++i)
		result.spans.emplace_back(Chain.tracks[i], 0, Chain.forward[i]);
	return result;
}

double editor_track::route_speed(route const &Route)
{
	std::vector<std::pair<double, double>> speeds;
	auto total{0.0};
	for (auto const &span : Route.spans)
		if (auto const speed{velocity(*span.track)}; speed > 0.0)
		{
			speeds.emplace_back(speed, std::abs(span.to - span.from));
			total += speeds.back().second;
		}
	std::ranges::sort(speeds);
	auto passed{0.0};
	for (auto const &[speed, length] : speeds)
		if ((passed += length) >= total * 0.5)
			return speed;
	return 100.0;
}

namespace
{

// the sample of a curve, its chainage, position and span left to the caller
editor_track::route_sample sampleAt(bezier const &Curve, segment_data const &Part, bool const Forward, double const T)
{
	auto derivative{Curve.first(T)};
	if (false == Forward)
		derivative = -derivative;
	auto const second{Curve.second(T)};
	auto const planar{std::hypot(derivative.x, derivative.z)};
	editor_track::route_sample sample;
	sample.cant = 1.5 * std::sin(std::abs(glm::radians(Part.rolls[0] + (Part.rolls[1] - Part.rolls[0]) * T)));
	if (planar > 1e-9)
	{
		sample.direction = plan_of(derivative) / planar;
		sample.grade = derivative.y / planar;
		sample.curvature = (derivative.x * second.z - derivative.z * second.x) / (planar * planar * planar);
	}
	return sample;
}

// samples a curve of a path of the route, going on from the chainage given
void samplePart(segment_data const &Part, bool const Forward, std::size_t const Span, double const Step, double &Chainage, std::vector<editor_track::route_sample> &Samples)
{
	bezier const curve{Part};
	auto const count{std::max(2, static_cast<int>(std::ceil(curve.plan_length(16) / std::max(0.1, Step))))};
	auto previous{plan_of(curve.point(Forward ? 0.0 : 1.0))};
	for (int j = (Samples.empty() ? 0 : 1); j <= count; ++j)
	{
		auto const t{Forward ? static_cast<double>(j) / count : 1.0 - static_cast<double>(j) / count};
		auto const position{curve.point(t)};
		Chainage += glm::distance(previous, plan_of(position));
		previous = plan_of(position);
		auto sample{sampleAt(curve, Part, Forward, t)};
		sample.chainage = Chainage;
		sample.position = position;
		sample.span = Span;
		Samples.push_back(sample);
	}
}

} // namespace

std::vector<editor_track::route_sample> editor_track::sample_route(route &Route, double const Step)
{
	std::vector<route_sample> samples;
	double chainage{0.0};
	for (std::size_t i = 0; i < Route.spans.size(); ++i)
	{
		auto &span{Route.spans[i]};
		auto const &path{span.track->m_paths[span.path]};
		// a path made of several curves is sampled along them, its own curve only stands in for them in older versions
		std::vector<segment_data const *> parts;
		if (path.pieces.empty())
			parts.push_back(&path);
		else
			for (auto const &piece : path.pieces)
				parts.push_back(&piece);
		if (false == span.forward)
			std::ranges::reverse(parts);
		span.from = chainage;
		for (auto const *part : parts)
			samplePart(*part, span.forward, i, Step, chainage, samples);
		span.to = chainage;
	}
	Route.length = chainage;
	return samples;
}

namespace
{

template <typename Getter>
auto interpolate(std::vector<editor_track::route_sample> const &Samples, double const Chainage, Getter const &Get) -> decltype(Get(Samples.front()))
{
	if (Samples.empty())
		return {};
	auto const next{std::ranges::lower_bound(Samples, Chainage, {}, &editor_track::route_sample::chainage)};
	if (next == Samples.begin())
		return Get(Samples.front());
	if (next == Samples.end())
		return Get(Samples.back());
	auto const &before{*std::prev(next)};
	auto const run{next->chainage - before.chainage};
	return run > 1e-9 ? Get(before) + (Get(*next) - Get(before)) * (Chainage - before.chainage) / run : Get(before);
}

void set_heights(segment_data &Path, double const Startheight, double const Endheight, double const Startgrade, double const Endgrade)
{
	auto &start{Path.points[segment_data::point::start]};
	auto &end{Path.points[segment_data::point::end]};
	auto &control1{Path.points[segment_data::point::control1]};
	auto &control2{Path.points[segment_data::point::control2]};
	if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
	{
		control1 = (end - start) / 3.0;
		control2 = (start - end) / 3.0;
	}
	start.y = Startheight;
	end.y = Endheight;
	control1.y = Startgrade * std::hypot(control1.x, control1.z);
	control2.y = -Endgrade * std::hypot(control2.x, control2.z);
}

// the path lies in the plane through Origin which rises with Grade along Direction (unit, in plan) and is level across it
void plane_heights(segment_data &Path, glm::dvec3 const &Origin, glm::dvec2 const &Direction, double const Grade)
{
	auto &start{Path.points[segment_data::point::start]};
	auto &end{Path.points[segment_data::point::end]};
	auto &control1{Path.points[segment_data::point::control1]};
	auto &control2{Path.points[segment_data::point::control2]};
	if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
	{
		control1 = (end - start) / 3.0;
		control2 = (start - end) / 3.0;
	}
	auto const height = [&](glm::dvec3 const &Point) { return Origin.y + Grade * glm::dot(plan_of(Point - Origin), Direction); };
	auto const first{start + control1};
	auto const second{end + control2};
	start.y = height(start);
	end.y = height(end);
	control1.y = height(first) - start.y;
	control2.y = height(second) - end.y;
}

// a path of a switch on the plane of the cant of the path the route runs along: across from each of its points the height of
// that path less its cant times the distance to the left of it. The plane follows the curve of a switch bent into a curve
void cone_heights(segment_data &Path, segment_data const &Along)
{
	bezier const along{Along};
	auto const nearest = [&](glm::dvec3 const &Point) {
		auto const distance = [&](double const T) { return geometry::plan_distance(along.point(T), Point); };
		double best{0.0};
		for (int i = 0; i <= 64; ++i)
			if (distance(i / 64.0) < distance(best))
				best = i / 64.0;
		double step{1.0 / 64.0};
		for (int i = 0; i < 30; ++i)
		{
			step *= 0.5;
			if (best - step >= 0.0 && distance(best - step) < distance(best))
				best -= step;
			else if (best + step <= 1.0 && distance(best + step) < distance(best))
				best += step;
		}
		return best;
	};
	auto const height = [&](glm::dvec3 const &Point) {
		auto const t{nearest(Point)};
		auto const on{along.point(t)};
		auto direction{plan_of(along.first(t))};
		direction = glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{1.0, 0.0};
		glm::dvec2 const left{-direction.y, direction.x};
		auto const lateral{glm::dot(plan_of(Point) - plan_of(on), left)};
		auto const roll{glm::radians(static_cast<double>(Along.rolls[0] + (Along.rolls[1] - Along.rolls[0]) * t))};
		return on.y - lateral * std::tan(roll);
	};
	auto &start{Path.points[segment_data::point::start]};
	auto &end{Path.points[segment_data::point::end]};
	auto &control1{Path.points[segment_data::point::control1]};
	auto &control2{Path.points[segment_data::point::control2]};
	if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
	{
		control1 = (end - start) / 3.0;
		control2 = (start - end) / 3.0;
	}
	start.y = height(start);
	end.y = height(end);
	control1.y = 0.0;
	control2.y = 0.0;
	// the inner points of the curve on the plane at a third and two thirds of it
	auto const h1{height(bezier{Path}.point(1.0 / 3.0))};
	auto const h2{height(bezier{Path}.point(2.0 / 3.0))};
	auto const y1{3.0 * h1 - 1.5 * h2 - 5.0 / 6.0 * start.y + end.y / 3.0};
	auto const y2{3.0 * h2 - 1.5 * h1 + start.y / 3.0 - 5.0 / 6.0 * end.y};
	control1.y = y1 - start.y;
	control2.y = y2 - end.y;
}

glm::dvec2 start_direction(segment_data const &Path)
{
	auto const &start{Path.points[segment_data::point::start]};
	auto const &control{Path.points[segment_data::point::control1]};
	glm::dvec2 direction{control.x, control.z};
	if (glm::length(direction) < 1e-6)
		direction = {Path.points[segment_data::point::end].x - start.x, Path.points[segment_data::point::end].z - start.z};
	return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{1.0, 0.0};
}

} // namespace

double editor_track::sampled_elevation(std::vector<route_sample> const &Samples, double const Chainage)
{
	return interpolate(Samples, Chainage, [](route_sample const &Sample) { return Sample.position.y; });
}

double editor_track::sampled_grade(std::vector<route_sample> const &Samples, double const Chainage)
{
	return interpolate(Samples, Chainage, [](route_sample const &Sample) { return Sample.grade; });
}

glm::dvec3 editor_track::sampled_position(std::vector<route_sample> const &Samples, double const Chainage)
{
	return interpolate(Samples, Chainage, [](route_sample const &Sample) { return Sample.position; });
}

bool editor_track::adjoining_grade(route const &Route, bool const Atend, double &Grade, TTrack **Adjoining, int *Path, bool *Entered)
{
	if (Route.spans.empty())
		return false;
	auto const &span{Atend ? Route.spans.back() : Route.spans.front()};
	auto const outward{Atend ? span.forward : false == span.forward};
	auto const next{route_next({span.track, span.path, outward})};
	if (next.empty())
		return false;
	auto const &[track, path, forward]{next.front()};
	if (Adjoining != nullptr)
		*Adjoining = track;
	if (Path != nullptr)
		*Path = path;
	if (Entered != nullptr)
		*Entered = forward;
	auto const tangent{path_tangent(track->m_paths[path], false == forward)};
	auto const plan{std::hypot(tangent.x, tangent.z)};
	if (plan < 1e-9)
		return false;
	auto const along{(forward ? 1.0 : -1.0) * tangent.y / plan};
	Grade = Atend ? along : -along;
	return true;
}

std::vector<editor_track::continuation> editor_track::continuations(route_span const &Span)
{
	std::vector<continuation> result;
	for (auto const &[track, path, forward] : route_next({Span.track, Span.path, Span.forward}))
	{
		auto const tangent{path_tangent(track->m_paths[path], false == forward)};
		auto const plan{std::hypot(tangent.x, tangent.z)};
		if (plan < 1e-9)
			continue;
		result.push_back({{track, path, forward}, (forward ? 1.0 : -1.0) * tangent.y / plan});
	}
	return result;
}

namespace
{

double constexpr kCutMargin{0.25}; // m, of a cut from the ends of its path and from the next one

// the parameter of the split at a distance along the path in the plan, as split_path takes it: a straight is the cubic with
// the controls at its ends there, not with the parameter spread evenly
double splitParameter(TTrack const &Track, double const Distance)
{
	bezier const curve{Track.m_paths.front()};
	return editor_track::nearest_parameter(Track, curve.point(curve.parameter(Distance)));
}

// the chainages the path of the span is to be split at
std::vector<double> cutsOf(editor_track::route_span const &Span, std::vector<double> const &Breaks)
{
	// a piece shorter than the margin, between two breaks, goes with the one before it
	std::vector<double> cuts;
	for (auto const chainage : Breaks)
		if (chainage > Span.from + kCutMargin && chainage < Span.to - kCutMargin && (cuts.empty() || chainage > cuts.back() + kCutMargin))
			cuts.push_back(chainage);
	// and no piece longer than a track may be
	auto bounds{cuts};
	bounds.insert(bounds.begin(), Span.from);
	bounds.push_back(Span.to);
	for (std::size_t i = 0; i + 1 < bounds.size(); ++i)
	{
		auto const length{bounds[i + 1] - bounds[i]};
		auto const count{static_cast<int>(std::ceil(length / geometry::longest_path))};
		for (int k = 1; k < count; ++k)
			cuts.push_back(bounds[i] + length * k / count);
	}
	std::ranges::sort(cuts);
	return cuts;
}

// the names of the pieces of a path after it: name_1, name_2...
struct PieceNames
{
	std::string original;
	int number{0};

	std::string next()
	{
		return original.empty() || original == "none" ? std::string{} : std::format("{}_{}", original, ++number);
	}
};

// the end of a path of the route or of its switches met by a track off the route
struct ProfileJoint
{
	TTrack *track;
	int path;
	bool atend;
	TTrack *neighbour;
};

// the end of the paths of a track nearest to a point in the plan
struct NearestEnd
{
	double distance{std::numeric_limits<double>::max()};
	double gap{0.0}; // its height above the point
	glm::dvec3 *point{nullptr};
};

NearestEnd nearestEnd(TTrack &Track, glm::dvec3 const &Point)
{
	NearestEnd nearest;
	for (auto &path : Track.m_paths)
		for (auto const index : {segment_data::point::start, segment_data::point::end})
		{
			auto &point{path.points[index]};
			auto const distance{std::hypot(point.x - Point.x, point.z - Point.z)};
			if (distance < nearest.distance)
			{
				nearest.distance = distance;
				nearest.gap = point.y - Point.y;
				nearest.point = &point;
			}
		}
	return nearest;
}

// lays the paths of a route on the elevations and the grades of its profile
class ProfileLayer
{
  public:
	ProfileLayer(editor_track::route &Route, std::function<double(double)> const &Elevation, std::function<double(double)> const &Grade, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created)
	    : route{Route}, elevation{Elevation}, grade{Grade}, states{States}, created{Created}
	{
	}

	std::vector<editor_track::height_gap> lay(std::vector<double> const &Breaks)
	{
		editor_track::sample_route(route, 1.0);
		split(Breaks);
		editor_track::sample_route(route, 1.0);
		findEndJoints();
		for (auto const &span : route.spans)
			setSpan(span);
		editor_track::commit(changed);
		editor_track::sample_route(route, 1.0);
		return closeGaps();
	}

  private:
	// the state of the track before its first change
	void remember(TTrack *Track)
	{
		if (std::ranges::none_of(states, [Track](auto const &Entry) { return Entry.first == Track; }) && std::ranges::find(created, Track) == created.end())
			states.emplace_back(Track, editor_track::capture(*Track));
	}

	// the regular paths of the route split at the breaks
	void split(std::vector<double> const &Breaks)
	{
		std::vector<editor_track::route_span> spans;
		for (auto const &span : route.spans)
		{
			auto const cuts{span.track->eType == tt_Normal ? cutsOf(span, Breaks) : std::vector<double>{}};
			if (cuts.empty())
			{
				spans.push_back(span);
				continue;
			}
			remember(span.track);
			if (span.forward)
				splitForward(span, cuts, spans);
			else
				splitBackward(span, cuts, spans);
		}
		route.spans = spans;
	}

	void splitForward(editor_track::route_span const &Span, std::vector<double> const &Cuts, std::vector<editor_track::route_span> &Spans)
	{
		PieceNames names{Span.track->name()};
		auto *piece{Span.track};
		auto origin{Span.from};
		Spans.emplace_back(piece, 0, true);
		for (auto const cut : Cuts)
		{
			auto const t{splitParameter(*piece, cut - origin)};
			auto *beyond{editor_track::split_path(*piece, t, names.next())};
			if (beyond == nullptr)
				continue;
			created.push_back(beyond);
			Spans.emplace_back(beyond, 0, true);
			piece = beyond;
			origin = cut;
		}
	}

	void splitBackward(editor_track::route_span const &Span, std::vector<double> const &Cuts, std::vector<editor_track::route_span> &Spans)
	{
		PieceNames names{Span.track->name()};
		std::vector<TTrack *> order;
		for (auto const cut : Cuts)
		{
			auto const t{splitParameter(*Span.track, Span.to - cut)};
			auto *beyond{editor_track::split_path(*Span.track, t, names.next())};
			if (beyond == nullptr)
				continue;
			created.push_back(beyond);
			order.push_back(beyond);
		}
		for (auto *piece : order)
			Spans.emplace_back(piece, 0, false);
		Spans.emplace_back(Span.track, 0, false);
	}

	bool onRoute(TTrack const *Track) const
	{
		return std::ranges::any_of(route.spans, [Track](editor_track::route_span const &Span) { return Span.track == Track; });
	}

	void findEndJoints()
	{
		if (route.spans.empty())
			return;
		for (auto const &[span, atend] : {std::pair{route.spans.front(), false == route.spans.front().forward}, std::pair{route.spans.back(), route.spans.back().forward}})
			if (auto *neighbour{neighbour_at(*span.track, span.path, atend)}; neighbour != nullptr && false == onRoute(neighbour))
				joints.emplace_back(span.track, span.path, atend, neighbour);
	}

	// the grade at the chainage on its side towards the other one: at a break of the grade without a curve each path takes the
	// grade on its own side of it
	double inward(double const Chainage, double const Other) const
	{
		return grade(Chainage + std::min(1e-3, std::abs(Other - Chainage) * 0.5) * (Other > Chainage ? 1.0 : -1.0));
	}

	void setSpan(editor_track::route_span const &Span)
	{
		remember(Span.track);
		auto const startchainage{Span.forward ? Span.from : Span.to};
		auto const endchainage{Span.forward ? Span.to : Span.from};
		auto const sign{Span.forward ? 1.0 : -1.0};
		auto &path{Span.track->m_paths[Span.path]};
		set_heights(path, elevation(startchainage), elevation(endchainage), inward(startchainage, endchainage) * sign, inward(endchainage, startchainage) * sign);
		setPieces(Span, path, sign);
		add_unique(changed, Span.track);
		if (Span.track->eType != tt_Normal)
			tiltSwitch(Span, path, grade((Span.from + Span.to) * 0.5) * sign);
	}

	// the pieces of a path made of several curves follow the grade line along them, else the path would part from them and lose them
	void setPieces(editor_track::route_span const &Span, segment_data &Path, double const Sign) const
	{
		std::vector<double> lengths;
		double total{0.0};
		for (auto const &piece : Path.pieces)
		{
			lengths.push_back(bezier(piece).plan_length());
			total += lengths.back();
		}
		if (false == (total > 1e-6))
			return;
		auto const at = [&Span, total](double const Distance) { return Span.forward ? Span.from + Distance * (Span.to - Span.from) / total : Span.to - Distance * (Span.to - Span.from) / total; };
		double along{0.0};
		for (std::size_t k = 0; k < Path.pieces.size(); ++k)
		{
			auto const first{at(along)};
			auto const last{at(along + lengths[k])};
			set_heights(Path.pieces[k], elevation(first), elevation(last), inward(first, last) * Sign, inward(last, first) * Sign);
			along += lengths[k];
		}
	}

	// the other paths of the switch on the plane of the one the route runs along, and the tracks met at its ends
	void tiltSwitch(editor_track::route_span const &Span, segment_data const &Path, double const Slope)
	{
		for (int i = 0; i < static_cast<int>(Span.track->m_paths.size()); ++i)
		{
			for (auto const atend : {false, true})
				addJoint(Span.track, i, atend);
			if (i != Span.path)
				tiltPath(Span.track->m_paths[i], Path, Slope);
		}
	}

	void addJoint(TTrack *Track, int const Path, bool const Atend)
	{
		auto *neighbour{neighbour_at(*Track, Path, Atend)};
		if (neighbour != nullptr && false == onRoute(neighbour) && std::ranges::none_of(joints, [Track, neighbour](ProfileJoint const &Joint) { return Joint.track == Track && Joint.neighbour == neighbour; }))
			joints.emplace_back(Track, Path, Atend, neighbour);
	}

	// in a cant the other path lies on its plane, else on the plane of the grade
	static void tiltPath(segment_data &Other, segment_data const &Path, double const Slope)
	{
		if (std::abs(Path.rolls[0]) > 1e-3f || std::abs(Path.rolls[1]) > 1e-3f)
		{
			cone_heights(Other, Path);
			for (auto &piece : Other.pieces)
				cone_heights(piece, Path);
			return;
		}
		plane_heights(Other, Path.points[segment_data::point::start], start_direction(Path), Slope);
		for (auto &piece : Other.pieces)
			plane_heights(piece, Path.points[segment_data::point::start], start_direction(Path), Slope);
	}

	// a regular path off the route takes the height of the route at the joint, keeping its other end; what is left of the gaps told
	std::vector<editor_track::height_gap> closeGaps()
	{
		std::vector<editor_track::height_gap> gaps;
		std::vector<TTrack *> raised;
		for (auto const &joint : joints)
		{
			auto const &end{joint.track->m_paths[joint.path].points[joint.atend ? segment_data::point::end : segment_data::point::start]};
			auto const nearest{nearestEnd(*joint.neighbour, end)};
			if (nearest.point == nullptr || nearest.distance > kSamePoint || std::abs(nearest.gap) <= 0.001)
				continue;
			std::string reason;
			bool const closed{joint.neighbour->eType == tt_Normal && editor_track::can_edit_geometry(*joint.neighbour, reason)};
			if (closed)
			{
				remember(joint.neighbour);
				nearest.point->y = end.y;
				add_unique(raised, joint.neighbour);
			}
			gaps.emplace_back(joint.track, joint.neighbour, nearest.gap, closed);
		}
		editor_track::commit(raised);
		return gaps;
	}

	editor_track::route &route;
	std::function<double(double)> const &elevation;
	std::function<double(double)> const &grade;
	std::vector<std::pair<TTrack *, editor_track::state>> &states;
	std::vector<TTrack *> &created;
	std::vector<ProfileJoint> joints;
	std::vector<TTrack *> changed;
};

} // namespace

std::vector<editor_track::height_gap> editor_track::apply_profile(route &Route, std::function<double(double)> const &Elevation, std::function<double(double)> const &Grade, std::vector<double> const &Breaks, std::vector<std::pair<TTrack *, state>> &States, std::vector<TTrack *> &Created)
{
	return ProfileLayer{Route, Elevation, Grade, States, Created}.lay(Breaks);
}

void editor_track::keep_heights(chain const &Chain, std::vector<segment_data> &Pieces)
{
	auto existing{route_of(Chain)};
	auto const samples{sample_route(existing, 1.0)};
	if (samples.empty() || existing.length <= 1e-6)
		return;
	std::vector<double> lengths;
	double total{0.0};
	for (auto const &piece : Pieces)
	{
		lengths.push_back(bezier(piece).plan_length());
		total += lengths.back();
	}
	if (total <= 1e-6)
		return;
	auto const scale{existing.length / total};
	double chainage{0.0};
	for (std::size_t i = 0; i < Pieces.size(); ++i)
	{
		auto const from{chainage * scale};
		auto const to{(chainage + lengths[i]) * scale};
		set_heights(Pieces[i], sampled_elevation(samples, from), sampled_elevation(samples, to), sampled_grade(samples, from) * scale, sampled_grade(samples, to) * scale);
		chainage += lengths[i];
	}
}

std::optional<editor_track::switch_template> editor_track::template_of_switch(TTrack *Track)
{
	if (Track == nullptr || Track->m_editorremoved || Track->eType != tt_Switch || Track->m_paths.size() < 2 || (Track->iCategoryFlag & 0x80) != 0)
		return std::nullopt;
	auto const &main{Track->m_paths[0]};
	auto const origin{main.points[segment_data::point::start]};
	auto const chord{plan_of(main.points[segment_data::point::end] - origin)};
	if (glm::length(chord) < 1.0)
		return std::nullopt;
	auto const axis{glm::normalize(chord)};
	glm::dvec2 const normal{-axis.y, axis.x};
	auto const tolocal = [&](glm::dvec3 const &Vector) {
		auto const planar{plan_of(Vector)};
		return glm::dvec3{glm::dot(planar, normal), Vector.y, glm::dot(planar, axis)};
	};
	switch_template entry;
	entry.source = Track;
	for (int i = 0; i < 2; ++i)
	{
		auto const &path{Track->m_paths[i]};
		auto &local{entry.local[i]};
		local = path;
		local.transform([&tolocal, &origin](glm::dvec3 const &Point) { return tolocal(Point - origin); }, tolocal);
	}
	if (glm::length(plan_of(entry.local[1].points[segment_data::point::start])) > kSamePoint)
		return std::nullopt;
	if (entry.local[1].points[segment_data::point::end].x < 0.0)
	{
		for (auto &path : entry.local)
		{
			auto const mirror = [](glm::dvec3 const &Point) { return glm::dvec3{-Point.x, Point.y, Point.z}; };
			path.transform(mirror, mirror);
			path.rolls = {-path.rolls[0], -path.rolls[1]};
			for (auto &piece : path.pieces)
				piece.rolls = {-piece.rolls[0], -piece.rolls[1]};
		}
	}
	entry.length = entry.local[0].points[segment_data::point::end].z;
	auto const tangent{path_tangent(entry.local[1], true)};
	auto const angle{std::atan2(std::abs(tangent.x), tangent.z)};
	entry.ratio = angle > 1e-6 ? 1.0 / std::tan(angle) : 0.0;
	entry.radius = path_radius(entry.local[1], 0.25);
	entry.count = 1;
	entry.label = format("L %.2f m  1:%.1f  R %.0f m  %s", entry.length, entry.ratio, entry.radius, material_name(Track->m_material1).c_str());
	return entry;
}

std::vector<editor_track::switch_template> editor_track::find_switch_templates()
{
	std::vector<switch_template> result;
	std::map<std::string, std::size_t, std::less<>> lookup;
	for (auto *track : simulation::Paths.sequence())
	{
		auto entry{template_of_switch(track)};
		if (false == entry.has_value())
			continue;
		auto const key{format("%.2f|%.2f|%.2f|%s|%s", entry->length, entry->local[1].points[segment_data::point::end].x, entry->local[1].points[segment_data::point::end].z, material_name(track->m_material1).c_str(), material_name(track->m_material2).c_str())};
		if (auto const found{lookup.find(key)}; found != lookup.end())
		{
			++result[found->second].count;
			continue;
		}
		lookup.try_emplace(key, result.size());
		result.push_back(std::move(*entry));
	}
	std::ranges::sort(result, [](switch_template const &A, switch_template const &B) { return A.count > B.count; });
	return result;
}

std::vector<segment_data> editor_track::place_switch(switch_template const &Template, glm::dvec3 const &Origin, glm::dvec2 const &Direction, int const Side, double const Grade)
{
	std::vector<segment_data> result;
	glm::dvec2 const normal{-Direction.y, Direction.x};
	auto const side{static_cast<double>(Side)};
	auto const vector = [&](glm::dvec3 const &Local) {
		auto const planar{Direction * Local.z + normal * (Local.x * side)};
		return glm::dvec3{planar.x, Local.y + Grade * Local.z, planar.y};
	};
	auto const put = [&](segment_data const &Local) {
		segment_data path{Local};
		path.transform([&Origin, &vector](glm::dvec3 const &Point) { return Origin + vector(Point); }, vector);
		if (Side < 0)
		{
			path.rolls = {-Local.rolls[0], -Local.rolls[1]};
			for (auto &piece : path.pieces)
				piece.rolls = {-piece.rolls[0], -piece.rolls[1]};
		}
		result.push_back(path);
	};
	for (auto const &local : Template.local)
		put(local);
	if (Template.twofold())
	{
		for (auto const &local : Template.second)
			put(local);
		put(Template.link);
	}
	return result;
}

std::optional<editor_track::switch_template> editor_track::template_of(switch_design::design const &Design, std::string &Error)
{
	auto const shape{switch_design::build(Design, Error)};
	if (shape.paths.size() < 2)
		return std::nullopt;
	switch_template entry;
	entry.type = Design.type;
	entry.rail = Design.rail.empty() ? std::string{"-"} : Design.rail;
	entry.length = shape.length;
	entry.ratio = shape.ratio;
	entry.radius = shape.radius;
	entry.a = shape.a;
	entry.b = shape.b;
	entry.own = Design.own;
	entry.movable = Design.movable;
	entry.heel = Design.heel;
	entry.bladethrow = Design.bladethrow;
	if (false == Design.parts.empty() && Design.parts.back().radius1 <= 0.0 && Design.parts.back().radius2 <= 0.0)
		entry.frog_straight = Design.parts.back().length;
	entry.local = {shape.paths[0], shape.paths[1]};
	entry.local[1].radius = static_cast<float>(shape.radius);
	if (shape.paths.size() >= 5)
	{
		entry.second = {shape.paths[2], shape.paths[3]};
		entry.link = shape.paths[4];
		entry.stagger = shape.stagger;
	}
	auto const decimals = [](double const Value) { return format("%.3f", Value); };
	entry.label = Design.name + "  a " + decimals(entry.a) + " b " + decimals(entry.b) + (Design.note.empty() ? std::string{} : " " + Design.note);
	return entry;
}

glm::dvec2 editor_track::slip_curve::point(double const Along) const
{
	auto const arc = [](glm::dvec2 const &From, double const Heading, double const Radius, double const Length) {
		if (Radius <= 0.0)
			return From + glm::dvec2{std::cos(Heading), std::sin(Heading)} * Length;
		auto const to{Heading + Length / Radius};
		return From + Radius * glm::dvec2{std::sin(to) - std::sin(Heading), std::cos(Heading) - std::cos(to)};
	};
	auto const along{Along - lead};
	auto result{arc({0.0, 0.0}, 0.0, 0.0, std::min(Along, lead))};
	if (along > 0.0)
		result = arc(result, entry, radius, std::min(along, ends));
	if (along > ends)
		result = arc(result, heading(lead + ends), middle, std::min(along - ends, between));
	if (along > ends + between)
		result = arc(result, heading(lead + ends + between), radius, std::min(along - ends - between, ends));
	if (along > 2.0 * ends + between)
		result = arc(result, angle, 0.0, along - 2.0 * ends - between);
	return result;
}

double editor_track::slip_curve::heading(double const Along) const
{
	if (Along < lead)
		return 0.0;
	if (Along > length() - lead)
		return angle;
	auto const along{Along - lead};
	auto const inside{std::clamp(along - ends, 0.0, between)};
	return entry + (std::min(along, ends) + std::max(0.0, along - ends - between)) / radius + (middle > 0.0 ? inside / middle : 0.0);
}

double editor_track::slip_curve::tangent() const
{
	auto const end{point(length())};
	return end.x - end.y / std::tan(angle);
}

double editor_track::slip_curve::offset() const
{
	return glm::distance(point(length() * 0.5), glm::dvec2{tangent(), 0.0});
}

editor_track::slip_curve editor_track::slip_of(double const Radius, double const Middle, double const Angle, double const Pass, double const Lead, double const Entry)
{
	if (Entry > 0.0 && Angle * 0.5 <= Entry + 1e-6)
		return slip_of(Radius, Middle, Angle, Pass);
	auto const make = [&](double const Turn) {
		return slip_curve{Radius, Radius * Turn, Middle, Middle * (Angle - 2.0 * (Turn + Entry)), Angle, 0.0, Lead, Entry};
	};
	if (Middle < 0.0 && Angle >= 1e-6)
	{
		// a straight in the middle, as long as the arcs of Radius turning by a half of Angle pass the crossing as near
		auto low{0.0};
		auto high{4.0 * Pass / std::tan(Angle * 0.5)};
		for (int i = 0; i < 60; ++i)
		{
			auto const between{(low + high) * 0.5};
			(slip_curve{Radius, Radius * (Angle * 0.5 - Entry), 0.0, between, Angle, 0.0, Lead, Entry}.offset() > Pass ? high : low) = between;
		}
		return {Radius, Radius * (Angle * 0.5 - Entry), 0.0, (low + high) * 0.5, Angle, 0.0, Lead, Entry};
	}
	if (Middle <= 0.0 || Angle < 1e-6)
		return make(Angle * 0.5 - Entry);
	// the curve passes the crossing nearer as its end arcs turn further, the middle one being flatter
	auto low{0.0};
	auto high{Angle * 0.5 - Entry};
	for (int i = 0; i < 60; ++i)
	{
		auto const turn{(low + high) * 0.5};
		((make(turn).offset() > Pass) == (Middle > Radius) ? low : high) = turn;
	}
	return make((low + high) * 0.5);
}

std::string editor_track::rail_of(TTrack const *Track)
{
	if (Track == nullptr || (Track->iCategoryFlag & 15) != 1)
		return {};
	auto const &profile{Track->m_profile1.first};
	if (profile == "s60" || profile == "uic60")
		return "60E1";
	if (profile == "s49")
		return "49E1";
	if (profile == "s42")
		return "S42";
	return {};
}

std::vector<editor_track::switch_template> editor_track::standard_switch_templates()
{
	std::vector<switch_template> result;
	auto designs{switch_design::catalogue()};
	auto const own{switch_design::own()};
	designs.insert(designs.end(), own.begin(), own.end());
	for (std::size_t i = 0; i < designs.size(); ++i)
	{
		std::string error;
		auto entry{template_of(designs[i], error)};
		if (false == entry.has_value())
		{
			WriteLog("Editor: switch template \"" + designs[i].name + "\" left out: " + error, logtype::generic);
			continue;
		}
		entry->design = static_cast<int>(i);
		result.push_back(std::move(*entry));
	}
	// the slips and crossings of Id-4: the angle comes from the straights clicked, the half length from the crossing to the joint
	// to a and the label; the slips with the blades outside of the diamond have a straight in the middle of their curves, along which
	// the near rails touch. The asymmetric slips of Id-4 (1:9/1:7,5, 1:9/1:6,6) are left out, both of their curves being the same here
	struct slipping
	{
		char const *type;
		char const *name;
		double radius;
		double middle;
		double half;
	};
	auto const slips{std::to_array<slipping>({
		{"Rkp", "60E1-190-1:9", 190.0, 0.0, 16.615},
		{"Rkp", "49E1-190-1:9", 190.0, 0.0, 16.615},
		{"Rkp", "49E1-190-1:6,6", 190.0, -1.0, 17.396},
		{"Rkp", "49E1-300-1:9", 300.0, -1.0, 22.639},
		{"Rkp", "49E1-500-1:9", 500.0, -1.0, 27.693},
		{"Rkp", "S42-230-1:9,51", 230.0, 0.0, 18.642},
		{"Rkp", "S42-265-1:10", 265.0, 0.0, 19.192},
		{"Rkpd", "60E1-190-1:9", 190.0, 0.0, 16.615},
		{"Rkpd", "49E1-190-1:9", 190.0, 0.0, 16.615},
		{"Rkpd", "49E1-190-1:6,6", 190.0, -1.0, 17.396},
		{"Rkpd", "49E1-300-1:9", 300.0, -1.0, 22.639},
		{"Rkpd", "49E1-500-1:9", 500.0, -1.0, 27.693},
		{"Rkpd", "49E1-190-1:9 gauge 1524", 190.0, 0.0, 17.420},
		{"Rkpd", "S42-205-1:9", 205.0, 0.0, 17.591},
		{"Rkpd", "S42-205-1:9 II", 205.0, 0.0, 18.394},
		{"Rkpd", "S42-230-1:9,51", 230.0, 0.0, 18.642},
		{"Rkpd", "S42-230-1:9,51 Ia", 230.0, 0.0, 18.342},
		{"Rkpd", "S42-265-1:10", 265.0, 0.0, 19.192},
	})};
	auto const ratio_of = [](std::string_view const Name) {
		auto const at{Name.find("1:")};
		std::string number{Name.substr(at + 2)};
		std::ranges::replace(number, ',', '.');
		return std::stod(number);
	};
	for (auto const &entry : slips)
	{
		switch_template slip;
		slip.double_slip = true;
		slip.type = entry.type;
		slip.radius = entry.radius;
		slip.middle = entry.middle;
		slip.a = entry.half;
		slip.ratio = ratio_of(entry.name);
		slip.rail = std::string{entry.name}.substr(0, std::string{entry.name}.find('-'));
		slip.label = std::string{entry.type} + ' ' + entry.name + format("  a %.3f", entry.half) + (slip.type == "Rkp" ? " single slip" : " double slip") +
		             (entry.middle < 0.0 ? ", the blades outside of the diamond" : "") +
		             (slip.type == "Rkp" ? " (click at a crossing of two straights, on the side of the joined tracks, or drag it out on a straight)" : " (click at a crossing of two straights, or drag it out on a straight)");
		result.push_back(slip);
	}
	struct crossing
	{
		char const *name;
		double half;
	};
	auto const crossings{std::to_array<crossing>({
		{"60E1-1:9", 16.615},
		{"60E1-1:4,444", 10.907},
		{"49E1-1:2,9008", 6.904},
		{"49E1-1:3,224", 7.920},
		{"49E1-1:3,683", 9.881},
		{"49E1-1:4,44", 10.907},
		{"49E1-1:6,6", 17.396},
		{"49E1-1:7,5", 18.512},
		{"49E1-1:9", 16.615},
		{"49E1-1:9 long", 17.016},
		{"49E1-1:18,5", 32.409},
		{"S42-1:2", 5.743},
		{"S42-1:2,9008", 8.250},
		{"S42-1:3,429", 9.681},
		{"S42-1:3,43", 8.421},
		{"S42-1:4,44", 11.788},
		{"S42-1:4,444 gauge 1524", 12.189},
		{"S42-1:7", 12.932},
		{"S42-1:9", 17.591},
		{"S42-1:10", 19.192},
	})};
	for (auto const &entry : crossings)
	{
		switch_template plain;
		plain.double_slip = true;
		plain.type = "Skrz";
		plain.a = entry.half;
		plain.ratio = ratio_of(entry.name);
		plain.rail = std::string{entry.name}.substr(0, std::string{entry.name}.find('-'));
		plain.label = std::string{"Skrz "} + entry.name + format("  a %.3f", entry.half) + " crossing (click at a crossing of two straights, or drag it out on a straight)";
		result.push_back(plain);
	}
	return result;
}

namespace
{

// definition of a path in the scenery text, up to its points: type, length, parameters, environment and textures
void write_header(std::ostream &Text, char const *Type, double const Length, double const Sound, TTrack const &Style, material_handle const Second)
{
	std::array<char const *, 6> const environments{"flat", "mountains", "canyon", "tunnel", "bridge", "bank"};
	auto const environment{Style.eEnvironment >= e_flat && Style.eEnvironment <= e_bank ? environments[Style.eEnvironment] : "flat"};
	Text << Type << ' ' << Length << ' ' << Style.fTrackWidth << ' ' << Style.fFriction << ' ' << Sound << ' ' << Style.iQualityFlag << ' ' << (Style.iDamageFlag & 127) << ' ' << environment << ' ';
	if (Style.m_visible)
		Text << "vis " << editor_track::material_name(Style.m_material1) << ' ' << Style.fTexLength << ' ' << editor_track::material_name(Second) << ' ' << editor_track::texture_height(Style) << ' ' << Style.fTexWidth << ' ' << Style.fTexSlope << ' ';
	else
		Text << "unvis ";
}

void write_points(std::ostream &Text, segment_data const &Path)
{
	auto const &start{Path.points[segment_data::point::start]};
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	auto const &end{Path.points[segment_data::point::end]};
	Text << start.x << ' ' << start.y << ' ' << start.z << ' ' << Path.rolls[0] << ' ' << control1.x << ' ' << control1.y << ' ' << control1.z << ' ' << control2.x << ' ' << control2.y << ' ' << control2.z << ' ' << end.x << ' ' << end.y << ' ' << end.z << ' ' << Path.rolls[1] << ' ' << Path.radius << ' ';
}

void write_ending(std::ostream &Text, TTrack const &Style, bool const Switch)
{
	if ((Style.iCategoryFlag & 15) == 1 && false == Style.m_profile1.first.empty())
		Text << "railprofile " << Style.m_profile1.first << ' ';
	Text << track_uneven::write_attribute(Style.m_uneven, Switch);
	// the welded rail goes on in the piece; a buckle stays where it was
	if (false == Switch && (Style.iCategoryFlag & 15) == 1)
		Text << track_buckle::write_cwr(Style.m_cwr);
	// a piece of the track made from another one stays in its track circuit and under the same overhead line
	for (auto const *isolated : Style.Isolated)
		Text << "isolated " << isolated->asName << ' ';
	if (Style.fOverhead != -1.0)
		Text << "overhead " << Style.fOverhead << ' ';
	if (Style.m_sleeper_enabled && false == Style.m_sleeper_model_name.empty())
		Text << "sleepermodel " << Style.m_sleeper_frequency << ' ' << Style.m_sleeper_model_name << ' ' << (Style.m_sleeper_skin_name.empty() ? std::string{"none"} : Style.m_sleeper_skin_name) << ' ' << Style.m_sleeper_offset.x << ' ' << Style.m_sleeper_offset.y << ' ' << Style.m_sleeper_offset.z << ' ' << Style.m_sleeper_ballast_z << ' ';
	if (false == Style.m_timber_model_name.empty())
		Text << "timbermodel " << Style.m_timber_model_name << ' ' << (Style.m_timber_skin_name.empty() ? std::string{"none"} : Style.m_timber_skin_name) << ' ';
	for (auto const kind : {track_blend::kind::rails, track_blend::kind::ballast})
	{
		auto const &lengths{Style.m_blend[static_cast<int>(kind)]};
		for (std::size_t end = 0; end < lengths.size(); ++end)
			if (lengths[end] != track_blend::default_length)
				Text << (kind == track_blend::kind::rails ? "blendrails " : "blendballast ") << end + 1 << ' ' << lengths[end] << ' ';
	}
	Text << "endtrack\n";
}

material_handle ballast_of(TTrack const &Style)
{
	if (Style.eType != tt_Switch)
		return Style.m_material2;
	return Style.SwitchExtension ? Style.SwitchExtension->m_material3 : null_handle;
}

} // namespace

TTrack *editor_track::create_turntable(segment_data const &Path, TTrack const *Style, std::string const &Name)
{
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const length{glm::distance(Path.points[segment_data::point::start], Path.points[segment_data::point::end])};
	if (Style != nullptr && (Style->iCategoryFlag & 15) == 1 && Style->m_visible)
		write_header(text, "turn", length, Style->fSoundDistance, *Style, null_handle);
	else
		text << "turn " << length << " 1.435 0.15 25 20 0 flat vis rail_screw_used1 4 none 0.2 0.5 1.3 ";
	write_points(text, Path);
	text << "endtrack\n";
	auto *track{load_text(text.str(), Style, Name)};
	track->m_paths = {Path};
	return track;
}

TTrack *editor_track::create_switch(switch_template const &Template, std::vector<segment_data> const &Paths, TTrack const &Style, std::string const &Name)
{
	if (Paths.size() < 2)
		return nullptr;
	TTrack *track{nullptr};
	if (Template.source != nullptr)
	{
		track = clone(*Template.source, Name);
	}
	else
	{
		std::ostringstream text;
		text.precision(std::numeric_limits<double>::digits10);
		// a switch styled after a switch keeps the rails of its path 2
		write_header(text, "switch", Template.length, 10.0, Style, Style.eType == tt_Switch ? Style.m_material2 : Style.m_material1);
		write_points(text, Paths[0]);
		write_points(text, Paths[1]);
		if (auto const trackbed{ballast_of(Style)}; trackbed != null_handle)
			text << "trackbed " << material_name(trackbed) << ' ';
		write_ending(text, Style, true);
		track = load_path(text.str(), Style, Name);
	}
	track->SwitchExtension->m_frogs = true;
	track->SwitchExtension->m_movablenose = Template.movable;
	track->SwitchExtension->m_bladeheel = Template.heel;
	track->SwitchExtension->m_bladethrow = Template.bladethrow;
	track->m_paths.assign(Paths.begin(), Paths.begin() + 2);
	return track;
}

TTrack *editor_track::create_switch(switch_template const &Template, std::vector<segment_data> const &Paths, path_style const &Style, std::string const &Name)
{
	if (Paths.size() < 2)
		return nullptr;
	if (Template.source != nullptr)
		return create_switch(Template, Paths, *Template.source, Name);
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	// the rails of the style on both paths, its ballast under the switch
	text << "switch " << Template.length << " 1.435 0.15 10 20 0 flat vis " << Style.rail << " 6 " << Style.rail << " 0.2 0.5 1.1 ";
	write_points(text, Paths[0]);
	write_points(text, Paths[1]);
	text << "trackbed " << Style.ballast << ' ';
	if (Style.velocity > 0.0)
		text << "velocity " << Style.velocity << ' ';
	if (false == Style.rail_profile.empty())
		text << "railprofile " << Style.rail_profile << ' ';
	text << "endtrack\n";
	auto *track{load_text(text.str(), nullptr, Name)};
	track->SwitchExtension->m_frogs = true;
	track->SwitchExtension->m_movablenose = Template.movable;
	track->SwitchExtension->m_bladeheel = Template.heel;
	track->SwitchExtension->m_bladethrow = Template.bladethrow;
	track->m_paths.assign(Paths.begin(), Paths.begin() + 2);
	return track;
}

bool editor_track::touches(TTrack const &Track, glm::dvec3 const &Point)
{
	for (auto const &path : Track.m_paths)
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			if (glm::distance(path.points[index], Point) <= kSamePoint)
				return true;
	return false;
}

TTrack *editor_track::outside_neighbour(straight const &Line, bool const Atend)
{
	auto const &point{Atend ? Line.end : Line.start};
	for (std::size_t i = 0; i < Line.tracks.size(); ++i)
	{
		auto const &path{Line.tracks[i]->m_paths[Line.paths[i]]};
		for (auto const end : {false, true})
		{
			if (glm::distance(path.points[end ? segment_data::point::end : segment_data::point::start], point) > kSamePoint)
				continue;
			auto *neighbour{neighbour_at(*Line.tracks[i], Line.paths[i], end)};
			if (neighbour != nullptr && std::ranges::find(Line.tracks, neighbour) == Line.tracks.end())
				return neighbour;
		}
	}
	return nullptr;
}

namespace
{

// the track met at an end of one of the members, and those met beyond a switch
void addBeyond(TTrack *Neighbour, std::vector<TTrack *> const &Members, std::vector<TTrack *> &Affected)
{
	auto const member = [&Members](TTrack const *Track) { return std::ranges::find(Members, Track) != Members.end(); };
	if (Neighbour == nullptr || member(Neighbour))
		return;
	add_unique(Affected, Neighbour);
	if (false == has_switch_paths(*Neighbour))
		return;
	for (auto *next : editor_track::neighbours(*Neighbour))
		if (false == member(next))
			add_unique(Affected, next);
}

} // namespace

std::vector<TTrack *> editor_track::straight_affected(std::vector<straight> const &Lines)
{
	std::vector<TTrack *> result;
	for (auto const &line : Lines)
		for (auto *track : line.tracks)
			add_unique(result, track);
	auto const members{result};
	for (auto const *track : members)
		for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
			for (auto const atend : {false, true})
				addBeyond(neighbour_at(*track, i, atend), members, result);
	return result;
}

void editor_track::move_straights(std::vector<straight> const &Lines, std::vector<std::pair<glm::dvec3, glm::dvec3>> const &Ends)
{
	std::vector<TTrack *> members;
	for (auto const &line : Lines)
		for (auto *track : line.tracks)
			add_unique(members, track);
	auto const member = [&](TTrack const *Track) { return std::ranges::find(members, Track) != members.end(); };
	for (std::size_t i = 0; i < Lines.size() && i < Ends.size(); ++i)
		move_straight(Lines[i], Ends[i].first, Ends[i].second, member);
}

namespace
{

// moves the tracks of a straight to its new ends, the switches in it as a whole, and the tracks met at its joints after them
class StraightMover
{
  public:
	StraightMover(editor_track::straight const &Line, glm::dvec3 const &Start, glm::dvec3 const &End, std::function<bool(TTrack const *)> const &Member)
	    : line{Line}, start{Start}, end{End}, member{Member}, newlength{glm::length(plan_of(End - Start))}
	{
	}

	void move()
	{
		if (newlength < 1e-3)
			return;
		newdirection = plan_of(end - start) / newlength;
		angle = std::atan2(cross(line.direction, newdirection), glm::dot(line.direction, newdirection));
		findIntervals();
		for (std::size_t i = 0; i < line.tracks.size(); ++i)
			moveTrack(*line.tracks[i], line.paths[i]);
		for (auto const *track : line.tracks)
			for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
				for (auto const atend : {false, true})
					moveNeighbour(neighbour_at(*track, i, atend));
	}

  private:
	struct Interval
	{
		double from;
		double to;
		bool rigid;
	};

	double along(glm::dvec3 const &Point) const
	{
		return glm::dot(plan_of(Point - line.start), line.direction);
	}

	// the stretches of the tracks along the straight, and the scale of those which aren't switches
	void findIntervals()
	{
		double rigidlength{0.0};
		for (std::size_t i = 0; i < line.tracks.size(); ++i)
		{
			auto const &path{line.tracks[i]->m_paths[line.paths[i]]};
			auto const a{along(path.points[segment_data::point::start])};
			auto const b{along(path.points[segment_data::point::end])};
			auto const rigid{has_switch_paths(*line.tracks[i])};
			intervals.emplace_back(std::min(a, b), std::max(a, b), rigid);
			if (rigid)
				rigidlength += std::abs(b - a);
		}
		std::ranges::sort(intervals, [](Interval const &A, Interval const &B) { return A.from < B.from; });
		scale = line.length - rigidlength > 1e-6 ? (newlength - rigidlength) / (line.length - rigidlength) : 1.0;
	}

	// the distance along the new straight of the one along the old
	double remap(double const Along) const
	{
		double mapped{0.0};
		double previous{0.0};
		for (auto const &span : intervals)
		{
			if (Along <= span.from)
				return mapped + (Along - previous) * scale;
			mapped += (span.from - previous) * scale;
			previous = span.from;
			auto const factor{span.rigid ? 1.0 : scale};
			if (Along <= span.to)
				return mapped + (Along - previous) * factor;
			mapped += (span.to - previous) * factor;
			previous = span.to;
		}
		return mapped + (Along - previous) * scale;
	}

	glm::dvec3 transform(glm::dvec3 const &Point) const
	{
		auto const a{along(Point)};
		auto const offset{cross(line.direction, plan_of(Point - line.start))};
		auto const mapped{remap(a)};
		auto const oldheight{line.start.y + (line.end.y - line.start.y) * a / line.length};
		auto const newheight{start.y + (end.y - start.y) * mapped / newlength};
		auto const moved{plan_of(start) + newdirection * mapped + glm::dvec2{-newdirection.y, newdirection.x} * offset};
		return glm::dvec3{moved.x, Point.y - oldheight + newheight, moved.y};
	}

	void movePath(segment_data &Path) const
	{
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			Path.points[index] = transform(Path.points[index]);
		for (auto const index : {segment_data::point::control1, segment_data::point::control2})
		{
			auto &control{Path.points[index]};
			auto const moved{turned(plan_of(control), angle) * scale};
			control = {moved.x, control.y * scale, moved.y};
		}
	}

	// moves a track of the straight, Path: the one along it; where its ends were and are now kept
	void moveTrack(TTrack &Track, int const Path)
	{
		auto const before{Track.m_paths};
		if (has_switch_paths(Track))
		{
			auto const pivot{before[Path].points[segment_data::point::start]};
			rigid_move(Track, pivot, transform(pivot), angle);
		}
		else
			for (auto &path : Track.m_paths)
				movePath(path);
		for (std::size_t j = 0; j < before.size(); ++j)
			for (auto const index : {segment_data::point::start, segment_data::point::end})
				joints.emplace_back(before[j].points[index], Track.m_paths[j].points[index]);
	}

	// moves a track met at an end of the straight after the first of the joints it touches
	void moveNeighbour(TTrack *Neighbour)
	{
		if (Neighbour == nullptr || member(Neighbour) || std::ranges::find(movedNeighbours, Neighbour) != movedNeighbours.end())
			return;
		movedNeighbours.push_back(Neighbour);
		auto const joint{std::ranges::find_if(joints, [Neighbour](auto const &Joint) { return touches(*Neighbour, Joint.first); })};
		if (joint == joints.end())
			return;
		if (has_switch_paths(*Neighbour))
			moveSwitch(*Neighbour, joint->first, joint->second);
		else
			follow_joint(*Neighbour, joint->first, joint->second, angle);
	}

	static bool touches(TTrack const &Track, glm::dvec3 const &Point)
	{
		for (auto const &path : Track.m_paths)
			for (auto const index : {segment_data::point::start, segment_data::point::end})
				if (glm::distance(path.points[index], Point) <= kSamePoint)
					return true;
		return false;
	}

	// moves a switch off the straight as a whole and the tracks at its other ends after it
	void moveSwitch(TTrack &Switch, glm::dvec3 const &From, glm::dvec3 const &To) const
	{
		auto const before{Switch.m_paths};
		rigid_move(Switch, From, To, angle);
		for (auto *next : editor_track::neighbours(Switch))
		{
			if (member(next) || next == &Switch)
				continue;
			for (std::size_t j = 0; j < before.size(); ++j)
				for (auto const index : {segment_data::point::start, segment_data::point::end})
					follow_joint(*next, before[j].points[index], Switch.m_paths[j].points[index], angle);
		}
	}

	editor_track::straight const &line;
	glm::dvec3 const &start;
	glm::dvec3 const &end;
	std::function<bool(TTrack const *)> const &member;
	double newlength;
	glm::dvec2 newdirection{0.0, 1.0};
	double angle{0.0};
	double scale{1.0}; // of the stretches between the switches
	std::vector<Interval> intervals;
	std::vector<std::pair<glm::dvec3, glm::dvec3>> joints; // of the ends of the paths, before and after
	std::vector<TTrack *> movedNeighbours; // the tracks met at the joints
};

} // namespace

void editor_track::move_straight(straight const &Line, glm::dvec3 const &Start, glm::dvec3 const &End, std::function<bool(TTrack const *)> const &Member)
{
	if (Line.tracks.empty() || Line.length < 1e-6)
		return;
	StraightMover{Line, Start, End, Member}.move();
}

std::vector<TTrack *> editor_track::relay(chain const &Chain, std::vector<segment_data> const &Pieces, TTrack **Last, std::vector<std::size_t> const *Intervals)
{
	std::vector<TTrack *> created;
	auto const count{Chain.tracks.size()};
	if (count == 0 || Pieces.size() < count)
		return created;

	// each path of the chain keeps the stretch of the ground it had, where the pieces were cut at its joints: its events and its
	// track circuit stay where they were, not handed on along the line
	auto const along{Intervals != nullptr && Intervals->size() == Pieces.size() && Intervals->front() == 0 && Intervals->back() + 1 == count &&
	                 std::ranges::adjacent_find(*Intervals, [](std::size_t const A, std::size_t const B) { return B < A || B > A + 1; }) == Intervals->end()};
	std::vector<TTrack *> tracks;
	std::size_t previous{count};
	for (std::size_t i = 0; i < Pieces.size(); ++i)
	{
		auto const index{along ? (*Intervals)[i] : i * count / Pieces.size()};
		TTrack *track;
		bool forward;
		if (index != previous)
		{
			track = Chain.tracks[index];
			forward = Chain.forward[index];
		}
		else
		{
			track = clone(*Chain.tracks[index]);
			created.push_back(track);
			forward = true;
		}
		previous = index;
		track->m_paths.resize(1);
		track->m_paths.front() = forward ? Pieces[i] : reversed(Pieces[i]);
		tracks.push_back(track);
	}
	commit(tracks);
	if (Last != nullptr)
		*Last = tracks.back();
	return created;
}

std::vector<glm::dvec2> editor_track::chain_joints(chain const &Chain)
{
	std::vector<glm::dvec2> joints;
	for (std::size_t i = 0; i + 1 < Chain.tracks.size() && i < Chain.forward.size(); ++i)
	{
		auto const &path{Chain.tracks[i]->m_paths.front()};
		auto const &end{path.points[Chain.forward[i] ? segment_data::point::end : segment_data::point::start]};
		joints.emplace_back(end.x, end.z);
	}
	return joints;
}

TTrack *editor_track::clone(TTrack const &Template, std::string const &Name)
{
	std::ostringstream text;
	Template.export_as_text_(text);
	auto content{text.str()};
	if (auto const type{content.find("track ")}; type == 0)
		content.erase(0, 6);
	auto *track{load_path(content, Template, Name)};
	track->m_friction = Template.m_friction;
	return track;
}

TTrack *editor_track::create_path(TTrack const &Style, segment_data const &Path, std::string const &Name)
{
	auto const category{Style.iCategoryFlag & 15};
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	char const *kind{"normal"};
	if (category == 2)
		kind = "road";
	else if (category == 4)
		kind = "river";
	write_header(text, kind, glm::distance(Path.points[segment_data::point::start], Path.points[segment_data::point::end]), Style.fSoundDistance, Style, ballast_of(Style));
	write_points(text, Path);
	if (auto const speed{velocity(Style)}; speed > 0.0)
		text << "velocity " << speed << ' ';
	write_ending(text, Style, false);
	auto *track{load_path(text.str(), Style, Name)};
	track->m_paths = {Path};
	return track;
}

glm::dvec3 editor_track::point_at(TTrack const &Track, double const T)
{
	auto const &path{Track.m_paths.front()};
	auto const p0{path.points[segment_data::point::start]};
	auto const p3{path.points[segment_data::point::end]};
	auto const p1{p0 + path.points[segment_data::point::control1]};
	auto const p2{p3 + path.points[segment_data::point::control2]};
	auto const u{1.0 - T};
	return u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3;
}

double editor_track::nearest_parameter(TTrack const &Track, glm::dvec3 const &Point)
{
	if (Track.m_paths.empty())
		return 0.5;
	auto const distance = [&](double const T) { return geometry::plan_distance(point_at(Track, T), Point); };
	double best{0.5};
	for (int i = 0; i <= 200; ++i)
		if (distance(i / 200.0) < distance(best))
			best = i / 200.0;
	double step{1.0 / 200.0};
	for (int i = 0; i < 30; ++i)
	{
		step *= 0.5;
		if (best - step > 0.0 && distance(best - step) < distance(best))
			best -= step;
		else if (best + step < 1.0 && distance(best + step) < distance(best))
			best += step;
	}
	return best;
}

namespace
{

// the path cut in two at the parameter
std::pair<segment_data, segment_data> split_segment(segment_data const &Path, double const T)
{
	auto const p0{Path.points[segment_data::point::start]};
	auto const p3{Path.points[segment_data::point::end]};
	segment_data first{Path};
	segment_data second{Path};
	auto const roll{static_cast<float>(Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * T)};
	if (Path.points[segment_data::point::control1] == glm::dvec3{} && Path.points[segment_data::point::control2] == glm::dvec3{})
	{
		// the parameter is the one of the cubic with the controls at the ends, as everywhere else, not a share of the length
		auto const u{1.0 - T};
		auto const middle{p0 * (u * u * u + 3.0 * u * u * T) + p3 * (3.0 * u * T * T + T * T * T)};
		first.points[segment_data::point::end] = middle;
		second.points[segment_data::point::start] = middle;
	}
	else
	{
		auto const p1{p0 + Path.points[segment_data::point::control1]};
		auto const p2{p3 + Path.points[segment_data::point::control2]};
		auto const p01{glm::mix(p0, p1, T)};
		auto const p12{glm::mix(p1, p2, T)};
		auto const p23{glm::mix(p2, p3, T)};
		auto const p012{glm::mix(p01, p12, T)};
		auto const p123{glm::mix(p12, p23, T)};
		auto const middle{glm::mix(p012, p123, T)};
		first.points[segment_data::point::control1] = p01 - p0;
		first.points[segment_data::point::control2] = p012 - middle;
		first.points[segment_data::point::end] = middle;
		second.points[segment_data::point::start] = middle;
		second.points[segment_data::point::control1] = p123 - middle;
		second.points[segment_data::point::control2] = p23 - p3;
	}
	first.rolls[1] = roll;
	second.rolls[0] = roll;
	return {first, second};
}

// the events stay where the trains run into them: those of the runs towards the end at the start, in the original,
// those of the runs towards the start at the end, in the new piece; those of a stop in both. the ones bound
// by the name of the path stay with it
void share_events(TTrack &Track, TTrack &Created)
{
	for (auto const index : {0, 3})
		for (auto const &event : editor_track::events(Track, index))
			if (false == event.first.empty())
				editor_track::events(Created, index).push_back(event);
	for (auto const index : {1, 4})
	{
		auto &own{editor_track::events(Track, index)};
		for (auto const &event : own)
			if (false == event.first.empty())
				editor_track::events(Created, index).push_back(event);
		std::erase_if(own, [](auto const &Event) { return false == Event.first.empty(); });
	}
}

// the piece nearer to the point the event reads, when it reads one by the path: 0 the original, 1 the new one, -1 neither
int nearer_piece(std::pair<std::string, basic_event *> const &Event, TTrack const &Track, TTrack const &Created)
{
	if (Event.first.empty() || Event.second == nullptr || false == Event.second->m_passive || Event.second->Ignored())
		return -1;
	double constexpr reach{50.0};
	auto const point{Event.second->input_location()};
	auto const gap = [&point](TTrack const &Piece) { return geometry::plan_distance(editor_track::point_at(Piece, editor_track::nearest_parameter(Piece, point)), point); };
	auto const firstGap{gap(Track)};
	auto const secondGap{gap(Created)};
	if (std::min(firstGap, secondGap) > reach)
		return -1;
	return secondGap < firstGap ? 1 : 0;
}

// a read the trains scan for (a passive event: a signal, a stop, a speed) in event1 or event2 goes to the piece by the point it
// is read at: a train measures the way to that point along a few paths only, so the read has to stay by it.
// one read far off the path, at the station building or nowhere, keeps the piece of its list; the trains don't scan the eventall lists
void share_reads(TTrack &Track, TTrack &Created)
{
	for (auto const index : {1, 2})
	{
		auto &own{editor_track::events(Track, index)};
		auto &theirs{editor_track::events(Created, index)};
		std::vector<std::pair<std::string, basic_event *>> kept;
		std::vector<std::pair<std::string, basic_event *>> given;
		for (auto const &event : own)
			(nearer_piece(event, Track, Created) == 1 ? given : kept).push_back(event);
		for (auto const &event : theirs)
			(nearer_piece(event, Track, Created) == 0 ? kept : given).push_back(event);
		own = std::move(kept);
		theirs = std::move(given);
	}
}

} // namespace

TTrack *editor_track::split_path(TTrack &Track, double const T, std::string const &Name)
{
	if (Track.eType != tt_Normal || Track.m_paths.empty() || T <= 0.001 || T >= 0.999)
		return nullptr;
	auto const path{Track.m_paths.front()};
	auto const [first, second]{split_segment(path, T)};
	auto *created{create_path(Track, second, Name)};
	created->iDamageFlag = Track.iDamageFlag;
	created->iAction |= Track.iAction & 0x80;
	created->fVelocity = Track.fVelocity;
	created->fVerticalRadius = Track.fVerticalRadius;
	created->m_friction = Track.m_friction;
	Track.m_paths.front() = first;
	share_events(Track, *created);
	share_reads(Track, *created);
	std::string missing;
	bind_events(Track, missing);
	bind_events(*created, missing);
	if (s_observer != nullptr)
		s_observer->track_split(Track, *created, first);
	commit({&Track, created});
	return created;
}

TTrack *editor_track::load_path(std::string const &Text, TTrack const &Template, std::string const &Name)
{
	return load_text(Text, &Template, Name);
}

TTrack *editor_track::create_path(path_style const &Style, segment_data const &Path)
{
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const length{glm::distance(Path.points[segment_data::point::start], Path.points[segment_data::point::end])};
	text << "normal " << length << " 1.435 0.15 25 20 0 flat vis " << Style.rail << " 6 " << Style.ballast << " 0.2 0.5 1.1 ";
	write_points(text, Path);
	if (Style.velocity > 0.0)
		text << "velocity " << Style.velocity << ' ';
	if (false == Style.rail_profile.empty())
		text << "railprofile " << Style.rail_profile << ' ';
	text << "endtrack\n";
	auto *track{load_text(text.str(), nullptr, {})};
	track->m_paths = {Path};
	return track;
}

TTrack *editor_track::load_text(std::string const &Text, TTrack const *Template, std::string const &Name)
{
	cParser parser(Text, cParser::buffer_TEXT);
	scene::node_data data;
	data.type = "track";
	std::string base{"editor_track"};
	if (false == Name.empty())
		base = Name;
	else if (Template != nullptr && false == Template->name().empty() && Template->name() != "none")
		base = Template->name();
	data.name = Name;
	data.layer = Template != nullptr ? Template->layer() : scene::Layers.active();
	for (int i = 1; data.name.empty() || simulation::Paths.find(data.name) != nullptr; ++i)
		data.name = std::format("{}_{}", base, i);
	auto *track = new TTrack(data);
	if (Template != nullptr)
	{
		track->m_rangesquaredmin = Template->m_rangesquaredmin;
		track->m_rangesquaredmax = Template->m_rangesquaredmax;
	}
	track->Load(&parser, glm::dvec3{});
	for (auto *events : {&track->m_events0, &track->m_events1, &track->m_events2, &track->m_events0all, &track->m_events1all, &track->m_events2all})
		events->clear();
	track->m_events = false;
	simulation::Paths.insert(track);
	return track;
}

void editor_track::retire(TTrack &Track)
{
	auto const adjoining{neighbours(Track)};
	disconnect(Track);
	simulation::Region->erase_and_unregister(&Track);
	Track.m_editorremoved = true;
	if (s_observer != nullptr)
		s_observer->track_retired(Track);
	// the name is free for the path laid in its place, as the switches of a crossover laid again keep theirs
	simulation::Paths.rename(&Track, std::string{});
	for (auto *neighbour : adjoining)
		update_transition(*neighbour);
	auto affected{adjoining};
	add_followers(affected);
	for (auto *track : affected)
		rebuild_geometry(*track);
	auto crossings{Track.m_crossings};
	for (auto const *crossing : Track.m_crossings)
		for (auto *neighbour : neighbours(*crossing))
			if (std::ranges::find(crossings, neighbour) == crossings.end())
				crossings.push_back(neighbour);
	for (auto *crossing : crossings)
		if (crossing != &Track && false == crossing->m_editorremoved)
			rebuild_geometry(*crossing);
}

void editor_track::revive(TTrack &Track)
{
	Track.m_editorremoved = false;
	if (false == simulation::Paths.rename(&Track, Track.name()))
		WriteLog("Editor: the path " + Track.name() + " came back, but another one has its name now", logtype::generic);
}

void editor_track::add_followers(std::vector<TTrack *> &Tracks)
{
	++TTrack::s_layoutstamp;
	for (auto *track : TTrack::switch_followers(Tracks))
		add_unique(Tracks, track);
	for (auto *track : simulation::Paths.sequence())
		if (false == track->m_editorremoved && track->rail_joints_moved())
			add_unique(Tracks, track);
}

void editor_track::rebuild_geometry(TTrack &Track)
{
	auto const rebuild = [](TTrack &Path) {
		auto &section{simulation::Region->section(Path.location())};
		Path.rebuild_geometry(section.GeometryMadeFor(Path) ? section.m_geometrybank : gfx::geometrybank_handle{});
	};
	auto crossings{Track.m_crossings};
	rebuild(Track);
	for (auto *crossing : Track.m_crossings)
		if (std::ranges::find(crossings, crossing) == crossings.end())
			crossings.push_back(crossing);
	for (std::size_t i = 0, count = crossings.size(); i < count; ++i)
		for (auto *neighbour : neighbours(*crossings[i]))
			if (std::ranges::find(crossings, neighbour) == crossings.end())
				crossings.push_back(neighbour);
	for (auto *crossing : crossings)
		if (crossing != &Track && false == crossing->m_editorremoved)
			rebuild(*crossing);
}

std::string editor_track::switch_template::title() const
{
	std::istringstream words(label);
	std::vector<std::string> kept;
	std::vector<std::string> all;
	for (std::string word; words >> word;)
		all.push_back(word);
	auto const number = [](std::string const &Word) {
		char *end{nullptr};
		std::strtod(Word.c_str(), &end);
		return end != Word.c_str() && *end == '\0';
	};
	std::size_t i{0};
	while (i < all.size())
	{
		if (all[i].front() == '(')
			break;
		if ((all[i] == "a" || all[i] == "b") && i + 1 < all.size() && number(all[i + 1]))
		{
			i += 2;
			continue;
		}
		kept.push_back(all[i]);
		++i;
	}
	std::string result;
	for (auto const &word : kept)
		result += (result.empty() ? "" : " ") + word;
	return result.empty() ? label : result;
}
