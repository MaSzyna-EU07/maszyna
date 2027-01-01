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
#include "application/editormodeselftest.h"
#include "application/editormodeterrainmodel.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorGeometry.hpp"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

// the expectations of a script: each logged as SELFTEST PASS <what> or SELFTEST FAIL <what>: got <value>, expected <value>, the failed
// ones counted, so the run ends with an error code at quit (editormodeselftest.cpp)
namespace
{

// the end of another track nearest to the end of a path is taken as the one joined there when it's this near, m
double constexpr kJointReach{1.0};

using named_states = std::map<std::string, bool, std::less<>>;

void expectation(bool const Passed, std::string const &What, std::string const &Got, std::string const &Wanted)
{
	++editor_selftest::expectations();
	if (Passed)
	{
		WriteLog("SELFTEST PASS " + What);
		return;
	}
	++editor_selftest::failures();
	WriteLog("SELFTEST FAIL " + What + ": got " + Got + ", expected " + Wanted);
}

void expect_near(std::string const &What, double const Got, double const Wanted, double const Tolerance)
{
	expectation(std::abs(Got - Wanted) <= Tolerance, What, format("%.4f", Got), format("%.4f +- %.4f", Wanted, Tolerance));
}

// the arguments of the expectation weren't all there, or weren't numbers where numbers go: it fails
bool malformed(std::string const &What, std::istringstream const &Words)
{
	if (false == Words.fail())
		return false;
	expectation(false, What, "malformed", "the arguments the expectation takes");
	return true;
}

// an optional number after the arguments: Fallback when there's none. Read apart, as a failed read gives 0
double optional_number(std::istringstream &Words, double const Fallback)
{
	if (double given{0.0}; Words >> given)
		return given;
	return Fallback;
}

// the end of the first path of the track named, as the expectations name it: <track> <start|end>
struct track_end
{
	TTrack const *track{nullptr};
	editor_track::point_ref point;
	std::string error;
};

track_end read_end(std::istringstream &Words)
{
	std::string name;
	std::string side;
	Words >> name >> side;
	track_end result;
	result.track = simulation::Paths.find(name);
	result.point = {0, side == "end" ? editor_track::point_kind::end : editor_track::point_kind::start};
	if (result.track == nullptr || result.track->m_editorremoved || result.track->m_paths.empty())
		result.error = "no track " + name;
	else if (side != "start" && side != "end")
		result.error = "no end " + side;
	return result;
}

bool failed_end(std::string const &What, track_end const &End)
{
	if (End.error.empty())
		return false;
	expectation(false, What, End.error, "the end of a track");
	return true;
}

// the end of a path of another track nearest to a point, within the reach of a joint
struct joined_end
{
	TTrack const *track{nullptr};
	editor_track::point_ref point;
	double distance{kJointReach};

	void take(TTrack const &Track, glm::dvec3 const &Point)
	{
		for (int path = 0; path < static_cast<int>(Track.m_paths.size()); ++path)
			for (auto const kind : {editor_track::point_kind::start, editor_track::point_kind::end})
				if (auto const gap{glm::distance(editor_track::point_position(Track, {path, kind}), Point)}; gap < distance)
				{
					distance = gap;
					track = &Track;
					point = {path, kind};
				}
	}
};

// expect cant <track> <start|end> <mm> <tolerance mm>; Cant: the roll [deg] as the cant [mm] the inspector shows
void expect_cant(std::string const &What, std::istringstream &Words, auto const Cant)
{
	auto const end{read_end(Words)};
	double wanted{0.0};
	double tolerance{0.0};
	Words >> wanted >> tolerance;
	if (malformed(What, Words) || failed_end(What, end))
		return;
	auto const &path{end.track->m_paths.front()};
	expect_near(What, Cant(end.point.kind == editor_track::point_kind::start ? path.rolls[0] : path.rolls[1]), wanted, tolerance);
}

// expect joint <track> <start|end> <gap m> <angle deg> <cant step mm>
void expect_joint(std::string const &What, std::istringstream &Words, auto const Cant)
{
	auto const end{read_end(Words)};
	double gap{0.0};
	double angle{0.0};
	double cant{0.0};
	Words >> gap >> angle >> cant;
	if (malformed(What, Words) || failed_end(What, end))
		return;
	auto const at{editor_track::point_position(*end.track, end.point)};
	joined_end other;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && track != end.track && false == track->m_editorremoved)
			other.take(*track, at);
	if (other.track == nullptr)
	{
		expectation(false, What, "no end of another track", format("one within %.1f m", kJointReach));
		return;
	}
	auto const out{glm::normalize(editor_track::outward(*end.track, end.point))};
	auto const in{-glm::normalize(editor_track::outward(*other.track, other.point))};
	auto const kink{glm::degrees(std::acos(std::clamp(glm::dot(out, in), -1.0, 1.0)))};
	// the rolls of the two ends are opposite where the joint doesn't step, as editor_track::match_rolls makes them
	auto const own{Cant(static_cast<float>(editor_track::joint_roll(*end.track, end.point)))};
	auto const theirs{Cant(static_cast<float>(editor_track::joint_roll(*other.track, other.point)))};
	auto const step{std::abs(static_cast<double>(own) + static_cast<double>(theirs))};
	auto const side{other.point.kind == editor_track::point_kind::start ? "start" : "end"};
	expectation(other.distance <= gap && kink <= angle && step <= cant, What, format("gap %.4f m, kink %.4f deg, cant step %.1f mm to %s[%d] %s", other.distance, kink, step, other.track->name().c_str(), other.point.path, side),
	            format("at most %.4f m, %.4f deg, %.1f mm", gap, angle, cant));
}

// expect records <name> <count> [kind]
void expect_records(std::string const &What, std::istringstream &Words)
{
	std::string name;
	std::size_t wanted{0};
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	std::string kind;
	Words >> kind;
	// the records of the switch, slip or crossing of the name, and the connections having the switch among theirs
	auto const counted = [&name, &kind](switch_store::record const &Entry) {
		auto const among{Entry.kind == "connection" && std::ranges::find(Entry.parts, name) != Entry.parts.end()};
		return (Entry.name == name || among) && (kind.empty() || Entry.kind == kind);
	};
	auto const count{static_cast<std::size_t>(std::ranges::count_if(switch_store::records(), counted))};
	expectation(count == wanted, What, std::to_string(count), std::to_string(wanted));
}

// expect shaped <switch> <yes|no>: the switch keeps the shape its record says, or was bent out of it
void expect_shaped(std::string const &What, std::istringstream &Words)
{
	std::string name;
	std::string wanted;
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	auto const *track{simulation::Paths.find(name)};
	if (track == nullptr || track->m_editorremoved)
	{
		expectation(false, What, "no track " + name, "a switch");
		return;
	}
	auto const shaped{switch_store::of(*track).has_value()};
	expectation(shaped == (wanted == "yes"), What, shaped ? "yes" : "no", wanted);
}

// expect speed <track> <km/h> [tolerance], expect gauge <track> <m> [tolerance]
void expect_track_value(std::string const &What, std::string_view const Kind, std::istringstream &Words)
{
	std::string name;
	double wanted{0.0};
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	auto const speed{Kind == "speed"};
	auto const tolerance{optional_number(Words, speed ? 0.01 : 0.0005)};
	auto const *track{simulation::Paths.find(name)};
	if (track == nullptr || track->m_editorremoved)
	{
		expectation(false, What, "no track " + name, "the track");
		return;
	}
	expect_near(What, speed ? editor_track::velocity(*track) : static_cast<double>(track->fTrackWidth), wanted, tolerance);
}

// expect track <name> <present|removed>
void expect_track(std::string const &What, std::istringstream &Words)
{
	std::string name;
	std::string state;
	Words >> name >> state;
	if (malformed(What, Words))
		return;
	if (state != "present" && state != "removed")
	{
		expectation(false, What, "no state " + state, "present or removed");
		return;
	}
	auto const *track{simulation::Paths.find(name)};
	auto const present{track != nullptr && false == track->m_editorremoved};
	expectation(present == (state == "present"), What, present ? "present" : "removed", state);
}

// expect route <track> <in|out>
void expect_route(std::string const &What, std::istringstream &Words, std::vector<TTrack *> const &Line)
{
	std::string name;
	std::string state;
	Words >> name >> state;
	if (malformed(What, Words))
		return;
	if (state != "in" && state != "out")
	{
		expectation(false, What, "no state " + state, "in or out");
		return;
	}
	auto const *track{simulation::Paths.find(name)};
	auto const in{track != nullptr && std::ranges::find(Line, track) != Line.end()};
	expectation(in == (state == "in"), What, in ? "in" : "out", state);
}

// expect topview <0|1>
void expect_topview(std::string const &What, std::istringstream &Words)
{
	int wanted{0};
	Words >> wanted;
	expectation(Global.EditorOrtho == (wanted != 0), What, Global.EditorOrtho ? "1" : "0", std::to_string(wanted));
}

// expect plan <m>, expect plan none
void expect_plan(std::string const &What, std::istringstream &Words, double const Departure, bool const Unlike)
{
	std::string wanted;
	Words >> wanted;
	if (wanted == "none")
	{
		expectation(Unlike, What, format("a line %.3f m off", Departure), "no curves of it");
		return;
	}
	std::istringstream number{wanted};
	double most{0.0};
	number >> most;
	if (malformed(What, number))
		return;
	expectation(Departure <= most, What, format("%.3f", Departure), format("at most %.3f", most));
}

// expect norms gauge <mm> [tolerance]
void expect_norm(std::string const &What, std::istringstream &Words, alignment::limits const &Norms)
{
	std::string key;
	double wanted{0.0};
	Words >> key >> wanted;
	if (malformed(What, Words))
		return;
	if (key != "gauge")
	{
		expectation(false, What, "no norm " + key, "gauge");
		return;
	}
	expect_near(What, Norms.gauge, wanted, optional_number(Words, 0.5));
}

// expect findings <note|warning|block|any> <least> <most>: how many the last check of the norms found of the tier
void expect_findings(std::string const &What, std::istringstream &Words, std::vector<norms_report::entry> const &Findings)
{
	std::string tier;
	int least{0};
	int most{0};
	Words >> tier >> least >> most;
	if (malformed(What, Words))
		return;
	using enum norms::tier;
	std::map<std::string, norms::tier, std::less<>> const tiers{{"note", prefer}, {"warning", warn}, {"block", block}};
	auto const wanted{tiers.find(tier)};
	if (tier != "any" && wanted == tiers.end())
	{
		expectation(false, What, "no tier " + tier, "note, warning, block or any");
		return;
	}
	auto const count{std::ranges::count_if(Findings, [&](norms_report::entry const &Entry) { return tier == "any" || Entry.finding.level == wanted->second; })};
	expectation(count >= least && count <= most, What, std::to_string(count), format("%d to %d", least, most));
}

// expect height <track> <start|end> <m> <tolerance>, expect lift <track> <start|end> <label> <m> <tolerance>
void expect_height(std::string const &What, std::string_view const Kind, std::istringstream &Words, std::map<std::string, double, std::less<>> const &Marks)
{
	auto const end{read_end(Words)};
	std::string label;
	if (Kind == "lift")
		Words >> label;
	double wanted{0.0};
	double tolerance{0.0};
	Words >> wanted >> tolerance;
	if (malformed(What, Words) || failed_end(What, end))
		return;
	auto height{editor_track::point_position(*end.track, end.point).y};
	if (Kind == "lift")
	{
		auto const mark{Marks.find(label)};
		if (mark == Marks.end())
		{
			expectation(false, What, "no mark " + label, "a height marked");
			return;
		}
		height -= mark->second;
	}
	expect_near(What, height, wanted, tolerance);
}

// the include is in the scenery, not deleted, and the name is among the values of its parameters: the model and the events of a
// turntable name its track so
bool names_track(scene::instance_handle const Handle, std::string const &Name)
{
	if (false == scene::Layers.tracked(Handle))
		return false;
	if (auto const &included{scene::Layers.instance(Handle)}; included.removed || included.dead || included.file == nullptr)
		return false;
	std::string file;
	std::vector<std::string> values;
	return editor_includes::parse_directive(scene::Layers.directive(Handle), file, values) && std::ranges::any_of(values, [&Name](std::string const &Value) { return ToLower(Value) == Name; });
}

// expect includes <track> <count>
void expect_includes(std::string const &What, std::istringstream &Words)
{
	std::string name;
	std::size_t wanted{0};
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	std::size_t count{0};
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
		if (names_track(handle, name))
			++count;
	expectation(count == wanted, What, std::to_string(count), std::to_string(wanted));
}

// expect file <name> <present|absent>: a file in the folder of the sceneries
void expect_file(std::string const &What, std::istringstream &Words)
{
	std::string name;
	std::string wanted;
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	std::error_code error;
	std::string const got{std::filesystem::exists(FileOnDiskQuiet(Global.asCurrentSceneryPath + name), error) ? "present" : "absent"};
	expectation(got == wanted, What, got, wanted);
}

// expect status <text>: the status the switch tool shows in its panel holds the text, the rest of the line
void expect_status(std::string const &What, std::istringstream &Words, std::string const &Status)
{
	std::string wanted;
	std::getline(Words >> std::ws, wanted);
	if (wanted.empty())
	{
		expectation(false, What, "malformed", "the text the status holds");
		return;
	}
	expectation(Status.find(wanted) != std::string::npos, What, "\"" + Status + "\"", "a status holding \"" + wanted + "\"");
}

// expect statuslacks <text>: the status of the switch tool doesn't hold the text, the rest of the line
void expect_status_lacks(std::string const &What, std::istringstream &Words, std::string const &Status)
{
	std::string unwanted;
	std::getline(Words >> std::ws, unwanted);
	if (unwanted.empty())
	{
		expectation(false, What, "malformed", "the text the status lacks");
		return;
	}
	expectation(Status.find(unwanted) == std::string::npos, What, "\"" + Status + "\"", "a status without \"" + unwanted + "\"");
}

// expect refusal <holds|lacks> <text>, expect statusline <holds|lacks> <text>: what the cursor tells while it's shown, or the status
// line of the editor, holds the text, the rest of the line, or doesn't
void expect_told(std::string const &What, std::istringstream &Words, std::string const &Told)
{
	std::string state;
	std::string text;
	Words >> state;
	std::getline(Words >> std::ws, text);
	if ((state != "holds" && state != "lacks") || text.empty())
	{
		expectation(false, What, "malformed", "holds or lacks and the text");
		return;
	}
	auto const holds{Told.find(text) != std::string::npos};
	expectation(holds == (state == "holds"), What, "\"" + Told + "\"", (state == "holds" ? "a text holding \"" : "a text without \"") + text + "\"");
}

// expect laycursor <x> <z> <tolerance>: the point the line of the lay tool goes to from its last point clicked, in the plan
void expect_lay_cursor(std::string const &What, std::istringstream &Words, glm::dvec3 const &Mouse)
{
	double x{0.0};
	double z{0.0};
	double tolerance{0.0};
	Words >> x >> z >> tolerance;
	if (malformed(What, Words))
		return;
	auto const distance{glm::length(glm::dvec2{Mouse.x - x, Mouse.z - z})};
	expectation(distance <= tolerance, What, format("%.3f %.3f", Mouse.x, Mouse.z), format("%.3f %.3f within %.3f", x, z, tolerance));
}

// expect terrain <grow|area|prompt> <0|1>: the terrain model made under the tracks as they're laid, or around the camera within the
// download area, the question of the terrain of a new scenery open
void expect_terrain(std::string const &What, std::istringstream &Words, named_states const &States)
{
	std::string key;
	int wanted{0};
	Words >> key >> wanted;
	if (malformed(What, Words))
		return;
	auto const state{States.find(key)};
	if (state == States.end())
	{
		std::string keys;
		for (auto const &[name, value] : States)
			keys += (keys.empty() ? "" : ", ") + name;
		expectation(false, What, "no state " + key, keys);
		return;
	}
	expectation(state->second == (wanted != 0), What, state->second ? "1" : "0", std::to_string(wanted));
}

// the name of the tool of the surroundings in use, as the expectation names it
std::string tool_name(nodebank_panel::edit_mode const Mode)
{
	switch (Mode)
	{
	case nodebank_panel::COPY: return "copy";
	case nodebank_panel::ADD: return "insert";
	case nodebank_panel::BRUSH: return "brush";
	case nodebank_panel::FILL: return "fill";
	case nodebank_panel::TRACK: return "track";
	default: return "select";
	}
}

// expect tool <name>: the tool of the surroundings in use, or track while the field of work of the tracks is
void expect_tool(std::string const &What, std::istringstream &Words, std::string const &Tool)
{
	std::string wanted;
	Words >> wanted;
	if (malformed(What, Words))
		return;
	expectation(Tool == wanted, What, Tool, wanted);
}

// expect window <name> <0|1>: a window of the editor open: shortcuts, settings, weather, orthophoto
void expect_window(std::string const &What, std::istringstream &Words, named_states const &Windows)
{
	std::string name;
	int wanted{0};
	Words >> name >> wanted;
	if (malformed(What, Words))
		return;
	auto const window{Windows.find(name)};
	if (window == Windows.end())
	{
		expectation(false, What, "no window " + name, "shortcuts, settings, weather or orthophoto");
		return;
	}
	expectation(window->second == (wanted != 0), What, window->second ? "1" : "0", std::to_string(wanted));
}

// expect selected <x> <y> <z> <tolerance>: the node selected stands at the point
void expect_selected(std::string const &What, std::istringstream &Words, std::optional<glm::dvec3> const &Selected)
{
	glm::dvec3 wanted{0.0};
	double tolerance{0.0};
	Words >> wanted.x >> wanted.y >> wanted.z >> tolerance;
	if (malformed(What, Words))
		return;
	if (false == Selected.has_value())
	{
		expectation(false, What, "nothing selected", format("%.3f %.3f %.3f", wanted.x, wanted.y, wanted.z));
		return;
	}
	expectation(glm::distance(*Selected, wanted) <= tolerance, What, format("%.3f %.3f %.3f", Selected->x, Selected->y, Selected->z), format("%.3f %.3f %.3f within %.3f", wanted.x, wanted.y, wanted.z, tolerance));
}

// expect laypanel <state> <shown|folded>, expect switchpanel <state>: the state the panel of the tool is in, as the step at its top
// tells it, and whether the settings of the lay tool are shown or folded to the line of their summary
void expect_panel(std::string const &What, std::istringstream &Words, std::string const &Got)
{
	std::string wanted;
	for (std::string word; Words >> word;)
		wanted += (wanted.empty() ? "" : " ") + word;
	if (wanted.empty())
	{
		expectation(false, What, "malformed", "the state of the panel");
		return;
	}
	expectation(Got == wanted, What, Got, wanted);
}

// what the editor shows, for the expectations of what the user sees
struct shown_state
{
	std::string status; // of the switch tool
	std::string refusal; // by the cursor, while it's shown
	std::string status_line;
	glm::dvec3 lay_cursor{0.0};
	named_states terrain; // grow, area, prompt, loading, question
	named_states photo; // on, chosen, zoom4k, tracksover
	std::string tool;
	named_states windows; // shortcuts, settings, weather, orthophoto
	std::optional<glm::dvec3> selected; // where the node selected stands
	std::string lay_panel; // the state of the panel of the lay tool and whether its settings are shown
	std::string switch_panel; // the state of the panel of the switch tool
};

// the expectations of what the editor shows; false: no expectation of the kind
bool expect_shown(std::string_view const Kind, std::string const &What, std::istringstream &Words, shown_state const &Shown)
{
	if (Kind == "statuslacks")
		expect_status_lacks(What, Words, Shown.status);
	else if (Kind == "refusal")
		expect_told(What, Words, Shown.refusal);
	else if (Kind == "statusline")
		expect_told(What, Words, Shown.status_line);
	else if (Kind == "laycursor")
		expect_lay_cursor(What, Words, Shown.lay_cursor);
	else if (Kind == "terrain")
		expect_terrain(What, Words, Shown.terrain);
	else if (Kind == "photo")
		expect_terrain(What, Words, Shown.photo);
	else if (Kind == "tool")
		expect_tool(What, Words, Shown.tool);
	else if (Kind == "window")
		expect_window(What, Words, Shown.windows);
	else if (Kind == "selected")
		expect_selected(What, Words, Shown.selected);
	else if (Kind == "laypanel")
		expect_panel(What, Words, Shown.lay_panel);
	else if (Kind == "switchpanel")
		expect_panel(What, Words, Shown.switch_panel);
	else
		return false;
	return true;
}

// expect laid <what> ...: the line the lay tool laid last, traced on the photo:
//   curves <count>, clicks <at most> (the points it was traced through), length <m> <tolerance>,
//   radius <curve> <R>[/<R>...] <tolerance %> (the radii of its arcs), speed <curve> <km/h> (the one it's laid for), nearly <curve> <0|1>,
//   slowtracks <km/h> <at least> (its tracks given that speed), joined <0|1> (its first track joined to another at its start)
class laid_expectation
{
  public:
	laid_expectation(std::string const &What, std::istringstream &Words, std::span<TTrack *const> const Tracks, double const Length, trace::result const &Line) : m_what{What}, m_words{Words}, m_tracks{Tracks}, m_length{Length}, m_line{Line} {}

	// Which: what of the line
	void check(std::string const &Which) const
	{
		if (Which == "curves")
			curves();
		else if (Which == "steepest")
			steepest();
		else if (Which == "clicks")
			clicks();
		else if (Which == "departure")
			departure();
		else if (Which == "length")
			length();
		else if (Which == "radius")
			radius();
		else if (Which == "speed" || Which == "nearly")
			curve_value(Which == "speed");
		else if (Which == "joined")
			joined();
		else if (Which == "slowtracks")
			slow_tracks();
		else
			expectation(false, m_what, "no expectation laid " + Which, "curves, clicks, length, radius, speed, nearly, joined or slowtracks");
	}

  private:
	trace::curve const *curve_at(int const Index) const
	{
		if (Index >= 0 && Index < static_cast<int>(m_line.curves.size()))
			return &m_line.curves[Index];
		expectation(false, m_what, format("%zu curves", m_line.curves.size()), format("curve %d", Index));
		return nullptr;
	}
	void curves() const
	{
		std::size_t count{0};
		m_words >> count;
		if (malformed(m_what, m_words))
			return;
		std::string got;
		for (auto const &curve : m_line.curves)
			got += (got.empty() ? "" : ", ") + trace::radii_text(curve);
		expectation(m_line.curves.size() == count, m_what, format("%zu (%s)", m_line.curves.size(), got.c_str()), std::to_string(count));
	}
	// the steepest grade of the tracks laid, from end to end of each: a point at a height guessed leaves a jump in it
	void steepest() const
	{
		double most{0.0};
		m_words >> most;
		if (malformed(m_what, m_words))
			return;
		double steepest{0.0};
		for (auto const *track : m_tracks)
			for (auto const &path : track->m_paths)
			{
				auto const &from{path.points[segment_data::point::start]};
				auto const &to{path.points[segment_data::point::end]};
				if (auto const run{std::hypot(to.x - from.x, to.z - from.z)}; run > 0.5)
					steepest = std::max(steepest, std::abs(to.y - from.y) / run * 1000.0);
			}
		expectation(steepest <= most, m_what, format("%.1f per mille", steepest), format("at most %.1f", most));
	}
	void clicks() const
	{
		std::size_t most{0};
		m_words >> most;
		if (malformed(m_what, m_words))
			return;
		expectation(m_line.offsets.size() <= most, m_what, std::to_string(m_line.offsets.size()), format("at most %zu", most));
	}
	// the points clicked off the line laid by no more than this
	void departure() const
	{
		double most{0.0};
		m_words >> most;
		if (malformed(m_what, m_words))
			return;
		double worst{0.0};
		for (auto const offset : m_line.offsets)
			worst = std::max(worst, std::abs(offset));
		expectation(worst <= most, m_what, format("%.3f m", worst), format("at most %.3f m", most));
	}
	void length() const
	{
		double wanted{0.0};
		double tolerance{0.0};
		m_words >> wanted >> tolerance;
		if (malformed(m_what, m_words))
			return;
		expect_near(m_what, m_length, wanted, tolerance);
	}
	void radius() const
	{
		int index{0};
		std::string radii;
		double tolerance{0.0};
		m_words >> index >> radii >> tolerance;
		if (malformed(m_what, m_words))
			return;
		auto const *curve{curve_at(index)};
		if (curve == nullptr)
			return;
		std::vector<double> wanted;
		std::istringstream each{radii};
		for (double value{0.0}; each >> value;)
		{
			wanted.push_back(value);
			each.ignore(1);
		}
		auto const passed{std::ranges::equal(curve->radii, wanted, [tolerance](double const Radius, double const Wanted) { return std::abs(Radius - Wanted) <= Wanted * tolerance / 100.0; })};
		expectation(passed, m_what, trace::radii_text(*curve), radii + format(" +- %.1f %%", tolerance));
	}
	void curve_value(bool const Speed) const
	{
		int index{0};
		double wanted{0.0};
		m_words >> index >> wanted;
		if (malformed(m_what, m_words))
			return;
		auto const *curve{curve_at(index)};
		if (curve == nullptr)
			return;
		if (Speed)
			expectation(std::abs(curve->speed - wanted) < 0.5, m_what, format("%.0f km/h", curve->speed), format("%.0f km/h", wanted));
		else
			expectation(curve->nearly_straight == (wanted != 0.0), m_what, curve->nearly_straight ? "1" : "0", wanted != 0.0 ? "1" : "0");
	}
	// the first track of the line laid joined at its start to the track it goes on from
	void joined() const
	{
		int wanted{0};
		m_words >> wanted;
		if (malformed(m_what, m_words))
			return;
		auto const joined{false == m_tracks.empty() && (m_tracks.front()->trPrev != nullptr || m_tracks.front()->trNext != nullptr) && m_tracks.front()->trPrev != m_tracks.front()};
		expectation(joined == (wanted != 0), m_what, joined ? "1" : "0", wanted != 0 ? "1" : "0");
	}
	void slow_tracks() const
	{
		double speed{0.0};
		std::size_t least{0};
		m_words >> speed >> least;
		if (malformed(m_what, m_words))
			return;
		auto const count{static_cast<std::size_t>(std::ranges::count_if(m_tracks, [speed](TTrack const *Track) { return false == Track->m_editorremoved && std::abs(editor_track::velocity(*Track) - speed) < 0.5; }))};
		expectation(count >= least, m_what, std::to_string(count), format("at least %zu", least));
	}

	std::string const &m_what;
	std::istringstream &m_words;
	std::span<TTrack *const> m_tracks;
	double m_length;
	trace::result const &m_line;
};

void expect_laid(std::string const &What, std::istringstream &Words, std::span<TTrack *const> const Tracks, double const Length, std::optional<trace::result> const &Traced)
{
	std::string which;
	Words >> which;
	if (Traced.has_value())
		laid_expectation{What, Words, Tracks, Length, *Traced}.check(which);
	else
		expectation(false, What, "no line traced laid", "one");
}

// 0 or 1 wanted
void expect_flag(std::string const &What, std::istringstream &Words, bool const Got)
{
	int wanted{0};
	Words >> wanted;
	if (false == malformed(What, Words))
		expectation(Got == (wanted != 0), What, Got ? "1" : "0", wanted != 0 ? "1" : "0");
}

// the number wanted
void expect_count(std::string const &What, std::istringstream &Words, std::size_t const Got)
{
	std::size_t wanted{0};
	Words >> wanted;
	if (false == malformed(What, Words))
		expectation(Got == wanted, What, std::to_string(Got), std::to_string(wanted));
}

// how far out from its own line the parts of a rail between its cuts are laid at most, as its wing rails are
double farthest_out(track_rails::rail_plan const &Plan)
{
	auto farthest{0.0};
	for (auto const &cut : Plan.cuts)
		for (auto const *line : {&cut.ending.offsets, &cut.starting.offsets})
			for (auto const &knot : *line)
				farthest = std::max(farthest, knot.y);
	return farthest;
}

// the wing rails of all the tracks end as wing rails: none is laid farther out from its own rail than given
void expect_wings(std::string const &What, std::istringstream &Words)
{
	double most{0.0};
	Words >> most;
	if (malformed(What, Words))
		return;
	auto farthest{0.0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || false == track_rails::cut_rails(*track))
			continue;
		for (auto const &path : track->plan_rails(true).plans)
			for (auto const &plan : path)
				farthest = std::max(farthest, farthest_out(plan));
	}
	expectation(farthest > 0.0 && farthest <= most, What, format("%.3f", farthest), format("above 0, at most %.3f", most));
}

} // namespace

editor_mode::selftest_result editor_mode::selftest_expect(std::string const &command, std::istringstream &words)
{
	if (command == "mark")
	{
		std::string label;
		words >> label;
		auto const end{read_end(words)};
		if (failed_end("mark " + label, end))
			return selftest_result::handled;
		auto const height{editor_track::point_position(*end.track, end.point).y};
		m_selftest.marks[label] = height;
		WriteLog(format("SELFTEST mark %s: %.4f m", label.c_str(), height));
		return selftest_result::handled;
	}
	if (command != "expect")
		return selftest_result::unhandled;
	// what is expected as the script says it, for the log
	auto what{words.str()};
	what.erase(0, std::min(what.size(), what.find("expect") + 6));
	what.erase(0, std::min(what.size(), what.find_first_not_of(' ')));
	std::string kind;
	words >> kind;
	selftest_check(kind, what, words);
	return selftest_result::handled;
}

// an expectation of a script against the state of the editor
class editor_mode::selftest_expectation
{
  public:
	selftest_expectation(editor_mode const &Mode, std::string const &What, std::istringstream &Words) : m_mode{Mode}, m_what{What}, m_words{Words} {}

	// each: whether it knows the kind

	// the tracks and what's kept of them
	bool on_tracks(std::string_view const Kind) const
	{
		if (Kind == "cant")
			expect_cant(m_what, m_words, &editor_mode::cant_of_roll);
		else if (Kind == "joint")
			expect_joint(m_what, m_words, &editor_mode::cant_of_roll);
		else if (Kind == "wings")
			expect_wings(m_what, m_words);
		else if (Kind == "records")
			expect_records(m_what, m_words);
		else if (Kind == "shaped")
			expect_shaped(m_what, m_words);
		else if (Kind == "speed" || Kind == "gauge")
			expect_track_value(m_what, Kind, m_words);
		else if (Kind == "track")
			expect_track(m_what, m_words);
		else if (Kind == "route")
			expect_route(m_what, m_words, m_mode.m_route.chain.tracks);
		else if (Kind == "topview")
			expect_topview(m_what, m_words);
		else if (Kind == "plan")
			expect_plan(m_what, m_words, m_mode.route_departure(), m_mode.m_route.unlike);
		else if (Kind == "norms")
			expect_norm(m_what, m_words, m_mode.laying_norms());
		else if (Kind == "height" || Kind == "lift")
			expect_height(m_what, Kind, m_words, m_mode.m_selftest.marks);
		else if (Kind == "includes")
			expect_includes(m_what, m_words);
		else if (Kind == "file")
			expect_file(m_what, m_words);
		else if (Kind == "status")
			expect_status(m_what, m_words, m_mode.m_switch.status);
		else if (Kind == "findings")
			expect_findings(m_what, m_words, m_mode.m_norms.results());
		// the steps Ctrl+Z takes back, the ones made together counted once
		else if (Kind == "steps")
			expect_count(m_what, m_words, static_cast<std::size_t>(std::ranges::count_if(m_mode.m_history, [](EditorSnapshot const &Step) { return false == Step.joined; })));
		else
			return false;
		return true;
	}

	// the lay tool
	bool on_laying(std::string_view const Kind) const
	{
		auto const &lay{m_mode.m_lay};
		if (Kind == "laid")
			expect_laid(m_what, m_words, lay.laid.tracks, lay.laid.length, lay.laid.traced);
		else if (Kind == "station")
			station();
		else if (Kind == "laykeys")
			keys();
		else if (Kind == "laycontinue")
			expect_flag(m_what, m_words, lay.continuing);
		// the line waits for the terrain under its points to be laid
		else if (Kind == "laywait")
			expect_flag(m_what, m_words, m_mode.lay_waiting());
		else if (Kind == "layheights")
			heights();
		else if (Kind == "photosnap")
			photo_snapped();
		else if (Kind == "photofollow")
			photo_followed();
		else if (Kind == "layguessed")
			guessed();
		else
			return false;
		return true;
	}

  private:
	// expect station <what> ...: the station the lay tool traced last on the photo: turnouts <count> (the switches laid with the line),
	// turnout <0|1> <type> (the one it starts with, or ends with, of the template, _ for spaces), moved <0|1> <m> <tolerance> (by the
	// norms of the head), crossover <0|1>, alongside <spacing> <tolerance> (the run alongside a track: the spacing laid, the tracks off it
	// by no more than the tolerance), free <count> (the free ends of the tracks of the line), status <text> (the status of the lay tool
	// holds it), shown <turnouts|crossover|alongside|refused> <count|0|1> (of the line shown while the points are clicked)
	void station() const
	{
		std::string which;
		m_words >> which;
		auto const &laid{m_mode.m_lay.laid};
		if (which == "turnouts")
			expect_count(m_what, m_words, laid.turnouts.size());
		else if (which == "turnout")
			turnout_type();
		else if (which == "moved")
			turnout_moved();
		else if (which == "crossover")
			expect_flag(m_what, m_words, laid.crossover);
		else if (which == "alongside")
			alongside();
		else if (which == "free")
			expect_count(m_what, m_words, static_cast<std::size_t>(std::ranges::count(laid.tracks, nullptr, &TTrack::trPrev) + std::ranges::count(laid.tracks, nullptr, &TTrack::trNext)));
		else if (which == "status")
			expect_status(m_what, m_words, m_mode.m_lay.status);
		else if (which == "shown")
			station_shown();
		else
			expectation(false, m_what, "no expectation station " + which, "turnouts, turnout, moved, crossover, alongside, free, status or shown");
	}
	// the turnout the station laid starts with, 0, or ends with, 1; where there's none, that is told
	traced_turnout const *turnout_at(int const Index) const
	{
		if (auto const &station{m_mode.m_lay.laid.station}; station.has_value())
		{
			if (Index == 0 && station->start.has_value())
				return &*station->start;
			if (Index == 1 && station->end.has_value())
				return &*station->end;
		}
		expectation(false, m_what, "no such turnout", format("turnout %d", Index));
		return nullptr;
	}
	void turnout_type() const
	{
		int index{0};
		std::string type;
		m_words >> index >> type;
		std::ranges::replace(type, '_', ' ');
		if (malformed(m_what, m_words))
			return;
		auto const *turnout{turnout_at(index)};
		if (turnout == nullptr)
			return;
		auto const &title{m_mode.m_switch.templates[turnout->shape].title()};
		expectation(title == type, m_what, title, type);
	}
	void turnout_moved() const
	{
		int index{0};
		double moved{0.0};
		double tolerance{0.0};
		m_words >> index >> moved >> tolerance;
		if (malformed(m_what, m_words))
			return;
		if (auto const *turnout{turnout_at(index)}; turnout != nullptr)
			expect_near(m_what, std::abs(turnout->moved), moved, tolerance);
	}
	void alongside() const
	{
		double spacing{0.0};
		double tolerance{0.0};
		m_words >> spacing >> tolerance;
		if (malformed(m_what, m_words))
			return;
		auto const &laid{m_mode.m_lay.laid};
		if (false == laid.station.has_value() || false == laid.station->alongside.has_value())
		{
			expectation(false, m_what, "no run alongside a track", format("one %.2f m away", spacing));
			return;
		}
		auto const &run{*laid.station->alongside};
		auto const &points{laid.station->points};
		// the tracks laid along the run, at their ends and in their middles, off the spacing: between its second point and the one before
		// its last, its first and its last may be where the curves before and after it begin within the noise of the clicks
		auto const inner{run.last - run.first >= 3 ? std::size_t{1} : std::size_t{0}};
		auto const from{trace_station::abreast_of(run.axis, geometry::plan_of(points[run.first + inner])).along};
		auto const to{trace_station::abreast_of(run.axis, geometry::plan_of(points[run.last - inner])).along};
		double worst{0.0};
		std::size_t measured{0};
		for (auto const *track : laid.tracks)
			for (auto const t : {0.0, 0.5, 1.0})
			{
				auto const at{trace_station::abreast_of(run.axis, geometry::plan_of(geometry::bezier{track->m_paths.front()}.point(t)))};
				if (false == at.found || at.along < std::min(from, to) || at.along > std::max(from, to))
					continue;
				worst = std::max(worst, std::abs(std::abs(at.lateral) - std::abs(run.spacing)));
				++measured;
			}
		expectation(std::abs(std::abs(run.spacing) - spacing) < 1e-6 && measured > 0 && worst <= tolerance, m_what, format("%.2f m, the tracks off it by up to %.4f m (%zu points)", std::abs(run.spacing), worst, measured),
		            format("%.2f m, the tracks off it by up to %.4f m", spacing, tolerance));
	}
	void station_shown() const
	{
		std::string part;
		std::size_t wanted{0};
		m_words >> part >> wanted;
		auto const &shown{m_mode.m_lay.station};
		std::size_t got{0};
		if (part == "turnouts")
			got = (shown.start.has_value() ? 1 : 0) + (shown.end.has_value() ? 1 : 0);
		else if (part == "crossover")
			got = shown.crossover ? 1 : 0;
		else if (part == "alongside")
			got = shown.alongside.has_value() ? 1 : 0;
		else if (part == "refused")
			got = shown.refusal.empty() ? 0 : 1;
		if (false == malformed(m_what, m_words))
			expectation(got == wanted, m_what, shown.refusal.empty() ? std::to_string(got) : std::format("{} ({})", got, shown.refusal), std::to_string(wanted));
	}

	// the shapes switched with Tab and the lines laid with Enter since the start
	void keys() const
	{
		auto const &lay{m_mode.m_lay};
		int tabs{0};
		int enters{0};
		m_words >> tabs >> enters;
		if (false == malformed(m_what, m_words))
			expectation(lay.tabs == tabs && lay.enters == enters, m_what, format("%d Tab, %d Enter", lay.tabs, lay.enters), format("%d Tab, %d Enter", tabs, enters));
	}
	// the heights the line is laid at now: fitted to the ground, through the points clicked, level
	void heights() const
	{
		static std::array<char const *, 3> constexpr names{"fitted", "points", "level"};
		std::string wanted;
		m_words >> wanted;
		if (malformed(m_what, m_words))
			return;
		auto const *now{names[static_cast<std::size_t>(std::clamp(static_cast<int>(m_mode.lay_heights_now()), 0, 2))]};
		expectation(wanted == now, m_what, now, wanted);
	}
	// the cursor of the laying traced on the photo snapped onto the axis of a track seen on it: where, within the tolerance; or none
	void photo_snapped() const
	{
		std::string first;
		m_words >> first;
		auto const &photo{m_mode.m_lay.photo};
		if (first == "none")
		{
			if (false == malformed(m_what, m_words))
				expectation(false == photo.has_value(), m_what, photo.has_value() ? format("snapped to %.3f %.3f", photo->point.x, photo->point.y) : std::string{"none"}, "none");
			return;
		}
		double x{0.0};
		double z{0.0};
		double tolerance{0.0};
		try
		{
			x = std::stod(first);
		}
		catch (std::invalid_argument const &) // not a number
		{
			m_words.setstate(std::ios::failbit);
		}
		catch (std::out_of_range const &) // one too large
		{
			m_words.setstate(std::ios::failbit);
		}
		m_words >> z >> tolerance;
		if (malformed(m_what, m_words))
			return;
		auto const off{photo.has_value() ? glm::distance(photo->point, glm::dvec2{x, z}) : -1.0};
		expectation(photo.has_value() && off <= tolerance, m_what, photo.has_value() ? format("%.3f %.3f (%.3f m off)", photo->point.x, photo->point.y, off) : std::string{"none"},
		            format("%.3f %.3f +- %.3f", x, z, tolerance));
	}
	// the run along the photo made last (Space): why it ended, how long it is, the points it added; or how many runs there are
	void photo_followed() const
	{
		std::string which;
		m_words >> which;
		auto const &runs{m_mode.m_lay.photo_runs};
		if (which == "runs")
			expect_count(m_what, m_words, runs.size());
		else if (runs.empty())
			expectation(false, m_what, "no run along the photo", "one");
		else if (which == "end")
			photo_run_end(static_cast<int>(runs.back().ending));
		else if (which == "length")
		{
			double wanted{0.0};
			double tolerance{0.0};
			m_words >> wanted >> tolerance;
			if (false == malformed(m_what, m_words))
				expect_near(m_what, runs.back().length, wanted, tolerance);
		}
		else if (which == "clicks")
		{
			std::size_t least{0};
			m_words >> least;
			if (false == malformed(m_what, m_words))
				expectation(runs.back().count >= least, m_what, std::to_string(runs.back().count), format("at least %zu", least));
		}
		else
			expectation(false, m_what, "no photofollow " + which, "runs, end, length or clicks");
	}
	void photo_run_end(int const Ending) const
	{
		static std::array<char const *, 5> constexpr endings{"lost", "laid", "edge", "closed", "stopped"};
		std::string wanted;
		m_words >> wanted;
		if (malformed(m_what, m_words))
			return;
		auto const *got{endings[static_cast<std::size_t>(std::clamp(Ending, 0, 4))]};
		expectation(wanted == got, m_what, got, wanted);
	}
	// the points clicked whose height is a guess, no ground under them yet
	void guessed() const
	{
		auto const &lay{m_mode.m_lay};
		std::size_t wanted{0};
		m_words >> wanted;
		if (malformed(m_what, m_words))
			return;
		auto const count{click_heights::guessed_count(lay.heights)};
		expectation(count == wanted, m_what, format("%zu of %zu", count, lay.points.size()), std::to_string(wanted));
	}

	editor_mode const &m_mode;
	std::string const &m_what; // what is expected as the script says it, for the log
	std::istringstream &m_words;
};

void editor_mode::selftest_check(std::string const &kind, std::string const &what, std::istringstream &words)
{
	if (selftest_expectation const expected{*this, what, words}; expected.on_tracks(kind) || expected.on_laying(kind))
		return;
	shown_state shown{m_switch.status, ui()->refusal_shown(), ui()->status_line(), m_lay.mouse,
	                  {{"grow", terrainModel->GrowsWhileLaying()},
	                   {"area", terrainModel->IsAreaOn()},
	                   {"prompt", terrainModel->IsOffering()},
	                   {"loading", terrainModel->IsOfferLoading()},
	                   {"question", ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)}},
	                  {{"on", m_orthophoto.enabled()}, {"chosen", m_orthophoto_chosen}, {"zoom4k", m_orthophoto.zoom_hires()}, {"tracksover", m_track_lines_drawn > 0}},
	                  tool_name(ui()->mode()),
	                  {{"shortcuts", m_shortcuts_open}, {"settings", m_settings_open}, {"weather", m_environment_open}, {"orthophoto", external_data_open()}}, std::nullopt,
	                  shown_lay_panel(), shown_switch_panel()};
	if (m_node != nullptr)
		shown.selected = m_node->location();
	if (false == expect_shown(kind, what, words, shown))
		expectation(false, what, "no expectation " + kind,
		            "cant, joint, records, shaped, speed, gauge, track, route, norms, findings, height, lift, includes, status, statuslacks, refusal, statusline, laycursor, terrain, tool, window, "
		            "selected, laypanel, switchpanel, steps, laid, laykeys, laycontinue, laywait, layguessed, layheights or photosnap");
}

std::string editor_mode::shown_lay_panel() const
{
	static std::array<char const *, 4> constexpr states{"ready", "clicking", "laid", "extending"};
	auto const panel{lay_panel_state()};
	// the settings are shown before the first point and after the line is laid, folded to their line while the points are clicked
	auto const shown{panel == lay_state::ready || panel == lay_state::laid || m_lay.settings_open};
	return std::string{states[static_cast<std::size_t>(panel)]} + (shown ? " shown" : " folded");
}

std::string editor_mode::shown_switch_panel() const
{
	if (m_switch.placing)
		return "dragging";
	auto const *track{selected_track()};
	if (track == nullptr || track->eType != tt_Switch)
		return "ready";
	return just_laid(track) ? "placed" : "selected";
}
