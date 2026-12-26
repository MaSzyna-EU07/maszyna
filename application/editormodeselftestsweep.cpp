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
#include "editor/editorSettings.hpp"
#include "application/editoruilayer.h"

#include "simulation/simulation.h"
#include "scene/scenelayers.h"
#include "utilities/Logs.h"
#include "world/Track.h"
#include "model/Model3d.h"
#include "world/Sweep.h"
#include <algorithm>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorSpeed.hpp"

#include <cstdint>
#include <cstdlib>
#include <format>
#include <map>
#include <sstream>
#include <string_view>
#include <utility>

namespace
{

// the place across the model put on the line, as the settings of the sweep number it
int sweep_side_of(std::string_view const Side)
{
	if (Side == "near")
		return 1;
	if (Side == "far")
		return 2;
	return Side == "centre" ? 3 : 0;
}

// the place up the model put on the line
int sweep_height_of(std::string_view const Top)
{
	if (Top == "bottom")
		return 1;
	if (Top == "top")
		return 2;
	return Top == "edge" ? 3 : 0;
}

// one copy as long as the original, the whole stretch, or the length given
int sweep_length_of(std::string_view const Length)
{
	if (Length == "original")
		return 0;
	return Length == "all" ? 2 : 1;
}

// the point of <x>,<y>,<z>
glm::dvec3 bend_point_of(std::string Text)
{
	std::ranges::replace(Text, ',', ' ');
	std::istringstream numbers(Text);
	glm::dvec3 result{0.0};
	numbers >> result.x >> result.y >> result.z;
	return result;
}

// the place of the name on the list of them
int bend_index_of(std::string const &Text, std::vector<std::string> const &Names)
{
	return static_cast<int>(std::ranges::find(Names, Text) - Names.begin());
}

char const *track_presence(TTrack const *Track)
{
	if (Track == nullptr)
		return "none";
	return Track->m_editorremoved ? "removed" : "present";
}

} // namespace

void editor_mode::selftest_sweep_make(std::istringstream &words)
{
	auto values{selftest_values(words)};
	auto &tool{m_sweep};
	auto const get = [&values](char const *Key, std::string const &Default) { auto const found{values.find(Key)}; return found != values.end() ? found->second : Default; };
	tool.edited = nullptr;
	tool.curve_for = nullptr;
	*std::format_to_n(tool.model.data(), tool.model.size() - 1, "{}", get("model", "")).out = '\0';
	tool.parameters.clear();
	std::stringstream parameters(get("params", ""));
	std::string parameter;
	while (std::getline(parameters, parameter, ','))
	{
		tool.parameters.emplace_back();
		*std::format_to_n(tool.parameters.back().data(), static_cast<std::ptrdiff_t>(tool.parameters.back().size()) - 1, "{}", parameter).out = '\0';
	}
	tool.parameters_for = tool.model.data();
	auto &settings{tool.settings};
	settings.lateral = std::stod(get("lateral", "0"));
	settings.height = std::stod(get("height", "0"));
	settings.side_anchor = sweep_side_of(get("side", "origin"));
	settings.height_anchor = sweep_height_of(get("top", "origin"));
	settings.bend = get("mode", "bend") != "repeat";
	settings.step = std::stod(get("step", "0"));
	settings.widen = get("widen", "0") == "1";
	settings.platform = get("platform", "0") == "1";
	settings.face = get("face", "1") == "1";
	settings.tilt = get("tilt", "0") == "1";
	settings.from = std::stod(get("from", "0"));
	settings.to = std::stod(get("to", "-1"));
	auto const length{get("length", "all")};
	tool.length_mode = sweep_length_of(length);
	if (tool.length_mode == 1)
		tool.length = std::stod(length);
	if (values.contains("edge"))
		EditorSettings.platform_edge(std::stod(values["edge"]));
	tool.measured.clear();
	tool.open = true;
	sweep_curve();
	sweep_measure();
	if (values.contains("widen"))
		settings.widen = get("widen", "0") == "1";
	if (values.contains("platform"))
		settings.platform = get("platform", "0") == "1";
	if (get("create", "1") == "1")
	{
		sweep_create();
		WriteLog("SELFTEST sweep: " + tool.status);
	}
}

void editor_mode::selftest_sweep_drag(std::istringstream &words)
{
	glm::dvec3 from{0.0};
	glm::dvec3 to{0.0};
	words >> from.x >> from.z >> to.x >> to.z;
	m_sweep.open = true;
	if (false == sweep_press_at(from, false))
	{
		WriteLog("SELFTEST drag: the press wasn't taken");
		return;
	}
	sweep_drag_at(to);
	sweep_release();
	WriteLog("SELFTEST drag: " + m_sweep.status);
}

void editor_mode::selftest_spread(std::istringstream &words)
{
	std::string name;
	words >> name >> m_spread.stop >> m_spread.reach;
	if (auto *track{simulation::Paths.find(name)})
	{
		std::string names;
		for (auto const *other : track_spread_from(*track))
			names += ' ' + other->name();
		WriteLog("SELFTEST spread " + name + ":" + names + " | prev " + (track->trPrev ? track->trPrev->name() : std::string{"-"}) + " next " + (track->trNext ? track->trNext->name() : std::string{"-"}));
	}
}

void editor_mode::selftest_turntable(std::istringstream &words)
{
	glm::dvec3 centre{0.0};
	double yaw{0.0};
	words >> centre.x >> centre.y >> centre.z >> yaw;
	turntable_place(centre, yaw);
	for (double angle; words >> angle;)
	{
		m_turntable.heading = m_turntable.table_yaw + angle;
		m_turntable.exit_length = 10.0;
		track_intent intent;
		intent.what = track_intent::kind::turntable_exit;
		turntable_press(intent);
	}
	WriteLog("SELFTEST turntable: " + (m_turntable.error.empty() ? m_turntable.status : m_turntable.error));
}

// the selected model bent along the track, with the reference point given
void editor_mode::selftest_bend_new(selftest_value_map &values, int const along, int const side, int const height, glm::dvec3 const &point)
{
	auto &tool{m_bend};
	tool.edited = nullptr;
	tool.along_anchor = along;
	tool.side_anchor = side;
	tool.height_anchor = height;
	tool.point = point;
	tool.axis = values.contains("axis") ? bend_index_of(values["axis"], {"auto", "z", "x"}) : 0;
	tool.turned = values["turned"] == "1";
	bend_source source;
	if (false == bend_source_of_selection(source))
	{
		std::string reason;
		auto const editable{m_node != nullptr && scene::Layers.editable(m_node, &reason)};
		WriteLog(format("SELFTEST bend: nothing to bend (node %p template %d editable %d %s, instance %d)", static_cast<void *>(m_node), m_node != nullptr && m_node->from_template() ? 1 : 0, editable ? 1 : 0, reason.c_str(), static_cast<int>(m_instance)));
		return;
	}
	tool.tracks_for = nullptr;
	bend_find_tracks(glm::dvec3(source.transform[3]), source.model != nullptr ? static_cast<void const *>(source.model) : reinterpret_cast<void const *>(static_cast<std::uintptr_t>(source.instance)));
	tool.track = values.contains("track") ? std::stoi(values["track"]) : 0;
	if (values.contains("pick"))
		bend_pick(bend_point_of(values["pick"]));
	if (tool.tracks.empty())
	{
		WriteLog("SELFTEST bend: no track nearby");
		return;
	}
	if (tool.track < 0 || std::cmp_greater_equal(tool.track, tool.tracks.size()))
	{
		WriteLog(format("SELFTEST bend: no track %d, there are %zu nearby", tool.track, tool.tracks.size()));
		tool.track = 0;
		return;
	}
	sweep_node::state state;
	std::vector<TTrack *> tracks;
	bend_definition(source, *tool.tracks[tool.track].first, state, tracks);
	WriteLog(format("SELFTEST bend: track %s, %zu paths, anchor before %.3f %.3f %.3f, lateral %.3f height %.3f from %.3f to %.3f, axis %s flip %d; %s", tool.tracks[tool.track].first->name().c_str(), tracks.size(),
	                tool.marker.x, tool.marker.y, tool.marker.z, state.lateral, state.height, state.from, state.to, state.along_x ? "x" : "z", state.flip ? 1 : 0, tool.status.c_str()));
	if (values["go"] == "1")
	{
		bend_selection();
		WriteLog("SELFTEST bend: " + tool.status);
	}
}

// the bent model being edited, changed as its panel changes it
void editor_mode::selftest_bend_set(sweep_node const &sweep, selftest_value_map &values, int const along, int const side, int const height, glm::dvec3 const &point)
{
	auto &tool{m_bend};
	auto state{sweep.definition()};
	tool.along_anchor = along;
	if (side != tool.side_anchor || height != tool.height_anchor || point != tool.point)
	{
		tool.side_anchor = side;
		tool.height_anchor = height;
		tool.point = point;
		bend_reanchor(state, side, height, point);
	}
	// first: it takes the shape anew, the values given go on top of that
	if (values.contains("pick"))
	{
		bend_pick(bend_point_of(values["pick"]));
		state = sweep.definition();
	}
	if (values.contains("lateral"))
		state.lateral = std::stod(values["lateral"]);
	if (values.contains("up"))
		state.height = std::stod(values["up"]);
	if (values.contains("widen"))
		state.widen = values["widen"] == "1";
	if (values.contains("length"))
	{
		bend_stretch(sweep, bend_fixed(sweep, state.point), std::stod(values["length"]), state.point, state);
	}
	bend_edit(state);
	WriteLog("SELFTEST bendset done");
}

void editor_mode::selftest_bend(std::string_view const command, std::istringstream &words)
{
	auto values{selftest_values(words)};
	auto const &tool{m_bend};
	auto const along{values.contains("along") ? bend_index_of(values["along"], {"start", "origin", "middle", "end", "point"}) : tool.along_anchor};
	auto const side{values.contains("side") ? bend_index_of(values["side"], {"origin", "near", "far", "middle", "point"}) : tool.side_anchor};
	auto const height{values.contains("height") ? bend_index_of(values["height"], {"origin", "bottom", "top", "edge", "point"}) : tool.height_anchor};
	auto const point{values.contains("point") ? bend_point_of(values["point"]) : tool.point};
	if (command == "bend")
		selftest_bend_new(values, along, side, height, point);
	else if (auto const *sweep{tool.edited})
		selftest_bend_set(*sweep, values, along, side, height, point);
}

void editor_mode::selftest_bend_probe() const
{
	auto const *sweep{m_bend.edited};
	if (sweep == nullptr)
	{
		WriteLog("SELFTEST bendprobe: nothing bent");
		return;
	}
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 shift;
	sweep->bounds(low, high, shift);
	auto const &state{sweep->definition()};
	auto const marker{bend_marker(*sweep)};
	glm::dvec3 boxlow{std::numeric_limits<double>::max()};
	glm::dvec3 boxhigh{-std::numeric_limits<double>::max()};
	std::size_t vertices{0};
	for (auto const &shape : sweep->create_shapes())
		for (auto const &vertex : shape.data().vertices)
		{
			boxlow = glm::min(boxlow, vertex.position);
			boxhigh = glm::max(boxhigh, vertex.position);
			++vertices;
		}
	WriteLog(format("SELFTEST bendprobe %s: stations %.3f - %.3f, along the reference line %.3f m, model %.3f m, lateral %.3f height %.3f anchors %d/%d point %.3f %.3f %.3f, marker %.3f %.3f %.3f, box %.2f %.2f %.2f - %.2f %.2f %.2f, %zu vertices, removed %d",
	                sweep->name().c_str(), sweep->start(), sweep->end(), sweep->distance_at(sweep->end()) - sweep->distance_at(sweep->start()), high.x - low.x, state.lateral, state.height, state.side_anchor, state.height_anchor, state.point.x,
	                state.point.y, state.point.z, marker.x, marker.y, marker.z, boxlow.x, boxlow.y, boxlow.z, boxhigh.x, boxhigh.y, boxhigh.z, vertices, sweep->m_editorremoved ? 1 : 0));
}

void editor_mode::selftest_lineside(std::istringstream &words)
{
	std::string tab;
	words >> tab;
	show_track_tab(tab == "parallel" ? track_tab::parallel : track_tab::lineside);
	if (tab == "vehicle")
		m_vehicle.tab().expand = true;
	else if (tab == "hekto")
		m_hekto.tab().expand = true;
	else if (tab == "fouling")
		m_fouling.tab().expand = true;
	else
		m_parallel.tab().expand = true;
}

editor_mode::selftest_result editor_mode::selftest_sweep(std::string_view const command, std::istringstream &words)
{
	using enum editor_selftest_result;
	if (command == "sweep")
	{
		selftest_sweep_make(words);
		return handled;
	}
	if (command == "drag")
	{
		selftest_sweep_drag(words);
		return handled;
	}
	if (command == "spread")
	{
		selftest_spread(words);
		return handled;
	}
	if (command == "turntable")
	{
		selftest_turntable(words);
		return handled;
	}
	if (command == "bend" || command == "bendset")
	{
		selftest_bend(command, words);
		return handled;
	}
	if (command == "bendretrack" ||command == "bendend" || command == "bendslide")
	{
		WriteLog("SELFTEST " + std::string{command} + ": " + bend_selftest(std::string{command}, words));
		return handled;
	}
	if (command == "bendprobe")
	{
		selftest_bend_probe();
		return handled;
	}
	if (command == "lineside")
	{
		selftest_lineside(words);
		return handled;
	}
	if (command == "bendpanel")
	{
		ui()->expand_bend();
		return handled;
	}
	if (command == "ttincludes")
	{
		std::string name;
		words >> name;
		auto const *track{simulation::Paths.find(name)};
		WriteLog(format("SELFTEST ttincludes %s: track %s, includes %d", name.c_str(), track_presence(track),
		                track != nullptr ? static_cast<int>(turntable_includes(*track).size()) : -1));
		return handled;
	}
	if (command == "checkspans")
	{
		WriteLog("SELFTEST spans: " + scene::Layers.check_sources());
		return handled;
	}
	return unhandled;
}
