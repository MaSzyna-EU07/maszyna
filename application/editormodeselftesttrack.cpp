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
#include "editor/editorGeometry.hpp"
#include "application/application.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"

#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "scene/scenelayers.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/MemCell.h"
#include "world/Event.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "world/Sweep.h"
#include "input/keyboardinput.h"
#include "launcher/textures_scanner.h"
#include <format>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "scene/sceneterrain.h"
#include "editor/editorSpeed.hpp"
#include "application/editormodeselftestmeasure.h"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include "application/editormodeselftest.h"

namespace
{

void profileOfSweep(std::istringstream &words)
{
	std::string name;
	double station{0.0};
	words >> name >> station;
	auto const *sweep{simulation::Sweeps.find(name)};
	if (sweep == nullptr)
	{
		WriteLog("SELFTEST profile: no such sweep");
		return;
	}
	auto const columns{editor_selftest::sweepColumns(*sweep, station)};
	std::string text;
	for (auto const &[index, column] : columns)
		text += format(" [%.1f %.2f..%.2f]", index * 0.1, column.first, column.second);
	WriteLog(format("SELFTEST profile %s at %.0f m:", name.c_str(), station) + text);
}

void terrainFileCheck(std::istringstream &words)
{
	std::string name;
	words >> name;
	auto const textfile{Global.asCurrentSceneryPath + name + ".txtf"};
	auto const binaryfile{Global.asCurrentSceneryPath + name + ".btf"};
	auto const written{scene::terrain_file::prepare(textfile, binaryfile) == scene::terrain_file::state::binary};
	auto const kept{scene::terrain_file::extra(binaryfile)};
	WriteLog(format("SELFTEST btfcheck: binary %d, %zu bytes of the editor lines kept", written ? 1 : 0, kept.size()));
	std::istringstream lines{kept};
	std::string line;
	while (std::getline(lines, line))
		WriteLog("SELFTEST btf kept: " + line);
}

// how each template and model stands by the tracks: the distance from the axis, the height over the rail top, the turn
// against the path, as tab separated values for the descriptions of the templates
void writeTemplateUse(auto const &Candidates, std::string const &Usage)
{
	std::map<std::string, editor_selftest::TemplateUse, std::less<>> uses;
	for (auto const &candidate : Candidates)
		editor_selftest::addUse(uses, candidate.binding);
	std::ofstream out{Usage};
	out << "file\tkind\tgroup\tcount\toffsets\theights\tturns\n";
	auto const list = [](std::vector<double> const &Values) {
		std::string text;
		for (auto const value : Values)
			text += format("%s%.2f", text.empty() ? "" : ",", value);
		return text;
	};
	for (auto const &[file, entry] : uses)
		out << file << '\t' << entry.kind << '\t' << entry.group << '\t' << entry.offsets.size() << '\t' << list(entry.offsets) << '\t' << list(entry.heights) << '\t' << list(entry.turns) << '\n';
	WriteLog(format("SELFTEST infrascan: the use of %zu templates and models written to %s", uses.size(), Usage.c_str()));
}

void rollCheck(std::istringstream &words)
{
	// at each joint near the point the cant of the paths meeting, told along a common direction, and their heights
	glm::dvec3 point{0.0};
	double radius{100.0};
	words >> point.x >> point.z >> radius;
	auto const [joints, wrong]{editor_selftest::checkRolls(editor_selftest::pathEndsNear(point, radius))};
	WriteLog(format("SELFTEST rollcheck: %zu joints, %zu with the cant not matching", joints, wrong));
}

void freeEnds(std::istringstream &words)
{
	// the ends of the rail paths joined to nothing near the point, and how far the nearest other end is from each
	glm::dvec3 point{0.0};
	double radius{100.0};
	words >> point.x >> point.z >> radius;
	for (auto const &end : editor_track::free_ends(nullptr, 1, point, radius, {}))
	{
		auto const nearest{editor_selftest::nearestOtherEnd(end.track, end.position)};
		WriteLog(format("SELFTEST freeend %s at %.3f %.3f %.3f, nearest other end %.3f m away, %+.3f m higher", end.track->name().c_str(), end.position.x, end.position.y, end.position.z, nearest.distance, nearest.rise));
	}
}

void pathsNear(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	double radius{100.0};
	words >> point.x >> point.z >> radius;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			editor_selftest::logPathsNear(*track, point, radius);
}

// one alignment as kept, the curves as the plan has them against the elements laid
void logAlignment(std::size_t const Index, alignment_store::record const &Entry)
{
	WriteLog(format("SELFTEST alignment %zu in %s: km %.3f, %zu vertices, %zu elements, consistent %d, length %.3f, kept %.3f - %.3f, %zu clicks", Index, scene::Layers.layer(Entry.layer).name.c_str(), Entry.origin / 1000.0, Entry.design.vertices.size(), Entry.elements.size(), Entry.consistent ? 1 : 0, Entry.result.length,
	                Entry.from, Entry.kept_to(), Entry.clicks.size()));
	// the curves as the plan has them, against the elements laid
	for (std::size_t k = 0; k < Entry.design.vertices.size(); ++k)
	{
		auto const &vertex{Entry.design.vertices[k]};
		WriteLog(format("SELFTEST   vertex %zu designed R %.1f L %.1f / %.1f cant %.0f compound %d arcs %zu", k, vertex.radius, vertex.transition_in, vertex.transition_out, vertex.cant, vertex.compound ? 1 : 0, vertex.arcs.size()));
	}
	for (auto const &curve : Entry.result.curves)
		WriteLog(format("SELFTEST   planned curve %d R %.1f L %.1f / %.1f", curve.vertex, curve.radius, curve.transition_in, curve.transition_out));
	for (auto const &e : Entry.elements)
		WriteLog(format("SELFTEST   element %s vertex %d km %.3f L %.3f R %.3f -> %.3f cant %.1f", e.kind.c_str(), e.vertex, (Entry.origin + e.chainage) / 1000.0, e.length, e.radius_start, e.radius_end, e.cant));
}

} // namespace

void editor_mode::selftest_probe(std::istringstream &words) const
{
	// edge of the last laid model as it was made: its distance from the axis and the height of its top over the rail head
	std::string name;
	double step{20.0};
	words >> name >> step;
	if (name == "-")
		name.clear();
	auto const *sweep{name.empty() ? m_sweep.edited : simulation::Sweeps.find(name)};
	if (sweep == nullptr)
	{
		WriteLog("SELFTEST probe: nothing laid");
		return;
	}
	auto const &definition{sweep->definition()};
	auto const stretches{editor_selftest::sweepStretches(*sweep, step)};
	WriteLog(format("SELFTEST probe %s: %zu stretches with the model, %.1f - %.1f m of %.1f m", sweep->name().c_str(), stretches.size(), sweep->start(), sweep->end(), sweep->length()));
	for (auto const &[index, entry] : stretches)
	{
		auto const station{(index + 0.5) * step};
		if (station < sweep->start() || station > sweep->end())
			continue;
		auto const at{sweep->frame_at(station)};
		auto const head{0.18 + sweep_node::rail_head(at.roll, definition.lateral)};
		WriteLog(format("SELFTEST probe %s at %.0f m: edge %.3f m from the axis, its top %.3f m over the rail head (cant %.1f deg, gauge widening %.3f m, cant part %.3f m)", sweep->name().c_str(), station, entry.edge, entry.top() - head, at.roll,
		                at.widening[definition.lateral >= 0.0 ? 1 : 0], std::max(0.0, at.cant[definition.lateral >= 0.0 ? 1 : 0])));
	}
}

void editor_mode::selftest_tabs(std::istringstream &words)
{
	int tab{0};
	words >> tab;
	show_track_tab(track_tab::lineside);
	m_sweep.expand = tab == 0;
	m_hekto.tab().expand = tab == 1;
	m_fouling.tab().expand = tab == 2;
	m_parallel.tab().expand = tab == 3;
	m_vehicle.tab().expand = tab == 4;
}

void editor_mode::selftest_sweep_curve()
{
	sweep_curve();
	for (auto const &piece : m_sweep.curve)
	{
		auto const &a{piece.points[segment_data::point::start]};
		auto const &b{piece.points[segment_data::point::end]};
		WriteLog(format("SELFTEST curve piece %.1f %.1f -> %.1f %.1f", a.x, a.z, b.x, b.z));
	}
	if (false == m_sweep.outline.empty())
		WriteLog(format("SELFTEST curve outline %zu points, %.1f %.1f -> %.1f %.1f, %.1f m", m_sweep.outline.size(), m_sweep.outline.front().x, m_sweep.outline.front().z, m_sweep.outline.back().x, m_sweep.outline.back().z, m_sweep.curve_length));
}

editor_mode::selftest_result editor_mode::selftest_lay(std::istringstream &words)
{
	std::string name;
	std::string side;
	words >> name >> side;
	auto *track{simulation::Paths.find(name)};
	if (track == nullptr || track->m_paths.empty())
	{
		WriteLog("SELFTEST lay: no track " + name);
		return selftest_result::pause;
	}
	auto const &path{track->m_paths.front()};
	auto const atend{side == "end"};
	editor_track::snap_target start;
	start.track = track;
	start.point = {0, atend ? editor_track::point_kind::end : editor_track::point_kind::start};
	start.position = path.points[atend ? segment_data::point::end : segment_data::point::start];
	auto const &control{path.points[atend ? segment_data::point::control2 : segment_data::point::control1]};
	auto const &opposite{path.points[atend ? segment_data::point::start : segment_data::point::end]};
	start.direction = glm::normalize(control != glm::dvec3{} ? control : opposite - start.position);
	m_lay.points = {start.position};
	m_lay.start = start;
	for (glm::dvec3 point{0.0, start.position.y, 0.0}; words >> point.x >> point.z;)
		m_lay.points.push_back(point);
	lay_finish({});
	WriteLog("SELFTEST lay: " + m_lay.status);
	return selftest_result::handled;
}

void editor_mode::selftest_analyse(std::istringstream &words) const
{
	// analyse <name>, or analyse at x z: the plain track nearest the point
	std::string name;
	words >> name;
	auto *track{simulation::Paths.find(name)};
	if (glm::dvec3 point{0.0}; name == "at" && words >> point.x >> point.z)
	{
		if (auto *nearest{editor_selftest::nearestPlainTrack(point)}; nearest != nullptr)
			track = nearest;
		if (track != nullptr)
			name = track->name();
	}
	if (editor_track::curve curve; track != nullptr && editor_track::find_curve(*track, m_straights.tolerance, m_route.design.norms.gauge, curve))
	{
		std::string arcs;
		for (auto const &arc : curve.arcs)
			arcs += format(" R%.0f/%.1fdeg/after %.1fm", arc.radius, glm::degrees(arc.turn), arc.transition);
		WriteLog(format("SELFTEST analyse %s: R %.0f, compound %d, in %.1f m, out %.1f m, turn %.1f deg,", name.c_str(), curve.radius, curve.compound ? 1 : 0, curve.transition_in, curve.transition_out, glm::degrees(curve.turn)) + arcs);
		// the tracks it's of, the ends of each, to find where its transitions lie
		editor_track::chain chain;
		if (std::string error; curve.from != nullptr && curve.to != nullptr && editor_track::find_chain(curve.from, curve.to, chain, error))
			editor_selftest::logCurveTracks(chain);
	}
	else
		WriteLog("SELFTEST analyse " + name + ": no curve");
}

void editor_mode::selftest_route_open(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	int single{1};
	words >> point.x >> point.z >> single;
	auto *nearest{editor_selftest::nearestPlainTrack(point)};
	m_track_tab = track_tab::route;
	m_route.single = (single != 0);
	auto const loaded{nearest != nullptr && route_load(*nearest)};
	WriteLog(format("SELFTEST route: %s from %s, %zu paths, %.3f m, %zu vertices, %d from the design, km %.3f, departed %d by %.3f m, valid %d", loaded ? "loaded" : "failed", nearest != nullptr ? nearest->name().c_str() : "-",
	                m_route.chain.tracks.size(), m_route.chain.length, m_route.design.vertices.size(), m_route.designed, m_route.origin / 1000.0, m_route.departed, m_route.departure, m_route.result.valid ? 1 : 0));
	WriteLog("SELFTEST route status: " + m_route.status + " " + m_route.error);
	for (std::size_t i = 0; i < m_route.design.vertices.size(); ++i)
	{
		auto const &v{m_route.design.vertices[i]};
		auto text{format("SELFTEST route vertex %zu: at %.3f %.3f offset %.3f R %.3f L %.3f / %.3f cant %.1f compound %d share %.4f", i, v.position.x, v.position.y, v.offset, v.radius, v.transition_in, v.transition_out, v.cant, v.compound ? 1 : 0, v.share)};
		for (auto const &arc : v.arcs)
			text += format(" [R %.3f L %.3f share %.4f]", arc.radius, arc.transition, arc.share);
		WriteLog(text);
	}
	// the curves the design lays, going on from the curves of the tracks adjoining where they do, and its warnings
	WriteLog(format("SELFTEST route ends: start R %.1f turn %d curved %d, end R %.1f turn %d curved %d", m_route.design.start_radius, m_route.design.start_turn, m_route.design.start_curved ? 1 : 0, m_route.design.end_radius, m_route.design.end_turn, m_route.design.end_curved ? 1 : 0));
	for (auto const &curve : m_route.result.curves)
		WriteLog(format("SELFTEST route curve %d: R %.1f, L %.1f/%.1f, from R %.1f, into R %.1f", curve.vertex, curve.radius, curve.transition_in, curve.transition_out, curve.curvature_in > 0.0 ? 1.0 / curve.curvature_in : 0.0,
		                curve.curvature_out > 0.0 ? 1.0 / curve.curvature_out : 0.0));
	for (auto const &warning : m_route.result.warnings)
		WriteLog("SELFTEST route warning: " + warning);
}

void editor_mode::selftest_route_vertex(std::string_view const command, std::istringstream &words)
{
	int index{0};
	words >> index;
	if (index < 0 || index >= static_cast<int>(m_route.design.vertices.size()))
	{
		WriteLog(std::format("SELFTEST {}: no vertex {}", command, index));
		return;
	}
	auto &vertex{m_route.design.vertices[index]};
	if (command == "routevertex")
		words >> vertex.radius >> vertex.transition_in >> vertex.transition_out >> vertex.cant;
	else if (command == "routeshare")
		words >> vertex.share;
	else
	{
		alignment::compound_arc arc;
		words >> arc.radius >> arc.transition >> arc.share;
		vertex.compound = true;
		vertex.arcs.push_back(arc);
	}
	route_update();
	std::string errors;
	for (auto const &error : m_route.result.errors)
		errors += " " + error;
	WriteLog(format("SELFTEST %s: valid %d, %zu elements, extension %.3f / %.3f", std::string{command}.c_str(), m_route.result.valid ? 1 : 0, m_route.result.elements.size(), m_route.result.start_extension, m_route.result.end_extension) + errors);
}

void editor_mode::selftest_route_fit()
{
	// as the button fitting every curve to the points clicked, or to the old track where none are kept
	auto fitted{0};
	for (int i = 0; i < static_cast<int>(m_route.design.vertices.size()); ++i)
		fitted += route_hold_clicks(i) ? 1 : 0;
	route_update();
	route_measure_clicks();
	auto worst{0.0};
	for (auto const &state : m_route.click_states)
		if (false == state.corner && std::abs(state.offset) <= 3.0)
			worst = std::max(worst, std::abs(state.offset));
	WriteLog(format("SELFTEST routefit: %d of %zu curves fitted to %zu points (%s), at most %.3f m off them, valid %d", fitted, m_route.design.vertices.size(), route_kept_points().size(), m_route.clicks.empty() ? "old track" : "clicked", worst,
	                m_route.result.valid ? 1 : 0));
	for (auto const &v : m_route.design.vertices)
		WriteLog(format("SELFTEST routefit vertex: R %.3f L %.1f / %.1f cant %.1f", v.radius, v.transition_in, v.transition_out, v.cant));
}

void editor_mode::selftest_route_plain(std::istringstream &words)
{
	int index{0};
	double radius{1000.0};
	words >> index >> radius;
	if (index >= 0 && index < static_cast<int>(m_route.design.vertices.size()))
	{
		auto &vertex{m_route.design.vertices[index]};
		vertex.radius = radius;
		vertex.compound = false;
		vertex.share = 1.0;
		vertex.arcs.clear();
		route_update();
	}
	WriteLog(format("SELFTEST routeplain: valid %d", m_route.result.valid ? 1 : 0));
}

// points along the curves of the design as it is now, every Spacing metres from 20 m before the first curve to 20 m past the last,
// shifted across by up to Noise to and fro, as the trace takes them
void editor_mode::selftest_trace_sample(std::istringstream &words)
{
	double spacing{20.0};
	double noise{0.0};
	words >> spacing >> noise;
	route_trace_start();
	auto const &result{m_route.result};
	auto from{result.length};
	auto to{0.0};
	for (auto const &e : result.elements)
		if (e.kind != alignment::element_kind::straight)
		{
			from = std::min(from, e.chainage);
			to = std::max(to, e.chainage + e.length);
		}
	auto const first{std::max(0.0, from - 20.0)};
	for (int count = 0; first + count * spacing <= std::min(result.length, to + 20.0); ++count)
	{
		auto const station{alignment::evaluate(result, first + count * spacing)};
		glm::dvec3 const across{-station.direction.z, 0.0, station.direction.x};
		auto share{0.2};
		if (count % 3 == 0)
			share = 1.0;
		else if (count % 3 == 1)
			share = -0.6;
		auto const shift{noise * share};
		m_route.trace.points.push_back(station.position + glm::normalize(across) * shift);
	}
	auto const &middle{m_route.trace.points.empty() ? glm::dvec3{0.0} : m_route.trace.points[m_route.trace.points.size() / 2]};
	WriteLog(format("SELFTEST tracesample: %zu points over %.1f m, the middle one at %.3f %.3f", m_route.trace.points.size(), to - from, middle.x, middle.z));
}

void editor_mode::selftest_trace_change(std::string_view const command, std::istringstream &words)
{
	auto const started{std::chrono::steady_clock::now()};
	if (command == "traceradii")
	{
		words >> m_route.trace.radii;
		route_trace_fit();
	}
	else if (command == "traceundo")
	{
		if (false == m_route.trace.points.empty())
			m_route.trace.points.pop_back();
		route_trace_fit();
	}
	else
	{
		track_intent intent;
		words >> intent.position.x >> intent.position.z;
		intent.what = track_intent::kind::route_trace;
		intent.index = -1;
		track_press(intent);
	}
	auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count()};
	WriteLog(format("SELFTEST %s: %zu points, departure %.3f m, at most %.3f m, valid %d, %.0f ms", std::string{command}.c_str(), m_route.trace.points.size(), m_route.trace.rms, m_route.trace.worst, m_route.result.valid ? 1 : 0, took));
	for (std::size_t i = 0; i < m_route.design.vertices.size(); ++i)
	{
		auto const &v{m_route.design.vertices[i]};
		auto text{format("SELFTEST %s vertex %zu: R %.0f L %.1f / %.1f compound %d share %.3f", std::string{command}.c_str(), i, v.radius, v.transition_in, v.transition_out, v.compound ? 1 : 0, v.share)};
		for (auto const &arc : v.arcs)
			text += format(" [R %.0f L %.1f share %.3f]", arc.radius, arc.transition, arc.share);
		WriteLog(text);
	}
}

void editor_mode::selftest_trace_end(std::istringstream &words)
{
	int keep{1};
	words >> keep;
	route_trace_end(keep != 0);
	WriteLog(format("SELFTEST traceend: active %d, valid %d, ", m_route.trace.active ? 1 : 0, m_route.result.valid ? 1 : 0) + m_route.status + " " + m_route.error);
}

void editor_mode::selftest_route_origin(std::istringstream &words)
{
	double km{0.0};
	words >> km;
	m_route.origin = km * 1000.0;
}

void editor_mode::selftest_route_apply(std::string_view const command)
{
	if (command == "routeapply")
		route_apply();
	else
		route_take_stored(m_route.departed);
	WriteLog("SELFTEST " + std::string{command} + ": " + m_route.status + " " + m_route.error);
}

void editor_mode::selftest_route_gauge(std::istringstream &words)
{
	double gauge{1500.0};
	std::string name;
	words >> gauge >> name;
	auto *track{name.empty() ? nullptr : simulation::Paths.find(name)};
	if (false == name.empty() && (track == nullptr || track->m_editorremoved))
	{
		editor_selftest::fail();
		WriteLog("SELFTEST FAIL routegauge: no track " + name);
		return;
	}
	// the line of the track opened in the route tool, as a click on it with the tool does, unless it's in the line open already
	if (track != nullptr && std::ranges::find(m_route.chain.tracks, track) == m_route.chain.tracks.end())
	{
		m_track_tab = track_tab::route;
		m_route.single = false;
		route_load(*track);
	}
	// as the field of the rail axes distance among the norms of the route tool sets it
	m_route.design.norms.gauge = std::max(100.0, gauge);
	WriteLog(format("SELFTEST routegauge: %.0f mm, the line of %zu paths open", m_route.design.norms.gauge, m_route.chain.tracks.size()));
}

void editor_mode::selftest_track_cant(std::istringstream &words)
{
	std::string name;
	int index{0};
	std::array<float, 2> cants{0.0f, 0.0f};
	words >> name >> index >> cants[0] >> cants[1];
	auto *track{simulation::Paths.find(name)};
	std::string reason;
	if (track == nullptr || track->m_editorremoved || index < 0 || index >= static_cast<int>(track->m_paths.size()) || false == editor_track::can_edit_geometry(*track, reason))
	{
		editor_selftest::fail();
		WriteLog("SELFTEST FAIL trackcant: no path " + name + " " + std::to_string(index) + " to edit " + reason);
		return;
	}
	// as the field of the inspector takes it: the rolls of the path set, then the edit committed with the track as it was before
	auto const before{editor_track::capture(*track)};
	track->m_paths[index].rolls = {roll_of_cant(cants[0]), roll_of_cant(cants[1])};
	track_cant_commit(*track, before);
	WriteLog(format("SELFTEST trackcant %s %d: %.1f %.1f mm", name.c_str(), index, cant_of_roll(track->m_paths[index].rolls[0]), cant_of_roll(track->m_paths[index].rolls[1])));
}

void editor_mode::selftest_digitize_scenery(std::istringstream &words)
{
	// "digitizescenery write" digitizes, without the word only counts what it would do
	std::string mode;
	words >> mode;
	auto const text{digitize_scenery(mode == "write")};
	std::istringstream lines{text};
	std::string line;
	while (std::getline(lines, line))
		WriteLog("SELFTEST digitizescenery: " + line);
}

void editor_mode::selftest_digitize_all()
{
	digitize_all();
	WriteLog(format("SELFTEST digitizeall: %zu alignments", alignment_store::records().size()));
}

// where a plain track lies along the alignments
void editor_mode::selftest_log_aligned(TTrack &track) const
{
	auto const found{alignment_store::on_track(track)};
	std::string text{"SELFTEST   path " + track.name() + ": "};
	if (false == found.has_value())
	{
		auto const closest{alignment_store::at(geometry::bezier{track.m_paths.front()}.point(0.5), 1000.0)};
		text += closest.has_value() ? format("off the alignments, %.3f m from alignment %d", closest->offset, closest->record) : std::string{"off the alignments"};
	}
	else
	{
		auto const e{alignment_store::describe(alignment_store::records()[found->record].result.elements[found->element])};
		text += format("alignment %d element %d %s R %.3f -> %.3f, offset %.4f", found->record, found->element, e.kind.c_str(), e.radius_start, e.radius_end, found->offset);
	}
	if (editor_track::curve curve; editor_track::find_curve(track, m_straights.tolerance, m_route.design.norms.gauge, curve))
		text += format(" | curve R %.3f L %.3f / %.3f cant %.1f compound %d arcs %zu %s", curve.radius, curve.transition_in, curve.transition_out, curve.cant, curve.compound ? 1 : 0, curve.arcs.size(), curve.designed.has_value() ? "designed" : "recognized");
	WriteLog(text);
}

void editor_mode::selftest_alignments() const
{
	auto const &records{alignment_store::records()};
	for (std::size_t r = 0; r < records.size(); ++r)
		logAlignment(r, records[r]);
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.empty())
			continue;
		selftest_log_aligned(*track);
	}
}

void editor_mode::selftest_profile_model() const
{
	// the ground of the terrain model along the open route, and where the camera is
	auto const &state{m_profile};
	std::size_t known{0};
	double low{std::numeric_limits<double>::max()};
	double high{std::numeric_limits<double>::lowest()};
	for (std::size_t i = 0; i < state.model.size() && i < state.samples.size(); ++i)
		if (false == std::isnan(state.model[i]))
		{
			++known;
			low = std::min(low, state.samples[i].position.y - state.model[i]);
			high = std::max(high, state.samples[i].position.y - state.model[i]);
		}
	WriteLog(format("SELFTEST vprofilemodel: %zu of %zu samples known%s, the track %.2f..%.2f m from the model; view %.1f..%.1f, camera %.1f %.1f %.1f angle %.3f %.3f, ortho %d extent %.0f", known, state.samples.size(), state.model_waiting ? " (waiting)" : "", known > 0 ? low : 0.0, known > 0 ? high : 0.0,
	                state.view_from, state.view_to, Camera.Pos.x, Camera.Pos.y, Camera.Pos.z, Camera.Angle.x, Camera.Angle.y, Global.EditorOrtho ? 1 : 0, Global.EditorOrthoExtent));
}

void editor_mode::selftest_profile_zoom(std::istringstream &words)
{
	// the plot of the open profile from one chainage to another, the heights exaggerated as given (0: fitted)
	double from{0.0};
	double to{100.0};
	double exaggeration{0.0};
	words >> from >> to >> exaggeration;
	m_profile.view_from = from;
	m_profile.view_to = to;
	m_profile.exaggeration = static_cast<float>(exaggeration);
	std::string zones;
	for (auto const &zone : m_profile.context.switches)
		zones += format(" [%.1f..%.1f %s]", zone.from, zone.to, zone.name.c_str());
	std::string points;
	for (auto const &point : m_profile.line.points)
		points += format(" (%.1f %.3f R%.0f%s)", point.chainage, point.elevation, point.radius, point.joint ? " joint" : "");
	std::size_t kept{0};
	std::string nearby;
	for (auto const &entry : m_profiles)
	{
		++kept;
		if (false == m_profile.samples.empty() && glm::length(glm::dvec2{entry.start.x - m_profile.samples.front().position.x, entry.start.z - m_profile.samples.front().position.z}) < 50.0)
			nearby += format(" [%.1f m, start %.1f %.1f end %.1f %.1f]", entry.length, entry.start.x, entry.start.z, entry.end.x, entry.end.z);
	}
	WriteLog(format("SELFTEST vprofilezoom library %zu (loaded %d), route %.1f m from %.1f %.1f to %.1f %.1f; near:%s", kept, m_profiles_loaded ? 1 : 0, m_profile.route.length, m_profile.samples.front().position.x, m_profile.samples.front().position.z, m_profile.samples.back().position.x, m_profile.samples.back().position.z, nearby.c_str()));
	std::string issues;
	for (auto const &issue : m_profile.issues)
		issues += std::string{issue.error ? " | error: " : " | "} + issue.text;
	WriteLog(format("SELFTEST vprofilezoom %.1f..%.1f; departure of the track %.3f m; %s; zones%s; points%s%s", from, to, m_profile.departure, m_profile.status.c_str(), zones.c_str(), points.c_str(), issues.c_str()));
}

void editor_mode::selftest_profile_open(std::istringstream &words)
{
	std::string from;
	std::string to;
	words >> from >> to;
	auto *first{simulation::Paths.find(from)};
	auto *last{simulation::Paths.find(to)};
	if (first == nullptr || last == nullptr)
	{
		WriteLog("SELFTEST vprofile: no such paths");
		return;
	}
	m_profile.origin = 0.0;
	profile_open(first, last);
	WriteLog(format("SELFTEST vprofile: %zu spans, %.3f m, km of the start %.3f", m_profile.route.spans.size(), m_profile.route.length, m_profile.origin / 1000.0));
	for (auto const &zone : m_profile.context.switches)
		WriteLog(format("SELFTEST vprofile zone %.3f %.3f %s", zone.from, zone.to, zone.name.c_str()));
}

void editor_mode::selftest_tape(std::istringstream &words)
{
	// the measure between two points on the ground, as two clicks of the measuring tape take it
	std::vector<glm::dvec3> points;
	for (glm::dvec3 point{0.0, 5000.0, 0.0}; words >> point.x >> point.z;)
		points.push_back(point);
	std::vector<char> found;
	auto const heights{ground_heights(points, true, &found)};
	for (std::size_t i = 0; i < points.size(); ++i)
		points[i].y = found[i] != 0 ? heights[i] : 0.0;
	m_tape = {true, points, points.empty() ? glm::dvec3{0.0} : points.back()};
	auto readout{tape_readout()};
	std::ranges::replace(readout, '\n', '|');
	WriteLog("SELFTEST tape: " + readout);
	m_tape = {};
}

void editor_mode::selftest_track_colours(std::istringstream &words)
{
	int colouring{0};
	words >> colouring;
	m_track_colouring = static_cast<track_colouring>(std::clamp(colouring, 0, 3));
}

// the points of the grade line, its issues, and how far the track lies from it
void editor_mode::selftest_log_profile(std::string_view const command) const
{
	auto const &state{m_profile};
	std::string points;
	for (auto const &point : state.line.points)
		points += format(" (%.1f %.3f R%.0f%s%s)", point.chainage, point.elevation, point.radius, point.automatic ? "" : " fixed", point.joint ? " joint" : "");
	std::string issues;
	for (auto const &issue : state.issues)
		issues += std::string{issue.error ? " | error: " : " | "} + issue.text;
	double low{0.0};
	double high{0.0};
	double at_low{0.0};
	double at_high{0.0};
	for (auto const &sample : state.samples)
	{
		auto const off{sample.position.y - profile::elevation(state.line, sample.chainage)};
		if (off < low)
		{
			low = off;
			at_low = sample.chainage;
		}
		if (off > high)
		{
			high = off;
			at_high = sample.chainage;
		}
	}
	WriteLog(format("SELFTEST %s: route %.1f m, %zu samples, track against the line %.3f at %.1f .. %+.3f at %.1f; points%s%s", std::string{command}.c_str(), state.route.length, state.samples.size(), low, at_low, high, at_high, points.c_str(), issues.c_str()));
}

// the grade line of the line through a track
void editor_mode::selftest_profile_run(std::istringstream &words)
{
	std::string name;
	double length{std::numeric_limits<double>::infinity()};
	words >> name >> length;
	auto *track{simulation::Paths.find(name)};
	if (track == nullptr)
	{
		WriteLog("SELFTEST vprofilerun: no track " + name);
		return;
	}
	m_profile.run_length = length;
	profile_open_run(*track);
	selftest_log_profile("vprofilerun");
}

// a point of the grade line taken out as with Del
void editor_mode::selftest_profile_point_out(std::istringstream &words)
{
	int index{-1};
	words >> index;
	if (auto const &points{m_profile.line.points}; index <= 0 || index + 1 >= static_cast<int>(points.size()) || points[index].joint)
	{
		WriteLog(format("SELFTEST vprofiledel: point %d can't be taken out", index));
		return;
	}
	profile_remove_point(index);
	selftest_log_profile("vprofiledel");
}

// the grade line applied
void editor_mode::selftest_profile_put(std::istringstream &words)
{
	std::string option;
	words >> option;
	profile_apply(option == "terrain");
	WriteLog("SELFTEST vprofileput: " + m_profile.status + " " + m_profile.error);
	selftest_log_profile("vprofileput");
}

void editor_mode::selftest_profile_plain(std::istringstream &words)
{
	// a plain grade line from the height of the start of the open route, applied to it
	double grade{0.0};
	std::string option;
	words >> grade >> option;
	auto &state{m_profile};
	if (state.samples.empty())
	{
		WriteLog("SELFTEST vprofileapply: no route open");
		return;
	}
	auto const start{state.samples.front().position.y};
	state.line.points = {{0.0, start, 0.0, false}, {state.route.length, start + grade / 1000.0 * state.route.length, 0.0, false}};
	state.line.join_start = false;
	state.line.join_end = false;
	profile_check();
	profile_apply(option == "terrain");
	WriteLog("SELFTEST vprofileapply: " + state.status + " " + state.error);
	for (auto const &span : state.route.spans)
	{
		if (span.track->eType != tt_Switch || span.track->SwitchExtension == nullptr)
			continue;
		for (std::size_t i = 0; i < span.track->m_paths.size() && i < 2; ++i)
		{
			auto const &path{span.track->m_paths[i]};
			WriteLog(format("SELFTEST   switch %s path %zu%s: %zu pieces kept, %zu in use, ends %.3f %.3f", span.track->name().c_str(), i + 1, static_cast<int>(i) == span.path ? " (route)" : "", path.pieces.size(), span.track->SwitchExtension->Segments[i]->PieceCount(), path.points[segment_data::point::start].y, path.points[segment_data::point::end].y));
		}
	}
}

void editor_mode::selftest_backward_curve(std::istringstream &words) const
{
	std::string name;
	words >> name;
	auto *track{simulation::Paths.find(name)};
	editor_track::curve curve;
	editor_track::chain chain;
	if (std::string error; track == nullptr || false == editor_track::find_curve(*track, m_straights.tolerance, m_route.design.norms.gauge, curve) || false == editor_track::find_chain(curve.from, curve.to, chain, error, true))
	{
		WriteLog("SELFTEST backwardcurve: no curve at " + name);
		return;
	}
	std::vector<std::pair<TTrack *, bool>> run;
	for (std::size_t i = chain.tracks.size(); i > 0; --i)
		run.emplace_back(chain.tracks[i - 1], false == chain.forward[i - 1]);
	editor_track::curve backward;
	editor_track::analyse_curve(run, m_route.design.norms.gauge, backward);
	auto text{format("SELFTEST backwardcurve: %zu paths, R %.3f L %.3f / %.3f cant %.1f compound %d %s", run.size(), backward.radius, backward.transition_in, backward.transition_out, backward.cant, backward.compound ? 1 : 0, backward.designed.has_value() ? "designed" : "recognized")};
	for (auto const &arc : backward.arcs)
		text += format(" [R %.3f turn %.4f L %.3f]", arc.radius, arc.turn, arc.transition);
	WriteLog(text);
}

void editor_mode::selftest_delete_track(std::string_view const command, std::istringstream &words)
{
	std::string name;
	words >> name;
	if (command == "deletetrack" && name.empty())
	{
		delete_selected_track();
		WriteLog("SELFTEST deletetrack");
		return;
	}
	auto *chosen{command == "deletetrack" ? simulation::Paths.find(name) : editor_selftest::trackOverKind(name)};
	if (chosen == nullptr || chosen->m_editorremoved)
	{
		WriteLog("SELFTEST " + std::string{command} + ": no path " + name);
		return;
	}
	m_node = chosen;
	ui()->set_node(m_node);
	auto const done{std::format("SELFTEST {}: {} deleted", command, chosen->name())};
	delete_selected_track();
	WriteLog(done);
}

void editor_mode::selftest_infra_scan(std::istringstream &words)
{
	// what the binding of the objects along the tracks finds over the whole scenery: how many of each kind and group, and
	// the files the rules don't know, the most used first
	double corridor{0.0};
	int top{30};
	std::string usage;
	words >> corridor >> top >> usage;
	m_infra.scope = 3;
	if (corridor > 0.0)
		m_infra.corridor = static_cast<float>(corridor);
	infra_recognize();
	std::map<std::string, int, std::less<>> kinds;
	std::map<std::string, int, std::less<>> groups;
	std::map<std::string, std::pair<int, std::string>, std::less<>> unknown;
	for (auto const &candidate : m_infra.candidates)
	{
		auto const &binding{candidate.binding};
		++kinds[infra::name(binding.type)];
		++groups[infra::name(binding.group)];
		if (binding.group != infra::category::other)
			continue;
		auto const file{editor_selftest::boundFile(binding, "?")};
		auto &[uses, example]{unknown[std::string{infra::name(binding.type)} + " " + file]};
		++uses;
		example = format("%.1f m", candidate.offset);
	}
	std::string text;
	for (auto const &[name, count] : kinds)
		text += format(" %s %d", name.c_str(), count);
	text += " |";
	for (auto const &[name, count] : groups)
		text += format(" %s %d", name.c_str(), count);
	WriteLog(format("SELFTEST infrascan: %zu objects along %zu paths, corridor %.1f m:", m_infra.candidates.size(), m_infra.tracks.size(), m_infra.corridor) + text + " | " + m_infra.status);
	std::vector<std::pair<int, std::string>> sorted;
	for (auto const &[name, entry] : unknown)
		sorted.emplace_back(entry.first, name + " (e.g. " + entry.second + " off the axis)");
	std::ranges::sort(sorted, [](auto const &A, auto const &B) { return A.first > B.first; });
	for (std::size_t i = 0; i < sorted.size() && static_cast<int>(i) < top; ++i)
		WriteLog(format("SELFTEST infrascan unknown %d x %s", sorted[i].first, sorted[i].second.c_str()));
	WriteLog(format("SELFTEST infrascan: %zu files the rules don't know", sorted.size()));
	if (false == usage.empty())
		writeTemplateUse(m_infra.candidates, usage);
}

void editor_mode::selftest_change_kind(std::string_view const command, std::istringstream &words)
{
	std::string kind;
	glm::dvec3 offset{0.0};
	words >> kind >> offset.x >> offset.z;
	auto *chosen{kind == "selected" ? selected_track() : editor_selftest::trackOverKind(kind)};
	if (chosen == nullptr)
	{
		WriteLog("SELFTEST " + std::string{command} + ": no path over " + kind);
		return;
	}
	if (command == "splitkind")
	{
		auto const before{editor_track::capture(*chosen)};
		auto *created{editor_track::split_path(*chosen, 0.5)};
		if (created != nullptr)
			push_track_snapshot({{chosen, before}}, {created});
		WriteLog("SELFTEST splitkind: " + chosen->name() + " split, the second half " + (created != nullptr ? created->name() : std::string{"-"}));
	}
	else
	{
		auto moved{editor_selftest::moveWithNeighbours(*chosen, offset)};
		editor_track::commit(moved.tracks);
		push_track_snapshot(std::move(moved.before), {});
		WriteLog(std::format("SELFTEST nudgekind: {} moved with {} joined ends", chosen->name(), moved.tracks.size() - 1));
	}
}

void editor_mode::selftest_digitize_nearest(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	words >> point.x >> point.z;
	auto *nearest{editor_selftest::nearestPlainTrack(point)};
	auto const kept{nearest != nullptr && digitize_drawn({nearest}, false)};
	WriteLog(format("SELFTEST digitize %s: %d", nearest != nullptr ? nearest->name().c_str() : "-", kept ? 1 : 0));
}

editor_mode::selftest_result editor_mode::selftest_track_laid(std::string_view const command, std::istringstream &words)
{
	if (command == "lay")
		return selftest_lay(words);
	if (command == "probe")
		selftest_probe(words);
	else if (command == "profile")
		profileOfSweep(words);
	else if (command == "tracks")
		selftest_tabs(words);
	else if (command == "curve")
		selftest_sweep_curve();
	else if (command == "trackcant")
		selftest_track_cant(words);
	else if (command == "tape")
		selftest_tape(words);
	else if (command == "trackcolours")
		selftest_track_colours(words);
	else if (command == "deletetrack" || command == "deletekind")
		selftest_delete_track(command, words);
	else if (command == "btfcheck")
		terrainFileCheck(words);
	else if (command == "infrascan")
		selftest_infra_scan(words);
	else if (command == "rollcheck")
		rollCheck(words);
	else if (command == "freeends")
		freeEnds(words);
	else if (command == "pathsnear")
		pathsNear(words);
	else if (command == "splitkind" || command == "nudgekind")
		selftest_change_kind(command, words);
	else
		return selftest_result::unhandled;
	return selftest_result::handled;
}

editor_mode::selftest_result editor_mode::selftest_track_route(std::string_view const command, std::istringstream &words)
{
	if (command == "analyse")
		selftest_analyse(words);
	else if (command == "route")
		selftest_route_open(words);
	else if (command == "routevertex" || command == "routearc" || command == "routeshare")
		selftest_route_vertex(command, words);
	else if (command == "routefit")
		selftest_route_fit();
	else if (command == "routeplain")
		selftest_route_plain(words);
	else if (command == "tracesample")
		selftest_trace_sample(words);
	else if (command == "traceradii" || command == "traceclick" || command == "traceundo")
		selftest_trace_change(command, words);
	else if (command == "traceend")
		selftest_trace_end(words);
	else if (command == "routekm")
		selftest_route_origin(words);
	else if (command == "routeapply" || command == "routetake")
		selftest_route_apply(command);
	else if (command == "routegauge")
		selftest_route_gauge(words);
	else if (command == "digitizescenery")
		selftest_digitize_scenery(words);
	else if (command == "digitizeall")
		selftest_digitize_all();
	else if (command == "alignments")
		selftest_alignments();
	else if (command == "backwardcurve")
		selftest_backward_curve(words);
	else if (command == "digitize")
		selftest_digitize_nearest(words);
	else
		return selftest_result::unhandled;
	return selftest_result::handled;
}

editor_mode::selftest_result editor_mode::selftest_track_profile(std::string_view const command, std::istringstream &words)
{
	if (command == "vprofilemodel")
		selftest_profile_model();
	else if (command == "vprofilezoom")
		selftest_profile_zoom(words);
	else if (command == "vprofile")
		selftest_profile_open(words);
	else if (command == "vprofilerun")
		selftest_profile_run(words);
	else if (command == "vprofiledel")
		selftest_profile_point_out(words);
	else if (command == "vprofileput")
		selftest_profile_put(words);
	else if (command == "vprofileapply")
		selftest_profile_plain(words);
	else
		return selftest_result::unhandled;
	return selftest_result::handled;
}

editor_mode::selftest_result editor_mode::selftest_track(std::string_view const command, std::istringstream &words)
{
	for (auto const group : {&editor_mode::selftest_track_laid, &editor_mode::selftest_track_route, &editor_mode::selftest_track_profile})
		if (auto const result{(this->*group)(command, words)}; result != selftest_result::unhandled)
			return result;
	return selftest_result::unhandled;
}
