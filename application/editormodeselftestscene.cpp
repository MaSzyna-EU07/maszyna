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
#include "editor/editorIncludeInfo.hpp"
#include "application/application.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"

#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "vehicle/Train.h"
#include "scene/scenelayers.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "world/RailJoints.h"
#include "world/TrackBuckle.h"
#include "world/Road.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/MemCell.h"
#include "world/Event.h"
#include "vehicle/DynObj.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "rendering/geometrystreamer.h"
#include "rendering/common/modelprefetch.h"
#include "world/Sweep.h"
#include "input/keyboardinput.h"
#include "launcher/textures_scanner.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <cmath>
#include <format>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "scene/sceneterrain.h"
#include "editor/editorRoad.hpp"
#include "editor/editorSpeed.hpp"
#include "editor/sceneryJournal.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string_view>
#include "application/editormodeselftest.h"
#include "physics/vehicle.h"
#include "application/editormodecatenary.h"
#include "world/catenary_conversion.h"
#include "world/catenary_scene.h"


namespace
{
// the GLFW code of a key the selftest names: CTRL, ESC, DEL, ENTER, F10 or a letter; 0 for any other
int selftest_key_code(std::string const &Key)
{
	if (Key.size() == 1 && Key[0] >= 'A' && Key[0] <= 'Z')
		return GLFW_KEY_A + (Key[0] - 'A');
	static std::map<std::string, int, std::less<>> const named{{"CTRL", GLFW_KEY_LEFT_CONTROL}, {"F10", GLFW_KEY_F10}, {"ESC", GLFW_KEY_ESCAPE}, {"DEL", GLFW_KEY_DELETE}, {"ENTER", GLFW_KEY_ENTER}};
	auto const found{named.find(Key)};
	return found == named.end() ? 0 : found->second;
}

// the layer of the file Name (relative to the scenery folder, as the layers panel lists it); null_handle for none
scene::layer_handle selftest_layer(std::string_view const Name)
{
	for (std::size_t idx = 1; idx <= scene::Layers.size(); ++idx)
		if (scene::Layers.layer(static_cast<scene::layer_handle>(idx)).name == Name)
			return static_cast<scene::layer_handle>(idx);
	return null_handle;
}

// the old catenary of the scenery (the scenario file named, else the loaded one) turned into the entries of the new one, written into
// Output with the problems after them
void selftest_convert_catenary(std::string const &Output, std::string Scenery, std::string Prefix)
{
	auto const *catalog{catenary_scene_catalog()};
	if (catalog == nullptr)
	{
		WriteLog("SELFTEST catconvert: no catalogue of the cantilevers");
		return;
	}
	if (Scenery.empty() || Scenery == "-")
		Scenery = Global.SceneryFile;
	if (Prefix.empty())
		Prefix = catenary::conversion::PrefixOf(Scenery);
	auto const result{catenary::conversion::Convert(Scenery, catenary::conversion::CatalogueOf(*catalog), catenary::conversion::FolderReader(Global.asCurrentSceneryPath), {Prefix, std::nullopt, {}})};
	std::ofstream file{Output, std::ios::binary | std::ios::trunc};
	for (auto const &line : result.lines)
		file << line << "\r\n";
	file << "\r\n";
	for (auto const &line : catenary::conversion::ProblemLines(result))
		file << line << "\r\n";
	WriteLog(std::format("SELFTEST catconvert: {} files read, {} spans, {} pole includes; {} entries, {} spans taken out, {} definitions to take out, {} kinds of problems",
	    result.files, result.spans, result.poles, result.lines.size(), result.convertedSpans, result.removed.size(), result.problems.size()));
}

// the path nearest the point on the plan, nullptr for none; distance: the least so far, of the one found when it returns
TTrack *nearest_path(glm::dvec3 const &point, double &distance)
{
	TTrack *nearest{nullptr};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty())
			continue;
		auto const d{geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, point)), point)};
		if (d < distance)
		{
			distance = d;
			nearest = track;
		}
	}
	return nearest;
}

// as nearest_path, of the plain tracks only
TTrack *nearest_plain_track(glm::dvec3 const &point, double &distance)
{
	TTrack *nearest{nullptr};
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && false == track->m_paths.empty() && track->eType == tt_Normal)
			if (auto const d{geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, point)), point)}; d < distance)
			{
				distance = d;
				nearest = track;
			}
	return nearest;
}

// the geometry of every path made anew, as the editor does it after a change, timed
void rebuild_all_paths()
{
	auto const start{std::chrono::steady_clock::now()};
	auto count{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		auto const &section{simulation::Region->section(track->location())};
		if (false == section.m_geometrycreated)
			continue;
		track->rebuild_geometry(section.m_geometrybank);
		++count;
	}
	WriteLog(format("SELFTEST rebuildall: %d paths in %.1f ms", count, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()));
}

// the sleepers laid again on all the tracks, which the renderer otherwise does as they come in sight, timed by section
void lay_all_sleepers()
{
	std::map<scene::basic_section const *, double> sectiontimes;
	auto laidcount{0};
	std::size_t parts{0};
	auto laytime{0.0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || false == track->m_sleepers3d.active)
			continue;
		auto const laystart{std::chrono::steady_clock::now()};
		track_sleepers::lay(*track);
		auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - laystart).count()};
		laytime += took;
		sectiontimes[&simulation::Region->section(track->location())] += took;
		++laidcount;
		for (auto const &instances : track->m_sleepers3d.instances)
			parts += instances.size();
	}
	auto slowest{0.0};
	for (auto const &[section, sectiontime] : sectiontimes)
		slowest = std::max(slowest, sectiontime);
	WriteLog(format("SELFTEST rebuildall sleepers3d: %d tracks laid in %.1f ms, %zu parts; %zu sections, %.2f ms per section, %.2f ms the slowest", laidcount, laytime, parts, sectiontimes.size(),
	    (sectiontimes.empty() ? 0.0 : laytime / static_cast<double>(sectiontimes.size())), slowest));
}

// the layers of the scenery listed in the log
void log_layers()
{
	for (std::size_t idx = 1; idx <= scene::Layers.size(); ++idx)
	{
		auto const &each{scene::Layers.layer(static_cast<scene::layer_handle>(idx))};
		WriteLog(std::format("SELFTEST layer {}: \"{}\"{}{}", idx, each.name, each.locked ? " locked" : "", scene::Layers.active() == static_cast<scene::layer_handle>(idx) ? " active" : ""));
	}
}

// the model instance nearest the point on the plan, within 50 m
TAnimModel *nearest_model(glm::dvec3 const &point)
{
	TAnimModel *nearest{nullptr};
	auto best{50.0};
	for (auto *model : simulation::Instances.sequence())
	{
		if (model == nullptr)
			continue;
		auto const distance{glm::length(glm::dvec2{model->location().x - point.x, model->location().z - point.z})};
		if (distance < best)
		{
			best = distance;
			nearest = model;
		}
	}
	return nearest;
}

// the box from low to high grown by the geometry of the submodel, transform: of its model in the scene
void grow_box(TSubModel const &submodel, glm::dmat4 const &transform, glm::dvec3 &boxlow, glm::dvec3 &boxhigh)
{
	glm::dmat4 local{1.0};
	for (auto const *parent = &submodel; parent != nullptr; parent = parent->Parent)
		if ((parent->iFlags & 0xC000) != 0 && parent->GetMatrix() != nullptr)
			local = glm::dmat4(glm::make_mat4(parent->GetMatrix()->readArray())) * local;
	for (auto const &vertex : GfxRenderer->Vertices(submodel.m_geometry.handle))
	{
		auto const world{glm::dvec3(transform * local * glm::dvec4(glm::dvec3(vertex.position), 1.0))};
		boxlow = glm::min(boxlow, world);
		boxhigh = glm::max(boxhigh, world);
	}
}

// the box grown by the geometry of all the submodels of the model
void grow_box_by_model(TModel3d &model, glm::dmat4 const &transform, glm::dvec3 &boxlow, glm::dvec3 &boxhigh)
{
	std::vector pending{model.GetSMRoot()};
	while (false == pending.empty())
	{
		auto *submodel{pending.back()};
		pending.pop_back();
		for (; submodel != nullptr; submodel = submodel->Next)
		{
			if (submodel->Child != nullptr)
				pending.push_back(submodel->Child);
			if (submodel->eType != GL_TRIANGLES || submodel->fSquareMinDist > 0.f || (submodel->m_geometry.handle.bank == 0 && submodel->m_geometry.handle.chunk == 0))
				continue;
			grow_box(*submodel, transform, boxlow, boxhigh);
		}
	}
}
} // namespace

// the conversion of the catenary, the camera and the path selected by a point
editor_mode::selftest_result editor_mode::selftest_scene_camera(std::string_view const command, std::istringstream &words)
{
	if (command.starts_with("catreview") && catenary_tool().catenary_conversion_selftest(std::string{command}, words))
		return selftest_result::handled;
	if (command == "catconvert")
	{
		std::string output;
		std::string scenery;
		std::string prefix;
		words >> output >> scenery >> prefix;
		selftest_convert_catenary(output, scenery, prefix);
		return selftest_result::handled;
	}
	if (command == "camera")
	{
		glm::dvec3 from;
		glm::dvec3 to;
		words >> from.x >> from.y >> from.z >> to.x >> to.y >> to.z;
		auto const look{glm::normalize(to - from)};
		Camera.Pos = from;
		Camera.Angle = glm::vec3(static_cast<float>(std::asin(std::clamp(look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-look.x, -look.z)), 0.0f);
		Global.pCamera = Camera;
		m_focus_active = false;
		return selftest_result::handled;
	}
	if (command == "cameraturn")
	{
		// the camera turned up or down and to the side, degrees: in a cab the turn of the head from ahead of the cab
		float pitch{0.f};
		float yaw{0.f};
		words >> pitch >> yaw;
		Camera.Angle.x = glm::radians(pitch);
		Camera.Angle.y = glm::radians(yaw);
		Global.pCamera = Camera;
		WriteLog(format("SELFTEST cameraturn %.1f %.1f", pitch, yaw));
		return selftest_result::handled;
	}
	if (command == "zoom")
	{
		float factor{1.0f};
		words >> factor;
		Global.ZoomFactor = std::max(factor, 0.01f);
		return selftest_result::handled;
	}
	if (command == "selectat")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		double distance{1e9};
		auto *nearest{nearest_path(point, distance)};
		m_node = distance < 3.0 ? nearest : nullptr;
		m_track_point = {};
		ui()->set_node(m_node);
		WriteLog(format("SELFTEST selectat %.1f %.1f: %s", point.x, point.z, m_node != nullptr ? m_node->name().c_str() : "nothing"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the ends of a track, a track split and one selected by its name
editor_mode::selftest_result editor_mode::selftest_scene_tracks(std::string_view const command, std::istringstream &words)
{
	if (command == "trackends")
	{
		// the ends of the first path of the track, against the ground under them
		std::string name;
		words >> name;
		auto const *track{simulation::Paths.find(name)};
		if (track == nullptr || track->m_paths.empty())
		{
			WriteLog("SELFTEST trackends " + name + ": no such track");
			return selftest_result::handled;
		}
		for (auto const end : {segment_data::point::start, segment_data::point::end})
		{
			auto const &point{track->m_paths.front().points[end]};
			std::vector<char> found;
			auto const ground{ground_heights({glm::dvec3{point.x, point.y + 50.0, point.z}}, true, &found).front()};
			WriteLog(format("SELFTEST trackends %s %s: %.2f %.3f %.2f, ground %.3f (found %d)", name.c_str(), end == segment_data::point::start ? "start" : "end", point.x, point.y, point.z, ground, found[0]));
		}
		return selftest_result::handled;
	}
	if (command == "kbreak")
	{
		// K on the track nearest the point: split there, the point between at the height of the ground and the ballast
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		double distance{1e9};
		auto *nearest{nearest_plain_track(point, distance)};
		if (nearest == nullptr || distance > 3.0)
		{
			WriteLog(format("SELFTEST kbreak %.1f %.1f: no track", point.x, point.z));
			return selftest_result::handled;
		}
		auto const tracks{simulation::Paths.sequence().size()};
		split_track_at(*nearest, point, true);
		auto const &path{nearest->m_paths.front()};
		auto const joint{path.points[segment_data::point::end]};
		std::vector<char> found;
		auto const ground{ground_heights({glm::dvec3{joint.x, joint.y + 50.0, joint.z}}, true, &found).front()};
		geometry::bezier const curve{path};
		auto const rise = [](glm::dvec3 const &Tangent) { return 1000.0 * Tangent.y / std::max(1e-9, glm::length(geometry::plan_of(Tangent))); };
		WriteLog(format("SELFTEST kbreak %s: %zu tracks more, joint %.2f %.3f %.2f, ground %.3f (found %d), grade %.2f -> %.2f permille", nearest->name().c_str(), simulation::Paths.sequence().size() - tracks, joint.x, joint.y, joint.z, ground, found[0], rise(curve.first(0.0)),
		                rise(curve.first(1.0))));
		return selftest_result::handled;
	}
	if (command == "select")
	{
		std::string name;
		words >> name;
		m_node = simulation::Paths.find(name);
		m_track_point = {};
		ui()->set_node(m_node);
		WriteLog("SELFTEST select " + name + (m_node != nullptr ? "" : ": no such track"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the times of the frames and of the geometry made anew, the frames of a sweep, the weather
editor_mode::selftest_result editor_mode::selftest_scene_measure(std::string_view const command, std::istringstream &words)
{
	if (command == "perf")
	{
		// the frames drawn and the time gone since the last perf, with the timings and the counts the renderer keeps
		std::string label;
		words >> label;
		static auto last{std::chrono::steady_clock::now()};
		static std::size_t lastframe{0};
		auto const now{std::chrono::steady_clock::now()};
		auto const frames{editor_selftest::frames() - lastframe};
		auto const elapsed{std::chrono::duration<double, std::milli>(now - last).count()};
		WriteLog(format("SELFTEST perf %s: %zu frames, %.3f ms per frame, the longest %.1f ms, %zu over 33 ms | %s | %s", label.c_str(), frames, frames > 0 ? elapsed / static_cast<double>(frames) : 0.0, editor_selftest::frame_longest(), editor_selftest::frames_slow(), editor_selftest::one_line(GfxRenderer->info_times()).c_str(), editor_selftest::one_line(GfxRenderer->info_stats()).c_str()));
		WriteLog("SELFTEST perf " + label + " " + m_streamer.stats());
		last = now;
		lastframe = editor_selftest::frames();
		editor_selftest::frame_longest() = 0.0;
		editor_selftest::frames_slow() = 0;
		return selftest_result::handled;
	}
	if (command == "rebuildall")
	{
		rebuild_all_paths();
		lay_all_sleepers();
		return selftest_result::handled;
	}
	if (command == "frames")
	{
		std::string name;
		double from{0.0};
		double to{0.0};
		double step{0.1};
		words >> name >> from >> to >> step;
		auto const *sweep{simulation::Sweeps.find(name)};
		if (sweep == nullptr)
			return selftest_result::handled;
		auto const side{sweep->definition().lateral >= 0.0 ? 1 : 0};
		if (step <= 0.0)
			return selftest_result::handled;
		for (int i = 0; from + i * step <= to + 1e-9; ++i)
		{
			auto const station{from + i * step};
			auto const at{sweep->frame_at(station)};
			WriteLog(format("SELFTEST frame %s %.2f: %.3f %.3f %.3f widening %.4f cant %.4f setback %.4f", name.c_str(), station, at.position.x, at.position.y, at.position.z, at.widening[side], at.cant[side], sweep->setback(at)));
		}
		return selftest_result::handled;
	}
	if (command == "weather")
	{
		auto const &time{simulation::Time.data()};
		WriteLog(format("SELFTEST weather: %02d:%02d, fog end %.0f m, overcast %.2f", time.wHour, time.wMinute, Global.fFogEnd, Global.Overcast));
		return selftest_result::handled;
	}
	if (command == "airtemperature")
	{
		words >> Global.AirTemperature;
		auto const rail{track_buckle::rail_temperature_now()};
		WriteLog(std::format("SELFTEST airtemperature: air {:.1f} C, rail {:.1f} C, gap of 25 m rails {:.1f} mm", Global.AirTemperature, rail, 1000.0 * rail_joints::gap(25.0, rail)));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the projection to the screen, the wizard of a new scenery, the vehicles
editor_mode::selftest_result editor_mode::selftest_scene_view(std::string_view const command, std::istringstream & /*words*/)
{
	if (command == "projtest")
	{
		screen_projection const projection;
		for (std::size_t i = 0; i < m_sweep.outline.size() && i < 45; i += 4)
		{
			ImVec2 screen;
			auto const shown{projection.project(m_sweep.outline[i], screen)};
			auto const clip{projection.clip(m_sweep.outline[i])};
			WriteLog(format("SELFTEST proj %zu: %.1f %.1f %.1f -> %d %.0f %.0f w %.2f", i, m_sweep.outline[i].x, m_sweep.outline[i].y, m_sweep.outline[i].z, shown ? 1 : 0, screen.x, screen.y, clip.w));
		}
		return selftest_result::handled;
	}
	if (command == "newscenery")
	{
		WriteLog(restart_for_new_scenery() ? "SELFTEST newscenery: started" : "SELFTEST newscenery: failed");
		return selftest_result::pause;
	}
	if (command == "vehicles")
	{
		for (auto *vehicle : simulation::Vehicles.sequence())
		{
			if (vehicle == nullptr)
				continue;
			auto const head{vehicle->HeadPosition()};
			auto const front{vehicle->VectorFront()};
			auto const coupler = [vehicle](int const End) {
				auto const &endCoupler{vehicle->physics->Couplers[End]};
				return endCoupler.Connected != nullptr ? std::format("{}/{}", endCoupler.Connected->Name, endCoupler.CouplingFlag.Bits()) : std::string{"-"};
			};
			WriteLog(format("SELFTEST vehicle %s head %.2f %.2f front %.2f %.2f dir %d coupler0 %s coupler1 %s", vehicle->name().c_str(), head.x, head.z, front.x, front.z, vehicle->iDirection, coupler(0).c_str(), coupler(1).c_str()));
		}
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the mouse, the screenshots and the saving
editor_mode::selftest_result editor_mode::selftest_scene_input(std::string_view const command, std::istringstream &words)
{
	auto &test{m_selftest};
	if (command == "mouseat")
	{
		glm::dvec3 at{0.0};
		words >> at.x >> at.y >> at.z;
		ImVec2 projected;
		if (false == screen_projection{}.project(at, projected))
		{
			WriteLog("SELFTEST mouseat: behind the camera");
			return selftest_result::handled;
		}
		test.input.mouse_to(glm::dvec2{projected.x, projected.y});
		WriteLog(format("SELFTEST mouse %.0f %.0f", projected.x, projected.y));
		return selftest_result::handled;
	}
	if (command == "glide")
	{
		glm::dvec3 at{0.0};
		int steps{8};
		int every{2};
		std::string shots;
		words >> at.x >> at.y >> at.z >> steps >> every >> shots;
		ImVec2 projected;
		if (false == screen_projection{}.project(at, projected))
			return selftest_result::handled;
		glm::dvec2 const from{test.input.mouse().value_or(glm::dvec2{projected.x, projected.y})};
		glm::dvec2 const to{projected.x, projected.y};
		std::vector<std::string> expanded;
		for (int step = 1; step <= std::max(1, steps); ++step)
		{
			auto const t{static_cast<double>(step) / std::max(1, steps)};
			auto const eased{t * t * (3.0 - 2.0 * t)};
			auto const point{glm::mix(from, to, eased)};
			expanded.push_back(format("mouse %.1f %.1f", point.x, point.y));
			expanded.push_back(std::format("wait {}", std::max(1, every)));
			if (shots == "shot")
				expanded.emplace_back("screenshot");
		}
		test.lines.insert(test.lines.begin() + static_cast<std::ptrdiff_t>(test.next), expanded.begin(), expanded.end());
		return selftest_result::handled;
	}
	if (test.input.dispatch(std::string{command}, words))
		return selftest_result::handled;
	// screenshot [ui]: the picture of the view, with "ui" the windows of the editor over it too
	if (command == "screenshot")
	{
		std::string what;
		words >> what;
		Application.queue_screenshot(what == "ui");
		test.wait = 3;
		return selftest_result::pause;
	}
	if (command == "save")
	{
		save();
		return selftest_result::handled;
	}
	if (command == "exportscn")
	{
		// "Export to .scn" of the File menu, of a scenery whose maps the packages of the world source hold
		WriteLog(std::string{"SELFTEST exportscn: "} + (exportScn() ? "exported" : "not exported"));
		return selftest_result::handled;
	}
	if (command == "sourcecompilewait")
	{
		// the compiler the save started with world.source (and the runs after it) ends before the script goes on
		if (sourceCompile.Running())
			return selftest_result::again;
		WriteLog("SELFTEST sourcecompilewait: done");
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the layers of the scenery
editor_mode::selftest_result editor_mode::selftest_scene_layers(std::string_view const command, std::istringstream &words)
{
	if (command == "layermerge")
	{
		// the layer of the first file merged into the layer of the second, as the Merge button of the layers panel does
		std::string source;
		std::string target;
		words >> source >> target;
		auto const from{selftest_layer(source)};
		auto const into{selftest_layer(target)};
		std::string reason;
		auto const merged{from != null_handle && into != null_handle && scene::Layers.can_merge(from, into, reason) && scene::Layers.merge(from, into)};
		WriteLog("SELFTEST layermerge " + source + " " + target + ": " + (merged ? std::string{"merged"} : "not merged " + reason));
		return selftest_result::handled;
	}
	if (command == "layer")
	{
		// layer list | active <file> | lock <file> <0|1>: the layers listed, one made active or (un)locked as the layers panel does
		std::string what;
		std::string name;
		words >> what >> name;
		if (what == "list")
		{
			log_layers();
			return selftest_result::handled;
		}
		auto const handle{selftest_layer(name)};
		if (handle != null_handle && what == "active")
			scene::Layers.active(handle);
		else if (handle != null_handle && what == "lock")
		{
			int locked{1};
			words >> locked;
			scene::Layers.locked(handle, locked != 0);
		}
		WriteLog(std::format("SELFTEST layer {} {}: {}", what, name, handle != null_handle ? "done" : "no such layer"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the view from the top and the colours of the editor
editor_mode::selftest_result editor_mode::selftest_scene_look(std::string_view const command, std::istringstream &words)
{
	if (command == "ortho")
	{
		float extent{0.0f};
		std::string ballast;
		words >> extent >> ballast;
		choose_work_area(work_area::tracks);
		if (Global.EditorOrtho == extent < 0.0f)
			toggle_ortho();
		if (extent > 0.0f)
			Global.EditorOrthoExtent = std::clamp(extent, 5.0f, 50000.0f);
		if (false == ballast.empty())
		{
			if (ballast == "rails")
				Global.EditorOrthoTracks = 2;
			else
				Global.EditorOrthoTracks = ballast == "noballast" ? 1 : 0;
		}
		WriteLog(format("SELFTEST ortho extent %.0f tracks %d", Global.EditorOrthoExtent, Global.EditorOrthoTracks));
		return selftest_result::handled;
	}
	if (command == "palette")
	{
		// the colours of the editor, as the settings choose them, but not saved: the docks and the islands change places
		int palette{0};
		words >> palette;
		EditorSettings.palette(std::clamp(palette, 0, 3));
		WriteLog(format("SELFTEST palette %d", EditorSettings.palette()));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the menus and the commands of the table clicked as the user would: the mouse onto the title of a menu or onto an entry, and
// the left button; hover only moves the mouse there and leaves the tooltip shown
editor_mode::selftest_result editor_mode::selftest_scene_menus(std::string_view const command, std::istringstream &words)
{
	auto &test{m_selftest};
	if (command == "menuopen" || command == "menuitem")
	{
		std::string what;
		std::string mode;
		// the title of a menu may have spaces: the rest of the line
		if (command == "menuopen")
			std::getline(words >> std::ws, what);
		else
			words >> what >> mode;
		ui::item_place place;
		std::string label{what};
		if (command == "menuopen")
			place = ui::menu_title_place(what);
		else if (auto const index{std::atoi(what.c_str())}; index >= 0 && index < static_cast<int>(editor_commands::command::count))
		{
			auto const id{static_cast<editor_commands::command>(index)};
			place = ui::command_item_place(id);
			label = editor_commands::of(id).label;
		}
		if (place.frame < ImGui::GetFrameCount() - 3)
		{
			WriteLog(format("SELFTEST %s %s: not shown", std::string{command}.c_str(), label.c_str()));
			return selftest_result::handled;
		}
		auto const x{(place.min.x + place.max.x) * 0.5f};
		auto const y{(place.min.y + place.max.y) * 0.5f};
		WriteLog(format("SELFTEST %s %s: at %.0f %.0f", std::string{command}.c_str(), label.c_str(), x, y));
		std::vector<std::string> clicks{format("mouse %.1f %.1f", x, y), "wait 2"};
		if (mode != "hover")
		{
			clicks.emplace_back("button left press");
			clicks.emplace_back("wait 1");
			clicks.emplace_back("button left release");
			clicks.emplace_back("wait 3");
		}
		test.lines.insert(test.lines.begin() + static_cast<std::ptrdiff_t>(test.next), clicks.begin(), clicks.end());
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the state of a command and the docks
editor_mode::selftest_result editor_mode::selftest_scene_commands(std::string_view const command, std::istringstream &words)
{
	using enum editor_selftest_result;
	if (command == "commandstate")
	{
		int index{-1};
		words >> index;
		if (index < 0 || index >= static_cast<int>(editor_commands::command::count))
			return handled;
		auto const id{static_cast<editor_commands::command>(index)};
		auto const toggles{editor_commands::toggles(id)};
		char const *shown{"-"};
		if (toggles)
			shown = command_on(id) ? "1" : "0";
		WriteLog(format("SELFTEST commandstate %d %s [%s] scopes %d: enabled %d, on %s", index, editor_commands::of(id).label, editor_commands::key_text(id), static_cast<int>(command_scopes()), command_enabled(id) ? 1 : 0,
		                shown));
		return handled;
	}
	if (command == "docks")
	{
		WriteLog("SELFTEST docks " + editor_ui::docks_report());
		return handled;
	}
	return unhandled;
}

// the state of the map, the work area of the models and a model placed
editor_mode::selftest_result editor_mode::selftest_scene_map(std::string_view const command, std::istringstream &words)
{
	if (command == "mapstate")
	{
		auto const marked{scene::Layers.empty() ? std::vector<std::string>{} : scene::Layers.marked(scene::layer_handle{1}, "//$o")};
		WriteLog(format("SELFTEST mapstate orthophoto %d top %d extent %.0f camera %.1f %.1f %.1f", m_orthophoto.enabled() ? 1 : 0, Global.EditorOrtho ? 1 : 0, Global.EditorOrthoExtent, Camera.Pos.x, Camera.Pos.y, Camera.Pos.z));
		WriteLog("SELFTEST mapstate mark " + (marked.empty() ? std::string{"-"} : marked.front()));
		auto const [grounded, guessed]{m_orthophoto.grounded()};
		WriteLog(format("SELFTEST mapstate tiles on the ground %zu, at guessed heights %zu", grounded, guessed));
		return selftest_result::handled;
	}
	if (command == "modelmode")
	{
		// the field of work of the models
		choose_work_area(work_area::models);
		WriteLog("SELFTEST modelmode");
		return selftest_result::handled;
	}
	if (command == "modeltool")
	{
		// lights, parts or elements
		std::string name;
		words >> name;
		using enum eu07m_model_panel::tool;
		auto tool{lights};
		if (name == "parts")
			tool = parts;
		else if (name == "elements")
			tool = elements;
		ui()->model_panel().choose_tool(tool);
		WriteLog("SELFTEST modeltool " + name);
		return selftest_result::handled;
	}
	if (command == "modelplace")
	{
		// a model of the folder of the models put in front of the camera, with the parameters of the node after its skin
		std::string file;
		words >> file;
		std::string parameters;
		std::getline(words >> std::ws, parameters);
		place_model_file(file, parameters);
		WriteLog("SELFTEST modelplace " + file + (m_node != nullptr ? "" : ": not placed"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the panel of the models: the vehicle shown, the saving, the lights
editor_mode::selftest_result editor_mode::selftest_scene_model_lights(std::string_view const command, std::istringstream &words)
{
	if (command == "modelvehicle")
	{
		// a vehicle of the name, its body or its cab ("cab")
		std::string name;
		std::string part;
		words >> name >> part;
		auto const picked{ui()->model_panel().pick_vehicle(name, part == "cab" ? 1 : 0)};
		WriteLog("SELFTEST modelvehicle " + name + " " + part + (picked ? "" : ": no such vehicle"));
		return selftest_result::handled;
	}
	if (command == "modelsave")
	{
		auto const saved{ui()->model_panel().save_model()};
		WriteLog(std::string{"SELFTEST modelsave"} + (saved ? "" : ": not saved"));
		return selftest_result::handled;
	}
	if (command == "modelbrightness")
	{
		float brightness{1.f};
		words >> brightness;
		auto const set{ui()->model_panel().set_brightness(brightness)};
		WriteLog(std::format("SELFTEST modelbrightness {:f}{}", brightness, set ? ": " + ui()->model_panel().LightsPickedForTest() : ": no light picked"));
		return selftest_result::handled;
	}
	if (command == "modelimport")
	{
		// the models are edited in their .t3d for now: nothing is imported
		WriteLog("SELFTEST modelimport: not imported");
		return selftest_result::handled;
	}
	if (command == "modeladdlight")
	{
		// a light added in the middle of the part picked: spot or point; the log has the tree with the part it hangs on
		std::string kind;
		words >> kind;
		auto &panel{ui()->model_panel()};
		auto const added{panel.add_test_light(kind == "spot")};
		WriteLog("SELFTEST modeladdlight " + kind + (added ? " | " + panel.TreeForTest() : ": not added"));
		return selftest_result::handled;
	}
	if (command == "modellamptest")
	{
		// the lamp of the cab of the name, a part ..._on, lit to be looked at (1) or no longer (0)
		std::string name;
		int lit{0};
		words >> name >> lit;
		auto const done{ui()->model_panel().LampTestForTest(name, lit != 0)};
		WriteLog(std::format("SELFTEST modellamptest {} {}{}", name, lit, done ? "" : ": no such part"));
		return selftest_result::handled;
	}
	if (command == "modelclick")
	{
		// the part a click at the point of the window, x y in pixels, would pick in the model shown
		glm::vec2 point{0.f};
		words >> point.x >> point.y;
		WriteLog(std::format("SELFTEST modelclick {} {}: {}", point.x, point.y, ui()->model_panel().ClickForTest(point)));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the cabs of the vehicle driven
editor_mode::selftest_result editor_mode::selftest_scene_model_cab(std::string_view const command, std::istringstream &words)
{
	if (command == "modelcab")
	{
		// another cab of the vehicle driven taken, by its index: 0 the engine room, 1 the front cab, 2 the rear one
		int index{1};
		words >> index;
		auto const taken{(simulation::Train != nullptr) && takeCab(*simulation::Train->Dynamic(), index) && (simulation::Train->Dynamic()->mdKabina != nullptr)};
		WriteLog(std::format("SELFTEST modelcab {}{}", index, taken ? ": " + simulation::Train->Dynamic()->mdKabina->NameGet() : ": not taken"));
		return selftest_result::handled;
	}
	if (command == "modelcablight")
	{
		// a light of the cab of the vehicle driven switched as its switch switches it: 1 on, 0 off; then which, as TTrain::cab_lights
		// lists them, the lamp of the cab when it isn't given
		int on{0};
		std::size_t which{0};
		words >> on >> which;
		auto const light{TTrain::cab_lights[std::min(which, TTrain::cab_lights.size() - 1)]};
		auto *train{simulation::Train};
		if ((train != nullptr) && (train->CabLightOn(light) != (on != 0)))
		{
			train->ToggleCabLight(light);
		}
		char const *lightstate{": no train"};
		if (train != nullptr)
			lightstate = train->CabLightOn(light) ? ": on" : ": off";
		WriteLog(std::format("SELFTEST modelcablight {} {}{}", on, which, lightstate));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the part picked in the panel of the models: its history, moved and posed
editor_mode::selftest_result editor_mode::selftest_scene_model_pose(std::string_view const command, std::istringstream &words)
{
	if (command == "modelundo" || command == "modelredo" || command == "modelremove")
	{
		auto &panel{ui()->model_panel()};
		auto done{false};
		if (command == "modelundo")
			done = panel.undo();
		else if (command == "modelredo")
			done = panel.redo();
		else
			done = panel.remove_selected();
		WriteLog("SELFTEST " + std::string{command} + (done ? "" : ": nothing done"));
		return selftest_result::handled;
	}
	if (command == "modelmove")
	{
		// the part picked in the model shown moved by an offset in the world, x y z in metres, and turned about the vertical, degrees
		glm::dvec3 offset{0.0};
		double turn{0.0};
		words >> offset.x >> offset.y >> offset.z >> turn;
		auto const done{ui()->model_panel().MoveSelectedForTest(offset, turn)};
		WriteLog(format("SELFTEST modelmove %.3f %.3f %.3f turn %.1f", offset.x, offset.y, offset.z, turn) + (done ? "" : ": not moved"));
		return selftest_result::handled;
	}
	if (command == "modelanimate")
	{
		// Animate chosen in the toolbar: a part which moves is grabbed in the view and dragged up or down
		ui()->model_panel().SetAnimating();
		WriteLog("SELFTEST modelanimate");
		return selftest_result::handled;
	}
	if (command == "modelpose")
	{
		// the part picked in the model shown, or the one above it which moves in the game, shown moved by a value: degrees, or
		// metres when it slides, as Animate and a drag in the view move it
		float value{0.f};
		words >> value;
		auto const moved{ui()->model_panel().PoseSelectedForTest(value)};
		WriteLog(format("SELFTEST modelpose %.2f", value) + (moved.has_value() ? " " + *moved : ": the part doesn't move in the game"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the time, the wind and the fog, the lamps of the scenery model shown
editor_mode::selftest_result editor_mode::selftest_scene_weather(std::string_view const command, std::istringstream &words)
{
	if (command == "daytime")
	{
		// the time of the day, minutes from midnight, as the window of the weather and the time sets it
		int minute{0};
		words >> minute;
		simulation::Time.set_time(simulation::Time.year_day(), minute);
		simulation::Environment.update_moon();
		WriteLog(format("SELFTEST daytime %d", minute));
		return selftest_result::handled;
	}
	if (command == "simtime")
	{
		// the simulation time stands in the editor (Timer::UpdateTimers(true)): moved on by hand, for what goes by it
		double seconds{0.0};
		words >> seconds;
		Timer::set_time(Timer::GetTime() + seconds);
		// the wind blows on with it, in the steps of a frame (the trees and the grass sway in it)
		auto const steps{static_cast<int>(std::ceil(seconds * 30.0))};
		for (int step = 0; step < steps; ++step)
			simulation::Environment.StepWind(static_cast<float>(seconds / steps));
		WriteLog(format("SELFTEST simtime %.3f", Timer::GetTime()));
		return selftest_result::handled;
	}
	if (command == "fog")
	{
		// the visibility, metres, as the window of the weather and the time sets it
		float visibility{0.f};
		words >> visibility;
		Global.fFogEnd = std::clamp(visibility, 10.0f, 50000.0f);
		WriteLog(format("SELFTEST fog %.0f", Global.fFogEnd));
		return selftest_result::handled;
	}
	if (command == "modellamp")
	{
		// a state of a lamp of the scenery model shown picked, as in the list of its lamps
		int lamp{0};
		float state{0.f};
		words >> lamp >> state;
		auto const set{ui()->model_panel().SetLampForTest(lamp, state)};
		WriteLog(format("SELFTEST modellamp %d %.2f", lamp, state) + (set ? std::string{} : ": no such lamp"));
		return selftest_result::handled;
	}
	if (command == "modellamps")
	{
		// the states of the lamps of the scenery model shown, and how bright they're drawn
		WriteLog("SELFTEST modellamps " + ui()->model_panel().LampsForTest());
		return selftest_result::handled;
	}
	if (command == "modelwhere")
	{
		// where in the world the part picked in the model shown is
		if (auto const place{ui()->model_panel().SelectedPlaceForTest()}; place.has_value())
			WriteLog(format("SELFTEST modelwhere %.4f %.4f %.4f facing %.4f %.4f %.4f x %.4f %.4f %.4f", (*place)[0].x, (*place)[0].y, (*place)[0].z, (*place)[1].x, (*place)[1].y, (*place)[1].z, (*place)[2].x, (*place)[2].y, (*place)[2].z));
		else
			WriteLog("SELFTEST modelwhere: nothing picked");
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the parts of the model shown: made, hung on another, written out, their look
editor_mode::selftest_result editor_mode::selftest_scene_model_parts(std::string_view const command, std::istringstream &words)
{
	if ((command == "modelempty") || (command == "modelcopy"))
	{
		// an empty point added under the part picked in the window of the model, or the part copied
		auto &panel{ui()->model_panel()};
		auto const made{command == "modelempty" ? panel.EmptyForTest() : panel.CopyForTest()};
		WriteLog("SELFTEST " + std::string{command} + ": " + made.value_or("not made: " + panel.MessageForTest()) + " | " + panel.TreeForTest());
		return selftest_result::handled;
	}
	if ((command == "modelparent") || (command == "modelpivotto"))
	{
		// the part picked hung on the part of the name, or its pivot put at the origin of that part
		std::string name;
		words >> name;
		auto &panel{ui()->model_panel()};
		auto const done{command == "modelparent" ? panel.ParentForTest(name) : panel.PivotToForTest(name)};
		WriteLog("SELFTEST " + std::string{command} + " " + name + (done ? ": " : ": not done: ") + panel.MessageForTest() + " | " + panel.TreeForTest());
		return selftest_result::handled;
	}
	if (command == "modeltext")
	{
		// the texts Save would write, written into the folder of the path instead, each named after its file
		std::string folder;
		std::getline(words >> std::ws, folder);
		auto &panel{ui()->model_panel()};
		auto const texts{panel.SavedTextsForTest()};
		std::string names;
		for (auto const &[name, text] : texts.value_or(std::vector<std::pair<std::string, std::string>>{}))
		{
			auto flat{name};
			std::ranges::replace(flat, '/', '#');
			std::ofstream file{folder + "/" + flat, std::ios::binary};
			file << text;
			names += " " + flat;
		}
		WriteLog("SELFTEST modeltext " + folder + (texts.has_value() ? ":" + names : ": none: " + panel.MessageForTest()));
		return selftest_result::handled;
	}
	if (command == "modelnodetoo")
	{
		// a light source picked too in the window of the model, as a Ctrl+click picks it
		std::string name;
		words >> name;
		auto const found{ui()->model_panel().PickTooForTest(name)};
		WriteLog("SELFTEST modelnodetoo " + name + (found ? ": " + ui()->model_panel().LightsPickedForTest() : ": not picked"));
		return selftest_result::handled;
	}
	if (command == "modellook")
	{
		// the look of the part picked in the window of the model changed: map, diffuse r g b, glow, opacity, anim or name
		std::string field;
		words >> field;
		std::string value;
		std::getline(words >> std::ws, value);
		auto const look{ui()->model_panel().LookSelectedForTest(field, value)};
		WriteLog("SELFTEST modellook " + field + " " + value + ": " + look.value_or("no look to change"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// busbay <x> <y> <z> <left|right|remove|at <m>|length <m>|depth <m>|shelter <model|none>|rename <name>|stop|nostop|status>: a bay for the buses of the road there
// added, or its last one changed; logs the bays of the road and where their shelters stand
void editor_mode::selftest_busbay(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	std::string action;
	words >> point.x >> point.y >> point.z >> action;
	choose_work_area(work_area::roads);
	auto *road{editor_road::nearest(point, 1.0)};
	road_select(road);
	if (road == nullptr)
	{
		WriteLog("SELFTEST busbay: no road there");
		return;
	}
	auto const &bays{road->definition().busbays};
	if (action == "left" || action == "right")
		road_busbay_add(action == "left");
	else if (std::string value; false == bays.empty() && words >> value)
	{
		auto bay{bays.back()};
		if (action == "shelter")
			road_busbay_shelter(bays.size() - 1, value == "none" ? std::string{} : value);
		else if (action == "rename")
			simulation::State.rename_model(road_busbay_model(bay), value);
		else if (std::map<std::string, float *> const fields{{"at", &bay.at}, {"length", &bay.length}, {"depth", &bay.depth}}; fields.contains(action))
		{
			*fields.at(action) = std::stof(value);
			road_busbay_change(bays.size() - 1, bay);
		}
	}
	else if (action == "remove" && false == bays.empty())
		road_busbay_remove(bays.size() - 1);
	else if ((action == "stop" || action == "nostop") && false == bays.empty())
	{
		auto bay{bays.back()};
		bay.stops = (action == "stop");
		road_busbay_change(bays.size() - 1, bay);
	}
	std::string text;
	for (auto const &bay : bays)
	{
		auto const *model{road_busbay_model(bay)};
		text += " [" + road_busbay::format(bay) + (model != nullptr ? format(" %s at %.2f %.2f %.2f turned %.1f", model->Model() != nullptr ? model->Model()->NameGet().c_str() : "without a model", model->location().x, model->location().y, model->location().z, model->Angles().y) : std::string{}) + "]";
	}
	WriteLog("SELFTEST busbay: " + road->name() + text + std::format(" paths {}+{} ", road->tracks().size(), road->links().size()) + m_roadtool.status);
}

// roadbridge <x> <y> <z> <add|remove|fit|from <m>|to <m>|spans <n>|depth <m>|girders <0|1>|rails <0..2>|status>: a bridge of the road there
// added, or its first one changed; logs the bridges and what the panel says of them
void editor_mode::selftest_roadbridge(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	std::string action;
	double value{0.0};
	words >> point.x >> point.y >> point.z >> action >> value;
	choose_work_area(work_area::roads);
	auto *road{editor_road::nearest(point, 1.0)};
	road_select(road);
	if (road == nullptr)
	{
		WriteLog("SELFTEST roadbridge: no road there");
		return;
	}
	auto const &bridges{road->definition().bridges};
	if (action == "add")
		road_bridge_add();
	else if (action == "remove" && false == bridges.empty())
		road_bridge_remove(0);
	else if (action == "fit" && false == bridges.empty())
		road_bridge_fit(0);
	else if (action != "status" && false == bridges.empty())
	{
		auto bridge{bridges.front()};
		if (action == "from")
			bridge.from = static_cast<float>(value);
		else if (action == "to")
			bridge.to = static_cast<float>(value);
		else if (action == "spans")
			bridge.spans = static_cast<int>(value);
		else if (action == "depth")
			bridge.depth = static_cast<float>(value);
		else if (action == "girders")
			bridge.type = (value > 0.0 ? road_bridge::kind::girders : road_bridge::kind::slab);
		else if (action == "rails")
			bridge.rails = static_cast<road_bridge::railing>(std::clamp(static_cast<int>(value), 0, 2));
		road_bridge_change(0, bridge);
	}
	std::string text;
	for (auto const &bridge : bridges)
	{
		text += " [" + road_bridge::format(bridge) + "]";
		for (auto const &line : road_bridge_look(*road, bridge))
			text += " {" + line + "}";
	}
	WriteLog("SELFTEST roadbridge: " + road->name() + text + " " + m_roadtool.status);
}

// roadsign <x> <y> <z> <left <code> <m>|right <code> <m>|code <code>|at <m>|over|turn|remove|status>: a sign put beside the road there, or
// its first one changed; logs the signs of the road
void editor_mode::selftest_roadsign(std::istringstream &words)
{
	glm::dvec3 point{0.0};
	std::string action;
	std::string value;
	words >> point.x >> point.y >> point.z >> action >> value;
	choose_work_area(work_area::roads);
	auto *road{editor_road::nearest(point, 1.0)};
	road_select(road);
	if (road == nullptr)
	{
		WriteLog("SELFTEST roadsign: no road there");
		return;
	}
	if (double at{0.0}; (action == "left" || action == "right") && words >> at)
		road_sign_add(value, action == "left", at);
	else if (auto const signs{road_signs()}; false == signs.empty())
	{
		auto const &sign{signs.front()};
		if (action == "code")
			road_sign_replace(sign, value);
		else if (action == "at")
			road_sign_move(sign, sign.onleft, std::stod(value));
		else if (action == "over")
			road_sign_move(sign, false == sign.onleft, sign.at);
		else if (action == "turn")
			road_sign_turn(sign);
		else if (action == "remove")
			delete_model(sign.model, false);
	}
	std::string text;
	for (auto const &sign : road_signs())
		text += format(" [%s %s %s at %.1f: %.2f %.2f %.2f turned %.1f]", sign.model->name().c_str(), sign.code.c_str(), sign.onleft ? "left" : "right", sign.at, sign.model->location().x, sign.model->location().y, sign.model->location().z, sign.model->Angles().y);
	WriteLog("SELFTEST roadsign: " + road->name() + text + " " + m_roadtool.status);
}

// the nodes selected, moved and turned
editor_mode::selftest_result editor_mode::selftest_scene_selection(std::string_view const command, std::istringstream &words)
{
	if (command == "modelnode")
	{
		// a node picked in the window of the EU07M model shown
		std::string name;
		words >> name;
		auto const found{ui()->select_model_node(name)};
		WriteLog("SELFTEST modelnode " + name + (found ? "" : ": no such node"));
		return selftest_result::handled;
	}
	if (command == "selectmodel")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		auto *nearest{nearest_model(point)};
		// as a click picks it: a model of a template or of a locked layer has only its model edited
		if ((nearest == nullptr) || (false == modelsClick(nearest)))
		{
			m_node = nearest;
			select_include(0);
			ui()->set_node(m_node);
		}
		WriteLog("SELFTEST selectmodel: " + (nearest != nullptr ? format("%s at %.2f %.2f %.2f", nearest->name().c_str(), nearest->location().x, nearest->location().y, nearest->location().z) : std::string{"none"}));
		return selftest_result::handled;
	}
	if (command == "busbay")
	{
		selftest_busbay(words);
		return selftest_result::handled;
	}
	if (command == "roadbridge")
	{
		selftest_roadbridge(words);
		return selftest_result::handled;
	}
	if (command == "roadsign")
	{
		selftest_roadsign(words);
		return selftest_result::handled;
	}
	if (command == "addmodel")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		auto *nearest{nearest_model(point)};
		select_node(nearest, true);
		WriteLog("SELFTEST addmodel: " + (nearest != nullptr ? format("%s at %.2f %.2f %.2f", nearest->name().c_str(), nearest->location().x, nearest->location().y, nearest->location().z) : std::string{"none"}));
		return selftest_result::handled;
	}
	if (command == "selection")
	{
		std::string text;
		for (auto *node : selection_with_groups())
			text += format(" [%s %.2f %.2f %.2f group %d]", node->name().c_str(), node->location().x, node->location().y, node->location().z, static_cast<int>(node->group()));
		WriteLog("SELFTEST selection:" + text);
		return selftest_result::handled;
	}
	// modelproperties: what the inspector changes of the selected model, and the steps of the history
	if (command == "modelproperties")
	{
		if (auto const *const model{dynamic_cast<TAnimModel *>(m_node)}; model != nullptr)
			WriteLog(std::format("SELFTEST modelproperties: [{}] at {:.3f} {:.3f} {:.3f} angles {:.3f} {:.3f} {:.3f} scale {:.3f} {:.3f} {:.3f} steps {}", model->name(), model->location().x, model->location().y, model->location().z,
			                     model->Angles().x, model->Angles().y, model->Angles().z, model->Scale().x, model->Scale().y, model->Scale().z, m_history.size()));
		return selftest_result::handled;
	}
	// contextcard [on|off]: the card of the right mouse button turned on or off for the run, without saving the setting; then
	// whether it is shown, where, and what it is of
	if (command == "contextcard")
	{
		if (std::string turn; words >> turn)
			EditorSettings.context_card(turn == "on");
		auto const &card{contextCard};
		WriteLog(std::format("SELFTEST contextcard: on {} shown {} at {:.0f} {:.0f} - {:.0f} {:.0f} of [{}] include {}, work area {}, the mouse over the ui {}", EditorSettings.context_card() ? 1 : 0, card.shown ? 1 : 0, card.low.x, card.low.y,
		                     card.high.x, card.high.y, card.shown && card.node != nullptr ? card.node->name() : std::string{}, card.shown ? static_cast<int>(card.instance) : 0, static_cast<int>(current_work_area()),
		                     ImGui::GetIO().WantCaptureMouse ? 1 : 0));
		return selftest_result::handled;
	}
	if (command == "moveselection" && m_node != nullptr)
	{
		glm::dvec3 offset{0.0};
		words >> offset.x >> offset.y >> offset.z;
		selection_snapshots(EditorSnapshot::Action::Move);
		auto const before{m_node->location()};
		m_editor.translate(m_node, before + offset, true);
		selection_follow(m_node->location() - before, glm::vec3(0.0f), m_node->location());
		return selftest_result::handled;
	}
	if (command == "turnselection" && m_node != nullptr)
	{
		float degrees{0.0f};
		words >> degrees;
		selection_snapshots(EditorSnapshot::Action::Rotate);
		glm::vec3 const turned{0.0f, degrees, 0.0f};
		m_editor.rotate(m_node, turned, 0.0f);
		selection_follow(glm::dvec3(0.0), turned, m_node->location());
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the selection copied, grouped and deleted, an include selected by a point
editor_mode::selftest_result editor_mode::selftest_scene_selection_keys(std::string_view const command, std::istringstream &words)
{
	if (command == "copy")
	{
		copy_selection();
		return selftest_result::handled;
	}
	if (command == "paste")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.y >> point.z;
		paste_clipboard(point);
		return selftest_result::handled;
	}
	if (command == "group")
	{
		group_selection();
		return selftest_result::handled;
	}
	if (command == "ungroup")
	{
		ungroup_selection();
		return selftest_result::handled;
	}
	if (command == "drop")
	{
		drop_selection_to_ground();
		return selftest_result::handled;
	}
	if (command == "delete")
	{
		delete_selected();
		return selftest_result::handled;
	}
	if (command == "selectinclude")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		scene::instance_handle nearest{0};
		auto best{50.0};
		m_node = nullptr;
		for (scene::instance_handle instance = 1; instance <= scene::Layers.instance_count(); ++instance)
		{
			if (false == scene::Layers.removable(instance))
				continue;
			select_include(instance);
			bend_source source;
			if (false == bend_source_of_selection(source))
				continue;
			auto const at{glm::dvec3(source.transform[3])};
			auto const distance{glm::length(glm::dvec2{at.x - point.x, at.z - point.z})};
			if (distance < best)
			{
				best = distance;
				nearest = instance;
			}
		}
		select_include(nearest);
		WriteLog("SELFTEST selectinclude: " + (nearest != 0 ? *scene::Layers.instance(nearest).file : std::string{"none"}));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the include selected and the box of the model selected
editor_mode::selftest_result editor_mode::selftest_scene_include(std::string_view const command, std::istringstream &words)
{
	if (command == "moveinclude" && m_instance != 0)
	{
		// the include selected moved on the plane by its parameters of the place (the second and the fourth), as its panel does
		glm::dvec2 offset{0.0};
		words >> offset.x >> offset.y;
		std::string file;
		std::vector<std::string> values;
		if (false == editor_includes::parse_directive(scene::Layers.directive(m_instance), file, values) || values.size() < 4)
		{
			WriteLog("SELFTEST moveinclude: the directive of the include doesn't read");
			return selftest_result::handled;
		}
		values[1] = format("%.3f", std::strtod(values[1].c_str(), nullptr) + offset.x);
		values[3] = format("%.3f", std::strtod(values[3].c_str(), nullptr) + offset.y);
		auto const directive{editor_includes::compose_directive(file, values)};
		set_include_directive(m_instance, directive);
		WriteLog("SELFTEST moveinclude: " + directive);
		return selftest_result::handled;
	}
	if (command == "includeparam")
	{
		// a parameter of the selected include set, as its field in the panel sets it; logs the directive and its models shown
		std::size_t index{0};
		std::string value;
		words >> index >> value;
		if (m_instance == 0 || index >= m_include.values.size())
		{
			WriteLog("SELFTEST includeparam: no such parameter");
			return selftest_result::handled;
		}
		m_include.values[index] = value;
		apply_include();
		m_include_gesture = false;
		auto const instance{m_instance};
		auto const shown{std::ranges::count_if(simulation::Instances.sequence(), [instance](TAnimModel const *Model) { return Model != nullptr && Model->m_instance == instance && Model->visible(); })};
		WriteLog(format("SELFTEST includeparam: %s, %d models shown", scene::Layers.directive(instance).c_str(), static_cast<int>(shown)));
		return selftest_result::handled;
	}
	if (command == "modelbox")
	{
		auto const *model{dynamic_cast<TAnimModel *>(m_node)};
		bend_source source;
		if (model == nullptr || false == bend_source_of_selection(source))
		{
			WriteLog("SELFTEST modelbox: no model selected");
			return selftest_result::handled;
		}
		scene::node_data data;
		sweep_node probe{data};
		sweep_node::state state;
		state.model = source.file;
		state.skin = source.skin;
		state.scale = source.scale;
		probe.define(state);
		glm::dvec3 boxlow{std::numeric_limits<double>::max()};
		glm::dvec3 boxhigh{-std::numeric_limits<double>::max()};
		for (auto const &item : probe.items())
		{
			auto const transform{source.transform * glm::scale(glm::dmat4(1.0), source.scale) * item.transform};
			grow_box_by_model(*item.model, transform, boxlow, boxhigh);
		}
		WriteLog(format("SELFTEST modelbox: %.2f %.2f %.2f - %.2f %.2f %.2f", boxlow.x, boxlow.y, boxlow.z, boxhigh.x, boxhigh.y, boxhigh.z));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the keys and the events queued
editor_mode::selftest_result editor_mode::selftest_scene_keys(std::string_view const command, std::istringstream &words)
{
	if (command == "key")
	{
		std::string key;
		std::string action;
		std::string mods;
		words >> key >> action >> mods;
		if (key == "RMB")
			m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT, action == "press" ? GLFW_PRESS : GLFW_RELEASE);
		else
		{
			auto const code{selftest_key_code(key)};
			auto held{0};
			if (mods == "ctrl")
				held = GLFW_MOD_CONTROL;
			else if (mods == "shift")
				held = GLFW_MOD_SHIFT;
			on_key(code, 0, action == "press" ? GLFW_PRESS : GLFW_RELEASE, held);
		}
		WriteLog(format("SELFTEST key %s %s %s: camera %.2f %.2f %.2f, key S %d, right button %d", key.c_str(), action.c_str(), mods.c_str(), Camera.Pos.x, Camera.Pos.y, Camera.Pos.z, static_cast<int>(input::keys[GLFW_KEY_S]), m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT)));
		return selftest_result::handled;
	}
	if (command == "event")
	{
		std::string name;
		words >> name;
		auto *namedEvent{simulation::Events.FindEvent(name)};
		if (namedEvent != nullptr)
			simulation::Events.AddToQuery(namedEvent, nullptr);
		WriteLog("SELFTEST event " + name + (namedEvent != nullptr ? " queued" : ": no such event"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the events run, the channels and the clips of the models, the memory
editor_mode::selftest_result editor_mode::selftest_scene_events(std::string_view const command, std::istringstream &words)
{
	if (command == "eventrun")
	{
		std::string name;
		words >> name;
		auto *foundEvent{simulation::Events.FindEvent(name)};
		if (foundEvent != nullptr)
		{
			foundEvent->init();
			foundEvent->run();
		}
		WriteLog("SELFTEST eventrun " + name + (foundEvent != nullptr ? " run" : ": no such event"));
		return selftest_result::handled;
	}
	if (command == "channel")
	{
		std::string node;
		std::string name;
		float value{0.f};
		words >> node >> name >> value;
		auto *model{simulation::Instances.find(node)};
		auto const set{(model != nullptr) && model->set_channel(name, value)};
		WriteLog(format("SELFTEST channel %s %s %.3f: %s", node.c_str(), name.c_str(), value, set ? "set" : "no such channel"));
		return selftest_result::handled;
	}
	if (command == "clip")
	{
		std::string node;
		std::string name;
		float speed{1.f};
		words >> node >> name;
		words >> speed;
		if (words.fail())
			speed = 1.f;
		auto *model{simulation::Instances.find(node)};
		auto const started{(model != nullptr) && model->play_clip(name, speed)};
		WriteLog(format("SELFTEST clip %s %s: %s", node.c_str(), name.c_str(), started ? "playing" : "no such clip"));
		return selftest_result::handled;
	}
	if (command == "memory")
	{
		// what the process and its parts keep in memory (rendering/common/memoryreport.h), a line of the log for each part
		std::string label;
		words >> label;
		for (auto const &line : GfxRenderer->Memory_Lines())
			WriteLog(std::format("SELFTEST memory {}: {}", label, line));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the streaming of the models, a submodel animated, the memory cells, the windows of the sceneries, the changes not saved
editor_mode::selftest_result editor_mode::selftest_scene_streaming(std::string_view const command, std::istringstream &words)
{
	if (command == "modelstream")
	{
		// the streaming of the geometry (modelstreaming): evict lets go of the geometry of every streamed model which isn't kept for
		// good, as if they were unused for long, wait hands over the loads asked for, stats tells what the streamer holds
		std::string action;
		words >> action;
		auto &streamer{gfx::geometry_streamer::instance()};
		if (action == "evict")
			WriteLog(std::format("SELFTEST modelstream evict: {} banks let go of", streamer.evict_all()));
		else if (action == "wait")
			WriteLog(std::format("SELFTEST modelstream wait: {} loads left", streamer.finish(std::chrono::seconds{30})));
		auto const prefetch{gfx::model_prefetch::instance().take_timing()};
		WriteLog(std::format("SELFTEST modelstream {}: prefetch {} passes, {:.1f} ms in all, the longest {:.2f} ms, textures asked for {} instances", action, prefetch.passes,
		                     prefetch.total, prefetch.longest, prefetch.textures));
		auto const stats{streamer.stats()};
		WriteLog(std::format("SELFTEST modelstream {}: {} banks with {} bytes, {} pending, {} loaded, {} let go of, {} failed", action, stats.resident, stats.bytes, stats.pending, stats.loaded,
		                     stats.evicted, stats.failed));
		return selftest_result::handled;
	}
	if (command == "animate")
	{
		std::string node;
		std::string submodel;
		glm::vec3 angles{0.f};
		words >> node >> submodel >> angles.x >> angles.y >> angles.z;
		auto *model{simulation::Instances.find(node)};
		auto container{model != nullptr ? model->GetContainer(submodel) : nullptr};
		if (container != nullptr)
		{
			container->WillBeAnimated();
			container->SetRotateAnim(angles, 1000.0);
		}
		WriteLog(format("SELFTEST animate %s %s: %s", node.c_str(), submodel.c_str(), container != nullptr ? "turning" : "no such submodel"));
		return selftest_result::handled;
	}
	if (command == "memcell")
	{
		std::string name;
		words >> name;
		auto const *cell{simulation::Memory.find(name)};
		WriteLog("SELFTEST memcell " + name + (cell != nullptr ? format(": %s %.1f %.1f", cell->Text().c_str(), cell->Value1(), cell->Value2()) : std::string{": none"}));
		return selftest_result::handled;
	}
	if (command == "newscenerypopup")
	{
		m_newscenery_asked = true;
		return selftest_result::handled;
	}
	if (command == "openscenerypopup")
	{
		m_openscenery_asked = true;
		*std::format_to_n(m_openscenery_search.data(), m_openscenery_search.size() - 1, "zz_").out = '\0';
		return selftest_result::handled;
	}
	// unsaved: whether the scenery has changes not saved, as the question before leaving tells it
	if (command == "unsaved")
	{
		WriteLog(std::string{"SELFTEST unsaved: "} + (unsaved() ? "yes" : "no"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the files of the scenery and their journal, the window of the repository opened
editor_mode::selftest_result editor_mode::selftest_scene_files(std::string_view const command, std::istringstream & /*words*/)
{
	// sceneryfiles: what the version control of the scenery keeps of it, a path to a line
	if (command == "sceneryfiles")
	{
		auto const tracked{trackedFiles()};
		WriteLog(std::format("SELFTEST sceneryfiles: {} files, {} folders", tracked.files.size(), tracked.folders.size()));
		for (auto const &file : tracked.files)
			WriteLog("SELFTEST sceneryfiles file: " + file);
		for (auto const &folder : tracked.folders)
			WriteLog("SELFTEST sceneryfiles folder: " + folder);
		return selftest_result::handled;
	}
	// journalwaiting: the files the saves wrote which wait for the next version of the scenery
	if (command == "journalwaiting")
	{
		auto const scenario{std::filesystem::path{Global.asCurrentSceneryPath} / std::filesystem::path{Global.SceneryFile}.lexically_normal()};
		std::string list;
		for (auto const &file : scenery_journal::Waiting(scenario))
			list += (list.empty() ? "" : ", ") + file;
		WriteLog("SELFTEST journalwaiting: " + list);
		return selftest_result::handled;
	}
	// repository: File > Repository opened
	if (command == "repository")
	{
		repositoryWindow.asked = true;
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the window of the repository
editor_mode::selftest_result editor_mode::selftest_scene_repository(std::string_view const command, std::istringstream &words)
{
	using enum editor_selftest_result;
	// repositorywait: the window waited for until git or svn is done, then what it shows
	if (command == "repositorywait")
	{
		if (repositoryWindow.asked || repositoryWindow.pending.valid())
			return again;
		auto const &state{repositoryWindow};
		std::string tool{"none"};
		if (state.repository.has_value())
			tool = state.repository->Tool() == scenery_vcs::VcsTool::git ? "git" : "svn";
		WriteLog(std::format(R"(SELFTEST repository: {}, {} changes, {} not pushed, {} updated{}, error "{}", status "{}")", tool, state.changes.size(), state.unpushed.value_or(-1), state.updated.size(),
		                     state.reloadNeeded ? " (to be opened again)" : "", state.error, state.status));
		for (auto const &entry : state.changes)
			WriteLog(std::format("SELFTEST repository change: {} {} {}", entry.chosen ? '+' : '-', static_cast<int>(entry.change.kind), entry.change.path));
		return handled;
	}
	// repositorypull, repositorypush: the buttons Pull (Update) and Push of the window
	if (command == "repositorypull")
	{
		repositoryPull();
		return handled;
	}
	if (command == "repositorypush")
	{
		repositoryPush();
		return handled;
	}
	// repositorycommit <message>: the changes chosen in the window committed with the message
	if (command == "repositorycommit")
	{
		std::getline(words >> std::ws, repositoryWindow.message);
		repositoryCommit();
		return handled;
	}
	return unhandled;
}

// the windows of the interface, the array, another scenery opened
editor_mode::selftest_result editor_mode::selftest_scene_windows(std::string_view const command, std::istringstream &words)
{
	// saveversion: File > Save version opened
	if (command == "saveversion")
	{
		m_saveversion.asked = true;
		return selftest_result::handled;
	}
	// type <text>: the text typed into the field which has the focus of the interface
	if (command == "type")
	{
		std::string text;
		std::getline(words >> std::ws, text);
		ImGui::GetIO().AddInputCharactersUTF8(text.c_str());
		return selftest_result::handled;
	}
	// leaveask: the program asked to close with changes not saved, as hold_quit() does it outside of a script
	if (command == "leaveask")
	{
		m_leave_asked = true;
		return selftest_result::handled;
	}
	// escape press|release: the Escape key as the windows of the interface get it (the key command gives it to the editor)
	if (command == "escape")
	{
		std::string action;
		words >> action;
		ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, action != "release");
		return selftest_result::handled;
	}
	// popups: which of the windows of the scenery are open
	if (command == "popups")
	{
		WriteLog("SELFTEST popups: " + scenery_windows_text());
		return selftest_result::handled;
	}
	// array <count>: an array of the selected model, made, or its count changed while it follows the settings
	if (command == "array")
	{
		int count{2};
		words >> count;
		m_array.settings.count = count;
		if (false == array_live())
			make_array();
		WriteLog(std::format("SELFTEST array: {} live={} {}", count, array_live() ? 1 : 0, m_array.status));
		return selftest_result::handled;
	}
	if (command == "openscenery")
	{
		std::string name;
		words >> name;
		WriteLog(restart_editor(name) ? "SELFTEST openscenery: started " + name : "SELFTEST openscenery: failed");
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the history, the classic trees converted, the log
editor_mode::selftest_result editor_mode::selftest_scene_history(std::string_view const command, std::istringstream &words)
{
	if (command == "undo")
	{
		undo_last();
		// undo <name>: the record of that name as it is after it, a slip laid again back of its template
		std::string name;
		words >> name;
		std::string what;
		if (false == name.empty())
		{
			auto const &records{switch_store::records()};
			auto const known{std::ranges::find_if(records, [&name](switch_store::record const &Entry) { return Entry.name == name; })};
			what = known != records.end() ? format(": %s %s, %zu parts", known->kind.c_str(), switch_store::label(*known).c_str(), known->parts.size()) : ": no record " + name;
		}
		WriteLog("SELFTEST undo" + what);
		return selftest_result::handled;
	}
	if (command == "treegenxclassic")
	{
		m_treegenx.scope = 1;
		auto const start{std::chrono::steady_clock::now()};
		treegenx_convert_classic();
		WriteLog(std::format("SELFTEST treegenxclassic: {} in {:.2f} s", m_treegenx_status, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()));
		return selftest_result::handled;
	}
	if (command == "redo")
	{
		redo_last();
		WriteLog("SELFTEST redo");
		return selftest_result::handled;
	}
	if (command == "log")
	{
		std::string text;
		std::getline(words, text);
		WriteLog("SELFTEST" + text);
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

editor_mode::selftest_result editor_mode::selftest_scene(std::string_view const command, std::istringstream &words)
{
	for (auto const group : {&editor_mode::selftest_scene_camera, &editor_mode::selftest_scene_tracks, &editor_mode::selftest_scene_measure, &editor_mode::selftest_scene_view, &editor_mode::selftest_scene_input, &editor_mode::selftest_scene_layers, &editor_mode::selftest_scene_look, &editor_mode::selftest_scene_menus, &editor_mode::selftest_scene_commands, &editor_mode::selftest_scene_map, &editor_mode::selftest_scene_model_lights, &editor_mode::selftest_scene_model_cab, &editor_mode::selftest_scene_model_pose, &editor_mode::selftest_scene_weather, &editor_mode::selftest_scene_model_parts, &editor_mode::selftest_scene_selection, &editor_mode::selftest_scene_selection_keys, &editor_mode::selftest_scene_include, &editor_mode::selftest_scene_keys, &editor_mode::selftest_scene_events, &editor_mode::selftest_scene_streaming, &editor_mode::selftest_scene_files, &editor_mode::selftest_scene_repository, &editor_mode::selftest_scene_windows, &editor_mode::selftest_scene_history})
		if (auto const result{(this->*group)(command, words)}; result != selftest_result::unhandled)
			return result;
	return selftest_result::unhandled;
}
