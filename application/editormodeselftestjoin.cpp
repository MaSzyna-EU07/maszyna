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
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "scene/sceneterrain.h"
#include "editor/editorSpeed.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <fstream>
#include <map>
#include <random>
#include <span>
#include <sstream>
#include <string_view>
#include <array>
#include "application/editormodeselftest.h"
#include "application/editormodetrackshared.h"

namespace
{
// the paths made between the ends and how they meet, told in the log; heading, previous: of the end they go on from, b: the target
void log_joined_paths(std::string const &command, std::span<TTrack *const> const created, glm::dvec2 heading, glm::dvec3 previous, glm::dvec3 const &b)
{
	for (auto const *track : created)
	{
		auto const &path{track->m_paths.front()};
		geometry::bezier const curve{path};
		auto const begin{glm::normalize(geometry::plan_of(curve.first(0.0)))};
		auto const finish{glm::normalize(geometry::plan_of(curve.first(1.0)))};
		WriteLog(format("SELFTEST %s path %s: L %.2f m, R %.1f m, rolls %.2f %.2f, kink %.4f deg, step %.4f m", command.c_str(), track->name().c_str(), curve.plan_length(), static_cast<double>(path.radius),
		                static_cast<double>(path.rolls[0]), static_cast<double>(path.rolls[1]), glm::degrees(std::abs(geometry::signed_angle(heading, begin))), glm::distance(previous, path.points[segment_data::point::start])));
		heading = finish;
		previous = path.points[segment_data::point::end];
	}
	if (false == created.empty())
		WriteLog(format("SELFTEST %s end: %.3f m from the target", command.c_str(), geometry::plan_distance(previous, b)));
}

// every free end of the rails: where, the way out of it and the curvature of its track as it would go on beyond it
void log_free_ends()
{
	for (auto const &end : editor_track::free_ends(nullptr, 1, glm::dvec3{0.0}, 1e7, {}))
	{
		auto const bend{editor_track::bend_at(*end.track, end.position)};
		auto const curvature{bend.has_value() ? bend->curvature : 0.0};
		WriteLog(format("SELFTEST freeend %s[%d].%s: %.3f %.3f %.3f, out %.6f %.6f, k %.6f (R %.1f), roll %.3f", end.track->name().c_str(), end.point.path, end.point.kind == editor_track::point_kind::end ? "end" : "start", end.position.x, end.position.y,
		                end.position.z, bend.has_value() ? bend->direction.x : 0.0, bend.has_value() ? bend->direction.y : 0.0, curvature, std::abs(curvature) > 1e-9 ? 1.0 / std::abs(curvature) : 0.0, bend.has_value() ? bend->roll : 0.0));
	}
}

// two ends of paths of different tracks which meet on the plan
bool ends_meet(auto const &one, auto const &other)
{
	return one.track != other.track && geometry::plan_distance(one.point, other.point) < 0.05;
}

// how the tracks and switches lie on the ground and on each other
struct fit_check
{
	struct joint_end
	{
		TTrack const *track;
		int path;
		glm::dvec3 point;
		double grade; // rising out of the joint
	};
	std::string label;
	std::vector<joint_end> ends;
	double track_low{1e9};
	double track_high{-1e9};
	double switch_low{1e9};
	double switch_high{-1e9};
	int switches{0};
	int faults{0};
	int joints{0};
	double worst_step{0.0};
	double worst_kink{0.0};

	// the grades at the ends of the paths of the track and the rails over the ground, clearance: takes the height over it at a point
	void add_track(TTrack const *track, auto const &clearance)
	{
		auto const isswitch{track->eType == tt_Switch};
		switches += isswitch ? 1 : 0;
		for (int index = 0; index < static_cast<int>(track->m_paths.size()); ++index)
		{
			geometry::bezier const curve{track->m_paths[index]};
			auto const grade_at = [&curve](double const T, double const Sign) {
				auto const first{curve.first(T)};
				return Sign * first.y / std::max(1e-6, std::hypot(first.x, first.z));
			};
			ends.emplace_back(track, index, curve.point(0.0), grade_at(0.0, 1.0));
			ends.emplace_back(track, index, curve.point(1.0), grade_at(1.0, -1.0));
			for (int tenth = 0; tenth < 10; ++tenth)
				clearance(curve.point(0.05 + 0.1 * tenth), isswitch ? switch_low : track_low, isswitch ? switch_high : track_high);
		}
		if (isswitch && track->m_paths.size() >= 2)
			check_plane(track);
	}

	// the two paths of a switch off one plane
	void check_plane(TTrack const *track)
	{
		// the far end of the second path against the first as far along it, in its plane or on the vertical curve it lies on
		geometry::bezier const main{track->m_paths[0]};
		geometry::bezier const branch{track->m_paths[1]};
		auto const chord{geometry::plan_of(main.point(1.0) - main.point(0.0))};
		auto const along{glm::dot(geometry::plan_of(branch.point(1.0) - main.point(0.0)), chord) / std::max(1e-9, glm::dot(chord, chord))};
		auto const last{main.first(1.0)};
		// a second path reaching past the end of the first against the grade the first ends with
		auto const off{branch.point(1.0).y - (main.point(std::clamp(along, 0.0, 1.0)).y + std::max(0.0, along - 1.0) * glm::length(chord) * last.y / std::max(1e-6, std::hypot(last.x, last.z)))};
		if (std::abs(off) > 0.03)
		{
			++faults;
			WriteLog(format("SELFTEST fitcheck %s FAULT switch %s off its plane by %.3f m", label.c_str(), track->name().c_str(), off));
		}
	}

	// the steps and the kinks of the grade at the joints
	void check_joints()
	{
		for (std::size_t a = 0; a < ends.size(); ++a)
			for (std::size_t b = a + 1; b < ends.size(); ++b)
				if (ends_meet(ends[a], ends[b]))
					check_joint(ends[a], ends[b]);
	}

	void check_joint(joint_end const &one, joint_end const &other)
	{
		++joints;
		auto const step{std::abs(one.point.y - other.point.y)};
		// the same grade seen from the other side has the other sign
		auto const kink{std::abs(one.grade + other.grade) * 1000.0};
		worst_step = std::max(worst_step, step);
		worst_kink = std::max(worst_kink, kink);
		if (step > 0.01 || kink > 3.0)
		{
			++faults;
			WriteLog(format("SELFTEST fitcheck %s FAULT joint %s / %s at %.1f %.1f: step %.3f m, grade break %.1f permille", label.c_str(), one.track->name().c_str(), other.track->name().c_str(), one.point.x, one.point.z, step, kink));
		}
	}

	void log() const
	{
		WriteLog(format("SELFTEST fitcheck %s: %d switches, %d joints, %d faults, worst step %.3f m, grade break %.1f permille; rails over the ground: tracks %.2f..%.2f m, switches %.2f..%.2f m", label.c_str(), switches, joints, faults, worst_step, worst_kink, track_low, track_high, switch_low, switch_high));
	}
};

// the tracks side by side under 5.1 m apart against one grade line, tracks over 2 m apart in height lying on another level
struct beside_check
{
	using spot = std::tuple<glm::dvec3, glm::dvec2, TTrack const *>;
	std::map<std::pair<int, int>, std::vector<spot>> beside;
	double beside_worst{0.0};
	std::size_t beside_pairs{0};
	std::size_t beside_off{0};

	void add_path(TTrack const *track, segment_data const &path)
	{
		geometry::bezier const curve{path};
		auto const places{std::max(1, static_cast<int>(geometry::chord_length(path) / 5.0))};
		for (int i = 0; i < places; ++i)
		{
			auto const place{curve.point((i + 0.5) / places)};
			beside[{static_cast<int>(std::floor(place.x / 10.0)), static_cast<int>(std::floor(place.z / 10.0))}].emplace_back(place, geometry::plan_of(curve.first((i + 0.5) / places)), track);
		}
	}

	void add_track(TTrack const *track)
	{
		for (auto const &path : track->m_paths)
			add_path(track, path);
	}

	// the place against the ones of a cell
	void compare(spot const &here, std::vector<spot> const &others)
	{
		auto const &[place, way, track]{here};
		for (auto const &[next_place, next_way, next_track] : others)
		{
			if (next_track == track || geometry::plan_distance(next_place, place) >= 5.1 || std::abs(glm::dot(way, next_way)) < 0.985 * glm::length(way) * glm::length(next_way))
				continue;
			auto const difference{std::abs(next_place.y - place.y)};
			if (difference > 2.0)
				continue;
			++beside_pairs;
			beside_off += difference > 0.05 ? 1 : 0;
			beside_worst = std::max(beside_worst, difference);
		}
	}

	// the place against the ones of its cell and the cells around it
	void compare_around(std::pair<int, int> const &cell, spot const &here)
	{
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				if (auto const other{beside.find({cell.first + dx, cell.second + dz})}; other != beside.end())
					compare(here, other->second);
	}

	void run(std::string const &label)
	{
		for (auto const *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved && false == track->m_paths.empty() && (track->iCategoryFlag & 15) == 1)
				add_track(track);
		for (auto const &[cell, places] : beside)
			for (auto const &here : places)
				compare_around(cell, here);
		WriteLog(format("SELFTEST fitcheck %s beside: %zu pairs of places under 5.1 m apart, %zu over 5 cm apart in height, worst %.3f m", label.c_str(), beside_pairs, beside_off, beside_worst));
	}
};

// the cant at every joint of plain tracks, in mm across the gauge, a jump logged as a fault, and the steepest ramp of a path
void log_cants(std::string const &label, double const gauge)
{
	auto const mm = [gauge](double const Roll) { return gauge * std::sin(glm::radians(Roll)); };
	struct joint_end
	{
		TTrack const *track;
		glm::dvec3 point;
		double roll; // as the path runs out of the joint
	};
	std::vector<joint_end> ends;
	auto steepest{0.0};
	std::string steepest_name;
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.empty())
			continue;
		auto const &path{track->m_paths.front()};
		ends.emplace_back(track, path.points[segment_data::point::start], path.rolls[0]);
		ends.emplace_back(track, path.points[segment_data::point::end], -path.rolls[1]);
		auto const length{std::max(0.01, geometry::chord_length(path))};
		if (auto const ramp{std::abs(mm(path.rolls[1]) - mm(path.rolls[0])) / length}; ramp > steepest)
		{
			steepest = ramp;
			steepest_name = track->name();
		}
	}
	int joints{0};
	int faults{0};
	for (std::size_t a = 0; a < ends.size(); ++a)
		for (std::size_t b = a + 1; b < ends.size(); ++b)
		{
			if (false == ends_meet(ends[a], ends[b]))
				continue;
			++joints;
			// the same cant seen from the other side has the other sign
			auto const jump{std::abs(mm(ends[a].roll) + mm(ends[b].roll))};
			if (jump > 1.0)
			{
				++faults;
				WriteLog(format("SELFTEST cantcheck %s FAULT %s / %s at %.2f %.2f: %.1f mm against %.1f mm, jump %.1f mm", label.c_str(), ends[a].track->name().c_str(), ends[b].track->name().c_str(), ends[a].point.x, ends[a].point.z, mm(ends[a].roll),
				                -mm(ends[b].roll), jump));
			}
		}
	WriteLog(format("SELFTEST cantcheck %s: %d joints, %d faults, steepest ramp %.2f mm/m on %s", label.c_str(), joints, faults, steepest, steepest_name.c_str()));
}

// the end of the path of the track nearer the point than the nearest one so far
void nearer_path_end(TTrack const *track, glm::dvec3 const &given, double &nearest, glm::dvec3 &point)
{
	for (auto const &path : track->m_paths)
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			if (auto const distance{geometry::plan_distance(path.points[index], given)}; distance < nearest)
			{
				nearest = distance;
				point = path.points[index];
			}
}

// the end of a path nearest the point, within 3 m; the point itself with none
glm::dvec3 nearest_path_end(glm::dvec3 const &given)
{
	auto point{given};
	auto nearest{3.0};
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			nearer_path_end(track, given, nearest, point);
	return point;
}

// a path meeting others at a point
struct meeting
{
	TTrack const *track;
	int path;
	bool atend;
	double curvature; // as the path goes away from the point
	double roll;
	glm::dvec2 out;
};

// the path of the index of the track at the point with its end, or with its start
std::optional<meeting> meeting_at(TTrack const *track, int const i, bool const atend, glm::dvec3 const &point)
{
	auto const &path{track->m_paths[i]};
	if (geometry::plan_distance(path.points[atend ? segment_data::point::end : segment_data::point::start], point) > 0.05)
		return std::nullopt;
	geometry::bezier const curve{path};
	auto const first{curve.first(atend ? 1.0 : 0.0)};
	auto const second{curve.second(atend ? 1.0 : 0.0)};
	auto const speed{std::hypot(first.x, first.z)};
	if (speed < 1e-9)
		return std::nullopt;
	auto const curvature{(first.x * second.z - first.z * second.x) / (speed * speed * speed)};
	glm::dvec2 const along{first.x / speed, first.z / speed};
	return meeting{track, i, atend, atend ? -curvature : curvature, static_cast<double>(atend ? path.rolls[1] : path.rolls[0]), atend ? -along : along};
}

// the paths of the track meeting at the point put after the others
void add_meetings(TTrack const *track, glm::dvec3 const &point, std::vector<meeting> &meetings)
{
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
		for (auto const atend : {false, true})
			if (auto const met{meeting_at(track, i, atend, point)})
				meetings.push_back(*met);
}

// the paths meeting at the point
std::vector<meeting> meetings_at(glm::dvec3 const &point)
{
	std::vector<meeting> meetings;
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		add_meetings(track, point, meetings);
	}
	return meetings;
}

// the curvature of each of the paths, signed the way the first one runs into the point, and the jumps of the curvature and of the
// direction from the ones before the point to the ones after it, told in the log
void log_meetings(std::vector<meeting> const &meetings)
{
	auto const into{-meetings.front().out};
	std::vector<std::pair<double, glm::dvec2>> before;
	std::vector<std::pair<double, glm::dvec2>> after;
	for (auto const &each : meetings)
	{
		auto const leaving{glm::dot(each.out, into) > 0.0};
		auto const curvature{leaving ? each.curvature : -each.curvature};
		(leaving ? after : before).emplace_back(curvature, leaving ? each.out : -each.out);
		WriteLog(format("SELFTEST curvejoint %s[%d].%s: %s, k %.6f (R %.1f), roll %.3f", each.track->name().c_str(), each.path, each.atend ? "end" : "start", leaving ? "after" : "before", curvature, std::abs(curvature) > 1e-9 ? 1.0 / std::abs(curvature) : 0.0, each.roll));
	}
	for (auto const &[k0, d0] : before)
		for (auto const &[k1, d1] : after)
			WriteLog(format("SELFTEST curvejoint jump: k %.6f -> %.6f, by %.6f 1/m (%.1f%%), kink %.4f deg", k0, k1, k1 - k0, std::abs(k0) > 1e-9 ? 100.0 * std::abs(k1 - k0) / std::abs(k0) : 0.0, glm::degrees(std::abs(geometry::signed_angle(d0, d1)))));
}

// the curve of a line laid: its radii, transitions, cant and tangents
std::string curve_text(alignment::curve_report const &curve, alignment::design const &design)
{
	auto text{format(", %s R %.1f", curve.spirals ? "spirals" : "arc", curve.radius)};
	for (auto const radius : curve.radii)
		text += format("/%.1f", radius);
	text += format(", L %.1f/%.1f, cant %.0f, deflection %.3f deg, tangents %.1f/%.1f, arc %.1f m, norms %d", curve.transition_in, curve.transition_out, curve.cant, glm::degrees(curve.deflection), curve.tangent_in, curve.tangent_out, curve.arc_length,
	               alignment::meets_norms(curve, design) ? 1 : 0);
	return text;
}

// the share of the noise the point of the count is shifted by across the line
double noise_share(int const count)
{
	if (count % 3 == 0)
		return 1.0;
	return count % 3 == 1 ? -0.6 : 0.2;
}

// a line of known curves followed from a point the way of its heading
struct followed_line
{
	glm::dvec2 position{0.0};
	double heading{0.0};
	double chainage{0.0};
	std::vector<glm::dvec2> along;
	std::vector<glm::dvec2> across;

	// segments: of the curvature going evenly from the first to the second over the length; a point kept every spacing metres
	void follow(std::vector<std::array<double, 3>> const &segments, double const sense, double const spacing)
	{
		auto next{spacing};
		for (auto const &[from, to, length] : segments)
		{
			auto const steps{std::max(1, static_cast<int>(std::ceil(length / 0.05)))};
			auto const step{length / steps};
			auto const start{heading};
			auto const angle = [start, from = from * sense, to = to * sense, length = length](double const S) { return start + from * S + (to - from) * S * S / (2.0 * length); };
			for (int i = 0; i < steps; ++i)
			{
				auto const middle{angle((i + 0.5) * step)};
				position += glm::dvec2{std::cos(middle), std::sin(middle)} * step;
				chainage += step;
				if (chainage >= next - 1e-6)
				{
					auto const now{angle((i + 1) * step)};
					along.push_back(position);
					across.emplace_back(glm::dvec2{-std::sin(now), std::cos(now)});
					next += spacing;
				}
			}
			heading = angle(length);
		}
	}
};

// the free end nearest the point on the plan, whatever the height of the scenery
editor_track::snap_target nearest_free_end(glm::dvec3 const &around)
{
	editor_track::snap_target end;
	auto nearest{60.0};
	for (auto const &free : editor_track::free_ends(nullptr, 1, glm::dvec3{0.0}, 1e7, {}))
		if (auto const distance{glm::distance(glm::dvec2{free.position.x, free.position.z}, glm::dvec2{around.x, around.z})}; distance < nearest)
		{
			nearest = distance;
			end = free;
		}
	return end;
}

// a curve of the line of laysample: the turn, the radii of its arcs, the metres from its vertex to the next one or to the end
struct sampled_curve
{
	double deflection{0.0};
	std::vector<double> radii;
	double after{0.0};
};

// <deflection> <R[/R2]> <after>...
std::vector<sampled_curve> sampled_curves(std::istringstream &Words)
{
	std::vector<sampled_curve> result;
	std::string radii;
	for (sampled_curve curve; Words >> curve.deflection >> radii >> curve.after; curve = {})
	{
		std::istringstream each{radii};
		for (double radius{0.0}; each >> radius; each.ignore(1))
			curve.radii.push_back(radius);
		if (false == curve.radii.empty())
			result.push_back(curve);
	}
	return result;
}

// the vertex of the curve, its cant and transitions of the norms at the speed of the line
alignment::vertex sampled_vertex(sampled_curve const &Curve, alignment::design const &Truth)
{
	alignment::vertex vertex;
	vertex.radius = Curve.radii.front();
	auto const sharpest{std::ranges::min(Curve.radii)};
	if (Curve.radii.size() > 1)
	{
		vertex.compound = true;
		vertex.share = 1.0;
		for (std::size_t i = 1; i < Curve.radii.size(); ++i)
			vertex.arcs.push_back({Curve.radii[i], 0.0, 1.0});
	}
	auto const allowed{std::min(Truth.speed, alignment::speed_limit(sharpest, Truth.norms))};
	auto const cant{alignment::recommend(allowed, sharpest, Truth.norms).cant};
	vertex.cant = cant;
	vertex.transition_in = alignment::transition_length(allowed, Curve.radii.front(), cant * sharpest / Curve.radii.front(), Truth.norms);
	vertex.transition_out = alignment::transition_length(allowed, Curve.radii.back(), cant * sharpest / Curve.radii.back(), Truth.norms);
	if (vertex.compound)
		alignment::recommend_between(vertex, allowed, Truth.norms);
	return vertex;
}

// the line of the curves from the point on: its ends and its vertices
void design_sample(alignment::design &Truth, glm::dvec2 const &Start, double const Heading, double const Lead, std::vector<sampled_curve> const &Curves)
{
	auto point{Start};
	glm::dvec2 direction{std::cos(Heading), std::sin(Heading)};
	Truth.start = {point.x, 0.0, point.y};
	Truth.start_direction = direction;
	auto leg{Lead};
	for (auto const &curve : Curves)
	{
		point += direction * leg;
		auto vertex{sampled_vertex(curve, Truth)};
		vertex.position = point;
		Truth.vertices.push_back(vertex);
		direction = geometry::turned(direction, glm::radians(curve.deflection));
		leg = curve.after;
	}
	point += direction * leg;
	Truth.end = {point.x, 0.0, point.y};
	Truth.end_direction = direction;
	if (Truth.vertices.size() >= 2)
	{
		Truth.vertices.front().offset = Lead;
		Truth.vertices.back().offset = leg;
	}
}

// the curves the line of laysample was laid with
void log_sample(alignment::result const &Result)
{
	for (auto const &curve : Result.curves)
	{
		auto radii{format("%.1f", curve.radius)};
		if (curve.radii.size() > 1)
		{
			radii.clear();
			for (auto const radius : curve.radii)
				radii += (radii.empty() ? "" : "/") + format("%.1f", radius);
		}
		WriteLog(format("SELFTEST laysample truth %d: R %s, L %.1f/%.1f, cant %.0f, deflection %.3f deg, valid %d", curve.vertex, radii.c_str(), curve.transition_in, curve.transition_out, curve.cant, glm::degrees(curve.deflection),
		                Result.valid ? 1 : 0));
	}
	for (auto const &warning : Result.radius_warnings)
		WriteLog("SELFTEST laysample truth: " + warning);
}

bool on_curve(alignment::result const &Result, double const Chainage)
{
	return std::ranges::any_of(Result.elements, [Chainage](alignment::element const &Element) {
		return Element.kind != alignment::element_kind::straight && Chainage >= Element.chainage - 1e-6 && Chainage <= Element.chainage + Element.length + 1e-6;
	});
}

// a path laid after another along the line
struct laid_walk
{
	glm::dvec2 heading{0.0};
	glm::dvec3 previous{0.0};
	double slope{0.0};
	bool first{true};

	void go_on(TTrack const *track)
	{
		auto const &path{track->m_paths.front()};
		geometry::bezier const curve{path};
		auto const begin{glm::normalize(geometry::plan_of(curve.first(0.0)))};
		auto const &a{path.points[segment_data::point::start]};
		auto const &b{path.points[segment_data::point::end]};
		auto const rise = [](glm::dvec3 const &Tangent) { return Tangent.y / std::max(1e-9, glm::length(geometry::plan_of(Tangent))); };
		WriteLog(format("SELFTEST layclicks path %s: %.2f %.2f -> %.2f %.2f, L %.2f m, R %.1f m, kink %.4f deg, step %.4f m, y %.3f -> %.3f, grade %.2f -> %.2f permille, grade break %.3f permille", track->name().c_str(), a.x, a.z, b.x, b.z, curve.plan_length(), static_cast<double>(path.radius),
		                first ? 0.0 : glm::degrees(std::abs(geometry::signed_angle(heading, begin))), first ? 0.0 : glm::distance(previous, a), a.y, b.y, 1000.0 * rise(curve.first(0.0)), 1000.0 * rise(curve.first(1.0)),
		                first ? 0.0 : 1000.0 * std::abs(rise(curve.first(0.0)) - slope)));
		slope = rise(curve.first(1.0));
		heading = glm::normalize(geometry::plan_of(curve.first(1.0)));
		previous = b;
		first = false;
	}
};

glm::dvec2 turned(glm::dvec2 const &Direction, double const Angle)
{
	return glm::dvec2{Direction.x * std::cos(Angle) - Direction.y * std::sin(Angle), Direction.x * std::sin(Angle) + Direction.y * std::cos(Angle)};
}

glm::dvec3 lifted(glm::dvec2 const &Point, double const Height)
{
	return glm::dvec3{Point.x, Height, Point.y};
}

glm::dvec2 plan_way(editor_track::snap_target const &End)
{
	return glm::normalize(geometry::plan_of(End.direction) + glm::dvec2{1e-12, 0.0});
}

// a line of the monkey test of the laying as the preview shows it, every metre or so, and its pieces against each other
struct line_shape
{
	std::vector<glm::dvec2> line;
	std::vector<glm::dvec2> headings;
	double inner_gap{0.0};
	double inner_kink{0.0};
	double turning{0.0};
	double sharpest{1e9};

	explicit line_shape(std::vector<segment_data> const &pieces)
	{
		for (std::size_t p = 0; p < pieces.size(); ++p)
		{
			geometry::bezier const curve{pieces[p]};
			if (p > 0)
			{
				geometry::bezier const before{pieces[p - 1]};
				inner_gap = std::max(inner_gap, glm::distance(before.point(1.0), curve.point(0.0)));
				inner_kink = std::max(inner_kink, glm::degrees(std::abs(geometry::signed_angle(geometry::plan_of(before.first(1.0)), geometry::plan_of(curve.first(0.0))))));
			}
			auto const span{curve.plan_length()};
			auto const steps{std::max(2, static_cast<int>(std::ceil(span / 1.0)))};
			for (int k = p == 0 ? 0 : 1; k <= steps; ++k)
			{
				auto const t{curve.parameter(span * k / steps)};
				line.push_back(geometry::plan_of(curve.point(t)));
				headings.push_back(geometry::plan_of(curve.first(t)));
			}
		}
		for (std::size_t k = 1; k < headings.size(); ++k)
		{
			auto const angle{std::abs(geometry::signed_angle(headings[k - 1], headings[k]))};
			turning += angle;
			if (auto const step{glm::distance(line[k - 1], line[k])}; angle > 1e-6 && step > 1e-6)
				sharpest = std::min(sharpest, step / angle);
		}
	}

	// the line crossing itself, the stretches next to each other left out
	bool crosses_itself() const
	{
		for (std::size_t a = 0; a + 1 < line.size(); ++a)
			for (std::size_t b = a + 3; b + 1 < line.size(); ++b)
			{
				auto const r{line[a + 1] - line[a]};
				auto const s{line[b + 1] - line[b]};
				auto const denominator{r.x * s.y - r.y * s.x};
				if (std::abs(denominator) < 1e-12)
					continue;
				auto const q{line[b] - line[a]};
				auto const t{(q.x * s.y - q.y * s.x) / denominator};
				auto const u{(q.x * r.y - q.y * r.x) / denominator};
				if (t > 1e-9 && t < 1.0 - 1e-9 && u > 1e-9 && u < 1.0 - 1e-9)
					return true;
			}
		return false;
	}
};

// a line of the monkey test of the laying: the numbers drawn for it, then its ends and the points clicked
struct monkey_line
{
	int kind{0};
	editor_track::snap_target target;
	editor_track::snap_target other;
	int layout{0};
	double radius{0.0};
	double distance{0.0};
	double bearing{0.0};
	int inner{0};
	std::array<double, 3> shares{};
	std::array<double, 3> across{};
	std::array<int, 5> modes_drawn{};
	bool near_end{false};
	glm::dvec2 near_shift{0.0}; // back from the end, then to the side
	glm::dvec2 beside{0.0};
	bool from_end{false};
	editor_track::snap_target start;
	editor_track::snap_target end;
	glm::dvec3 first{0.0};
	glm::dvec3 last{0.0};
	std::vector<glm::dvec3> points;

	// the nearest end in the band of 30 to 600 m from the start, any else as the point
	void take_end_in_band()
	{
		double best{1e9};
		for (auto const &candidate : editor_track::free_ends(nullptr, 1, first, 600.0, {}))
			if (auto const apart{geometry::plan_distance(candidate.position, first)}; apart >= 30.0 && std::abs(apart - distance) < best)
			{
				best = std::abs(apart - distance);
				end = candidate;
			}
	}

	// the line from a free end starts at another one, to one within 30 to 600 m of it, else to a point
	void choose_ends()
	{
		from_end = kind >= 2 && kind <= 4;
		glm::dvec2 heading{0.0};
		if (from_end)
		{
			start = other;
			first = start.position;
			heading = -plan_way(start);
			if (kind != 4)
			{
				auto const reach{geometry::plan_distance(target.position, first)};
				if ((target.track == start.track && target.point == start.point) || reach < 30.0 || reach > 600.0)
					take_end_in_band();
				else
					end = target;
			}
			last = end.track != nullptr ? end.position : lifted(geometry::plan_of(first) + turned(heading, bearing) * distance, first.y);
		}
		else
		{
			end = target;
			last = end.position;
			first = lifted(geometry::plan_of(last) - turned(plan_way(end), bearing) * distance, last.y);
		}
	}

	// the points between the ends
	void click_points()
	{
		points.push_back(first);
		if (kind == 1 || kind == 3 || kind == 4 || kind == 5)
		{
			std::vector<double> along(shares.begin(), shares.begin() + inner);
			std::ranges::sort(along);
			auto const chord{geometry::plan_of(last - first)};
			glm::dvec2 const side{-chord.y, chord.x};
			for (int k = 0; k < inner; ++k)
				points.push_back(lifted(geometry::plan_of(first) + chord * along[k] + side * across[k], first.y + (last.y - first.y) * along[k]));
			// a point clicked just before the free end, a little to the side of the way into it
			if (near_end && end.track != nullptr)
			{
				auto const way{plan_way(end)};
				points.back() = lifted(geometry::plan_of(last) - way * near_shift.x + glm::dvec2{-way.y, way.x} * near_shift.y, last.y);
			}
		}
	}

	// the last point; false when nothing is within the reach of the snap
	bool click_end()
	{
		// clicked beside the free end: the nearest one within the reach of the snap is the one joined, as the cursor finds it
		if (kind == 5)
		{
			auto const clicked{lifted(geometry::plan_of(target.position) + beside, target.position.y)};
			end = editor_track::find_free_end(nullptr, 1, clicked, ::track_mode::kLaySnapRadius, {});
			if (end.track == nullptr)
				return false;
			last = end.position;
		}
		points.push_back(last);
		return true;
	}

	// what's wrong with the line laid of the pieces, nothing when it's clean
	std::string faults(std::vector<segment_data> const &pieces) const
	{
		line_shape const shape{pieces};
		auto const net{std::abs(geometry::signed_angle(shape.headings.front(), shape.headings.back()))};
		auto const loop{shape.crosses_itself()};
		geometry::bezier const head{pieces.front()};
		geometry::bezier const tail{pieces.back()};
		auto const start_gap{from_end ? glm::distance(head.point(0.0), start.position) : 0.0};
		auto const start_angle{from_end ? glm::degrees(std::abs(geometry::signed_angle(geometry::plan_of(head.first(0.0)), -plan_way(start)))) : 0.0};
		auto const end_gap{end.track != nullptr ? glm::distance(tail.point(1.0), end.position) : 0.0};
		auto const end_angle{end.track != nullptr ? glm::degrees(std::abs(geometry::signed_angle(geometry::plan_of(tail.first(1.0)), plan_way(end)))) : 0.0};
		auto const wasted{glm::degrees(shape.turning - net) > 200.0};
		std::string text;
		if (start_gap > 0.001 || start_angle > 0.1)
			text += format(" start joint %.4f m %.3f deg;", start_gap, start_angle);
		if (end_gap > 0.001 || end_angle > 0.1)
			text += format(" end joint %.4f m %.3f deg;", end_gap, end_angle);
		if (shape.inner_gap > 0.001 || shape.inner_kink > 0.1)
			text += format(" pieces %.4f m %.3f deg;", shape.inner_gap, shape.inner_kink);
		if (loop)
			text += " loop;";
		if (wasted)
			text += format(" turning %.0f deg for %.0f;", glm::degrees(shape.turning), glm::degrees(net));
		if (shape.sharpest < 50.0)
			text += format(" R %.1f m;", shape.sharpest);
		return text;
	}
};

// the numbers of the monkey test of the laying, drawn one after another
struct lay_dice
{
	std::mt19937 random; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn

	double uniform(double const Low, double const High) { return std::uniform_real_distribution<double>{Low, High}(random); }
	int pick(int const Count) { return std::uniform_int_distribution<int>{0, std::max(0, Count - 1)}(random); }

	monkey_line draw(std::vector<editor_track::snap_target> const &ends)
	{
		auto const kind{pick(6)};
		auto const &target{ends[pick(static_cast<int>(ends.size()))]};
		auto const &other{ends[pick(static_cast<int>(ends.size()))]};
		auto const layout{pick(4)};
		std::array const radii{150.0, 300.0, 500.0, 1000.0, 2000.0};
		auto const radius{radii[pick(5)]};
		auto const distance{std::exp(uniform(std::log(10.0), std::log(400.0)))};
		auto const bearing{std::clamp(uniform(-1.0, 1.0) * uniform(0.0, 1.0) * glm::pi<double>(), -2.97, 2.97)};
		auto const inner{1 + pick(3)};
		std::array<double, 3> shares{uniform(0.1, 0.9), uniform(0.1, 0.9), uniform(0.1, 0.9)};
		std::array<double, 3> across{uniform(-0.25, 0.25), uniform(-0.25, 0.25), uniform(-0.25, 0.25)};
		std::array<int, 5> modes_drawn{pick(2), pick(2), pick(2), pick(2), pick(2)};
		auto const near_end{uniform(0.0, 1.0) < 0.3};
		auto const near_back{uniform(1.0, 15.0)};
		auto const near_side{uniform(-3.0, 3.0)};
		auto const beside{glm::dvec2{uniform(-4.0, 4.0), uniform(-4.0, 4.0)}};
		return {.kind = kind,
		        .target = target,
		        .other = other,
		        .layout = layout,
		        .radius = radius,
		        .distance = distance,
		        .bearing = bearing,
		        .inner = inner,
		        .shares = shares,
		        .across = across,
		        .modes_drawn = modes_drawn,
		        .near_end = near_end,
		        .near_shift = {near_back, near_side},
		        .beside = beside};
	}
};

// the point kind of its name in the script: c1, c2, end, else the start
editor_track::point_kind gizmo_point_kind(std::string_view const kind)
{
	using enum editor_track::point_kind;
	if (kind == "c1")
		return control1;
	if (kind == "c2")
		return control2;
	return kind == "end" ? end : start;
}

// the paths of the track and of its neighbours, told in the log
void log_gizmo_paths(TTrack *track)
{
	std::vector shown{track};
	for (auto *neighbour : editor_track::neighbours(*track))
		shown.push_back(neighbour);
	WriteLog(format("SELFTEST gizmo %s prev %s next %s", track->name().c_str(), track->trPrev != nullptr ? track->trPrev->name().c_str() : "-", track->trNext != nullptr ? track->trNext->name().c_str() : "-"));
	for (auto *each : shown)
		for (int i = 0; i < static_cast<int>(each->m_paths.size()); ++i)
		{
			auto const &path{each->m_paths[i]};
			auto const &a{path.points[segment_data::point::start]};
			auto const &b{path.points[segment_data::point::end]};
			auto const &c1{path.points[segment_data::point::control1]};
			auto const &c2{path.points[segment_data::point::control2]};
			WriteLog(format("SELFTEST gizmo path %s[%d] %.3f %.3f %.3f -> %.3f %.3f %.3f, c1 %.3f %.3f %.3f, c2 %.3f %.3f %.3f, L %.3f, R %.1f, rolls %.2f %.2f", each->name().c_str(), i, a.x, a.y, a.z, b.x, b.y, b.z, c1.x, c1.y, c1.z, c2.x, c2.y, c2.z,
			                geometry::bezier{path}.plan_length(), path.radius, path.rolls[0], path.rolls[1]));
		}
}

// how the track meets the others at the ends of its paths, told in the log
void log_gizmo_joints(TTrack *track)
{
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
		for (auto const kind : {editor_track::point_kind::start, editor_track::point_kind::end})
		{
			geometry::bezier const own{track->m_paths[i]};
			bool const start{kind == editor_track::point_kind::start};
			auto const out{start ? -own.first(0.0) : own.first(1.0)};
			for (auto const &[other, joined] : editor_track::partners(*track, {i, kind}))
			{
				geometry::bezier const theirs{other->m_paths[joined.path]};
				auto const in{joined.kind == editor_track::point_kind::start ? theirs.first(0.0) : -theirs.first(1.0)};
				auto const angle{glm::degrees(std::acos(std::clamp(glm::dot(glm::normalize(out), glm::normalize(in)), -1.0, 1.0)))};
				auto const gap{glm::distance(editor_track::point_position(*track, {i, kind}), editor_track::point_position(*other, joined))};
				WriteLog(format("SELFTEST gizmo joint %s[%d].%s - %s[%d]: kink %.4f deg, gap %.4f m", track->name().c_str(), i, start ? "start" : "end", other->name().c_str(), joined.path, angle, gap));
			}
		}
}

// the track an end of a line of the monkey test is at, - for none
std::string line_end_name(TTrack const *track)
{
	if (track == nullptr)
		return "-";
	return track->name() + (track->eType == tt_Switch ? " (switch)" : "");
}

// the height of the ground where it was found, else of the last point laid
double height_or_last(bool const Found, double const Ground, std::vector<glm::dvec3> const &Points)
{
	if (Found)
		return Ground;
	return Points.empty() ? 0.0 : Points.back().y;
}

editorSettings::lay_heights lay_heights_of(std::string_view const Word)
{
	using enum editorSettings::lay_heights;
	if (Word == "points")
		return points;
	return Word == "level" ? level : fitted;
}
} // namespace

// the state of laydrag from a frame to the next
struct editor_mode::selftest_drag
{
	bool started{false};
	std::vector<glm::dvec3> cursor; // frame after frame
	std::vector<int> legs; // of the frames, minus for the ones held still
	std::size_t frame{0};
	std::array<double, 4> shown{};
	int changes{0};
	int partial{0};
	// of the leg the frame before was in
	int leg{0};
	int leg_changes{0};
	int leg_partial{0};
	int leg_frames{0};
	int leg_last{0};
	// over all of them
	int moved_changes{0};
	int moved_partial{0};
	int moved_frames{0};
	int still_lines{0};
	int still_most{0};
	int still_last{0};
	int still_slowest{0};
	int stills{0};

	// the leg of the frame before ended, told in the log with the error of the line shown, the next one begun
	void close_leg(int const next, std::string const &error)
	{
		if (leg > 0)
		{
			moved_changes += leg_changes;
			moved_partial += leg_partial;
			moved_frames += leg_frames;
			WriteLog(format("SELFTEST laydrag leg %d moving: %d frames, the line changed %d times, %d frames of a line not worked out whole", leg, leg_frames, leg_changes, leg_partial));
		}
		else if (leg < 0)
		{
			++stills;
			still_lines += leg_changes;
			still_most = std::max(still_most, leg_changes);
			still_last += leg_last;
			still_slowest = std::max(still_slowest, leg_last);
			WriteLog(format("SELFTEST laydrag leg %d still: %d lines one after another, the last after %d frames, %d frames of a line not worked out whole, L %.2f m, heading %.4f, %s", -leg, leg_changes, leg_last, leg_partial, shown[0],
			                shown[3], error.c_str()));
		}
		leg = next;
		leg_last = 0;
		leg_frames = leg_last;
		leg_partial = leg_frames;
		leg_changes = leg_partial;
	}
};

// the lines of the monkey test of the laying tried one after another, and what they came to
struct editor_mode::selftest_monkey_lines
{
	editor_mode &editor;
	int only{-1};
	std::map<std::string, int, std::less<>> tally;
	std::map<std::string, int, std::less<>> refused;
	int failed_shown{0};

	// the modes drawn for the points of the line
	static std::vector<lay_mode> modes_of(monkey_line const &line)
	{
		std::vector<lay_mode> modes;
		for (std::size_t k = 0; k < line.points.size(); ++k)
			modes.push_back(line.modes_drawn[std::min<std::size_t>(k, 4)] != 0 ? lay_mode::curve : lay_mode::straights);
		return modes;
	}

	// the points clicked as they're told in the log, each with its mode
	static std::string clicked_points(std::vector<glm::dvec3> const &points, std::vector<lay_mode> const &modes)
	{
		std::string clicked;
		for (std::size_t k = 0; k < points.size(); ++k)
			clicked += format(" %.1f,%.1f%s", points[k].x, points[k].z, modes[k] == lay_mode::curve ? "c" : "s");
		return clicked;
	}

	void count_faults(std::string_view const faults)
	{
		for (auto const *fault : {"start joint", "end joint", "pieces", "loop", "turning", "R "})
			if (faults.find(fault) != std::string_view::npos)
				++tally[fault];
	}

	void try_line(int const index, monkey_line &line)
	{
		line.choose_ends();
		line.click_points();
		if (false == line.click_end())
			return;
		auto const &points{line.points};
		auto const &end{line.end};
		auto const modes{modes_of(line)};
		editor.m_lay.start = line.from_end ? line.start : editor_track::snap_target{};
		editor.m_lay.radius = line.radius;
		editor.m_track_layout = static_cast<track_layout>(line.layout);
		double length{0.0};
		std::string error;
		auto const pieces{editor.lay_pieces(points, modes, end, length, error)};
		std::array kinds{"point-end", "point-points-end", "end-end", "end-points-end", "end-points-point", "point-points-beside"};
		auto const kind_name{std::string{kinds[line.kind]}};
		++tally[kind_name];
		if (pieces.empty())
		{
			++refused[error.empty() ? std::string{"(no error)"} : error.substr(0, 60)];
			++tally["refused"];
			return;
		}
		auto const faults{line.faults(pieces)};
		if (faults.empty())
		{
			++tally["clean"];
			return;
		}
		count_faults(faults);
		if (failed_shown++ < 40 || only >= 0)
		{
			auto const clicked{clicked_points(points, modes)};
			auto const &start{line.start};
			WriteLog(format("SELFTEST laymonkey case %d %s:%s from %s to %s, layout %d R %.0f, %zu pieces %.1f m, points%s; %s", index, kind_name.c_str(), faults.c_str(), line_end_name(line.from_end ? start.track : nullptr).c_str(),
			                line_end_name(end.track).c_str(), line.layout, line.radius, pieces.size(), length, clicked.c_str(), error.c_str()));
		}
	}

	void log(unsigned const seed, int const count) const
	{
		std::string summary;
		for (auto const &[name, number] : tally)
			summary += format(" %s %d,", name.c_str(), number);
		WriteLog(format("SELFTEST laymonkey seed %u, %d cases:", seed, count) + summary);
		for (auto const &[error, number] : refused)
			WriteLog(format("SELFTEST laymonkey refused %d: %s", number, error.c_str()));
	}
};

// join <x> <z> <x> <z> [radius] [variant] [transitions 0|1], layto <x> <z> <x> <z> <layout 0..3> <radius>
editor_mode::selftest_result editor_mode::selftest_join_ends(std::string_view const command, std::istringstream &words)
{
	glm::dvec3 a{0.0};
	glm::dvec3 b{0.0};
	words >> a.x >> a.z >> b.x >> b.z;
	double radius{0.0};
	int variant{0};
	int transitions{0};
	double height{0.0};
	if (command == "join")
	{
		// the transitions word left from the free laying: they follow the norms
		words >> radius >> variant >> transitions;
		// of the ends, for sceneries far above zero
		if (words >> height)
		{
			b.y = height;
			a.y = height;
		}
	}
	auto const from{editor_track::find_free_end(nullptr, 1, a, 3.0, {})};
	extend_tool tool;
	if (from.track == nullptr || false == free_end(*from.track, from.point.path, from.point.kind == editor_track::point_kind::end, tool))
	{
		WriteLog("SELFTEST " + std::string{command} + ": no free end at the first point");
		return selftest_result::handled;
	}
	std::vector<segment_data> pieces;
	std::string error;
	double length{0.0};
	if (command == "join")
	{
		auto const to{editor_track::find_free_end(nullptr, 1, b, 3.0, {from.track})};
		if (to.track == nullptr)
		{
			WriteLog("SELFTEST join: no free end at the second point");
			return selftest_result::handled;
		}
		m_join_radius = radius;
		m_join_variant = variant;
		pieces = join_pieces(tool.track, from.point, tool.point, tool.direction, to, length, error);
	}
	else
	{
		int layout{0};
		words >> layout >> m_lay.radius;
		m_track_layout = static_cast<track_layout>(std::clamp(layout, 0, 3));
		m_extend = tool;
		m_extend.active = true;
		m_extend.mouse = {b.x, tool.point.y, b.z};
		m_extend.snap = {};
		pieces = extend_pieces();
		m_extend.active = false;
	}
	std::vector<TTrack *> created;
	for (auto const &piece : pieces)
		created.push_back(editor_track::create_path(*tool.track, piece));
	editor_track::commit(created);
	digitize_drawn(created);
	if (false == created.empty())
		push_track_snapshot({}, created);
	std::array const kinds{"none", "straight", "arc", "curve", "reverse curve", "free curve"};
	auto const &join{m_join_last};
	WriteLog(format("SELFTEST %s: %s, %zu paths, R %.1f m, cant %.0f mm, transitions %.1f m, V %.0f km/h, variants %d%s", std::string{command}.c_str(), kinds[static_cast<int>(join.kind)], pieces.size(), join.radius, join.cant,
	                join.transition, join.speed, join.variants, error.empty() ? "" : (", " + error).c_str()));
	log_joined_paths(std::string{command}, created, tool.direction, tool.point, b);
	return selftest_result::handled;
}

// two ends joined, the free ends and the tracks against the ground and their cant
editor_mode::selftest_result editor_mode::selftest_join_checks(std::string_view const command, std::istringstream &words)
{
	if (command == "join" || command == "layto")
		return selftest_join_ends(command, words);
	if (command == "endcurves")
	{
		log_free_ends();
		return selftest_result::handled;
	}
	if (command == "fitcheck")
	{
		// how the tracks and switches lie on the ground and on each other: steps and kinks of the grade at the joints, the two paths of a
		// switch off one plane, the top of the rails against the ground
		fit_check check;
		words >> check.label;
		auto const clearance = [this](glm::dvec3 const &Point, double &Low, double &High) {
			std::vector<char> found;
			auto const ground{ground_heights({glm::dvec3{Point.x, 5000.0, Point.z}}, true, &found).front()};
			if (found.front() != 0)
			{
				Low = std::min(Low, Point.y - ground);
				High = std::max(High, Point.y - ground);
			}
		};
		for (auto const *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || (track->iCategoryFlag & 15) != 1)
				continue;
			check.add_track(track, clearance);
		}
		check.check_joints();
		beside_check{}.run(check.label);
		check.log();
		return selftest_result::handled;
	}
	if (command == "cantcheck")
	{
		// the cant at every joint of plain tracks, in mm across the gauge, a jump logged as a fault, and the steepest ramp of a path
		std::string label;
		words >> label;
		log_cants(label, m_route.design.norms.gauge);
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the paths meeting at a point, the time a fit of the grade line takes
editor_mode::selftest_result editor_mode::selftest_join_curves(std::string_view const command, std::istringstream &words)
{
	if (command == "curvejoint")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		// the end of a path nearest the point, within 3 m
		point = nearest_path_end(point);
		auto const meetings{meetings_at(point)};
		if (meetings.empty())
		{
			WriteLog(format("SELFTEST curvejoint %.1f %.1f: no path ends there", point.x, point.z));
			return selftest_result::handled;
		}
		log_meetings(meetings);
		return selftest_result::handled;
	}
	if (command == "fittime")
	{
		// the grade line of a straight laid over rolling ground fitted, as at a click, and as while the track follows the
		// cursor: the frame then waits only for the ground to be sampled
		for (double length{0.0}; words >> length;)
		{
			auto const ground = [](double const X) { return 130.0 + 4.0 * std::sin(X / 180.0) + 1.5 * std::sin(X / 37.0) + 0.2 * std::sin(X / 6.0); };
			auto const bed = [&ground](std::vector<glm::dvec3> const &Points, std::vector<glm::dvec2> const &) {
				std::vector<double> heights;
				for (auto const &point : Points)
					heights.push_back(ground(point.x));
				return heights;
			};
			auto const pieces{geometry::straight_piece({0.0, ground(0.0), 0.0}, {1.0, 0.0}, 0.0, length)};
			ground_follow::ends const ends{ground(0.0), std::numeric_limits<double>::quiet_NaN(), ground(length), std::numeric_limits<double>::quiet_NaN()};
			auto const grading{laying_grading(nullptr)};
			auto fitted{pieces};
			auto const start{std::chrono::steady_clock::now()};
			ground_follow::follow(fitted, ends, bed, grading);
			auto const fit{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()};
			ground_follow::fitter fitter;
			auto shown{pieces};
			auto const asked{std::chrono::steady_clock::now()};
			ground_follow::follow_meanwhile(shown, ends, bed, grading, fitter);
			auto const meanwhile{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - asked).count()};
			WriteLog(format("SELFTEST fittime %.0f m: fitted in %.1f ms, %zu pieces; while laid %.2f ms", length, fit, fitted.size(), meanwhile));
		}
		return selftest_result::handled;
	}
	if (command == "layheights")
	{
		std::string which;
		words >> which;
		EditorSettings.heights(lay_heights_of(which));
		// as the user chooses them: traced on the photo too
		m_lay.heights_chosen = true;
		WriteLog("SELFTEST layheights: " + which);
		return selftest_result::handled;
	}
	if (command == "norms")
	{
		// the tracks are laid to the norms only
		WriteLog("SELFTEST norms: plk");
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the point clicked by the lay tool at x z, on the ground there, a free end within 3 m reached
void editor_mode::selftest_lay_point(glm::dvec3 Point)
{
	Point.y = 5000.0;
	std::vector<char> found;
	auto const ground{ground_heights({Point}, true, &found)};
	Point.y = height_or_last(found[0] != 0, ground[0], m_lay.points);
	m_lay.mouse_snap = editor_track::find_free_end(nullptr, 1, Point, 3.0, {});
	m_lay.mouse_height = click_heights::source::fixed;
	m_lay.mouse = m_lay.mouse_snap.track != nullptr ? Point : lay_bed(Point, &m_lay.mouse_height);
	lay_click();
}

// the vertex of the index of the line planned with the curves at it, told in the log
void editor_mode::selftest_log_plan_vertex(lay_line_plan const &plan, std::size_t const k) const
{
	auto const &vertex{plan.design.vertices[k]};
	auto text{format("SELFTEST layplan vertex %zu: %s at %.3f %.3f, designed R %.1f L %.1f/%.1f", k, plan.corners[k] != 0 ? "bend" : "traced", k < plan.shape.vertices.size() ? plan.shape.vertices[k].x : 0.0,
	                 k < plan.shape.vertices.size() ? plan.shape.vertices[k].y : 0.0, vertex.radius, vertex.transition_in, vertex.transition_out)};
	for (auto const &curve : plan.shape.curves)
		if (curve.vertex == static_cast<int>(k))
			text += curve_text(curve, plan.design);
	WriteLog(text);
}

// the line the points clicked make now, as Enter would lay it: its vertices and curves, the warnings, the fits of the curves traced
void editor_mode::selftest_lay_report(std::string const &Label)
{
	lay_trim();
	lay_line_plan plan;
	std::string error;
	// timed as the first frame the points are clicked in, the fits kept for them dropped
	m_stretch_cache.clear();
	auto const started{std::chrono::steady_clock::now()};
	auto const made{m_lay.points.size() >= 2 && lay_line(m_lay.points, m_lay.modes, {}, plan, error)};
	auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count()};
	WriteLog(format("SELFTEST layplan %s: %s, %zu points, %zu vertices, L %.2f m, %.1f ms %s", Label.c_str(), made ? "valid" : "invalid", m_lay.points.size(), plan.design.vertices.size(), plan.shape.length, took, error.c_str()));
	if (false == made)
		return;
	for (std::size_t k = 0; k < plan.design.vertices.size(); ++k)
		selftest_log_plan_vertex(plan, k);
	for (auto const &e : plan.shape.elements)
		if (e.kind == alignment::element_kind::straight)
			WriteLog(format("SELFTEST layplan straight at %.1f m: %.1f m", e.chainage, e.length));
	for (auto const &warning : plan.shape.warnings)
		WriteLog("SELFTEST layplan warning: " + warning);
	for (auto const &trace : plan.traces)
		WriteLog(format("SELFTEST layplan trace: %zu points, %zu curves, departure %.3f m, at most %.3f m", trace.points.size(), trace.curves, trace.rms, trace.worst));
	if (false == plan.traced.has_value())
		return;
	for (auto const &curve : plan.traced->curves)
		WriteLog(format("SELFTEST layplan traced curve: %s, %.0f km/h%s%s%s", trace::radii_text(curve).c_str(), curve.speed, curve.restricted ? ", slowed down" : "", curve.nearly_straight ? ", nearly straight" : "",
		                curve.refused ? ", refused" : ""));
}

// a line of known curves going on from the free end nearest the point, within 60 m: segments of the curvature going evenly from the
// first to the second (1/m, positive turning the way the track of the end turns, to the left from a straight one) over the length. from: the free end
// clicked, then the points along the line every Spacing metres and two on the straight after it, 30 and 60 m on, left for Enter;
// into: the same line laid towards the free end, the point 60 m on clicked first, the one 30 m on and the ones along the line, the
// free end last, which lays it. All traced on the photo. The points shifted across by up to Noise
editor_mode::selftest_result editor_mode::selftest_lay_walk(std::istringstream &words)
{
	std::string way;
	glm::dvec3 around{0.0};
	double spacing{10.0};
	double noise{0.0};
	words >> way >> around.x >> around.z >> spacing >> noise;
	std::vector<std::array<double, 3>> segments;
	for (std::array<double, 3> segment; words >> segment[0] >> segment[1] >> segment[2];)
		segments.push_back(segment);
	auto const end{editor_track::find_free_end(nullptr, 1, around, 60.0, {})};
	auto const bend{end.track != nullptr ? editor_track::bend_at(*end.track, end.position) : std::nullopt};
	if (false == bend.has_value() || segments.empty() || spacing <= 0.0)
	{
		WriteLog("SELFTEST laywalk: no free end near the point, or no line");
		return selftest_result::handled;
	}
	followed_line line{{end.position.x, end.position.z}, std::atan2(bend->direction.y, bend->direction.x)};
	auto const sense{bend->curvature < 0.0 ? -1.0 : 1.0};
	line.follow(segments, sense, spacing);
	auto const &[position, heading, chainage, along, across]{line};
	glm::dvec2 const out{std::cos(heading), std::sin(heading)};
	glm::dvec2 const side{-out.y, out.x};
	auto const shifted = [noise](glm::dvec2 const &Point, glm::dvec2 const &Across, int const Count) {
		auto const shift{noise * noise_share(Count)};
		return glm::dvec3{Point.x + Across.x * shift, 0.0, Point.y + Across.y * shift};
	};
	WriteLog(format("SELFTEST laywalk %s from %s[%d]: %.3f %.3f heading %.4f, k %.6f, line %.1f m to %.3f %.3f heading %.4f, %zu points along it", way.c_str(), end.track->name().c_str(), end.point.path, end.position.x, end.position.z, std::atan2(bend->direction.y, bend->direction.x),
	                bend->curvature, chainage, position.x, position.y, heading, along.size()));
	m_lay.active = true;
	lay_cancel();
	// traced on the photo, every point the same, no Tab
	auto const mode{m_lay.mode};
	m_lay.mode = lay_mode::traced;
	if (way == "into")
	{
		selftest_lay_point(shifted(position + out * 60.0, side, 0));
		selftest_lay_point(shifted(position + out * 30.0, side, 1));
		for (auto i{along.size()}; i-- > 0;)
			if (glm::distance(along[i], glm::dvec2{end.position.x, end.position.z}) > 3.5)
				selftest_lay_point(shifted(along[i], across[i], static_cast<int>(i)));
		selftest_lay_point(end.position);
		WriteLog(format("SELFTEST laywalk into: %zu points, %s", m_lay.points.size(), m_lay.status.c_str()));
	}
	else
	{
		selftest_lay_point(end.position);
		for (std::size_t i = 0; i < along.size(); ++i)
			selftest_lay_point(shifted(along[i], across[i], static_cast<int>(i)));
		selftest_lay_point(shifted(position + out * 30.0, side, 1));
		selftest_lay_point(shifted(position + out * 60.0, side, 2));
		WriteLog(format("SELFTEST laywalk from: %zu points, start %s", m_lay.points.size(), m_lay.start.track != nullptr ? m_lay.start.track->name().c_str() : "-"));
	}
	m_lay.mode = mode;
	return selftest_result::handled;
}

// the bends of straights from the free end nearest the point, within 60 m: the free end clicked, then each point the distance on
// along the way it goes, which then turns by the angle (degrees, positive the way the track of the end turns, to the left from a
// straight one); the last one the end, left for Enter
editor_mode::selftest_result editor_mode::selftest_lay_bends(std::istringstream &words)
{
	glm::dvec3 around{0.0};
	words >> around.x >> around.z;
	// the free end nearest the point on the plan, whatever the height of the scenery
	auto const end{nearest_free_end(around)};
	auto const bend{end.track != nullptr ? editor_track::bend_at(*end.track, end.position) : std::nullopt};
	if (false == bend.has_value())
	{
		WriteLog("SELFTEST laybends: no free end near the point");
		return selftest_result::handled;
	}
	m_lay.active = true;
	lay_cancel();
	if (m_lay.mode != lay_mode::straights)
		lay_choose_mode(lay_mode::straights);
	selftest_lay_point(end.position);
	glm::dvec2 position{end.position.x, end.position.z};
	auto heading{std::atan2(bend->direction.y, bend->direction.x)};
	for (double distance{0.0}; words >> distance;)
	{
		position += glm::dvec2{std::cos(heading), std::sin(heading)} * distance;
		selftest_lay_point({position.x, 0.0, position.y});
		if (double turn{0.0}; words >> turn)
			heading += glm::radians(turn) * (bend->curvature < 0.0 ? -1.0 : 1.0);
	}
	WriteLog(format("SELFTEST laybends from %s[%d] %.3f %.3f: %zu points", end.track->name().c_str(), end.point.path, end.position.x, end.position.z, m_lay.points.size()));
	return selftest_result::handled;
}

// the shape of the points clicked from now on, set as the panel sets it, not counted as Tab: traced (on the photo), straights (the
// bends), curve (a curve traced between bends, the shape of before)
void editor_mode::selftest_lay_mode(std::string_view const Which)
{
	using enum lay_mode;
	m_lay.mode = straights;
	if (Which == "traced")
		m_lay.mode = traced;
	else if (Which == "curve")
		m_lay.mode = curve;
	// the tool goes with the shape: the photo is traced by a tool of its own
	if (lay_tab())
		m_track_tab = m_lay.mode == traced ? track_tab::trace : track_tab::lay;
	lay_trim();
	if (m_lay.mode != curve)
		std::ranges::fill(m_lay.modes, m_lay.mode);
	std::string_view name{"straights"};
	if (m_lay.mode == traced)
		name = "traced";
	else if (m_lay.mode == curve)
		name = "curve";
	WriteLog(std::format("SELFTEST laymode: {}", name));
}

// the speed, the mode and the points of the laying
editor_mode::selftest_result editor_mode::selftest_join_laying(std::string_view const command, std::istringstream &words)
{
	if (command == "layspeed")
	{
		int own{0};
		words >> m_lay.style.velocity >> own;
		m_lay.own_speed = own != 0;
		WriteLog(format("SELFTEST layspeed: %.0f km/h, own %d", m_lay.style.velocity, m_lay.own_speed ? 1 : 0));
		return selftest_result::handled;
	}
	if (command == "laymode")
	{
		std::string which;
		words >> which;
		selftest_lay_mode(which);
		return selftest_result::handled;
	}
	// the noise of the clicks from now on, m; 0 of the view as it is
	if (command == "laysigma")
	{
		words >> m_lay.sigma_given;
		WriteLog(format("SELFTEST laysigma: %.3f m", m_lay.sigma_given));
		return selftest_result::handled;
	}
	if (command == "laysettings")
	{
		// as a click on the line of their summary while the points are clicked: the settings shown under it, or folded into it again
		int open{0};
		words >> open;
		m_lay.settings_open = open != 0;
		WriteLog(format("SELFTEST laysettings %d", open));
		return selftest_result::handled;
	}
	if (command == "laytrace")
	{
		int straights{1};
		words >> m_lay.radii >> straights;
		m_lay.straights_between = straights != 0;
		WriteLog(format("SELFTEST laytrace: radii %d, straights %d", m_lay.radii, straights));
		return selftest_result::handled;
	}
	// a photo drawn in place of the tiles of the orthophoto, of tracks running Degrees from north at the offsets given across a line
	// through x z: the rails dark lines 1.5 m apart, the sleepers across them, the ballast, the noise of a camera
	if (command == "photosynth")
	{
		std::string first;
		words >> first;
		if (first == "off")
		{
			m_orthophoto.grey_override(std::nullopt);
			WriteLog("SELFTEST photosynth: off");
			return selftest_result::handled;
		}
		double pixel{0.25};
		double half{30.0};
		glm::dvec2 centre{0.0};
		double degrees{0.0};
		try
		{
			pixel = std::stod(first);
		}
		catch (...)
		{
			pixel = 0.0;
		}
		words >> half >> centre.x >> centre.y >> degrees;
		std::vector<double> offsets;
		for (double offset; words >> offset;)
			offsets.push_back(offset);
		if (pixel <= 0.0 || offsets.empty())
		{
			++editor_selftest::failures();
			WriteLog("SELFTEST FAIL photosynth: malformed, photosynth <m a pixel> <half> <x> <z> <degrees> <offset>...", logtype::generic);
			return selftest_result::handled;
		}
		glm::dvec2 const way{std::sin(glm::radians(degrees)), std::cos(glm::radians(degrees))};
		glm::dvec2 const side{way.y, -way.x};
		auto const grey = [&](glm::dvec2 const &Point) {
			auto value{100.0 + 10.0 * std::sin(Point.x * 0.31) * std::cos(Point.y * 0.23)};
			for (auto const offset : offsets)
			{
				auto const from{glm::dot(Point - centre, side) - offset};
				auto const across{std::abs(from)};
				auto const along{glm::dot(Point - centre, way)};
				if (across > 2.2)
					continue;
				value = 105.0;
				if (across < 1.3)
					value = std::fmod(std::abs(along) + 1000.0, 0.6) < 0.24 ? 150.0 : 122.0;
				// the light head of each rail and its shadow to the north of it, the sun in the south
				for (auto const rail : {-0.75, 0.75})
				{
					auto const beyond{(from - rail) * (side.y >= 0.0 ? 1.0 : -1.0)};
					if (std::abs(beyond) < 0.036)
						value = 160.0;
					else if (beyond > 0.036 && beyond < 0.2)
						value = 45.0;
				}
			}
			return value;
		};
		photo_snap::raster photo;
		photo.step = pixel;
		photo.origin = glm::floor((centre - glm::dvec2{half}) / pixel) * pixel;
		photo.width = photo.height = static_cast<int>(std::ceil(2.0 * half / pixel)) + 1;
		photo.values.resize(static_cast<std::size_t>(photo.width) * photo.height);
		std::mt19937 random{7}; // NOSONAR: seeded on purpose, the case is run the same each time
		constexpr int sub{3};
		for (int row = 0; row < photo.height; ++row)
			for (int column = 0; column < photo.width; ++column)
			{
				double sum{0.0};
				for (int a = 0; a < sub; ++a)
					for (int b = 0; b < sub; ++b)
						sum += grey(photo.origin + glm::dvec2{column + (a + 0.5) / sub - 0.5, row + (b + 0.5) / sub - 0.5} * pixel);
				// the noise of the camera, evenly within 6 grey levels either way, of the bits of the generator alone
				auto const noise{static_cast<double>(random() % 13u) - 6.0};
				photo.at(column, row) = static_cast<float>(std::clamp(std::round(sum / (sub * sub) + noise), 0.0, 255.0));
			}
		m_orthophoto.grey_override(std::move(photo));
		WriteLog(format("SELFTEST photosynth: %.3f m a pixel, %zu tracks at %.1f deg through %.2f %.2f", pixel, offsets.size(), degrees, centre.x, centre.y));
		return selftest_result::handled;
	}
	// the cursor of the lay tool at x z, as the mouse puts it there: the frame of the tool worked out, the photo asked; alt: Alt held;
	// click: then clicked there
	if (command == "layhover")
	{
		glm::dvec3 point{0.0};
		words >> point.x >> point.z;
		bool alt{false};
		bool click{false};
		bool follow{false};
		for (std::string word; words >> word;)
		{
			alt = alt || word == "alt";
			click = click || word == "click";
			follow = follow || word == "follow";
		}
		m_lay.active = true;
		auto &io{ImGui::GetIO()};
		auto const held{io.KeyAlt};
		io.KeyAlt = alt;
		m_cursor_override = point;
		update_build_tools();
		if (click)
			lay_click();
		// Space with the cursor there: the track followed on the photo from the last point its way
		if (follow)
		{
			lay_follow();
			lay_follow_done(true);
		}
		m_cursor_override.reset();
		io.KeyAlt = held;
		auto const &photo{m_lay.photo};
		WriteLog(format("SELFTEST layhover %.3f %.3f%s: cursor %.3f %.3f, %s, %zu points", point.x, point.z, alt ? " alt" : "", m_lay.mouse.x, m_lay.mouse.z,
		                photo.has_value() ? format("on the axis of the photo, sigma %.3f, strength %.1f, way %.4f %.4f", photo->sigma, photo->strength, photo->direction.x, photo->direction.y).c_str()
		                                  : format("not snapped (%d)", static_cast<int>(m_lay.photo_miss)).c_str(),
		                m_lay.points.size()));
		return selftest_result::handled;
	}
	// all the tracks of the photo in a part of the map: found and laid beside; accept: into the scenery
	if (command == "photoline")
	{
		// photoline <x> <z> [<squares>]: the whole line through the point, given up after so many squares, and laid
		glm::dvec2 point{0.0};
		int squares{1000};
		words >> point.x >> point.y >> squares;
		m_lay.active = true;
		m_lay.mode = lay_mode::traced;
		photo_line_start(point);
		for (int i = 0; m_photo_tracks != nullptr && i < squares; ++i)
			photo_tracks_update(true);
		if (m_photo_tracks != nullptr)
			photo_tracks_escape();
		photo_tracks_update(true);
		WriteLog(format("SELFTEST photoline: %zu lines in the model, %zu left, %s", model_network().lines().size(), m_photo_left.size(), m_lay.status.c_str()));
		return selftest_result::handled;
	}
	if (command == "phototracks")
	{
		glm::dvec2 low{0.0};
		glm::dvec2 high{0.0};
		std::string word;
		words >> low.x >> low.y >> high.x >> high.y >> word;
		m_lay.active = true;
		m_lay.mode = lay_mode::traced;
		photo_tracks_start(low, high);
		// the search done starts the laying, waited for at once
		photo_tracks_update(true);
		auto const laid{word == "accept" && photo_tracks_accept()};
		WriteLog(format("SELFTEST phototracks: %s, %zu lines in the model, %s", laid ? "laid" : "not laid", model_network().lines().size(), m_lay.status.c_str()));
		return selftest_result::handled;
	}
	if (command == "layp")
	{
		m_lay.active = true;
		for (glm::dvec3 point{0.0}; words >> point.x >> point.z;)
			selftest_lay_point(point);
		WriteLog(format("SELFTEST layp: %zu points, %s", m_lay.points.size(), m_lay.status.c_str()));
		return selftest_result::handled;
	}
	if (command == "layreport")
	{
		std::string label;
		words >> label;
		selftest_lay_report(label);
		return selftest_result::handled;
	}
	if (command == "laywalk")
		return selftest_lay_walk(words);
	if (command == "laybends")
		return selftest_lay_bends(words);
	return selftest_result::unhandled;
}

// a line of known curves, as the photo would show it, the points along it clicked as on the photo, traced, no Tab: from x z heading
// (degrees) Lead metres to the first vertex, then for each curve its deflection (degrees, to the left positive), its radius and the
// metres to the next vertex or to the end; its transitions and its cant of the norms at the speed of the line, a compound curve of radii
// R1/R2 of arcs alike, a curve with no room for them laid smaller (logged). The points every Straight metres on the straights, every
// Spacing metres along the curves, shifted across by up to Noise, the last one at the end of the line; left for Enter
//   laysample <x> <z> <heading> <lead> <straight> <spacing> <noise> <deflection> <R[/R2]> <after> [<deflection> <R> <after> ...]
editor_mode::selftest_result editor_mode::selftest_lay_sample(std::istringstream &words)
{
	glm::dvec2 start{0.0};
	double heading{0.0};
	double lead{400.0};
	double straight{150.0};
	double spacing{20.0};
	double noise{0.0};
	words >> start.x >> start.y >> heading >> lead >> straight >> spacing >> noise;
	auto const curves{sampled_curves(words)};
	if (straight <= 0.0 || spacing <= 0.0)
	{
		editor_selftest::fail();
		WriteLog("SELFTEST FAIL laysample: no spacing of the points");
		return selftest_result::handled;
	}
	alignment::design truth;
	truth.norms = laying_norms();
	truth.shape = m_route.design.shape;
	truth.speed = design_speed(nullptr, nullptr);
	design_sample(truth, start, glm::radians(heading), lead, curves);
	auto const result{alignment::compute(truth)};
	log_sample(result);
	if (false == result.valid)
		return selftest_result::handled;
	m_lay.active = true;
	lay_cancel();
	auto const mode{m_lay.mode};
	m_lay.mode = lay_mode::traced;
	auto const along = [&result](double const Chainage, double const Shift) {
		auto const station{alignment::evaluate(result, Chainage)};
		glm::dvec3 const across{-station.direction.z, 0.0, station.direction.x};
		return station.position + glm::normalize(across) * Shift;
	};
	double chainage{0.0};
	for (int count = 0; chainage < result.length - 1.0; ++count)
	{
		selftest_lay_point(along(chainage, noise * noise_share(count)));
		chainage += on_curve(result, chainage) || on_curve(result, chainage + 0.5 * straight) ? spacing : straight;
	}
	selftest_lay_point(along(result.length, noise * 0.5));
	m_lay.mode = mode;
	WriteLog(format("SELFTEST laysample: %zu points clicked along %.1f m", m_lay.points.size(), result.length));
	selftest_lay_report("sample");
	return selftest_result::handled;
}

// the line shown: its length, its far end and the way it goes there
std::array<double, 4> editor_mode::selftest_preview_signature() const
{
	std::array<double, 4> result{m_lay.preview_length, 0.0, 0.0, 0.0};
	if (false == m_lay.preview.empty())
	{
		geometry::bezier const curve{m_lay.preview.back()};
		auto const tip{curve.point(1.0)};
		auto const along{geometry::plan_of(curve.first(1.0))};
		result = {m_lay.preview_length, tip.x, tip.z, std::atan2(along.y, along.x)};
	}
	return result;
}

// the points of the arc clicked and the way of the cursor along it laid out, frame after frame
void editor_mode::selftest_lay_drag_start(selftest_drag &drag, std::istringstream &words)
{
	drag = {};
	int whole{1};
	int count{6};
	int moves{20};
	int holds{40};
	int legs{4};
	double x{0.0};
	double z{0.0};
	double heading{0.0};
	double radius{600.0};
	double spacing{20.0};
	double step{0.5};
	double noise{0.0};
	words >> whole >> x >> z >> heading >> radius >> spacing >> count >> step >> moves >> holds >> legs >> noise;
	choose_work_area(work_area::tracks);
	show_track_tab(track_tab::lay);
	m_lay.whole = whole != 0;
	m_lay.active = true;
	lay_cancel();
	m_stretch_cache.clear();
	m_turned_last = 0.0;
	if (m_lay.mode != lay_mode::straights)
		lay_choose_mode(lay_mode::straights);
	glm::dvec2 const start{x, z};
	glm::dvec2 const direction{std::cos(glm::radians(heading)), std::sin(glm::radians(heading))};
	glm::dvec2 const left{-direction.y, direction.x};
	auto const centre{start + left * radius};
	auto const along = [&start, &centre, radius](double const Chainage, double const Shift) {
		auto const angle{Chainage / radius};
		auto const radial{geometry::turned(start - centre, angle)};
		auto const point{centre + radial * (1.0 + Shift / radius)};
		return glm::dvec3{point.x, 0.0, point.y};
	};
	auto const shift = [noise](int const Count) { return noise * noise_share(Count); };
	selftest_lay_point({start.x, 0.0, start.y});
	lay_switch_mode();
	for (int k = 1; k <= count; ++k)
		selftest_lay_point(along(spacing * k, shift(k)));
	auto chainage{spacing * count};
	for (int leg = 1; leg <= legs; ++leg)
	{
		for (int i = 0; i < moves; ++i)
		{
			chainage += step;
			drag.cursor.push_back(along(chainage, 0.3 * shift(i)));
			drag.legs.push_back(leg);
		}
		for (int i = 0; i < holds; ++i)
		{
			drag.cursor.push_back(drag.cursor.back());
			drag.legs.push_back(-leg);
		}
	}
	WriteLog(format("SELFTEST laydrag %s: %zu points clicked, %zu frames, %s", m_lay.whole ? "whole" : "as fitted", m_lay.points.size(), drag.cursor.size(), m_lay.status.c_str()));
	drag.started = true;
	drag.shown = selftest_preview_signature();
	m_cursor_override = drag.cursor.front();
	drag.frame = 1;
}

// the cursor moved on along the arc of the points clicked, frame after frame, as the hand moves it while laying in the mode of a curve:
// from x z heading (degrees) the start clicked, Count points of the arc of radius R to the left every Spacing metres, then the cursor
// further along it Moves frames Step metres each, Holds frames still, Legs times over, shifted across by up to Noise. Tells how many
// lines were shown one after another while it stood still, how many frames after the last came, and how many frames showed a line
// some fit of which wasn't done yet. Whole 0: each fit shown as it comes, as before
editor_mode::selftest_result editor_mode::selftest_lay_drag(std::istringstream &words)
{
	static selftest_drag drag;
	if (false == drag.started)
	{
		selftest_lay_drag_start(drag, words);
		return selftest_result::again;
	}
	// the line shown now is the one worked out the frame before, for the cursor set then
	auto const now{selftest_preview_signature()};
	auto const changed{std::abs(now[0] - drag.shown[0]) > 0.005 || std::hypot(now[1] - drag.shown[1], now[2] - drag.shown[2]) > 0.005 || std::abs(now[3] - drag.shown[3]) > 1e-4};
	auto const partial{m_fits_waiting && (false == m_lay.whole || false == m_lay.shown.has_value())};
	drag.shown = now;
	auto const leg{drag.legs[drag.frame - 1]};
	if (leg != drag.leg)
		drag.close_leg(leg, m_lay.preview_error);
	++drag.leg_frames;
	if (changed)
	{
		++drag.leg_changes;
		drag.leg_last = drag.leg_frames;
	}
	if (partial)
		++drag.leg_partial;
	if (drag.frame < drag.cursor.size())
	{
		m_cursor_override = drag.cursor[drag.frame++];
		return selftest_result::again;
	}
	drag.close_leg(leg, m_lay.preview_error);
	WriteLog(format("SELFTEST laydrag %s: moving %d frames, the line changed %d times, %d frames of a line not worked out whole; still %d times, %.1f lines one after another on average, %d at most, the last after %.1f frames on average, %d at most",
	                m_lay.whole ? "whole" : "as fitted", drag.moved_frames, drag.moved_changes, drag.moved_partial, drag.stills, drag.stills > 0 ? static_cast<double>(drag.still_lines) / drag.stills : 0.0, drag.still_most,
	                drag.stills > 0 ? static_cast<double>(drag.still_last) / drag.stills : 0.0, drag.still_slowest));
	m_cursor_override.reset();
	lay_cancel();
	m_lay.whole = true;
	drag.started = false;
	return selftest_result::handled;
}

// laychain <layout> <R> <x> <z> | b | u | r | e | t | p...
editor_mode::selftest_result editor_mode::selftest_lay_chain(std::istringstream &words)
{
	int layout{0};
	words >> layout >> m_lay.radius;
	m_track_layout = static_cast<track_layout>(std::clamp(layout, 0, 3));
	m_lay.active = true;
	lay_cancel();
	auto const report = [this](std::string const &Step) {
		auto const *start{m_lay.start.track};
		WriteLog(format("SELFTEST laychain %s: points %zu, start %s%s at %.2f %.2f, history %zu, status %s", Step.c_str(), m_lay.points.size(), start != nullptr ? start->name().c_str() : "-", start != nullptr && start->m_editorremoved ? " (removed)" : "",
		                m_lay.points.empty() ? 0.0 : m_lay.points.front().x, m_lay.points.empty() ? 0.0 : m_lay.points.front().z, m_history.size(), m_lay.status.c_str()));
	};
	for (std::string word; words >> word;)
	{
		if (word == "b")
			lay_back();
		else if (word == "u")
			undo_last();
		else if (word == "r")
			redo_last();
		else if (word == "e")
		{
			m_lay.mouse_snap = {};
			lay_enter();
		}
		else if (word == "t")
			lay_switch_mode();
		else if (word == "p")
			selftest_lay_report("chain");
		else
		{
			glm::dvec3 point{std::strtod(word.c_str(), nullptr), 5000.0, 0.0};
			words >> point.z;
			selftest_lay_point(point);
			word += format(" %.1f", point.z);
		}
		report(word);
	}
	lay_cancel();
	return selftest_result::handled;
}

// the points clicked laid or dropped, the lines followed by the cursor, the tabs of the tracks
editor_mode::selftest_result editor_mode::selftest_join_lines(std::string_view const command, std::istringstream &words)
{
	if (command == "layenter" || command == "laycancel" || command == "layback")
	{
		m_typed.clear();
		m_lay.mouse_snap = {};
		if (command == "layenter")
			lay_enter();
		else if (command == "layback")
			lay_back();
		else
			lay_cancel();
		WriteLog(format("SELFTEST %s: %zu points, history %zu, %s", std::string{command}.c_str(), m_lay.points.size(), m_history.size(), m_lay.status.c_str()));
		return selftest_result::handled;
	}
	if (command == "laysample")
		return selftest_lay_sample(words);
	if (command == "laydrag")
		return selftest_lay_drag(words);
	if (command == "tracktab")
	{
		std::string key;
		words >> key;
		// by its key, or by its name with _ for the spaces: the tools without a key
		for (auto const &mode : track_modes())
		{
			std::string name{mode.label};
			std::ranges::replace(name, ' ', '_');
			if ((mode.key != nullptr && key == mode.key) || key == name)
				show_track_tab(mode.tab);
		}
		WriteLog(format("SELFTEST tracktab %s: %s", key.c_str(), track_mode_name().c_str()));
		return selftest_result::handled;
	}
	if (command == "laychain")
		return selftest_lay_chain(words);
	if (command == "laystate")
	{
		WriteLog(format("SELFTEST laystate: layout %d, join variant %d, R %.0f m, join R %.0f m, camera %.1f %.1f %.1f, extent %.1f", static_cast<int>(m_track_layout), m_join_variant, m_lay.radius, m_join_radius, Camera.Pos.x,
		                Camera.Pos.y, Camera.Pos.z, static_cast<double>(Global.EditorOrthoExtent)));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// monkey tests of the laying to and from the free ends of the scenery: Count lines of random points, modes, layouts and radii, from a
// point or a free end, through up to three points, to a free end, one clicked beside a few metres off and snapped as the nearest, or to
// a point. Each line as the preview shows it is checked: its ends at the free ends (a gap over 1 mm, an angle over 0.1 degree), its
// pieces against each other, a loop (the line crossing itself), the turning wasted (over 200 degrees more than it turns from end to
// end) and the sharpest curve. Only: that case alone, as it was in the run
editor_mode::selftest_result editor_mode::selftest_lay_monkey(std::istringstream &words)
{
	unsigned seed{1};
	int count{200};
	int only{-1};
	words >> seed >> count >> only;
	lay_dice dice{std::mt19937{seed}}; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
	auto const ends{editor_track::free_ends(nullptr, 1, glm::dvec3{0.0}, 1e7, {})};
	if (ends.empty())
	{
		WriteLog("SELFTEST laymonkey: no free ends");
		return selftest_result::handled;
	}
	auto const saved_start{m_lay.start};
	auto const saved_radius{m_lay.radius};
	auto const saved_layout{m_track_layout};
	selftest_monkey_lines lines{*this, only};
	for (int index = 0; index < count; ++index)
	{
		// every case draws its numbers whether it's run or not, so one of them alone is the same as in the whole run
		auto line{dice.draw(ends)};
		if (only >= 0 && index != only)
			continue;
		lines.try_line(index, line);
	}
	m_lay.start = saved_start;
	m_lay.radius = saved_radius;
	m_track_layout = saved_layout;
	lines.log(seed, count);
	return selftest_result::handled;
}

// a point clicked by the lay tool, on the ground there, the line shown before it told in the log
void editor_mode::selftest_lay_clicked(glm::dvec3 point)
{
	point.y = 5000.0;
	std::vector<char> found;
	auto const ground{ground_heights({point}, true, &found)};
	point.y = height_or_last(found[0] != 0, ground[0], m_lay.points);
	m_lay.mouse_snap = editor_track::find_free_end(nullptr, 1, point, 3.0, {});
	m_lay.mouse_height = click_heights::source::fixed;
	m_lay.mouse = m_lay.mouse_snap.track != nullptr ? point : lay_bed(point, &m_lay.mouse_height);
	WriteLog(format("SELFTEST layclicks ground %.3f, track %.3f", point.y, m_lay.mouse.y));
	if (false == m_lay.points.empty())
	{
		lay_trim();
		auto points{m_lay.points};
		auto modes{m_lay.modes};
		modes.push_back(m_lay.mode);
		points.push_back(m_lay.mouse_snap.track != nullptr ? m_lay.mouse_snap.position : m_lay.mouse);
		m_lay.preview = lay_pieces(points, modes, m_lay.mouse_snap, m_lay.preview_length, m_lay.preview_error);
		auto readout{track_readout()};
		std::ranges::replace(readout, '\n', '|');
		WriteLog("SELFTEST layclicks readout: " + readout);
	}
	lay_click();
	WriteLog(format("SELFTEST layclicks %.1f %.1f: %s", point.x, point.z, m_lay.status.c_str()));
}

// the paths laid since the step of the history as they lie now, along the line: a grade line fitted afterwards cut some of them
std::vector<TTrack const *> editor_mode::selftest_laid_since(std::size_t const before) const
{
	std::vector<TTrack const *> laid;
	for (auto step{before}; step < m_history.size(); ++step)
		for (auto const *track : m_history[step].created)
			if (track != nullptr && false == track->m_editorremoved && std::ranges::find(laid, track) == laid.end())
				laid.push_back(track);
	if (false == laid.empty())
	{
		auto const origin{laid.front()->m_paths.front().points[segment_data::point::start]};
		auto const along{glm::normalize(geometry::plan_of(laid.back()->m_paths.front().points[segment_data::point::end] - origin) + glm::dvec2{1e-9, 0.0})};
		std::ranges::stable_sort(laid, [&origin, &along](TTrack const *A, TTrack const *B) {
			return glm::dot(geometry::plan_of(A->m_paths.front().points[segment_data::point::start] - origin), along) < glm::dot(geometry::plan_of(B->m_paths.front().points[segment_data::point::start] - origin), along);
		});
	}
	return laid;
}

// how far the foot of the ballast of the track hangs over the ground and lies under it, where it's more than so far
void editor_mode::selftest_ballast_foot(TTrack const *track, double &hanging, double &buried) const
{
	geometry::bezier const curve{track->m_paths.front()};
	auto const count{std::max(1, static_cast<int>(std::ceil(curve.plan_length() / 2.0)))};
	for (int k = 0; k <= count; ++k)
	{
		auto const t{curve.parameter(curve.plan_length() * k / count)};
		auto const target{bed_heights({curve.point(t) + glm::dvec3{0.0, 50.0, 0.0}}, {geometry::plan_of(curve.first(t))}, track).front()};
		if (std::isnan(target))
			continue;
		hanging = std::max(hanging, curve.point(t).y - target);
		buried = std::max(buried, target - curve.point(t).y);
	}
}

// layclicks <layout 0..3> <radius> <x> <z>...
editor_mode::selftest_result editor_mode::selftest_lay_clicks(std::istringstream &words)
{
	int layout{0};
	words >> layout >> m_lay.radius;
	m_track_layout = static_cast<track_layout>(std::clamp(layout, 0, 3));
	auto const active{m_lay.active};
	m_lay.active = true;
	lay_cancel();
	auto const before{m_history.size()};
	for (glm::dvec3 point{0.0}; words >> point.x >> point.z;)
		selftest_lay_clicked(point);
	// the points clicked are laid at one go, as Enter lays them
	m_typed.clear();
	m_lay.mouse_snap = {};
	lay_enter();
	WriteLog("SELFTEST layclicks enter: " + m_lay.status);
	lay_cancel();
	m_lay.active = active;
	laid_walk walk;
	double hanging{0.0};
	double buried{0.0};
	int paths{0};
	for (auto const *track : selftest_laid_since(before))
	{
		walk.go_on(track);
		selftest_ballast_foot(track, hanging, buried);
		++paths;
	}
	WriteLog(format("SELFTEST layclicks %d paths, ballast foot over the ground up to %.3f m, under it up to %.3f m", paths, hanging, buried));
	return selftest_result::handled;
}

editor_mode::gizmo_operation editor_mode::selftest_gizmo_operation(std::string_view const operation)
{
	using enum gizmo_operation;
	if (operation == "rotate")
		return rotate;
	return operation == "scale" ? scale : translate;
}

// gizmo set <name>...: the tracks selected together
void editor_mode::selftest_gizmo_set(std::istringstream &words)
{
	m_track_set.clear();
	for (std::string name; words >> name;)
		if (auto *each{simulation::Paths.find(name)}; each != nullptr)
			m_track_set.push_back(each);
	m_track_set_pivot = track_set_centre();
	WriteLog(format("SELFTEST gizmo set: %zu tracks, centre %.3f %.3f", m_track_set.size(), m_track_set_pivot.x, m_track_set_pivot.z));
}

// gizmo op <operation> <path> <kind>: the gizmo brought out on a point of the track, or on the track whole
void editor_mode::selftest_gizmo_op(std::istringstream &words)
{
	std::string operation;
	words >> operation;
	choose_work_area(work_area::tracks);
	m_gizmo_op = selftest_gizmo_operation(operation);
	// as the key of the operation does, the gizmo hidden in the tracks is brought out
	m_track_gizmo_on = true;
	int path{-1};
	std::string kind;
	words >> path >> kind;
	m_track_point = {};
	if (path >= 0)
		m_track_point = {path, gizmo_point_kind(kind)};
}

// gizmo begin <operation> <path> <kind>: a drag of the gizmo begun
void editor_mode::selftest_gizmo_begin(TTrack *track, std::istringstream &words)
{
	std::string operation;
	std::string kind;
	int path{-1};
	words >> operation >> path >> kind;
	m_track_point = {};
	if (path >= 0)
		m_track_point = {path, gizmo_point_kind(kind)};
	auto const wanted{selftest_gizmo_operation(operation)};
	auto const previous{m_gizmo_op};
	m_gizmo_op = wanted;
	auto const chosen{track_gizmo_operation(*track, m_track_point.valid())};
	m_gizmo_op = previous;
	track_gizmo_begin(*track, m_track_point.valid(), chosen);
	auto const *chosen_name{"translate"};
	if (chosen == gizmo_operation::rotate)
		chosen_name = "rotate";
	else if (chosen == gizmo_operation::scale)
		chosen_name = "scale";
	WriteLog(format("SELFTEST gizmo begin %s: %s, %zu tracks dragged, %zu joints, %zu partners%s", operation.c_str(), chosen_name, m_track_drag.size(), m_track_joints.size(),
	                m_track_gizmo_drag.partners.size(), m_track_gizmo_drag.fixed != glm::dvec3{} ? ", fixed direction" : ""));
}

// gizmo turn <degrees> <axis>: the tracks turned by the ring of the axis
void editor_mode::selftest_gizmo_turn(TTrack *track, std::istringstream &words)
{
	double degrees{0.0};
	std::string axis{"y"};
	words >> degrees >> axis;
	m_track_gizmo_drag.ring = 1;
	if (axis == "x")
		m_track_gizmo_drag.ring = 0;
	else if (axis == "z")
		m_track_gizmo_drag.ring = 2;
	track_gizmo_turn(*track, m_track_gizmo_drag.ring, glm::radians(degrees));
	track_gizmo_switches(*track);
	WriteLog(format("SELFTEST gizmo turn %s: %s", axis.c_str(), track_readout().c_str()));
}

// gizmo <action> [value]...: the gizmo of the track selected used as the mouse uses it
editor_mode::selftest_result editor_mode::selftest_gizmo(std::istringstream &words)
{
	std::string action;
	words >> action;
	auto *track{selected_track()};
	if (track == nullptr)
	{
		WriteLog("SELFTEST gizmo: nothing selected");
		return selftest_result::handled;
	}
	if (action == "set")
		selftest_gizmo_set(words);
	else if (action == "setturn")
	{
		double degrees{0.0};
		words >> degrees;
		if (track_set_begin(true))
		{
			track_set_turn(glm::radians(degrees));
			track_set_end();
		}
	}
	else if (action == "op")
		selftest_gizmo_op(words);
	else if (action == "begin")
		selftest_gizmo_begin(track, words);
	else if (action == "turn")
		selftest_gizmo_turn(track, words);
	else if (action == "length")
	{
		double length{0.0};
		words >> length;
		track_gizmo_length(*track, length);
		track_gizmo_switches(*track);
		WriteLog(format("SELFTEST gizmo length %.3f of %.3f, %zu pieces", m_track_gizmo_drag.stretch, m_track_gizmo_drag.length, m_track_gizmo_drag.pieces));
	}
	else if (action == "control")
	{
		glm::dvec3 control{0.0};
		words >> control.x >> control.y >> control.z;
		track_gizmo_control(*track, control);
		track_gizmo_switches(*track);
	}
	else if (action == "offset")
	{
		glm::dvec3 offset{0.0};
		words >> offset.x >> offset.y >> offset.z;
		if (m_track_point.valid())
		{
			track_gizmo_point(*track, editor_track::point_position(*track, m_track_point) + offset);
		}
		else
		{
			editor_track::translate(*track, offset);
			editor_track::follow(*track, m_track_joints);
		}
		track_gizmo_switches(*track);
		m_track_dirty = true;
	}
	else if (action == "end")
		track_gizmo_end(*track);
	else if (action == "show")
	{
		log_gizmo_paths(track);
		log_gizmo_joints(track);
	}
	return selftest_result::handled;
}

// the random lines, the points clicked by the lay tool, the gizmo
editor_mode::selftest_result editor_mode::selftest_join_clicks(std::string_view const command, std::istringstream &words)
{
	if (command == "laymonkey")
		return selftest_lay_monkey(words);
	if (command == "layclicks")
		return selftest_lay_clicks(words);
	if (command == "gizmo")
		return selftest_gizmo(words);
	return selftest_result::unhandled;
}

editor_mode::selftest_result editor_mode::selftest_join(std::string_view const command, std::istringstream &words)
{
	for (auto const group : {&editor_mode::selftest_join_checks, &editor_mode::selftest_join_curves, &editor_mode::selftest_join_laying, &editor_mode::selftest_join_lines, &editor_mode::selftest_join_clicks})
		if (auto const result{(this->*group)(command, words)}; result != selftest_result::unhandled)
			return result;
	return selftest_result::unhandled;
}
