/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodeselftestmeasure.h"

#include "editor/editorAlignmentStore.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Sweep.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace editor_selftest
{

namespace
{

bool isPlain(TTrack const *Track)
{
	return Track != nullptr && false == Track->m_editorremoved && Track->eType == tt_Normal && false == Track->m_paths.empty();
}

void addPathEnds(std::vector<PathEnd> &Ends, TTrack &Track, std::size_t const Path, glm::dvec3 const &Point, double const Radius)
{
	auto const &path{Track.m_paths[Path]};
	for (auto const last : {false, true})
	{
		auto const &at{path.points[last ? segment_data::point::end : segment_data::point::start]};
		if (geometry::plan_distance(at, Point) > Radius)
			continue;
		// the roll of the path told along it; leaving the joint from its end the direction is the other way
		auto const roll{static_cast<double>(path.rolls[last ? 1 : 0])};
		Ends.emplace_back(&Track, Path, last, at, last ? -roll : roll);
	}
}

void takeNearerEnd(OtherEnd &Nearest, TTrack const &Track, glm::dvec3 const &Position)
{
	for (auto const &path : Track.m_paths)
		for (auto const which : {segment_data::point::start, segment_data::point::end})
			if (auto const distance{glm::distance(path.points[which], Position)}; distance < Nearest.distance)
				Nearest = {distance, path.points[which].y - Position.y};
}

// the end of the first path of the track which lies at the point
std::optional<editor_track::point_kind> endAt(TTrack const &Track, glm::dvec3 const &Point)
{
	auto const &path{Track.m_paths.front()};
	if (glm::distance(path.points[segment_data::point::start], Point) < 0.01)
		return editor_track::point_kind::start;
	if (glm::distance(path.points[segment_data::point::end], Point) < 0.01)
		return editor_track::point_kind::end;
	return std::nullopt;
}

} // namespace

double SweepStretch::top() const
{
	double highest{-1000.0};
	for (auto const &[lateral, height] : points)
		if (lateral < edge + 0.15)
			highest = std::max(highest, height);
	return highest;
}

std::map<int, SweepStretch> sweepStretches(sweep_node const &Sweep, double const Step)
{
	double const sign{Sweep.definition().lateral >= 0.0 ? 1.0 : -1.0};
	std::map<int, SweepStretch> stretches;
	for (auto const &shape : Sweep.create_shapes())
		for (auto const &vertex : shape.data().vertices)
		{
			double lateral;
			auto const station{Sweep.project(vertex.position, lateral)};
			if (lateral * sign <= 0.0)
				continue;
			auto const axis{Sweep.frame_at(station)};
			auto &entry{stretches[static_cast<int>(std::floor(station / Step))]};
			entry.edge = std::min(entry.edge, std::abs(lateral));
			entry.points.emplace_back(std::abs(lateral), vertex.position.y - axis.position.y);
		}
	return stretches;
}

std::map<int, std::pair<double, double>> sweepColumns(sweep_node const &Sweep, double const Station)
{
	std::map<int, std::pair<double, double>> columns;
	for (auto const &shape : Sweep.create_shapes())
		for (auto const &vertex : shape.data().vertices)
		{
			double lateral;
			auto const at{Sweep.project(vertex.position, lateral)};
			if (std::abs(at - Station) > 1.0)
				continue;
			auto const axis{Sweep.frame_at(at)};
			auto const height{vertex.position.y - axis.position.y - 0.18 - sweep_node::rail_head(axis.roll, Sweep.definition().lateral)};
			auto &[lowest, highest]{columns.try_emplace(static_cast<int>(std::floor(lateral / 0.1)), std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()).first->second};
			lowest = std::min(lowest, height);
			highest = std::max(highest, height);
		}
	return columns;
}

TTrack *nearestPlainTrack(glm::dvec3 const &Point)
{
	TTrack *nearest{nullptr};
	double distance{1e9};
	for (auto *track : simulation::Paths.sequence())
	{
		if (false == isPlain(track))
			continue;
		if (auto const d{geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, Point)), Point)}; d < distance)
		{
			distance = d;
			nearest = track;
		}
	}
	return nearest;
}

TTrack *trackOverKind(std::string_view const Kind)
{
	for (auto *track : simulation::Paths.sequence())
	{
		if (false == isPlain(track))
			continue;
		if (auto const found{alignment_store::on_track(*track)}; found.has_value() && alignment_store::describe(alignment_store::records()[found->record].result.elements[found->element]).kind == Kind)
			return track;
	}
	return nullptr;
}

std::vector<PathEnd> pathEndsNear(glm::dvec3 const &Point, double const Radius)
{
	std::vector<PathEnd> ends;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		for (std::size_t i = 0; i < track->m_paths.size(); ++i)
			addPathEnds(ends, *track, i, Point, Radius);
	}
	return ends;
}

std::pair<std::size_t, std::size_t> checkRolls(std::vector<PathEnd> const &Ends)
{
	std::size_t joints{0};
	std::size_t wrong{0};
	for (std::size_t a = 0; a < Ends.size(); ++a)
		for (std::size_t b = a + 1; b < Ends.size(); ++b)
		{
			auto const &one{Ends[a]};
			auto const &other{Ends[b]};
			if (one.track == other.track || glm::distance(one.position, other.position) > 0.02)
				continue;
			++joints;
			// leaving the joint both ways, one path's cant is the other's turned round
			if (std::abs(one.roll + other.roll) > 0.05)
			{
				++wrong;
				WriteLog(format("SELFTEST rollcheck %s/%zu %s and %s/%zu %s at %.2f %.2f %.2f: cant %.3f vs %.3f deg", one.track->name().c_str(), one.path, one.last ? "end" : "start", other.track->name().c_str(), other.path, other.last ? "end" : "start", one.position.x, one.position.y, one.position.z, one.roll, -other.roll));
			}
		}
	return {joints, wrong};
}

OtherEnd nearestOtherEnd(TTrack const *Own, glm::dvec3 const &Position)
{
	OtherEnd nearest;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && track != Own && false == track->m_editorremoved)
			takeNearerEnd(nearest, *track, Position);
	return nearest;
}

void logPathsNear(TTrack const &Track, glm::dvec3 const &Point, double const Radius)
{
	for (std::size_t i = 0; i < Track.m_paths.size(); ++i)
	{
		auto const &path{Track.m_paths[i]};
		auto const &a{path.points[segment_data::point::start]};
		auto const &b{path.points[segment_data::point::end]};
		if (geometry::plan_distance(a, Point) > Radius && geometry::plan_distance(b, Point) > Radius)
			continue;
		auto const &c1{path.points[segment_data::point::control1]};
		auto const &c2{path.points[segment_data::point::control2]};
		WriteLog(format("SELFTEST path %s/%zu %s: %.3f %.3f -> %.3f %.3f, c1 %.3f %.3f, c2 %.3f %.3f, %.3f m, y %.3f -> %.3f, cant %.2f -> %.2f deg", Track.name().c_str(), i, Track.eType == tt_Switch ? "switch" : "normal", a.x, a.z, b.x, b.z, c1.x, c1.z, c2.x, c2.z, geometry::bezier{path}.plan_length(), a.y, b.y, path.rolls[0], path.rolls[1]));
	}
}

void logCurveTracks(editor_track::chain const &Chain)
{
	for (auto const *part : Chain.tracks)
	{
		auto const &path{part->m_paths.front()};
		auto const &a{path.points[segment_data::point::start]};
		auto const &b{path.points[segment_data::point::end]};
		WriteLog(format("SELFTEST analyse track %s: %.2f %.2f -> %.2f %.2f, R %.1f", part->name().c_str(), a.x, a.z, b.x, b.z, static_cast<double>(path.radius)));
	}
}

std::string boundFile(infra::binding const &Binding, std::string_view const Missing)
{
	if (Binding.type == infra::kind::include)
		return *scene::Layers.instance(Binding.include).file;
	if (Binding.type != infra::kind::model)
		return infra::name(Binding.type);
	auto const *model{static_cast<TAnimModel const *>(Binding.node)};
	return model->Model() != nullptr ? model->Model()->NameGet() : std::string{Missing};
}

void addUse(std::map<std::string, TemplateUse, std::less<>> &Uses, infra::binding const &Binding)
{
	if (Binding.anchors.empty() || (Binding.type != infra::kind::include && Binding.type != infra::kind::model))
		return;
	auto const file{boundFile(Binding, {})};
	if (file.empty())
		return;
	auto &entry{Uses[file]};
	entry.kind = infra::name(Binding.type);
	entry.group = infra::name(Binding.group);
	entry.offsets.push_back(Binding.anchors.front().offset);
	entry.heights.push_back(Binding.anchors.front().height);
	if (Binding.turns)
	{
		auto const turn{std::fmod(glm::degrees(Binding.yaw), 360.0)};
		entry.turns.push_back(turn < 0.0 ? turn + 360.0 : turn);
	}
}

MovedTracks moveWithNeighbours(TTrack &Track, glm::dvec3 const &Offset)
{
	MovedTracks moved{{&Track}, {{&Track, editor_track::capture(Track)}}};
	auto const &path{Track.m_paths.front()};
	for (std::array const ends{path.points[segment_data::point::start], path.points[segment_data::point::end]}; auto const &end : ends)
		for (auto *neighbour : {Track.trPrev, Track.trNext})
		{
			if (neighbour == nullptr || neighbour->m_paths.empty() || std::ranges::find(moved.tracks, neighbour) != moved.tracks.end())
				continue;
			if (auto const joined{endAt(*neighbour, end)}; joined.has_value())
			{
				moved.before.emplace_back(neighbour, editor_track::capture(*neighbour));
				editor_track::move_point(*neighbour, {0, *joined}, end + Offset);
				moved.tracks.push_back(neighbour);
			}
		}
	editor_track::translate(Track, Offset);
	return moved;
}

} // namespace editor_selftest
