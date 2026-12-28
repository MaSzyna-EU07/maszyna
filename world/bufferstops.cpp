/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the buffer stops at the free ends of the rail tracks (physics.bufferstops, physics/bufferstop.h): those the scenery
// marks on its tracks, and with auto those its models of the stops give

#include "stdafx.h"
#include "world/bufferstops.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <vector>

#include "world/Track.h"
#include "physics/bufferstop.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "simulation/simulation.h"
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"

namespace bufferstops {

glm::dvec3 end_point(TTrack const &Track, int const End) {
	auto const &segment{Track.CurrentSegment()};
	return End == 0 ? segment->FastGetPoint_0() : segment->FastGetPoint_1();
}

glm::dvec3 outward(TTrack const &Track, int const End) {
	// from a point a metre inside the track, or half of it for a shorter one, to the end
	auto const length{Track.Length()};
	auto const back{std::min(1.0, 0.5 * length)};
	glm::dvec3 inner;
	glm::vec3 rotation;
	Track.CurrentSegment()->RaPositionGet(End == 0 ? back : length - back, inner, rotation);
	// level: across the vertical of the body at the end, the y of the world only on the plane
	auto const end{end_point(Track, End)};
	auto const direction{world_geometry::level_vector(end, end - inner)};
	auto const size{glm::length(direction)};
	return size > 1e-6 ? direction / size : glm::dvec3{0.0, 0.0, 1.0};
}

glm::dvec3 face(TTrack const &Track, int const End, double const Setback) {
	return end_point(Track, End) - Setback * outward(Track, End);
}

} // namespace bufferstops

namespace {

// a stop stands only at the free end of a plain rail track: not on a switch or a road, nor at the piece the vehicles
// running off an end make past it (auto_null)
bool takes_stop(TTrack const &Track) {
	return Track.eType == tt_Normal && TestFlag(Track.iCategoryFlag, 1) && false == TestFlag(Track.iCategoryFlag, 0x80);
}

bool is_free(TTrack const &Track, int const End) {
	return (End == 0 ? Track.CurrentPrev() : Track.CurrentNext()) == nullptr;
}

// a model must stand about level with the end: not on a bridge over it, nor under it [m]
constexpr double model_height_reach{3.0};

// a free end without the attribute, for the models
struct free_end {
	TTrack *track{nullptr};
	int end{0};
	glm::dvec3 point;
	glm::dvec3 outward;
};

// the models of the stops: each counts for the nearest free end it stands at, the nearest model for an end, which
// Install makes a stop of
template <typename Install_> void install_models(std::vector<free_end> const &Ends, Install_ const &Install) {
	auto const rules{bufferstop::default_rules()};
	struct pick {
		bufferstop::model_rule rule;
		bufferstop::placement placement;
		std::string model;
	};
	std::vector<std::optional<pick>> picks(Ends.size());
	for (auto const *instance : simulation::Instances.sequence()) {
		if (instance == nullptr || instance->Model() == nullptr) {
			continue;
		}
		auto const &file{instance->Model()->NameGet()};
		auto const rule{bufferstop::match(file, rules)};
		if (false == rule.has_value()) {
			continue;
		}
		// the height along the vertical of the body and the rest in the plan, which are y and x, z of the world on the plane
		auto const &location{instance->location()};
		auto const height{world_geometry::height_above_body(location)};
		auto const model{world_geometry::plan_point(location)};
		std::optional<std::size_t> nearest;
		bufferstop::placement placement;
		for (std::size_t index = 0; index < Ends.size(); ++index) {
			auto const &end{Ends[index]};
			if (std::abs(height - world_geometry::height_above_body(end.point)) > model_height_reach) {
				continue;
			}
			auto const point{world_geometry::plan_point(end.point)};
			auto const outward{world_geometry::plan_vector(end.outward)};
			auto const here{bufferstop::place(point.x, point.z, outward.x, outward.z, model.x, model.z)};
			if (bufferstop::at_end(here) && (false == nearest.has_value() || here.distance < placement.distance)) {
				nearest = index;
				placement = here;
			}
		}
		if (false == nearest.has_value()) {
			continue;
		}
		auto &chosen{picks[*nearest]};
		if (false == chosen.has_value() || placement.distance < chosen->placement.distance) {
			chosen = pick{*rule, placement, file};
		}
	}
	for (std::size_t index = 0; index < Ends.size(); ++index) {
		if (false == picks[index].has_value()) {
			continue;
		}
		auto const &chosen{*picks[index]};
		auto stop{bufferstop::preset(chosen.rule.type)};
		stop.setback = bufferstop::model_setback(chosen.placement, chosen.rule);
		Install(*Ends[index].track, Ends[index].end, stop, std::format("model {} at {:.2f} m", chosen.model, chosen.placement.distance));
	}
}

// the stop the scenery marks at an end of a track with its attribute, which install makes a stop of. with automatic
// a free end without the attribute goes to the ends, for the models
template <typename Install_> void installMarked(TTrack &track, int const end, bool const automatic, std::vector<free_end> &ends, Install_ const &install) {
	auto const &attribute{track.m_bufferstopattributes[end]};
	if (attribute.empty()) {
		if (automatic && takes_stop(track) && is_free(track, end)) {
			ends.emplace_back(&track, end, bufferstops::end_point(track, end), bufferstops::outward(track, end));
		}
		return;
	}
	auto const stop{bufferstop::read_attribute(attribute)};
	if (false == stop.has_value()) {
		ErrorLog(std::format(R"(Bad track: bufferstop{} "{}" of track "{}" isn't a buffer stop, ignored)", end + 1, attribute, track.name()));
		return;
	}
	if (stop->type == bufferstop::kind::none) {
		// opted out of the models
		return;
	}
	if (false == takes_stop(track) || false == is_free(track, end)) {
		ErrorLog(std::format("Bad track: bufferstop{} of track \"{}\" at a joined end or not on a plain rail track, ignored", end + 1, track.name()));
		return;
	}
	install(track, end, *stop, "the attribute");
}

} // namespace

void path_table::InitBufferStops() {

	m_bufferstopcount = 0;
	if (Global.buffer_stops == GlobalSimulation::bufferstop_mode::off) {
		return;
	}
	auto const install = [this](TTrack &Track, int const End, bufferstop::definition const &Stop, std::string const &Source) {
		auto stop{std::make_shared<bufferstop::installation>()};
		stop->stop = Stop;
		stop->track = Track.name();
		stop->end = End;
		stop->source = Source;
		Track.bufferstop(End, std::move(stop));
		++m_bufferstopcount;
		// each one with debuglog only: with auto a big scenery has hundreds of them
		if ((Global.iWriteLogEnabled & 4) != 0) {
			WriteLog(std::format("bufferstop: {} end {}: {}, by {}, its face {:.2f} m before the end", Track.name(), End + 1, bufferstop::kind_name(Stop.type), Source, Stop.setback));
		}
	};

	// the free ends without the attribute, for the models
	std::vector<free_end> ends;
	auto const automatic{Global.buffer_stops == GlobalSimulation::bufferstop_mode::automatic};
	for (auto *track : m_items) {
		if (track == nullptr) {
			continue;
		}
		for (int end = 0; end < 2; ++end) {
			installMarked(*track, end, automatic, ends, install);
		}
	}
	auto const marked{m_bufferstopcount};
	install_models(ends, install);
	if (m_bufferstopcount > 0) {
		WriteLog(std::format("bufferstop: {} buffer stops, {} marked on their tracks, {} by the models at the ends", m_bufferstopcount, marked, m_bufferstopcount - marked));
	}
}
