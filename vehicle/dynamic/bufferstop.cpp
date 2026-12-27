/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the buffer stops ahead of the ends of the vehicle (physics.bufferstops, physics/bufferstop.h)

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "physics/bufferstop.h"
#include "simulation/simulation.h"
#include "utilities/globalsimulation.h"
#include "world/Track.h"
#include "world/bufferstops.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>

namespace {

struct found_stop {
	TTrack const *track{nullptr};
	int end{0};
	std::shared_ptr<bufferstop::installation> stop;
};

// the track the route goes on to past the end of the given one, none past a free end; the direction of the route (> 0:
// towards point 2 of the track) turns over where the next track is joined the other way round
TTrack const *nextOnRoute(TTrack const *track, int &direction) {
	if (direction > 0) {
		if (track->iNextDirection) {
			direction = -direction;
		}
		return track->CurrentNext();
	}
	if (false == track->iPrevDirection) {
		direction = -direction;
	}
	return track->CurrentPrev();
}

// the stop at the free end of the route of an end of the vehicle: the route of the end along the tracks from the active
// axle, as find_vehicle() takes it, up to the free end with a stop
found_stop findStop(TDynamicObject const &vehicle, VehicleEnd const end) {
	// the range of the scan of the neighbours
	auto const scanRange{std::max(10.0, std::abs(vehicle.physics->V())) + 40.0};
	auto direction{end == VehicleEnd::front ? 1 : -1};
	auto const *track{vehicle.RaTrackGet()};
	if (vehicle.RaDirectionGet() < 0) {
		direction = -direction;
	}
	auto distance{direction > 0 ? track->Length() - vehicle.RaTranslationGet() : vehicle.RaTranslationGet()};
	while (track != nullptr) {
		auto const trackend{direction > 0 ? 1 : 0};
		if (auto const &stop{track->bufferstop(trackend)}; stop != nullptr) {
			return {track, trackend, stop};
		}
		if (distance > scanRange) {
			return {};
		}
		auto const *next{nextOnRoute(track, direction)};
		if (next == nullptr || TestFlag(next->iCategoryFlag, 0x80)) {
			// a free end without a stop, or the piece past it made for a vehicle that ran off it
			return {};
		}
		track = next;
		distance += track->Length();
	}
	return {};
}

} // namespace

void TDynamicObject::update_track_ends() {

	for (auto const end : VehicleEnds) {
		auto &contact{physics->TrackEnds[end]};
		// the scenery is told of the hit of the frame before, on the main thread
		// taken out first: what the scenery does with it can't reach the one held here
		if (auto const notice{std::exchange(contact.pending, std::nullopt)}; notice.has_value()) {
			simulation::State.report_buffer_stop(*this, *notice);
		}
	}
	FindTrackEnds();
}

bool TDynamicObject::HasTrackEndNotice() const {
	return std::ranges::any_of(VehicleEnds, [this](VehicleEnd const end) { return physics->TrackEnds[end].pending.has_value(); });
}

void TDynamicObject::FindTrackEnds() {

	auto const active{simulation::Paths.buffer_stops() > 0 && Global.buffer_stops != GlobalSimulation::bufferstop_mode::off &&
	                  Global.collisions != GlobalSimulation::collision_model::old && TestFlag(physics->CategoryFlag, 1) &&
	                  false == physics->DamageFlag.HasAll(VehicleDamage::derailed) && RaTrackGet() != nullptr};
	for (auto const end : VehicleEnds) {
		auto &contact{physics->TrackEnds[end]};
		auto const previous{contact.stop};
		contact.stop = nullptr;
		contact.gap = 10000.0;
		auto const &coupler{physics->Couplers[end]};
		if (false == active || coupler.Connected != nullptr) {
			// coupled, the vehicle there stands between this end and any stop
			continue;
		}
		auto const found{findStop(*this, end)};
		if (found.stop == nullptr || found.stop->now.spent()) {
			// none, or a wreck: the end is a free one
			continue;
		}
		// the gap from the buffer face of the end to the face of the stop, along the track at the end
		auto const outward{bufferstops::outward(*found.track, found.end)};
		auto const face{bufferstops::face(*found.track, found.end, found.stop->stop.setback)};
		auto const gap{glm::dot(face - vCoulpler[end], outward) - coupler.adapter_length};
		if (auto const &neighbour{physics->Neighbours[end]}; neighbour.vehicle != nullptr && neighbour.distance < gap) {
			// a vehicle in between is the obstacle
			continue;
		}
		if (previous != found.stop) {
			// another stop: no hit under way with it
			contact.touching = false;
			contact.reported = false;
			contact.worst = bufferstop::outcome::none;
			contact.vehicle_crush = 0.0;
		}
		contact.stop = found.stop;
		contact.gap = gap;
	}
}
