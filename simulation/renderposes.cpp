/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/renderposes.h"

#include "simulation/simulation.h"
#include "vehicle/Camera.h"
#include "vehicle/DynObj.h"
#include "rendering/lightarray.h"
#include "utilities/globalgraphics.h"
#include "utilities/Timer.h"

#include <algorithm>

namespace simulation {

namespace {

fixed_step::pose pose_of(TDynamicObject const &Vehicle) {
	fixed_step::pose result;
	result.position = Vehicle.vPosition;
	result.up = Vehicle.vUp;
	result.front = Vehicle.vFront;
	result.left = Vehicle.vLeft;
	result.matrix = Vehicle.mMatrix;
	return result;
}

void set_pose(TDynamicObject &Vehicle, fixed_step::pose const &Pose) {
	Vehicle.vPosition = Pose.position;
	Vehicle.vUp = Pose.up;
	Vehicle.vFront = Pose.front;
	Vehicle.vLeft = Pose.left;
	Vehicle.mMatrix = Pose.matrix;
}

// how far from the camera a vehicle can be drawn [m]: the range of the scenery with the margins of the walk of the cells, for the
// zoom and the factor of the distances, twice over for the viewports which draw farther
double nearRange() {
	auto const reach { static_cast<double>(Global.BaseDrawRange) * std::max(1.0, static_cast<double>(Global.fDistanceFactor)) * 2.0 + 250.0 };
	return reach * std::max(1.0, static_cast<double>(Global.ZoomFactor)) + 1000.0;
}

} // namespace

void render_poses::selectNear(TCamera const &Camera) {
	m_near.clear();
	auto const &vehicles { Vehicles.sequence() };
	auto const &positions { Vehicles.positions() };
	auto const reach { nearRange() };
	auto const rangesquared { reach * reach };
	for (std::size_t index = 0; index < vehicles.size(); ++index) {
		// the vehicles of the other players move with the drawn frames already, not with those of the simulation
		if (vehicles[index]->is_remote_mp)
			continue;
		// one the update hasn't seen yet is taken as near
		if (index >= positions.size() || glm::length2(positions[index] - Camera.Pos) <= rangesquared || vehicles[index] == Camera.m_owner)
			m_near.emplace_back(static_cast<std::uint32_t>(index));
	}
}

void render_poses::before_frame() {
	++m_frame;
	auto const &vehicles { Vehicles.sequence() };
	m_before.resize(vehicles.size());
	m_physics.resize(vehicles.size());
	m_stepframe.resize(vehicles.size(), 0);
	m_ticks.resize(vehicles.size());
	m_drawn.resize(vehicles.size());
	m_drawnframe.resize(vehicles.size(), 0);
	selectNear(Global.pCamera);
	for (auto const index : m_near) {
		auto const now { pose_of(*vehicles[index]) };
		updateTick(index, *vehicles[index], now);
		m_before[index] = now;
		m_stepframe[index] = m_frame;
	}
}

// physics.lod: a vehicle going kinematically moved since the last drawn frame when its pose changed: a tick of its consist. one which
// wasn't near in the frame before starts without one
void render_poses::updateTick(std::size_t const Index, TDynamicObject const &Vehicle, fixed_step::pose const &Now) {
	auto &tick { m_ticks[Index] };
	if (false == Vehicle.IsKinematic() || m_stepframe[Index] + 1 != m_frame) {
		tick.has = false;
		return;
	}
	if (Now.position != m_before[Index].position) {
		// drawn from where it was before the tick, or where it's drawn now if it was still on its way there, to where it got
		tick.from = tick.has ? tick.to : m_before[Index];
		tick.to = Now;
		tick.span = std::max(Vehicle.KinematicTickTime(), fixed_step::frame);
		tick.at = Timer::GetTime();
		tick.has = true;
	}
}

void render_poses::after_frame() {
	m_framed = true;
}

void render_poses::apply(double const Leftover, TCamera &Camera, bool const Rides) {
	if (m_applied || false == m_framed)
		return;
	auto const fraction { fixed_step::drawn_fraction(Leftover) };
	m_camerapos = Camera.Pos;
	m_cameralookat = Camera.LookAt;
	auto const &vehicles { Vehicles.sequence() };
	// the time of the simulation the vehicles are drawn at, one frame of it behind
	auto const drawnat { Timer::GetTime() - ( 1.0 - fraction ) * fixed_step::frame };
	++m_drawnframes;
	for (auto const index : m_near) {
		auto *vehicle { vehicles[index] };
		m_physics[index] = pose_of(*vehicle);
		if (m_stepframe[index] != m_frame)
			continue;
		auto const &tick { m_ticks[index] };
		auto const drawn { (
		    tick.has ?
		        fixed_step::blend(tick.from, tick.to, std::clamp((drawnat - tick.at) / tick.span, 0.0, 1.0)) :
		        fixed_step::blend(m_before[index], m_physics[index], fraction) ) };
		set_pose(*vehicle, drawn);
		// the physics gives its speed times the length of the frame, but the drawn poses don't go on as evenly: a frame which runs no
		// frame of the simulation, or two, moves them by more or less. the temporal anti-aliasing would take the vehicle from where
		// it wasn't in the frame before
		if (m_drawnframe[index] != 0 && m_drawnframe[index] + 1 == m_drawnframes)
			vehicle->SetDrawnMovement(fixed_step::drawn_movement(m_drawn[index], drawn.position));
		m_drawn[index] = drawn.position;
		m_drawnframe[index] = m_drawnframes;
		if (vehicle == Camera.m_owner) {
			// the camera goes with its vehicle: in its cab, or watching it from where it was put against it
			if (Rides)
				Camera.Pos = fixed_step::carry(m_camerapos, m_physics[index], drawn);
			Camera.LookAt = fixed_step::carry(m_cameralookat, m_physics[index], drawn);
		}
	}
	// only the renderers read the headlights, and the next frame of the simulation puts them where the physics is
	Lights.update_positions();
	m_applied = true;
}

void render_poses::restore(TCamera &Camera) {
	if (false == m_applied)
		return;
	auto const &vehicles { Vehicles.sequence() };
	for (auto const index : m_near)
		set_pose(*vehicles[index], m_physics[index]);
	Camera.Pos = m_camerapos;
	Camera.LookAt = m_cameralookat;
	m_applied = false;
}

render_poses &RenderPoses() {
	static render_poses poses;
	return poses;
}

} // namespace simulation
