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

#include "simulation/fixedstep.h"
#include "simulation/simulation.h"
#include "vehicle/Camera.h"
#include "vehicle/DynObj.h"
#include "utilities/Globals.h"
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
double near_range() {
	auto const range { static_cast<double>(Global.BaseDrawRange) * std::max(1.0, static_cast<double>(Global.fDistanceFactor)) * 2.0 + 250.0 };
	return range * std::max(1.0, static_cast<double>(Global.ZoomFactor)) + 1000.0;
}

} // namespace

void render_poses::select_near(TCamera const &Camera) {
	m_near.clear();
	auto const &vehicles { Vehicles.sequence() };
	auto const &positions { Vehicles.positions() };
	auto const range { near_range() };
	auto const rangesquared { range * range };
	for (std::size_t index = 0; index < vehicles.size(); ++index) {
		// one the update hasn't seen yet is taken as near
		if (index >= positions.size() || glm::length2(positions[index] - Camera.Pos) <= rangesquared || vehicles[index] == Camera.m_owner)
			m_near.emplace_back(vehicles[index]);
	}
}

void render_poses::before_frame() {
	++m_frame;
	select_near(Global.pCamera);
	for (auto *vehicle : m_near) {
		auto const now { pose_of(*vehicle) };
		update_tick(*vehicle, now);
		vehicle->m_stepbefore = now;
		vehicle->m_stepframe = m_frame;
	}
}

// physics.lod: a vehicle going kinematically moved since the last drawn frame when its pose changed: a tick of its consist. one which
// wasn't near in the frame before starts without one
void render_poses::update_tick(TDynamicObject &Vehicle, fixed_step::pose const &Now) const {
	if (false == Vehicle.IsKinematic() || Vehicle.m_stepframe + 1 != m_frame) {
		Vehicle.m_hastick = false;
		return;
	}
	if (Now.position != Vehicle.m_stepbefore.position) {
		// drawn from where it was before the tick, or where it's drawn now if it was still on its way there, to where it got
		Vehicle.m_tickfrom = Vehicle.m_hastick ? Vehicle.m_tickto : Vehicle.m_stepbefore;
		Vehicle.m_tickto = Now;
		Vehicle.m_tickspan = std::max(Vehicle.KinematicTickTime(), fixed_step::frame);
		Vehicle.m_tickat = Timer::GetTime();
		Vehicle.m_hastick = true;
	}
}

void render_poses::after_frame() {
	m_framed = true;
}

void render_poses::apply(double const Leftover, TCamera &Camera) {
	if (m_applied || false == m_framed)
		return;
	auto const fraction { fixed_step::drawn_fraction(Leftover) };
	m_camerapos = Camera.Pos;
	m_cameralookat = Camera.LookAt;
	for (auto *vehicle : m_near) {
		vehicle->m_physicspose = pose_of(*vehicle);
		if (vehicle->m_stepframe != m_frame)
			continue;
		// the time of the simulation the vehicle is drawn at, one frame of it behind
		auto const drawnat { Timer::GetTime() - ( 1.0 - fraction ) * fixed_step::frame };
		auto const drawn { (
		    vehicle->m_hastick ?
		        fixed_step::blend(vehicle->m_tickfrom, vehicle->m_tickto,
		                          std::clamp((drawnat - vehicle->m_tickat) / vehicle->m_tickspan, 0.0, 1.0)) :
		        fixed_step::blend(vehicle->m_stepbefore, vehicle->m_physicspose, fraction) ) };
		set_pose(*vehicle, drawn);
		if (vehicle == Camera.m_owner) {
			// the camera goes with its vehicle: in its cab, or watching it from where it was put against it
			Camera.Pos = fixed_step::carry(m_camerapos, vehicle->m_physicspose, drawn);
			Camera.LookAt = fixed_step::carry(m_cameralookat, vehicle->m_physicspose, drawn);
		}
	}
	m_applied = true;
}

void render_poses::restore(TCamera &Camera) {
	if (false == m_applied)
		return;
	for (auto *vehicle : m_near)
		set_pose(*vehicle, vehicle->m_physicspose);
	Camera.Pos = m_camerapos;
	Camera.LookAt = m_cameralookat;
	m_applied = false;
}

render_poses &RenderPoses() {
	static render_poses poses;
	return poses;
}

} // namespace simulation
