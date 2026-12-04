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

} // namespace

void render_poses::before_frame() {
	for (auto *vehicle : Vehicles.sequence()) {
		vehicle->m_stepbefore = pose_of(*vehicle);
		vehicle->m_hasstepbefore = true;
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
	for (auto *vehicle : Vehicles.sequence()) {
		vehicle->m_physicspose = pose_of(*vehicle);
		if (false == vehicle->m_hasstepbefore)
			continue;
		auto const drawn { fixed_step::blend(vehicle->m_stepbefore, vehicle->m_physicspose, fraction) };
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
	for (auto *vehicle : Vehicles.sequence())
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
