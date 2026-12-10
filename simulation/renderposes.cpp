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
#include "rendering/lightarray.h"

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
	auto const &vehicles { Vehicles.sequence() };
	m_before.resize(vehicles.size());
	m_physics.resize(vehicles.size());
	m_hasbefore.resize(vehicles.size(), 0);
	for (std::size_t index = 0; index < vehicles.size(); ++index) {
		m_before[index] = pose_of(*vehicles[index]);
		m_hasbefore[index] = 1;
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
	// the vehicles added since the last frame of the simulation are drawn where they are
	m_physics.resize(vehicles.size());
	m_hasbefore.resize(vehicles.size(), 0);
	m_drawn.resize(vehicles.size());
	m_hasdrawn.resize(vehicles.size(), 0);
	for (std::size_t index = 0; index < vehicles.size(); ++index) {
		auto *vehicle { vehicles[index] };
		m_physics[index] = pose_of(*vehicle);
		if (m_hasbefore[index] == 0)
			continue;
		auto const drawn { fixed_step::blend(m_before[index], m_physics[index], fraction) };
		set_pose(*vehicle, drawn);
		// the physics gives its speed times the length of the frame, but the drawn poses don't go on as evenly: a frame which runs no
		// frame of the simulation, or two, moves them by more or less. the temporal anti-aliasing would take the vehicle from where
		// it wasn't in the frame before
		if (m_hasdrawn[index] != 0)
			vehicle->SetDrawnMovement(fixed_step::drawn_movement(m_drawn[index], drawn.position));
		m_drawn[index] = drawn.position;
		m_hasdrawn[index] = 1;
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
	for (std::size_t index = 0; index < m_physics.size(); ++index)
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
