/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "simulation/fixedstep.h"

class TCamera;

namespace simulation {

// the poses the vehicles are drawn in with physics.fixedstep (simulation/fixedstep.h): each vehicle between its pose before the last
// frame of the simulation and its pose now, one such frame behind. the drawn poses are written into the vehicles only while the frame is
// drawn, and the poses of the physics are put back after it, so nothing the simulation computes ever sees a drawn pose. the poses are
// kept here, by the places of the vehicles in the table (simulation::Vehicles, which only grows), not in the vehicles
class render_poses {
public:
	// the poses of the vehicles before a frame of the simulation, the last one of the drawn frame
	void before_frame();
	// that frame is done
	void after_frame();
	// writes the drawn poses into the vehicles, Leftover seconds after the last frame of the simulation as of the moment the frame is
	// drawn (fixed_step::drawn_leftover()), and moves the camera
	// with the vehicle it goes with: where it looks, and where it stands too when it Rides with it (not a camera standing by the
	// track). the headlights of the vehicles are put in the drawn poses as well, and the velocities of the frame are the way the
	// vehicles went since the frame drawn before
	void apply(double Leftover, TCamera &Camera, bool Rides);
	// puts the poses of the physics and the camera back
	void restore(TCamera &Camera);

private:
	std::vector<fixed_step::pose> m_before; // before the last frame of the simulation
	std::vector<fixed_step::pose> m_physics; // of the physics, while the drawn ones are in the vehicles
	std::vector<std::uint8_t> m_hasbefore; // m_before holds a pose
	std::vector<glm::dvec3> m_drawn; // where the vehicles were drawn in the frame before
	std::vector<std::uint8_t> m_hasdrawn; // m_drawn holds a place
	bool m_framed { false };
	bool m_applied { false };
	glm::dvec3 m_camerapos { 0.0 };
	glm::dvec3 m_cameralookat { 0.0 };
};

render_poses &RenderPoses();

} // namespace simulation
