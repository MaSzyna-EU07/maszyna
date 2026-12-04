/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include "simulation/fixedstep.h"

class TCamera;
class TDynamicObject;

namespace simulation {

// the poses the vehicles are drawn in with physics.fixedstep (simulation/fixedstep.h): each vehicle between its pose before the last
// frame of the simulation and its pose now, one such frame behind. the drawn poses are written into the vehicles only while the frame is
// drawn, and the poses of the physics are put back after it, so nothing the simulation computes ever sees a drawn pose
class render_poses {
public:
	// the poses of the vehicles before a frame of the simulation, the last one of the drawn frame
	void before_frame();
	// that frame is done
	void after_frame();
	// writes the drawn poses into the vehicles, Leftover seconds of the accumulator waiting for the next step, and moves the camera
	// with the vehicle it goes with
	void apply(double Leftover, TCamera &Camera);
	// puts the poses of the physics and the camera back
	void restore(TCamera &Camera);

private:
	void update_tick(TDynamicObject &Vehicle, fixed_step::pose const &Now) const;

	bool m_framed { false };
	bool m_applied { false };
	glm::dvec3 m_camerapos { 0.0 };
	glm::dvec3 m_cameralookat { 0.0 };
};

render_poses &RenderPoses();

} // namespace simulation
