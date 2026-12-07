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
class TDynamicObject;

namespace simulation {

// the poses the vehicles are drawn in with physics.fixedstep (simulation/fixedstep.h): each vehicle between its pose before the last
// frame of the simulation and its pose now, one such frame behind. the drawn poses are written into the vehicles only while the frame is
// drawn, and the poses of the physics are put back after it, so nothing the simulation computes ever sees a drawn pose. the poses are
// kept here, by the places of the vehicles in the table (simulation::Vehicles, which only grows), not in the vehicles. only the
// vehicles near enough to the camera to be drawn get them: the others are drawn, if at all, in the poses of the physics. a vehicle
// coming near starts in the pose of its physics, and goes between the poses from the next frame of the simulation on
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
	// physics.lod: a vehicle going kinematically moves only in the ticks of its consist. it's drawn going from where it was before
	// the last tick to where the tick put it, over the time of the tick: one tick behind, and smooth instead of a jump every tick
	struct tick {
		fixed_step::pose from;
		fixed_step::pose to;
		double span { 0.0 }; // the time of the last tick [s]
		double at { 0.0 }; // the time of the simulation it was seen at [s]
		bool has { false };
	};

	void update_tick(std::size_t Index, TDynamicObject const &Vehicle, fixed_step::pose const &Now);
	// the places of the vehicles near the camera, and of the one the camera goes with
	void select_near(TCamera const &Camera);

	std::uint64_t m_frame { 0 }; // the frames of the simulation before_frame() was called for
	std::uint64_t m_drawnframes { 0 }; // the drawn frames apply() wrote the poses for
	std::vector<std::uint32_t> m_near; // of select_near()
	// by the places of the vehicles
	std::vector<fixed_step::pose> m_before; // before the last frame of the simulation
	std::vector<fixed_step::pose> m_physics; // of the physics, while the drawn ones are in the vehicles
	std::vector<std::uint64_t> m_stepframe; // the frame m_before was kept in, 0 none
	std::vector<tick> m_ticks;
	std::vector<glm::dvec3> m_drawn; // where the vehicles were drawn in the frame drawn before
	std::vector<std::uint64_t> m_drawnframe; // the drawn frame m_drawn was kept in, 0 none: a vehicle that wasn't near has no way
	bool m_framed { false };
	bool m_applied { false };
	glm::dvec3 m_camerapos { 0.0 };
	glm::dvec3 m_cameralookat { 0.0 };
};

render_poses &RenderPoses();

} // namespace simulation
