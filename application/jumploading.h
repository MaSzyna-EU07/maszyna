/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <optional>

#include <glm/vec3.hpp>

// after the camera jumped far (to another vehicle, to a saved view) the textures and the geometry of the place are made with the scene
// not drawn, a part in each frame, rather than all in the first frame drawn there. the simulation goes on meanwhile. the main thread
class jump_loading
{
  public:
	static jump_loading &instance();
	// once a frame, with the place of the camera for it, before it's drawn
	void Update(glm::dvec3 const &Camera);
	// the driver mode is left: what is loaded by then stays, the rest comes as it's drawn
	void Stop();
	bool Active() const
	{
		return m_active;
	}
	// of what was missing, from 0 to 1
	float Progress() const;

  private:
	void begin(glm::dvec3 const &Camera);
	void load(glm::dvec3 const &Camera);

	std::optional<glm::dvec3> m_camera; // at the last frame
	std::chrono::steady_clock::time_point m_start;
	std::size_t m_total{0};
	std::size_t m_left{0};
	bool m_active{false};
};
