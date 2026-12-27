/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <limits>
#include <optional>

#include <glm/glm.hpp>

// the box around the vertices of parts of a model. its middle is where they are seen, which the pivot of a part need not be:
// the needle of a gauge turns around a point far from it, a flap around its hinge
class model_box
{
  public:
	template <class Positions_> void add(Positions_ const &Positions, glm::mat4 const &Transform)
	{
		for (glm::vec3 const &position : Positions)
		{
			auto const point{glm::vec3{Transform * glm::vec4{position, 1.f}}};
			m_least = glm::min(m_least, point);
			m_most = glm::max(m_most, point);
			m_empty = false;
		}
	}
	bool empty() const { return m_empty; }
	glm::vec3 const &least() const { return m_least; }
	glm::vec3 const &most() const { return m_most; }
	// none of a box with nothing in it
	std::optional<glm::vec3> middle() const { return m_empty ? std::nullopt : std::optional<glm::vec3>{(m_least + m_most) * 0.5f}; }

  private:
	glm::vec3 m_least{std::numeric_limits<float>::max()};
	glm::vec3 m_most{std::numeric_limits<float>::lowest()};
	bool m_empty{true};
};
