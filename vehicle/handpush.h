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

#include <cmath>

// a button or a switch of the cab pushed by a finger, a palm or a fist (vr)
namespace hand_push
{

// what a push does to a control: the first or the second way it's worked (cab_binding)
enum class outcome
{
	nothing,
	first,
	second
};

struct control
{
	bool springs{false}; // it comes back when it's let go
	bool twoWays{false}; // springs both ways from the middle, or has a way back of its own
	bool slides{false}; // it goes in and out, rather than over
	bool on{false};
};

// Grows: it's pushed the way its value grows
constexpr outcome Push(control const &Control, bool const Grows)
{
	if (Control.twoWays)
	{
		return Grows ? outcome::first : outcome::second;
	}
	// a button is pushed in, whether it stays there or not; a switch goes over to its other side only
	if (Control.springs || Control.slides || (Grows != Control.on))
	{
		return outcome::first;
	}
	return outcome::nothing;
}

// out of the side of the triangle A, B, C which is drawn (its corners go counter-clockwise there), not of length 1
inline glm::vec3 Outwards(glm::vec3 const &A, glm::vec3 const &B, glm::vec3 const &C)
{
	return glm::cross(B - A, C - A);
}

// whether Place is on the drawn side of the triangle: a finger is stopped from there only, and goes freely through from behind
inline bool InFront(glm::vec3 const &Place, glm::vec3 const &A, glm::vec3 const &B, glm::vec3 const &C)
{
	return glm::dot(Place - A, Outwards(A, B, C)) > 0.f;
}

// the way of a finger from where it touched a control, along the axis the control moves on
class way
{
  public:
	// Axis: of length 1; Both: a push the other way counts too; Depth: how far the finger goes to work the control, m
	way(glm::vec3 const &Touched, glm::vec3 const &Axis, bool const Both, float const Depth) : touched{Touched}, axis{Axis}, both{Both}, depth{Depth} {}

	// the finger went to Place; true when the control is worked or let go by that (Pushed())
	bool Move(glm::vec3 const &Place)
	{
		auto const travel{glm::dot(Place - touched, axis)};
		auto const was{pushed};
		if (pushed == 0)
		{
			pushed = travel >= depth ? 1 : 0;
			if (both && (travel <= -depth))
			{
				pushed = -1;
			}
		}
		// a finger which trembles doesn't let it go
		else if (travel * static_cast<float>(pushed) < depth * slack)
		{
			pushed = 0;
		}
		beyond = pushed != 0 ? travel - depth * static_cast<float>(pushed) : 0.f;
		away = (false == both) && (travel < -depth);
		return pushed != was;
	}
	// 1: worked the way of the axis, -1: the other way, 0: not
	int Pushed() const
	{
		return pushed;
	}
	// from the finger to where the control stops it
	glm::vec3 Stop() const
	{
		return -axis * beyond;
	}
	// the finger went back from the control
	bool Away() const
	{
		return away;
	}

  private:
	static constexpr float slack{0.4f};

	glm::vec3 touched;
	glm::vec3 axis;
	bool both;
	float depth;
	int pushed{0};
	float beyond{0.f};
	bool away{false};
};

} // namespace hand_push
