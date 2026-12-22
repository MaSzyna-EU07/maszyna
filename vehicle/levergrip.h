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

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <numeric>

// a lever or a wheel of the cab moved by a hand which holds it (vr). everything is in the frame of the lever at rest: it turns about
// the y axis or slides along the z axis, as its gauge animates it (TGauge::UpdateAnimation())
namespace lever_grip
{

// how far the hand took the lever from where it was taken: turns, or units of its frame. a lever is turned by the way the hand goes
// around its axis, a knob held on the axis itself by the turn of the hand. what's held by a short arm goes with whichever of the two
// turned more: the arm is pushed from the side, or the wrist turned
class drag
{
  public:
	// Hand: the place it's held at, Axes: the axes of the hand as columns; Scale: metres in a unit of the frame
	drag(bool const Turns, glm::vec3 const &Hand, glm::mat3 const &Axes, float const Scale) : turns{Turns}, scale{Scale}, last{Hand}
	{
		// the axis of the hand which shows its turn best: the one most across the axis of the lever
		for (auto i{1}; i < 3; ++i)
		{
			if (across(Axes[i]) > across(Axes[axis]))
			{
				axis = i;
			}
		}
		lastTwist = around(Axes[axis]);
		auto const radius{across(Hand) * Scale};
		orbits = radius > knobRadius;
		twists = radius < leverRadius;
	}

	// the hand went to Hand; returns the travel from the start
	float Move(glm::vec3 const &Hand, glm::mat3 const &Axes)
	{
		if (false == turns)
		{
			way += Hand.z - last.z;
			last = Hand;
			return way;
		}
		// on the axis the way around it says nothing
		if (orbits && (std::min(across(Hand), across(last)) * scale > knobRadius * 0.5f))
		{
			way += shortest(around(Hand) - around(last));
		}
		auto const twist{around(Axes[axis])};
		if (twists)
		{
			turn += shortest(twist - lastTwist);
		}
		last = Hand;
		lastTwist = twist;
		return std::abs(turn) > std::abs(way) ? turn : way;
	}

	// the lever went no farther than its ends, at the travels From and To: the hand moving back takes it along at once
	void Limit(float const From, float const To)
	{
		way = std::clamp(way, std::min(From, To), std::max(From, To));
		turn = std::clamp(turn, std::min(From, To), std::max(From, To));
	}

	// the travel is counted from here on
	void Restart()
	{
		way = 0.f;
		turn = 0.f;
	}

  private:
	static constexpr float knobRadius{0.012f}; // m
	static constexpr float leverRadius{0.05f};

	static float across(glm::vec3 const &Vector)
	{
		return std::hypot(Vector.x, Vector.z);
	}
	// the angle about the y axis, in turns
	static float around(glm::vec3 const &Vector)
	{
		return std::atan2(Vector.x, Vector.z) / (2.f * std::numbers::pi_v<float>);
	}
	static float shortest(float const Turns)
	{
		return Turns - std::round(Turns);
	}

	bool turns;
	float scale;
	bool orbits{false};
	bool twists{false};
	int axis{0};
	glm::vec3 last;
	float lastTwist{0.f};
	float way{0.f};
	float turn{0.f};
};

// the position from Low to High a lever with steps is at when it shows Shown, Scale(position) being what it shows at a position. it
// leaves the Current one only well past the middle of the way to another, so that a hand which trembles doesn't rattle it
template <class Function> int Step(Function const &Scale, int const Current, int const Low, int const High, float const Shown)
{
	auto best{Low};
	for (auto position{Low + 1}; position <= High; ++position)
	{
		if (std::abs(Scale(position) - Shown) < std::abs(Scale(best) - Shown))
		{
			best = position;
		}
	}
	if ((best == Current) || (Current < Low) || (Current > High))
	{
		return best;
	}
	constexpr float hold{0.6f};
	auto const neighbour{Current + (best > Current ? 1 : -1)};
	return std::abs(Shown - Scale(Current)) > hold * std::abs(Scale(neighbour) - Scale(Current)) ? best : Current;
}

// the position a knob, a switch or a blind at Current goes to when it's pulled by Moved: the next one, once it's pulled most of the way
// there, or by Enough (it's the pull which counts, it goes the rest by itself)
template <class Function> int Pulled(Function const &Scale, int const Current, int const Low, int const High, float const Moved, float const Enough)
{
	for (auto const next : {Current + 1, Current - 1})
	{
		auto const way{Scale(next) - Scale(Current)};
		constexpr float most{0.6f};
		if ((next >= Low) && (next <= High) && (way != 0.f) && (Moved * (way > 0.f ? 1.f : -1.f) >= std::min(most * std::abs(way), Enough)))
		{
			return next;
		}
	}
	return Current;
}

// the value from Low to High at which a lever without steps shows Shown; what it shows only grows or only falls between them
template <class Function> float Value(Function const &Scale, float Low, float High, float const Shown)
{
	auto const grows{Scale(High) >= Scale(Low)};
	constexpr int halvings{20};
	for (auto i{0}; i < halvings; ++i)
	{
		auto const middle{std::midpoint(Low, High)};
		if ((Scale(middle) < Shown) == grows)
		{
			Low = middle;
		}
		else
		{
			High = middle;
		}
	}
	return std::midpoint(Low, High);
}

// the point of the triangle A, B, C nearest to Point
inline glm::vec3 Nearest(glm::vec3 const &Point, glm::vec3 const &A, glm::vec3 const &B, glm::vec3 const &C)
{
	auto const onEdge = [&Point](glm::vec3 const &From, glm::vec3 const &To) {
		auto const edge{To - From};
		auto const length{glm::dot(edge, edge)};
		return From + edge * (length > 0.f ? std::clamp(glm::dot(Point - From, edge) / length, 0.f, 1.f) : 0.f);
	};
	if (auto const normal{glm::cross(B - A, C - A)}; glm::dot(normal, normal) > 0.f)
	{
		auto const inside = [&Point, &normal](glm::vec3 const &From, glm::vec3 const &To) { return glm::dot(glm::cross(To - From, Point - From), normal) >= 0.f; };
		if (inside(A, B) && inside(B, C) && inside(C, A))
		{
			return Point - normal * (glm::dot(Point - A, normal) / glm::dot(normal, normal));
		}
	}
	auto nearest{onEdge(A, B)};
	for (auto const &candidate : {onEdge(B, C), onEdge(C, A)})
	{
		if (glm::distance(candidate, Point) < glm::distance(nearest, Point))
		{
			nearest = candidate;
		}
	}
	return nearest;
}

} // namespace lever_grip
