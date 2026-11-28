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
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

// the animation clips of an EU07M model (ACLP, ATRK and their keys), as the game samples them: each track sets the translation, the
// rotation or the scale of a node at a time of the clip, and the parts of a node without a track keep its own TRS
namespace animation
{

enum class part : std::uint8_t
{
	translation,
	rotation,
	scale
};

enum class curve : std::uint8_t
{
	step,
	linear, // lerp of vectors, slerp of rotations
	cubic // the Hermite spline of glTF: in-tangent, value and out-tangent for each key, vectors only
};

struct track
{
	part target{part::translation};
	curve interpolation{curve::linear};
	std::vector<float> times; // seconds, not decreasing
	std::vector<glm::vec3> vectors; // translation, scale; three for each key with cubic
	std::vector<glm::quat> rotations;
};

// the tracks of one node and the TRS the node has of its own
struct node_tracks
{
	int node{-1};
	int translation{-1}; // into the tracks of the clip, -1 without one
	int rotation{-1};
	int scale{-1};
	glm::vec3 rest_translation{0.f};
	glm::quat rest_rotation{1.f, 0.f, 0.f, 0.f};
	glm::vec3 rest_scale{1.f};
};

struct clip
{
	std::string name;
	float duration{0.f};
	bool loop{false};
	bool autoplay{false};
	std::vector<track> tracks;
	std::vector<node_tracks> nodes; // the nodes the clip moves, each once
};

// the time of the clip after Elapsed seconds of playing: around the duration for a looped clip, else held at its end
float clip_time(clip const &Clip, double Elapsed);

// the value of the track at Time, held at the first and the last key outside of them
glm::vec3 sample_vector(track const &Track, float Time);
glm::quat sample_rotation(track const &Track, float Time);

// the transform of the node within its parent at Time: T * R * S, each part from its track or the rest of the node
glm::mat4 local_transform(clip const &Clip, node_tracks const &Node, float Time);

} // namespace animation
