/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/partposes.h"

#include "model/Model3d.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/geometric.hpp>

#include <algorithm>

void part_poses::Set(TSubModel &Part, glm::mat4 const &Pose)
{
	std::scoped_lock const held{lock};
	if (auto const found{std::ranges::find(entries, &Part, &entry::part)}; found != entries.end())
	{
		found->pose = Pose;
	}
	else
	{
		entries.emplace_back(&Part, Pose);
	}
	any.store(true, std::memory_order_relaxed);
}

void part_poses::Rest()
{
	std::scoped_lock const held{lock};
	for (auto &posed : entries)
	{
		posed.pose = glm::mat4{1.f};
	}
}

void part_poses::Apply()
{
	if (Empty())
	{
		return;
	}
	std::scoped_lock const held{lock};
	for (auto const &posed : entries)
	{
		auto const *matrix{posed.part->GetMatrix()};
		glm::mat4 const own{matrix != nullptr ? glm::make_mat4(matrix->readArray()) : glm::mat4{1.f}};
		posed.part->SetClipTransform(own * posed.pose);
	}
	// a part at rest stays there, with nothing more set on it, till its own animation sets it again
	std::erase_if(entries, [](entry const &Posed) { return Posed.pose == glm::mat4{1.f}; });
	any.store(false == entries.empty(), std::memory_order_relaxed);
}

glm::mat4 PartPose(bool const Slide, glm::vec3 const &Axis, float const Value)
{
	auto const length{glm::length(Axis)};
	if ((length <= 1e-6f) || (Value == 0.f))
	{
		return glm::mat4{1.f};
	}
	auto const direction{Axis / length};
	if (Slide)
	{
		return glm::translate(glm::mat4{1.f}, direction * Value);
	}
	return glm::rotate(glm::mat4{1.f}, glm::radians(Value), direction);
}
