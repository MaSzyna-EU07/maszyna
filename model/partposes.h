/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include <atomic>
#include <mutex>
#include <vector>

class TSubModel;

// how the editor shows a part of a model moving (the field of work of the models): parts of the model of one instance (a scenery
// model, a vehicle) turned or moved in their own space, on top of their transform and in place of what animates them. the instance
// applies the poses each time it's drawn, after its own animations. nothing of it is saved: the file and the animations of the
// instance stay as they were, and a part taken back to rest is the instance's own again
class part_poses
{
  public:
	// Part posed by Pose, in its space after its transform; the identity takes it back to rest, and it's let go of once it's there
	void Set(TSubModel &Part, glm::mat4 const &Pose);
	// every part posed taken back to rest
	void Rest();
	// no part is posed, or on its way back to rest
	bool Empty() const { return false == any.load(std::memory_order_relaxed); }
	// the poses set on their submodels for the instance drawn (TSubModel::iInstance); the parts back at rest are let go of after it
	void Apply();

  private:
	struct entry
	{
		TSubModel *part;
		glm::mat4 pose;
	};
	std::mutex lock; // the walks of the vulkan renderer draw on threads of their own, the editor sets the poses on the main one
	std::vector<entry> entries;
	std::atomic<bool> any{false};
};

// the pose of a part turned by Value degrees about Axis, or moved by Value metres along it (Slide); Axis needn't be of unit length
glm::mat4 PartPose(bool Slide, glm::vec3 const &Axis, float Value);
