#pragma once

#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

// the distance the training report gives: the counter of the vehicle the player is in [km], 0 without one, which the report leaves
// out. The list of the trains can't tell it: a train the player left leaves an empty place there
inline float training_distance(TTrain const *const Train)
{
	if (Train == nullptr || Train->Dynamic() == nullptr || Train->Dynamic()->physics == nullptr)
	{
		return 0.f;
	}
	return static_cast<float>(Train->Dynamic()->physics->DistCounter());
}
