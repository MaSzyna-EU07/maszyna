#include "stdafx.h"
#include "doctest.h"

#include "vehicle/vehicleowner.h"

// the commands of the brake given beside the train, in the free camera mode, went to the first vehicle found within 10 m along
// the track, also to one of a train standing next to ours (GE#585)
TEST_CASE("vehicle owner: the brakes of another train are out of reach, those of a vehicle nobody drives aren't") {
	struct driver {};
	std::array<driver, 2> const drivers{};
	auto const *ours{&drivers[0]};
	auto const *theirs{&drivers[1]};
	driver const *nobody{nullptr};
	CHECK_FALSE(vehicle_owner::IsOtherTrain(ours, ours));
	CHECK(vehicle_owner::IsOtherTrain(theirs, ours));
	// a wagon uncoupled from its train
	CHECK_FALSE(vehicle_owner::IsOtherTrain(nobody, ours));
	// our own vehicle without a driver
	CHECK_FALSE(vehicle_owner::IsOtherTrain(nobody, nobody));
	CHECK(vehicle_owner::IsOtherTrain(theirs, nobody));
}
