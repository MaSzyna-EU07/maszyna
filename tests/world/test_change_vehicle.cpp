// the driver going over to another vehicle of the train (TController::MoveTo(), vehicle/ai/changevehicle.cpp), as the player does by
// walking from cab to cab. the vehicles and the drivers are the stand-ins of vehicles.cpp

#include "stdafx.h"
#include "doctest.h"
#include "scenery.h"

#include "simulation/simulation.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"

#include <memory>
#include <string>

// of the consist, which isn't linked here
void TController::ControllingSet() {
	mvControlling = pVehicle->physics;
	occupied = mvControlling;
}
// of the driver, which isn't linked here either
void TController::TakeControl(bool const Aidriver, bool const) { aiControlled = Aidriver; }

namespace {

// a multiple unit of three vehicles, with the player in the rear one, and a coach of another train
struct Trains
{
	Trains()
	{
		player = std::make_unique<TController>(false, rear, false, false);
		rear->Mechanik = player.get();
		other = std::make_unique<TController>(true, coach, false, true);
		coach->Mechanik = other.get();
		coach->ctOwner = other.get();
	}

	// a vehicle of the simulation with nobody in it
	TDynamicObject *vehicle(std::string const &Name, double const At) const
	{
		auto *made{std::make_unique<TDynamicObject>().release()}; // the table owns it
		made->Init(Name, "", "", "driverless", &track, At, "", 0.0, "", 0.f, "", false, "");
		simulation::Vehicles.insert(made);
		return made;
	}

	// an AI driver in the front vehicle, in charge of the whole unit. returns: the driver, for the caller to delete unless MoveTo() did
	TController *lead() const
	{
		auto *leader{std::make_unique<TController>(true, front, false, true).release()};
		front->Mechanik = leader;
		for (auto *item : {front, middle, rear})
		{
			item->ctOwner = leader;
		}
		return leader;
	}

	// the track of a scenery emptied before anything is made
	static TTrack &lay_track()
	{
		test::reset_scenery();
		return test::lay_path("line", test::straight_path({0.0, 0.0, 0.0}, {0.0, 0.0, 200.0}), 1);
	}

	TTrack &track{lay_track()};
	TDynamicObject *front{vehicle("front", 60.0)};
	TDynamicObject *middle{vehicle("middle", 40.0)};
	TDynamicObject *rear{vehicle("rear", 20.0)};
	TDynamicObject *coach{vehicle("coach", 120.0)};
	std::unique_ptr<TController> player;
	std::unique_ptr<TController> other;
};

} // namespace

TEST_CASE("change of the vehicle: the player who comes to the AI driver of the train goes on with that driver, its timetable and orders")
{
	Trains trains;
	std::unique_ptr<TController const> const leader{trains.lead()};
	// a vehicle left behind in the charge of the player's own driver, which is deleted
	trains.middle->ctOwner = trains.player.get();

	trains.player.release()->MoveTo(trains.front); // deletes the driver of the player

	CHECK(trains.front->Mechanik == leader.get());
	CHECK_FALSE(leader->AIControllFlag()); // the player drives
	CHECK(leader->primary());
	CHECK(leader->Vehicle() == trains.front);
	CHECK(trains.rear->Mechanik == nullptr);
	for (auto const *vehicle : {trains.front, trains.middle, trains.rear})
	{
		CAPTURE(vehicle->name());
		CHECK(vehicle->ctOwner == leader.get());
	}
	CHECK(trains.coach->ctOwner == trains.other.get());
}

TEST_CASE("change of the vehicle: the player in charge of a train of their own keeps their driver, and gets the other train too")
{
	Trains const trains;
	trains.player->primary(true);
	trains.lead();

	trains.player->MoveTo(trains.front);

	CHECK(trains.front->Mechanik == trains.player.get());
	CHECK(trains.rear->Mechanik == nullptr);
	CHECK(trains.player->Vehicle() == trains.front);
	CHECK(trains.player->primary());
	// none is left with the driver deleted
	for (auto const *vehicle : {trains.front, trains.middle, trains.rear})
	{
		CAPTURE(vehicle->name());
		CHECK(vehicle->ctOwner == trains.player.get());
	}
	CHECK(trains.coach->ctOwner == trains.other.get());
}

TEST_CASE("change of the vehicle: an empty cab taken leaves the train to its driver")
{
	Trains const trains;
	std::unique_ptr<TController const> const leader{trains.lead()};

	trains.player->MoveTo(trains.middle);

	CHECK(trains.middle->Mechanik == trains.player.get());
	CHECK(trains.front->Mechanik == leader.get());
	CHECK_FALSE(trains.player->primary());
	for (auto const *vehicle : {trains.front, trains.middle, trains.rear})
	{
		CAPTURE(vehicle->name());
		CHECK(vehicle->ctOwner == leader.get());
	}
}

TEST_CASE("change of the vehicle: the driver put in the other vehicle by the one who takes theirs works that vehicle")
{
	Trains const trains;
	std::unique_ptr<TController> const leader{trains.lead()};

	// as TController::Activation() has them change places
	trains.front->Mechanik = trains.player.get();
	trains.rear->Mechanik = leader.get();
	leader->settle_in(trains.rear);
	trains.player->settle_in(trains.front);

	CHECK(leader->Vehicle() == trains.rear);
	CHECK(leader->Occupied() == trains.rear->physics);
	CHECK(leader->Controlling() == trains.rear->physics);
	CHECK(trains.player->Vehicle() == trains.front);
	CHECK(trains.player->Occupied() == trains.front->physics);
	CHECK(leader->primary()); // who is in charge of the train is another matter
	CHECK_FALSE(trains.player->primary());
}
