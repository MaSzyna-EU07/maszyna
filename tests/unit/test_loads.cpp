#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "utilities/Globals.h"

// characterisation of the loads of vehicles besides the loading by commands (test_commands.cpp): the load
// assigned to a vehicle (AssignLoad), with the pantographs of an electric vehicle set up by the "pantstate"
// load of a scenario, and the steps of loading and unloading (LoadingDone)

using test::definition;
using test::vehicle;

TEST_CASE("loads: the pantographs of an electric vehicle set up by the amount of its pantstate load") {
	// bit 0 raises the front pantograph, bit 1 the rear one, bit 2 turns the vehicle round in the train first
	// (DoubleTr), so the bits name the pantographs the other way round
	struct setup {
		int amount;
		bool frontraised;
		bool rearraised;
	};
	for (auto const &[amount, frontraised, rearraised] : {setup{0, false, false}, setup{1, true, false}, setup{2, false, true}, setup{3, true, true}, setup{5, false, true},
	                                          setup{6, true, false}}) {
		CAPTURE(amount);
		vehicle et42{definition::fiz("et42_v2/112e-a")};
		CHECK(et42->AssignLoad("pantstate", static_cast<float>(amount)));
		CHECK(et42->DoubleTr == ((amount & 4) != 0 ? -1 : 1));
		CHECK(et42->pantographs[VehicleEnd::front].valve.is_enabled == frontraised);
		CHECK(et42->pantographs[VehicleEnd::rear].valve.is_enabled == rearraised);
		// the load itself stays as it was
		CHECK(et42->LoadAmount() == doctest::Approx(0.0));
	}
	// a vehicle without a current collector takes no such load
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	CHECK_FALSE(wagon->AssignLoad("pantstate", 3.f));
}

TEST_CASE("loads: a load assigned, of one kind at a time, up to the vehicle's capacity, and emptied") {
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	auto const empty{wagon->TotalMass()};
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	CHECK(wagon->LoadTypeChange());
	CHECK(wagon->LoadType.name == "coal");
	CHECK(wagon->TotalMass() > empty);
	// more of the same: the amount set, not added, and no more than the vehicle takes
	wagon->TakeLoadTypeChange();
	REQUIRE(wagon->AssignLoad("coal", 1000.f));
	CHECK_FALSE(wagon->LoadTypeChange());
	CHECK(wagon->LoadAmount() == doctest::Approx(wagon->MaxLoad()));
	// another kind can't be added to a load, nor can an unknown one be loaded
	CHECK_FALSE(wagon->AssignLoad("ruda", 5.f));
	CHECK(wagon->LoadType.name == "coal");
	// emptied, with no name
	REQUIRE(wagon->AssignLoad(""));
	CHECK(wagon->LoadTypeChange());
	CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
	CHECK(wagon->LoadType.name.empty());
	CHECK_FALSE(wagon->AssignLoad("unknown", 5.f));
	CHECK(wagon->AssignLoad("ruda", 5.f));
}

TEST_CASE("loads: the steps of loading and unloading") {
	// most of the game's wagons may be overloaded (OverLoadFactor), the 3WL not
	vehicle wagon{definition::fiz("3wl_v2/3wl").set("Load", "OverLoadFactor", 1.5)};
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	auto const capacity{wagon->MaxLoad() * (1.0 + wagon->OverLoadFactor)};

	SUBCASE("no speed of the change: done at once") {
		CHECK(wagon->LoadingDone(0.0, "coal"));
		CHECK(wagon->LoadStatus() == 4);
	}
	SUBCASE("no load, or another one, named: done when it was") {
		wagon->SetLoadStatusForTest(1);
		CHECK_FALSE(wagon->LoadingDone(1.0, ""));
		CHECK_FALSE(wagon->LoadingDone(1.0, "ruda"));
		wagon->SetLoadStatusForTest(4);
		CHECK(wagon->LoadingDone(1.0, ""));
	}
	SUBCASE("unloading, step by step, what was asked or all of it, the name going with the last of it") {
		wagon->CommandIn.Value1 = 4.0; // asked to unload
		wagon->LastLoadChangeTime = 2.0; // at 1 a second
		CHECK_FALSE(wagon->LoadingDone(-1.0, "coal"));
		// as at a platform (UnloadStep()), which the sounds go by
		CHECK(wagon->LoadStatus() == 1);
		CHECK(wagon->LoadAmount() == doctest::Approx(8.0));
		CHECK(wagon->LastLoadChangeTime == doctest::Approx(0.0));
		// nothing done since the last step
		CHECK_FALSE(wagon->LoadingDone(-1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(8.0));
		wagon->LastLoadChangeTime = 2.0;
		CHECK(wagon->LoadingDone(-1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(6.0));
		wagon->CommandIn.Value1 = 100.0;
		wagon->LastLoadChangeTime = 10.0;
		CHECK(wagon->LoadingDone(-1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
		CHECK(wagon->LoadType.name.empty());
	}
	SUBCASE("loading, step by step, up to what was asked or what the vehicle takes, slower when overloaded") {
		wagon->CommandIn.Value1 = 5.0;
		wagon->LastLoadChangeTime = 2.0;
		CHECK_FALSE(wagon->LoadingDone(1.0, "coal"));
		// as at a platform (LoadStep()), which the sounds go by
		CHECK(wagon->LoadStatus() == 2);
		CHECK(wagon->LoadAmount() == doctest::Approx(12.0));
		wagon->LastLoadChangeTime = 3.0;
		CHECK(wagon->LoadingDone(1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(15.0));
		wagon->CommandIn.Value1 = 1000.0;
		wagon->LastLoadChangeTime = 1000.0;
		CHECK(wagon->LoadingDone(1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(capacity));
		CHECK(capacity == doctest::Approx(2.5 * wagon->MaxLoad()));
		// over the vehicle's own capacity, the change goes at half the speed
		wagon->CommandIn.Value1 = 1000.0;
		wagon->LastLoadChangeTime = 4.0;
		CHECK_FALSE(wagon->LoadingDone(-1.0, "coal"));
		CHECK(wagon->LoadAmount() == doctest::Approx(capacity - 2.0));
	}
}

TEST_CASE("loads: a vehicle which leaves before the end of the loading by a command is no longer loading") {
	// the sound of the loading and the doors which close after a while (doors.cpp) go by the state of the load
	for (auto const *command : {"Load=coal", "UnLoad=coal"}) {
		CAPTURE(command);
		vehicle wagon{definition::fiz("3wl_v2/3wl")};
		REQUIRE(wagon->AssignLoad("coal", 10.f));
		wagon->PutCommand(command, 1000.0, 0, wagon->Loc());
		wagon.run(1.0);
		REQUIRE((wagon->LoadStatus() & (1 | 2)) != 0);
		wagon->SetSpeedForTest(20.0);
		wagon.run(0.1);
		REQUIRE(wagon->Vel > 0.1);
		CHECK(wagon->LoadStatus() == 0);
	}
}

TEST_CASE("loads: a command waiting for its place leaves the exchange of the passengers alone") {
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	wagon->PutCommand("Load=coal", 5.0, 5.0, TLocation{100.0, 0.0, 0.0});
	wagon->UnloadStep(1.f);
	auto const status{wagon->LoadStatus()};
	REQUIRE(status != 0);
	wagon.run(0.1);
	CHECK(wagon->LoadStatus() == status);
}

TEST_CASE("loads: an exchange which ends on the move is told to the vehicle also with a command waiting") {
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	wagon->PutCommand("Load=coal", 5.0, 5.0, TLocation{100.0, 0.0, 0.0});
	wagon->SetSpeedForTest(1.0);
	wagon->FinishLoadExchange();
	auto const status{wagon->LoadStatus()};
	wagon.run(0.1);
	REQUIRE(wagon->Vel > 0.1);
	CHECK(wagon->LoadStatus() == status);
}

TEST_CASE("loads: another command taking the place of the loading ends it") {
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	wagon->PutCommand("Load=coal", 1000.0, 0, wagon->Loc());
	wagon.run(1.0);
	REQUIRE((wagon->LoadStatus() & (1 | 2)) != 0);

	SUBCASE("a command of the scenery") {
		wagon->PutCommand("SpringBrakeActivate", 0.0, 0.0, wagon->Loc());
		CHECK(wagon->LoadStatus() == 0);
	}
	SUBCASE("a command sent along the train") {
		wagon->SetInternalCommand(VehicleCommand::direction, 1.0, 0.0);
		CHECK(wagon->LoadStatus() == 0);
	}
	SUBCASE("the loading ordered again goes on") {
		wagon->PutCommand("Load=coal", 1000.0, 0, wagon->Loc());
		CHECK((wagon->LoadStatus() & (1 | 2)) != 0);
	}
	SUBCASE("one which has just ended is still told to the vehicle") {
		wagon->FinishLoadExchange();
		wagon->PutCommand("SpringBrakeActivate", 0.0, 0.0, wagon->Loc());
		CHECK(wagon->LoadStatus() == 4);
	}
}

TEST_CASE("loads: a command wakes a wagon whose physics sleeps, for as long as the command takes") {
	// Global.physics_sleepheld: a wagon held by its brakes lets its physics sleep, and the game doesn't move it then, which is
	// what runs the commands. here the vehicle is moved asleep too, so the test goes by the physics being on
	struct sleepheld_on {
		bool const was{Global.physics_sleepheld};
		sleepheld_on() { Global.physics_sleepheld = true; }
		~sleepheld_on() { Global.physics_sleepheld = was; }
		sleepheld_on(sleepheld_on const &) = delete;
		sleepheld_on &operator=(sleepheld_on const &) = delete;
	};
	sleepheld_on const sleepheld;
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	wagon.hold_brake_pipe(3.5);
	wagon.run(60.0);
	REQUIRE_FALSE(wagon->PhysicActivation());

	SUBCASE("the loading keeps it awake to its end, longer than any other command does, and it sleeps again") {
		wagon->PutCommand("Load=coal", 20.0 * wagon->LoadSpeed, 0, wagon->Loc());
		CHECK(wagon->PhysicActivation());
		wagon.run(15.0);
		CHECK(wagon->PhysicActivation());
		CHECK(wagon->LoadStatus() == 2);
		wagon.run(60.0);
		CHECK(wagon->LoadAmount() == doctest::Approx(20.0 * wagon->LoadSpeed).epsilon(0.01));
		CHECK_FALSE(wagon->PhysicActivation());

		// done, so the same command again is another one
		wagon->PutCommand("Load=coal", 1.0, 0, wagon->Loc());
		CHECK(wagon->PhysicActivation());
	}
	SUBCASE("a loading which can't begin, away from its place, doesn't keep it awake") {
		wagon->PutCommand("Load=coal", 20.0, 5.0, TLocation{100.0, 0.0, 0.0});
		CHECK(wagon->PhysicActivation());
		wagon.run(60.0);
		CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
		CHECK_FALSE(wagon->PhysicActivation());

		// sent again, it's the one which waits already
		wagon->PutCommand("Load=coal", 20.0, 5.0, TLocation{100.0, 0.0, 0.0});
		CHECK_FALSE(wagon->PhysicActivation());
		// for another place it's a new one
		wagon->PutCommand("Load=coal", 20.0, 5.0, wagon->Loc());
		CHECK(wagon->PhysicActivation());
	}
	SUBCASE("a text which is no command of a vehicle leaves it asleep") {
		wagon->PutCommand("Nothing_known", 1.0, 0, wagon->Loc());
		CHECK_FALSE(wagon->PhysicActivation());
	}
}

TEST_CASE("loads: the driver of a vehicle doesn't take a command of the load away before its end") {
	// TController::UpdateCommand(), a few times a second: a command the vehicle can't do is read by the driver and cleared
	vehicle wagon{definition::fiz("3wl_v2/3wl")};
	auto const amount{20.0 * wagon->LoadSpeed};
	auto taken{0};
	auto const run_with_driver = [&wagon, &taken](double const Seconds) {
		for (auto step{0}; step < static_cast<int>(Seconds * 2.0); ++step) {
			wagon.run(0.5);
			if (wagon->command_left_for_driver()) {
				++taken;
				wagon->CommandIn.Command = VehicleCommand::none;
			}
		}
	};

	SUBCASE("loaded and unloaded by one command each") {
		wagon->PutCommand("Load=coal", amount, 0, wagon->Loc());
		run_with_driver(10.0);
		CHECK(wagon->LoadStatus() == 2);
		run_with_driver(50.0);
		CHECK(wagon->LoadAmount() == doctest::Approx(amount).epsilon(0.05));
		CHECK(wagon->CommandIn.Command == VehicleCommand::none);

		wagon->PutCommand("UnLoad=coal", 2.0 * amount, 0, wagon->Loc());
		run_with_driver(60.0);
		CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
		CHECK(taken == 0);
	}
	SUBCASE("a load the vehicle doesn't take is read by the driver, as before") {
		wagon->PutCommand("Load=passengers", amount, 0, wagon->Loc());
		run_with_driver(1.0);
		CHECK(taken == 1);
		CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
	}
	SUBCASE("so is one for another place") {
		wagon->PutCommand("Load=coal", amount, 5.0, TLocation{100.0, 0.0, 0.0});
		run_with_driver(1.0);
		CHECK(taken == 1);
	}
	SUBCASE("a vehicle which leaves before the end keeps what it got, and the command is gone") {
		wagon->PutCommand("Load=coal", amount, 0, wagon->Loc());
		run_with_driver(5.0);
		auto const loaded{wagon->LoadAmount()};
		REQUIRE(loaded > 0.f);
		wagon->SetSpeedForTest(5.0);
		run_with_driver(2.0);
		CHECK(taken == 1);
		CHECK((wagon->LoadStatus() & (1 | 2)) == 0);
		CHECK(wagon->LoadAmount() == doctest::Approx(loaded).epsilon(0.1));
	}
}
