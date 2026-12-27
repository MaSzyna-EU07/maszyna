#include "stdafx.h"
#include "doctest.h"

#include "vehicle/cellcommand.h"

// whose the command of a memory cell by the track is (TController::tableUpdateCellCommand)

namespace {

constexpr bool pushing { true };
constexpr bool with_driver { true };

} // namespace

TEST_CASE("cell command: with the way to the cell clear it is for the driver") {
	cell_command::obstacle const none;
	CHECK(cell_command::is_for_driver(20.0, none, false == pushing));
	CHECK(cell_command::is_for_driver(20.0, none, pushing));
	// a vehicle past the cell changes nothing
	cell_command::obstacle const past{35.0, with_driver};
	CHECK(cell_command::is_for_driver(20.0, past, false == pushing));
	CHECK(cell_command::is_for_driver(20.0, past, pushing));
}

TEST_CASE("cell command: wagons without a driver, pushed uncoupled, don't keep the command from the engine") {
	// the wagons touch the buffers of the engine, the cell is by one of them
	cell_command::obstacle const pushed{0.1, false == with_driver};
	CHECK(cell_command::is_for_driver(20.0, pushed, pushing));
	// buffers pressed together
	CHECK(cell_command::is_for_driver(20.0, {-0.05, false == with_driver}, pushing));
}

TEST_CASE("cell command: a train of another driver nearer to the cell has it for itself") {
	// a bank engine not coupled to the train it helps to push
	cell_command::obstacle const train{0.1, with_driver};
	CHECK_FALSE(cell_command::is_for_driver(20.0, train, pushing));
	CHECK_FALSE(cell_command::is_for_driver(20.0, train, false == pushing));
}

TEST_CASE("cell command: a driver who doesn't push leaves the command past any vehicle, as before") {
	// Shunt and Obey_train: wagons standing between the engine and the cell
	CHECK_FALSE(cell_command::is_for_driver(20.0, {12.0, false == with_driver}, false == pushing));
	// as far as the cell counts as nearer
	CHECK_FALSE(cell_command::is_for_driver(20.0, {20.0, false == with_driver}, false == pushing));
}
