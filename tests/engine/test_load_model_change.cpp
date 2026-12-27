#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "fake_cab.h"
#include "fake_load.h"
#include "fake_models.h"

#include "utilities/Globals.h"

#include <string>
#include <string_view>
#include <vector>

// the pieces of the load shown by its amount (TDynamicObject::LoadUpdate()): those of a new model start hidden. with the commands Load= and
// UnLoad= of the scenery the model comes with nothing loaded yet and the amount grows later, and nothing showed the pieces

namespace {

constexpr std::string_view wagon{"Param. Category=train M=20000 Vmax=100\n"
                                 "Load: MaxLoad=40 LoadQ=tonns LoadAccepted=coal,sand LoadSpeed=1 UnLoadSpeed=1\n"
                                 "Dimensions: L=14 H=3.2 W=3.0 Cx=0.9\n"
                                 "Wheels: D=0.92 Tw=1.435 Axle=2'2' BearingType=Roll\n"
                                 "Brake: BrakeValve=ESt3 NBpA=2 MaxBP=3.8 BCN=1 BCR=0.2 BCD=0.15 BCM=4 BVV=100\n"
                                 "Cntrl. BrakeSystem=Pneumatic BrakeDelays=GP\n"};

} // namespace

TEST_CASE("load: the pieces of a load follow its amount, also in a new model")
{
	std::vector<std::string> const parts{"load_section"};
	test::Model const body{"body", parts};
	test::Model const coal{"coal", parts};
	test::Model const sand{"sand", parts};
	test::loadPieces() = 8;
	auto const texturepath{Global.asCurrentTexturePath};

	test::Cab made{std::string{wagon}};
	auto &vehicle{made.vehicle()};
	REQUIRE(made.physics().MaxLoad() == 40.f);
	vehicle.Sections.emplace_back().compartment = body.part("load_section"); // with no load yet

	// three quarters of the load, six of the eight pieces
	REQUIRE(made.physics().AssignLoad("coal", 30.f));
	vehicle.LoadUpdate();
	REQUIRE(vehicle.SectionLoadOrder.size() == 8);
	CHECK(vehicle.Sections.front().load_chunks_visible == 6);

	// another load, of a model of four pieces, half full
	REQUIRE(made.physics().AssignLoad("", 0.f));
	REQUIRE(made.physics().AssignLoad("sand", 20.f));
	test::loadPieces() = 4;
	vehicle.LoadUpdate();
	CHECK(vehicle.Sections.front().load == sand.part("load_section"));
	CHECK(vehicle.Sections.front().load_chunks_visible == 2);

	// more of it, with no change of the model
	made.physics().SetLoadAmount(30.f);
	vehicle.LoadUpdate();
	CHECK(vehicle.Sections.front().load_chunks_visible == 3);

	// and none
	REQUIRE(made.physics().AssignLoad("", 0.f));
	vehicle.LoadUpdate();
	CHECK(vehicle.SectionLoadOrder.empty());
	CHECK(vehicle.Sections.front().load_chunks_visible == 0);

	test::loadPieces() = 0;
	Global.asCurrentTexturePath = texturepath;
	test::takeJournal();
}
