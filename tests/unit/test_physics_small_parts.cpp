#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "physics/components/inductionmotor.h"
#include "physics/etcs/etcstypes.h"

#include <array>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// small functions of the physics the game calls and no test reached: the steps of the exchange of a load, the emergency
// excitation, the lists of the debug panel, the names of the ETCS, the sources of power read from a definition

using test::definition;
using test::vehicle;

TEST_CASE("load: a step of the exchange takes the mass with it") {
	vehicle wagon{definition::load("wagon").set("Load", "MaxLoad", 30).set("Load", "LoadQ", "tonns").set("Load", "LoadAccepted", "coal")};
	REQUIRE(wagon->MaxLoad() == doctest::Approx(30.0));
	REQUIRE(wagon->AssignLoad("coal", 10.f));
	auto const mass{wagon->TotalMass()};

	wagon->LoadStep(5.f);
	CHECK(wagon->LoadAmount() == doctest::Approx(15.0));
	CHECK(wagon->LoadStatus() == 2);
	CHECK(wagon->TotalMass() == doctest::Approx(mass + 5000.0));
	wagon->LoadStep(100.f); // up to the capacity
	CHECK(wagon->LoadAmount() == doctest::Approx(30.0));
	CHECK(wagon->TotalMass() == doctest::Approx(mass + 20000.0));

	wagon->UnloadStep(12.f);
	CHECK(wagon->LoadAmount() == doctest::Approx(18.0));
	CHECK(wagon->LoadStatus() == 1);
	CHECK(wagon->TotalMass() == doctest::Approx(mass + 8000.0));
	wagon->UnloadStep(100.f); // down to none
	CHECK(wagon->LoadAmount() == doctest::Approx(0.0));
	CHECK(wagon->TotalMass() == doctest::Approx(mass - 10000.0));
}

TEST_CASE("emergency excitation: the switch, where the main circuit has one") {
	vehicle without{definition::load("diesel_electric")};
	REQUIRE_FALSE(without->HasEmergencyExcitation());
	CHECK_FALSE(without->EmergencyExcitationSwitch(true));
	CHECK_FALSE(without->EmergencyExcitation());

	vehicle st44{definition::source("docs/st44_v2/st44.fiz.inc"), 0.0, "st44"};
	REQUIRE(st44->HasEmergencyExcitation());
	CHECK_FALSE(st44->EmergencyExcitationSwitch(false)); // off already
	CHECK(st44->EmergencyExcitationSwitch(true));
	CHECK(st44->EmergencyExcitation());
	CHECK_FALSE(st44->EmergencyExcitationSwitch(true));
	CHECK(st44->EmergencyExcitationSwitch(false));
	CHECK_FALSE(st44->EmergencyExcitation());
}

TEST_CASE("induction motor: the lists of the debug panel give each figure under its own label") {
	InductionMotor drive;
	drive.motor = {.currentPerSlip = 1, .maxSlipFrequency = 2, .polePairs = 3, .voltsPerHertz = 4, .torquePerCurrent = 5, .fieldCurrentRatio = 6};
	drive.converter = {.maxLinkVoltage = 7, .brakingLinkVoltage = 8, .voltageDrop = 9, .noLoadCurrent = 10, .voltsPerHertz = 11, .brakingVoltsPerHertz = 99};
	drive.traction = {.startingForce = 12, .forceDropPerSpeed = 13, .maxPower = 14, .maxCurrent = 19};
	drive.braking = {.maxForce = 15, .maxPower = 16, .offSpeed = 17, .fullSpeed = 18, .cylinderPressureGain = 20, .maxEpDeceleration = 21};
	constexpr std::array<std::string_view, 21> config{"dfic: ", "dfmax:", "p:    ", "scfu: ", "cim:  ", "icif: ", "Uzmax:", "Uzh:  ", "DU:   ", "I0:   ", "fcfu: ",
	                                                  "F0:   ", "a1:   ", "Pmax: ", "Fh:   ", "Ph:   ", "Vh0:  ", "Vh1:  ", "Imax: ", "abed: ", "eped: "};
	auto const definitionlist{drive.ConfigListing()};
	REQUIRE(definitionlist.size() == config.size());
	for (std::size_t i = 0; i < config.size(); ++i) {
		CAPTURE(i);
		CHECK(definitionlist[i].first == config[i]);
		CHECK(definitionlist[i].second == static_cast<double>(i + 1));
	}

	auto &state{drive.state};
	state.absoluteMaxForce = 1;
	state.maxForce = 2;
	state.slipShare = 3;
	state.slipFrequency = 4;
	state.supplyFrequency = 5;
	state.voltage = 6;
	state.flux = 7;
	state.torqueCurrent = 8;
	state.fieldCurrent = 9;
	state.torque = 10;
	state.force = 11;
	state.lineCurrent = 12;
	state.mechanicalPower = 13;
	state.electricalPower = 14;
	state.efficiency = 15;
	state.criticalFrequency = 16;
	state.linkVoltage = 17;
	state.powerLimit = 18;
	state.forceDemand = 19;
	state.currentLimit = 20;
	state.fullForce = 21;
	constexpr std::array<std::string_view, 21> now{"Fkrt:", "Fmax:", "ks:  ", "df:  ", "fp:  ", "Us:  ", "pole:", "Ic:  ", "If:  ", "M:   ", "Fr:  ",
	                                               "Ipoj:", "Pm:  ", "Pe:  ", "eta: ", "fkr: ", "Uzsm:", "Pmax:", "Fzad:", "Imax:", "Fful:"};
	auto const statelist{drive.StateListing()};
	REQUIRE(statelist.size() == now.size());
	for (std::size_t i = 0; i < now.size(); ++i) {
		CAPTURE(i);
		CHECK(statelist[i].first == now[i]);
		CHECK(statelist[i].second == static_cast<double>(i + 1));
	}
}

TEST_CASE("etcs: the names of the levels, the modes and the train categories") {
	using enum physics::EtcsMode;
	using physics::EtcsLevel;
	using physics::EtcsTrainCategory;

	for (auto const &[level, name] : {std::pair{EtcsLevel::level0, "0"}, std::pair{EtcsLevel::ntc, "ntc"}, std::pair{EtcsLevel::level1, "1"}, std::pair{EtcsLevel::level2, "2"}}) {
		CAPTURE(name);
		CHECK(physics::EtcsLevelName(level) == name);
		REQUIRE(physics::EtcsLevelNamed(name).has_value());
		CHECK(physics::EtcsLevelNamed(name).value() == level);
	}
	CHECK(physics::EtcsLevelNamed("NTC") == EtcsLevel::ntc); // in capitals too
	CHECK_FALSE(physics::EtcsLevelNamed("3").has_value());
	CHECK_FALSE(physics::EtcsLevelNamed("").has_value());
	CHECK_FALSE(physics::EtcsLevelNamed("level1").has_value());
	CHECK(physics::EtcsLevelName(EtcsLevel::unknown) == "?");

	for (auto const &[mode, name] : {std::pair{noPower, "NP"}, std::pair{standBy, "SB"}, std::pair{staffResponsible, "SR"}, std::pair{fullSupervision, "FS"}, std::pair{onSight, "OS"},
	                                 std::pair{shunting, "SH"}, std::pair{trip, "TR"}, std::pair{postTrip, "PT"}, std::pair{nationalSystem, "SN"}, std::pair{unfitted, "UN"},
	                                 std::pair{isolation, "IS"}, std::pair{systemFailure, "SF"}, std::pair{nonLeading, "NL"}, std::pair{limitedSupervision, "LS"}}) {
		CHECK(physics::EtcsModeName(mode) == name);
	}
	CHECK(physics::EtcsModeName(static_cast<physics::EtcsMode>(99)) == "?");

	for (auto const &[category, name] : {std::pair{EtcsTrainCategory::passenger1, "PASS1"}, std::pair{EtcsTrainCategory::passenger2, "PASS2"}, std::pair{EtcsTrainCategory::passenger3, "PASS3"},
	                                     std::pair{EtcsTrainCategory::freightP, "FP"}, std::pair{EtcsTrainCategory::freightG, "FG"}}) {
		CHECK(physics::EtcsTrainCategoryName(category) == name);
	}
	CHECK(physics::EtcsTrainCategoryName(static_cast<EtcsTrainCategory>(99)) == "?");
}

TEST_CASE("fiz: the source of the heating with its figures") {
	auto const heating = [](std::vector<std::pair<std::string, nlohmann::ordered_json>> const &Keys) {
		auto given{definition::load("wagon")};
		for (auto const &[key, value] : Keys) {
			given.set("Clima", key, value);
		}
		return vehicle{given};
	};

	auto transducer{heating({{"Heating", "Transducer"}, {"HTransducerInputV", 750}})};
	CHECK(transducer->HeatingPowerSource.SourceType == TPowerSource::Transducer);
	CHECK(transducer->HeatingPowerSource.Transducer.InputVoltage == doctest::Approx(750.0));

	auto battery{heating({{"Heating", "Accumulator"}, {"HCap", 250}, {"HRS", "Transducer"}})};
	CHECK(battery->HeatingPowerSource.SourceType == TPowerSource::Accumulator);
	CHECK(battery->HeatingPowerSource.RAccumulator.MaxCapacity == doctest::Approx(250.0));
	CHECK(battery->HeatingPowerSource.RAccumulator.RechargeSource == TPowerSource::Transducer);

	auto steam{heating({{"Heating", "PowerCable"}, {"HPowerTrans", "SteamPower"}, {"HSteamPress", 4.5}})};
	CHECK(steam->HeatingPowerSource.SourceType == TPowerSource::PowerCable);
	CHECK(steam->HeatingPowerSource.RPowerCable.PowerTrans == TPowerType::SteamPower);
	CHECK(steam->HeatingPowerSource.RPowerCable.SteamPressure == doctest::Approx(4.5));

	auto generator{heating({{"Heating", "Generator"}, {"HGeneratorEngine", "Main"}, {"HGeneratorMinVoltage", 1000}, {"HGeneratorMaxVoltage", 3000}, {"HGeneratorMinRPM", 600}, {"HGeneratorMaxRPM", 1500}})};
	auto const &given{generator->HeatingPowerSource.EngineGenerator};
	CHECK(generator->HeatingPowerSource.SourceType == TPowerSource::Generator);
	CHECK(given.engine_revolutions == &generator->enrot); // of the engine of the drive
	CHECK(given.voltage_min == doctest::Approx(1000.0));
	CHECK(given.voltage_max == doctest::Approx(3000.0));
	CHECK(given.revolutions_min == doctest::Approx(10.0)); // a second
	CHECK(given.revolutions_max == doctest::Approx(25.0));

	// known by name alone, no figures of theirs are read
	CHECK(heating({{"Heating", "Heater"}})->HeatingPowerSource.SourceType == TPowerSource::Heater);
	CHECK(heating({{"Heating", "Main"}})->HeatingPowerSource.SourceType == TPowerSource::Main);
	CHECK(heating({{"Heating", "Stove"}})->HeatingPowerSource.SourceType == TPowerSource::NotDefined);
}

TEST_CASE("fiz: the pantographs of the drive, their type and their figures") {
	auto const collector = [](std::string const &Type) {
		return vehicle{definition::fiz("4e_v1/4e").set("Power", "PantType", Type).set("Power", "MaxVoltage", 4000).remove("Power", "MinV").remove("Power", "InsetV")};
	};
	for (auto const &[name, type] : {std::pair{"AKP_4E", TPantType::AKP_4E}, std::pair{"DSA150", TPantType::DSAx}, std::pair{"DSA200", TPantType::DSAx}, std::pair{"EC160", TPantType::EC160_200},
	                                 std::pair{"EC200", TPantType::EC160_200}, std::pair{"WBL85", TPantType::WBL85}, std::pair{"5ZL", TPantType::AKP_4E}}) {
		CAPTURE(name);
		auto loco{collector(name)};
		REQUIRE(loco->EnginePowerSource.SourceType == TPowerSource::CurrentCollector);
		auto const &read{loco->EnginePowerSource.CollectorParameters};
		CHECK(read.PantographType == type); // one it doesn't know counts for the AKP_4E
		// not given: a half and 0.6 of the highest voltage
		CHECK(read.MaxV == doctest::Approx(4000.0));
		CHECK(read.MinV == doctest::Approx(2000.0));
		CHECK(read.InsetV == doctest::Approx(2400.0));
	}
}
