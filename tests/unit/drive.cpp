#include "stdafx.h"
#include "drive.h"
#include "consist.h"
#include "golden.h"
#include "doctest.h"

#include "physics/brakes.h"
#include "vehicle/fieldshunting.h"

namespace test {

void mark(trace *Trace, std::string const &Event) {
	if (Trace != nullptr) {
		Trace->mark(Event);
	}
}

bool is_powered(physics::Vehicle const &Vehicle) {
	using enum TEngineType;
	auto const type{Vehicle.EngineType};
	return Vehicle.Power > 1.0 && (type == ElectricSeriesMotor || type == ElectricInductionMotor || type == DieselEngine || type == DieselElectric);
}

driven driving(vehicle &Vehicle) {
	return {Vehicle.physics(), Vehicle.physics(), Vehicle.physics(), [&Vehicle](double Seconds, track const &Track) { Vehicle.run(Seconds, Track); }};
}

driven driving(consist &Consist) {
	// the AI's mvControlling and pantographUnit: the first vehicle with an engine, and with pantographs
	auto *controlling{&Consist[0].physics()};
	auto *pantographs{&Consist[0].physics()};
	for (auto i = Consist.size(); i-- > 0;) {
		auto &physics{Consist[i].physics()};
		if (is_powered(physics)) {
			controlling = &physics;
		}
		if (physics.EnginePowerSource.SourceType == TPowerSource::CurrentCollector && physics.EnginePowerSource.CollectorParameters.CollectorsNo > 0) {
			pantographs = &physics;
		}
	}
	return {Consist[0].physics(), *controlling, *pantographs, [&Consist](double Seconds, track const &Track) { Consist.run(Seconds, Track); }};
}

namespace {

void attend(physics::Vehicle &Physics) {
	if (Physics.SecuritySystem.is_cabsignal_blinking() && Physics.SecuritySystem.has_separate_acknowledge()) {
		Physics.SecuritySystem.cabsignal_reset();
	}
	if (Physics.SecuritySystem.is_blinking()) {
		Physics.SecuritySystemReset();
	}
}

} // namespace

void drive(driven Driven, track const &Track, double Seconds) {
	auto const seconds{std::lround(Seconds)};
	for (long second = 0; second < seconds; ++second) {
		attend(Driven.cab);
		Driven.run(1.0, Track);
	}
}

void release_brakes(physics::Vehicle &Cab) {
	Cab.BrakeLevelSet(Cab.brakes.driverValve->GetPos(bh_RP));
	Cab.DecLocalBrakeLevel(LocalBrakePosNo);
	Cab.DecManualBrakeLevel(ManualBrakePosNo);
	Cab.SpringBrakeActivate(false);
	// the hand and spring brakes of the rest of the train, as TController::AutoRewident() releases them
	std::vector train{&Cab};
	std::vector pending{&Cab};
	while (false == pending.empty()) {
		auto const *vehicle{pending.back()};
		pending.pop_back();
		for (auto const &thiscoupler : vehicle->Couplers) {
			if (thiscoupler.Connected != nullptr && thiscoupler.CouplingFlag != Coupling::none && std::ranges::find(train, thiscoupler.Connected) == train.end()) {
				thiscoupler.Connected->DecManualBrakeLevel(ManualBrakePosNo);
				thiscoupler.Connected->brakes.spring.activate = false;
				train.push_back(thiscoupler.Connected);
				pending.push_back(thiscoupler.Connected);
			}
		}
	}
}

void await_release(driven const &Driven, track const &Track) {
	auto &distributor{*Driven.controlling.brakes.distributor};
	for (auto second = 0; second < 300 && (distributor.GetEDBCP() > 0.05 || distributor.GetVRP() < 4.95); ++second) {
		drive(Driven, Track, 1.0);
	}
	REQUIRE(distributor.GetEDBCP() <= 0.05);
	REQUIRE(distributor.GetVRP() >= 4.95);
}

bool is_ready(driven const &Driven) {
	auto const &physics{Driven.controlling};
	auto const air{physics.air.config.mainReservoirVolume <= 0.0 || physics.mainPipe.Pressure() >= 4.5};
	// the converter feeds the 110 V circuits (the electrodynamic brake's control among them); the AI switches
	// it on once the line breaker is closed, so a train already charged with air isn't ready before it runs
	auto const converter{physics.converter.config.start != start_t::manual || physics.converter.IsRunning()};
	return physics.lineBreaker.IsClosed() && air && converter;
}

namespace {

// the pumps and the heater of a diesel's water, and the fuel pump
void prepare_diesel(driven const &Driven) {
	Driven.cab.OilPumpSwitch(true);
	Driven.controlling.WaterPumpBreakerSwitch(true);
	Driven.controlling.WaterPumpSwitch(true);
	Driven.controlling.WaterHeaterBreakerSwitch(true);
	Driven.controlling.WaterHeaterSwitch(true);
	Driven.cab.FuelPumpSwitch(true);
}

// the pantographs' own air topped up by their compressor, and the pantographs raised
void raise_pantographs(driven const &Driven) {
	auto &pantographs{Driven.pantographs};
	if (auto const enough{(pantographs.TrainType() == train_type::emu ? 2.5 : 3.5) + 0.1}; pantographs.pantographAir.Pressure() < enough) {
		if (false == pantographs.pantographAir.config.autoValve) {
			pantographs.pantographAir.ConnectToMainReservoir(false); // the pantographs on their own air
		}
		pantographs.pantographAir.SwitchCompressor(true);
	}
	else if (false == pantographs.pantographAir.IsConnectedToMainReservoir() || pantographs.pantographAir.Pressure() <= pantographs.mainPipe.Pressure()) {
		pantographs.pantographAir.SwitchCompressor(false);
	}
	Driven.cab.OperatePantographsValve(operation_t::enable);
	Driven.cab.OperatePantographValve(VehicleEnd::rear, operation_t::enable);
}

// the line breaker closed, which it does only with the controller at zero, and after the relays are reset
void close_line_breaker(driven const &Driven) {
	auto &controlling{Driven.controlling};
	while (controlling.DecMainCtrl(2)) {
		// down to zero
	}
	controlling.DecScndCtrl(2);
	Driven.cab.RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload | relay_t::primaryconverteroverload);
	if (controlling.EngineType == TEngineType::DieselEngine) {
		// a mechanical diesel starts at idle, the first position giving the engine fuel
		while (controlling.RList[controlling.MainCtrlPos()].Mn == 0 && controlling.IncMainCtrl(1)) {
			// up to the first position with fuel
		}
	}
	Driven.cab.MainSwitch(true);
}

// the converter, the compressor and the motor blowers, once the line breaker is closed; and the switch of the
// field shunting of a diesel-electric that has one (AutoRelay=Optional with FieldShuntSwitch=Yes), as the AI does
void switch_auxiliaries_on(physics::Vehicle &Cab) {
	Cab.ConverterSwitch(true);
	Cab.CompressorSwitch(true);
	for (auto const side : VehicleEnds) {
		if (Cab.MotorBlowers[side].speed != 0) {
			Cab.MotorBlowersSwitchOff(false, side);
			Cab.MotorBlowersSwitch(true, side);
		}
	}
	if (Cab.EngineType == TEngineType::DieselElectric && fieldshunting::has_switch(Cab.AutoRelayType(), Cab.FieldShuntSwitch())) {
		Cab.AutoRelaySwitch(true);
	}
}

// a direction set, as the driver does with up to three tries: the relays reset only with one
void set_direction_forward(physics::Vehicle &Cab) {
	for (int i = 0; i < 3 && Cab.DirActive <= 0; ++i) {
		Cab.DirectionForward();
	}
}

} // namespace

bool start_up(driven Driven, track const &Track, double Seconds, trace *Trace) {
	auto &cab{Driven.cab};
	auto const &controlling{Driven.controlling};
	auto const &pantographs{Driven.pantographs};
	mark(Trace, "start up");
	auto const diesel{controlling.EngineType == TEngineType::DieselEngine || controlling.EngineType == TEngineType::DieselElectric};
	auto const collector{pantographs.EnginePowerSource.SourceType == TPowerSource::CurrentCollector &&
	                     pantographs.EnginePowerSource.CollectorParameters.CollectorsNo > 0};
	// the converter and the compressor get switched on once the line breaker is closed, wherever in the train
	// they are; a train already charged with air isn't ready before that
	auto auxiliaries{false};
	// one round of the driver's actions a second, as the AI reacts
	for (auto second = 0; second < Seconds; ++second) {
		cab.BatterySwitch(true);
		cab.CabActivisation();
		if (diesel) {
			prepare_diesel(Driven);
		}
		if (controlling.lineBreaker.config.pantographsRequireIt && false == controlling.lineBreaker.IsClosed()) {
			// the pantographs rise only through the closed line breaker, which closes without their voltage
			set_direction_forward(cab);
			close_line_breaker(Driven);
		}
		if (collector) {
			raise_pantographs(Driven);
		}
		if (false == collector || std::max(controlling.GetTrainsetHighVoltage(), controlling.pantographCircuit.SupplyVoltage()) > controlling.EnginePowerSource.CollectorParameters.MinV) {
			// a direction first, as in TController::PrepareDirection(): the relays reset only with one set
			set_direction_forward(cab);
			if (false == controlling.lineBreaker.IsClosed()) {
				close_line_breaker(Driven);
			}
			else {
				switch_auxiliaries_on(cab);
				auxiliaries = true;
			}
		}
		drive(Driven, Track, 1.0);
		if (auxiliaries && is_ready(Driven)) {
			mark(Trace, "ready");
			return true;
		}
	}
	return false;
}

void drive_cycle(driven Driven, track const &Track, trace &Trace) {
	auto &cab{Driven.cab};
	auto &controlling{Driven.controlling};
	if (false == start_up(Driven, Track, 300.0, &Trace)) {
		MESSAGE("didn't get ready: Mains " << controlling.lineBreaker.IsClosed() << ", main reservoir " << controlling.mainPipe.Pressure());
	}
	Trace.mark("release brakes");
	release_brakes(cab);
	drive(Driven, Track, 30.0);

	Trace.mark("forward");
	for (int i = 0; i < 3 && cab.DirActive <= 0; ++i) {
		cab.DirectionForward();
	}
	drive(Driven, Track, 2.0);

	Trace.mark("notch up");
	for (int i = 0; i < 60 && false == controlling.IsMainCtrlMaxPowerPos(); ++i) {
		controlling.IncMainCtrl(1);
		drive(Driven, Track, 2.0);
	}
	Trace.mark("full power");
	drive(Driven, Track, 30.0);

	Trace.mark("second controller up");
	for (int i = 0; i < 20 && controlling.IncScndCtrl(1); ++i) {
		drive(Driven, Track, 2.0);
	}
	drive(Driven, Track, 20.0);
	Trace.mark("second controller down");
	for (int i = 0; i < 20 && controlling.DecScndCtrl(1); ++i) {
		drive(Driven, Track, 1.0);
	}

	Trace.mark("notch down");
	for (int i = 0; i < 60 && controlling.DecMainCtrl(1); ++i) {
		drive(Driven, Track, 1.0);
	}
	Trace.mark("coast");
	drive(Driven, Track, 10.0);

	Trace.mark("brake");
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	drive(Driven, Track, 60.0);
	Trace.mark("release");
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));
	drive(Driven, Track, 20.0);
}

} // namespace test
