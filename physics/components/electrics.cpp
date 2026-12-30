/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the power supply: the batteries, the main switch, the pantographs, the converter, heating, lights, the genset

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <utility>
#include <vector>
#include "physics/components/internal.h"
#include "physics/components/drive.h"


// KURS90 - sprężarka pantografów; Ra 2014-07: teraz jest to zbiornik rozrządu, chociaż to jeszcze nie tak
void physics::Vehicle::UpdatePantVolume(double dt)
{
	if (pantographAir.Update(PantographAirSupplyNow(), dt))
	{
		PantPressureSwitchTrip();
	}
}

// what the air of the pantographs needs to know in the step
physics::PantographAirSupply physics::Vehicle::PantographAirSupplyNow() const
{
	PantographAirSupply supply;
	supply.anyPantographActive = pantographs[VehicleEnd::front].is_active || pantographs[VehicleEnd::rear].is_active;
	supply.lowVoltage = lowVoltage.IsAvailable();
	// tylko jeśli pantografujący
	supply.collectors = EnginePowerSource.SourceType == TPowerSource::CurrentCollector && EnginePowerSource.CollectorParameters.CollectorsNo > 0;
	supply.multipleUnit = trainType == train_type::emu;
	supply.mainReservoirPressure = mainPipe.Pressure();
	supply.controlReservoirPressure = brakes.controlReservoirPressure;
	supply.maxPressure = EnginePowerSource.CollectorParameters.MaxPress;
	supply.minPressure = EnginePowerSource.CollectorParameters.MinPress;
	return supply;
}

// what the wipers need to know in the step
physics::WiperSupply physics::Vehicle::WiperSupplyNow() const
{
	return {CabActive, lowVoltage.IsBatteryOn(), air.MainReservoirPressure()};
}

// the pantographs' pressure switch: low, it opens the line breaker (or locks the converter of a unit) once;
// primed again over 4.6 bar, where the pantographs' compressor stops at 4.8
void physics::Vehicle::PantPressureSwitchCheck()
{
	if (pantographAir.UpdatePressureSwitch(PantographAirSupplyNow()))
	{
		PantPressureSwitchTrip();
	}
}

// the pantographs' pressure switch tripped by the low pressure (pantographAir spent the switch, and locked a unit): the line
// breaker opened, unless the voltage comes from elsewhere, or the converter of a unit switched off
void physics::Vehicle::PantPressureSwitchTrip()
{
	// opuszczenie pantografów przy niskim ciśnieniu
	if (trainType != train_type::emu)
	{
		// pressure switch safety measure -- open the line breaker, unless there's alternate source of traction voltage
		// (the genset of a dual-mode vehicle, when the selector is on it, doesn't need the pantographs)
		if (GetTrainsetHighVoltage() < EnginePowerSource.CollectorParameters.MinV && false == GensetSelected())
		{
			// TODO: check whether line breaker should be open EMU-wide
			MainSwitch(false, trainType == train_type::emu ? range_t::unit : range_t::local);
		}
	}
	else
	{
		// specialized variant for EMU -- pwr system disables converter and heating,
		// and prevents their activation until pressure switch is set again; for the heating the lock does both, see HeatingCheck()
		ConverterSwitch(false, range_t::unit);
	}
}

void physics::Vehicle::UpdateBatteryVoltage(double dt)
{ // przeliczenie obciążenia baterii
	using enum TEngineType;
	if (lowVoltage.BatteryVoltage() > 0 && EngineType != DieselEngine && EngineType != WheelsDriven && lowVoltage.config.nominalBatteryVoltage > 0)
	{

		// HACK: allow to draw power also from adjacent converter, applicable for EMUs
		// HACK: emulate low voltage generator powered directly by the diesel engine
		auto const converteractive{lowVoltage.Is110vAvailable() || (EngineType == DieselElectric && true == lineBreaker.IsClosed()) || (EngineType == DieselEngine && true == lineBreaker.IsClosed())};

		if (lowVoltage.DrainBattery(BatteryDrain(dt, converteractive)) && MainSwitch(false) && EngineType != DieselEngine && EngineType != WheelsDriven)
			eventFlag = true; // wywalanie szybkiego z powodu zbyt niskiego napiecia
	}
	else
	{
		// GE#595: check and implement proper way to handle this for diesel engines
		lowVoltage.KeepBatteryCharged();
	}
};

// the drop of the battery's voltage in dt, by what draws from it, or its rise by the converter charging it
double physics::Vehicle::BatteryDrain(double dt, bool const converteractive) const
{
	if (lowVoltage.config.nominalBatteryVoltage / lowVoltage.BatteryVoltage() < 1.22 && lowVoltage.IsBatteryOn())
	{ // 110V
		return BatteryDrainCharged(dt, converteractive);
	}
	if (lowVoltage.config.nominalBatteryVoltage / lowVoltage.BatteryVoltage() >= 1.22 && lowVoltage.IsBatteryOn())
	{ // 90V
		return BatteryDrainLow(dt, converteractive);
	}
	if (!lowVoltage.IsBatteryOn())
	{
		return BatteryDrainSwitchedOff(dt);
	}
	return 0.0;
}

// the drain of a battery at its voltage, the converter charging it
double physics::Vehicle::BatteryDrainCharged(double dt, bool const converteractive) const
{
	double sn1;
	double sn2;
	double sn3;
	double sn4;
	double sn5;
	if (!converteractive)
		sn1 = dt * 2.0; // szybki spadek do ok 90V
	else
		sn1 = 0;
	if (converteractive)
		sn2 = -(dt * 2.0); // szybki wzrost do 110V
	else
		sn2 = 0;
	if (lineBreaker.IsClosed())
		sn3 = dt * 0.05;
	else
		sn3 = 0;
	if (litLights[0] & 63) // 64=blachy, nie ciągną prądu //rozpisać na poszczególne żarówki...
		sn4 = dt * 0.003;
	else
		sn4 = 0;
	if (litLights[1] & 63) // 64=blachy, nie ciągną prądu
		sn5 = dt * 0.001;
	else
		sn5 = 0;
	return sn1 + sn2 + sn3 + sn4 + sn5;
}

// the drain of a battery run down to 90 V, the converter charging it
double physics::Vehicle::BatteryDrainLow(double dt, bool const converteractive) const
{
	double sn1;
	double sn2;
	double sn3;
	double sn4;
	double sn5;
	if (pantographAir.IsCompressorRunning())
		sn1 = dt * 0.0046;
	else
		sn1 = 0;
	if (converteractive)
		sn2 = -(dt * 50); // szybki wzrost do 110V
	else
		sn2 = 0;
	if (lineBreaker.IsClosed())
		sn3 = dt * 0.001;
	else
		sn3 = 0;
	if (litLights[0] & 63) // 64=blachy, nie ciągną prądu
		sn4 = dt * 0.0030;
	else
		sn4 = 0;
	if (litLights[1] & 63) // 64=blachy, nie ciągną prądu
		sn5 = dt * 0.0010;
	else
		sn5 = 0;
	return sn1 + sn2 + sn3 + sn4 + sn5;
}

// the drain of a battery switched off, very slow
double physics::Vehicle::BatteryDrainSwitchedOff(double dt) const
{
	double sn1;
	double sn2;
	double sn3;
	double sn4;
	double sn5;
	if (lowVoltage.config.nominalBatteryVoltage / lowVoltage.BatteryVoltage() < 1.22)
		sn1 = dt * 50;
	else
		sn1 = 0;
	sn2 = dt * 0.000001;
	sn3 = dt * 0.000001;
	sn4 = dt * 0.000001;
	sn5 = dt * 0.000001; // bardzo powolny spadek przy wyłączonych bateriach
	return sn1 + sn2 + sn3 + sn4 + sn5;
}

void physics::Vehicle::MainsCheck(double const Deltatime)
{

	//    if( MainsInitTime == 0.0 ) { return; }

	// TBD, GE#635: move voltage calculation to separate method and use also in power coupler state calculation?
	auto localvoltage{0.0};
	switch (EnginePowerSource.SourceType)
	{
	case TPowerSource::CurrentCollector:
	{
		localvoltage = std::max(localvoltage, pantographCircuit.SupplyVoltage());
		break;
	}
	case TPowerSource::Accumulator:
	{
		localvoltage = std::max(localvoltage, lowVoltage.Voltage24v());
		break;
	}
	default:
	{
		break;
	}
	}
	if (GensetSelected())
	{
		// the traction selector of a dual-mode vehicle on the genset isolates the pantographs
		localvoltage = Genset.voltage;
	}
	// a line breaker closed ahead of the pantographs gets ready on the low voltage circuits; then the optional automatic circuit
	// start, once the circuit is initialised
	if (auto const maincircuitpowersupply{std::abs(localvoltage) > 0.1 || GetTrainsetHighVoltage() > 0.1 || (lineBreaker.config.pantographsRequireIt && (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()))};
	    lineBreaker.UpdateInitialisation(maincircuitpowersupply, Deltatime) && lineBreaker.config.start != start_t::manual && false == (lineBreaker.IsClosed() || diesel.startupRequested))
	{
		MainSwitch(true);
	}

	// an emergency brake application made under power opens the line breaker, where the vehicle has such an interlock
	if (lineBreaker.IsClosed() && EmergencyBrakeHoldsMainOff())
	{
		MainSwitch(false, trainType == train_type::emu ? range_t::unit : range_t::local);
	}
}

void physics::Vehicle::LowVoltagePowerCheck(double const /*Deltatime*/)
{

	auto const lowvoltagepower{lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()};

	if (EngineType == TEngineType::ElectricSeriesMotor)
	{
		protection.UpdateGround(lowvoltagepower);
	}
}

void physics::Vehicle::PowerCouplersCheck(double const /*Deltatime*/, Coupling const kind)
{
	using enum Coupling;
	if (kind != highVoltage && kind != power110v && kind != power24v)
	{
		// only power couplings carry voltage
		return;
	}

	auto const localvoltage{LocalPowerVoltage(kind)};

	auto const abslocalvoltage{std::abs(localvoltage)};
	auto const localpowersource{(abslocalvoltage > 1.0)};

	// przekazywanie napiec
	PowerCouplersVoltage(kind, abslocalvoltage, localpowersource);

	// przekazywanie pradow
	PowerCouplersCurrent(kind, localpowersource);
}

// the current the vehicle draws from the circuit of the power coupling given
double *physics::Vehicle::PowerCircuitCurrent(Coupling const kind)
{
	using enum Coupling;
	switch (kind)
	{
	case highVoltage:
		return &TotalCurrent;
	case power110v:
		return &PowerCircuits[1].second;
	case power24v:
		return &PowerCircuits[0].second;
	default:
		return nullptr;
	}
}

// the voltage of the vehicle's own source for the coupling given; notes the low voltage circuits' too
double physics::Vehicle::LocalPowerVoltage(Coupling const kind)
{
	auto localvoltage{0.0};

	// local power sources
	// the results could be kept in the PowerCircuit fields
	switch (kind)
	{

	case Coupling::highVoltage:
	{
		// heating power sources
		if (trainHeating.IsOn())
		{
			switch (HeatingPowerSource.SourceType)
			{
			case TPowerSource::Generator:
			{
				localvoltage = HeatingPowerSource.EngineGenerator.voltage - TotalCurrent * 0.02;
				break;
			}
			case TPowerSource::CurrentCollector:
			{
				localvoltage = pantographCircuit.SupplyVoltage();
				break;
			}
			case TPowerSource::Main:
			{
				// HACK: main circuit can be fed through couplers, so we explicitly check pantograph supply here
				// (or the genset's, where the traction selector of a dual-mode vehicle is on it)
				localvoltage = MainCircuitPowered() ? TractionSourceVoltage() : 0.0;
				break;
			}
			default:
			{
				break;
			}
			}
		}
		// high voltage power sources: the pantographs, or the genset of a dual-mode vehicle, by its traction selector
		if (EnginePowerSource.SourceType == TPowerSource::CurrentCollector)
		{
			localvoltage = std::max(localvoltage, TractionSourceVoltage());
		}
		break;
	}

	case Coupling::power110v:
	{
		if (converter.IsRunning())
		{
			localvoltage = lowVoltage.config.nominalBatteryVoltage;
		}
		// TBD, GE#635: reduce by current draw?
		PowerCircuits[1].first = localvoltage;
		break;
	}

	case Coupling::power24v:
	{
		if (lowVoltage.IsBatteryOn())
		{
			localvoltage = lowVoltage.BatteryVoltage();
		}
		// TBD, GE#635: reduce by current draw?
		PowerCircuits[0].first = localvoltage;
		break;
	}

	default:
	{
		break;
	}
	}

	return localvoltage;
}

// the voltage passed through the vehicle to the coupler at its other end, from the coupled vehicle or its own source
void physics::Vehicle::PowerCouplersVoltage(Coupling const kind, double const abslocalvoltage, bool const localpowersource)
{
	using enum Coupling;
	if (Couplers[VehicleEnd::front].power(kind) == nullptr)
	{
		// not a power coupling, there's no voltage to pass
		return;
	}
	for (auto const side : VehicleEnds)
	{

		auto const &thiscoupler{Couplers[side]};
		// NOTE: in the loop we actually update the state of the coupler on the opposite end of the vehicle
		auto &oppositecoupler{Couplers[Opposite(side)]};

		bool oppositecouplingispresent;
		bool localpowerexportisenabled;

		switch (kind)
		{

		case highVoltage:
		{
			auto const oppositehighvoltagecoupling{oppositecoupler.CouplingFlag.HasAny(highVoltage)};
			auto const oppositeheatingcoupling{oppositecoupler.CouplingFlag.HasAny(heating)};

			oppositecouplingispresent = oppositehighvoltagecoupling || oppositeheatingcoupling;
			localpowerexportisenabled = oppositehighvoltagecoupling || (oppositeheatingcoupling && localpowersource && trainHeating.IsOn());
			break;
		}

		case power110v:
		{
			oppositecouplingispresent = oppositecoupler.CouplingFlag.HasAll(oppositecoupler.PowerCoupling) && oppositecoupler.PowerFlag.HasAny(power110v);
			localpowerexportisenabled = oppositecouplingispresent;
			break;
		}

		case power24v:
		{
			oppositecouplingispresent = oppositecoupler.CouplingFlag.HasAll(oppositecoupler.PowerCoupling) && oppositecoupler.PowerFlag.HasAny(power24v);
			localpowerexportisenabled = oppositecouplingispresent;
			break;
		}

		default:
		{
			break;
		}
		}

		auto const *coupling = thiscoupler.power(kind);
		auto *oppositecoupling = oppositecoupler.power(kind);

		// start with base voltage
		oppositecoupling->voltage = abslocalvoltage;
		oppositecoupling->is_live = false;
		oppositecoupling->is_local = localpowersource; // indicate power source
		// draw from external source
		if (thiscoupler.Connected != nullptr)
		{
			auto const &connectedcoupler{thiscoupler.Connected->Couplers[thiscoupler.ConnectedNr]};
			auto const *connectedcoupling = connectedcoupler.power(kind);
			auto const connectedvoltage{(connectedcoupling->is_live ? connectedcoupling->voltage : 0.0)};
			oppositecoupling->voltage = std::max(oppositecoupling->voltage, connectedvoltage - coupling->current * 0.02);
			oppositecoupling->is_live = connectedvoltage > 0.1 && oppositecouplingispresent;
		}
		// draw from local source
		if (localpowersource)
		{
			oppositecoupling->voltage = std::max(oppositecoupling->voltage, abslocalvoltage - coupling->current * 0.02);
			oppositecoupling->is_live |= abslocalvoltage > 0.1 && localpowerexportisenabled;
		}
	}
}

namespace
{
// the current a vehicle without a power source of its own draws through the coupler, where the couplers have voltage
void drawThroughCoupler(power_coupling &coupling, power_coupling const &connectedothercoupling, double const current, int const couplervoltage)
{
	if (couplervoltage != 0.0)
	{
		// ...ale jest cos na sprzegach:
		coupling.current = current * coupling.voltage / couplervoltage; // obciążenie rozkladane stosownie do napiec
		if (true == coupling.is_live)
		{
			coupling.current += connectedothercoupling.current;
		}
	}
}
} // namespace

// the current drawn through the couplers, shared by their voltages, or added to the vehicle's own
void physics::Vehicle::PowerCouplersCurrent(Coupling const kind, bool const localpowersource)
{
	auto const *frontcoupling{Couplers[VehicleEnd::front].power(kind)};
	auto const *rearcoupling{Couplers[VehicleEnd::rear].power(kind)};
	auto *totalcurrent{PowerCircuitCurrent(kind)};
	if (frontcoupling == nullptr || rearcoupling == nullptr || totalcurrent == nullptr)
	{
		// not a power coupling, there's no current to share
		return;
	}
	auto const couplervoltage{static_cast<int>(frontcoupling->voltage + rearcoupling->voltage)};

	for (auto &thiscoupler : Couplers)
	{
		auto *coupling = thiscoupler.power(kind);

		coupling->current = 0.0;

		if (thiscoupler.Connected == nullptr)
		{
			continue;
		}

		auto const &connectedothercoupler{thiscoupler.Connected->Couplers[Opposite(thiscoupler.ConnectedEnd())]};
		auto const *connectedothercoupling = connectedothercoupler.power(kind);
		auto const extracurrent = kind == Coupling::highVoltage ? std::abs(Itot) * IsVehicleEIMBrakingFactor() : 0.0;

		if (false == localpowersource)
		{
			// bez napiecia...
			drawThroughCoupler(*coupling, *connectedothercoupling, *totalcurrent + extracurrent, couplervoltage);
		}
		else
		{
			if (true == coupling->is_live)
			{
				*totalcurrent += connectedothercoupling->current;
			}
		}
	}
}

// sprawdzanie przetwornicy
void physics::Vehicle::ConverterCheck(double const Timestep)
{
	ConverterSupply supply;
	supply.lineBreakerClosed = lineBreaker.IsClosed();
	supply.lowVoltage24v = lowVoltage.Is24vAvailable();
	supply.directionActive = DirActive != 0;
	supply.pantographPressureLock = pantographAir.IsPressureLockActive();
	// HACK: allow carriages to operate converter without (missing) fuse prerequisite
	supply.highVoltage = Power > 1.0 ? MainCircuitPowered() : GetTrainsetHighVoltage() > 0.0;
	supply.damaged = equipmentFaults.HasAll(EquipmentFault::converter);
	converter.Update(supply, Timestep);
}

// heating system status check
void physics::Vehicle::HeatingCheck(double const /*Timestep*/)
{

	// update heating devices
	// TBD, GE#619: move this to a separate method?
	if (HeatingPowerSource.SourceType == TPowerSource::Generator && HeatingPowerSource.EngineGenerator.engine_revolutions != nullptr && HeatingPowerSource.EngineGenerator.revolutions_max > 0)
	{

		auto &generator{HeatingPowerSource.EngineGenerator};
		// TBD, GE#619: engine-generator transmission
		generator.revolutions = *generator.engine_revolutions;

		auto const absrevolutions{std::abs(generator.revolutions)};
		auto heatingvoltage{0.0};
		if (trainHeating.IsAllowed())
		{
			// GE#619: add support for desired voltage selector
			heatingvoltage = absrevolutions < generator.revolutions_min ?
			                     generator.voltage_min * absrevolutions / generator.revolutions_min :
			                     std::lerp(generator.voltage_min, generator.voltage_max,
			                               std::clamp((absrevolutions - generator.revolutions_min) / (generator.revolutions_max - generator.revolutions_min), 0.0, 1.0));
		}
		generator.voltage = heatingvoltage * sign(generator.revolutions);
	}

	// quick check first to avoid unnecessary calls...
	// (the pressure switch of the pantographs of a multiple unit locks the heating with the converter, the switch of the heating stays as it was)
	if (false == trainHeating.IsAllowed() || pantographAir.IsPressureLockActive())
	{
		trainHeating.SetOn(false);
		return;
	}
	// ...detailed check if we're still here
	auto const heatingpowerthreshold{0.1};
	// start with blank slate
	auto voltage{0.0};
	// then try specified power source
	switch (HeatingPowerSource.SourceType)
	{
	case TPowerSource::Generator:
	{
		voltage = HeatingPowerSource.EngineGenerator.voltage;
		break;
	}
	case TPowerSource::CurrentCollector:
	{
		voltage = pantographCircuit.SupplyVoltage();
		break;
	}
	case TPowerSource::PowerCable:
	{
		if (HeatingPowerSource.PowerType == TPowerType::ElectricPower)
		{
			// TBD, GE#619: limit input voltage to heating coupling type?
			voltage = GetTrainsetHighVoltage();
		}
		break;
	}
	case TPowerSource::Main:
	{
		voltage = MainCircuitPowered() ? TractionSupplyVoltage() : 0.0;
		break;
	}
	default:
	{
		break;
	}
	}

	trainHeating.SetOn(voltage > heatingpowerthreshold);

	if (trainHeating.IsOn())
	{
		TotalCurrent += 1000 * trainHeating.config.power / voltage; // heater power cost presumably specified in kilowatts
	}
}

namespace
{
// what the valve of a pantograph depends on beside itself
struct PantographSupply
{
	physics::LowVoltageSupply const &lowVoltage;
	physics::PantographCircuit const &pantographCircuit;
	physics::LineBreaker const &lineBreaker;
	bool airValveActive; // the valve of the air of the pantographs
};

// the valve of the pantograph, and whether the pantograph works with it
void updatePantograph(physics::basic_pantograph &pantograph, bool const pantographexists, PantographSupply const &supply)
{
	using enum start_t;

	auto &valve{pantograph.valve};
	auto const lowvoltagepower{valve.solenoid ? supply.lowVoltage.Is24vAvailable() || supply.lowVoltage.Is110vAvailable() : true};
	auto const autostart{valve.start_type == automatic || valve.start_type == manualwithautofallback};
	auto const manualcontrol{valve.start_type == manual || valve.start_type == manualwithautofallback};

	valve.is_active = (valve.spring ? lowvoltagepower : true) // spring actuator needs power to maintain non-default state
	                  && (manualcontrol && lowvoltagepower ? false == valve.is_disabled : true) // needs power to change state, without it just pass through
	                  && (manualcontrol && lowvoltagepower ? false == supply.pantographCircuit.AllDown() : true) &&
	                  (supply.lineBreaker.IsClosed() || false == supply.lineBreaker.config.pantographsRequireIt) // fed through the closed line breaker, where it comes first
	                  && (valve.is_active || (manualcontrol && lowvoltagepower && valve.is_enabled) || (autostart && lowvoltagepower)); // shouldn't ever get this far but, eh

	pantograph.is_active = valve.is_active && supply.airValveActive && pantographexists;
}
} // namespace

void physics::Vehicle::PantographsCheck(double const /*Timestep*/)
{
	{
		auto const &valve{pantographAir.valve};
		auto const lowvoltagepower{valve.solenoid ? lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable() : true};
		auto const autostart{valve.start_type == start_t::automatic || valve.start_type == start_t::manualwithautofallback};
		auto const manualcontrol{valve.start_type == start_t::manual || valve.start_type == start_t::manualwithautofallback};

		pantographAir.valve.is_active = (valve.spring ? lowvoltagepower : true) // spring actuator needs power to maintain non-default state
		                       && (manualcontrol && lowvoltagepower ? false == valve.is_disabled : true) // needs power to change state
		                       && (valve.is_active || (autostart ? lowvoltagepower : lowvoltagepower && valve.is_enabled));
	}

	size_t pant_id = 0;
	for (auto &pantograph : pantographs)
	{
		auto const pantographexists{EnginePowerSource.SourceType == TPowerSource::CurrentCollector && EnginePowerSource.CollectorParameters.PhysicalLayout & 1 << pant_id};

		updatePantograph(pantograph, pantographexists, {lowVoltage, pantographCircuit, lineBreaker, pantographAir.valve.is_active});

		pant_id++;
	}
}

namespace
{
// the share of its power at the present revolutions a running genset burns fuel for idling, and the density of the
// fuel [g/l], as LoadFIZ_DList() takes it for NomFuelConsRate
constexpr double gensetIdleFuelShare{0.08};
constexpr double gensetFuelDensity{850.0};

// a running or cranking genset still asked to run, with its tank emptied under it (GensetFuel 0, say), stops as one
// that ran dry does: with the fuel fault, which holds it until the start request is taken back. Returns whether it did
bool gensetLostFuel(physics::genset_device &Genset, bool const Asked)
{
	if (false == Asked || Genset.fault != physics::genset_device::fault_t::none || Genset.has_fuel() || false == (Genset.is_active || Genset.is_cranking))
	{
		return false;
	}
	Genset.fault = physics::genset_device::fault_t::fuel;
	return true;
}

// started on request, the genset cranks for its start time, then runs; not requested it stops
void gensetStartStop(physics::genset_device &genset, bool const requested, double const deltatime)
{
	if (false == requested)
	{
		genset.is_active = false;
		genset.is_cranking = false;
		genset.timer = 0.0;
	}
	else if (false == genset.is_active)
	{
		genset.is_cranking = true;
		genset.timer += deltatime;
		if (genset.timer >= genset.start_time)
		{
			genset.is_cranking = false;
			genset.is_active = true;
		}
	}
}

// the share of the climb from idle to full revolutions the genset needs for what is taken of it beside the traction; none
// as long as its idle revolutions give that much
double gensetAuxiliaryDemand(physics::genset_device const &genset)
{
	if (genset.auxiliary_load <= 0.0)
	{
		return 0.0;
	}
	auto const idleshare{genset.revolutions_idle / genset.revolutions_max};
	return idleshare < 1.0 ? std::clamp((genset.auxiliary_load / genset.power - idleshare) / (1.0 - idleshare), 0.0, 1.0) : 0.0;
}

// the revolutions of the genset by the given demand (0-1)
void gensetRevolutions(physics::genset_device &genset, bool const wasactive, double const demand, double const deltatime)
{
	if (genset.is_cranking)
	{
		genset.target = genset.revolutions_idle;
		genset.revolutions = std::max(genset.revolutions, genset.revolutions_idle * std::min(1.0, genset.timer / std::max(genset.start_time, 0.01)));
	}
	else if (genset.is_active && false == wasactive)
	{
		genset.target = genset.revolutions_idle;
		genset.revolutions = std::max(genset.revolutions, genset.revolutions_idle);
	}
	else
	{
		auto const target{genset.is_active ? genset.revolutions_idle + (genset.revolutions_max - genset.revolutions_idle) * demand : 0.0};
		genset.target = target;
		genset.revolutions += (target - genset.revolutions) * std::min(1.0, deltatime / genset.spinup_time);
		if (genset.revolutions < 0.001)
		{
			genset.revolutions = 0.0;
		}
	}
}

// the voltage of the genset, the power it gives of what the traction and the rest take of it [kW], and the fuel it burns for that.
// Returns whether its tank ran dry in the step
bool gensetOutput(physics::genset_device &genset, bool const feedstraction, double const tractionpower, double const deltatime)
{
	// no excitation while cranking; running or coasting down, regulated from idle up, proportional below it
	genset.voltage = genset.is_cranking ? 0.0 : genset.voltage_nominal * std::clamp(genset.revolutions / genset.revolutions_idle, 0.0, 1.0);
	// what it gives, by the currents of the step before: the traction of its own vehicle, and what is taken of its voltage
	// beside it (GensetAuxiliaryPower()); at most its power at the present revolutions
	auto const traction{feedstraction ? tractionpower : 0.0};
	genset.output = genset.is_active ? std::clamp(traction + genset.auxiliary_load, 0.0, genset.available_power()) : 0.0;
	// the fuel: by what it gives, and at least what it burns idling
	genset.fuel_flow = genset.is_active ? genset.fuel_rate * std::max(genset.output, gensetIdleFuelShare * genset.available_power()) / gensetFuelDensity : 0.0;
	auto const burnt{genset.fuel_flow * deltatime / 3600.0};
	genset.fuel_used += burnt;
	if (genset.has_tank())
	{
		genset.fuel_level = std::max(0.0, genset.fuel_level - burnt);
		if (genset.fuel_level <= 0.0 && genset.is_active)
		{
			// ran dry: it coasts down from the next step, and the undervoltage trip opens the line breaker
			genset.fault = physics::genset_device::fault_t::fuel;
			genset.is_active = false;
			return true;
		}
	}
	return false;
}
} // namespace

// the genset of a dual-mode vehicle: started on request with the battery on, it cranks for start_time, then runs at
// idle and up to full revolutions with the traction demand; stopped, it coasts down. regulated voltage from idle up.
// it burns fuel by what it gives, and with a tank it stops when the tank runs dry, until it's asked to start again
void physics::Vehicle::GensetCheck(double const Deltatime)
{
	if (false == Genset.fitted())
	{
		return;
	}
	auto &genset{Genset};
	auto const wasactive{genset.is_active};
	auto const lowvoltagepower{lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()};
	auto const asked{lowvoltagepower && false == genset.is_disabled && (genset.start_type == start_t::automatic ? GensetSelected() : genset.is_enabled)};
	// a fault holds it stopped until the start request is taken back (the switch off, or the selector away from it
	// where it starts on its own), with fuel in the tank again
	if (genset.fault != genset_device::fault_t::none && false == asked && genset.has_fuel())
	{
		genset.fault = genset_device::fault_t::none;
	}
	if (gensetLostFuel(genset, asked))
	{
		WriteLog("Genset of " + Name + ": out of fuel");
	}
	auto const requested{asked && genset.fault == genset_device::fault_t::none && genset.has_fuel()};
	gensetStartStop(genset, requested, Deltatime);
	// revolutions: the start brings them up to idle in start_time; running they follow the traction demand, stopped
	// they coast down to 0, both with the time constant spinup_time
	auto const feedstraction{GensetSelected() && lineBreaker.IsClosed()};
	auto const tractiondemand{feedstraction ? std::clamp(inductionMotor.forceShare, 0.0, 1.0) : 0.0};
	auto const demand{std::min(1.0, tractiondemand + gensetAuxiliaryDemand(genset))};
	gensetRevolutions(genset, wasactive, demand, Deltatime);
	if (gensetOutput(genset, feedstraction, 0.001 * EngineVoltage * Itot, Deltatime))
	{
		WriteLog("Genset of " + Name + ": out of fuel");
	}
	// its smoke, by the fill of a diesel engine which the smoke sources of the model take. No diesel engine here to
	// share it with: the vehicle's setup drops GensetPower on anything but an induction motor vehicle fed from the line
	// (physics::Vehicle::CheckLocomotiveParameters()), so no drive of its own works out this fill
	diesel.fill = genset.smoke_fill();

	if (genset.is_active != wasactive)
	{
		WriteLog("Genset of " + Name + (genset.is_active ? ": running" : ": stopped"));
	}
}

void physics::Vehicle::LightsCheck(double const /*Timestep*/)
{

	auto &light{CompartmentLights};

	light.is_active =
	    // GE#611: bind properly power source when ld is in place
	    (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()) // power source
	    && false == light.is_disabled && (true == light.is_active || (light.start_type == start_t::manual ? light.is_enabled : true));

	// GE#611: bind properly power source when ld is in place
	auto supply{0.0f};
	if (lowVoltage.Is110vAvailable())
		supply = 1.0f;
	else if (lowVoltage.Is24vAvailable())
		supply = 0.5f;
	light.intensity = (light.is_active ? 1.0f : 0.0f) * supply * light.dimming;
}

// *************************************************************************************************
// Q: 20160710
// włączenie / wyłączenie baterii
// *************************************************************************************************
bool physics::Vehicle::BatterySwitch(bool State, range_t const Notify)
{
	using enum Coupling;
	using enum range_t;
	if (pulleeMode && State)
	{
		// the battery of a vehicle prepared for hauling stays off
		return false;
	}
	auto const initialstate{lowVoltage.IsBatteryOn()};

	// Ra: ukrotnienie załączania baterii jest jakąś fikcją...
	lowVoltage.SwitchBattery(State);

	// switching batteries does not require activation
	if (Notify != local)
	{
		SendCtrlToNext(VehicleCommand::batterySwitch, State ? 1 : 0, 1, Notify == unit ? control | permanent : control);
		SendCtrlToNext(VehicleCommand::batterySwitch, State ? 1 : 0, -1, Notify == unit ? control | permanent : control);
	}

	return lowVoltage.IsBatteryOn() != initialstate;
}

bool physics::Vehicle::CompartmentLightsSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	if (CompartmentLights.start_type == start_t::automatic)
	{
		// automatic lights ignore 'manual' state commands
		return false;
	}

	bool const initialstate{CompartmentLights.is_enabled};

	CompartmentLights.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::compartmentLightsSwitch, CompartmentLights.is_enabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return CompartmentLights.is_enabled != initialstate;
}

// water pump state toggle
bool physics::Vehicle::CompartmentLightsSwitchOff(bool State, range_t const Notify)
{
	using enum Coupling;

	if (CompartmentLights.start_type == start_t::automatic)
	{
		// automatic lights ignore 'manual' state commands
		return false;
	}

	bool const initialstate{CompartmentLights.is_disabled};

	CompartmentLights.is_disabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::compartmentLightsSwitchOff, CompartmentLights.is_disabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return CompartmentLights.is_disabled != initialstate;
}

// *************************************************************************************************
// Q: 20160713
// włączenie / wyłączenie obwodu głownego
// *************************************************************************************************
bool physics::Vehicle::MainSwitch(bool const State, range_t const Notify)
{
	using enum Coupling;

	bool const initialstate{lineBreaker.IsClosed() || diesel.startupRequested};

	MainSwitch_(State);

	if (Notify != range_t::local)
	{
		// pass the command to other vehicles
		// TBD: pass the requested state, or the actual state?
		SendCtrlToNext(VehicleCommand::mainSwitch, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return (lineBreaker.IsClosed() || diesel.startupRequested) != initialstate;
}

void physics::Vehicle::MainSwitch_(bool const State)
{
	if (false == State && (diesel.startupRequested || diesel.ignitionRequested))
	{
		// an engine being started runs only once the oil pressure is up: stopped before that, it doesn't start, and the pumps
		// the start has put on go off
		diesel.startupRequested = false;
		diesel.ignitionRequested = false;
		OilPump.is_active &= OilPump.is_enabled;
		WaterPump.is_active &= WaterPump.is_enabled;
		FuelPump.is_active &= FuelPump.is_enabled;
	}

	if (lineBreaker.IsClosed() == State || MainCtrlPosNo == 0)
	{
		// nothing to do
		return;
	}

	bool const initialstate{lineBreaker.IsClosed()};

	if (false == State || true == MainSwitchCheck())
	{

		if (true == State)
		{
			// switch on
			if (EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric)
			{
				// launch diesel engine startup procedure
				diesel.startupRequested = true;
			}
			else
			{
				// additional check, as vehicles without pantographs won't fail relay checks earlier
				lineBreaker.Close();
			}
		}
		else
		{
			lineBreaker.Open();
			// potentially knock out the pumps if their switch doesn't force them on
			WaterPump.is_active &= WaterPump.is_enabled;
			FuelPump.is_active &= FuelPump.is_enabled;
		}

		if (lineBreaker.IsClosed() != initialstate)
		{
			LastSwitchingTime = 0;
			Timer::subsystem.switching.note(Timer::switching_counter::mains, this, &TypeName, &Name);
		}
	}
}

namespace
{

// whether the master controller lets the line breaker close: a camshaft has to be at its position giving no power, and so has
// the controller where the line breaker closes only at no power
bool MainCtrlLetsMainSwitchClose(physics::Vehicle const &Vehicle)
{
	if (Vehicle.HasCamshaft)
		return Vehicle.IsMainCtrlActualNoPowerPos();
	if (Vehicle.lineBreaker.config.closesOnlyAtNoPower)
		return Vehicle.IsMainCtrlNoPowerPos();
	return true;
}

// the circuit of the coupled vehicle the couplings given connect to: the high voltage (with the heating) before 110 V before 24 V,
// nullptr for none of them
power_coupling const *ConnectedPowerCoupling(TCoupling const &Coupler, CouplingSet const Couplings)
{
	using enum Coupling;
	if (Couplings.HasAny(highVoltage | heating))
		return &Coupler.Connected->Couplers[Coupler.ConnectedNr].power_high;
	if (Couplings.HasAny(power110v))
		return &Coupler.Connected->Couplers[Coupler.ConnectedNr].power_110v;
	if (Couplings.HasAny(power24v))
		return &Coupler.Connected->Couplers[Coupler.ConnectedNr].power_24v;
	return nullptr;
}

} // namespace

bool physics::Vehicle::MainSwitchCheck() const
{
	using enum TEngineType;

	// prevent the switch from working if there's no power
	bool powerisavailable{Drive().MainsPowerAvailable(*this)};
	if (GensetSelected())
	{
		// on the genset of a dual-mode vehicle the line breaker closes only on a running one, whatever the pantographs give
		powerisavailable = Genset.is_active && Genset.voltage >= TractionSupplyMinVoltage();
	}

	return powerisavailable && (scndCtrlPos == 0 || EngineType == ElectricInductionMotor) && lineBreaker.IsInitialised() &&
	       (converter.IsOverloaded() == false || converter.config.overloadRelayOffWithLineBreaker) && true == protection.GroundHolds() && (true == protection.UndervoltageHolds() || lineBreaker.config.pantographsRequireIt) && true == protection.OvervoltageHolds() &&
	       LastSwitchingTime > CtrlDelay && MainCtrlLetsMainSwitchClose(*this) &&
	       false == DamageFlag.HasAll(VehicleDamage::derailed) && false == equipmentFaults.HasAll(EquipmentFault::differentialRelay) && false == EmergencyBrakeHoldsMainOff();
}

// *************************************************************************************************
// Q: 20160713
// włączenie / wyłączenie przetwornicy
// *************************************************************************************************
bool physics::Vehicle::ConverterSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	auto const initialstate{converter.IsAllowed()};

	converter.Switch(State);

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::converterSwitch, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return converter.IsAllowed() != initialstate;
}

bool physics::Vehicle::HeatingSwitch(bool const State, range_t const Notify)
{
	using enum Coupling;

	bool const initialstate{trainHeating.IsAllowed()};

	HeatingSwitch_(State);

	if (Notify != range_t::local)
	{
		// pass the command to other vehicles
		// TBD: pass the requested state, or the actual state?
		SendCtrlToNext(VehicleCommand::heatingSwitch, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return trainHeating.IsAllowed() != initialstate;
}

void physics::Vehicle::HeatingSwitch_(bool const State)
{

	// TBD, TODO: activation dependencies?
	trainHeating.Allow(State);
}

// the start request of the genset of a dual-mode vehicle; one which starts on its own ignores it, but passes it on to
// the cars behind, which may start theirs on request
bool physics::Vehicle::GensetSwitch(bool const State, range_t const Notify)
{
	using enum Coupling;
	auto const initialstate{Genset.is_enabled};

	if (Genset.start_type != start_t::automatic)
	{
		Genset.is_enabled = State;
	}

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::gensetSwitch, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return Genset.is_enabled != initialstate;
}

// the limit of the current from the line set to a value, 0 taking it off, in a vehicle fitted with one. the command of a
// scenery (LineCurrentLimit) takes it to all the locomotives driven together, which have one setting; no control of a cab
// gives it
void physics::Vehicle::SetLineCurrentLimit(double const Current)
{
	if (auto &limiter{inductionMotor.lineCurrentLimiter}; limiter.Fitted())
	{
		limiter.Set(Current);
	}
}

// the fuel in the tank of the genset of a dual-mode vehicle, as a scenery sets it (GensetFuel); false without a genset
// or without a tank. a genset which ran dry starts again once it's asked to anew
bool physics::Vehicle::GensetFuel(double const Litres)
{
	if (false == Genset.fitted() || false == Genset.has_tank())
	{
		return false;
	}
	Genset.fuel_level = std::clamp(Litres, 0.0, Genset.fuel_capacity);
	return true;
}

// the voltage of the vehicle's own source the traction selector picks: the catenary through the pantographs, or the
// genset of a dual-mode vehicle
double physics::Vehicle::TractionSourceVoltage() const
{
	return GensetSelected() ? Genset.voltage : pantographCircuit.SupplyVoltage();
}

// the voltage the traction circuit gets: from the vehicle's own source, or through the train's high voltage line
double physics::Vehicle::TractionSupplyVoltage() const
{
	return std::max(GetTrainsetHighVoltage(), TractionSourceVoltage());
}

// below it the undervoltage trip opens the line breaker
double physics::Vehicle::TractionSupplyMinVoltage() const
{
	return GensetSelected() ? 0.5 * Genset.voltage_nominal : EnginePowerSource.CollectorParameters.MinV;
}

// over it the overvoltage trip of an induction motor drive opens the line breaker
double physics::Vehicle::TractionSupplyTripVoltage() const
{
	return physics::TripVoltage(EnginePowerSource.TripVoltage, EnginePowerSource.CollectorParameters.MaxV);
}

// a multi-system vehicle set to the system of the voltage it gets, or to none on its genset, while its line breaker is open
void physics::Vehicle::selectSupplySystem()
{
	if (false == supplySystems.Fitted() || lineBreaker.IsClosed())
	{
		return;
	}
	if (GensetSelected())
	{
		leaveSupplySystem();
		return;
	}
	if (auto const picked{supplySystems.Pick(TractionSupplyVoltage())}; picked != physics::SupplySystems::none && picked != supplySystems.Active())
	{
		setSupplySystem(picked);
	}
}

void physics::Vehicle::setSupplySystem(int const system)
{
	auto const &collector{EnginePowerSource.CollectorParameters};
	setSupplyValues(supplySystems.Select(system, {collector.MinV, collector.MaxV, EnginePowerSource.TripVoltage, inductionMotor.motor, inductionMotor.converter, inductionMotor.traction, inductionMotor.braking, inductionMotor.lineCurrentLimiter.reserve}));
}

// the values of Power: and Engine: back, in a vehicle set to a system
void physics::Vehicle::leaveSupplySystem()
{
	if (supplySystems.Active() == physics::SupplySystems::none)
	{
		return;
	}
	setSupplyValues(*supplySystems.Base());
	supplySystems.Leave();
}

void physics::Vehicle::setSupplyValues(physics::SupplyValues const &values)
{
	auto &collector{EnginePowerSource.CollectorParameters};
	collector.MinV = values.minVoltage;
	collector.MaxV = values.maxVoltage;
	EnginePowerSource.MaxVoltage = values.maxVoltage;
	EnginePowerSource.TripVoltage = values.tripVoltage;
	inductionMotor.motor = values.motor;
	inductionMotor.converter = values.converter;
	inductionMotor.traction = values.traction;
	inductionMotor.braking = values.braking;
	inductionMotor.lineCurrentLimiter.reserve = values.currentReserve;
}

// the power the traction may take [kW, at the wheels]: the genset's share at its present revolutions on the genset,
// no limit otherwise
double physics::Vehicle::GensetTractionPowerLimit() const
{
	return GensetSelected() ? Genset.traction_power() : std::numeric_limits<double>::max();
}

// what is taken of the voltage of the genset beside the traction of its vehicle [kW]: the heating, and what the cars fed
// through the high voltage line take. by the current of the step before, so it's asked for before that is counted anew.
// nothing without GensetHeating, for a heating with a source of its own, or with the line fed by another vehicle at a higher
// voltage
double physics::Vehicle::GensetAuxiliaryPower() const
{
	if (false == Genset.feeds_heating || false == GensetSelected() || HeatingPowerSource.SourceType == TPowerSource::Generator || GetTrainsetHighVoltage() > Genset.voltage)
	{
		return 0.0;
	}
	// a heating fed straight from the pantographs takes from the wire, as the line does then. without the wire it takes
	// nothing, and what is counted is the line's
	auto const fromwire{HeatingPowerSource.SourceType == TPowerSource::CurrentCollector && pantographCircuit.SupplyVoltage() > 0.0};
	return fromwire ? 0.0 : 0.001 * Genset.voltage * std::max(0.0, TotalCurrent);
}

// the current the vehicle draws through its pantographs [A], if they touch the wire: the traction's (none while
// braking on the resistors) and the heating's. on the genset the genset feeds the traction circuit, so only a heating
// fed straight from the pantographs is left
double physics::Vehicle::CatenaryCurrent() const
{
	if (GensetSelected())
	{
		return HeatingPowerSource.SourceType == TPowerSource::CurrentCollector ? TotalCurrent : 0.0;
	}
	return (brakes.electrodynamic.on && ResistorsFlag ? 0 : std::abs(Itot) * IsVehicleEIMBrakingFactor()) + TotalCurrent;
}

// returns voltage of defined main engine power source
double physics::Vehicle::EnginePowerSourceVoltage() const
{

	if (EnginePowerSource.SourceType == TPowerSource::CurrentCollector)
		return TractionSupplyVoltage();
	if (EnginePowerSource.SourceType == TPowerSource::Accumulator)
		return lowVoltage.Voltage24v();
	return 0.0;
}

// whether the main circuit feeds what runs on it: the converter, a compressor, the heating, the motor and resistor
// blowers, the traction motors
bool physics::Vehicle::MainCircuitPowered() const
{
	if (false == lineBreaker.IsClosed())
	{
		return false;
	}
	if (false == lineBreaker.config.pantographsRequireIt || EnginePowerSource.SourceType != TPowerSource::CurrentCollector)
	{
		// the closed line breaker says it all: the undervoltage trip opens it without traction voltage, and an engine
		// which runs is its own supply
		return true;
	}
	// closed ahead of the pantographs the line breaker holds without the voltage, which the undervoltage trip isn't
	// there to vouch for
	return EnginePowerSourceVoltage() >= TractionSupplyMinVoltage();
}

bool physics::Vehicle::OperatePantographsValve(operation_t const State, range_t const Notify)
{

	if (EnginePowerSource.SourceType == TPowerSource::CurrentCollector && EnginePowerSource.CollectorParameters.CollectorsNo > 0)
	{

		auto &valve{pantographAir.valve};

		switch (State)
		{
		using enum operation_t;
		case none:
		{
			valve.is_enabled = false;
			valve.is_disabled = false;
			break;
		}
		case enable:
		{
			valve.is_enabled = true;
			valve.is_disabled = false;
			break;
		}
		case disable:
		{
			valve.is_enabled = false;
			valve.is_disabled = true;
			break;
		}
		case enable_on:
		{
			valve.is_enabled = true;
			break;
		}
		case enable_off:
		{
			valve.is_enabled = false;
			break;
		}
		case disable_on:
		{
			valve.is_disabled = true;
			break;
		}
		case disable_off:
		{
			valve.is_disabled = false;
			break;
		}
		}
	}

	if (Notify != range_t::local)
	{
		using enum Coupling;
		SendCtrlToNext(VehicleCommand::pantographsValve, static_cast<double>(State), CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return true;
}

bool physics::Vehicle::OperatePantographValve(VehicleEnd const End, operation_t const State, range_t const Notify)
{

	if (EnginePowerSource.SourceType == TPowerSource::CurrentCollector && EnginePowerSource.CollectorParameters.CollectorsNo > 0)
	{

		auto &valve{pantographs[End].valve};

		switch (State)
		{
		using enum operation_t;
		case none:
		{
			valve.is_enabled = false;
			valve.is_disabled = false;
			break;
		}
		case enable:
		{
			valve.is_enabled = true;
			valve.is_disabled = false;
			break;
		}
		case disable:
		{
			valve.is_enabled = false;
			valve.is_disabled = true;
			break;
		}
		case enable_on:
		{
			valve.is_enabled = true;
			break;
		}
		case enable_off:
		{
			valve.is_enabled = false;
			break;
		}
		case disable_on:
		{
			valve.is_disabled = true;
			break;
		}
		case disable_off:
		{
			valve.is_disabled = false;
			break;
		}
		}
	}

	if (Notify != range_t::local)
	{
		using enum Coupling;
		SendCtrlToNext(VehicleCommand::pantographValve,
		               // HACK: pack the state, pantograph index and sender cab into 8-bit value
		               // with high bit storing front/rear pantograph, and 7th bit storing sender cab
		               static_cast<double>(0x80 * (End == VehicleEnd::front ? 0 : 1) + 0x40 * (CabActive != -1 ? 1 : 0) + static_cast<int>(State)), CabActive,
		               Notify == range_t::unit ? control | permanent : control);
	}

	return true;
}

bool physics::Vehicle::DropAllPantographs(bool const State, range_t const Notify)
{
	using enum Coupling;

	auto const initialstate{pantographCircuit.AllDown()};

	pantographCircuit.SetAllDown(State);

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::pantographsAllDown, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return State != initialstate;
}

// *************************************************************************************************
// Q: 20160709
// Funkcja zwracajaca napiecie dla calego skladu, przydatna dla EZT
// *************************************************************************************************
double physics::Vehicle::GetTrainsetVoltage(CouplingSet const couplings) const
{ // ABu: funkcja zwracajaca napiecie dla calego skladu, przydatna dla EZT
	// TBD, GE#635: call once per vehicle update, return cached results?
	ByEnd<double> voltages{0.0, 0.0};
	for (auto const end : VehicleEnds)
	{
		if (Couplers[end].Connected == nullptr)
		{
			continue;
		}
		auto const &thiscoupler{Couplers[end]};
		if (auto const fullcoupling{thiscoupler.CouplingFlag | (thiscoupler.CouplingFlag.HasAll(thiscoupler.PowerCoupling) ? thiscoupler.PowerFlag : CouplingSet{})}; false == fullcoupling.HasAny(couplings))
		{
			continue;
		}
		auto const *connectedpowercoupling = ConnectedPowerCoupling(thiscoupler, couplings);
		if (connectedpowercoupling != nullptr && connectedpowercoupling->is_live)
		{
			voltages[end] = connectedpowercoupling->voltage;
		}
	}
	return std::max(voltages[VehicleEnd::front], voltages[VehicleEnd::rear]);
}

double physics::Vehicle::GetTrainsetHighVoltage() const
{

	return std::max(GetTrainsetVoltage(Coupling::highVoltage), trainHeating.IsAllowed() ? GetTrainsetVoltage(Coupling::heating) : 0.0);
}

int physics::Vehicle::clampDimmerPosition(int const Position) const
{
	if (dimPositions.empty())
	{
		return 0;
	}
	return std::clamp(Position, 0, static_cast<int>(dimPositions.size()) - 1);
}

physics::Vehicle::dimPosition physics::Vehicle::currentDimPosition() const
{
	if (modernDimmerPosition < 0 || modernDimmerPosition >= static_cast<int>(dimPositions.size()))
	{
		return {};
	}
	return dimPositions[modernDimmerPosition];
}

bool physics::Vehicle::stepDimmerPosition(int const Step)
{
	if (dimPositions.empty())
	{
		return false;
	}
	auto const last{static_cast<int>(dimPositions.size()) - 1};
	auto const current{clampDimmerPosition(modernDimmerPosition)};
	auto next{current + Step};
	if (next < 0 || next > last)
	{
		if (false == modernDimmerCanCycle)
		{
			next = current;
		}
		else
		{
			next = (next < 0 ? last : 0);
		}
	}
	if (next == modernDimmerPosition)
	{
		return false;
	}
	modernDimmerPosition = next;
	return true;
}

std::optional<lights_preset_cablight> physics::Vehicle::LightsPresetCabLight(int const Position) const
{
	if (Position < 1 || Position > static_cast<int>(LightsCabLight.size()))
	{
		return std::nullopt;
	}
	auto const flags{LightsCabLight[Position - 1]};
	if (flags < 0)
	{
		return std::nullopt;
	}
	return lights_preset_cablight{(flags & lights_preset_cablight::light_on) != 0, (flags & lights_preset_cablight::light_dimmed) != 0};
}
