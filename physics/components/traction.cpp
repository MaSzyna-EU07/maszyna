/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the traction motors and their forces for each kind of drive, the relays, the fuses, the dynamic brake

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "simulation/simulation.h"
#include "utilities/utilities.h"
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
#include "physics/components/inverterfrequency.h"


double TableInterpolation(std::map<double, double> &Map, double Parameter)
{
	if (Map.empty())
		return 0.0;
	if (Map.size() == 1)
		return Map.begin()->second;

	auto lower = Map.lower_bound(Parameter);
	auto upper = lower;

	if (lower != Map.begin())
		lower--;
	else
		upper++;

	if (upper == Map.end())
	{
		lower--;
		upper--;
	}
	double ratio = (upper->second - lower->second) / (upper->first - lower->first);
	return lower->second + (Parameter - lower->first) * ratio;
}

// *************************************************************************************************
// Q: 20160716
// Obliczanie natężenie prądu w silnikach
// *************************************************************************************************
double physics::Vehicle::Current(double n, double U)
{
	// wazna funkcja - liczy prad plynacy przez silniki polaczone szeregowo lub rownolegle
	// w zaleznosci od polozenia nastawnikow MainCtrl i ScndCtrl oraz predkosci obrotowej n
	// a takze wywala bezpiecznik nadmiarowy gdy za duzy prad lub za male napiecie
	// jest takze mozliwosc uszkodzenia silnika wskutek nietypowych parametrow

	double R;
	double MotorCurrent;
	double Mn; // przujmuje int, ale dla poprawnosci obliczeń
	double Bn;

	UpdateSeriesMotorDynamicBrakeFlag();

	ResistorsFlag = RList[MainCtrlActualPos].R > 0.01; // and (!DelayCtrlFlag)
	ResistorsFlag = ResistorsFlag || (brakes.electrodynamic.on == true && brakes.electrodynamic.type == dbrake_automatic);

	if (trainType == train_type::et22 && delayCtrlFlag && MainCtrlActualPos > 1)
		Bn = 1.0 - 1.0 / RList[MainCtrlActualPos].Bn;
	else
		Bn = 1; // to jest wykonywane dla EU07

	R = RList[MainCtrlActualPos].R * Bn + CircuitRes;

	if (trainType != train_type::emu || imin != IminLo || false == ScndS)
	{
		// yBARC - boczniki na szeregu poprawnie
		Mn = RList[MainCtrlActualPos].Mn; // to jest wykonywane dla EU07
	}
	else
	{
		Mn = RList[MainCtrlActualPos].Mn * RList[MainCtrlActualPos].Bn;
		if (RList[MainCtrlActualPos].Bn > 1)
		{
			R = CircuitRes;
		}
	}

	if (brakes.electrodynamic.on && !FuseFlag && brakes.electrodynamic.type == dbrake_automatic && lowVoltage.Is110vAvailable() && lineBreaker.IsClosed()) // hamowanie EP09   //TUHEX
	{
		// two motors excited apart, in series on the resistor: of MotorParamTable, DynBrakeRes and the TUHEX_ keys of the vehicle
		MotorCurrent = -std::max(motor_param(0).fi * (Vadd / (Vadd + motor_param(0).Isat) - motor_param(0).fi0), 0.) * n * 2.0 / brakes.electrodynamic.resistance;
	}
	else if (RList[MainCtrlActualPos].Bn == 0 || false == lineContactors.IsClosed())
	{
		// wylaczone
		MotorCurrent = 0;
	}
	else
	{ // wlaczone...
		MotorCurrent = SeriesMotorCurrent(n, U, R, Mn);
	}

	if (brakes.electrodynamic.type == dbrake_switch && (brakes.cylinderPressure > 2.0 || brakePipe.Pressure() < 3.6))
	{
		Im = 0;
		Itot = 0;
	}
	else
		Im = MotorCurrent;

	EnginePower = abs(Itot) * (1 + RList[MainCtrlActualPos].Mn) * abs(U) / 1000.0;

	MotorFailuresCheck(n);

	return Im;
}

// the automatic dynamic brake of the series motors (EP09, the units) on or off, and the distributor told of it
void physics::Vehicle::UpdateSeriesMotorDynamicBrakeFlag()
{
	// i dzialanie hamulca ED w EP09
	if (brakes.electrodynamic.type == dbrake_automatic && trainType != train_type::emu)
	{
		if ((brakes.distributor->GetEDBCP() < 0.25 && Vadd < 1) || brakes.cylinderPressure > 2.1)
			brakes.electrodynamic.on = false;
		else if (brakes.cylinderPressure > 0.25 && brakes.distributor->GetEDBCP() > 0.25)
			brakes.electrodynamic.on = true;
		brakes.electrodynamic.on = brakes.electrodynamic.on && lowVoltage.Is110vAvailable();
	}
	if (brakes.electrodynamic.type == dbrake_automatic && trainType == train_type::emu)
	{
		brakes.electrodynamic.on = lowVoltage.Is110vAvailable() && (TUHEX_Active || Vadd > TUHEX_MinIw) && brakes.electrodynamic.emuWorking;
	}

	// wylacznik cisnieniowy yBARC - to jest chyba niepotrzebne tutaj   Q: no to usuwam...

	if (brakes.electrodynamic.on)
	{
		brakes.distributor->SetED(abs(Im / 350)); // hamulec ED na EP09 dziala az do zatrzymania lokomotywy
	}
	else
	{
		brakes.distributor->SetED(0);
	}
}

// the current of the series motors connected, at the revolutions n and the voltage U, through the resistance R of
// Mn motors in series
double physics::Vehicle::SeriesMotorCurrent(double const n, double const U, double const R, double const Mn) const
{
	double MotorCurrent{0.0};
	double Rz;
	int SP = ScndCtrlActualPos;

	if (ScndCtrlActualPos < 255) // tak smiesznie bede wylaczal
	{
		if (ScndInMain && RList[MainCtrlActualPos].ScndAct != 255)
		{
			SP = RList[MainCtrlActualPos].ScndAct;
		}

		Rz = Mn * windingRes + R;

		if (brakes.electrodynamic.on) // hamowanie
		{
			// the Pascal original braked on the starting resistors with MotorCurrent = -fi * n / Rz unless the brake was
			// automatic, next to a disabled variant taking the driving current at U = 0 and Isf = Isat:
			// (U - Isf * Rz - Mn * fi * n + sqrt(Delta)) / (2 * Rz), with Delta = (Isf * Rz + Mn * fi * n - U)^2 + 4 * U * Isf * Rz
			// only the ET42's switched brake brakes on the starting resistors, otherwise the current is cut off (0)
			if (brakes.electrodynamic.type == dbrake_switch && trainType == train_type::et42)
			{ // z Megapacka
				Rz = windingRes + R;
				MotorCurrent = -motor_param(SP).fi * n / Rz; //{hamowanie silnikiem na oporach rozruchowych}
			}
		}
		else
		{
			MotorCurrent = SeriesMotorDrivingCurrent(n, U, Rz, Mn, SP);
		} // else DBF

	} // 255
	else
		MotorCurrent = 0;
	return MotorCurrent;
}

// the current of the series motors driving, at the revolutions n, the voltage U and the resistance Rz of Mn motors in
// series, by the motor parameters of the shunt field SP
double physics::Vehicle::SeriesMotorDrivingCurrent(double const n, double const U, double const Rz, double const Mn, int const SP) const
{
	double MotorCurrent;
	double Delta;
	double Isf;
	double U1; // napiecie z korekta
	U1 = U + Mn * n * motor_param(SP).fi0 * motor_param(SP).fi;
	Isf = Sign(U1) * motor_param(SP).Isat;
	Delta = square(Isf * Rz + Mn * motor_param(SP).fi * n - U1) + 4.0 * U1 * Isf * Rz;
	if (MainCircuitPowered())
	{
		if (U > 0)
			MotorCurrent = (U1 - Isf * Rz - Mn * motor_param(SP).fi * n + std::sqrt(Delta)) / (2.0 * Rz);
		else
			MotorCurrent = (U1 - Isf * Rz - Mn * motor_param(SP).fi * n - std::sqrt(Delta)) / (2.0 * Rz);
	}
	else
		MotorCurrent = 0;
	return MotorCurrent;
}

// the line breaker opened, and the motors damaged, by too high revolutions or current
void physics::Vehicle::MotorFailuresCheck(double const n)
{
	double MotorCurrent;
	// awarie
	MotorCurrent = abs(Im); // zmienna pomocnicza

	if (MotorCurrent > 0)
	{
		if (FuzzyLogic(abs(n), nmax * 1.1, p_elengproblem) && MainSwitch(false))
			eventFlag = true; /*zbyt duze obroty - wywalanie wskutek ognia okreznego*/
		if (DamageFlag.HasAll(VehicleDamage::engine) && FuzzyLogic(MotorCurrent, (double)imaxLo / 10.0, p_elengproblem) && MainSwitch(false))
			eventFlag = true; /*uszkodzony silnik (uplywy)*/
		/*       or FuzzyLogic(Abs(U/Mn),2*NominalVoltage,1)) then */ /*poprawic potem*/
		if ((FuzzyLogic(abs(Im), Imax * 2, p_elengproblem) || FuzzyLogic(abs(n), nmax * 1.11, p_elengproblem)) && DamageFlag.Set(VehicleDamage::engine))
			eventFlag = true;
		/*! dorobic grzanie oporow rozruchowych i silnika*/
	}
}

// rozruch wysoki (true) albo niski (false)
bool physics::Vehicle::CurrentSwitch(bool const State)
{
	// TBD, GE#667: split off shunt mode toggle into a separate command? It doesn't make much sense to have these two together like that
	// the diesels with a shunt mode have no motor overload relay threshold to switch, the switch sets their shunt mode alone.
	// MaxCurrentSwitch() takes any change of the setting, so asked first it took the first move of the switch (eu07/maszyna#497)
	if (true == ShuntModeAllow && (EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric))
	{
		// dla 2Ls150 przed ustawieniem kierunku, for SM42/SP42 at the controller's zero position
		if (EngineType == TEngineType::DieselEngine ? DirActive != 0 : false == IsMainCtrlNoPowerPos())
		{
			return false;
		}
		ShuntMode = State;
		return true;
	}

	if (MaxCurrentSwitch(State))
	{
		if (trainType != train_type::emu)
		{
			MinCurrentSwitch(State);
		}
		return true;
	}

	return false;
};

bool physics::Vehicle::IsMotorOverloadRelayHighThresholdOn() const
{

	return imaxHi > imaxLo && Imax > imaxLo;
}

double physics::Vehicle::ShowEngineRotation(int VehN) const
{ // Zwraca wartość prędkości obrotowej silnika wybranego pojazdu. Do 3 pojazdów (3×SN61).
	using enum Coupling;
	int b;
	switch (VehN)
	{ // numer obrotomierza
	case 1:
		return std::abs(enrot);
	case 2:
		for (b = 0; b <= 1; ++b)
			if (Couplers[b].CouplingFlag.HasAll(control) && Couplers[b].Connected->Power > 0.01)
				return fabs(Couplers[b].Connected->enrot);
		break;
	case 3: // to nie uwzględnia ewentualnego odwrócenia pojazdu w środku
		for (b = 0; b <= 1; ++b)
			if (Couplers[b].CouplingFlag.HasAll(control) && Couplers[b].Connected->Power > 0.01 && Couplers[b].Connected->Couplers[b].CouplingFlag.HasAll(control) && Couplers[b].Connected->Couplers[b].Connected->Power > 0.01)
				return fabs(Couplers[b].Connected->Couplers[b].Connected->enrot);
		break;
	default:
		break;
	}
	return 0.0;
};

namespace
{

// a blower started by the speed of the vehicle runs on for its sustain time once the vehicle stands without current in
// its motors. Returns whether the blower is to be off
bool blowerIsDisabled(physics::cooling_fan &blower, bool const start, bool const stop, double const timestep)
{
	auto disable = blower.is_disabled;
	if (blower.min_start_velocity >= 0)
	{
		if (stop)
		{
			blower.stop_timer += static_cast<float>(timestep);
			if (blower.stop_timer > blower.sustain_time)
			{
				disable = true;
			}
		}
		else if (start)
		{
			blower.stop_timer = 0;
		}
		else
		{
			disable |= !blower.is_active;
		}
	}
	return disable;
}

// the revolutions of the fan follow those it works at, given the revolutions of the engine
void updateFanRevolutions(physics::cooling_fan &fan, double const enrot, double const timestep)
{
	// the revolutions of a working fan: a fraction of the engine revolutions, or a fixed speed given as a negative number
	auto const activerevolutions{(fan.speed > 0.f ? fan.speed * static_cast<float>(enrot) * 60 : fan.speed * -1)};
	auto const revolutionstarget{(fan.is_active ? activerevolutions : 0.f)};

	if (std::abs(fan.revolutions - revolutionstarget) < 0.01f)
	{
		fan.revolutions = revolutionstarget;
		return;
	}
	if (revolutionstarget > 0.f)
	{
		auto const speedincreasecap{std::max(50.f, fan.speed * 0.05f * -1)}; // 5% of fixed revolution speed, or 50
		fan.revolutions += static_cast<float>(std::clamp(revolutionstarget - fan.revolutions, speedincreasecap * -2, speedincreasecap) * timestep);
	}
	else
	{
		fan.revolutions *= static_cast<float>(std::max(0.0, 1.0 - timestep));
	}
}

} // namespace

void physics::Vehicle::MotorBlowersCheck(double const Timestep)
{
	// activation check
	for (auto &blower : MotorBlowers)
	{
		auto const start{(Vel >= blower.min_start_velocity && std::abs(Im) > 0.5)};
		auto const stop{(Vel < 0.5 && std::abs(Im) < 0.5)};
		auto const disable{blowerIsDisabled(blower, start, stop, Timestep)};
		blower.is_active =
		    // GE#611: bind properly power source when ld is in place
		    MotorBlowerPowerIsAvailable(blower) // power source
		    // breaker condition disabled until it's implemented in the class data
		    //         && ( true == blower.breaker )
		    && false == disable &&
		    (true == blower.is_active || (blower.stop_timer == 0.f // HACK: will be true for blower with exceeded start_velocity, and for one without start_velocity
		                                  && (blower.start_type == start_t::manual ? blower.is_enabled : true)));
	}
	// update
	for (auto &fan : MotorBlowers)
	{
		updateFanRevolutions(fan, enrot, Timestep);
	}
}

bool physics::Vehicle::MotorBlowerPowerIsAvailable(cooling_fan const &Blower) const
{
	switch (Blower.start_type)
	{
	case start_t::battery:
		return lowVoltage.Is24vAvailable();
	case start_t::converter:
		return lowVoltage.Is110vAvailable();
	default:
		return MainCircuitPowered();
	}
}

double physics::Vehicle::ShowCurrent(int AmpN) const
{ // Odczyt poboru prądu na podanym amperomierzu
	return Drive().ShowCurrent(*this, AmpN);
};

bool physics::Vehicle::MotorBlowersSwitch(bool State, VehicleEnd const Side, range_t const Notify)
{
	using enum Coupling;

	auto &fan{MotorBlowers[Side]};

	if (fan.start_type != start_t::manual && fan.start_type != start_t::manualwithautofallback)
	{
		// automatic device ignores 'manual' state commands
		return false;
	}

	bool const initialstate{fan.is_enabled};

	fan.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(Side == VehicleEnd::front ? VehicleCommand::motorBlowersFrontSwitch : VehicleCommand::motorBlowersRearSwitch, fan.is_enabled ? 1 : 0, CabActive,
		               Notify == range_t::unit ? control | permanent : control);
	}

	return fan.is_enabled != initialstate;
}

bool physics::Vehicle::MotorBlowersSwitchOff(bool State, VehicleEnd const Side, range_t const Notify)
{
	using enum Coupling;

	auto &fan{MotorBlowers[Side]};

	if (fan.start_type != start_t::manual && fan.start_type != start_t::manualwithautofallback)
	{
		// automatic device ignores 'manual' state commands
		return false;
	}

	bool const initialstate{fan.is_disabled};

	fan.is_disabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(Side == VehicleEnd::front ? VehicleCommand::motorBlowersFrontSwitchOff : VehicleCommand::motorBlowersRearSwitchOff, fan.is_disabled ? 1 : 0, CabActive,
		               Notify == range_t::unit ? control | permanent : control);
	}

	return fan.is_disabled != initialstate;
}

// the traction selector of a dual-mode vehicle: moves only with the line breaker open, and only where a genset is
bool physics::Vehicle::TractionModeSwitch(traction_mode const Mode, range_t const Notify)
{
	using enum Coupling;
	auto const initialstate{tractionModeSetting};
	// refused with the line breaker closed, and then not passed on either, so the train stays on one source
	auto const accepted{false == lineBreaker.IsClosed()};

	if (Genset.fitted() && accepted)
	{
		tractionModeSetting = Mode;
	}

	if (Notify != range_t::local && accepted)
	{
		SendCtrlToNext(VehicleCommand::tractionMode, Mode == traction_mode::genset ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return tractionModeSetting != initialstate;
}

// *************************************************************************************************
// zwiększenie nastawy nastawnika hamulca elektrodynamicznego (DynamicBrakeCtrl)
// uzywane gdy SplitEDPneumaticBrake = true
// *************************************************************************************************
bool physics::Vehicle::IncDynamicBrakeLevel(float const CtrlSpeed)
{
	if (false == brakes.electrodynamic.splitFromPneumatic)
		return false;
	if (brakes.electrodynamic.controllerPositions < 1)
		return false;
	if (brakes.electrodynamic.controllerPosition < 1.0)
	{
		brakes.electrodynamic.controllerPosition = std::min(1.0, brakes.electrodynamic.controllerPosition + (double)CtrlSpeed / (double)brakes.electrodynamic.controllerPositions);
		return true;
	}
	return false;
}

// *************************************************************************************************
// zmniejszenie nastawy nastawnika hamulca elektrodynamicznego (DynamicBrakeCtrl)
// *************************************************************************************************
bool physics::Vehicle::DecDynamicBrakeLevel(float const CtrlSpeed)
{
	if (false == brakes.electrodynamic.splitFromPneumatic)
		return false;
	if (brakes.electrodynamic.controllerPositions < 1)
		return false;
	if (brakes.electrodynamic.controllerPosition > 0.0)
	{
		brakes.electrodynamic.controllerPosition = std::max(0.0, brakes.electrodynamic.controllerPosition - (double)CtrlSpeed / (double)brakes.electrodynamic.controllerPositions);
		return true;
	}
	return false;
}

// *************************************************************************************************
// bezposrednie ustawienie nastawnika hamulca elektrodynamicznego (DynamicBrakeCtrl)
// *************************************************************************************************
bool physics::Vehicle::DynamicBrakeLevelSet(double Position)
{
	if (false == brakes.electrodynamic.splitFromPneumatic)
		return false;
	brakes.electrodynamic.controllerPosition = std::clamp(Position, 0.0, 1.0);
	return true;
}

// *************************************************************************************************
// odczyt nastawy nastawnika hamulca elektrodynamicznego (DynamicBrakeCtrl)
// zwraca 0 jezeli SplitEDPneumaticBrake nie jest aktywne (dla zachowania starej logiki)
// *************************************************************************************************
double physics::Vehicle::DynamicBrakeRatio(void) const
{
	if (false == brakes.electrodynamic.splitFromPneumatic)
		return 0.0;
	return std::clamp(brakes.electrodynamic.controllerPosition, 0.0, 1.0);
}

// *************************************************************************************************
// czy hamulec ED jest aktualnie dostepny w oknie predkosci Vh0..Vh1
// *************************************************************************************************
bool physics::Vehicle::DynamicBrakeAvailable(void) const
{
	double const vh0{inductionMotor.braking.offSpeed};
	if (double const vh1{inductionMotor.braking.fullSpeed}; vh1 <= 0.001)
	{
		// brak zdefiniowanej strefy - ED dziala zawsze
		return true;
	}
	// strefa wylaczenia jest definiowana przez Vh0 (minimum); powyzej Vh0 ED dziala
	return Vel >= vh0;
}

// *************************************************************************************************
// Q: 20160713
// reczne przelaczanie hamulca elektrodynamicznego
// *************************************************************************************************
bool physics::Vehicle::DynamicBrakeSwitch(bool Switch)
{
	bool DBS;

	if (brakes.electrodynamic.type == dbrake_switch && IsMainCtrlNoPowerPos())
	{
		brakes.electrodynamic.on = Switch;
		DBS = true;
		for (auto &thiscoupler : Couplers)
			if (thiscoupler.CouplingFlag.HasAll(Coupling::control))
				thiscoupler.Connected->brakes.electrodynamic.on = Switch;
	}
	else
		DBS = false;

	return DBS;
}

// *************************************************************************************************
// Q: 20160714
// oblicza sile trakcyjna lokomotywy (dla elektrowozu tez calkowity prad)
// *************************************************************************************************
double physics::Vehicle::TractionForce(double dt)
{
	ft = 0;
	double dtrans{0.0};
	double dmoment{0.0};
	auto const revolutions{UpdateEngineRevolutions(dt, dtrans, dmoment)};

	eAngleValue += enrot * dt;
	if (eAngleValue > std::numbers::pi * 2.0)
		eAngleValue = std::fmod(eAngleValue, std::numbers::pi * 2.0);
	// hunter-091012: przeniesione z if DirActive<>0 (zeby po zejsciu z kierunku dalej spadala predkosc wentylatorow)
	// wentylatory rozruchowe
	// TBD, GE#667: move this to update, it doesn't exactly have much to do with traction
	auto const &drive{Drive()};
	drive.UpdateVentilators(*this, dt);
	auto const PosRatio{drive.UpdateEnginePower(*this)};
	VoltageRelaysCheck();

	drive.BeforeTractionForce(*this, dt);
	if (DirActive != 0)
	{
		drive.UpdateTractionForce(*this, DriveStep{dt, PosRatio, revolutions, dmoment, dtrans});
	}
	drive.AfterTractionForce(*this);

	return ft;
}

// the starting resistors' blowers, and the diesels' radiator fans
void physics::Vehicle::UpdateVentilators(double dt)
{
	Drive().UpdateVentilators(*this, dt);
}

// the starting resistors' blowers of the series motors with the line breaker closed, worked by hand or by the current
void physics::Vehicle::UpdateResistorBlowers(double dt)
{
	switch (RVentType)
	{

	case 1:
	{ // manual
		if (true == rventForceOn || (DirActive != 0 && RList[MainCtrlActualPos].R > RVentCutOff))
		{
			RventRot += (RVentnmax - RventRot) * RVentSpeed * dt;
		}
		else
		{
			RventRot *= std::max(0.0, 1.0 - RVentSpeed * dt);
		}
		break;
	}

	case 2:
	{ // automatic
		auto const motorcurrent{std::min<double>(imaxHi, std::abs(Im))};
		if (std::abs(Itot) > RVentMinI && RList[MainCtrlActualPos].R > RVentCutOff)
		{

			RventRot += (RVentnmax * std::min(1.0, motorcurrent / nPoweredAxles / RVentMinI) * motorcurrent / imaxLo - RventRot) * RVentSpeed * dt;
		}
		else if (brakes.electrodynamic.type == dbrake_automatic && true == brakes.electrodynamic.on)
		{
			RventRot += (RVentnmax * motorcurrent / imaxLo - RventRot) * RVentSpeed * dt;
		}
		else if (rventForceOn)
		{
			RventRot += (RVentnmax - RventRot) * RVentSpeed * dt;
		}
		else
		{
			RventRot *= std::max(0.0, 1.0 - RVentSpeed * dt);
		}
		break;
	}

	default:
	{
		break;
	}
	} // rventtype
}

// the power of a dumb or diesel engine; returns the ratio of the power a dumb engine is set to
double physics::Vehicle::UpdateEnginePower()
{
	return Drive().UpdateEnginePower(*this);
}

// the line breaker opened by a voltage out of the motors' range, and the line contactors of a diesel-electric
void physics::Vehicle::VoltageRelaysCheck()
{
	selectSupplySystem();
	Drive().CheckVoltageRelays(*this);
}

void physics::Vehicle::DumbTractionForce(double const PosRatio)
{
	if (lineBreaker.IsClosed() && CabActive != 0)
	{
		if (Vel > 0.1)
		{
			ft = std::min(1000.0 * Power / std::abs(travelSpeed), Ftmax) * PosRatio;
		}
		else
		{
			ft = Ftmax * PosRatio;
		}
		ft = ft * DirAbsolute;
	}
	else
	{
		ft = 0;
	}
}

void physics::Vehicle::WheelsDrivenTractionForce(double dt)
{
	if (EnginePowerSource.SourceType == TPowerSource::InternalSource && EnginePowerSource.PowerType == TPowerType::BioPower)
		ft = Sign(sin(eAngleValue)) * PulseForce * Transmision.Ratio;
	PulseForceTimer = PulseForceTimer + dt;
	if (PulseForceTimer > CtrlDelay)
	{
		PulseForce = 0;
		if (PulseForceCount > 0)
			PulseForceCount--;
	}
	EnginePower = ft * (1.0 + Vel);
}

void physics::Vehicle::SeriesMotorTractionForce(double dt)
{
	//        enrot:=Transmision.Ratio*nrot;
	// yB: szereg dwoch sekcji w ET42
	if (trainType == train_type::et42 && Imax == imaxHi)
		EngineVoltage = EngineVoltage / 2.0;
	motorMoment = Momentum(Current(enrot, EngineVoltage)); // oblicza tez prad p/slinik

	if (trainType == train_type::et42)
	{
		if (Imax == imaxHi)
			EngineVoltage = EngineVoltage * 2;
		if (brakes.electrodynamic.on && abs(Im) > 300) // przeiesione do physics.cpp
			FuseOff();
	}
	if (brakes.electrodynamic.type == dbrake_automatic && brakes.electrodynamic.on)
	{
		SeriesMotorDynamicBrake(dt);
	}

	if (trainType == train_type::et22 && delayCtrlFlag) // szarpanie przy zmianie układu w byku
		motorMoment = motorMoment * RList[MainCtrlActualPos].Bn / (RList[MainCtrlActualPos].Bn + 1); // zrobione w momencie, żeby nie dawac elektryki w przeliczaniu sił

	if (abs(Im) > Imax)
		Vhyp += dt; //*(abs(Im) / Imax - 0.9) * 10; // zwieksz czas oddzialywania na PN
	else
		Vhyp = 0;
	if (Vhyp > CtrlDelay / 2) // jesli czas oddzialywania przekroczony
		FuseOff(); // wywalanie bezpiecznika z powodu przetezenia silnikow

	if ((brakes.electrodynamic.type == dbrake_automatic || brakes.electrodynamic.type == dbrake_switch) && brakes.electrodynamic.on)
		Itot = Im * 2; // 2x2 silniki w EP09
	else if (trainType == train_type::emu && imin == IminLo && ScndS) // yBARC - boczniki na szeregu poprawnie
		Itot = Im;
	else
		Itot = Im * RList[MainCtrlActualPos].Bn; // prad silnika * ilosc galezi
	Mw = motorMoment * Transmision.Ratio * Transmision.Efficiency;
	Fw = Mw * 2.0 / wheelDiameter;
	ft = Fw * nPoweredAxles; // sila trakcyjna
}

// the automatic dynamic brake of the series motors: the excitation current, by the stages of the ep brake (TUHEX)
void physics::Vehicle::SeriesMotorDynamicBrake(double dt)
{
	if (TUHEX_Stages > 0) // hamowanie wielostopniowe, nadpisuje wartości domyślne
	{
		if (Vel > 100)
			TUHEX_StageActual = std::min(TUHEX_StageActual, 1);
		switch (TUHEX_StageActual)
		{
		case 1:
			TUHEX_Sum = TUHEX_Sum1;
			brakes.electrodynamic.resistance = brakes.electrodynamic.resistance1;
			break;
		case 2:
			TUHEX_Sum = TUHEX_Sum2;
			brakes.electrodynamic.resistance = brakes.electrodynamic.resistance1;
			break;
		case 3:
			TUHEX_Sum = TUHEX_Sum3;
			if (Vadd > 0.99 * TUHEX_MaxIw && brakes.electrodynamic.resistance == brakes.electrodynamic.resistance1)
				TUHEX_ResChange = true;
			if (TUHEX_ResChange && Vadd < 0.5 * TUHEX_MaxIw)
			{
				TUHEX_ResChange = false;
				brakes.electrodynamic.resistance = brakes.electrodynamic.resistance2;
			}
			break;
		default:
			brakes.electrodynamic.resistance = brakes.electrodynamic.resistance1;
			TUHEX_Sum = 0;
			break;
		}
	}
	if (Vadd + abs(Im) > TUHEX_Sum + TUHEX_Diff || brakes.distributor->GetEDBCP() < 0.25 || TUHEX_ResChange || (TUHEX_StageActual == 0 && TUHEX_Stages > 0))
	{
		Vadd -= 500.0 * dt;
		if (Vadd < TUHEX_MinIw)
		{
			Vadd = 0;
			brakes.electrodynamic.on = false;
		}
	}
	else if (brakes.electrodynamic.on && Vadd + abs(Im) < TUHEX_Sum - TUHEX_Diff)
	{
		Vadd += 70.0 * dt;
		Vadd = std::min(std::max(Vadd, TUHEX_MinIw), TUHEX_MaxIw);
	}
	if (Vadd > 0)
		motorMoment = MomentumF(Im, Vadd, 0);
}

// the shunt field relays of a diesel-electric, each kind its own conditions on the current, the speed or the
// power (tmp, the power the engine gives)
void physics::Vehicle::ShuntFieldRelaysCheck(double const tmpV, double const PosRatio, double const tmp, double const dt)
{
	auto const shuntfieldstate{scndCtrlPos};

	switch (RelayType)
	{

	case 0:
	{

		if (scndCtrlPos < scndCtrlPosNo && Im <= MPTRelay[scndCtrlPos].Iup * PosRatio)
		{
			++scndCtrlPos;
		}
		if (scndCtrlPos > 0 && Im >= MPTRelay[scndCtrlPos].Idown * PosRatio)
		{
			--scndCtrlPos;
		}
		break;
	}
	case 1:
	{
		if (shuntResistanceRelay.Enabled())
		{
			// with ShuntResistanceOn the relays of type 4: an older build, without it, shunts by the speed
			shuntFieldRelaysType4(dt);
			break;
		}
		if (shuntRelay.config.currentBlock > 0.0)
		{
			// with the current relay of ShuntCurrentBlock the relays of type 3: an older build, without it, shunts by the speed
			ShuntFieldRelaysType3(tmpV, dt);
			break;
		}
		if (scndCtrlPos < scndCtrlPosNo && MPTRelay[scndCtrlPos].Iup < Vel)
		{
			++scndCtrlPos;
		}
		if (scndCtrlPos > 0 && MPTRelay[scndCtrlPos].Idown > Vel)
		{
			--scndCtrlPos;
		}
		break;
	}
	case 2:
	{

		ShuntFieldRelaysType2(tmp);
		break;
	}
	case 3:
	{
		// without the current relay of ShuntCurrentBlock, nothing, as before the relays of type 3
		if (shuntRelay.config.currentBlock > 0.0)
		{
			ShuntFieldRelaysType3(tmpV, dt);
		}
		break;
	}
	case 4:
	{
		// without ShuntResistanceOn none, as before the relays of type 4
		if (shuntResistanceRelay.Enabled())
		{
			shuntFieldRelaysType4(dt);
		}
		break;
	}
	case 41:
	{
		ShuntFieldRelaysType41(tmpV);
		break;
	}
	case 45:
	{
		ShuntFieldRelaysType45();
		break;
	}
	case 46:
	{
		ShuntFieldRelaysType46();
		break;
	}
	default:
	{
		break;
	}
	} // switch RelayType

	if (scndCtrlPos != shuntfieldstate)
	{
		SetFlag(soundFlag, sound::relay | sound::shuntfield);
	}
}

// the relays of type 3 (physics/components/shuntcurrentrelay.h): up by the speed, with a delay, while the current relay
// of a motor is released, down by the speed or at once to the full field when it picks up
void physics::Vehicle::ShuntFieldRelaysType3(double const tmpV, double const dt)
{
	ShuntCurrentRelay::Inputs const inputs{
	    .motorCurrent = std::abs(Im) / std::max(1, nPoweredAxles),
	    // the speed contacts are those of the speedometer, driven from a wheelset, as the overspeed relay
	    .speed = std::abs(tmpV) * 3.6,
	    .stage = scndCtrlPos,
	    .stages = scndCtrlPosNo,
	    .upSpeed = MPTRelay[scndCtrlPos].Iup,
	    .downSpeed = MPTRelay[scndCtrlPos].Idown,
	    .dt = dt,
	};
	scndCtrlPos = shuntRelay.Update(inputs);
}

// the relays of type 2: up by the speed while the engine has power to spare (tmp, the power it gives), down by the current
void physics::Vehicle::ShuntFieldRelaysType2(double const tmp)
{
	if (scndCtrlPos < scndCtrlPosNo && MPTRelay[scndCtrlPos].Iup < Vel && EnginePower < tmp * 0.99)
	{
		++scndCtrlPos;
	}
	if (scndCtrlPos > 0 && MPTRelay[scndCtrlPos].Idown < Im)
	{
		--scndCtrlPos;
	}
}

// the relays of type 41: up by the speed tmpV at full power, the engine slowed down, down by the current
void physics::Vehicle::ShuntFieldRelaysType41(double const tmpV)
{
	if (scndCtrlPos < scndCtrlPosNo && mainCtrlPos == MainCtrlPosNo && tmpV * 3.6 > MPTRelay[scndCtrlPos].Iup)
	{
		++scndCtrlPos;
		enrot = enrot * 0.73;
	}
	if (scndCtrlPos > 0 && Im > MPTRelay[scndCtrlPos].Idown)
	{
		--scndCtrlPos;
	}
}

// the relays of type 45, by the current and the speed: up from the 11th position, at most two under it, none under the 8th
void physics::Vehicle::ShuntFieldRelaysType45()
{
	if (scndCtrlPos < scndCtrlPosNo && mainCtrlPos >= 11)
	{

		if (Im < MPTRelay[scndCtrlPos].Iup)
		{
			++scndCtrlPos;
		}
		// check for cases where the speed drops below threshold for level 2 or 3
		if (scndCtrlPos > 1 && Vel < MPTRelay[scndCtrlPos - 1].Idown)
		{
			--scndCtrlPos;
		}
	}
	// malenie
	if (scndCtrlPos > 0 && mainCtrlPos < 11)
	{

		if (scndCtrlPos == 1)
		{
			if (Im > MPTRelay[scndCtrlPos - 1].Idown)
			{
				--scndCtrlPos;
			}
		}
		else
		{
			if (Vel < MPTRelay[scndCtrlPos].Idown)
			{
				--scndCtrlPos;
			}
		}
	}
	// 3rd level drops with master controller at position lower than 10...
	if (mainCtrlPos < 11)
	{
		scndCtrlPos = std::min(2, scndCtrlPos);
	}
	// ...and below position 7 field shunt drops altogether
	if (mainCtrlPos < 8)
	{
		scndCtrlPos = 0;
	}
	// not done: a crude woodward approximation, full throttle until about halfway between the rpm of the previous and the
	// desired position (they are ~5% apart) and zero on an rpm drop, as clamp((RPM[position] / (enrot * 60) - 1) * 50, 0, 1)
}

// the relays of type 46, by the current and the speed: up from the 12th position, down under it below 50 km/h, at most two
// under the 11th, none under the 8th
void physics::Vehicle::ShuntFieldRelaysType46()
{
	// wzrastanie
	if (mainCtrlPos >= 12 && scndCtrlPos < scndCtrlPosNo)
	{
		ShuntFieldRelaysType46Up();
	}
	// malenie
	if (mainCtrlPos < 12 && scndCtrlPos > 0 && Vel < 50.0)
	{
		ShuntFieldRelaysType46Down();
	}
	if (mainCtrlPos < 11)
	{
		scndCtrlPos = std::min(2, scndCtrlPos);
	}
	if (mainCtrlPos < 8)
	{
		scndCtrlPos = 0;
	}
}

// a relay of type 46 down: an even one by the current, an odd one by the current and the speed
void physics::Vehicle::ShuntFieldRelaysType46Down()
{
	// above 50 km/h already active shunt field can be maintained until lower controller setting
	if (scndCtrlPos % 2 == 0)
	{
		if (MPTRelay[scndCtrlPos].Idown < Im)
		{
			--scndCtrlPos;
		}
	}
	else
	{
		if (MPTRelay[scndCtrlPos + 1].Idown < Im && MPTRelay[scndCtrlPos].Idown > Vel)
		{
			--scndCtrlPos;
		}
	}
}

// a relay of type 46 up: an even one by the current, an odd one by the current and the speed
void physics::Vehicle::ShuntFieldRelaysType46Up()
{
	if (scndCtrlPos % 2 == 0)
	{
		if (MPTRelay[scndCtrlPos].Iup > Im)
		{
			++scndCtrlPos;
		}
	}
	else
	{
		if (MPTRelay[scndCtrlPos - 1].Iup > Im && MPTRelay[scndCtrlPos].Iup < Vel)
		{
			++scndCtrlPos;
		}
	}
}

void physics::Vehicle::InductionMotorTractionForce(double dt)
{
	// without the main circuit, or cut off by the train protection, the demand is 0 whatever the driver asks for
	tractionCut.Follow(Vel, eimicReal <= 0.0 && MainCircuitPowered() && false == atp.Demand().tractionCutOff);
	if (MainCircuitPowered() && !SecuritySystem.is_engine_blocked())
	{
		double PosRatio;
		double tmp;
		double ActiveInverters = 0.0;
		for (auto const &inv : inductionMotor.inverters)
		{
			if (inv.IsActive)
				ActiveInverters += 1.0;
		}
		// a motor of no power has no inverters (InvNo): none of them active, rather than NaN, which 0 of the force doesn't stop
		inductionMotor.inverterRatio = (inductionMotor.inverterCount > 0 ? ActiveInverters / (double)inductionMotor.inverterCount : 0.0);
		if (inductionMotor.maxPowerTable.size() > 1)
		{
			inductionMotor.traction.maxPower = std::min(TableInterpolation(inductionMotor.maxPowerTable, Vel), inductionMotor.traction.systemMaxPower);
		}
		InductionMotorSpeedControl(dt);
		auto timed{InductionMotorBrakeBlending(ActiveInverters, PosRatio, tmp)};
		// NOTE: the commands to operate the sandbox are likely to conflict with other similar ai decisions
		// GE#710: gather these in single place so they can be resolved together
		if (slippingWheels)
		{
			PosRatio = 0;
			tmp = 10;
			timed = false;
			SandboxAuto(true, range_t::unit);
		} // przeciwposlizg
		else
		{
			// switch sandbox off
			SandboxAuto(false, range_t::unit);
		}
		if (ActiveInverters == 0.0)
		{
			PosRatio = 0;
			inductionMotor.forceShare = 0;
		}

		auto const below{inductionMotor.forceShare < PosRatio};
		inductionMotor.forceShare += std::max(std::min(PosRatio - inductionMotor.forceShare, 0.02), -0.02) * 12 * tmp /*2{+4*byte(PosRatio<inductionMotor.forceShare)*/ * dt; // wartość zadana/procent czegoś
		if (timed && below != (inductionMotor.forceShare < PosRatio))
		{
			inductionMotor.forceShare = PosRatio; // a short ForceRiseTime or ForceFallTime doesn't take it past the demand
		}

		InductionMotorDrive(dt);
	} // mains
	else
	{
		InductionMotorOff();
	}
}

// the speed control (tempomat) of an induction motor drive, set by its second controller
void physics::Vehicle::InductionMotorSpeedControl(double dt)
{
	// tempomat
	if (scndCtrlPosNo == 4 && speedCtrlTypeTime)
	{
		SpeedControlByTime(dt);
	}
	else if (scndCtrlPosNo > 1)
	{
		SpeedControlByPosition(dt);
	}
}

// the speed control set by the position of the second controller, after it's been held for its delay
void physics::Vehicle::SpeedControlByPosition(double dt)
{
	if (scndCtrlPos != newSpeed)
	{

		SpeedCtrlTimer = 0;
		newSpeed = scndCtrlPos;
	}
	else
	{
		SpeedCtrlTimer += dt;
		if (SpeedCtrlTimer > SpeedCtrlDelay)
		{
			auto NewSCAP = static_cast<int>((float)scndCtrlPos / (float)scndCtrlPosNo * vmax);
			if (NewSCAP != SpeedCtrlValue)
			{
				SpeedCtrlValue = NewSCAP;
			}
		}
	}
	SpeedCtrlUnit.IsActive = SpeedCtrlValue > 0;
}

// the speed control of a four position second controller, by time: the speed set down or up by 10 km/h a step, held,
// or off and at the top
void physics::Vehicle::SpeedControlByTime(double dt)
{
	SpeedCtrlUnit.IsActive = SpeedCtrlValue > 0;
	switch (scndCtrlPos)
	{
	case 0:
		newSpeed = 0;
		SpeedCtrlValue = 0;
		SpeedCtrlTimer = 10;
		break;
	case 1:
		if (SpeedCtrlTimer > SpeedCtrlDelay)
		{
			SpeedCtrlTimer = 0;
			newSpeed -= 10;
			if (newSpeed < 0)
				newSpeed = 0;
		}
		else
			SpeedCtrlTimer += dt;
		break;
	case 2:
		SpeedCtrlTimer = 10;
		SpeedCtrlValue = newSpeed;
		break;
	case 3:
		if (SpeedCtrlTimer > SpeedCtrlDelay)
		{
			SpeedCtrlTimer = 0;
			newSpeed += 10;
			if (newSpeed > vmax)
				newSpeed = vmax;
		}
		else
			SpeedCtrlTimer += dt;
		break;
	case 4:
		newSpeed = vmax;
		SpeedCtrlValue = vmax;
		SpeedCtrlTimer = 10;
		break;
	default:
		break;
	}
}

// whether the induction motors brake, and the share of the electrodynamic and the pneumatic brake; sets the
// force asked of the motors (PosRatio) and how fast the drive follows it (tmp); true: as fast as ForceRiseTime or ForceFallTime has it
bool physics::Vehicle::InductionMotorBrakeBlending(double const ActiveInverters, double &PosRatio, double &tmp)
{
	InductionMotorDynamicBrakeFlag();
	auto const edBCP{brakes.distributor->GetEDBCP() * inductionMotor.braking.cylinderPressureGain}; // stala napedu
	if (brakes.electrodynamic.on)
	{
		PosRatio = InductionMotorBrakeRatio(ActiveInverters, edBCP);
		tmp = 5;
	}
	else
	{
		PosRatio = tractionCut.Allow({.speed = Vel, .demand = std::max(eimicReal, 0.0), .shunting = ShuntDriveOn(), .genset = GensetSelected(), .logarithmic = inductionMotor.logForce});
		inductionMotor.state.forceDemand = PosRatio;
		// the motors stay off while the holding brake of the unit holds: no current and no sound of them before it lets go
		PosRatio = std::min(PosRatio, brakes.holding.tractionLimit);
		if (Flat && inductionMotor.traction.startingForce * inductionMotor.state.fullForce > 0)
			PosRatio = std::min(PosRatio * inductionMotor.traction.startingForce / inductionMotor.state.fullForce, 1.);
		// not done: speed control by the secondary controller, which capped PosRatio at 0.5 * (ScndCtrlActualPos - Vel),
		// not below -1, with twice the position as the set speed for a vmax of 250 km/h and up
		brakes.distributor->SetED(0);
		//           (Hamulec as TLSt).SetLBP(LocBrakePress);
		tmp = 4; // szybkie malenie, powolne wzrastanie
		// ForceRiseTime, ForceFallTime: the share of the force goes 0.02 * 12 * tmp a second
		if (auto const time{inductionMotor.traction.ChangeTime(inductionMotor.forceShare, PosRatio)}; time > 0.0)
		{
			tmp = 1.0 / (0.02 * 12 * time);
			return true;
		}
	}
	return false;
}

// the electrodynamic brake of the induction motors on: with the doors open or permitted, by the train brake, the local
// brake or its own controller; off without them. with ShuntModeAllow (nothing demanded of the unit) it goes off at once while the
// position of the independent brake is at 0, and by anPos otherwise: the one place which brakes by that position in the vehicles
// IndependentBrakeActs() is false for (the Elf). it was so before that function, and is left as it was
void physics::Vehicle::InductionMotorDynamicBrakeFlag()
{
	using enum VehicleSide;
	double const edBCP = brakes.distributor->GetEDBCP();
	auto const localbrakeactive{cabOccupied != 0 && brakes.independentValve->GetCP() > 0.25};
	// gdy SplitEDPneumaticBrake jest aktywne, hamulec pomocniczy (LocalBrake) NIE wymusza
	// zalaczenia hamulca elektrodynamicznego - ED jest sterowany wlasnym nastawnikiem
	auto const dynbrakectrlactive{brakes.electrodynamic.splitFromPneumatic && DynamicBrakeRatio() > 0.01 && DynamicBrakeAvailable()};
	auto const localbrakeforED{brakes.electrodynamic.splitFromPneumatic ? false : localbrakeactive};
	if (false == Doors.instances[left].is_closed || false == Doors.instances[right].is_closed ||
	    (Doors.permit_needed && (Doors.instances[left].open_permit || Doors.instances[right].open_permit)))
	{
		brakes.electrodynamic.on = true;
	}
	else if ((edBCP < 0.25 && false == localbrakeforED && false == dynbrakectrlactive && anPos < 0.01) ||
	         (edBCP < 0.25 && ShuntModeAllow && false == dynbrakectrlactive && brakes.IndependentPosition() < 0.01))
		brakes.electrodynamic.on = false;
	else if (brakes.cylinderPressure > 0.25 && edBCP > 0.25 || localbrakeforED || anPos > 0.02 || dynbrakectrlactive)
		brakes.electrodynamic.on = true;
}

// the share of the electrodynamic brake, of what its controls ask for (Demand) and what the blending of the unit does (anPos),
// with the part the speed leaves of it (SpeedRamp). the blending which hands the brake over by time (EdFadeRate) has the
// fading in what it asks for, and nothing left under the speed the brake goes out at (Vh0)
double physics::Vehicle::EDShare(double const Demand, double const SpeedRamp) const
{
	if (brakes.blending.edFading)
	{
		return std::max(Demand * SpeedRamp, SpeedRamp > 0.0 ? anPos : 0.0);
	}
	return std::max(Demand, anPos) * SpeedRamp;
}

// whether the vehicle brakes with its electrodynamic brake and has the losses of it counted (EDLosses): its force is the one
// on the wheels, and the gear, the motors and the converter take their losses off the energy on its way to the line. without
// the key the braking has the formulas of the driving
bool physics::Vehicle::ElectrodynamicLosses() const
{
	return inductionMotor.braking.losses && inductionMotor.forceShare < 0;
}

double physics::Vehicle::GearEfficiency() const
{
	return std::max(Transmision.Efficiency, 0.01);
}

// the current the motors give back to the line, less by the losses (EDLosses)
void physics::Vehicle::TakeElectrodynamicLosses()
{
	auto &state{inductionMotor.state};
	auto const &motor{inductionMotor.motor};
	// the constants of the motor (cim, cfu, p) give its losses as what it takes over the power of its shaft. a motor which
	// gives power back loses the same share of it, so it returns less than the shaft takes, not more
	auto const motorEfficiency{std::min(1.0, Pirazy2 * motor.torquePerCurrent / (motor.polePairs * motor.voltsPerHertz))};
	// the converter drops its voltage on the way to the line as well
	auto const returned{state.torqueCurrent * nPoweredAxles * inductionMotor.inverterRatio * state.voltage * square(motorEfficiency) / (EngineVoltage + inductionMotor.converter.voltageDrop)};
	if (returned >= 0.0)
	{
		return; // so slow that the motors take power to brake
	}
	state.lineCurrent = returned + inductionMotor.converter.noLoadCurrent;
	state.electricalPower = state.lineCurrent * EngineVoltage / 1000;
	if (state.electricalPower < 0.0)
	{
		state.efficiency = state.electricalPower / state.mechanicalPower; // what comes out of what goes in
	}
}

// the share of the most force of the electrodynamic brake (Fh) the vehicle brakes with at the setting of its brake delays
// (EimEDLevel); all of it without the section
double physics::Vehicle::electrodynamicLevelShare() const
{
	auto const &braking{inductionMotor.braking};
	auto level{braking.levels.passenger};
	if (TestFlag(brakes.delaySetting, bdelay_R))
	{
		level = braking.levels.rapid;
	}
	else if (TestFlag(brakes.delaySetting, bdelay_G))
	{
		level = braking.levels.goods;
	}
	return level > 0.0 ? std::min(level / braking.maxForce, 1.0) : 1.0;
}

// the force the train brake asks of the electrodynamic brake [kN]: as much as it gives, the air brake lets go
double physics::Vehicle::electrodynamicForceDemanded(double const edBCP) const
{
	auto const pressure{std::max(edBCP, std::max(0.01, brakes.distributor->GetEDBCP()))};
	auto const &braking{inductionMotor.braking};
	if (false == braking.levels.Defined())
	{
		return braking.maxForce * pressure / brakes.config.maxCylinderPressure[0];
	}
	return braking.maxForce * electrodynamicLevelShare() * std::min(pressure / brakes.config.maxCylinderPressure[0], 1.0);
}

// the share of the electrodynamic brake (negative), and the distributor told how much of the air to let out; none
// when the air brake cuts the electrodynamic one off, or an inverter is out and the vehicle doesn't brake with the others,
// or the braking is an emergency one and the vehicle brakes with the air alone then
double physics::Vehicle::InductionMotorBrakeRatio(double const ActiveInverters, double const edBCP)
{
	if (inductionMotor.BrakingOffInEmergency(brakePipe.Pressure()))
	{
		// all the air to the cylinders at once, whatever the drive still gives while it lets go
		brakes.distributor->SetED(0);
		inductionMotor.state.forceDemand = 0;
		return 0;
	}
	double PosRatio;
	// ustalanie współczynnika blendingu do luzowania hamulca PN
	if (inductionMotor.state.maxForce * Sign(travelSpeed) * DirAbsolute < -1)
	{
		PosRatio = -Sign(travelSpeed) * DirAbsolute * inductionMotor.state.force / electrodynamicForceDemanded(edBCP);
		PosRatio = std::clamp(PosRatio, 0.0, 1.0);
		if (inductionMotor.DriverLimitOn())
		{
			PosRatio = std::max(PosRatio, inductionMotor.DriverLimitShare(std::abs(inductionMotor.state.force)));
		}
	}
	else
	{
		PosRatio = 0;
	}
	PosRatio = static_cast<double>(Round(20.0 * PosRatio)) / 20.0; // stopniowanie PN/ED
	if (PosRatio < 19.5 / 20.0)
		PosRatio *= 0.9;
	brakes.distributor->SetED(std::max(0.0, std::min(PosRatio, 1.0))); // ustalenie stopnia zmniejszenia ciśnienia
	// ustalanie siły hamowania ED
	if (brakes.distributor->GetEDBCP() > 0.25 && inductionMotor.braking.cylinderPressureGain < 0.001 || (ActiveInverters < inductionMotor.inverterCount && inductionMotor.BrakingShare() == 0.0)) // jeśli PN wyłącza ED
	{
		PosRatio = 0;
		inductionMotor.state.forceDemand = 0;
	}
	else
	{
		// strefa wylaczenia ED (Vh0..Vh1) - mnoznik 0..1 zaleznie od predkosci
		double const level{electrodynamicLevelShare()};
		double const vhRamp = std::max(0.0, std::min(1.0, (Vel - inductionMotor.braking.offSpeed) / (inductionMotor.braking.fullSpeed - inductionMotor.braking.offSpeed)));
		if (brakes.electrodynamic.splitFromPneumatic)
		{
			// w trybie split LocalBrake nie zaleca ED; uzywany jest DynamicBrakeCtrl
			// oraz zwykle zapotrzebowanie z hamulca zespolonego (edBCP)
			double const edLeverDemand = DynamicBrakeRatio();
			PosRatio = -EDShare(std::max(edLeverDemand, std::min(edBCP / brakes.config.maxCylinderPressure[0], 1.0)) * level, vhRamp);
			inductionMotor.state.forceDemand = -std::min(1.0, std::max(edLeverDemand, edBCP / brakes.config.maxCylinderPressure[0])) * level;
		}
		else
		{
			PosRatio = -EDShare(std::min(edBCP * 1.0 / brakes.config.maxCylinderPressure[0], 1.0) * level, vhRamp);
			inductionMotor.state.forceDemand = -std::min(1.0, std::max(LocalBrakeRatio(), edBCP / brakes.config.maxCylinderPressure[0])) * level;
		}
		// what the blending of the consist asks for (anPos) is a share of Fh: up to the level, not scaled by it
		if (inductionMotor.braking.levels.Defined())
		{
			PosRatio = std::max(PosRatio, -level);
		}
	}
	return PosRatio;
}

// the model of the induction motors and their inverters: voltage, frequency, currents, moment and force
void physics::Vehicle::InductionMotorDrive(double dt)
{
	brakes.blending.AgeFading(dt);
	double tmp;
	if (brakes.electrodynamic.on)
		tmp = inductionMotor.converter.brakingLinkVoltage;
	else
		tmp = inductionMotor.converter.maxLinkVoltage;

	auto f_cfu{brakes.electrodynamic.on ? inductionMotor.converter.brakingVoltsPerHertz : inductionMotor.converter.voltsPerHertz};

	inductionMotor.state.linkVoltage = std::min(EngineVoltage - inductionMotor.converter.voltageDrop, tmp);
	inductionMotor.state.criticalFrequency = inductionMotor.state.linkVoltage / f_cfu;
	inductionMotor.FollowSupply(EngineVoltage, dt);
	if (inductionMotor.forceShare < 0)
	{
		inductionMotor.state.powerLimit = electrodynamicPowerLimit();
	}
	else
	{
		// the genset feeds the drive past the line, whose current the driver limits
		auto const maxCurrent{GensetSelected() ? inductionMotor.traction.maxCurrent : inductionMotor.lineCurrentLimiter.DriveCurrent(inductionMotor.traction.maxCurrent)};
		inductionMotor.state.powerLimit = std::min(inductionMotor.traction.maxPower, 0.001 * EngineVoltage * (maxCurrent - inductionMotor.converter.noLoadCurrent) * Pirazy2 * inductionMotor.motor.torquePerCurrent / inductionMotor.motor.polePairs / inductionMotor.motor.voltsPerHertz);
		if (inductionMotor.lineCurrentLimiter.Setting() > 0.0 || supplySystems.Fitted())
		{
			// the auxiliaries may take all the setting, or I0 all of Imax of the system
			inductionMotor.state.powerLimit = std::max(inductionMotor.state.powerLimit, 0.0);
		}
		if (GensetSelected())
		{
			// on the genset of a dual-mode vehicle the traction takes no more than the genset gives
			inductionMotor.state.powerLimit = std::min(inductionMotor.state.powerLimit, GensetTractionPowerLimit());
		}
		else if (inductionMotor.traction.powerByVoltage.IsDefined())
		{
			inductionMotor.state.powerLimit = std::min(inductionMotor.state.powerLimit, inductionMotor.TractionPower(inductionMotor.supplyVoltage));
		}
		inductionMotor.state.powerLimit = std::min(inductionMotor.state.powerLimit, TrainTractionPowerLimit());
	}
	inductionMotor.state.absoluteMaxForce = 0.001 *
	                     square(std::min(1.0, inductionMotor.state.criticalFrequency / std::max(abs(enrot) * inductionMotor.motor.polePairs + inductionMotor.motor.maxSlipFrequency * inductionMotor.state.slipShare, inductionMotor.motor.maxSlipFrequency)) * f_cfu / inductionMotor.motor.voltsPerHertz) *
	                     (inductionMotor.motor.maxSlipFrequency * inductionMotor.motor.currentPerSlip * inductionMotor.motor.torquePerCurrent) * Transmision.Ratio * nPoweredAxles * 2.0 / wheelDiameter;
	InductionMotorForceLimits();
	for (auto &inv : inductionMotor.inverters)
	{
		inv.Request = inv.IsActive ? inductionMotor.forceShare : 0.0;
		inv.Error = inv.Failure_Const || (inv.Failure_Drive && inv.Request != 0);
		inv.IsActive = inv.Activate && !inv.Error;
	}
	inductionMotor.state.slipShare = inductionMotor.state.force / inductionMotor.state.absoluteMaxForce;
	auto const losses{ElectrodynamicLosses()};
	if (losses)
	{
		inductionMotor.state.slipShare *= GearEfficiency();
	}
	inductionMotor.state.slipFrequency = inductionMotor.state.slipShare * inductionMotor.motor.maxSlipFrequency;
	inductionMotor.state.supplyFrequency = DirAbsolute * enrot * inductionMotor.motor.polePairs + inductionMotor.state.slipFrequency; // do przemyslenia dzialanie pp z tmpV
	if (abs(inductionMotor.state.supplyFrequency) <= inductionMotor.state.criticalFrequency)
		inductionMotor.state.flux = f_cfu / inductionMotor.motor.voltsPerHertz;
	else
		inductionMotor.state.flux = inductionMotor.state.linkVoltage / inductionMotor.motor.voltsPerHertz / abs(inductionMotor.state.supplyFrequency);
	inductionMotor.state.voltage = inductionMotor.state.flux * inductionMotor.state.supplyFrequency * inductionMotor.motor.voltsPerHertz;
	inductionMotor.state.torqueCurrent = (inductionMotor.state.supplyFrequency - DirAbsolute * enrot * inductionMotor.motor.polePairs) * inductionMotor.motor.currentPerSlip * inductionMotor.state.flux;
	inductionMotor.state.fieldCurrent = inductionMotor.state.torqueCurrent * inductionMotor.motor.fieldCurrentRatio;
	inductionMotor.state.torque = inductionMotor.state.flux * inductionMotor.state.torqueCurrent * inductionMotor.motor.torquePerCurrent;
	inductionMotor.state.lineCurrent = inductionMotor.state.torqueCurrent * nPoweredAxles * inductionMotor.inverterRatio * inductionMotor.state.voltage / (EngineVoltage - inductionMotor.converter.voltageDrop) + inductionMotor.converter.noLoadCurrent;
	inductionMotor.state.mechanicalPower = DirActive * inductionMotor.state.torque * nPoweredAxles * inductionMotor.inverterRatio * enrot * Pirazy2 / 1000;
	inductionMotor.state.electricalPower = inductionMotor.state.lineCurrent * EngineVoltage / 1000;
	inductionMotor.state.efficiency = inductionMotor.state.mechanicalPower / inductionMotor.state.electricalPower;
	if (losses)
	{
		TakeElectrodynamicLosses();
	}

	Im = inductionMotor.state.fieldCurrent;
	updateBrakingResistorShare(dt);
	Itot = lineCurrentReturned();

	EnginePower = abs(inductionMotor.state.torqueCurrent * inductionMotor.state.voltage * nPoweredAxles * inductionMotor.inverterRatio) / 1000;
	// power inverters
	UpdateInverterFrequency();

	motorMoment = inductionMotor.state.torque * DirAbsolute;
	Mw = motorMoment * Transmision.Ratio * Transmision.Efficiency;
	if (losses)
	{
		Mw = motorMoment * Transmision.Ratio / GearEfficiency();
	}
	Fw = Mw * 2.0 / wheelDiameter;
	ft = Fw * nPoweredAxles * inductionMotor.inverterRatio;
	inductionMotor.state.force = DirAbsolute * ft / 1000;
}

// the share of the braking energy that goes to the resistors, 0..1, the rest going back to the line
double physics::Vehicle::brakingResistorShare() const
{
	if (GensetSelected() || inductionMotor.braking.recuperationOff)
	{
		return 1.0; // known ahead of the first step of the braking
	}
	return std::clamp(Vadd, 0.0, 1.0);
}

// the most power of the electrodynamic brake at the wheels now [kW]: what the resistors (PhRes) can't take of their
// share isn't braked with
double physics::Vehicle::electrodynamicPowerLimit() const
{
	auto const &braking{inductionMotor.braking};
	if (braking.resistorMaxPower < 0.0)
	{
		return braking.maxPower;
	}
	auto const share{brakingResistorShare()};
	if (braking.resistorMaxPower == 0.0)
	{
		// no resistors: the brake gives way as the line stops taking the energy
		return braking.maxPower * (1.0 - share);
	}
	return share > 0.0 ? std::min(braking.maxPower, braking.resistorMaxPower / share) : braking.maxPower;
}

// follows how much of the braking energy the line doesn't take, by its voltage (Vadd)
void physics::Vehicle::updateBrakingResistorShare(double const dt)
{
	if (inductionMotor.braking.DefinesEnergyShare())
	{
		followResistorShare(dt);
		return;
	}
	if (inductionMotor.state.lineCurrent >= 0)
		Vadd *= 1.0 - 2.0 * dt;
	else if (GensetSelected())
		Vadd = 1.0; // the genset of a dual-mode vehicle takes nothing back: all the braking energy to the resistors
	else if (std::abs(EngineVoltage) < EnginePowerSource.CollectorParameters.MaxV)
		Vadd *= 1.0 - dt;
	else
		Vadd = std::max(Vadd * (1.0 - 0.2 * dt), 0.007 * (std::abs(EngineVoltage) - (EnginePowerSource.CollectorParameters.MaxV - 100)));
}

// the share with the keys of the braking energy (PhRes, RecupOff, RecupVMax), which the force of the brake goes by too. the
// line answers the current it gets back with its voltage, so the share goes to the one of the voltage without a jump either
// way, and the two settle: from none a little under the highest voltage of the recuperation to all of it at that voltage
void physics::Vehicle::followResistorShare(double const dt)
{
	auto const &braking{inductionMotor.braking};
	if (GensetSelected() || braking.recuperationOff)
	{
		Vadd = 1.0;
		return;
	}
	constexpr auto band{0.04}; // of the highest voltage, where the share grows
	constexpr auto lag{1.0}; // [s]
	auto const maxVoltage{braking.recuperationMaxVoltage > 0.0 ? braking.recuperationMaxVoltage : EnginePowerSource.CollectorParameters.MaxV};
	// a vehicle which gives no highest voltage has nowhere to send the energy
	auto const share{maxVoltage > 0.0 ? std::clamp(1.0 - (1.0 - std::abs(EngineVoltage) / maxVoltage) / band, 0.0, 1.0) : 1.0};
	Vadd += (share - Vadd) * std::min(dt / lag, 1.0);
	if ((share == 0.0 || share == 1.0) && std::abs(share - Vadd) < 0.001)
	{
		Vadd = share; // it gets there, so the resistors are off with a line that takes it all
	}
}

// the current of the braking resistors [A]: what the drive gives and the line doesn't get
double physics::Vehicle::brakingResistorCurrent() const
{
	if (inductionMotor.state.lineCurrent >= 0.0 || inductionMotor.braking.resistorMaxPower == 0.0)
	{
		return 0.0;
	}
	return -inductionMotor.state.lineCurrent - std::max(0.0, -lineCurrentReturned());
}

// the current of the drive from the line, negative back to it [A], without what the braking resistors take
double physics::Vehicle::lineCurrentReturned() const
{
	auto const current{inductionMotor.state.lineCurrent};
	auto const &braking{inductionMotor.braking};
	if (false == braking.DefinesEnergyShare())
	{
		return current * (0.01 + std::min(0.99, 0.99 - Vadd));
	}
	// without resistors what the line doesn't take isn't braked with (electrodynamicPowerLimit())
	return current < 0.0 && braking.resistorMaxPower != 0.0 ? current * (1.0 - brakingResistorShare()) : current;
}

// the force the motors give at full and at the setting (inductionMotor.forceShare), braking within the power and the force of the
// electrodynamic brake, driving within the power and the starting force
void physics::Vehicle::InductionMotorForceLimits()
{
	if (inductionMotor.forceShare < 0)
	{
		// the most the motors hold; with EDLosses on the wheels, where the losses of the gear brake too
		auto const mostForce{ElectrodynamicLosses() ? inductionMotor.state.absoluteMaxForce / GearEfficiency() : inductionMotor.state.absoluteMaxForce};
		inductionMotor.state.fullForce = std::min(inductionMotor.state.powerLimit * 3.6 / (Vel != 0.0 ? Vel : 0.001), std::min(inductionMotor.braking.maxForce, mostForce));
		inductionMotor.state.maxForce = -Sign(travelSpeed) * DirAbsolute*std::min(inductionMotor.state.powerLimit * 3.6 / (Vel != 0.0 ? Vel : 0.001), std::min(-inductionMotor.braking.maxForce * inductionMotor.forceShare, mostForce));
		double pr = inductionMotor.forceShare;
		if (inductionMotor.logForce)
		{
			pr = -log(1 - 4 * pr) / log(5);
			if (inductionMotor.braking.levels.Defined())
			{
				pr = std::max(pr, -electrodynamicLevelShare()); // the curve gives more than the setting, but not more than the level
			}
		}
		inductionMotor.state.force = -Sign(travelSpeed) * DirAbsolute*std::min(inductionMotor.state.powerLimit * 3.6 / (Vel != 0.0 ? Vel : 0.001), std::min(-inductionMotor.braking.maxForce * pr, mostForce));
		// nothing with an inverter out, unless the vehicle goes on with the working ones
		if (inductionMotor.inverterRatio < 1.0 && inductionMotor.braking.inverterLoss == InverterLossBraking::cutOff)
			inductionMotor.state.fullForce = 0;
		inductionMotor.ApplyBrakingOptions(Vel);
		//*std::min(1,(Vel-inductionMotor.braking.offSpeed)/(inductionMotor.braking.fullSpeed-inductionMotor.braking.offSpeed))
	}
	else
	{
		inductionMotor.state.fullForce = std::min(std::min(3.6 * inductionMotor.state.powerLimit / std::max(Vel, 1.), inductionMotor.traction.startingForce - Vel * inductionMotor.traction.forceDropPerSpeed), inductionMotor.state.absoluteMaxForce);
		inductionMotor.state.maxForce = inductionMotor.state.fullForce * inductionMotor.forceShare;
		// a flat characteristic is scaled in the force demand instead; the Pascal original capped it here at
		// min(startingForce * forceShare, fullForce)
		double pr = inductionMotor.forceShare;
		if (inductionMotor.logForce)
			pr = log(1 + 4 * pr) / log(5);
		inductionMotor.state.force = inductionMotor.state.fullForce * pr;
	}
}

// the frequency of the inverters at the motors' slip frequency, from the list of the drive or of its brake
void physics::Vehicle::UpdateInverterFrequency()
{
	auto const tmpV{std::abs(inductionMotor.state.supplyFrequency)};
	auto const useFFEDList = FFEDListSize > 0 && brakes.electrodynamic.on;
	auto const &list = useFFEDList ? FFEDlist : FFlist;

	if (auto const listSize = useFFEDList ? FFEDListSize : FFListSize; listSize > 0 && std::abs(inductionMotor.state.fieldCurrent) > 1.0 && tmpV > 0.0001)
	{
		inductionMotor.inverterFrequency = inverter_frequency(list, listSize, tmpV);
	}
	else
	{
		inductionMotor.inverterFrequency = 0.0;
	}
}

// the induction motor drive without power, or blocked by the security system
void physics::Vehicle::InductionMotorOff()
{
	for (auto &inv : inductionMotor.inverters)
	{
		inv.Freal = 0.0;
		inv.IsActive = false;
	}
	Im = 0.0;
	motorMoment = 0.0;
	Mw = 0.0;
	Fw = 0.0;
	ft = 0.0;
	Itot = 0.0;
	inductionMotor.forceShare = 0.0;
	EnginePower = 0.0;
	{
		inductionMotor.state = {};
	}
	brakes.distributor->SetED(0.0);
	inductionMotor.inverterFrequency = 0.0; //(Hamulec as TLSt).SetLBP(LocBrakePress);
}

// *************************************************************************************************
// Q: 20160713
// Sprawdzenie bezpiecznika nadmiarowego
// *************************************************************************************************
bool physics::Vehicle::FuseFlagCheck(void) const
{
	bool FFC;

	FFC = false;
	if (Power > 0.01)
		FFC = FuseFlag;
	else // pobor pradu jezeli niema mocy
		for (auto &thiscoupler : Couplers)
			if (thiscoupler.CouplingFlag.HasAll(Coupling::control) && thiscoupler.Connected->Power > 0.01)
				FFC = thiscoupler.Connected->FuseFlagCheck();

	return FFC;
}

// *************************************************************************************************
// Q: 20160713
// Załączenie bezpiecznika nadmiarowego
// *************************************************************************************************
bool physics::Vehicle::FuseOn(range_t const Notify)
{
	auto const result{RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload, Notify)};

	return result;
}

// *************************************************************************************************
// Q: 20160713
// Wyłączenie bezpiecznika nadmiarowego
// *************************************************************************************************
void physics::Vehicle::FuseOff(void)
{
	if (!FuseFlag)
	{
		FuseFlag = true;
		eventFlag = true;
		SetFlag(soundFlag, sound::relay | sound::loud);
	}
}

// resets relays assigned to specified customizable reset button
bool physics::Vehicle::UniversalResetButton(int const Button, range_t const Notify)
{

	if (auto const lowvoltagepower{lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()}; false == lowvoltagepower)
	{
		return false;
	}

	auto const relays{UniversalResetButtonFlag[Button]};
	if (relays == 0)
	{
		return false;
	}

	auto const result{RelayReset(relays, Notify)};

	return result;
}

// resets state of specified relays
bool physics::Vehicle::RelayReset(int const Relays, range_t const Notify)
{
	using enum Coupling;

	auto const lowvoltagepower{lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()};
	bool reset{false};

	if (TestFlag(Relays, relay_t::maincircuitground) && (EngineType == TEngineType::ElectricSeriesMotor || EngineType == TEngineType::DieselElectric) &&
		    (protection.config.groundStart == start_t::manual || protection.config.groundStart == start_t::manualwithautofallback) && IsMainCtrlNoPowerPos() && scndCtrlPos == 0 && DirActive != 0 &&
		    false == equipmentFaults.HasAll(EquipmentFault::differentialRelay))
	{
		// NOTE: true means the relay is operational
		reset |= protection.ResetGround(lowvoltagepower);
	}

	if (TestFlag(Relays, relay_t::tractionnmotoroverload) && (EngineType == TEngineType::ElectricSeriesMotor || EngineType == TEngineType::DieselElectric) && IsMainCtrlNoPowerPos() && scndCtrlPos == 0 && DirActive != 0 &&
		    false == equipmentFaults.HasAll(EquipmentFault::differentialRelay))
	{
		// NOTE: false means the relay is operational
		// GE#641: check whether the power is required, TBD, GE#641: make it configurable?
		reset |= FuseFlag && lowvoltagepower;
		FuseFlag &= !lowvoltagepower;
	}

	if (TestFlag(Relays, relay_t::primaryconverteroverload) && converter.config.overloadRelayStart == start_t::manual
		    && false == converter.IsAllowed())
	{
		// NOTE: false means the relay is operational
		// GE#641: check whether the power is required, TBD, GE#641: make it configurable?
		reset |= converter.ResetOverloadRelay(lowvoltagepower);
	}

	if (reset)
	{
		SetFlag(soundFlag, sound::relay | sound::loud);
	}

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::relayReset, Relays, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return reset;
}

// *************************************************************************************************
// Q: 20160713
// Przeliczenie prędkości liniowej na obrotową
// *************************************************************************************************
double physics::Vehicle::v2n(void)
{
	// przelicza predkosc liniowa na obrotowa
	const double dmgn = 0.5;
	double n;
	double deltan = 0;

	n = travelSpeed / (std::numbers::pi * wheelDiameter); // predkosc obrotowa wynikajaca z liniowej [obr/s]
	deltan = n - nrotValue; //"pochodna" prędkości obrotowej
	// the slip is not cleared here, that happens elsewhere
	if (slippingWheels) // nie ma zwiazku z predkoscia liniowa V
	{ // McZapkie-221103: uszkodzenia kol podczas poslizgu
		if (deltan > dmgn && FuzzyLogic(deltan, dmgn, p_slippdmg) && DamageFlag.Set(VehicleDamage::wheelWear)) // podkucie
			eventFlag = true;
		if (deltan < -dmgn && FuzzyLogic(-deltan, dmgn, p_slippdmg) && DamageFlag.Set(VehicleDamage::thinWheel)) // wycieranie sie obreczy
			eventFlag = true;
		n = nrotValue; // predkosc obrotowa nie zalezy od predkosci liniowej
	}
	return n;
}

// *************************************************************************************************
// Q: 20160714
// Oblicza moment siły wytwarzany przez silnik
// *************************************************************************************************
double physics::Vehicle::Momentum(double I) const
{
	// liczy moment sily wytwarzany przez silnik elektryczny}
	int SP;

	SP = ScndCtrlActualPos;
	if (ScndInMain && !(RList[MainCtrlActualPos].ScndAct == 255))
		SP = RList[MainCtrlActualPos].ScndAct;

	// the Pascal original had no mfi0 term: mfi * I * (1 - 1 / (|I| / mIsat + 1)), the same |I| / (|I| + mIsat) factor
	return motor_param(SP).mfi * I * (abs(I) / (abs(I) + motor_param(SP).mIsat) - motor_param(SP).mfi0);
}

// *************************************************************************************************
// Q: 20160714
// Oblicza moment siły do sterowania wzbudzeniem
// *************************************************************************************************
double physics::Vehicle::MomentumF(double I, double Iw, int SCP) const
{
	// umozliwia dokladne sterowanie wzbudzeniem

	return motor_param(SCP).mfi * I * std::max(abs(Iw) / (abs(Iw) + motor_param(SCP).mIsat) - motor_param(SCP).mfi0, 0.);
}

// *************************************************************************************************
// Q: 20160713
// Odłączenie uszkodzonych silników
// *************************************************************************************************
bool physics::Vehicle::CutOffEngine(void)
{
	bool COE = false; // Ra: wartość domyślna, sprawdzić to trzeba
	if (nPoweredAxles > 0 && CabActive == 0 && EngineType == TEngineType::ElectricSeriesMotor && DamageFlag.Clear(VehicleDamage::engine))
	{
		nPoweredAxles = nPoweredAxles / 2; // bylo div czyli mod?
		COE = true;
	}
	return COE;
}

// the switch of running on part of the motors (PoweredAxlesEmergency, WWListEmergency), as the motor disconnector OS of the
// SM31: only with the master controller at 0. the positions take the rows of WWListEmergency meanwhile, the field isn't
// shunted
bool physics::Vehicle::EmergencyMotorsSwitch(bool const State)
{
	if (false == motorDisconnector.IsAvailable() || State == motorDisconnector.IsOn() || false == IsMainCtrlNoPowerPos())
	{
		return false;
	}
	motorDisconnector.Switch(State);
	nPoweredAxles = motorDisconnector.PoweredAxles();
	PutDEListRows();
	return true;
}

// the rows of WWList or of WWListEmergency into DElist, as the motor disconnector is set
void physics::Vehicle::PutDEListRows()
{
	if (false == motorDisconnector.HasRows())
	{
		return;
	}
	for (int position = 0; position <= MainCtrlPosNo && position < static_cast<int>(MotorDisconnector::positions); ++position)
	{
		auto const &row{motorDisconnector.RowOf(position)};
		DElist[position].RPM = row.rpm;
		DElist[position].GenPower = row.genPower;
		DElist[position].Umax = row.umax;
		DElist[position].Imax = row.imax;
	}
}

// what a diesel-electric's definition gives only once it's read whole: WWList kept for the motor disconnector, with the rows
// WWListEmergency lacks taken from it; and the keys which do nothing without others, told in the log
void physics::Vehicle::CompleteDieselElectricDefinition()
{
	if (EngineType != TEngineType::DieselElectric)
	{
		return;
	}
	if (motorDisconnector.IsAvailable() || motorDisconnector.HasRows())
	{
		std::array<MotorDisconnector::Row, MotorDisconnector::positions> normal{};
		for (std::size_t position = 0; position < normal.size(); ++position)
		{
			normal[position] = {DElist[position].RPM, DElist[position].GenPower, DElist[position].Umax, DElist[position].Imax};
		}
		if (auto const taken{motorDisconnector.Complete(nPoweredAxles, normal, MainCtrlPosNo)}; taken > 0)
		{
			WriteLog(std::format("WWListEmergency: {} rows missing up to position {}, taken from WWList", taken, MainCtrlPosNo));
		}
	}
	if (shuntRelay.config.currentBlock > 0.0 && shuntRelay.config.currentRelease <= 0.0)
	{
		WriteLog("ShuntCurrentBlock without ShuntCurrentRelease: the current relay of the shunting drops out only at no current");
	}
	completeFieldShuntButton();
	if (dieselGenerator.HasShuntTables() && false == dieselGenerator.HasTables())
	{
		WriteLog("DEGenUIShunt: without DEGenUI the generator has no characteristic, the table isn't read for anything");
	}
	completeDEMotor();
	completeSelectiveDefinition();
}

// the button of the shunting checked against the rest of the definition, told in the log
void physics::Vehicle::completeFieldShuntButton()
{
	if (fieldShuntButton.IsMalformed())
	{
		WriteLog(std::format("ShuntButtonFirst={} ShuntButtonLast={}: no positions of the master controller between them, the vehicle has no button of the shunting",
		                     fieldShuntButton.config.firstPosition, fieldShuntButton.config.lastPosition));
		fieldShuntButton.config = {};
		return;
	}
	if (false == fieldShuntButton.Enabled())
	{
		return;
	}
	if (fieldShuntButton.config.lastPosition > MainCtrlPosNo)
	{
		WriteLog(std::format("ShuntButtonLast={}: over the last position of the master controller, {}", fieldShuntButton.config.lastPosition, MainCtrlPosNo));
	}
	if (autoRelayType != 0)
	{
		// the relays set the shunting: the driver's button has no part then
		WriteLog("ShuntButtonFirst: the button of the shunting is the driver's, with AutoRelay=No only; the relays shunt the field");
		fieldShuntButton.config = {};
		return;
	}
	if (CoupledCtrl)
	{
		WriteLog("ShuntButtonFirst: with CoupledCtrl=Yes the master controller sets the shunting, the vehicle has no button of the shunting");
		fieldShuntButton.config = {};
		return;
	}
	if (scndCtrlPosNo <= 0)
	{
		WriteLog("ShuntButtonFirst: the vehicle has no stage of shunting (SCPN), the button closes nothing");
	}
}

// the motor of DEMotor: checked against the rest of the definition, told in the log
void physics::Vehicle::completeDEMotor()
{
	auto const &config{dieselGenerator.config};
	auto const defined{dieselGenerator.HasMotor()};
	if (false == defined && (config.motor.config.fluxSaturation > 0.0 || config.motor.config.froelichSlope > 0.0 || config.motor.config.resistance > 0.0))
	{
		WriteLog("DEMotor: needs a curve (FluxSat or FroelichSlope) and a Resistance, the balance takes the motor of MotorParamTable");
		return;
	}
	if (false == defined)
	{
		return;
	}
	if (false == dieselGenerator.HasTables())
	{
		WriteLog("DEMotor: without DEGenUI there is no balance of the generator, the motor isn't read for anything");
	}
	if (static_cast<int>(config.fieldShares.size()) <= scndCtrlPosNo)
	{
		WriteLog(std::format("DEMotor: {} shares of the field (FieldShare...) for {} stages of shunting (SCPN), the further stages keep the last one",
		                     config.fieldShares.size() - 1, scndCtrlPosNo));
	}
}

int physics::Vehicle::GeneratorPosition() const
{
	// with DEGenUIEmergency the positions running on part of the motors have characteristics of their own
	if (dieselGenerator.HasEmergencyTables())
	{
		return mainCtrlPos;
	}
	return motorDisconnector.GeneratorPosition(mainCtrlPos);
}

// *************************************************************************************************
// Q: 20160713
// Przełączenie wysoki / niski prąd rozruchu
// *************************************************************************************************
bool physics::Vehicle::MaxCurrentSwitch(bool State, range_t const Notify)
{
	using enum Coupling;
	auto const initialstate{motorOverloadRelayHighThreshold};

	motorOverloadRelayHighThreshold = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::maxCurrentSwitch, State ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return State != initialstate;
}

// *************************************************************************************************
// Q: 20160713
// Przełączenie wysoki / niski prąd rozruchu automatycznego
// *************************************************************************************************
bool physics::Vehicle::MinCurrentSwitch(bool State)
{
	bool MCS = false;
	if ((EngineType == TEngineType::ElectricSeriesMotor && IminHi > IminLo) || (trainType == train_type::emu && EngineType != TEngineType::ElectricInductionMotor))
	{

		if (State && imin == IminLo)
		{
			imin = IminHi;
			MCS = true;
			if (CabActive != 0)
				SendCtrlToNext(VehicleCommand::minCurrentSwitch, 1, CabActive);
		}
		if (!State && imin == IminHi)
		{
			imin = IminLo;
			MCS = true;
			if (CabActive != 0)
				SendCtrlToNext(VehicleCommand::minCurrentSwitch, 0, CabActive);
		}
	}
	return MCS;
}

// *************************************************************************************************
// Q: 20160713
// Sprawdzenie wskaźnika jazdy na oporach
// *************************************************************************************************
bool physics::Vehicle::ResistorsFlagCheck(void) const
{
	bool RFC = false;

	if (Power > 0.01)
		RFC = ResistorsFlag;
	else // pobor pradu jezeli niema mocy
	{
		for (auto &thiscoupler : Couplers)
			if (thiscoupler.CouplingFlag.HasAll(Coupling::control) && thiscoupler.Connected->Power > 0.01)
				RFC = thiscoupler.Connected->ResistorsFlagCheck();
	}
	return RFC;
}

// *************************************************************************************************
// Q: 20160714
// Zwraca wartość natężenia prądu na wybranym amperomierzu. Podfunkcja do ShowCurrent.
// *************************************************************************************************
double physics::Vehicle::ShowCurrentP(int AmpN) const
{
	int Bn;
	bool Grupowy;

	Grupowy = delayCtrlFlag && trainType == train_type::et22; // przerzucanie walu grupowego w ET22;
	Bn = RList[MainCtrlActualPos].Bn; // ile równoległych gałęzi silników

	if (brakes.electrodynamic.type == dbrake_automatic && brakes.electrodynamic.on)
		Bn = brakes.electrodynamic.ammeters;
	if (Power > 0.01)
	{
		if (AmpN > 0) // podać prąd w gałęzi
		{
			if (Bn < AmpN || (Grupowy && AmpN == Bn - 1))
				return 0;
			else // normalne podawanie pradu
				return floor(abs(Im));
		}
		else // podać całkowity
			return floor(abs(Itot));
	}
	else // pobor pradu jezeli niema mocy
	{
		int current = 0;
		for (int b = 0; b < 2; b++)
			// with Couplers[b] do
			if (Couplers[b].CouplingFlag.HasAll(Coupling::control) && Couplers[b].Connected->Power > 0.01)
				current = static_cast<int>(Couplers[b].Connected->ShowCurrent(AmpN));
		return current;
	}
}

// the drive of the kind of engine of the vehicle
TractionDrive const &physics::Vehicle::Drive() const
{
	return DriveOf(EngineType);
}
