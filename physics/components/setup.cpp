/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// setting the vehicle up after reading its definition: the checks, the brake valves, the handles and the pipes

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


// *************************************************************************************************
// Q: 20160717
// *************************************************************************************************

bool physics::Vehicle::CheckLocomotiveParameters(bool ReadyFlag, int /*Dir*/)
{
	WriteLog("check locomotive parameters...");
	bool OK = true;

	autoRelayFlag = autoRelayType == 1;

	if (lowVoltage.config.nominalBatteryVoltage == 0.0)
	{
		lowVoltage.config.batteryStart = start_t::disabled;
	}

	Sand = SandCapacity;

	// NOTE: for diesel-powered vehicles we automatically convert legacy "main" power source to more accurate "engine"
	if (air.compressor.config.supply == CompressorSupply::mainCircuit && (EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric))
	{
		air.compressor.config.supply = CompressorSupply::engine;
	}

	LimitControllerPositions();

	CompleteDieselElectricDefinition();
	completeDieselCircuitDefinition();

	if (contains(AxleArangement, "o") && EngineType == TEngineType::ElectricSeriesMotor)
	{
		// test poprawnosci ilosci osi indywidualnie napedzanych
		OK = RList[1].Bn * RList[1].Mn == nPoweredAxles;
	}

	if (brakes.config.kind == TBrakeSystem::Individual && brakes.config.subsystem != TBrakeSubSystem::ss_None)
		OK = false; //!

	if (brakes.config.valveVolume == 0 && brakes.config.maxCylinderPressure[3] > 0 && brakes.config.kind != TBrakeSystem::Individual)
	{
		brakes.config.valveVolume = brakes.config.maxCylinderPressure[3] / (5.0 - brakes.config.maxCylinderPressure[3]) * (brakes.config.cylinders.radius * brakes.config.cylinders.radius * brakes.config.cylinders.stroke * brakes.config.cylinders.count * std::numbers::pi) * 1000;
	}
	if (brakes.config.valveVolume == 0.0)
	{
		brakes.config.valveVolume = 0.01;
	}

	CreateBrakeValve();

	CreateBrakeHandles();

	CreateBrakePipes();

	if (LightsPosNo > 0)
		lightsPos = LightsDefPos;

	// set default wiper switch position
	wipers.SetToDefault();

	air.compressor.ResetListPosition();

	// the genset of a dual-mode vehicle is a second source of the traction circuit of an induction motor vehicle
	if (Genset.fitted() && (EngineType != TEngineType::ElectricInductionMotor || EnginePowerSource.SourceType != TPowerSource::CurrentCollector))
	{
		WriteLog("GensetPower ignored: a genset works only with EngineType=ElectricInductionMotor and EnginePower=CurrentCollector");
		Genset = genset_device{};
		tractionCut.config.gensetSpeed = 0.0;
	}

	CheckUniversalEmergencyBrake();
	CheckFirstPipeFill();

	// the ED brake with a lever of its own takes its demand from the lever, which the handing over by time doesn't lower.
	// checked here, with the whole definition read, whatever the order of its sections
	if (brakes.electrodynamic.splitFromPneumatic && brakes.blending.edFadeRate > 0.0)
	{
		WriteLog("EdFadeRate ignored: the ED brake with a lever of its own (SplitEDPneumaticBrake) fades with the speed");
		brakes.blending.edFadeRate = 0.0;
	}

	// NOTE: legacy compatibility behaviour for vehicles without defined heating power source
	if (EnginePowerSource.SourceType == TPowerSource::CurrentCollector && HeatingPowerSource.SourceType == TPowerSource::NotDefined)
	{
		HeatingPowerSource.SourceType = TPowerSource::Main;
	}
	if (HeatingPowerSource.SourceType == TPowerSource::NotDefined && trainHeating.config.power > 0)
	{
		HeatingPowerSource.SourceType = TPowerSource::PowerCable;
		HeatingPowerSource.PowerType = TPowerType::ElectricPower;
	}

	// checking ready flag
	// to dac potem do init
	if (ReadyFlag) // gotowy do drogi
	{
		SetReadyToDepart();
	}
	else
	{ // zahamowany
		SetBraked();
	}

	actFlowSpeed = 0.0;
	brakes.SetHandlePositionReal(brakes.HandlePosition());

	if (brakes.config.independentValveType == TBrakeHandle::Knorr)
		brakes.SetIndependentPosition(0.5);

	brakePipe.reservoir->CreatePress(brakePipe.Pressure());
	mainPipe.reservoir->CreatePress(mainPipe.Pressure());
	brakePipe.reservoir->Act();
	mainPipe.reservoir->Act();

	brakes.equivalentPipePressure = brakePipe.Pressure();

	brakes.driverValve->Init(brakePipe.Pressure());

	ComputeConstans();

	SetBrakesForLoad();

	SetDefaultBrakeDelays();

	brakes.distributor->Init(brakePipe.Pressure(), brakes.config.pipeHighPressure, brakes.config.pipeLowPressure, brakes.cylinderPressure, brakes.delaySetting);

	FindUniversalNoPowerPosition();

	// security system
	// by default place the magnet in the vehicle centre
	if (SecuritySystem.MagnetLocation == 0)
	{
		SecuritySystem.MagnetLocation = Dim.L / 2 - 0.5;
	}
	SecuritySystem.MagnetLocation = safe_clamp(SecuritySystem.MagnetLocation, 0.0, Dim.L);
	// the train protection: the SHP resonators along the track set off the cab signal, read at the place of its magnet
	atp.config.shp = SecuritySystem.HasCabSignal();
	atp.config.antennaLocation = SecuritySystem.MagnetLocation;
	atp.config.maxSpeed = Vmax();
	atp.Configure();

	return OK;
}

// no more positions of the controllers than the tables they index have
void physics::Vehicle::LimitControllerPositions()
{
	// for these engine types secondary controller positions index MotorParam table
	if ((EngineType == TEngineType::ElectricSeriesMotor || EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric) &&
	    scndCtrlPosNo > MotorParametersArraySize)
	{
		WriteLog(std::format("SCPN={} exceeds motor parameter table size, limited to {}", scndCtrlPosNo, MotorParametersArraySize));
		scndCtrlPosNo = MotorParametersArraySize;
	}
	// and the main controller's index DElist with a diesel engine, UniCtrlList with the universal controller, both of as many rows
	if (auto const last{UniversalCtrlArraySize}; (EngineType == TEngineType::DieselElectric || EngineType == TEngineType::DieselEngine || EIMCtrlType >= 3) && MainCtrlPosNo > last)
	{
		WriteLog(std::format("MCPN={} exceeds the table of the positions, limited to {}", MainCtrlPosNo, last));
		MainCtrlPosNo = last;
	}
}

// the setting of the brakes for the load carried
void physics::Vehicle::SetBrakesForLoad()
{
	if (brakes.loadSetting > 0)
	{

		if (loadAmount < maxLoad * 0.45)
		{
			IncBrakeMult();
			IncBrakeMult();
			DecBrakeMult();
			if (loadAmount < maxLoad * 0.35)
				DecBrakeMult();
		}
		else
		{
			IncBrakeMult();
			if (loadAmount >= maxLoad * 0.55)
				IncBrakeMult();
		}
	}
}

// the delays of the brakes: the setting, and the times the definition leaves out
void physics::Vehicle::SetDefaultBrakeDelays()
{
	// taki mini automat - powinno byc ladnie dobrze :)
	brakes.delaySetting = bdelay_P;
	if (TestFlag(brakes.config.availableDelays, bdelay_G) && !TestFlag(brakes.config.availableDelays, bdelay_R))
		brakes.delaySetting = bdelay_G;
	if (TestFlag(brakes.config.availableDelays, bdelay_R) && !TestFlag(brakes.config.availableDelays, bdelay_G))
		brakes.delaySetting = bdelay_R;
	// the test mode (bom_PS) is not a default: it is used in specific situations only
	brakes.operatingMode = bom_PN;

	// yB: jesli pojazdy nie maja zadeklarowanych czasow, to wsadz z przepisow +-16,(6)%
	std::array<int, 8> const DefBrakeTable{15, 4, 25, 25, 13, 3, 12, 2};

	for (int b = 1; b < 4; b++)
	{
		if (brakes.config.delays[b] == 0)
			brakes.config.delays[b] = DefBrakeTable[b];
		brakes.config.delays[b] = brakes.config.delays[b] * (2.5 + Random(0.0, 0.2)) / 3.0;
	}
}

// the position of the universal controller before the first which gives power
void physics::Vehicle::FindUniversalNoPowerPosition()
{
	if (EIMCtrlType == 3)
	{
		for (auto idx = 0; idx < MainCtrlPosNo; ++idx)
		{
			if (UniCtrlList[idx].MaxCtrlVal > 0.0)
			{
				UniCtrlNoPowerPos = std::max(0, idx - 1);
				break;
			}
		}
		CheckUniversalEmergency();
	}
}

// the first filling of the brake pipe takes a button, and a pressure it ends at: without the button, or with a pressure the
// pipe doesn't get to, nothing would ever unlock it, and without the pressure it would never be locked
void physics::Vehicle::CheckFirstPipeFill()
{
	if (false == brakes.pipeLock.firstFillByButton)
	{
		return;
	}
	auto const reachable{brakes.pipeLock.offPressure > 0.0 && brakes.pipeLock.offPressure < brakes.config.pipeHighPressure};
	if (false == brakes.config.HasUniversalButton(TUniversalBrake::ub_UnlockPipe) || false == reachable)
	{
		ErrorLog(std::format("Bad fiz: FirstPipeFillByButton ignored in {}, it works only with LPOff over 0 and under HiPP, and a button of UBB1..UBB3 with 2", TypeName));
		brakes.pipeLock.firstFillByButton = false;
	}
}

// what the emergency brake position of the universal controller (UniCtrlEmergency) brakes with, on the vehicle there is
void physics::Vehicle::CheckUniversalEmergencyBrake()
{
	if (uniCtrlEmergency == UniversalEmergency::none)
	{
		return;
	}
	if (EIMCtrlType != 3)
	{
		ErrorLog(std::format("Bad fiz: UniCtrlEmergency ignored in {}, it works only with EIMCtrlType=3", TypeName));
		uniCtrlEmergency = UniversalEmergency::none;
		return;
	}
	if (uniCtrlEmergency == UniversalEmergency::blending && EngineType != TEngineType::ElectricInductionMotor)
	{
		// the brakes of a consist are blended only when it is driven from a vehicle with induction motors: elsewhere nothing would brake
		// with the brake pipe charged. a car without an engine has the key as a part of its unit, which is no mistake of its file
		if (EngineType != TEngineType::None)
		{
			ErrorLog(std::format("Bad fiz: UniCtrlEmergency=Blending in {} works only with EngineType=ElectricInductionMotor, taken as BrakePipe", TypeName));
		}
		uniCtrlEmergency = UniversalEmergency::brakePipe;
	}
}

// the emergency brake position of the universal controller (UniCtrlEmergency) needs one without power above it: the vehicle would be
// left in the emergency brake whenever its driver takes the power off
void physics::Vehicle::CheckUniversalEmergency()
{
	if (UniCtrlEmergencyPositions() == 0)
	{
		return;
	}
	if (UniCtrlNoPowerPos == 0 && MainCtrlPosNo > 1 && UniCtrlList[0].MaxCtrlVal <= 0.0 && UniCtrlList[1].MaxCtrlVal <= 0.0)
	{
		// no row under the last gives power, which the search for them leaves out
		UniCtrlNoPowerPos = MainCtrlPosNo - 1;
	}
	if (UniCtrlNoPowerPos < UniCtrlEmergencyPositions())
	{
		ErrorLog(std::format("Bad fiz: UniCtrlEmergency ignored in {}, its UCList has no position without power above the row 0", TypeName));
		uniCtrlEmergency = UniversalEmergency::none;
	}
}

// the distributor valve of the vehicle's kind
void physics::Vehicle::CreateBrakeValve()
{
	switch (brakes.config.distributorType)
	{
	case TBrakeValve::W:
	case TBrakeValve::K:
	{
		WriteLog("XBT W, K");
		brakes.distributor = std::make_shared<TWest>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		if (brakes.config.maxPressureMass < 2) // jesli przystawka wazaca
			brakes.distributor->SetLP(0, brakes.config.maxCylinderPressure[3], 0);
		else
			brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		break;
	}
	case TBrakeValve::KE:
	{
		WriteLog("XBT WKE");
		brakes.distributor = std::make_shared<TKE>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		brakes.distributor->SetRM(brakes.config.rapidRatio);
		if (brakes.config.maxPressureMass < 2) // jesli przystawka wazaca
			brakes.distributor->SetLP(0, brakes.config.maxCylinderPressure[3], 0);
		else
			brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		break;
	}
	case TBrakeValve::NESt3:
	case TBrakeValve::ESt3:
	case TBrakeValve::ESt3AL2:
	case TBrakeValve::ESt4:
	{
		WriteLog("XBT NESt3, ESt3, ESt3AL2, ESt4");
		brakes.distributor = std::make_shared<TNESt3>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		static_cast<TNESt3 *>(brakes.distributor.get())->SetSize(brakes.config.distributorSize, brakes.config.distributorParameters);
		if (brakes.config.maxPressureMass < 2) // jesli przystawka wazaca
			brakes.distributor->SetLP(0, brakes.config.maxCylinderPressure[3], 0);
		else
			brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		break;
	}
	case TBrakeValve::LSt:
	{
		WriteLog("XBT LSt");
		brakes.distributor = std::make_shared<TLSt>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		brakes.distributor->SetRM(brakes.config.rapidRatio);
		break;
	}
	case TBrakeValve::EStED:
	{
		WriteLog("XBT EStED");
		brakes.distributor = std::make_shared<TEStED>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		brakes.distributor->SetRM(brakes.config.rapidRatio);
		if (brakes.config.maxPressureMass < 2)
		{
			// jesli przystawka wazaca
			brakes.distributor->SetLP(0, brakes.config.maxCylinderPressure[3], 0);
		}
		else
		{
			brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		}
		break;
	}
	case TBrakeValve::EP2:
	{
		WriteLog("XBT EP2");
		brakes.distributor = std::make_shared<TEStEP2>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		break;
	}
	case TBrakeValve::EP1:
	{
		WriteLog("XBT EP1");
		brakes.distributor = std::make_shared<TEStEP1>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		brakes.distributor->SetLP(emptyMass, brakes.config.maxPressureMass, brakes.config.maxCylinderPressure[1]);
		brakes.distributor->SetRM(brakes.config.rapidRatio);
		break;
	}
	case TBrakeValve::CV1:
	{
		WriteLog("XBT CV1");
		brakes.distributor = std::make_shared<TCV1>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		break;
	}
	case TBrakeValve::CV1_L_TR:
	{
		WriteLog("XBT CV1_L_T");
		brakes.distributor = std::make_shared<TCV1L_TR>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
		break;
	}
	default:
		brakes.distributor = std::make_shared<TBrake>(brakes.config.maxCylinderPressure[3], brakes.config.cylinders.radius, brakes.config.cylinders.stroke, brakes.config.valveVolume, brakes.config.cylinders.count, brakes.config.availableDelays, brakes.config.method, nAxles, brakes.config.blocksPerAxle);
	}

	brakes.distributor->SetASBP(brakes.config.maxCylinderPressure[4]);
	brakes.distributor->SetRV(brakes.config.rapidSpeed);
	if (brakes.config.rapidOnSpeed > 0.0)
	{
		brakes.distributor->SetRapidSpeeds(brakes.config.rapidOnSpeed, brakes.config.rapidOffSpeed > 0.0 ? brakes.config.rapidOffSpeed : brakes.config.rapidOnSpeed);
	}
}

// the driver's handle and the local brake handle of the vehicle's kinds
void physics::Vehicle::CreateBrakeHandles()
{
	switch (brakes.config.driverValveType)
	{
	using enum TBrakeHandle;
	case FV4a:
		brakes.driverValve = std::make_shared<TFV4aM>();
		break;
	case MHZ_EN57:
	case MHZ_K8P:
		brakes.driverValve = std::make_shared<TMHZ_EN57>();
		break;
	case FVel6:
		brakes.driverValve = std::make_shared<TFVel6>();
		break;
	case FVE408:
		brakes.driverValve = std::make_shared<TFVE408>();
		break;
	case testH:
		brakes.driverValve = std::make_shared<Ttest>();
		break;
	case M394:
		brakes.driverValve = std::make_shared<TM394>();
		break;
	case Knorr:
		brakes.driverValve = std::make_shared<TH14K1>();
		break;
	case St113:
		brakes.driverValve = std::make_shared<TSt113>();
		break;
	case D2:
		brakes.driverValve = std::make_shared<KnorrD2>();
		break;
	case MHZ_K5P:
		brakes.driverValve = std::make_shared<TMHZ_K5P>();
		break;
	case MHZ_6P:
		brakes.driverValve = std::make_shared<TMHZ_6P>();
		break;
	default:
		brakes.driverValve = std::make_shared<TDriverHandle>();
	}
	brakes.driverValve->SetParams(brakes.config.driverValveSettings.automaticOverload, brakes.config.driverValveSettings.manualOverload, brakes.config.driverValveSettings.genericParameter1, brakes.config.driverValveSettings.genericParameter2, brakes.config.driverValveSettings.overloadMaxPressure, brakes.config.driverValveSettings.overloadPressureDecrease);
	if (auto const &settings{brakes.config.driverValveSettings}; (settings.automaticOverloadPressure > 0.0 || settings.fillRate > 0.0) &&
	                                                             false == brakes.driverValve->SetRelease(settings.automaticOverloadPressure, settings.fillRate))
	{
		WriteLog(std::format("{}: OMPAuto and BPFillRate ignored, only BrakeHandle=MHZ_K5P has them", TypeName));
	}

	switch (brakes.config.independentValveType)
	{
	case TBrakeHandle::FD1:
	{
		brakes.independentValve = std::make_shared<TFD1>();
		brakes.independentValve->Init(brakes.config.maxCylinderPressure[0]);
		auto *valve{dynamic_cast<TFD1 *>(brakes.independentValve.get())};
		if (brakes.config.independentFillSpeed > 0.0)
		{
			valve->SetSpeed(brakes.config.independentFillSpeed);
		}
		else if (trainType == train_type::emu)
		{
			valve->SetSpeed(3.5);
		}
		if (brakes.config.independentReleaseSpeed > 0.0)
		{
			valve->SetReleaseSpeed(brakes.config.independentReleaseSpeed);
		}
		break;
	}
	case TBrakeHandle::Knorr:
	{
		brakes.independentValve = std::make_shared<TH1405>();
		brakes.independentValve->Init(brakes.config.maxCylinderPressure[0]);
		break;
	}
	default:
		brakes.independentValve = std::make_shared<TDriverHandle>();
	}
}

// the brake pipe, the main pipe and the spring brake's cylinder
void physics::Vehicle::CreateBrakePipes()
{
	if (true == TestFlag(brakes.config.availableDelays, bdelay_G) && (false == TestFlag(brakes.config.availableDelays, bdelay_R) || Power > 1.0)) // ustalanie srednicy przewodu glownego (lokomotywa lub napędowy
		brakes.config.pipeSection = 0.792;
	else
		brakes.config.pipeSection = 0.507;

	brakePipe.reservoir = std::make_shared<TReservoir>();
	mainPipe.reservoir = std::make_shared<TReservoir>(); // zabezpieczenie, bo sie PG wywala... :(
	brakePipe.reservoir->CreateCap((std::max(Dim.L, 14.0) + 0.5) * brakes.config.pipeSection * 1); // dlugosc x przekroj x odejscia i takie tam
	mainPipe.reservoir->CreateCap((std::max(Dim.L, 14.0) + 0.5) * brakes.config.pipeSection * 1);
	if (!brakes.spring.cylinder)
	{
		brakes.spring.cylinder = std::make_shared<TReservoir>();
		brakes.spring.cylinder->CreateCap(1);
	}
}

// the pressure of the main pipe at the start: the main reservoir's, or HosePressure fed through a main hose, or none
double physics::Vehicle::InitialScndPipePress(double const HosePressure) const
{
	if (air.config.mainReservoirVolume > 0.0)
	{
		return air.CompressedVolume() / air.config.mainReservoirVolume;
	}
	if (Couplers[VehicleEnd::front].AllowedFlag.HasAny(Coupling::mainHose) || Couplers[VehicleEnd::rear].AllowedFlag.HasAny(Coupling::mainHose))
	{
		return HosePressure;
	}
	return 0.0;
}

// the pressure of the air springs at the start: the one of the main reservoir of the unit, given by its share of MinCP, in
// the cars without a reservoir too; the main pipe's without the key
double physics::Vehicle::InitialSuspensionPress(double const Share) const
{
	return air.compressor.config.minPressure > 0.0 ? air.compressor.config.minPressure * Share : mainPipe.Pressure();
}

// the air and the controls of a vehicle ready to depart
void physics::Vehicle::SetReadyToDepart()
{
	WriteLog("Ready to depart");
	air.Fill(air.config.mainReservoirVolume * air.compressor.config.minPressure * 9.8 / 10.0);
	mainPipe.SetPressure(InitialScndPipePress(5.0));
	air.suspension.Fill(InitialSuspensionPress(9.8 / 10.0));
	brakePipe.SetPressure(brakes.controlReservoirPressure);
	brakes.cylinderPressure = 0.0;
	brakes.SetIndependentPosition(0.0);
	if (CabActive == 0)
		brakes.SetHandlePosition(static_cast<int>(brakes.driverValve->GetPos(bh_NP)));
	else
		brakes.SetHandlePosition(static_cast<int>(brakes.driverValve->GetPos(bh_RP)));
	// the main switch and the pantographs are left up to the driver, if there is any
	DirActive = 0; // Dir; //nastawnik kierunkowy - musi być ustawiane osobno!
	DirAbsolute = DirActive * CabActive; // kierunek jazdy względem sprzęgów
	brakes.pipeLimiterPressure = brakes.controlReservoirPressure;

	lowVoltage.ResetBattery();
}

// the air and the brakes of a vehicle standing braked
void physics::Vehicle::SetBraked()
{
	WriteLog("Braked");
	brakes.reservoirAir = brakes.config.valveVolume * brakes.config.maxCylinderPressure[3];
	air.Fill(air.config.mainReservoirVolume * air.compressor.config.minPressure * 0.55);
	mainPipe.SetPressure(InitialScndPipePress(5.1));
	air.suspension.Fill(InitialSuspensionPress(0.55));
	brakePipe.SetPressure(brakes.config.pipeLowPressure);
	brakes.pipeCylinderPressure = brakes.config.maxCylinderPressure[3] * 0.5;
	brakes.cylinderPressure = brakes.config.maxCylinderPressure[3] * 0.5;
	brakes.SetIndependentPosition(0.0);
	brakes.SetHandlePosition(static_cast<int>(brakes.driverValve->GetPos(bh_NP)));
	brakes.pipeLimiterPressure = brakes.config.pipeLowPressure;
	if (brakes.config.localKind == TLocalBrake::ManualBrake || brakes.config.hasHandBrake == true)
	{
		IncManualBrakeLevel(ManualBrakePosNo);
	}
	if (brakes.spring.maxForce > 0.0)
	{
		brakes.spring.activate = true;
	}
}
