/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the train the user drives: construction, its state, taking a vehicle, the trains of the scenery

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/cabdefinitions.h"
#include "vehicle/mainctrlact.h"
#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console/Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>
#include "vehicle/cab/internal.h"


std::vector<std::string> const TTrain::fPress_labels = {

    "ch1:  ", "ch2:  ", "ch3:  ", "ch4:  ", "ch5:  ", "ch6:  ", "ch7:  ", "ch8:  ", "ch9:  ", "ch0:  "};

TTrain::TTrain() : m_radiovolume{ Global.DefaultRadioVolume }
{

	// McZapkie-240302 - przyda sie do tachometru

	DynamicSet(nullptr); // ustawia wszystkie mv*
	//-----

	//
	for (int i = 0; i < 8; i++)
	{
		bMains[i] = false;
		fCntVol[i] = 0.0f;
		bPants[i][0] = false;
		bPants[i][1] = false;
		bFuse[i] = false;
		bBatt[i] = false;
		bConv[i] = false;
		bComp[i][0] = false;
		bComp[i][1] = false;
		// bComp[ i ][ 2 ] = false;
		// bComp[ i ][ 3 ] = false;
		bHeat[i] = false;
	}
	bCompressors.clear();
	for (int i = 0; i < 9; ++i)
		for (int j = 0; j < 10; ++j)
		{
			fEIMParams[i][j] = 0.0;
			fDieselParams[i][j] = 0.0;
		}

	for (int i = 0; i < 20; ++i)
	{
		for (auto &press : fPress[i])
			press = 0.0;
		bBrakes[i][0] = false;
		bBrakes[i][1] = false;
	}
}

TTrain::~TTrain() = default;

bool TTrain::Init(TDynamicObject *NewDynamicObject, bool e3d)
{ // powiązanie ręcznego sterowania kabiną z pojazdem
	if (NewDynamicObject->Mechanik == nullptr)
	{
		auto const occupiedcab{NewDynamicObject->physics->CabOccupied()};
		char const *activecab{"p"};
		if (occupiedcab > 0)
		{
			activecab = "1";
		}
		else if (occupiedcab < 0)
		{
			activecab = "2";
		}
		NewDynamicObject->create_controller(activecab, NewDynamicObject->ctOwner != nullptr);
	}

	DynamicSet(NewDynamicObject);
	if (!e3d && DynamicObject->Mechanik == nullptr)
		return false;

	DynamicObject->MechInside = true;

	fMainRelayTimer = 0; // Hunter, do k...y nędzy, ustawiaj wartości początkowe zmiennych!

	iCabn = 0;
	if (occupied->CabOccupied() > 0)
	{
		iCabn = 1;
	}
	else if (occupied->CabOccupied() < 0)
	{
		iCabn = 2;
	}

	{
		Global.CurrentMaxTextureSize = Global.iMaxCabTextureSize;

		auto const filename{occupied->TypeName + ".mmd"};
		LoadMMediaFile(filename);
		initializeCabOrFallback(occupied->CabOccupied(), filename);

		Global.CurrentMaxTextureSize = Global.iMaxTextureSize;

		if (DynamicObject->Controller == Humandriver)
		{
			// McZapkie-030303: mozliwosc wyswietlania kabiny, w przyszlosci dac opcje w mmd
			DynamicObject->bDisplayCab = true;
		}
	}

	// Ra: taka proteza - przesłanie kierunku do członów connected
	if (false == DynamicObject->Mechanik->AIControllFlag())
	{
		DynamicObject->Mechanik->sync_consist_reversers();
	}

	return true;
}

namespace
{
// the lights of the train as the controller sees it; without the controller, the ones of the occupied vehicle
void insertTrainLights(dictionary_source &Dict, physics::Vehicle const &Occupied, TController const *const controller, VehicleEnd const CabEnd)
{
	using enum VehicleEnd;
	if (controller)
	{
		auto const cabmodifier{CabEnd == front ? 1 : -1};
		auto const traindirection{controller->Direction() * cabmodifier};
		auto const *frontvehicle{controller->Vehicle(traindirection >= 0 ? front : rear)};
		auto const *rearvehicle{controller->Vehicle(traindirection >= 0 ? rear : front)};
		auto const frontvehicledirection{(frontvehicle->DirectionGet() == controller->Vehicle()->DirectionGet() ? 1 : -1)};
		auto const rearvehicledirection{(rearvehicle->DirectionGet() == controller->Vehicle()->DirectionGet() ? 1 : -1)};
		auto const fronttrainlights{frontvehicle->physics->LitLights()[frontvehicledirection * cabmodifier >= 0 ? front : rear]};
		auto const reartrainlights{rearvehicle->physics->LitLights()[rearvehicledirection * cabmodifier >= 0 ? rear : front]};
		Dict.insert("lights_train_front", fronttrainlights);
		Dict.insert("lights_train_rear", reartrainlights);
	}
	else
	{
		// fallback, in the unlikely case we lose the controller
		Dict.insert("lights_train_front", Occupied.LitLights()[front]);
		Dict.insert("lights_train_rear", Occupied.LitLights()[rear]);
	}
}

// the electrodynamic brake pressure of the distributors which have one
bool isElectroDynamicBrakeApplied(physics::Vehicle const &Occupied)
{
	bool bPN{false};
	auto const &brakevalve{*Occupied.brakes.distributor};
	if (auto const &brakevalvetype{typeid(brakevalve)}; brakevalvetype == typeid(TLSt) || brakevalvetype == typeid(TEStED))
	{

		TBrake *temp_ham = Occupied.brakes.distributor.get();
		bPN = static_cast<TLSt *>(temp_ham)->GetEDBCP() > 0.2;
	}
	return bPN;
}

void insertUniversals(dictionary_source &Dict, std::array<TGauge, 30> const &Universals)
{
	for (auto idx = 0; idx < Universals.size(); idx++)
	{
		if (idx != 3)
		{
			Dict.insert(std::format("universal{}", idx), Universals[idx].GetValue() > 0.5);
		}
	}
}

// the inverters of the first eight vehicles with an induction motor, from the first one of the controlled set on
void insertInverterStates(dictionary_source &Dict, TDynamicObject *p, bool const kier)
{
	int in = 0;
	while (p && in < 8)
	{
		if (p->physics->inductionMotor.traction.maxPower > 1)
		{
			in++;
			Dict.insert(std::format("eimp_c{}_invno", in), p->physics->inductionMotor.inverterCount);
			for (int j = 0; j < p->physics->inductionMotor.inverterCount; j++)
			{
				Dict.insert(std::format("eimp_c{}_inv{}_act", in, j + 1), p->physics->inductionMotor.inverters[j].IsActive);
				Dict.insert(std::format("eimp_c{}_inv{}_error", in, j + 1), p->physics->inductionMotor.inverters[j].Error);
				Dict.insert(std::format("eimp_c{}_inv{}_allow", in, j + 1), p->physics->inductionMotor.inverters[j].Activate);
			}
		}
		p = kier ? p->Next(Coupling::control) : p->Prev(Coupling::control);
	}
}

void insertCarBrakeStates(dictionary_source &Dict, std::array<std::array<float, 7>, 20> const &Press, std::array<std::array<bool, 2>, 20> const &Brakes)
{
	std::array<char const *, 7> const TXTP{"bc", "bp", "sp", "cp", "rp", "mass", "spring"};
	std::array<char const *, 2> const TXTB{"spring_active", "spring_shutoff"};
	for (int i = 0; i < 20; ++i)
	{
		for (int j = 0; j < 7; ++j)
		{
			Dict.insert(std::format("eimp_pn{}_{}", i + 1, TXTP[j]), Press[i][j]);
		}
		for (int j = 0; j < 2; ++j)
		{
			Dict.insert(std::format("brakes_{}_{}", i + 1, TXTB[j]), Brakes[i][j]);
		}
	}
}
} // namespace

std::shared_ptr<dictionary_source> TTrain::GetTrainState(dictionary_source const &Extraparameters)
{

	if (occupied == nullptr || controlled == nullptr)
	{
		return nullptr;
	}

	auto dict = std::make_shared<dictionary_source>(Extraparameters);
	if (dict == nullptr)
	{
		return nullptr;
	}

	dict->insert("name", DynamicObject->asName);
	dict->insert("cab", occupied->CabOccupied());
	dict->insert("cabactive", occupied->CabActive);
	dict->insert("master", occupied->CabMaster());
	// basic systems state data
	dict->insert("battery", occupied->lowVoltage.Is24vAvailable());
	dict->insert("linebreaker", controlled->lineBreaker.IsClosed());
	dict->insert("main_init", controlled->lineBreaker.RemainingInitTime() < controlled->lineBreaker.config.initTime && controlled->lineBreaker.RemainingInitTime() > 0.0);
	dict->insert("main_ready", false == controlled->lineBreaker.IsClosed() && fHVoltage > 0.0 && controlled->lineBreaker.IsInitialised());
	dict->insert("converter", occupied->lowVoltage.Is110vAvailable());
	dict->insert("converter_overload", controlled->converter.IsOverloaded());
	dict->insert("compress", controlled->air.compressor.IsRunning());
	dict->insert("pant_compressor", pantographUnit->pantographAir.IsCompressorRunning());
	dict->insert("lights_front", occupied->LitLights()[VehicleEnd::front]);
	dict->insert("lights_rear", occupied->LitLights()[VehicleEnd::rear]);
	dict->insert("off_from_dimmer", occupied->currentDimPosition().isOff);
	dict->insert("lights_compartments", occupied->CompartmentLights.is_active || occupied->CompartmentLights.is_disabled);
	insertTrainLights(*dict, *occupied, Dynamic()->Mechanik, cab_to_end());
	// reverser
	dict->insert("direction", occupied->DirActive);
	// throttle
	dict->insert("mainctrl_pos", controlled->MainCtrlPos());
	dict->insert("mainctrl_pos_count", controlled->MainCtrlPosNo);
	dict->insert("main_ctrl_actual_pos", controlled->MainCtrlActualPos);
	dict->insert("scndctrl_pos", controlled->ScndCtrlPos());
	dict->insert("dynamicbrake_pos", controlled->brakes.electrodynamic.controllerPosition);
	dict->insert("scnd_ctrl_actual_pos", controlled->ScndCtrlActualPos);
	dict->insert("brakectrl_pos", controlled->brakes.HandlePositionSmooth());
	dict->insert("localbrake_pos", controlled->brakes.IndependentPosition());
	dict->insert("new_speed", occupied->NewSpeed());
	dict->insert("speedctrl", occupied->SpeedCtrlValue);
	dict->insert("speedctrlpower", occupied->SpeedCtrlUnit.DesiredPower);
	dict->insert("speedctrlactive", occupied->SpeedCtrlUnit.IsActive);
	dict->insert("speedctrlstandby", occupied->SpeedCtrlUnit.Standby);
	// brakes
	dict->insert("manual_brake", occupied->brakes.HandBrakePosition() > 0);
	bool const bEP = controlled->brakes.independentValve->GetCP() > 0.2 || fEIMParams[0][5] > 0.01;
	dict->insert("dir_brake", bEP);
	dict->insert("indir_brake", isElectroDynamicBrakeApplied(*occupied));
	dict->insert("emergency_brake", occupied->brakes.alarmChain);
	dict->insert("brake_delay_flag", occupied->brakes.delaySetting);
	dict->insert("brake_op_mode_flag", occupied->brakes.operatingMode);
	dict->insert("pipelock", occupied->brakes.pipeLock.locked);
	// other controls
	dict->insert("ca", occupied->SecuritySystem.is_vigilance_blinking());
	dict->insert("shp", occupied->SecuritySystem.is_cabsignal_blinking());
	vehicle_cab::InsertEtcsState(*dict, occupied->atp);
	dict->insert("distance_counter", m_distancecounter);
	dict->insert("pantpress", std::abs(pantographUnit->pantographAir.Pressure()));
	dict->insert("universal3", InstrumentLightActive);
	insertUniversals(*dict, ggUniversals);
	dict->insert("radio", occupied->Radio());
	dict->insert("radio_fuse", occupied->RadioFuse());
	dict->insert("radio_channel", RadioChannel());
	dict->insert("radio_volume", m_radiovolume);
	dict->insert("door_lock", occupied->Doors.lock_enabled);
	dict->insert("door_step", occupied->Doors.step_enabled);
	dict->insert("door_permit_left", occupied->Doors.instances[VehicleSide::left].open_permit);
	dict->insert("door_permit_right", occupied->Doors.instances[VehicleSide::right].open_permit);
	// movement data
	dict->insert("velocity", std::abs(occupied->Vel));
	dict->insert("tractionforce", std::abs(occupied->Ft()));
	dict->insert("slipping_wheels", occupied->SlippingWheels());
	dict->insert("sanding", occupied->SandDose());
	dict->insert("odometer", occupied->DistCounter()); // distance run in the session, km
	dict->insert("odometer_total", occupied->Odometer.km); // the vehicle's odometer, kept between the sessions
	// electric current data
	dict->insert("traction_voltage", std::abs(pantographUnit->pantographCircuit.SupplyVoltage()));
	dict->insert("voltage", std::abs(controlled->EngineVoltage));
	dict->insert("im", std::abs(controlled->Im));
	dict->insert("fuse", controlled->FuseFlag);
	dict->insert("epfuse", occupied->EpFuse());
	dict->insert("power_drawn", occupied->EnergyMeter.first);
	dict->insert("power_returned", occupied->EnergyMeter.second);
	// the genset and the traction selector of a dual-mode vehicle
	auto const &genset{controlled->Genset};
	dict->insert("genset_fitted", genset.fitted());
	dict->insert("genset_running", genset.is_active);
	dict->insert("genset_starting", genset.is_cranking);
	dict->insert("genset_rpm", genset.sound_rpm());
	dict->insert("genset_voltage", genset.voltage);
	dict->insert("genset_power", genset.output);
	dict->insert("genset_fuel", genset.fuel_level);
	dict->insert("genset_fuel_capacity", genset.fuel_capacity);
	dict->insert("genset_fault", static_cast<int>(genset.fault));
	dict->insert("traction_mode", controlled->GensetSelected() ? 1 : 0);
	dict->insert("line_current_limit", controlled->inductionMotor.lineCurrentLimiter.Setting());
	dict->insert("supply_voltage_nominal", controlled->SupplySystemsFitted().NominalVoltage());

	// induction motor state data
	std::array<char const *, 10> const TXTT{"fd", "fdt", "fdb", "pd", "pdt", "pdb", "itothv", "1", "2", "3"};
	std::array<char const *, 10> const TXTC{"fr", "frt", "frb", "pr", "prt", "prb", "im", "vm", "ihv", "uhv"};
	std::array<char const *, 10> const TXTD{"enrot", "nrot", "fill_des", "fill_real", "clutch_des", "clutch_real", "water_temp", "oil_press", "engine_temp", "retarder_fill"};
	for (int j = 0; j < 10; ++j)
		dict->insert("eimp_t_" + std::string(TXTT[j]), fEIMParams[0][j]);
	for (int i = 0; i < 8; ++i)
	{
		auto const idx{std::to_string(i + 1)};
		for (int j = 0; j < 10; ++j)
			dict->insert("eimp_c" + idx + "_" + std::string(TXTC[j]), fEIMParams[i + 1][j]);

		for (int j = 0; j < 10; ++j)
			dict->insert("diesel_param_" + idx + "_" + std::string(TXTD[j]), fDieselParams[i + 1][j]);

		dict->insert("eimp_c" + idx + "_ms", bMains[i]);
		dict->insert("eimp_c" + idx + "_cv", fCntVol[i]);
		dict->insert("eimp_c" + idx + "_fuse", bFuse[i]);
		dict->insert("eimp_c" + idx + "_batt", bBatt[i]);
		dict->insert("eimp_c" + idx + "_conv", bConv[i]);
		dict->insert("eimp_c" + idx + "_heat", bHeat[i]);

		dict->insert("eimp_u" + idx + "_pf", bPants[i][0]);
		dict->insert("eimp_u" + idx + "_pr", bPants[i][1]);
		dict->insert("eimp_u" + idx + "_comp_a", bComp[i][0]);
		dict->insert("eimp_u" + idx + "_comp_w", bComp[i][1]);
	}

	dict->insert("compressors_no", (int)bCompressors.size());
	for (int i = 0; i < bCompressors.size(); i++)
	{
		auto const idx{std::to_string(i + 1)};
		dict->insert("compressors_" + idx + "_allow", std::get<0>(bCompressors[i]));
		dict->insert("compressors_" + idx + "_work", std::get<1>(bCompressors[i]));
		dict->insert("compressors_" + idx + "_car_no", std::get<2>(bCompressors[i]));
	}

	bool kier = DynamicObject->DirectionGet() * occupied->CabOccupied() > 0;
	TDynamicObject *p = DynamicObject->GetFirstDynamic(occupied->CabOccupied() < 0 ? VehicleEnd::rear : VehicleEnd::front, Coupling::control);
	insertInverterStates(*dict, p, kier);
	insertCarBrakeStates(*dict, fPress, bBrakes);
	// multi-unit state data
	dict->insert("car_no", iCarNo);
	dict->insert("power_no", iPowerNo);
	dict->insert("unit_no", iUnitNo);

	for (int i = 0; i < 20; i++)
	{
		auto const caridx{std::to_string(i + 1)};
		dict->insert("doors_" + caridx, bDoors[i][0]);
		dict->insert("doors_l_" + caridx, bDoors[i][1]);
		dict->insert("doors_r_" + caridx, bDoors[i][2]);
		dict->insert("doorstep_l_" + caridx, bDoors[i][3]);
		dict->insert("doorstep_r_" + caridx, bDoors[i][4]);
		dict->insert("doors_no_" + caridx, iDoorNo[i]);
		dict->insert(std::format("code_{}", caridx), std::format("{}{}", iUnits[i], cCode[i]));
		dict->insert("car_name" + caridx, asCarName[i]);
		dict->insert("slip_" + caridx, bSlip[i]);
	}
	// ai state data
	auto const *vehicledriver{(DynamicObject->ctOwner != nullptr ? DynamicObject->ctOwner : DynamicObject->Mechanik)};

	dict->insert("velocity_desired", vehicledriver->DesiredVelocity());
	dict->insert("velroad", vehicledriver->RoadVelocity());
	dict->insert("vellimitlast", vehicledriver->LastLimitVelocity());
	dict->insert("velsignallast", vehicledriver->LastSignalVelocity());
	dict->insert("velsignalnext", vehicledriver->NextSignalVelocity());
	dict->insert("velnext", vehicledriver->NextVelocity());
	dict->insert("actualproximitydist", vehicledriver->ProximityDistance());
	// train data
	vehicledriver->TrainTimetable().serialize(dict.get());
	dict->insert("train_atpassengerstop", vehicledriver->AtPassengerStop());
	dict->insert("train_length", vehicledriver->ConsistLength());
	// world state data
	dict->insert("scenario", Global.SceneryFile);
	dict->insert("hours", static_cast<int>(simulation::Time.data().wHour));
	dict->insert("minutes", static_cast<int>(simulation::Time.data().wMinute));
	dict->insert("seconds", static_cast<int>(simulation::Time.second()));
	dict->insert("air_temperature", Global.AirTemperature);
	dict->insert("light_level", Global.fLuminance - std::max(0.f, Global.Overcast - 1.f));

	return dict;
}

int TTrain::RadioChannel() const
{
	return Dynamic()->Mechanik ? Dynamic()->Mechanik->RadioChannel() : 1;
}

void TTrain::SetRadioChannel(int const Channel)
{
	Dynamic()->Mechanik->SetRadioChannel(Channel);
}

double TTrain::EngineVoltage() const
{
	if (controlled->brakes.electrodynamic.on)
	{
		// under the dynamic brake the gauge shows a reading made of the current of the motors
		return std::abs(controlled->Im * 5);
	}
	auto const &circuit = controlled->RList[controlled->MainCtrlActualPos];
	if (circuit.Mn <= 0 || std::abs(controlled->Im) <= 0)
	{
		return 0.0;
	}
	int const x = controlled->TrainType() == train_type::et42 && controlled->Imax == controlled->ImaxHi() ? 1 : 2;
	return x * (std::abs(controlled->EngineVoltage) - circuit.R * std::abs(controlled->Im)) / circuit.Mn;
}

std::string TTrain::Place() const
{
	return std::format("{} {}", name(), iCabn);
}

TTrain::state_t TTrain::get_state() const
{
	using enum VehicleSide;

	auto const &wipers{occupied->wipers};
	auto const &etcs{occupied->atp.Etcs()};
	auto const hasEtcs{occupied->atp.EtcsEquipped()};

	return {
	    btLampkaSHP.GetValue(),
	    btLampkaCzuwaka.GetValue(),
	    btLampkaRadioStop.GetValue(),
	    btLampkaOpory.GetValue(),
	    btLampkaWylSzybki.GetValue(),
	    btLampkaPrzekRozn.GetValue(),
	    btLampkaNadmSil.GetValue(),
	    btLampkaStyczn.GetValue(),
	    btLampkaPoslizg.GetValue(),
	    btLampkaNadmPrzetw.GetValue(),
	    btLampkaPrzetwOff.GetValue(),
	    btLampkaNadmSpr.GetValue(),
	    btLampkaNadmWent.GetValue(),
	    btLampkaWysRozr.GetValue(),
	    btLampkaOgrzewanieSkladu.GetValue(),
	    static_cast<std::uint8_t>(iCabn),
	    btHaslerBrakes.GetValue(),
	    btHaslerCurrent.GetValue(),
	    occupied->SecuritySystem.is_beeping(),
	    btLampkaHVoltageB.GetValue(),
	    fTachoVelocity,
	    static_cast<float>(occupied->air.MainReservoirPressure()),
	    static_cast<float>(occupied->brakePipe.Pressure()),
	    static_cast<float>(occupied->brakes.cylinderPressure),
	    static_cast<float>(pantographUnit->pantographAir.Pressure()),
	    fHVoltage,
	    {fHCurrent[controlled->TrainType() == train_type::emu ? 0 : 1], fHCurrent[2], fHCurrent[3]},
	    static_cast<float>(EngineVoltage()),
	    ggLVoltage.GetValue(),
	    occupied->DistCounter(),
	    static_cast<std::uint8_t>(RadioChannel()),
	    btLampkaSpringBrakeActive.GetValue(),
	    btLampkaNapNastHam.GetValue(),
	    occupied->DirActive > 0,
	    occupied->DirActive < 0,
	    occupied->Doors.instances[occupied->CabOccupied() < 0 ? right : left].open_permit,
	    occupied->Doors.instances[occupied->CabOccupied() < 0 ? right : left].is_open,
	    occupied->Doors.instances[occupied->CabOccupied() < 0 ? left : right].open_permit,
	    occupied->Doors.instances[occupied->CabOccupied() < 0 ? left : right].is_open,
	    occupied->Doors.step_enabled,
	    occupied->lowVoltage.Is24vAvailable(),
	    0,
	    occupied->brakes.pipeLock.locked,
	    btLampkaRadioMessage.GetValue(),
	    pantographUnit->pantographs[VehicleEnd::front].is_active,
	    pantographUnit->pantographs[VehicleEnd::rear].is_active,
	    occupied->LitLights()[cab_to_end()],
	    occupied->LitLights()[Opposite(cab_to_end())],
	    occupied->LightsPos(),
	    occupied->DimmerPosition(),
	    {wipers.SelectorPosition(0), wipers.SelectorPosition(1), wipers.SelectorPosition(2), wipers.SelectorPosition(3)},
	    hasEtcs,
	    physics::EtcsLevelNumber(etcs.Level()),
	    physics::EtcsModeNumber(etcs.Mode()),
	    hasEtcs && etcs.Acknowledgement() != physics::EtcsAcknowledgement::none,
	    controlled->SpeedCtrl(),
	    controlled->IsSpeedCtrlEngaged(),
	    static_cast<float>(controlled->SpeedCtrlValue),
	};
}

bool TTrain::is_eztoer() const
{

	return controlled->TrainType() == train_type::emu && occupied->brakes.config.subsystem == TBrakeSubSystem::ss_ESt && controlled->lowVoltage.Is24vAvailable() == true && controlled->EpFuse() == true &&
	       controlled->DirActive != 0; // od yB
}

// move the master controller to specified position
void TTrain::set_master_controller(double const Position)
{

	auto positionchange{std::min<int>(static_cast<int>(Position), controlled->CoupledCtrl ? controlled->MainCtrlPosNo + controlled->ScndCtrlPosNo() : controlled->MainCtrlPosNo) -
	                    (controlled->CoupledCtrl ? controlled->MainCtrlPos() + controlled->ScndCtrlPos() : controlled->MainCtrlPos())};
	while (positionchange < 0 && true == controlled->DecMainCtrl(1))
	{
		++positionchange;
	}
	while (positionchange > 0 && true == controlled->IncMainCtrl(1))
	{
		--positionchange;
	}
}

// moves train brake lever to specified position, potentially emits switch sound if conditions are met
void TTrain::set_train_brake(double const Position)
{

	auto const originalbrakeposition{static_cast<int>(100.0 * occupied->brakes.HandlePositionSmooth())};
	occupied->BrakeLevelSet(Position);

	if (static_cast<int>(100.0 * occupied->brakes.HandlePositionSmooth()) == originalbrakeposition)
	{
		return;
	}

	// sound feedback if the lever movement activates one of the switches
	if (true == is_eztoer() && false == ((originalbrakeposition / 100 == 0 || originalbrakeposition / 100 >= 5) && (occupied->brakes.HandlePosition() == 0 || occupied->brakes.HandlePosition() >= 5)) && dsbPneumaticSwitch)
	{
		dsbPneumaticSwitch->play();
	}
}

void TTrain::zero_charging_train_brake()
{
	using enum TBrakeHandle;

	if (occupied->brakes.HandlePosition() == -1 && DynamicObject->Controller != AIdriver && Global.iFeedbackMode < 3 &&
	    (occupied->brakes.config.driverValveType == FVel6 || occupied->brakes.config.driverValveType == MHZ_EN57 || occupied->brakes.config.driverValveType == MHZ_K8P))
	{
		// Odskakiwanie hamulce EP
		set_train_brake(0);
	}
}

void TTrain::set_train_brake_speed(TDynamicObject *Vehicle, int const Speed)
{

	// visual feedback
	// GE#679: add setting indicator to vehicle class, for external lever/indicator
	if (true == Vehicle->physics->BrakeDelaySwitch(Speed) && Vehicle == DynamicObject)
	{
		if (ggBrakeProfileCtrl.SubModel != nullptr)
		{
			ggBrakeProfileCtrl.UpdateValue((occupied->brakes.delaySetting & bdelay_R) != 0 ? 2.0 : static_cast<float>(occupied->brakes.delaySetting - 1), dsbSwitch);
		}
		if (ggBrakeProfileG.SubModel != nullptr)
		{
			ggBrakeProfileG.UpdateValue(occupied->brakes.delaySetting == bdelay_G ? 1.0 : 0.0, dsbSwitch);
		}
		if (ggBrakeProfileR.SubModel != nullptr)
		{
			ggBrakeProfileR.UpdateValue((occupied->brakes.delaySetting & bdelay_R) != 0 ? 1.0 : 0.0, dsbSwitch);
		}
	}
}

void TTrain::set_paired_open_motor_connectors_button(bool const State)
{

	if (controlled->TrainType() == train_type::et41 || controlled->TrainType() == train_type::et42)
	{
		using enum VehicleEnd;
		// crude implementation of the button affecting entire unit for multi-unit engines
		// GE#680: rework it into part of standard command propagation system
		if (controlled->Couplers[front].Connected != nullptr && true == controlled->Couplers[front].CouplingFlag.HasAll(Coupling::permanent))
		{
			controlled->Couplers[front].Connected->lineContactors.ForceOpen(State);
		}
		if (controlled->Couplers[rear].Connected != nullptr && true == controlled->Couplers[rear].CouplingFlag.HasAll(Coupling::permanent))
		{
			controlled->Couplers[rear].Connected->lineContactors.ForceOpen(State);
		}
	}
}

// locates nearest vehicle belonging to the consist, or to no train at all
TDynamicObject *TTrain::find_nearest_consist_vehicle(bool freefly, glm::vec3 pos) const
{
	if (!freefly)
		return DynamicObject;

	auto couplerindex{-2}; // scan for vehicle, not any specific coupler
	auto *vehicle{DynamicObject->ABuScanNearestObject(pos, DynamicObject->GetTrack(), 1, 1500, couplerindex)};
	if (vehicle == nullptr)
		vehicle = DynamicObject->ABuScanNearestObject(pos, DynamicObject->GetTrack(), -1, 1500, couplerindex);
	return vehicle;
}

// cab movement update, fixed step part
void TTrain::UpdateCab()
{
	auto const cabindex{occupied->CabOccupied() == -1 ? 2 : occupied->CabOccupied()}; // numer kabiny (-1: kabina B)
	if (cabindex == missingCabIndex)
	{
		// the .mmd has no such cab: the cab loaded in its place stays. The AI drives on from the cab it chose, but a player
		// works the loaded cab, so the vehicle is occupied from that one, as after a cab change: otherwise the reverser of
		// the desk the player sees would drive the vehicle the other way, and the lights and the odometer would follow suit
		if (DynamicObject->Controller == Humandriver && DynamicObject->Mechanik != nullptr && cab_definitions::MoveOccupied(*occupied, iCabn))
		{
			missingCabIndex = -1;
			DynamicObject->Mechanik->DirectionChange();
		}
		return;
	}
	// Ra: przesiadka, jeśli AI zmieniło kabinę (a człon?)...
	if (DynamicObject->Mechanik // może nie być?
	    && DynamicObject->Mechanik->AIControllFlag() && iCabn != cabindex && false == InitializeCab(occupied->CabOccupied(), occupied->TypeName + ".mmd"))
	{
		// a single-desk vehicle may define its one cab only, so this is no fault of the .mmd
		WriteLog(std::format(R"("{}{}.mmd" has no "cab{}definition:" entry, cab{}definition: stays loaded)", DynamicObject->asBaseDir, occupied->TypeName, cabindex, iCabn));
		missingCabIndex = cabindex;
		return;
	}
	iCabn = cabindex;
}

bool TTrain::initializeCabOrFallback(int const CabNo, std::string const &FileName)
{
	missingCabIndex = -1;
	if (InitializeCab(CabNo, FileName))
	{
		return true;
	}
	auto const cabindex{cab_definitions::Index(CabNo)};
	if (auto const cab{cab_definitions::Fallback(CabNo, cab_definitions::Find(FileName, DynamicObject->asBaseDir))}; cab.has_value() && cab_definitions::Index(*cab) != cabindex)
	{
		// a single-desk vehicle may define its one cab only, so this is no fault of the .mmd
		WriteLog(std::format(R"("{}{}" has no "cab{}definition:" entry, cab{}definition: is used instead)", DynamicObject->asBaseDir, FileName, cabindex, cab_definitions::Index(*cab)));
		if (InitializeCab(*cab, FileName))
		{
			missingCabIndex = cabindex;
			return true;
		}
	}
	// no cab in the .mmd at all (a car, say): no cab model and no controls, as it always was
	clearCab();
	iCabn = cabindex;
	return false;
}

void TTrain::add_distance(double const Distance)
{

	auto const meterenabled{m_distancecounter >= 0 && (occupied->lowVoltage.Is24vAvailable() || occupied->lowVoltage.Is110vAvailable())};

	if (true == meterenabled)
	{
		m_distancecounter += static_cast<float>(Distance * Occupied()->CabOccupied());
	}
	else
	{
		m_distancecounter = -1.f;
	}
}

std::array<bool, 3> TTrain::DefinedCabs() const
{
	return cab_definitions::Find(occupied->TypeName + ".mmd", DynamicObject->asBaseDir).defined;
}

bool TTrain::TakeCab(int const Index)
{
	if ((Index < 0) || (Index > 2) || (false == DefinedCabs()[static_cast<std::size_t>(Index)]))
	{
		return false;
	}
	if (Index == iCabn)
	{
		return true;
	}
	// setting up the cab puts the dimmer of the instruments to its default: the player's setting stays
	auto const dimmer{occupied->DimmerPosition()};
	if (false == InitializeCab(cab_definitions::CabNumber(Index), occupied->TypeName + ".mmd"))
	{
		return false;
	}
	Dimmer(dimmer);
	return true;
}

void TTrain::Dimmer(int const Position)
{
	occupied->SetDimmerPosition(Position);
	if (ggModernLightDimSw.SubModel != nullptr)
	{
		ggModernLightDimSw.PutValue(static_cast<float>(Position));
	}
}

bool TTrain::CabChange(int iDirection)
{ // McZapkie-090902: zmiana kabiny 1->0->2 i z powrotem
	if (DynamicObject->Mechanik == nullptr || true == DynamicObject->Mechanik->AIControllFlag())
	{
		// jeśli prowadzi AI albo jest w innym członie
		// jak AI prowadzi, to nie można mu mieszać
		if (std::abs(occupied->CabOccupied() + iDirection) > 1)
			return false; // ewentualna zmiana pojazdu
		occupied->SetCabOccupied(occupied->CabOccupied() + iDirection);
	}
	else
	{ // jeśli pojazd prowadzony ręcznie albo wcale (wagon)
		auto const filename{occupied->TypeName + ".mmd"};
		auto const step{cab_definitions::ChangeStep(occupied->CabOccupied(), iDirection, cab_definitions::Find(filename, DynamicObject->asBaseDir))};
		if (step == 0)
		{
			// the .mmd has no cab that way: the player stays in the cab they are in, or, with a gangway coupled at that end,
			// the caller takes the false as a cue to walk them on to the next vehicle, as at the end of any vehicle
			return false;
		}
		occupied->CabDeactivisationAuto();
		if (occupied->ChangeCab(step) && InitializeCab(occupied->CabOccupied(), filename))
		{
			// zmiana kabiny w ramach tego samego pojazdu
			occupied->CabActivisationAuto(); // załączenie rozrządu (wirtualne kabiny)
			DynamicObject->Mechanik->DirectionChange();
			return true; // udało się zmienić kabinę
		}
		// aktywizacja poprzedniej, bo jeszcze nie wiadomo, czy jakiś pojazd jest
		occupied->CabActivisationAuto();
	}
	return false; // ewentualna zmiana pojazdu
}

void TTrain::DynamicSet(TDynamicObject *d)
{ // taka proteza: chcę podłączyć
	// kabinę EN57 bezpośrednio z
	// silnikowym, aby nie robić tego
	// przez ukrotnienie
	// drugi silnikowy i tak musi być ukrotniony, podobnie jak kolejna jednostka
	// problem się robi ze światłami, które będą zapalane w silnikowym, ale muszą
	// świecić się w rozrządczych
	// dla EZT światła czołowe będą "zapalane w silnikowym", ale widziane z
	// rozrządczych
	// również wczytywanie MMD powinno dotyczyć aktualnego członu
	// problematyczna może być kwestia wybranej kabiny (w silnikowym...)
	// jeśli silnikowy będzie zapięty odwrotnie (tzn. -1), to i tak powinno
	// jeździć dobrze
	// również hamowanie wykonuje się zaworem w członie, a nie w silnikowym...
	DynamicObject = d; // jedyne miejsce zmiany
	controlled = d ? DynamicObject->physics : nullptr; // albo silnikowy w EZT
	occupied = controlled;

	if (DynamicObject == nullptr)
	{
		return;
	}

	controlled = DynamicObject->FindPowered()->physics;
	// a converter found running has started before the player came: its compressor running doesn't overload it
	fConverterTimer = controlled->converter.IsRunning() ? fConverterPrzekaznik : 0.0f;
	secondUnit = nullptr; // gdyby się nic nie znalazło
	if (occupied->Power > 1.0) // dwuczłonowe lub ukrotnienia, żeby nie szukać każdorazowo
	{
		if (occupied->Couplers[1].Connected != nullptr && occupied->Couplers[1].AllowedFlag.HasAny(Coupling::control))
		{ // gdy jest człon od sprzęgu 1, a sprzęg łączony
			// warsztatowo (powiedzmy)
			if (occupied->Couplers[1].Connected->Power > 1.0) // ten drugi ma moc
				secondUnit = occupied->Couplers[1].Connected; // wskaźnik na drugiego
		}
		else if (occupied->Couplers[0].Connected != nullptr && occupied->Couplers[0].AllowedFlag.HasAny(Coupling::control) && occupied->Couplers[0].Connected->Power > 1.0)
		{ // gdy jest człon od sprzęgu 0, a sprzęg łączony, ale ten drugi ma moc
			// warsztatowo (powiedzmy)
			secondUnit = occupied->Couplers[0].Connected; // wskaźnik na drugiego
		}
	}
	// cache nearest unit equipped with pantographs
	{
		auto *lookup{DynamicObject->FindPantographCarrier()};
		// HACK: set pointer to existing vehicle to avoid error checking all over the place
		pantographUnit = lookup != nullptr ? lookup->physics : controlled;
	}
};

namespace
{
// the part of a hand-over the manually driven vehicle goes through both ways: it is left as an unattended one and its AI driver follows the target
void leaveManualCab(TTrain &Train, TDynamicObject *const target)
{
	Train.Occupied()->CabDeactivisation();
	Train.Occupied()->SetCabOccupied(0);
	Train.Occupied()->BrakeLevelSet(Train.Occupied()->brakes.driverValve->GetPos(bh_NP)); // rozwala sterowanie hamulcem GF 04-2016
	Train.Occupied()->SetMainCtrlPos(Train.Occupied()->MainCtrlNoPowerPos());
	Train.Occupied()->SetScndCtrlPos(0);
	// the power a control desk asked for in per cent goes over the position of the controller. left here it would come back with the
	// next driver of this cab, as the desk takes back only what it set in the cab the player is in
	Train.Occupied()->SetEimicAnalog(0.0);
	Train.Dynamic()->MechInside = false;
	Train.Dynamic()->Controller = AIdriver;

	Train.Dynamic()->bDisplayCab = false;
	Train.Dynamic()->ABuSetModelShake({});

	if (Train.Dynamic()->Mechanik)
		Train.Dynamic()->Mechanik->MoveTo(target);
}

// the vehicle gets the driver of its own: the AI one, when there is a driver, or the human one
void seatDriver(TDynamicObject &Vehicle)
{
	Vehicle.MechInside = true;
	if (Vehicle.Mechanik)
	{
		Vehicle.Controller = Vehicle.Mechanik->AIControllFlag();
		Vehicle.Mechanik->DirectionChange();
	}
	else
	{
		Vehicle.Controller = Humandriver;
	}
}

// whether the AI drives the train the vehicle is in, from this vehicle or from another one. the player walking through such a train
// leaves it the cab it drives from: the one they come to may face the other way, and taken over it would turn the motors of the whole
// train round
bool isDrivenByAi(TDynamicObject const &Vehicle)
{
	auto const isAi{[](TController const *Driver) { return Driver != nullptr && Driver->AIControllFlag(); }};
	return isAi(Vehicle.ctOwner) || isAi(Vehicle.Mechanik);
}
} // namespace

void TTrain::MoveToVehicle(TDynamicObject *target)
{
	// > Ra: to nie może być tak robione, to zbytnia proteza jest
	// indeed, too much hacks...
	// GE#686: cleanup
	TTrain *target_train = simulation::Trains.find(target->name());
	if (target_train)
	{
		// let's try to destroy this TTrain and move to already existing one

		if (!Dynamic()->Mechanik || !Dynamic()->Mechanik->AIControllFlag())
		{
			// tylko jeśli ręcznie prowadzony
			// jeśli prowadzi AI, to mu nie robimy dywersji!
			leaveManualCab(*this, target);

			target_train->Occupied()->brakes.pipeLimiterPressure = target_train->Occupied()->brakePipe.Pressure();
			target_train->Occupied()->CabActivisationAuto(false == isDrivenByAi(*target_train->Dynamic())); // załączenie rozrządu (wirtualne kabiny)
			seatDriver(*target_train->Dynamic());
		}
		else
		{
			target_train->Dynamic()->bDisplayCab = false;
			target_train->Dynamic()->ABuSetModelShake({});
		}

		target_train->Dynamic()->ABuSetModelShake({}); // zerowanie przesunięcia przed powrotem?

		// potentially move player
		if (simulation::Train == this)
		{
			simulation::Train = target_train;
			// our local driver may potentially be in external view mode, in which case we shouldn't activate cab visualization
			target_train->Dynamic()->bDisplayCab |= !FreeFlyModeFlag;
		}

		// delete this TTrain
		pending_delete = true;
	}
	else
	{
		// move this TTrain to other dynamic

		// remove TTrain from global list, we're going to change dynamic anyway
		simulation::Trains.detach(Dynamic()->name());

		if (!Dynamic()->Mechanik || !Dynamic()->Mechanik->AIControllFlag())
		{
			// tylko jeśli ręcznie prowadzony
			// jeśli prowadzi AI, to mu nie robimy dywersji!

			leaveManualCab(*this, target);

			DynamicSet(target);

			seatDriver(*Dynamic());

			Occupied()->brakes.pipeLimiterPressure = Occupied()->brakePipe.Pressure();
			Occupied()->CabActivisationAuto(false == isDrivenByAi(*Dynamic())); // załączenie rozrządu (wirtualne kabiny)
		}
		else
		{
			Dynamic()->bDisplayCab = false;
			Dynamic()->ABuSetModelShake({});

			DynamicSet(target);
		}

		{
			auto const filename{Occupied()->TypeName + ".mmd"};
			LoadMMediaFile(filename);
			// the cab the player is in, which isn't the active one when the AI drives
			initializeCabOrFallback(Occupied()->CabOccupied(), filename);
		}

		Dynamic()->ABuSetModelShake({}); // zerowanie przesunięcia przed powrotem?

		if (simulation::Train == this)
		{
			// our local driver may potentially be in external view mode, in which case we shouldn't activate cab visualization
			Dynamic()->bDisplayCab |= !FreeFlyModeFlag;
		}

		// add it back with updated dynamic name
		simulation::Trains.insert(this);
	}
}

// checks whether specified point is within boundaries of the active cab
bool TTrain::point_inside(glm::dvec3 const Point) const
{

	return Point.x >= Cabine[iCabn].CabPos1.x && Point.x <= Cabine[iCabn].CabPos2.x && Point.y >= Cabine[iCabn].CabPos1.y + 0.5 && Point.y <= Cabine[iCabn].CabPos2.y + 1.8 &&
	       Point.z >= Cabine[iCabn].CabPos1.z && Point.z <= Cabine[iCabn].CabPos2.z;
}

glm::dvec3 TTrain::clamp_inside(glm::dvec3 const &Point) const
{

	if (DebugModeFlag)
	{
		return Point;
	}

	// the bounds come from the .mmd as written, and some cabs have them reversed (the B cars of SA134 and 21xM,
	// ET40, 754...); std::clamp is undefined for those and on MSVC makes the camera jump between the two bounds
	// every frame, as its result is fed back here. safe_clamp keeps the camera on the upper bound, as 26.05 did
	return {safe_clamp(Point.x, (double)Cabine[iCabn].CabPos1.x, (double)Cabine[iCabn].CabPos2.x), safe_clamp(Point.y, (double)Cabine[iCabn].CabPos1.y + 0.5, (double)Cabine[iCabn].CabPos2.y + 1.8),
	        safe_clamp(Point.z, (double)Cabine[iCabn].CabPos1.z, (double)Cabine[iCabn].CabPos2.z)};
}

void TTrain::radio_message(sound_source const *Message, int const Channel)
{

	if (auto const soundrange{Message->range()}; soundrange > 0 && glm::length2(Message->location() - glm::dvec3{DynamicObject->GetPosition()}) > sq(soundrange))
	{
		// skip message playback if the receiver is outside of the emitter's range
		return;
	}
	// NOTE: we initiate playback of all sounds in range, in case the user switches on the radio or tunes to the right channel mid-play
	auto const &message{m_radiomessages.emplace_back(Channel, std::make_shared<sound_source>(m_radiosound), ++radioSoundId, audio::renderer.time())};
	// assign sound to the template and play it
	message.sound->copy_sounds(*Message);
	message.sound->gain(radioVolumeHere(message, 1.f)).play();
}

uint16_t TTrain::id()
{
	if (vid == 0)
	{
		static std::uint16_t last_id{0}; // given to the train which asked for one before
		vid = ++last_id;
		WriteLog(std::format("net: assigning id {} to vehicle {}", vid, Dynamic()->name()), logtype::net);
	}
	return vid;
}
namespace
{

// updates trains in range [Start, End)
void update_trains(std::deque<TTrain *> const &Trains, std::size_t const Start, std::size_t const End, double const Dt)
{
	for (std::size_t j = Start; j < End; ++j)
	{
		if (Trains[j])
			Trains[j]->Update(Dt);
	}
}

} // namespace

void train_table::updateAsync(double dt)
{
	const int threads = std::max(1, Global.trainThreads);
	const size_t total = m_items.size();
	const size_t chunkSize = (total + threads - 1) / threads;
	auto const instance{TSubModel::iInstance};

	std::vector<std::jthread> workers;
	std::vector<std::future<void>> results; // przekazują wyjątki z wątków do głównego wątku
	workers.reserve(threads);
	results.reserve(threads);

	for (int i = 0; i < threads; ++i)
	{
		const size_t start = i * chunkSize;
		const size_t end = std::min(start + chunkSize, total);

		if (start >= end)
			break; // brak więcej danych

		// the instance whose animations the gauges set (TSubModel::iInstance, per thread since the walks of the vulkan renderer went on
		// several threads) is the one the main thread set for the driven vehicle
		std::packaged_task<void()> task([this, start, end, dt, instance]() {
			TSubModel::iInstance = instance;
			update_trains(m_items, start, end, dt);
		});
		results.emplace_back(task.get_future());
		workers.emplace_back(std::move(task));
	}

	// Poczekaj aż wszystkie wątki skończą
	for (auto &worker : workers)
		worker.join();

	for (auto &result : results)
		result.get();

	// Teraz kasowanie (tylko w głównym wątku)
	for (TTrain *train : m_items)
	{
		if (!train)
			continue;

		if (train->pending_delete)
		{
			purge(train->Dynamic()->name());
			if (simulation::Train == train)
				simulation::Train = nullptr;
		}
		else if (simulation::Train != train && Global.network_servers.empty() && !Global.network_client)
		{
			purge(train->Dynamic()->name());
		}
	}
}

void train_table::update(double dt)
{
	for (TTrain *train : m_items)
	{
		if (!train)
			continue;

		train->Update(dt);

		if (train->pending_delete)
		{
			purge(train->Dynamic()->name());
			if (simulation::Train == train)
				simulation::Train = nullptr;
		}
		// for single-player destroy non-player trains
		else if (simulation::Train != train && Global.network_servers.empty() && !Global.network_client)
		{
			purge(train->Dynamic()->name());
		}
	}
}

TTrain *train_table::find_id(std::uint16_t const Id) const
{

	if (Id == 0)
	{
		return nullptr;
	}

	for (TTrain *train : m_items)
	{
		if (!train)
		{
			continue;
		}
		if (train->id() == Id)
		{
			return train;
		}
	}
	return nullptr;
}
