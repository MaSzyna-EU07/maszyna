/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the state of a running vehicle in a snapshot of the simulation (simulation/simulationsnapshot.h): what it carries, how it
// moves, what its machinery is set to and the air in its brakes. the list of what's kept is here; it's what a train needs
// to carry on as it was, not every variable of the physics. the keys and their order are those of the snapshots written
// before the state of the vehicle went private, so those still load

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/brakes.h"
#include "simulation/simulationsnapshot.h"
#include "utilities/globalsimulation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace snap = simulation::snapshot;

namespace
{

// keys of the parts a vehicle has two of, or a few: "pant0valve", "door1open"
std::string indexed(std::string_view const Part, int const Index, std::string_view const Key)
{
	return std::format("{}{}{}", Part, Index, Key);
}

// the pressures a valve of the driver keeps, under the keys "<name>0", "<name>1"...
void capture_handle(snap::record &Entry, std::string_view const Name, TDriverHandle &Handle)
{
	std::vector<double> values;
	for (auto const *pressure : Handle.pressures())
		values.emplace_back(*pressure);
	Entry.set_numbers(Name, values);
	if (auto const release{Handle.ReleaseState()}; false == release.empty())
	{
		values.clear();
		for (auto const *value : release)
			values.emplace_back(*value);
		Entry.set_numbers(std::format("{}release", Name), values);
	}
	Entry.set(std::format("{}time", Name), (Handle.Time ? 1 : 0) | (Handle.TimeEP ? 2 : 0));
}

// the numbers of the entry put where the valve keeps them; those of another kind of valve mean nothing to this one
void apply_numbers(snap::record const &Entry, std::string_view const Key, std::vector<double *> const &Places)
{
	if (auto const values{Entry.numbers(Key)}; values.size() == Places.size())
	{
		for (std::size_t index{0}; index < values.size(); ++index)
			*Places[index] = values[index];
	}
}

void apply_handle(snap::record const &Entry, std::string_view const Name, TDriverHandle &Handle)
{
	apply_numbers(Entry, Name, Handle.pressures());
	apply_numbers(Entry, std::format("{}release", Name), Handle.ReleaseState());
	if (auto time{0}; Entry.get(std::format("{}time", Name), time))
	{
		Handle.Time = (time & 1) != 0;
		Handle.TimeEP = (time & 2) != 0;
	}
}

// the three states of a device as one number: 1 allowed to run, 2 told to stop, 4 running
template <typename Device_> int device_state(Device_ const &Device)
{
	return (Device.is_enabled ? 1 : 0) | (Device.is_disabled ? 2 : 0) | (Device.is_active ? 4 : 0);
}

template <typename Device_> void device_state(Device_ &Device, int const State)
{
	Device.is_enabled = (State & 1) != 0;
	Device.is_disabled = (State & 2) != 0;
	Device.is_active = (State & 4) != 0;
}

template <typename Device_> void capture_device(snap::record &Entry, std::string_view const Key, Device_ const &Device)
{
	Entry.set(Key, device_state(Device));
}

template <typename Device_> void apply_device(snap::record const &Entry, std::string_view const Key, Device_ &Device)
{
	if (auto state{0}; Entry.get(Key, state))
		device_state(Device, state);
}

// what a door is told to do, as one number: 1 permit, 2 local open, 4 local close, 8 remote open, 16 remote close
int door_inputs(physics::basic_door const &Door)
{
	return (Door.open_permit ? 1 : 0) | (Door.local_open ? 2 : 0) | (Door.local_close ? 4 : 0) | (Door.remote_open ? 8 : 0) | (Door.remote_close ? 16 : 0);
}

// what a door does, as one number: 1 closed with its step, 2 the door itself closed, 4 closing, 8 opening, 16 open,
// 32 step folding, 64 step unfolding
int door_outputs(physics::basic_door const &Door)
{
	return (Door.is_closed ? 1 : 0) | (Door.is_door_closed ? 2 : 0) | (Door.is_closing ? 4 : 0) | (Door.is_opening ? 8 : 0) | (Door.is_open ? 16 : 0) |
	       (Door.step_folding ? 32 : 0) | (Door.step_unfolding ? 64 : 0);
}

void apply_door(physics::basic_door &Door, snap::record const &Entry, int const Index)
{
	if (auto inputs{0}; Entry.get(indexed("door", Index, "in"), inputs))
	{
		Door.open_permit = (inputs & 1) != 0;
		Door.local_open = (inputs & 2) != 0;
		Door.local_close = (inputs & 4) != 0;
		Door.remote_open = (inputs & 8) != 0;
		Door.remote_close = (inputs & 16) != 0;
	}
	if (auto outputs{0}; Entry.get(indexed("door", Index, "out"), outputs))
	{
		Door.is_closed = (outputs & 1) != 0;
		Door.is_door_closed = (outputs & 2) != 0;
		Door.is_closing = (outputs & 4) != 0;
		Door.is_opening = (outputs & 8) != 0;
		Door.is_open = (outputs & 16) != 0;
		Door.step_folding = (outputs & 32) != 0;
		Door.step_unfolding = (outputs & 64) != 0;
	}
	Entry.get(indexed("door", Index, "position"), Door.position);
	Entry.get(indexed("door", Index, "step"), Door.step_position);
	Entry.get(indexed("door", Index, "timer"), Door.auto_timer);
	Entry.get(indexed("door", Index, "closedelay"), Door.close_delay);
	Entry.get(indexed("door", Index, "opendelay"), Door.open_delay);
}

// the air of a reservoir: what it holds and, when there's any, the flow it has taken since it last acted. a flow
// added late in a step (the feed of the brake reservoir from the main pipe) waits there for the next one
void capture_reservoir(snap::record &Entry, std::string const &Key, TReservoir const &Reservoir)
{
	Entry.set(Key, Reservoir.GetVol());
	if (Reservoir.GetPendingFlow() != 0.0)
		Entry.set(Key + "flow", Reservoir.GetPendingFlow());
}

bool apply_reservoir(TReservoir &Reservoir, snap::record const &Entry, std::string const &Key)
{
	auto volume{0.0};
	if (false == Entry.get(Key, volume))
		return false;
	Reservoir.SetVol(volume, Entry.value(Key + "flow", 0.0));
	return true;
}

// the figures of an induction motor drive, which each step goes on from, in the order of the eimv table they were kept
// in before (eimv_FMAXMAX .. eimv_Fful), which is the order of the snapshot
template <typename State_> auto induction_motor_figures(State_ &State)
{
	return std::array{&State.absoluteMaxForce, &State.maxForce, &State.slipShare, &State.slipFrequency, &State.supplyFrequency, &State.voltage,
	                  &State.flux, &State.torqueCurrent, &State.fieldCurrent, &State.torque, &State.force, &State.lineCurrent,
	                  &State.mechanicalPower, &State.electricalPower, &State.efficiency, &State.criticalFrequency, &State.linkVoltage,
	                  &State.powerLimit, &State.forceDemand, &State.currentLimit, &State.fullForce};
}

} // namespace

struct physics::Vehicle::snapshot_members
{
	// the state of the parts of the vehicle the snapshot keeps, as plain values: taken from the parts for a save and
	// for a load, and put back into them once the load has set what the entry has
	struct parts
	{
		LowVoltageSupply::Snapshot lowVoltage;
		bool heating{false};
		bool heatingAllow{false};
		LineBreaker::Snapshot lineBreaker;
		LineContactors::Snapshot lineContactors;
		ProtectionRelays::Snapshot protection;
		PowerConverter::Snapshot converter;
		double pantographFrontVoltage{0.0};
		double pantographRearVoltage{0.0};
		double pantographSupplyVoltage{0.0};
		bool pantographsAllDown{false};
		PantographAir::Snapshot pantographAir;
		AirCompressor::Snapshot compressor;
		AirSupply::Snapshot air;
		Wipers::Snapshot wipers;
		double brakePipePressure{0.0};
		double mainPipePressure{0.0};
		int handlePosition{0};
		double handlePositionReal{0.0};
		double handleCapPosition{0.0};
		double handlePositionSmooth{0.0};
		double independentPosition{0.0};
		double independentPositionEim{0.0};
		int handBrakePosition{0};
		// the sets of flags, by their numbers
		int damage{0};
		int equipmentFaults{0};
	};

	static parts take(Vehicle const &V)
	{
		parts P;
		P.lowVoltage = V.lowVoltage.TakeSnapshot();
		P.heating = V.trainHeating.IsOn();
		P.heatingAllow = V.trainHeating.IsAllowed();
		P.lineBreaker = V.lineBreaker.TakeSnapshot();
		P.lineContactors = V.lineContactors.TakeSnapshot();
		P.protection = V.protection.TakeSnapshot();
		P.converter = V.converter.TakeSnapshot();
		P.pantographFrontVoltage = V.pantographCircuit.FrontVoltage();
		P.pantographRearVoltage = V.pantographCircuit.RearVoltage();
		P.pantographSupplyVoltage = V.pantographCircuit.SupplyVoltage();
		P.pantographsAllDown = V.pantographCircuit.AllDown();
		P.pantographAir = V.pantographAir.TakeSnapshot();
		P.compressor = V.air.compressor.TakeSnapshot();
		P.air = V.air.TakeSnapshot();
		P.wipers = V.wipers.TakeSnapshot();
		P.brakePipePressure = V.brakePipe.Pressure();
		P.mainPipePressure = V.mainPipe.Pressure();
		P.handlePosition = V.brakes.HandlePosition();
		P.handlePositionReal = V.brakes.HandlePositionReal();
		P.handleCapPosition = V.brakes.HandleCapPosition();
		P.handlePositionSmooth = V.brakes.HandlePositionSmooth();
		P.independentPosition = V.brakes.IndependentPosition();
		P.independentPositionEim = V.brakes.IndependentPositionEim();
		P.handBrakePosition = V.brakes.HandBrakePosition();
		P.damage = V.DamageFlag.Bits();
		P.equipmentFaults = V.equipmentFaults.Bits();
		return P;
	}

	static void put(Vehicle &V, parts const &P)
	{
		V.lowVoltage.RestoreSnapshot(P.lowVoltage);
		V.trainHeating.SetOn(P.heating);
		V.trainHeating.Allow(P.heatingAllow);
		V.lineBreaker.RestoreSnapshot(P.lineBreaker);
		V.lineContactors.RestoreSnapshot(P.lineContactors);
		V.protection.RestoreSnapshot(P.protection);
		V.converter.RestoreSnapshot(P.converter);
		V.pantographCircuit.SetFrontVoltage(P.pantographFrontVoltage);
		V.pantographCircuit.SetRearVoltage(P.pantographRearVoltage);
		V.pantographCircuit.SetSupplyVoltage(P.pantographSupplyVoltage);
		V.pantographCircuit.SetAllDown(P.pantographsAllDown);
		V.pantographAir.RestoreSnapshot(P.pantographAir);
		V.air.compressor.RestoreSnapshot(P.compressor);
		V.air.RestoreSnapshot(P.air);
		V.wipers.RestoreSnapshot(P.wipers);
		V.brakePipe.SetPressure(P.brakePipePressure);
		V.mainPipe.SetPressure(P.mainPipePressure);
		V.brakes.SetHandlePosition(P.handlePosition);
		V.brakes.SetHandlePositionReal(P.handlePositionReal);
		V.brakes.SetHandleCapPosition(P.handleCapPosition);
		V.brakes.SetHandlePositionSmooth(P.handlePositionSmooth);
		V.brakes.SetIndependentPosition(P.independentPosition);
		V.brakes.SetIndependentPositionEim(P.independentPositionEim);
		V.brakes.SetHandBrakePosition(P.handBrakePosition);
		// as the snapshot had them, without what setting them anew sets going (SetEquipmentFaults())
		V.DamageFlag = DamageSet::FromBits(P.damage);
		V.equipmentFaults = EquipmentFaultSet::FromBits(P.equipmentFaults);
	}

	// the plain values the snapshot keeps under a key each, by groups in the order of the entry. Vehicle_ and Parts_ are
	// const for a save; Visit takes the key and the variable

	// what the vehicle does: its movement, as the physics left it at the end of the step
	template <typename Vehicle_, typename Parts_, typename Visit_> static void motion(Vehicle_ &V, Parts_ &, Visit_ const &Visit)
	{
		Visit("v", V.travelSpeed);
		Visit("vel", V.Vel);
		Visit("acc", V.accS);
		Visit("accv", V.accSVBased);
		Visit("nrot", V.nrotValue);
		Visit("distance", V.distCounter);
		Visit("movelen", V.moveLength);
	}

	// forces, moments and powers a step reads before it works them out anew, as it left them
	template <typename Vehicle_, typename Parts_, typename Visit_> static void forces(Vehicle_ &V, Parts_ &, Visit_ const &Visit)
	{
		Visit("enginepower", V.EnginePower);
		Visit("ft", V.ft);
		Visit("fw", V.Fw);
		Visit("mm", V.motorMoment);
		Visit("mw", V.Mw);
		Visit("fb", V.brakingForce);
		Visit("ff", V.Ff);
		Visit("ftrain", V.FTrain);
		Visit("fstand", V.FStand);
		Visit("ftotal", V.FTotal);
		Visit("unitbrakeforce", V.brakes.unitForce);
		Visit("ntotal", V.Ntotal);
		Visit("totalcurrent", V.TotalCurrent);
		Visit("dl", V.dL);
		Visit("nroteps", V.nrot_eps);
		Visit("accn", V.accN);
		Visit("accvert", V.accVert);
		Visit("dizeltorque", V.diesel.torque);
		Visit("dizelpower", V.diesel.power);
		Visit("dizeldeltaomega", V.diesel.clutchSlip);
		Visit("dizelnold", V.diesel.previousRevolutions);
		Visit("dizelnregmin", V.diesel.governorMinRevolutions);
		Visit("dizelnregmax", V.diesel.governorMaxRevolutions);
		Visit("hydrotorquein", V.torqueConverter.torqueIn);
		Visit("hydrotorqueout", V.torqueConverter.torqueOut);
		Visit("hydrotmratio", V.torqueConverter.torqueRatio);
		Visit("hydrorequest", V.torqueConverter.request);
		Visit("retarderfill", V.retarder.fill);
		Visit("retardertorque", V.retarder.torque);
		Visit("retarderrequest", V.retarder.request);
		Visit("retardern", V.retarder.revolutions);
		Visit("eimvpr", V.inductionMotor.forceShare);
		Visit("eimicstep", V.eimic_step_progress);
		Visit("eimicspeedctrl", V.eimicSpeedCtrlValue);
		Visit("eimicspeedctrlintegral", V.eimicSpeedCtrlIntegral);
		Visit("newspeed", V.newSpeed);
		Visit("speedctrltimer", V.SpeedCtrlTimer);
		Visit("vadd", V.Vadd);
		Visit("medepvctime", V.brakes.blending.epCorrectionTimer);
		Visit("mededdelay", V.brakes.blending.edDelayTimer);
		// the ED brake of a unit handed over to the EP one before a stop
		Visit("mededfadetime", V.brakes.blending.edFadeTime);
		Visit("mededfadeforce", V.brakes.blending.edFadeForce);
		Visit("mededfadingage", V.brakes.blending.edFadingAge);
		// how long power has been asked for, which lets the holding brake of a unit go after its delay
		Visit("stopbrakereleasetimer", V.brakes.holding.releaseTimer);
		Visit("stopbraketractionlimit", V.brakes.holding.tractionLimit);
	}

	// positions of the controllers
	template <typename Vehicle_, typename Parts_, typename Visit_> static void positions(Vehicle_ &V, Parts_ &P, Visit_ const &Visit)
	{
		Visit("mainctrl", V.mainCtrlPos);
		Visit("scndctrl", V.scndCtrlPos);
		Visit("mainctrlactual", V.MainCtrlActualPos);
		Visit("scndctrlactual", V.ScndCtrlActualPos);
		Visit("diractive", V.DirActive);
		Visit("dirabsolute", V.DirAbsolute);
		Visit("cabactive", V.CabActive);
		Visit("caboccupied", V.cabOccupied);
		Visit("lightspos", V.lightsPos);
		Visit("compressorlistpos", P.compressor.listPosition);
		Visit("wiperswitchpos", P.wipers.selector);
		// the switches of the wipers that have their own
		for (auto wiper{0}; wiper < Wipers::controlCount; ++wiper)
		{
			Visit(std::format("wiperswitchpos{}", wiper + 1), P.wipers.selectors[wiper]);
		}
		Visit("pulseforcecount", V.PulseForceCount);
		Visit("loadstatus", V.loadStatus);
		Visit("brakectrl", P.handlePosition);
		Visit("manualbrake", P.handBrakePosition);
		Visit("brakedelay", V.brakes.delaySetting);
		Visit("brakeopmode", V.brakes.operatingMode);
		Visit("doubletr", V.DoubleTr);
		Visit("damage", P.damage);
		Visit("enginedamage", P.equipmentFaults);
		Visit("warningsignal", V.warningSignal);
		Visit("dimmer", V.modernDimmerPosition);
		// the selectors of the pantographs of the two cabs
		Visit("pantselector0", V.pantographCircuit.presets.second[VehicleEnd::front]);
		Visit("pantselector1", V.pantographCircuit.presets.second[VehicleEnd::rear]);
		Visit("tuhexstage", V.TUHEX_StageActual);
	}

	// continuous settings, timers of the devices and the state of the engine
	template <typename Vehicle_, typename Parts_, typename Visit_> static void levels(Vehicle_ &V, Parts_ &P, Visit_ const &Visit)
	{
		Visit("brakectrlr", P.handlePositionReal);
		Visit("brakectrl2", P.handleCapPosition);
		Visit("brakectrlf", P.handlePositionSmooth);
		Visit("localbrake", P.independentPosition);
		Visit("localbrakeeim", P.independentPositionEim);
		Visit("dynamicbrakectrl", V.brakes.electrodynamic.controllerPosition);
		Visit("eimic", V.eimic);
		Visit("eimicanalog", V.eimicAnalog);
		Visit("eimicreal", V.eimicReal);
		Visit("eimlocalbrake", V.eim_localbrake);
		Visit("anpos", V.anPos);
		Visit("speedctrl", V.SpeedCtrlValue);
		Visit("mainsinit", P.lineBreaker.initCountdown);
		Visit("converterdelay", P.converter.startDelayTimer);
		Visit("compressorpowertime", P.compressor.powerTime);
		Visit("wheelflat", V.wheelFlat);
		Visit("brakeslippingtimer", V.brakes.antiSlipTimer);
		Visit("pulseforce", V.PulseForce);
		Visit("pulseforcetimer", V.PulseForceTimer);
		Visit("lastloadchangetime", V.LastLoadChangeTime);
		Visit("brvtimer", V.brakes.electrodynamic.resistorFansTimer);
		Visit("epforce", V.EpForce);
		Visit("lastrelaytime", P.lineContactors.lastSwitchTime);
		Visit("lastswitchingtime", V.LastSwitchingTime);
		Visit("batteryvoltage", P.lowVoltage.batteryVoltage);
		Visit("power24vvoltage", P.lowVoltage.power24vVoltage);
		Visit("enginevoltage", V.EngineVoltage);
		Visit("enrot", V.enrot);
		Visit("im", V.Im);
		Visit("itot", V.Itot);
		Visit("rventrot", V.RventRot);
		Visit("sand", V.Sand);
		Visit("dizelfill", V.diesel.fill);
		Visit("dizelengage", V.diesel.clutchPressure);
		Visit("dizelengagestate", V.diesel.clutchState);
		Visit("dizelgear", V.diesel.automaticGearShift);
		Visit("dizelfiring", V.diesel.firingCountdown);
		Visit("hydrofill", V.torqueConverter.fill);
		Visit("hydronin", V.torqueConverter.revolutionsIn);
		Visit("hydronout", V.torqueConverter.revolutionsOut);
		Visit("hydrolockuprate", V.torqueConverter.lockupRate);
		Visit("eangle", V.eAngleValue);
		Visit("fuelrate", V.diesel.fuelConsumptionActual);
		Visit("fuelused", V.diesel.fuelConsumedTotal);
		for (auto wiper{0}; wiper < physics::Wipers::controlCount; ++wiper)
		{
			Visit(std::format("wiperreducer{}", wiper + 1), P.wipers.reducerSettings[wiper]);
		}
	}

	// switches, levers and what they've set going
	template <typename Vehicle_, typename Parts_, typename Visit_> static void switches(Vehicle_ &V, Parts_ &P, Visit_ const &Visit)
	{
		Visit("battery", P.lowVoltage.batteryOn);
		Visit("mains", P.lineBreaker.closed);
		Visit("converterallow", P.converter.allow);
		Visit("converterallowlocal", P.converter.allowLocal);
		Visit("converter", P.converter.running);
		Visit("compressorallow", P.compressor.allow);
		Visit("compressorallowlocal", P.compressor.allowLocal);
		Visit("compressor", P.compressor.running);
		Visit("compressorlock", P.compressor.governorLock);
		Visit("pantcompressor", P.pantographAir.compressorRunning);
		for (auto wiper{0}; wiper < Wipers::controlCount; ++wiper)
		{
			Visit(std::format("wipercutoff{}", wiper + 1), P.wipers.cutOff[wiper]);
		}
		Visit("heatingallow", P.heatingAllow);
		Visit("heating", P.heating);
		Visit("cabmaster", V.cabMaster);
		Visit("alarmchain", V.brakes.alarmChain);
		Visit("radiostop", V.radioStopFlag);
		Visit("radio", V.radio);
		Visit("radiofuse", V.radioFuse);
		Visit("signalling", V.signalling);
		Visit("emergencyvalveopen", V.brakes.emergencyValve.open);
		Visit("lockpipe", V.brakes.pipeLock.locked);
		Visit("unlockpipe", V.brakes.pipeLock.unlockPressed);
		Visit("departuresignal", V.departureSignalOn);
		Visit("sanddoseauto", V.SandDoseAuto);
		Visit("sanddoseautoallow", V.SandDoseAutoAllow);
		Visit("inspectorcutout", V.brakes.cutOutByInspector);
		Visit("physicactivation", V.physicActivation);
		Visit("epfuse", V.epFuse);
		Visit("shuntmode", V.ShuntMode);
		Visit("mededfading", V.brakes.blending.edFading);
		Visit("pantkurek3", P.pantographAir.connectedToMainReservoir);
		Visit("pantswitch", P.pantographAir.pressureSwitchActive);
		Visit("pantlock", P.pantographAir.pressureLockActive);
		Visit("pantalldown", P.pantographsAllDown);
		Visit("sanddose", V.sandDose);
		Visit("sanddosemanual", V.SandDoseManual);
		Visit("dynamicbrake", V.brakes.electrodynamic.on);
		Visit("stlinswitchoff", P.lineContactors.forcedOpen);
		Visit("power110v", P.lowVoltage.power110vAvailable);
		Visit("power24v", P.lowVoltage.power24vAvailable);
		// prepared for being hauled dead: the scenery sets it, a switch of the physics can change it
		Visit("pulleemode", V.pulleeMode);
		// the fans of the resistors forced on, the mirrors kept folded, the water circuits of a diesel joined
		Visit("rventforceon", V.rventForceOn);
		Visit("mirrorsfolded", V.mirrorForbidden);
		Visit("watercircuitslink", V.waterCircuitsLink);
	}

	// relays and contactors
	template <typename Vehicle_, typename Parts_, typename Visit_> static void relays(Vehicle_ &V, Parts_ &P, Visit_ const &Visit)
	{
		Visit("fuse", V.FuseFlag);
		Visit("convovld", P.converter.overloaded);
		Visit("groundrelay", P.protection.ground);
		Visit("stlin", P.lineContactors.closed);
		Visit("resistors", V.ResistorsFlag);
		Visit("novoltrelay", P.protection.noVoltage);
		Visit("overvoltrelay", P.protection.overvoltage);
		Visit("pressureswitch", P.protection.pressureSwitch);
		Visit("pressureswitchpipe", P.protection.pipeTripped);
		Visit("delayctrl", V.delayCtrlFlag);
		Visit("autorelay", V.autoRelayFlag);
		Visit("slipping", V.slippingWheels);
		Visit("dizelstartup", V.diesel.startupRequested);
		Visit("dizelignition", V.diesel.ignitionRequested);
		Visit("dizelspinup", V.diesel.spinningUp);
		Visit("hydrolockup", V.torqueConverter.lockedUp);
		Visit("retarderclutch", V.retarder.clutchActive);
		Visit("dynamicbrakeemu", V.brakes.electrodynamic.emuWorking);
		Visit("tuhexreschange", V.TUHEX_ResChange);
		Visit("tuhexactive", V.TUHEX_Active);
	}

	// the air: pressures and volumes the physics keeps itself. the reservoirs of the brake valve come apart from these
	template <typename Vehicle_, typename Parts_, typename Visit_> static void air(Vehicle_ &V, Parts_ &P, Visit_ const &Visit)
	{
		Visit("pipe", P.brakePipePressure);
		Visit("pipeeqvt", V.brakes.equivalentPipePressure);
		Visit("cntrlpipe", V.brakes.controlReservoirPressure);
		Visit("scndpipe", P.mainPipePressure);
		Visit("brakepress", V.brakes.cylinderPressure);
		Visit("locbrakepress", V.brakes.independentCylinderPressure);
		Visit("pipebrakepress", V.brakes.pipeCylinderPressure);
		Visit("volume", V.brakes.reservoirAir);
		Visit("compressedvolume", P.air.compressedVolume);
		Visit("compressorpress", P.air.mainReservoirPressure);
		Visit("suspensionair", P.air.suspensionAir);
		Visit("limpipe", V.brakes.pipeLimiterPressure);
		Visit("actflowspeed", V.actFlowSpeed);
		Visit("pantvolume", P.pantographAir.volume);
		Visit("pantpress", P.pantographAir.pressure);
	}

	// the positions a controller or a switch of the vehicle can take. they index tables of the vehicle (the resistors of
	// the start by the master controller, the settings of the compressor, the lights, the wipers), so a position of the
	// file past them is brought within them: a file edited by hand, or a vehicle definition with fewer positions since
	static std::pair<int, int> position_range(Vehicle const &V, std::string_view const Key)
	{
		if (Key == "mainctrl")
			return {0, std::clamp(V.MainCtrlPosNo, 0, ResArraySize)};
		if (Key == "mainctrlactual")
			return {0, std::clamp(std::max(V.MainCtrlPosNo, V.RlistSize), 0, ResArraySize - 1)};
		if (Key == "scndctrl" || Key == "scndctrlactual")
			return {0, std::max(V.scndCtrlPosNo, 0)};
		if (Key == "diractive" || Key == "dirabsolute" || Key == "cabactive" || Key == "caboccupied")
			return {-1, 1};
		if (Key == "lightspos")
			return {0, std::clamp(V.LightsPosNo, 0, static_cast<int>(std::size(V.Lights[0])))};
		if (Key == "compressorlistpos")
			return {0, std::clamp(V.air.compressor.config.listPositions, 0, static_cast<int>(std::size(V.air.compressor.config.list[0])) - 1)};
		if (Key.starts_with("wiperswitchpos"))
			return {0, static_cast<int>(std::size(V.wipers.config.schemes)) - 1};
		if (Key == "brakectrl")
			return {-2, std::max(V.brakes.config.handlePositions, 0)};
		if (Key == "manualbrake")
			return {0, ManualBrakePosNo};
		if (Key == "brakeopmode")
			return {bom_PS, bom_MED};
		if (Key == "dimmer")
			return {0, std::max(static_cast<int>(V.dimPositions.size()) - 1, 0)};
		if (Key.starts_with("pantselector"))
			return {0, std::max(static_cast<int>(V.pantographCircuit.presets.first.size()) - 1, 0)};
		return {std::numeric_limits<int>::min(), std::numeric_limits<int>::max()};
	}

	// how large a measure of the entry may be, either way: far past what any vehicle reaches, but low enough for the step
	// after it not to look for things along the tracks without an end
	static double measure_limit(std::string_view const Key)
	{
		using namespace std::string_view_literals;
		// speeds [m/s, km/h, 1/s] and the way of one step [m]
		if (constexpr std::array speeds{"v"sv, "vel"sv, "nrot"sv, "newspeed"sv, "movelen"sv}; std::ranges::find(speeds, Key) != speeds.end())
			return 5e3;
		if (constexpr std::array accelerations{"acc"sv, "accv"sv, "accn"sv, "accvert"sv, "nroteps"sv}; std::ranges::find(accelerations, Key) != accelerations.end())
			return 1e5;
		if (constexpr std::array forces{"ft"sv, "fw"sv, "fb"sv, "ff"sv, "ftrain"sv, "fstand"sv, "ftotal"sv, "unitbrakeforce"sv};
		    std::ranges::find(forces, Key) != forces.end())
			return most_force;
		return 1e12;
	}

	// the largest force a snapshot gives a vehicle [N]
	static constexpr double most_force{1e9};

	// the continuous positions of the valve of the driver, which index its tables just as the whole ones do. empty for any
	// other measure
	static std::optional<std::pair<double, double>> handle_range(Vehicle const &V, std::string_view const Key)
	{
		if (Key == "brakectrl2")
			return std::pair{-1.5, 2.0}; // the cap of the valve
		if (Key != "brakectrlr" && Key != "brakectrlf")
			return std::nullopt;
		// a valve without a table of its positions tells 0 of each of them
		auto const last{V.brakes.driverValve != nullptr ? V.brakes.driverValve->GetPos(bh_MAX) : 0.0};
		return std::pair{-2.0, last > 0.0 ? last : static_cast<double>(std::max(V.brakes.config.handlePositions, 0))};
	}

	// a value of the entry into the variable, a measure within its limits
	template <typename Value_> static void load_value(Vehicle const &V, snap::record const &Entry, std::string_view const Key, Value_ &Value)
	{
		if constexpr (std::is_floating_point_v<Value_>)
		{
			if (auto const handle{handle_range(V, Key)}; handle.has_value())
			{
				Entry.get_clamped(Key, Value, static_cast<Value_>(handle->first), static_cast<Value_>(handle->second));
				return;
			}
			auto const limit{static_cast<Value_>(measure_limit(Key))};
			Entry.get(Key, Value, -limit, limit);
		}
		else
			Entry.get(Key, Value);
	}

	// the switch of the threshold of the motor overload relay (high for a heavy start), the threshold in force, which waits for
	// the series connection of the motors to go up, and the current the automatic start notches up below. kept as which of the
	// two of the vehicle it is, and only for a vehicle which has two
	static void capture_overload_relay(snap::record &Entry, Vehicle const &V)
	{
		if (V.imaxHi > V.imaxLo)
			Entry.set("overloadrelayhigh", (V.motorOverloadRelayHighThreshold ? 1 : 0) | (V.IsMotorOverloadRelayHighThresholdOn() ? 2 : 0));
		if (V.IminHi > V.IminLo)
			Entry.set("startcurrenthigh", V.imin == V.IminHi);
	}
	// the traction of an induction motor drive cut off over a speed, and its shunting mode: only for a vehicle which has them
	static void capture_traction_cut(snap::record &Entry, Vehicle const &V)
	{
		if (V.tractionCut.config.speed > 0.0)
			Entry.set("tractioncut", V.tractionCut.IsTripped());
		if (V.tractionCut.HasShuntMode())
			Entry.set("shuntdrive", V.ShuntDriveOn());
	}
	static void apply_traction_cut(Vehicle &V, snap::record const &Entry)
	{
		if (bool tripped{false}; V.tractionCut.config.speed > 0.0 && Entry.get("tractioncut", tripped))
			V.tractionCut.Restore(tripped);
		if (bool shunting{false}; V.tractionCut.HasShuntMode() && Entry.get("shuntdrive", shunting))
			V.motorOverloadRelayHighThreshold = shunting;
	}
	static void apply_overload_relay(Vehicle &V, snap::record const &Entry)
	{
		if (int relay{0}; V.imaxHi > V.imaxLo && Entry.get("overloadrelayhigh", relay))
		{
			V.motorOverloadRelayHighThreshold = (relay & 1) != 0;
			V.Imax = (relay & 2) != 0 ? V.imaxHi : V.imaxLo;
		}
		if (bool high{false}; V.IminHi > V.IminLo && Entry.get("startcurrenthigh", high))
			V.imin = high ? V.IminHi : V.IminLo;
	}

	// what the driver or the vehicle switches of the parts only some vehicles have: kept only for those, so the snapshots of
	// the others stay as they were
	static void capture_options(snap::record &Entry, Vehicle const &V, parts const &P)
	{
		if (V.air.compressor.config.secondPressure > 0.0)
			Entry.set("compressorsecond", P.compressor.secondRunning);
		if (V.inductionMotor.braking.driverLimit > 0.0)
			Entry.set("edlimit", V.inductionMotor.brakingLimited);
		if (V.inductionMotor.traction.powerByVoltage.IsDefined())
			Entry.set("supplyvoltage", V.inductionMotor.supplyVoltage);
	}
	static void apply_options(Vehicle &V, parts &P, snap::record const &Entry)
	{
		if (V.air.compressor.config.secondPressure > 0.0)
			Entry.get("compressorsecond", P.compressor.secondRunning);
		if (V.inductionMotor.braking.driverLimit > 0.0)
			Entry.get("edlimit", V.inductionMotor.brakingLimited);
		if (V.inductionMotor.traction.powerByVoltage.IsDefined())
			load_value(V, Entry, "supplyvoltage", V.inductionMotor.supplyVoltage);
	}

	// the electric circuits of the vehicle, and what it gives and takes through its power couplings: each step starts
	// from what the one before left there
	// the parts of a diesel-electric's physics of the SM31 (DieselTorqueModel, DEGenUI, the relays of RelayType 3, the motor
	// disconnector, AdhesionModel=Polach): kept only for a vehicle which has them, so others' snapshots stay as they were
	static void capture_dieselelectric(snap::record &Entry, Vehicle const &V)
	{
		if (V.dieselGovernor.config.enabled)
		{
			auto const governor{V.dieselGovernor.Save()};
			Entry.set_numbers("governor", std::vector<double>{governor.engaged ? 1.0 : 0.0, governor.integral, governor.rack, governor.setRevolutions, governor.boost});
		}
		if (V.dieselGenerator.HasTables())
		{
			auto const generator{V.dieselGenerator.Save()};
			std::vector numbers{generator.excitation, generator.field, generator.loadRegulator, generator.filteredPower,
			                    static_cast<double>(generator.position), generator.current, generator.emergency ? 1.0 : 0.0};
			// whether the table of the last step was one of DEGenUIShunt, only for a generator which has them: the others'
			// snapshots stay as they were
			if (V.dieselGenerator.HasShuntTables())
				numbers.emplace_back(generator.shunted ? 1.0 : 0.0);
			Entry.set_numbers("generator", numbers);
		}
		if (V.shuntRelay.config.currentBlock > 0.0)
		{
			auto const shuntRelayState{V.shuntRelay.Save()};
			Entry.set_numbers("shuntrelay", std::vector<double>{shuntRelayState.blocked ? 1.0 : 0.0, static_cast<double>(shuntRelayState.pending), shuntRelayState.timer});
		}
		if (V.motorDisconnector.IsAvailable())
		{
			auto const disconnector{V.motorDisconnector.Save()};
			Entry.set_numbers("motordisconnector", std::vector<double>{disconnector.on ? 1.0 : 0.0, static_cast<double>(disconnector.normalAxles)});
		}
		if (V.excitationProtection.config.overspeed > 0.0)
		{
			// the cut of the overspeed relay, held until the master controller is back at 0
			Entry.set_numbers("overspeedtripped", std::vector<double>{V.excitationProtection.SaveOverspeedTripped() ? 1.0 : 0.0});
		}
		if (V.wheelsetAdhesion.config.enabled)
		{
			auto const slips{V.wheelsetAdhesion.SlipVelocities()};
			Entry.set_numbers("wheelsetslip", slips);
		}
		if (V.dieselMainCircuit && V.dieselMainCircuit->IsDefined())
		{
			Entry.set_numbers(V.dieselMainCircuit->RecordName(), dieselcircuit_numbers(V));
		}
		capture_selective(Entry, V);
	}

	// the main circuit of a diesel-electric's own parts as numbers: its own (DieselElectricMainCircuit::SaveNumbers()), then
	// the shares of the tractive force of the wheelsets and whether the fuse is the overcurrent relays' own
	static std::vector<double> dieselcircuit_numbers(Vehicle const &V)
	{
		auto numbers{V.dieselMainCircuit->SaveNumbers()};
		numbers.emplace_back(V.wheelsetForceShared ? 1.0 : 0.0);
		std::ranges::transform(V.wheelsetForceShares, std::back_inserter(numbers), [&V](double const Share) { return Share / V.wheelsetForceDivisor; });
		numbers.emplace_back(V.circuitBlewFuse ? 1.0 : 0.0);
		return numbers;
	}
	// the vehicle's numbers after the whole of those of the circuit: whether the shares are those of the last step, and the
	// shares; then the fuse, which a snapshot of an earlier build of the ST43 doesn't have
	static constexpr std::size_t dieselcircuit_shares{1 + DieselElectricMainCircuit::maxMotors};

	// the main circuit back from its numbers, if they are a state of it; a snapshot of an earlier build of the ST43 may have
	// the state of the circuit only
	static void restore_dieselcircuit(Vehicle &V, snap::record const &Entry)
	{
		auto &circuit{*V.dieselMainCircuit.Get()};
		auto const key{circuit.RecordName()};
		auto const numbers{Entry.numbers(key)};
		auto const own{circuit.NumbersOf(numbers)};
		if (own.count == 0)
		{
			// no record at all is a snapshot of a vehicle without the circuit's numbers, not a damaged one
			if (false == numbers.empty())
				Entry.refuse(key, "its numbers aren't a state of the circuit");
			return;
		}
		auto rest{std::span<double const>{numbers}.subspan(own.count)};
		if (own.whole ? rest.size() != dieselcircuit_shares && rest.size() != dieselcircuit_shares + 1 : false == rest.empty())
		{
			Entry.refuse(key, "the count of its numbers isn't one the circuit has");
			return;
		}
		circuit.RestoreNumbers(std::span<double const>{numbers}.first(own.count));
		if (own.whole)
		{
			V.wheelsetForceShared = rest[0] != 0.0;
			std::ranges::copy(rest.subspan(1, DieselElectricMainCircuit::maxMotors), V.wheelsetForceShares.begin());
			V.wheelsetForceDivisor = 1.0;
			rest = rest.subspan(dieselcircuit_shares);
		}
		// whether the fuse is the overcurrent relays' own; an earlier build of the ST43 didn't keep it, and a fuse blown with
		// a relay tripped was then theirs
		V.circuitBlewFuse = rest.empty() ? V.FuseFlag && circuit.IsOvercurrentTripped() : rest[0] != 0.0;
	}

	// what of the ST44 is the vehicle's (the switch of the emergency excitation, the protections of the engine, the relays
	// of ShuntResistanceOn, CoolingModel=HeatBalance, the starter of StarterFluxA); its main circuit keeps its own record
	static void capture_selective(snap::record &Entry, Vehicle const &V)
	{
		if (V.HasEngineGuard())
		{
			Entry.set_numbers("engineguard", std::vector<double>{V.emergencyExcitation ? 1.0 : 0.0, V.loadShed ? 1.0 : 0.0, V.engineOverspeed ? 1.0 : 0.0});
		}
		if (V.shuntResistanceRelay.Enabled())
		{
			Entry.set_numbers("shuntresistance", std::vector<double>{V.shuntResistanceRelay.Timer()});
		}
		if (V.dieselCooling.config.enabled)
		{
			auto const cooling{V.dieselCooling.Save()};
			auto const &switches{V.coolingSwitches};
			Entry.set_numbers("cooling", std::vector<double>{cooling.engineWater, cooling.oil, cooling.oilWater, cooling.fanRpm, cooling.engineShutters ? 1.0 : 0.0,
			                                                             cooling.oilShutters ? 1.0 : 0.0, switches.automatic ? 1.0 : 0.0, switches.waterShutters ? 1.0 : 0.0,
			                                                             switches.oilShutters ? 1.0 : 0.0, switches.fan ? 1.0 : 0.0});
		}
		if (V.engineGuard.starterFluxA > 0.0 && V.engineGuard.crankingMoment > 0.0)
		{
			// how long the starter has been turning the engine, which it gives up on after StarterTimeLimit
			Entry.set_numbers("cranking", std::vector<double>{V.crankingTime});
		}
	}

	static void apply_dieselelectric(Vehicle &V, snap::record const &Entry)
	{
		if (auto const values{Entry.numbers("governor")}; values.size() == 5 && V.dieselGovernor.config.enabled)
		{
			V.dieselGovernor.Restore({values[0] != 0.0, values[1], values[2], values[3], values[4]});
		}
		if (auto const values{Entry.numbers("generator")}; (values.size() == 7 || values.size() == 8) && V.dieselGenerator.HasTables())
		{
			// -1, no position yet; the eighth number, the table of DEGenUIShunt, only of a generator with them
			if (auto const position{snap::whole_number(values[4], -1, static_cast<int>(DieselGenerator::positions) - 1)}; position.has_value())
				V.dieselGenerator.Restore({values[0], values[1], values[2], values[3], *position, values[5], values[6] != 0.0, values.size() == 8 && values[7] != 0.0});
			else
				Entry.refuse("generator", "its position isn't one of the controller");
		}
		if (auto const values{Entry.numbers("shuntrelay")}; values.size() == 3)
		{
			if (auto const pending{snap::whole_number(values[1], -1, 1)}; pending.has_value())
				V.shuntRelay.Restore({values[0] != 0.0, *pending, values[2]});
			else
				Entry.refuse("shuntrelay", "its change waiting isn't -1, 0 or 1");
		}
		if (auto const values{Entry.numbers("motordisconnector")}; values.size() == 2 && V.motorDisconnector.IsAvailable())
		{
			// the disconnector as it was, with the powered axles and the rows of the positions it gives; the powered axles
			// with all the motors are the vehicle's own
			V.motorDisconnector.Restore({values[0] != 0.0});
			V.nPoweredAxles = V.motorDisconnector.PoweredAxles();
			V.PutDEListRows();
		}
		if (auto const values{Entry.numbers("overspeedtripped")}; values.size() == 1 && V.excitationProtection.config.overspeed > 0.0)
		{
			V.excitationProtection.RestoreOverspeedTripped(values[0] != 0.0);
		}
		if (auto const values{Entry.numbers("wheelsetslip")}; false == values.empty() && V.wheelsetAdhesion.config.enabled)
		{
			V.wheelsetAdhesion.RestoreSlips(values);
		}
		if (V.dieselMainCircuit && V.dieselMainCircuit->IsDefined())
		{
			restore_dieselcircuit(V, Entry);
		}
		apply_selective(V, Entry);
	}

	static void apply_selective(Vehicle &V, snap::record const &Entry)
	{
		if (auto const values{snap::text_numbers(Entry.text("engineguard"))}; values.size() == 3 && V.HasEngineGuard())
		{
			V.emergencyExcitation = values[0] != 0.0;
			V.loadShed = values[1] != 0.0;
			V.engineOverspeed = values[2] != 0.0;
		}
		if (auto const values{Entry.numbers("shuntresistance")}; values.size() == 1 && V.shuntResistanceRelay.Enabled())
		{
			V.shuntResistanceRelay.Restore(values[0]);
		}
		if (auto const values{Entry.numbers("cooling")}; values.size() == 10 && V.dieselCooling.config.enabled)
		{
			V.dieselCooling.Restore({values[0], values[1], values[2], values[3], values[4] != 0.0, values[5] != 0.0});
			V.coolingSwitches = {values[6] != 0.0, values[7] != 0.0, values[8] != 0.0, values[9] != 0.0};
		}
		if (auto const values{Entry.numbers("cranking")}; values.size() == 1 && V.engineGuard.starterFluxA > 0.0)
		{
			V.crankingTime = std::max(values[0], 0.0);
		}
	}

	static void capture_power(snap::record &Entry, Vehicle const &V)
	{
		std::vector<double> circuits;
		for (auto const &[voltage, current] : V.PowerCircuits)
		{
			circuits.emplace_back(voltage);
			circuits.emplace_back(current);
		}
		Entry.set_numbers("circuits", circuits);
		for (auto side{0}; side < 2; ++side)
		{
			auto const &joint{V.Couplers[side]};
			std::vector<double> values;
			for (auto const *power : {&joint.power_high, &joint.power_110v, &joint.power_24v})
			{
				values.emplace_back(power->current);
				values.emplace_back(power->voltage);
				values.emplace_back(power->is_local ? 1.0 : 0.0);
				values.emplace_back(power->is_live ? 1.0 : 0.0);
			}
			Entry.set_numbers(indexed("couplerpower", side, ""), values);
		}
		Entry.set_numbers("security", V.SecuritySystem.state());
		// the figures of an induction motor drive, which each step goes on from
		std::vector<double> drive;
		for (auto const *figure : induction_motor_figures(V.inductionMotor.state))
			drive.emplace_back(std::isfinite(*figure) ? *figure : 0.0); // the efficiency isn't, with no electrical power; one such would lose the others
		Entry.set_numbers("eimv", drive);
		// the speed control: 1 active, 2 starting, 4 set by hand, 8 braking in, 16 braking, 32 releasing, 64 standby, 128 parking
		auto const &speedctrl{V.SpeedCtrlUnit};
		Entry.set("speedctrlstate", (speedctrl.IsActive ? 1 : 0) | (speedctrl.Start ? 2 : 0) | (speedctrl.ManualStateOverride ? 4 : 0) |
		                                (speedctrl.BrakeIntervention ? 8 : 0) | (speedctrl.BrakeInterventionBraking ? 16 : 0) |
		                                (speedctrl.BrakeInterventionUnbraking ? 32 : 0) | (speedctrl.Standby ? 64 : 0) | (speedctrl.Parking ? 128 : 0));
		Entry.set("speedctrlvelocity", speedctrl.DesiredVelocity).set("speedctrlpower", speedctrl.DesiredPower);
	}

	static void apply_power(Vehicle &V, snap::record const &Entry)
	{
		if (auto const circuits{Entry.numbers("circuits")}; circuits.size() == 2 * V.PowerCircuits.size())
		{
			for (std::size_t index{0}; index < V.PowerCircuits.size(); ++index)
				V.PowerCircuits[index] = {circuits[2 * index], circuits[2 * index + 1]};
		}
		for (auto side{0}; side < 2; ++side)
		{
			auto &joint{V.Couplers[side]};
			auto const values{Entry.numbers(indexed("couplerpower", side, ""))};
			if (values.size() != 12)
				continue;
			std::size_t index{0};
			for (auto *power : {&joint.power_high, &joint.power_110v, &joint.power_24v})
			{
				power->current = values[index];
				power->voltage = values[index + 1];
				power->is_local = values[index + 2] != 0.0;
				power->is_live = values[index + 3] != 0.0;
				index += 4;
			}
		}
		if (Entry.has("security"))
		{
			// the last one is the cab it watches
			if (auto const state{Entry.numbers("security")}; false == state.empty() && snap::whole_number(state.back(), -1, 1).has_value())
				V.SecuritySystem.state(state);
			else
				Entry.refuse("security", "its cab isn't -1, 0 or 1");
		}
		if (auto const drive{Entry.numbers("eimv")}; drive.size() == induction_motor_figures(V.inductionMotor.state).size())
		{
			auto const figures{induction_motor_figures(V.inductionMotor.state)};
			for (std::size_t index{0}; index < figures.size(); ++index)
				*figures[index] = drive[index];
		}
		auto &speedctrl{V.SpeedCtrlUnit};
		if (auto state{0}; Entry.get("speedctrlstate", state))
		{
			speedctrl.IsActive = (state & 1) != 0;
			speedctrl.Start = (state & 2) != 0;
			speedctrl.ManualStateOverride = (state & 4) != 0;
			speedctrl.BrakeIntervention = (state & 8) != 0;
			speedctrl.BrakeInterventionBraking = (state & 16) != 0;
			speedctrl.BrakeInterventionUnbraking = (state & 32) != 0;
			speedctrl.Standby = (state & 64) != 0;
			speedctrl.Parking = (state & 128) != 0;
		}
		Entry.get("speedctrlvelocity", speedctrl.DesiredVelocity);
		Entry.get("speedctrlpower", speedctrl.DesiredPower);
	}

	static void capture_devices(snap::record &Entry, Vehicle const &V, parts const &P)
	{
		capture_device(Entry, "pantsvalve", V.pantographAir.valve);
		for (auto index{0}; index < static_cast<int>(V.pantographs.size()); ++index)
		{
			auto const &pantograph{V.pantographs[index]};
			capture_device(Entry, indexed("pant", index, "valve"), pantograph.valve);
			Entry.set(indexed("pant", index, "up"), pantograph.is_active);
			Entry.set(indexed("pant", index, "voltage"), pantograph.voltage);
		}
		Entry.set("pantfrontvolt", P.pantographFrontVoltage);
		Entry.set("pantrearvolt", P.pantographRearVoltage);
		Entry.set("pantvoltage", P.pantographSupplyVoltage);
		capture_device(Entry, "fuelpump", V.FuelPump);
		capture_device(Entry, "oilpump", V.OilPump);
		Entry.set("oilpressure", V.OilPump.pressure);
		capture_device(Entry, "waterpump", V.WaterPump);
		Entry.set("waterpumpbreaker", V.WaterPump.breaker);
		Entry.set("waterheater", (V.WaterHeater.is_enabled ? 1 : 0) | (V.WaterHeater.is_active ? 4 : 0));
		Entry.set("waterheaterbreaker", V.WaterHeater.breaker);
		for (auto index{0}; index < static_cast<int>(V.MotorBlowers.size()); ++index)
		{
			capture_device(Entry, indexed("blower", index, ""), V.MotorBlowers[index]);
			Entry.set(indexed("blower", index, "rpm"), V.MotorBlowers[index].revolutions);
		}
		capture_device(Entry, "compartmentlights", V.CompartmentLights);
		Entry.set("lights0", V.litLights[VehicleEnd::front]);
		Entry.set("lights1", V.litLights[VehicleEnd::rear]);
		capture_genset(Entry, V);
		capture_supply(Entry, V);
	}

	static void apply_devices(Vehicle &V, parts &P, snap::record const &Entry)
	{
		apply_device(Entry, "pantsvalve", V.pantographAir.valve);
		for (auto index{0}; index < static_cast<int>(V.pantographs.size()); ++index)
		{
			auto &pantograph{V.pantographs[index]};
			apply_device(Entry, indexed("pant", index, "valve"), pantograph.valve);
			Entry.get(indexed("pant", index, "up"), pantograph.is_active);
			Entry.get(indexed("pant", index, "voltage"), pantograph.voltage);
		}
		Entry.get("pantfrontvolt", P.pantographFrontVoltage);
		Entry.get("pantrearvolt", P.pantographRearVoltage);
		Entry.get("pantvoltage", P.pantographSupplyVoltage);
		apply_device(Entry, "fuelpump", V.FuelPump);
		apply_device(Entry, "oilpump", V.OilPump);
		Entry.get("oilpressure", V.OilPump.pressure);
		apply_device(Entry, "waterpump", V.WaterPump);
		Entry.get("waterpumpbreaker", V.WaterPump.breaker);
		if (auto state{0}; Entry.get("waterheater", state))
		{
			V.WaterHeater.is_enabled = (state & 1) != 0;
			V.WaterHeater.is_active = (state & 4) != 0;
		}
		Entry.get("waterheaterbreaker", V.WaterHeater.breaker);
		for (auto index{0}; index < static_cast<int>(V.MotorBlowers.size()); ++index)
		{
			apply_device(Entry, indexed("blower", index, ""), V.MotorBlowers[index]);
			Entry.get(indexed("blower", index, "rpm"), V.MotorBlowers[index].revolutions);
		}
		apply_device(Entry, "compartmentlights", V.CompartmentLights);
		Entry.get("lights0", V.litLights[VehicleEnd::front]);
		Entry.get("lights1", V.litLights[VehicleEnd::rear]);
		apply_genset(V, Entry);
		apply_supply(V, Entry);
	}

	// the limit of the line current and the supply system, of the vehicles which have them
	static void capture_supply(snap::record &Entry, Vehicle const &V)
	{
		if (V.inductionMotor.lineCurrentLimiter.Fitted())
			Entry.set("linecurrentlimit", V.inductionMotor.lineCurrentLimiter.Setting());
		if (V.supplySystems.Active() != SupplySystems::none)
			Entry.set("supplysystem", V.supplySystems.ActiveNumber());
	}

	static void apply_supply(Vehicle &V, snap::record const &Entry)
	{
		if (auto limit{0.0}; V.inductionMotor.lineCurrentLimiter.Fitted() && Entry.get("linecurrentlimit", limit))
			V.inductionMotor.lineCurrentLimiter.Set(limit);
		if (auto number{0}; Entry.get("supplysystem", number))
		{
			if (auto const system{V.supplySystems.Find(number)}; system != SupplySystems::none)
				V.setSupplySystem(system);
		}
	}

	// the energy the vehicle took from the line and gave back, only for one which did: the others' snapshots stay as they were
	static void capture_energy_meter(snap::record &Entry, Vehicle const &V)
	{
		if (auto const &[drawn, returned]{V.EnergyMeter}; drawn != 0.0 || returned != 0.0)
			Entry.set_numbers("energymeter", std::array{drawn, returned});
	}

	static void apply_energy_meter(Vehicle &V, snap::record const &Entry)
	{
		if (false == Entry.has("energymeter"))
			return;
		auto const values{Entry.numbers("energymeter")};
		// no vehicle takes as much [kWh]
		if (constexpr double most{1e9}; values.size() != 2 || false == std::ranges::all_of(values, [](double const Value) { return std::abs(Value) <= most; }))
		{
			Entry.refuse("energymeter", "it isn't the energy drawn and returned");
			return;
		}
		V.EnergyMeter = {values[0], values[1]};
	}

	// the genset of a dual-mode vehicle and its traction selector. nothing for a vehicle without one, so the entries of
	// the others stay as they were; a snapshot from before the genset was kept has none of the keys, and the genset
	// stays as the .fiz left it
	static void capture_genset(snap::record &Entry, Vehicle const &V)
	{
		auto const &genset{V.Genset};
		if (false == genset.fitted())
			return;
		capture_device(Entry, "genset", genset);
		Entry.set("gensetcranking", genset.is_cranking);
		Entry.set("gensettimer", genset.timer);
		Entry.set("gensettarget", genset.target);
		Entry.set("gensetrevolutions", genset.revolutions);
		Entry.set("gensetvoltage", genset.voltage);
		Entry.set("gensetfuel", genset.fuel_level);
		Entry.set("gensetfuelused", genset.fuel_used);
		Entry.set("gensetfault", static_cast<int>(genset.fault));
		Entry.set("tractionmode", static_cast<int>(V.tractionModeSetting));
	}

	static void apply_genset(Vehicle &V, snap::record const &Entry)
	{
		auto &genset{V.Genset};
		if (false == genset.fitted())
			return;
		apply_device(Entry, "genset", genset);
		Entry.get("gensetcranking", genset.is_cranking);
		Entry.get("gensettimer", genset.timer);
		Entry.get("gensettarget", genset.target);
		Entry.get("gensetrevolutions", genset.revolutions);
		Entry.get("gensetvoltage", genset.voltage);
		// the tank can't hold more than it takes, nor less than nothing
		Entry.get_clamped("gensetfuel", genset.fuel_level, 0.0, genset.fuel_capacity);
		Entry.get("gensetfuelused", genset.fuel_used);
		if (auto fault{static_cast<int>(genset.fault)};
		    Entry.get("gensetfault", fault, static_cast<int>(genset_device::fault_t::none), static_cast<int>(genset_device::fault_t::fuel)))
			genset.fault = static_cast<genset_device::fault_t>(fault);
		if (auto mode{static_cast<int>(V.tractionModeSetting)};
		    Entry.get("tractionmode", mode, static_cast<int>(traction_mode::catenary), static_cast<int>(traction_mode::genset)))
			V.tractionModeSetting = static_cast<traction_mode>(mode);
	}

	static void capture_doors(snap::record &Entry, Vehicle const &V)
	{
		Entry.set("doorlock", V.Doors.lock_enabled);
		Entry.set("doorlocked", V.Doors.is_locked);
		Entry.set("doorstep", V.Doors.step_enabled);
		Entry.set("doorremoteonly", V.Doors.remote_only);
		Entry.set("doorpreset", V.Doors.permit_preset);
		for (auto index{0}; index < static_cast<int>(V.Doors.instances.size()); ++index)
		{
			auto const &door{V.Doors.instances[index]};
			Entry.set(indexed("door", index, "in"), door_inputs(door));
			Entry.set(indexed("door", index, "out"), door_outputs(door));
			Entry.set(indexed("door", index, "position"), door.position);
			Entry.set(indexed("door", index, "step"), door.step_position);
			Entry.set(indexed("door", index, "timer"), door.auto_timer);
			Entry.set(indexed("door", index, "closedelay"), door.close_delay);
			Entry.set(indexed("door", index, "opendelay"), door.open_delay);
		}
	}

	static void apply_doors(Vehicle &V, snap::record const &Entry)
	{
		Entry.get("doorlock", V.Doors.lock_enabled);
		Entry.get("doorlocked", V.Doors.is_locked);
		Entry.get("doorstep", V.Doors.step_enabled);
		Entry.get("doorremoteonly", V.Doors.remote_only);
		Entry.get("doorpreset", V.Doors.permit_preset);
		for (auto index{0}; index < static_cast<int>(V.Doors.instances.size()); ++index)
			apply_door(V.Doors.instances[index], Entry, index);
	}

	// the temperatures of a combustion engine and what its cooling is doing
	static void capture_heat(snap::record &Entry, Vehicle const &V)
	{
		auto const &heat{V.diesel.heat};
		Entry.set("heatts", heat.Ts).set("heatto", heat.To).set("heattsr", heat.Tsr).set("heattwy", heat.Twy).set("heattsr2", heat.Tsr2).set("heattwy2", heat.Twy2);
		Entry.set("heatt1", heat.temperatura1).set("heatt2", heat.temperatura2).set("heatrpmw", heat.rpmw).set("heatrpmw2", heat.rpmw2);
		Entry.set("heatshutters1", heat.zaluzje1).set("heatshutters2", heat.zaluzje2).set("heatfault", heat.PA);
		Entry.set("heatrpmwz", heat.rpmwz).set("heatrpmwz2", heat.rpmwz2).set("heatenginehot", heat.engine_is_hot);
		// what each circuit of the cooling tells of its fluid: 1 too cold, 2 too hot, 4 past the cooling point, 8 flowing
		auto index{0};
		for (auto const *circuit : {&heat.water, &heat.water_aux, &heat.oil, &heat.engine})
		{
			Entry.set(indexed("heatcircuit", index++, ""),
			          (circuit->is_cold ? 1 : 0) | (circuit->is_warm ? 2 : 0) | (circuit->is_hot ? 4 : 0) | (circuit->is_flowing ? 8 : 0));
		}
	}

	static void apply_heat(Vehicle &V, snap::record const &Entry)
	{
		auto &heat{V.diesel.heat};
		Entry.get("heatts", heat.Ts);
		Entry.get("heatto", heat.To);
		Entry.get("heattsr", heat.Tsr);
		Entry.get("heattwy", heat.Twy);
		Entry.get("heattsr2", heat.Tsr2);
		Entry.get("heattwy2", heat.Twy2);
		Entry.get("heatt1", heat.temperatura1);
		Entry.get("heatt2", heat.temperatura2);
		Entry.get("heatrpmw", heat.rpmw);
		Entry.get("heatrpmw2", heat.rpmw2);
		Entry.get("heatshutters1", heat.zaluzje1);
		Entry.get("heatshutters2", heat.zaluzje2);
		Entry.get("heatfault", heat.PA);
		Entry.get("heatrpmwz", heat.rpmwz);
		Entry.get("heatrpmwz2", heat.rpmwz2);
		Entry.get("heatenginehot", heat.engine_is_hot);
		auto index{0};
		for (auto *circuit : {&heat.water, &heat.water_aux, &heat.oil, &heat.engine})
		{
			if (auto state{0}; Entry.get(indexed("heatcircuit", index++, ""), state))
			{
				circuit->is_cold = (state & 1) != 0;
				circuit->is_warm = (state & 2) != 0;
				circuit->is_hot = (state & 4) != 0;
				circuit->is_flowing = (state & 8) != 0;
			}
		}
	}

	// the air of the brake: the pipes of the vehicle, the reservoirs of its valve, the valve of the driver, the spring brake
	static void capture_brake(snap::record &Entry, Vehicle const &V)
	{
		if (V.brakePipe.reservoir != nullptr)
			capture_reservoir(Entry, "pipeair", *V.brakePipe.reservoir);
		if (V.mainPipe.reservoir != nullptr)
			capture_reservoir(Entry, "scndpipeair", *V.mainPipe.reservoir);
		// the brake set for an empty, a part loaded or a loaded vehicle
		Entry.set("brakeload", V.brakes.loadSetting);
		if (auto const *valve{V.brakes.distributor.get()}; valve != nullptr)
		{
			Entry.set("brakestatus", valve->GetBrakeStatus());
			Entry.set("releaser", valve->Releaser());
			// the latches of its inner valves, the step of its rapid relay
			Entry.set_numbers("brakelatches", valve->latches());
			// the pressure a dynamic brake holds its cylinders to, only while it does: an entry of a valve not held is
			// the one it always was
			if (auto const limit{valve->OwnPressureLimit()}; limit >= 0.0)
				Entry.set("brakeownlimit", limit);
			auto index{0};
			for (auto const *reservoir : valve->reservoirs())
			{
				if (reservoir != nullptr)
					capture_reservoir(Entry, indexed("res", index, ""), *reservoir);
				else
					Entry.set(indexed("res", index, ""), 0.0);
				++index;
			}
		}
		if (V.brakes.driverValve != nullptr)
			capture_handle(Entry, "handle", *V.brakes.driverValve);
		if (V.brakes.independentValve != nullptr)
			capture_handle(Entry, "lochandle", *V.brakes.independentValve);
		auto const &spring{V.brakes.spring};
		Entry.set("springbrake", spring.activate);
		Entry.set("springbrakeshutoff", spring.shutOff);
		Entry.set("springbrakerelease", spring.release);
		Entry.set("springbrakeactive", spring.isActive);
		Entry.set("springbrakeready", spring.isReady);
		Entry.set("springbrakepress", spring.pressure);
		if (spring.cylinder != nullptr)
			capture_reservoir(Entry, "springbrakevolume", *spring.cylinder);
		// the watch over the independent brake of the Traxx kind, only where it has counted something, and the traction
		// it acknowledged, only where there is some
		auto const watch{V.brakes.independentWatch.Save()};
		if (watch.time > 0.0 || watch.distance > 0.0 || watch.braking)
		{
			Entry.set("locbrakewatchtime", watch.time).set("locbrakewatchdistance", watch.distance).set("locbrakewatchbraking", watch.braking);
		}
		if (watch.ackLeft > 0.0 || watch.tractionAsked)
		{
			Entry.set("localbrakeackleft", watch.ackLeft).set("localbrakeasked", watch.tractionAsked);
		}
	}

	static void apply_brake_valve(TBrake &Valve, Vehicle const &V, snap::record const &Entry)
	{
		auto const reservoirs{Valve.reservoirs()};
		// the air of each reservoir, when the entry has it for the reservoirs this kind of valve has; otherwise the valve
		// is set as the scenery sets it at the start, to the pressures of the pipe and of the cylinders
		if (auto const complete{false == reservoirs.empty() && Entry.has(indexed("res", static_cast<int>(reservoirs.size()) - 1, "")) &&
		                        false == Entry.has(indexed("res", static_cast<int>(reservoirs.size()), ""))};
		    false == complete)
		{
			if (Entry.has("pipe"))
				Valve.Init(V.brakePipe.Pressure(), V.brakes.config.pipeHighPressure, V.brakes.config.pipeLowPressure, V.brakes.cylinderPressure, V.brakes.delaySetting);
		}
		else
		{
			auto index{0};
			for (auto *reservoir : reservoirs)
			{
				if (reservoir != nullptr)
					apply_reservoir(*reservoir, Entry, indexed("res", index, ""));
				++index;
			}
		}
		if (Entry.has("brakedelay"))
			Valve.SetBDF(V.brakes.delaySetting);
		if (auto status{0}; Entry.get("brakestatus", status))
			Valve.SetBrakeStatus(status);
		// of the same kind of valve only: another kind has other latches
		if (auto const latches{Entry.numbers("brakelatches")}; latches.size() == Valve.latches().size())
			Valve.latches(latches);
		// not held without the key, as in every entry of before there was one
		Valve.SetOwnPressureLimit(Entry.value("brakeownlimit", -1.0, 0.0, 100.0));
		if (auto releaser{false}; Entry.get("releaser", releaser) && releaser != Valve.Releaser())
			Valve.Releaser(releaser ? 1 : 0);
	}

	static void apply_brake(Vehicle &V, snap::record const &Entry)
	{
		// the pipes of the vehicle hold the pressures the physics reads them from: by their air, or, for an entry which
		// only gives the pressures, filled to those
		if (V.brakePipe.reservoir != nullptr && false == apply_reservoir(*V.brakePipe.reservoir, Entry, "pipeair") && Entry.has("pipe"))
		{
			V.brakePipe.reservoir->CreatePress(V.brakePipe.Pressure());
			V.brakePipe.reservoir->Act();
		}
		if (V.mainPipe.reservoir != nullptr && false == apply_reservoir(*V.mainPipe.reservoir, Entry, "scndpipeair") && Entry.has("scndpipe"))
		{
			V.mainPipe.reservoir->CreatePress(V.mainPipe.Pressure());
			V.mainPipe.reservoir->Act();
		}
		if (auto setting{V.brakes.loadSetting}; Entry.get("brakeload", setting, 0, 3))
		{
			// by the steps of the lever, which change the ratio of the rigging with it
			auto moved{true};
			while (moved && V.brakes.loadSetting != setting)
				moved = V.brakes.loadSetting < setting ? V.IncBrakeMult() : V.DecBrakeMult();
		}
		if (V.brakes.distributor != nullptr)
			apply_brake_valve(*V.brakes.distributor, V, Entry);
		if (V.brakes.driverValve != nullptr)
			apply_handle(Entry, "handle", *V.brakes.driverValve);
		if (V.brakes.independentValve != nullptr)
			apply_handle(Entry, "lochandle", *V.brakes.independentValve);
		auto &spring{V.brakes.spring};
		Entry.get("springbrake", spring.activate);
		Entry.get("springbrakeshutoff", spring.shutOff);
		Entry.get("springbrakerelease", spring.release);
		Entry.get("springbrakeactive", spring.isActive);
		Entry.get("springbrakeready", spring.isReady);
		Entry.get("springbrakepress", spring.pressure);
		if (spring.cylinder != nullptr)
			apply_reservoir(*spring.cylinder, Entry, "springbrakevolume");
		physics::IndependentBrakeWatch::State watch{};
		Entry.get("locbrakewatchtime", watch.time);
		Entry.get("locbrakewatchdistance", watch.distance);
		Entry.get("locbrakewatchbraking", watch.braking);
		Entry.get("localbrakeackleft", watch.ackLeft);
		Entry.get("localbrakeasked", watch.tractionAsked);
		V.brakes.independentWatch.Restore(watch);
	}

	// the load changes the mass, and with it what the brakes are set for
	static void apply_load(Vehicle &V, snap::record const &Entry)
	{
		auto amount{V.loadAmount};
		auto name{V.LoadType.name};
		// the share of the load shown is worked out from it: what can be read as a load, up to a thousand times what the
		// vehicle is rated for
		auto const most{1000.f * std::max(V.maxLoad, 1.f)};
		auto const given{Entry.get("load", amount, 0.f, most)};
		if (Entry.has("load") && false == given)
			return;
		// the name of the load is that of its model, looked up in the folder of the vehicle
		if (auto const *text{Entry.find("loadtype")};
		    text != nullptr && (text->find_first_of("/\\:") != std::string::npos || text->find("..") != std::string::npos))
		{
			Entry.refuse("loadtype", "a load is named by a name, not by a path");
			return;
		}
		if (false == Entry.get("loadtype", name) && false == given)
			return;
		if (amount == V.loadAmount && name == V.LoadType.name)
			return;
		if (name == V.LoadType.name)
		{
			// more or less of what it carries
			V.loadAmount = amount;
			V.ComputeMass();
			return;
		}
		// the vehicle is emptied first: it doesn't take a load of another kind on top of the one it has
		V.AssignLoad("");
		if (false == name.empty())
		{
			V.AssignLoad(name, amount);
			// a load the vehicle isn't made for, as the scenery can give it one all the same, or one with nothing left of it
			if (V.LoadType.name != name)
				V.LoadType.name = name;
			// AssignLoad() keeps the amount within what the vehicle is rated for, a vehicle loaded over that keeps what it had
			V.loadAmount = amount;
		}
		V.ComputeMass();
	}

	// the light model of a road vehicle (physics.roadsimple): whether the vehicle goes by it, what its driver asked for last,
	// which it goes by till the next decision, and the acceleration of the last step. kept for the road vehicles only
	static void capture_road_simple(snap::record &Entry, Vehicle const &V)
	{
		if ((V.CategoryFlag & 2) == 0)
			return;
		auto const &road{V.roadSimple};
		Entry.set("roadsimple", road.active);
		Entry.set("roadway", road.way);
		Entry.set_numbers("roaddemand", std::array{road.demand.speed, road.demand.acceleration, road.demand.power ? 1.0 : 0.0});
		Entry.set("roadacc", road.acceleration);
		// of the mass the vehicle had when the light model took it, which a bus may have changed at a stop since
		if (road.active)
			Entry.set_numbers("roadlimits", std::array{road.limits.acceleration, road.limits.drive, road.limits.power, road.limits.braking, road.limits.speed});
	}

	// after the load and the speed. an entry without the light model, as the snapshots had none before, leaves it as the vehicle
	// has it: the forces move the vehicle until its driver decides again
	static void apply_road_simple(Vehicle &V, snap::record const &Entry)
	{
		if ((V.CategoryFlag & 2) == 0)
			return;
		auto &road{V.roadSimple};
		Entry.get("roadway", road.way, -1, 1);
		auto const demanded{apply_road_demand(road.demand, Entry)};
		auto const acceleration{measure_limit("acc")};
		Entry.get("roadacc", road.acceleration, -acceleration, acceleration);
		if (auto active{false}; Entry.get("roadsimple", active))
		{
			// not without what the driver asked for, which would be to stand, nor with the physics asleep: the light model doesn't
			// wake it, and the vehicle would stand for good. the forces have it until the driver decides again
			road.active = active && demanded && V.physicActivation;
			road.limits = road_motion::LimitsOf(V.totalMass, V.vmax);
		}
		if (auto const numbers{Entry.numbers("roadlimits")}; numbers.size() == 5)
		{
			if (std::ranges::all_of(numbers, [](double const number) { return number >= 0.0 && number <= measure_limit("v"); }))
				road.limits = {numbers[0], numbers[1], numbers[2], numbers[3], numbers[4]};
			else
				Entry.refuse("roadlimits", "a number of them is out of its range");
		}
	}

	// returns: true if the entry has what the driver of the road vehicle asked for last, and it was taken
	static bool apply_road_demand(road_motion::Demand &Demand, snap::record const &Entry)
	{
		auto const numbers{Entry.numbers("roaddemand")};
		if (numbers.size() != 3)
			return false;
		if (numbers[0] < 0.0 || numbers[0] > measure_limit("v") || std::abs(numbers[1]) > measure_limit("acc"))
		{
			Entry.refuse("roaddemand", "a number of it is out of its range");
			return false;
		}
		Demand = {numbers[0], numbers[1], numbers[2] != 0.0};
		return true;
	}

	// what the forces of the next step go by, and only the driver and the weather set after them: how hard the AI may speed a road
	// vehicle up, and with physics.weather or physics.snow the weather around the vehicle, the snow on its track, and the water and
	// the ice its brakes gathered
	static void capture_surroundings(snap::record &Entry, Vehicle const &V)
	{
		if ((V.CategoryFlag & 2) != 0)
			Entry.set("accelerationcap", V.accelerationCap);
		if (false == Global.physics_weather.enabled && false == Global.physics_snow)
			return;
		auto const &weather{V.runningWeather};
		Entry.set_numbers("runningweather",
		                  std::array{weather.rain, weather.snow, weather.temperature, weather.wind_along, weather.wind_across, weather.air_density});
		auto const &track{V.RunningTrack};
		Entry.set_numbers("runningsnow", std::array{track.snow, track.snow_density, track.friction_dry});
		Entry.set_numbers("brakeweather", std::array{V.brakeWeather.water, V.brakeWeather.ice});
	}

	// after the track. an entry without any of these, as the snapshots had none before, leaves the vehicle as it is
	static void apply_surroundings(Vehicle &V, snap::record const &Entry)
	{
		if ((V.CategoryFlag & 2) != 0)
			Entry.get("accelerationcap", V.accelerationCap, 0.0, measure_limit("acc"));
		if (std::array<double, 6> numbers{}; numbers_within(Entry, "runningweather", numbers, {{{0.0, 1.0}, {0.0, 1.0}, {-100.0, 100.0}, {-200.0, 200.0}, {0.0, 200.0}, {0.1, 10.0}}}))
			V.runningWeather = {numbers[0], numbers[1], numbers[2], numbers[3], numbers[4], numbers[5]};
		if (std::array<double, 3> numbers{}; numbers_within(Entry, "runningsnow", numbers, {{{0.0, 100.0}, {0.0, 1000.0}, {0.0, 10.0}}}))
		{
			auto &track{V.RunningTrack};
			track.snow = numbers[0];
			track.snow_density = numbers[1];
			track.friction_dry = numbers[2];
		}
		if (std::array<double, 2> numbers{}; numbers_within(Entry, "brakeweather", numbers, {{{0.0, 1.0}, {0.0, 1.0}}}))
			V.brakeWeather = {numbers[0], numbers[1]};
	}

	// the numbers of the key, each within its range. returns: false, with one out of it refused, if they aren't all there
	template <std::size_t Count_>
	static bool numbers_within(snap::record const &Entry, std::string_view const Key, std::array<double, Count_> &Numbers,
	                           std::array<std::pair<double, double>, Count_> const &Ranges)
	{
		auto const numbers{Entry.numbers(Key)};
		if (numbers.size() != Count_)
			return false;
		for (std::size_t index = 0; index < Count_; ++index)
		{
			auto const &[least, most]{Ranges[index]};
			if (numbers[index] < least || numbers[index] > most)
			{
				Entry.refuse(Key, "a number of it is out of its range");
				return false;
			}
			Numbers[index] = numbers[index];
		}
		return true;
	}

	// the track under the vehicle as the last step was given it. the next step works its constants out from this one
	// (the resistance of a curve in ComputeConstans()) before it's given the track anew
	static void capture_running(snap::record &Entry, Vehicle const &V)
	{
		auto const &shape{V.RunningShape};
		Entry.set_numbers("runningshape", std::array{shape.R, shape.Len, shape.dHtrack, shape.dHrail, shape.uneven_curvature, shape.uneven_cross,
		                                                         shape.buckle_curvature});
		auto const &track{V.RunningTrack};
		Entry.set_numbers("runningtrack", std::array{track.Width, track.friction, static_cast<double>(track.CategoryFlag),
		                                                         static_cast<double>(track.QualityFlag), static_cast<double>(track.DamageFlag),
		                                                         std::isfinite(track.Velmax) ? track.Velmax : 0.0});
		auto const &traction{V.RunningTraction};
		Entry.set("runningtraction",
		          snap::numbers_text(std::array{traction.TractionVoltage, traction.TractionFreq, traction.TractionMaxCurrent, traction.TractionResistivity}));
		// where the physics has the vehicle: at the place it started the last step from, a frame behind its body. the gaps
		// between the couplers are measured between these
		auto const &location{V.location};
		if (std::isfinite(location.X) && std::isfinite(location.Y) && std::isfinite(location.Z))
			Entry.set_numbers("loc", std::array{location.X, location.Y, location.Z});
	}

	static void apply_running(Vehicle &V, snap::record const &Entry)
	{
		if (auto const numbers{Entry.numbers("runningshape")}; numbers.size() == 7)
		{
			auto &shape{V.RunningShape};
			shape.R = numbers[0];
			shape.Len = numbers[1];
			shape.dHtrack = numbers[2];
			shape.dHrail = numbers[3];
			shape.uneven_curvature = numbers[4];
			shape.uneven_cross = numbers[5];
			shape.buckle_curvature = numbers[6];
		}
		if (auto const numbers{Entry.numbers("runningtrack")}; numbers.size() == 6)
		{
			constexpr auto lowest{std::numeric_limits<int>::min()};
			constexpr auto highest{std::numeric_limits<int>::max()};
			auto const category{snap::whole_number(numbers[2], lowest, highest)};
			auto const quality{snap::whole_number(numbers[3], lowest, highest)};
			auto const damage{snap::whole_number(numbers[4], lowest, highest)};
			if (category.has_value() && quality.has_value() && damage.has_value())
			{
				auto &track{V.RunningTrack};
				track.Width = numbers[0];
				track.friction = numbers[1];
				track.CategoryFlag = *category;
				track.QualityFlag = *quality;
				track.DamageFlag = *damage;
				track.Velmax = numbers[5];
			}
			else
				Entry.refuse("runningtrack", "its flags aren't whole numbers");
		}
		if (auto const numbers{Entry.numbers("loc")}; numbers.size() == 3)
		{
			// a frame behind the body of the vehicle, which the entry gives the place of
			constexpr double most{100.0};
			auto const x{Entry.value("x", -numbers[0])};
			auto const y{Entry.value("y", numbers[2])};
			auto const z{Entry.value("z", numbers[1])};
			if (std::abs(-x - numbers[0]) <= most && std::abs(z - numbers[1]) <= most && std::abs(y - numbers[2]) <= most)
				V.location = {numbers[0], numbers[1], numbers[2]};
			else
				Entry.refuse("loc", "it isn't where the vehicle is");
		}
		if (auto const numbers{Entry.numbers("runningtraction")}; numbers.size() == 4)
		{
			auto &traction{V.RunningTraction};
			traction.TractionVoltage = numbers[0];
			traction.TractionFreq = numbers[1];
			traction.TractionMaxCurrent = numbers[2];
			traction.TractionResistivity = numbers[3];
		}
	}

	// the ends whose automatic coupler is locked until the vehicles part (after uncoupling, or a hit too fast for it to catch), only
	// for a vehicle with one. without it the couplers of a pair still touching caught again as soon as the game was loaded
	static void capture_coupler_locks(snap::record &Entry, Vehicle const &V)
	{
		if (auto const &joints{V.Couplers}; false == joints[0].AutomaticCouplingAllowed || false == joints[1].AutomaticCouplingAllowed)
			Entry.set_numbers("couplerslocked", std::array{joints[0].AutomaticCouplingAllowed ? 0.0 : 1.0, joints[1].AutomaticCouplingAllowed ? 0.0 : 1.0});
	}

	static void apply_coupler_locks(Vehicle &V, snap::record const &Entry)
	{
		if (auto const locked{Entry.numbers("couplerslocked")}; locked.size() == 2)
		{
			V.Couplers[0].AutomaticCouplingAllowed = locked[0] == 0.0;
			V.Couplers[1].AutomaticCouplingAllowed = locked[1] == 0.0;
		}
	}

	// how the vehicle left the rails, by any model of the derailment, written for a vehicle that did; and for every vehicle
	// the distance its criteria of derailment were last checked over. an entry without them, written before they were
	// kept, leaves the vehicle on the rails as the scenery put it
	static void capture_derailment(snap::record &Entry, Vehicle const &V)
	{
		Entry.set("derailmentdistance", V.derailmentDistance);
		if (V.derailOutcome == derailment::outcome::none && V.derailedBy == derailment::reason::none && V.collisionDerail == NONE)
			return;
		Entry.set("derailed", static_cast<int>(V.derailOutcome));
		Entry.set("derailedby", static_cast<int>(V.derailedBy));
		Entry.set("derailvelocity", V.derailVelocity);
		Entry.set("derailcause", static_cast<int>(V.derailCause));
		Entry.set("derailacceleration", V.derailAcceleration);
		Entry.set("derailside", V.derailSide);
		Entry.set("collisionderail", static_cast<int>(V.collisionDerail));
	}

	static void apply_derailment(Vehicle &V, snap::record const &Entry)
	{
		Entry.get("derailmentdistance", V.derailmentDistance);
		if (auto outcome{0}; Entry.get("derailed", outcome, 0, static_cast<int>(derailment::outcome::overturned)))
			V.derailOutcome = static_cast<derailment::outcome>(outcome);
		if (auto reason{0}; Entry.get("derailedby", reason, 0, static_cast<int>(derailment::reason::road_collision)))
			V.derailedBy = static_cast<derailment::reason>(reason);
		Entry.get("derailvelocity", V.derailVelocity);
		if (auto cause{0}; Entry.get("derailcause", cause, 0, static_cast<int>(derail_motion::cause::road)))
			V.derailCause = static_cast<derail_motion::cause>(cause);
		Entry.get("derailacceleration", V.derailAcceleration);
		Entry.get("derailside", V.derailSide, -1, 1);
		if (auto reason{0}; Entry.get("collisionderail", reason, 0, static_cast<int>(COLLISION_PUSHED_OFF)))
			V.collisionDerail = static_cast<DerailReason>(reason);
	}

	// what the brake force came from when the physics fell asleep (physics.sleepheld): a change of it wakes the vehicle
	static void capture_asleep(snap::record &Entry, Vehicle const &V)
	{
		auto const &brakes{V.sleep_brakes};
		Entry.set_numbers("sleepbrakes", std::array{brakes.cylinder, brakes.spring, static_cast<double>(brakes.manual), brakes.local});
	}

	static void apply_asleep(Vehicle &V, snap::record const &Entry)
	{
		auto const numbers{Entry.numbers("sleepbrakes")};
		if (numbers.size() != 4)
			return;
		auto const manual{snap::whole_number(numbers[2], 0, ManualBrakePosNo)};
		if (false == manual.has_value())
		{
			Entry.refuse("sleepbrakes", "its hand brake position isn't one the vehicle has");
			return;
		}
		auto &brakes{V.sleep_brakes};
		brakes.cylinder = numbers[0];
		brakes.spring = numbers[1];
		brakes.manual = *manual;
		brakes.local = numbers[3];
	}

	// what each coupler keeps from the step before: its force and the deflection of the buffers, how long it has been
	// overstretched, the collision it's in, and the springs of the physical model of the pair, which give by where they were
	static void capture_couplers(snap::record &Entry, Vehicle const &V)
	{
		for (auto side{0}; side < 2; ++side)
		{
			auto const &joint{V.Couplers[side]};
			auto const &pair{joint.physics_state};
			Entry.set(indexed("couplerstate", side, ""),
			          snap::numbers_text(std::array{joint.CForce, joint.Dist, static_cast<double>(joint.stretch_duration), joint.CheckCollision ? 1.0 : 0.0,
			                                        joint.crush, joint.closing, joint.hit_handled ? 1.0 : 0.0, joint.hit_force, joint.hit_duration,
			                                        pair.draw_gear.force, pair.draw_gear.deflection, pair.buffers.force, pair.buffers.deflection,
			                                        pair.elongation, pair.gap, static_cast<double>(pair.stop), pair.stop_force}));
		}
		// the couplers broken and not repaired yet, only for a vehicle with one: the others' snapshots stay as they were
		if (auto const &joints{V.Couplers}; joints[0].broken || joints[1].broken)
			Entry.set_numbers("couplersbroken", std::array{joints[0].broken ? 1.0 : 0.0, joints[1].broken ? 1.0 : 0.0});
		// the adapters of the couplers, only for a vehicle which had one put on or taken off: for each end whether there's one, how much
		// longer it makes the end and its height
		if (auto const &joints{V.Couplers}; joints[0].adapter_handled || joints[1].adapter_handled)
			Entry.set_numbers("coupleradapters", std::array{joints[0].has_adapter() ? 1.0 : 0.0, joints[0].adapter_length, joints[0].adapter_height,
			                                                joints[1].has_adapter() ? 1.0 : 0.0, joints[1].adapter_length, joints[1].adapter_height});
	}

	// the adapters of the entry. one without them, saved before they were kept too, leaves the ones the scenery gave
	static void apply_adapters(Vehicle &V, snap::record const &Entry)
	{
		if (false == Entry.has("coupleradapters"))
			return;
		auto const values{Entry.numbers("coupleradapters")};
		// none is longer or higher [m]
		if (constexpr double most{5.0}; values.size() != 6 || false == std::ranges::all_of(values, [](double const Value) { return Value >= 0.0 && Value <= most; }))
		{
			Entry.refuse("coupleradapters", "it isn't the adapters of two couplers");
			return;
		}
		for (auto side{0}; side < 2; ++side)
		{
			auto &joint{V.Couplers[side]};
			auto const *adapter{&values[3 * static_cast<std::size_t>(side)]};
			auto const present{adapter[0] != 0.0};
			joint.adapter_type = (present ? TCouplerType::Automatic : TCouplerType::NoCoupler);
			joint.adapter_length = (present ? adapter[1] : 0.0);
			joint.adapter_height = (present ? adapter[2] : 0.0);
			joint.adapter_handled = true;
		}
	}

	static void apply_couplers(Vehicle &V, snap::record const &Entry)
	{
		apply_adapters(V, Entry);
		if (auto const broken{Entry.numbers("couplersbroken")}; broken.size() == 2)
		{
			V.Couplers[0].broken = broken[0] != 0.0;
			V.Couplers[1].broken = broken[1] != 0.0;
		}
		for (auto side{0}; side < 2; ++side)
		{
			auto const values{Entry.numbers(indexed("couplerstate", side, ""))};
			if (values.size() != 17)
				continue;
			auto const stop{snap::whole_number(values[15], std::numeric_limits<int>::min(), std::numeric_limits<int>::max())};
			if (false == stop.has_value())
			{
				Entry.refuse(indexed("couplerstate", side, ""), "the stop of the pair isn't a whole number");
				continue;
			}
			if (std::ranges::any_of(values, [](double const Value) { return std::abs(Value) > most_force; }))
			{
				Entry.refuse(indexed("couplerstate", side, ""), "it has a number no coupler reaches");
				continue;
			}
			auto &joint{V.Couplers[side]};
			auto &pair{joint.physics_state};
			joint.CForce = values[0];
			joint.Dist = values[1];
			joint.stretch_duration = static_cast<float>(values[2]);
			joint.CheckCollision = values[3] != 0.0;
			joint.crush = values[4];
			joint.closing = values[5];
			joint.hit_handled = values[6] != 0.0;
			joint.hit_force = values[7];
			joint.hit_duration = values[8];
			pair.draw_gear.force = values[9];
			pair.draw_gear.deflection = values[10];
			pair.buffers.force = values[11];
			pair.buffers.deflection = values[12];
			pair.elongation = values[13];
			pair.gap = values[14];
			pair.stop = *stop;
			pair.stop_force = values[16];
		}
	}
};

void physics::Vehicle::SnapshotSave(simulation::snapshot::record &Entry) const
{
	using members = snapshot_members;
	auto const parts{members::take(*this)};
	auto const save{[&Entry](std::string_view const Key, auto const &Value) { Entry.set(Key, Value); }};
	Entry.set("load", loadAmount);
	Entry.set("loadtype", LoadType.name);
	members::motion(*this, parts, save);
	// a vehicle derailed the legacy way is held by a friction made larger than any force (applyDerailedFriction()): kept as the largest
	// one the reader takes, which holds it as well until the next step works the forces out anew
	members::forces(*this, parts, [&Entry](std::string_view const Key, auto const &Value) {
		using value_type = std::remove_cvref_t<decltype(Value)>;
		auto const limit{static_cast<value_type>(members::measure_limit(Key))};
		Entry.set(Key, std::clamp(Value, -limit, limit));
	});
	members::positions(*this, parts, save);
	members::levels(*this, parts, save);
	members::switches(*this, parts, save);
	members::relays(*this, parts, save);
	members::capture_overload_relay(Entry, *this);
	members::capture_options(Entry, *this, parts);
	members::capture_traction_cut(Entry, *this);
	members::capture_devices(Entry, *this, parts);
	members::capture_doors(Entry, *this);
	members::capture_heat(Entry, *this);
	members::air(*this, parts, save);
	members::capture_brake(Entry, *this);
	members::capture_power(Entry, *this);
	members::capture_energy_meter(Entry, *this);
	members::capture_dieselelectric(Entry, *this);
	members::capture_running(Entry, *this);
	members::capture_surroundings(Entry, *this);
	members::capture_road_simple(Entry, *this);
	members::capture_couplers(Entry, *this);
	members::capture_coupler_locks(Entry, *this);
	members::capture_derailment(Entry, *this);
	members::capture_asleep(Entry, *this);
}

void physics::Vehicle::SnapshotLoad(simulation::snapshot::record const &Entry)
{
	using members = snapshot_members;
	members::apply_load(*this, Entry);
	// the parts as they are; what the entry has goes over it, and they get it back before the brake, which reads the pipes
	auto parts{members::take(*this)};
	auto const load{[this, &Entry](std::string_view const Key, auto &Value) { members::load_value(*this, Entry, Key, Value); }};
	members::motion(*this, parts, load);
	members::forces(*this, parts, load);
	members::positions(*this, parts, [this, &Entry](std::string_view const Key, int &Value) {
		auto const [lowest, highest]{members::position_range(*this, Key)};
		Entry.get_clamped(Key, Value, lowest, highest);
	});
	members::levels(*this, parts, load);
	members::switches(*this, parts, load);
	members::relays(*this, parts, load);
	members::apply_overload_relay(*this, Entry);
	members::apply_options(*this, parts, Entry);
	members::apply_traction_cut(*this, Entry);
	members::apply_devices(*this, parts, Entry);
	members::apply_doors(*this, Entry);
	members::apply_heat(*this, Entry);
	members::air(*this, parts, load);
	members::put(*this, parts);
	members::apply_brake(*this, Entry);
	members::apply_power(*this, Entry);
	members::apply_energy_meter(*this, Entry);
	members::apply_dieselelectric(*this, Entry);
	members::apply_running(*this, Entry);
	members::apply_surroundings(*this, Entry);
	members::apply_road_simple(*this, Entry);
	members::apply_couplers(*this, Entry);
	members::apply_coupler_locks(*this, Entry);
	members::apply_derailment(*this, Entry);
	members::apply_asleep(*this, Entry);
}
