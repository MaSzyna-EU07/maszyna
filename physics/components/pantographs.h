/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the circuit and the air of the pantographs of a vehicle, held by physics::Vehicle as pantographCircuit and
// pantographAir beside its pantographs

#pragma once

#include <string>
#include <utility>

#include "physics/components/devices.h"

namespace physics
{

// the circuit of the pantographs: their voltages, the kind of their switches, the presets of the cabs
struct PantographCircuit
{
	double frontVoltage = 0.0; // the voltage at the front pantograph
	double rearVoltage = 0.0; // the voltage at the rear one
	double supplyVoltage{0.0}; // the voltage supplied to the pantographs
	bool allDown{false}; // the switch that lowers all of them
	std::string switchType; // PantSwitchType: the kind of the switches of the cab
	// the presets of the pantographs: the setups they can be switched to as chars, and the one selected in each cab
	std::pair<std::string, ByEnd<int>> presets{"0132", {0, 0}};
};

// the air of the pantographs: their reservoir, the small compressor that fills it, the valves
struct PantographAir
{
	double volume = 0.48; // so that the raised pantographs drop soon with the compressor off
	double pressure = 0.0; // in the reservoirs of the pantographs
	bool compressorRunning = false; // the small compressor
	start_t compressorStart{start_t::manual}; // PantCompressorStart
	int compressorPower = 0; // SmallCompressorPower
	basic_valve valve;
	bool connectedToMainReservoir = true; // the three-way cock: to the main reservoir, or to the small compressor
	bool autoValve{false}; // the kind of the valve of the small compressor fitted
	bool pressureSwitchActive{false}; // the pressure switch, primed at the pressure set in the air of the pantographs
	bool pressureLockActive{false}; // fires when the pressure switch trips by the pressure dropping below its level
};

} // namespace physics
