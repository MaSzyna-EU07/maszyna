/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicle.h"
#include "vehicle/blackbox.h"

// which vehicle of a unit the sample of the cab takes the train protection and the motion from: the user may sit in one
// without motors, and drive another one, which may face the other way
namespace blackbox {

// security_flags of the sample
inline std::uint8_t security_flags_of(TSecuritySystem const &Security) {
	namespace flag = security_flags;
	return static_cast<std::uint8_t>((Security.is_vigilance_blinking() ? flag::vigilance : 0) | (Security.is_cabsignal_blinking() ? flag::cabsignal : 0) |
	                                 (Security.is_beeping() ? flag::vigilance_beeping : 0) | (Security.is_cabsignal_beeping() ? flag::cabsignal_beeping : 0) |
	                                 (Security.is_braking() ? flag::braking : 0));
}

// cab_flags of the sample which the vehicles tell, without the ones of the user and the driver
inline std::uint8_t vehicle_flags_of(physics::Vehicle const &Occupied, physics::Vehicle const &Controlling) {
	return static_cast<std::uint8_t>((Occupied.SecuritySystem.is_blinking() ? cab_flags::alerter_blinking : 0) | (Occupied.SecuritySystem.is_beeping() ? cab_flags::alerter_beeping : 0) |
	                                 (Controlling.SlippingWheels() ? cab_flags::wheel_slip : 0) | (Occupied.RadioStopFlag() ? cab_flags::radio_stop : 0) |
	                                 (Occupied.brakes.alarmChain ? cab_flags::alarm_chain : 0));
}

// the flags of the vehicles added to those of the sample, its train protection and its accelerations
inline void take_vehicles(cab_sample &Sample, physics::Vehicle const &Occupied, physics::Vehicle const &Controlling) {
	Sample.flags |= vehicle_flags_of(Occupied, Controlling); // NOSONAR(cpp:S6022) flags, a number in the file as well
	// only the train protection of the vehicle driven from is on (CabActivisation())
	Sample.security = security_flags_of(Occupied.SecuritySystem);
	// of the occupied one, as the speed: the one with the motors may face the other way
	Sample.acceleration = static_cast<float>(Occupied.AccS());
	Sample.lateral_acceleration = static_cast<float>(Occupied.AccN());
}

} // namespace blackbox
