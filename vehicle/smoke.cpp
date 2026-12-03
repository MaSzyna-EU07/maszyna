/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/smoke.h"

#include "physics/vehicle.h"

#include <algorithm>
#include <cmath>

namespace smoke {

namespace {

// how hard the engine works, scaling the spawn rate of the source
double engine_load(physics::Vehicle const &Physics) {
	if (Physics.diesel.spinningUp) {
		// starting up, it puffs harder the faster it turns
		return ((Physics.enrot / 4) * 0.01);
	}
	auto const rpmrise{(Physics.DElist[Physics.MainCtrlPosNo].RPM - Physics.enrot) / 60};
	if (Physics.DirAbsolute == 0 || Physics.Im == 0) {
		// idling: speeding up to the revolutions of the master controller
		return ((rpmrise * 0.02) * (Physics.EnginePower * 0.005));
	}
	// under load: the more current the traction motors draw, the more smoke
	return ((rpmrise * (std::sqrt(Physics.Im) * 0.01) * 0.02) * (Physics.EnginePower * 0.005));
}

// the beat of the exhaust: four puffs a turn of the driving wheels from two double-acting cylinders, merging into a
// steady blast as the wheels turn faster
float exhaust_beat(double const Crankangle, double const Revolutions) {
	auto const puff{0.5 + 0.5 * std::cos(4.0 * Crankangle)};
	auto const beat{0.15 + 0.85 * puff * puff * puff};
	auto const merging{std::clamp((std::abs(Revolutions) - 2.0) / 3.0, 0.0, 1.0)};
	return static_cast<float>(std::lerp(beat, 1.0, merging));
}

// the steam up the chimney against the nominal steam rate of the boiler: the exhaust of the cylinders and the blower
float blast(SteamEngine const &Engine) {
	auto const flow{Engine.State.exhaust_flow + Engine.State.blower * Engine.Parameters.blower_flow};
	return static_cast<float>(std::clamp(flow / std::max(Engine.Parameters.steam_rate, 0.1), 0.0, 1.5));
}

steam_output exhaust_emission(SteamEngine const &Engine, double const Revolutions) {
	auto const strength{blast(Engine)};
	auto const beat{exhaust_beat(Engine.CrankAngle, Revolutions)};
	return {strength * beat, std::clamp(0.3f + 0.7f * strength, 0.f, 1.f) * (0.4f + 0.6f * beat), 0.4f + 2.0f * strength * beat};
}

steam_output fire_emission(SteamEngine const &Engine) {
	if (Engine.State.fire_mass <= 0.0) {
		return {};
	}
	auto const fullburn{std::max(Engine.Parameters.firing_rate_max * Engine.Parameters.grate_area / 3600.0, 1e-3)};
	auto const burning{static_cast<float>(std::clamp(Engine.State.burn_rate / fullburn, 0.0, 1.0))};
	return {0.3f + 0.7f * burning, 0.15f + 0.85f * burning, 0.5f + 1.5f * blast(Engine)};
}

steam_output safety_valve_emission(SteamEngine const &Engine) {
	if (Engine.State.safety_valve_flow <= 0.0) {
		return {};
	}
	auto const share{static_cast<float>(std::clamp(Engine.State.safety_valve_flow / std::max(Engine.Parameters.safety_valve_flow, 0.1), 0.0, 1.0))};
	return {0.3f + 0.7f * share, std::min(1.f, 0.5f + share), 0.6f + 0.8f * share};
}

steam_output cock_emission(SteamEngine const &Engine, double const Revolutions) {
	if (false == Engine.Controls.cylinder_cocks) {
		return {};
	}
	auto const pressure{(Engine.State.chest_pressure - steam::atmosphere) / std::max(Engine.Parameters.working_pressure, 1.0)};
	auto const share{static_cast<float>(std::clamp(pressure, 0.0, 1.0))};
	if (share <= 0.f) {
		return {};
	}
	auto const beat{exhaust_beat(Engine.CrankAngle, Revolutions)};
	return {share * beat, share, 0.5f + share};
}

// the air pump working: its exhaust, while the compressor runs on the steam of the boiler
steam_output air_pump_emission(SteamEngine const &Engine, bool const Running) {
	if (false == Running || Engine.pressure() < steam::air_pump_pressure) {
		return {};
	}
	return {0.7f, 0.7f, 1.0f};
}

// the overflow of the injectors as they feed the boiler, the more the wider they are open
steam_output injector_emission(SteamEngine const &Engine) {
	auto const open{static_cast<float>(std::clamp(std::max(Engine.State.injectors[0], Engine.State.injectors[1]), 0.0, 1.0))};
	if (open <= 0.f) {
		return {};
	}
	return {open, 0.4f + 0.6f * open, 0.6f + 0.4f * open};
}

// the whistle blowing, while there's steam to blow it
steam_output whistle_emission(SteamEngine const &Engine, bool const Blowing) {
	if (false == Blowing || Engine.pressure() < steam::air_pump_pressure) {
		return {};
	}
	return {1.f, 0.9f, 1.f};
}

// the turbo-generator for the lights, running whenever the boiler has the pressure for it
steam_output generator_emission(SteamEngine const &Engine) {
	if (Engine.pressure() < steam::air_pump_pressure) {
		return {};
	}
	return {0.5f, 0.5f, 1.f};
}

// the steam leaking past the glands of the piston rods and valve spindles: some with steam in the chests, more working
steam_output leak_emission(SteamEngine const &Engine, double const Revolutions) {
	auto const pressure{(Engine.State.chest_pressure - steam::atmosphere) / std::max(Engine.Parameters.working_pressure, 1.0)};
	auto const share{static_cast<float>(std::clamp(pressure, 0.0, 1.0))};
	if (share <= 0.f) {
		return {};
	}
	auto const working{static_cast<float>(std::clamp(std::abs(Revolutions) / 2.0, 0.0, 1.0))};
	return {share * (0.3f + 0.7f * working), 0.3f + 0.4f * share, 0.6f};
}

} // namespace

steam_part steam_part_of(std::string_view const Name) {
	using enum steam_part;
	if (Name == "exhaust") {
		return exhaust;
	}
	if (Name == "smoke") {
		return smoke;
	}
	if (Name == "safety_valves") {
		return safety_valves;
	}
	if (Name == "cocks") {
		return cocks;
	}
	if (Name == "air_pump") {
		return air_pump;
	}
	if (Name == "injectors") {
		return injectors;
	}
	if (Name == "whistle") {
		return whistle;
	}
	if (Name == "generator") {
		return generator;
	}
	if (Name == "leaks") {
		return leaks;
	}
	return none;
}

steam_output steam_emission(SteamEngine const &Engine, steam_works const &Works, steam_part const Part) {
	switch (Part) {
	case steam_part::exhaust:
		return exhaust_emission(Engine, Works.revolutions);
	case steam_part::smoke:
		return fire_emission(Engine);
	case steam_part::safety_valves:
		return safety_valve_emission(Engine);
	case steam_part::cocks:
		return cock_emission(Engine, Works.revolutions);
	case steam_part::air_pump:
		return air_pump_emission(Engine, Works.air_pump);
	case steam_part::injectors:
		return injector_emission(Engine);
	case steam_part::whistle:
		return whistle_emission(Engine, Works.whistle);
	case steam_part::generator:
		return generator_emission(Engine);
	case steam_part::leaks:
		return leak_emission(Engine, Works.revolutions);
	default:
		return {};
	}
}

steam_output steam_emission(physics::Vehicle const &Physics, steam_part const Part) {
	if (Physics.EngineType != TEngineType::SteamEngine) {
		return {};
	}
	return steam_emission(Physics.Steam, {Physics.nrot(), Physics.air.compressor.IsRunning(), Physics.WarningSignal() != 0}, Part);
}

float vehicle_spawn_count(physics::Vehicle const &Physics, bool const Ontracks, spawn_rate const &Rate, double const Timedelta) {
	if (false == Ontracks || Physics.diesel.firingCountdown > 0.0) {
		return 0.f;
	}
	// the steady rate of the source, the way a source of the scenery spawns...
	auto const steady{std::min<float>(static_cast<float>(Rate.pending + (Rate.rate * Timedelta * Rate.fidelity)), Rate.limit)};
	// ...and on top of it the share of the engine
	return std::min<float>(static_cast<float>(steady + (Rate.rate * Timedelta * Rate.fidelity * engine_load(Physics))), Rate.limit);
}

} // namespace smoke
