#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "physics/steam/boiler.h"
#include "physics/steam/engine.h"
#include "physics/steam/locomotive.h"
#include "physics/steam/properties.h"
#include "physics/steam/valve_gear.h"

// the detailed (crank angle resolved) model of a steam locomotive, physics/steam/. it stands apart from the vehicle (nothing
// of it is in the vehicle physics), so it is tested on its own. the reference figures come from the Python model of the Pt31
// (fizyka/model) that the C++ code is a port of. the figures of that model in fifteen steady states are in
// docs/steam_detailed_reference.json: the boiler is checked against the first of them (20 km/h, 50% cutoff)

namespace
{

using namespace steam::detailed;

constexpr double pi{std::numbers::pi};

double relative_error(double const Value, double const Reference)
{
	return std::abs(Value - Reference) / std::abs(Reference);
}

// the mean figures of one revolution of the engine on steam of the given state
struct revolution
{
	double torque{0.0};
	double regulator_flow{0.0};
	double indicated_power{0.0};
	double chest_pressure{0.0};
};

revolution run_engine(double const Speed, double const Reverser)
{
	constexpr int steps{24};
	constexpr int revolutions{3};
	constexpr double boiler_pressure{15.72325e5};
	parameters const data;
	engine drive{data};
	drive.warm_up(505.0, 14.5e5, 620.0);
	auto const steam{saturation(boiler_pressure)};
	auto const omega{Speed / 3.6 / (data.wheel_diameter / 2.0)};
	auto const period{2.0 * pi / std::abs(omega)};
	revolution mean;
	for (auto turn{0}; turn < revolutions; ++turn)
	{
		mean = {};
		for (auto step{0}; step < steps; ++step)
		{
			engine_input input;
			input.regulator = Reverser != 0.0 ? 1.0 : 0.0;
			input.reverser = Reverser;
			input.boiler_pressure = boiler_pressure;
			input.steam_volume = steam.vapour_volume;
			input.steam_enthalpy = steam.vapour_enthalpy;
			input.superheater_temperature = 640.0;
			input.smokebox_pressure = 1.0e5;
			auto const output{drive.step(period / steps, omega, input)};
			mean.torque += output.torque / steps;
			mean.regulator_flow += output.regulator_flow / steps;
			mean.indicated_power += output.indicated_power / steps;
			mean.chest_pressure = output.chest_pressure;
		}
	}
	return mean;
}

} // namespace

TEST_CASE("steam tables: the saturation line agrees with IAPWS-IF97")
{
	// the boiling point at 1 bar and at 10 bar, K
	CHECK(saturation_temperature(1.0e5) == doctest::Approx(372.756).epsilon(1.0e-4));
	CHECK(saturation_temperature(10.0e5) == doctest::Approx(453.03).epsilon(1.0e-4));
	// and the other way round
	CHECK(saturation_pressure(saturation_temperature(15.0e5)) == doctest::Approx(15.0e5).epsilon(1.0e-5));
	auto const line{saturation(10.0e5)};
	CHECK(line.liquid_volume == doctest::Approx(0.0011273).epsilon(1.0e-3));
	CHECK(line.vapour_volume == doctest::Approx(0.19444).epsilon(1.0e-3));
	CHECK(line.vapour_enthalpy - line.liquid_enthalpy == doctest::Approx(2.0153e6).epsilon(2.0e-3));
}

TEST_CASE("steam tables: superheating lifts the volume and the enthalpy of the steam")
{
	auto const line{saturation(14.0e5)};
	auto const hot{superheated_steam(14.0e5, line.temperature + 100.0)};
	CHECK(hot.volume > 1.15 * line.vapour_volume);
	CHECK(hot.enthalpy > line.vapour_enthalpy + 1.9e5);
}

TEST_CASE("steam tables: hot steam is found again from its energy and volume, however hot it is")
{
	// steam shut in and compressed in a cylinder gets hotter than any the superheater gives
	for (auto const pressure : {1.0e5, 5.0e5, 15.0e5})
	{
		for (auto const superheat : {100.0, 325.0, 335.0, 450.0, 570.0, 800.0})
		{
			CAPTURE(pressure);
			CAPTURE(superheat);
			auto const temperature{saturation_temperature(pressure) + superheat};
			auto const steam{superheated_steam(pressure, temperature)};
			auto const found{state_from_energy_and_volume(steam.energy, steam.volume)};
			CHECK(found.pressure == doctest::Approx(pressure).epsilon(1.0e-6));
			CHECK(found.temperature == doctest::Approx(temperature).epsilon(1.0e-6));
			CHECK(found.dryness == 1.0);
		}
	}
	// at the pressure of the atmosphere such steam is all but an ideal gas
	CHECK(superheated_steam(1.0e5, 900.0).volume == doctest::Approx(461.526 * 900.0 / 1.0e5).epsilon(1.0e-3));
}

TEST_CASE("valve gear: the cutoff found for the weigh shaft is the one asked for, and the gear reverses")
{
	parameters const data;
	valve_gear gear{data.valve_gear, data.cylinders};
	for (auto const cutoff : {30.0, 50.0, 80.0})
	{
		auto const forward{valve_timing(gear, weighshaft_for_cutoff(gear, cutoff, true))};
		// the front end of the cylinder is the one the cutoff is asked for
		CHECK(forward.forward);
		CHECK(forward.cutoff[0] == doctest::Approx(cutoff).epsilon(0.005));
		CHECK(std::abs(forward.cutoff[1] - cutoff) < 4.0);
		// the events, in per cent of the stroke: the steam is let out of the cylinder before it is shut in again for the compression, and admitted just before the dead centre
		CHECK(forward.release[0] > forward.compression[0]);
		CHECK(forward.admission[0] > 95.0);
		auto const backward{valve_timing(gear, weighshaft_for_cutoff(gear, cutoff, false))};
		CHECK_FALSE(backward.forward);
		CHECK(backward.cutoff[0] == doctest::Approx(cutoff).epsilon(0.005));
	}
}

TEST_CASE("valve gear: marching along the crank angle gives the same position as following it")
{
	parameters const data;
	valve_gear gear{data.valve_gear, data.cylinders};
	auto const target{gear.follow(4.0, -0.2)};
	gear.reset();
	valve_position marched{};
	for (auto step{0}; step <= 400; ++step)
	{
		marched = gear.solve(4.0 * step / 400, -0.2);
	}
	CHECK(marched.valve == doctest::Approx(target.valve).epsilon(1.0e-6));
}

TEST_CASE("engine: the mean figures agree with the reference model at 60 km/h with 27.8% steps of the reverser")
{
	auto const mean{run_engine(60.0, 0.278)};
	CHECK(relative_error(mean.torque, 62352.7) < 0.01);
	CHECK(relative_error(mean.regulator_flow, 2.64389) < 0.01);
	CHECK(relative_error(mean.indicated_power, 1.228e6) < 0.01);
	CHECK(relative_error(mean.chest_pressure, 1.56126e6 - 0.0) < 0.05);
}

TEST_CASE("engine: full gear at a crawl gives the greatest torque, the reverse gear the opposite sign")
{
	auto const slow{run_engine(3.0, 1.0)};
	CHECK(relative_error(slow.torque, 175428.0) < 0.01);
	auto const reversed{run_engine(-30.0, -0.5)};
	CHECK(reversed.torque < 0.0);
	CHECK(relative_error(reversed.torque, -118155.0) < 0.01);
}

TEST_CASE("engine: with the regulator shut the engine takes air and brakes the wheels")
{
	auto const idle{run_engine(50.0, 0.0)};
	CHECK(idle.regulator_flow == 0.0);
	CHECK(idle.torque < 0.0);
}

TEST_CASE("locomotive: coasting fast, or with the gear against the motion, the steam shut in the cylinders gives numbers")
{
	struct drive_state
	{
		double speed; // km/h
		double regulator;
		double reverser;
	};
	for (auto const &state : {drive_state{110.0, 0.0, 0.0}, drive_state{110.0, 0.0, 0.3}, drive_state{30.0, 0.3, -0.5}, drive_state{30.0, 0.3, -0.8}})
	{
		CAPTURE(state.speed);
		CAPTURE(state.reverser);
		locomotive machine;
		locomotive_controls controls;
		controls.regulator = state.regulator;
		controls.reverser = state.reverser;
		auto const omega{state.speed / 3.6 / (parameters{}.wheel_diameter / 2.0)};
		auto finite{true};
		auto torque{0.0};
		for (auto step{0}; step < 400; ++step)
		{
			auto const output{machine.step(0.01, omega, controls, {})};
			finite = finite && std::isfinite(output.torque) && std::isfinite(output.chest_pressure) && std::isfinite(output.steam_temperature) &&
			         std::ranges::all_of(output.chamber_pressures, [](double const Pressure) { return std::isfinite(Pressure); });
			torque += output.torque / 400.0;
		}
		CHECK(finite);
		// and the engine brakes the wheels
		CHECK(torque < 0.0);
	}
}

TEST_CASE("boiler: the fire, the draught and the heat exchange agree with the steady state of the reference model")
{
	parameters const data;
	boiler fire{data};
	fire.set_state(14.7124311480545 * bar + data.ambient.pressure, 9.497719320178385);
	fire.fuel_mass = 432.71918718087386;
	fire.clinker_mass = 0.012287518053391552;
	fire.air_flow = 4.554070177742238;
	fire.superheater_temperature = 344.71654154353615 + kelvin;
	boiler_input input;
	input.regulator_flow = 2.2152576566626885;
	input.auxiliary_flow = 0.02;
	input.nozzle_flow = 2.209533762842864;
	input.nozzle_velocity = 247.0;
	input.nozzle_volume = 3.4;
	input.firing = 0.4477;
	// the reference point is the state after a step, so the figures agree to a fraction of a per cent
	auto const output{fire.step(1.0e-6, input)};
	CHECK(relative_error(output.fire.burnt, 0.44767) < 0.002);
	CHECK(relative_error(output.fire.adiabatic_temperature - kelvin, 1670.76) < 0.002);
	CHECK(relative_error(output.fire.firebox_exit_temperature - kelvin, 1044.15) < 0.005);
	CHECK(relative_error(output.fire.smokebox_temperature - kelvin, 317.42) < 0.005);
	CHECK(relative_error(output.fire.gas_flow, 5.44244) < 0.002);
	CHECK(relative_error(output.fire.fire_heat / 1.0e3, 10332.4) < 0.005);
	CHECK(relative_error(output.fire.excess_air, 1.44984) < 0.002);
	CHECK(relative_error(output.heat_to_water / 1.0e3, 8065.0) < 0.005);
	CHECK(relative_error(output.smokebox_vacuum, 756.3) < 0.02);
	// at the working pressure the safety valves are blowing
	CHECK(output.safety_valve_flow > 1.0);
}

TEST_CASE("boiler: the water and the steam keep the mass and the energy of the boiler")
{
	parameters const data;
	boiler tank{data};
	tank.set_state(10.0 * bar + data.ambient.pressure, data.boiler.water_volume_normal);
	auto const mass{tank.mass};
	boiler_input input;
	input.regulator_flow = 1.0;
	input.dampers = 1.0;
	auto const energy{tank.energy};
	auto const output{tank.step(1.0, input)};
	// a second of taking a kilogram of steam out of a boiler with no feed
	CHECK(tank.mass == doctest::Approx(mass - 1.0).epsilon(1.0e-6));
	CHECK(tank.pressure < 10.0 * bar + data.ambient.pressure);
	// the energy: the heat of the fire comes in, the steam taken carries its enthalpy out, the lagging loses the rest
	CHECK(output.safety_valve_flow == 0.0);
	CHECK(output.blower_flow == 0.0);
	CHECK(output.heat_lost > 0.0);
	CHECK(tank.energy == doctest::Approx(energy + output.heat_to_water - 1.0 * output.enthalpy_taken - output.heat_lost).epsilon(1.0e-12));
	// the steam leaves with some 2.78 MJ a kilogram at this pressure, so the boiler has that much less
	CHECK(energy - tank.energy + output.heat_to_water - output.heat_lost == doctest::Approx(2.78e6).epsilon(0.01));
}

TEST_CASE("boiler: the feed brings its mass and the heat of its water, and none under the pressure the injectors need")
{
	parameters const data;
	boiler fed{data};
	fed.set_state(10.0 * bar + data.ambient.pressure, data.boiler.water_volume_normal);
	CHECK(fed.takes_feed());
	auto const mass{fed.mass};
	auto const energy{fed.energy};
	boiler_input input;
	input.feed_flow = 4.0;
	auto const output{fed.step(1.0, input)};
	CHECK(fed.mass == doctest::Approx(mass + 4.0).epsilon(1.0e-9));
	// four kilograms of water at 12 °C: some 50 kJ each over the freezing point
	auto const brought{fed.energy - energy - output.heat_to_water + output.heat_lost};
	CHECK(brought == doctest::Approx(4.0 * 4186.0 * 12.0).epsilon(1.0e-6));
	// under 3 bar the injectors don't work: the boiler takes nothing of the feed it is given
	boiler low{data};
	low.set_state(2.0 * bar + data.ambient.pressure, data.boiler.water_volume_normal);
	CHECK_FALSE(low.takes_feed());
	auto const low_mass{low.mass};
	low.step(1.0, input);
	CHECK(low.mass == doctest::Approx(low_mass).epsilon(1.0e-12));
}

TEST_CASE("boiler: the safety valves open at the working pressure and shut again a little under it")
{
	parameters const data;
	boiler_input const input;
	auto const blowing{[&data, &input](boiler &Boiler, double const Gauge) {
		Boiler.set_state(Gauge + data.ambient.pressure, data.boiler.water_volume_normal);
		return Boiler.step(1.0e-6, input).safety_valve_flow;
	}};
	boiler valves{data};
	auto const working{data.boiler.working_pressure};
	auto const shut{working - data.boiler.safety_valves.blowdown};
	// under the working pressure they stay shut
	CHECK(blowing(valves, working - 0.2e5) == 0.0);
	CHECK_FALSE(valves.safety_valves_open);
	// at it they pop
	CHECK(blowing(valves, working + 0.05e5) > 0.0);
	CHECK(valves.safety_valves_open);
	// and go on blowing as the pressure falls, until it is under the working pressure by their blowdown
	CHECK(blowing(valves, shut + 0.1e5) > 0.0);
	CHECK(valves.safety_valves_open);
	CHECK(blowing(valves, shut - 0.1e5) == 0.0);
	CHECK_FALSE(valves.safety_valves_open);
	// shut, they stay shut on the way back up to the working pressure
	CHECK(blowing(valves, shut + 0.1e5) == 0.0);
	CHECK_FALSE(valves.safety_valves_open);
}

TEST_CASE("boiler: the blower and the blowdown take nothing without a pressure over the air outside")
{
	parameters const data;
	boiler_input input;
	input.blower = 1.0;
	input.blowdown = 5.0;
	// a boiler gone cold, under the pressure of the air: the blower blows no steam (and adds none), the valve lets no water out
	boiler cold{data};
	cold.set_state(0.8 * bar, data.boiler.water_volume_normal);
	auto const cold_mass{cold.mass};
	auto const none{cold.step(1.0, input)};
	CHECK(none.blower_flow == 0.0);
	CHECK(cold.mass == doctest::Approx(cold_mass).epsilon(1.0e-12));
	// at the working pressure the blowdown is the flow asked for, at a quarter of it half of that
	boiler full{data};
	full.set_state(data.boiler.working_pressure - 0.1e5 + data.ambient.pressure, data.boiler.water_volume_normal);
	input.blower = 0.0;
	auto const full_mass{full.mass};
	full.step(1.0, input);
	CHECK(full_mass - full.mass == doctest::Approx(5.0 * std::sqrt((data.boiler.working_pressure - 0.1e5) / data.boiler.working_pressure)).epsilon(1.0e-6));
	boiler quarter{data};
	quarter.set_state(data.boiler.working_pressure / 4.0 + data.ambient.pressure, data.boiler.water_volume_normal);
	auto const quarter_mass{quarter.mass};
	quarter.step(1.0, input);
	CHECK(quarter_mass - quarter.mass == doctest::Approx(2.5).epsilon(1.0e-6));
	// the valve held open can't let out more water than the boiler holds: the mass stays over nothing, the figures stay numbers
	boiler drained{data};
	drained.set_state(10.0 * bar + data.ambient.pressure, 0.5);
	input.blowdown = 1.0e6;
	for (auto step{0}; step < 20; ++step)
	{
		drained.step(1.0, input);
	}
	CHECK(drained.mass > 0.0);
	CHECK(std::isfinite(drained.pressure));
	CHECK(std::isfinite(drained.energy));
}

TEST_CASE("boiler: the crown bared to a hot fire melts the fusible plug, which then empties the boiler")
{
	parameters const data;
	boiler bared{data};
	// the water a good way under the lowest level allowed, over the fire of the steady state of the reference model
	bared.set_state(12.0 * bar + data.ambient.pressure, data.boiler.water_volume_min - 0.2 * data.boiler.water_surface);
	bared.fuel_mass = 432.71918718087386;
	bared.air_flow = 4.554070177742238;
	bared.superheater_temperature = 344.71654154353615 + kelvin;
	boiler_input input;
	input.nozzle_flow = 2.209533762842864;
	input.nozzle_velocity = 247.0;
	input.nozzle_volume = 3.4;
	CHECK_FALSE(bared.fusible_plug_melted);
	bared.step(1.0e-3, input);
	CHECK(bared.fusible_plug_melted);
	// melted, it lets the steam out, with nothing else taken
	auto const mass{bared.mass};
	bared.step(1.0, input);
	CHECK(bared.mass < mass - 0.1);
	// with the water over the crown the same fire leaves the plug whole
	boiler covered{data};
	covered.set_state(12.0 * bar + data.ambient.pressure, data.boiler.water_volume_normal);
	covered.fuel_mass = bared.fuel_mass;
	covered.air_flow = 4.554070177742238;
	covered.step(1.0e-3, input);
	CHECK_FALSE(covered.fusible_plug_melted);
}

TEST_CASE("engine: the open cylinder cocks let steam out of the cylinders, the shut ones none at this pressure")
{
	constexpr double boiler_pressure{10.0e5};
	parameters const data;
	auto const steam{saturation(boiler_pressure)};
	auto const cocks_flow{[&data, &steam](bool const Open) {
		engine drive{data};
		drive.warm_up(480.0, 9.0e5, 600.0);
		engine_input input;
		input.regulator = 0.3;
		input.reverser = 0.7;
		input.cylinder_cocks = Open;
		input.boiler_pressure = boiler_pressure;
		input.steam_volume = steam.vapour_volume;
		input.steam_enthalpy = steam.vapour_enthalpy;
		input.superheater_temperature = 600.0;
		input.smokebox_pressure = 1.0e5;
		auto flow{0.0};
		for (auto step{0}; step < 40; ++step)
		{
			flow += drive.step(0.05, 2.0, input).cocks_flow;
		}
		return flow / 40.0;
	}};
	CHECK(cocks_flow(true) > 0.01);
	CHECK(cocks_flow(false) == 0.0);
}

TEST_CASE("locomotive: the air it works in sets the gauge pressure it shows and the heat it loses")
{
	locomotive_controls const controls;
	locomotive lowland;
	locomotive mountain;
	ambient_parameters thin;
	thin.pressure = 0.8e5;
	thin.temperature = 253.15;
	mountain.set_ambient(thin);
	auto const at_sea{lowland.step(0.05, 0.0, controls, {})};
	auto const up_high{mountain.step(0.05, 0.0, controls, {})};
	// the same boiler shows the more on its gauge the thinner the air about it, by the difference of the two
	CHECK(up_high.boiler_pressure - at_sea.boiler_pressure == doctest::Approx((1.01325e5 - 0.8e5) / bar).epsilon(1.0e-3));
	// and loses the more heat to the colder air
	CHECK(up_high.lagging_loss > at_sea.lagging_loss);
}

TEST_CASE("locomotive: a few seconds under steam keep the stores and the pressure sane")
{
	locomotive engine;
	locomotive_controls controls;
	controls.regulator = 0.5;
	controls.reverser = 0.5;
	controls.live_steam_injector = 1.0;
	controls.firing = 0.4;
	locomotive_output output;
	auto const water{engine.tender_water};
	for (auto step{0}; step < 200; ++step)
	{
		output = engine.step(0.05, 3.0, controls, {});
	}
	CHECK(std::isfinite(output.rim_force));
	CHECK(output.boiler_pressure > 0.0);
	CHECK(output.boiler_pressure < 20.0);
	CHECK(output.tender_water < water);
	CHECK(output.locomotive_mass > 90000.0);
	CHECK(output.tender_mass > 0.0);
}

TEST_CASE("engine: a time step that isn't a positive number leaves the engine as it was and gives no force")
{
	parameters const data;
	engine drive{data};
	drive.warm_up(505.0, 14.5e5, 620.0);
	auto const steam{saturation(15.72325e5)};
	engine_input input;
	input.regulator = 1.0;
	input.reverser = 0.6;
	input.boiler_pressure = 15.72325e5;
	input.steam_volume = steam.vapour_volume;
	input.steam_enthalpy = steam.vapour_enthalpy;
	input.superheater_temperature = 640.0;
	input.smokebox_pressure = 1.0e5;
	engine_output before;
	for (auto step{0}; step < 20; ++step)
	{
		before = drive.step(0.01, 8.0, input);
	}
	// one like it, which gets none of the steps below
	engine untouched{drive};
	auto const as_before{[&before](engine_output const &Output) {
		CHECK(Output.crank == before.crank);
		CHECK(Output.chest_pressure == before.chest_pressure);
		CHECK((Output.chamber_pressures == before.chamber_pressures));
		CHECK((Output.wall_temperatures == before.wall_temperatures));
	}};
	for (auto const bad : {0.0, -0.01, std::numeric_limits<double>::quiet_NaN(), -std::numeric_limits<double>::infinity()})
	{
		auto const output{drive.step(bad, 8.0, input)};
		CHECK(output.torque == 0.0);
		CHECK(output.rim_force == 0.0);
		CHECK(output.regulator_flow == 0.0);
		CHECK(std::isfinite(output.chest_pressure));
		CHECK(output.nozzle_velocity == 0.0);
		as_before(output);
	}
	// the wheels at a velocity that isn't a number: the same
	for (auto const bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
	{
		auto const output{drive.step(0.01, bad, input)};
		CHECK(output.torque == 0.0);
		as_before(output);
	}
	// and it goes on from there as if nothing happened: to the bit as the one which got no such step, so nothing in it changed,
	// what the figures of a step don't show (the masses, the energies, the cylinder castings) among it
	auto after{drive.step(0.01, 8.0, input)};
	CHECK(std::isfinite(after.torque));
	CHECK(after.torque > 0.0);
	CHECK(after.crank != before.crank);
	auto expected{untouched.step(0.01, 8.0, input)};
	for (auto step{0}; step < 20; ++step)
	{
		CHECK(after.torque == expected.torque);
		CHECK(after.crank == expected.crank);
		CHECK(after.chest_pressure == expected.chest_pressure);
		CHECK(after.exhaust.pressure == expected.exhaust.pressure);
		CHECK((after.chamber_pressures == expected.chamber_pressures));
		CHECK((after.wall_temperatures == expected.wall_temperatures));
		after = drive.step(0.01, 8.0, input);
		expected = untouched.step(0.01, 8.0, input);
	}
}

TEST_CASE("engine: a step far too long, or wheels far too fast, is cut to what a call can work through")
{
	parameters const data;
	engine drive{data};
	drive.warm_up(505.0, 14.5e5, 620.0);
	auto const steam{saturation(15.72325e5)};
	engine_input input;
	input.regulator = 0.3;
	input.reverser = 0.4;
	input.boiler_pressure = 15.72325e5;
	input.steam_volume = steam.vapour_volume;
	input.steam_enthalpy = steam.vapour_enthalpy;
	input.superheater_temperature = 640.0;
	input.smokebox_pressure = 1.0e5;
	// an hour in one step: a second of it is taken, the same as a step of a second
	engine other{drive};
	auto const hour{drive.step(3600.0, 5.0, input)};
	auto const second{other.step(1.0, 5.0, input)};
	CHECK(std::isfinite(hour.torque));
	CHECK(hour.torque == second.torque);
	CHECK(hour.crank == second.crank);
	// a billion radians a second would be a billion substeps and an int overflown: the wheels turn at the limit instead
	auto const fast{drive.step(0.001, 1.0e9, input)};
	CHECK(std::isfinite(fast.torque));
	CHECK(std::isfinite(fast.chest_pressure));
}

TEST_CASE("boiler: a time step that isn't a positive number leaves the boiler as it was")
{
	parameters const data;
	boiler tank{data};
	boiler_input input;
	input.regulator_flow = 1.0;
	input.dampers = 1.0;
	input.firing = 0.5;
	auto const first{tank.step(0.5, input)};
	auto const mass{tank.mass};
	auto const energy{tank.energy};
	auto const fuel{tank.fuel_mass};
	for (auto const bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()})
	{
		auto const output{tank.step(bad, input)};
		CHECK(output.heat_to_water == first.heat_to_water);
	}
	CHECK(tank.mass == mass);
	CHECK(tank.energy == energy);
	CHECK(tank.fuel_mass == fuel);
	CHECK(std::isfinite(tank.pressure));
}

TEST_CASE("locomotive: with the tender empty the firing puts no coal on the grate")
{
	locomotive_controls firing;
	firing.regulator = 0.3;
	firing.reverser = 0.5;
	firing.firing = 0.4;
	auto idle{firing};
	idle.firing = 0.0;
	// an empty tender with the fireman shovelling, and a full one with him standing by: the same fire
	locomotive empty;
	empty.tender_coal = 0.0;
	locomotive standing_by;
	locomotive_output with_none;
	locomotive_output with_rest;
	for (auto step{0}; step < 100; ++step)
	{
		with_none = empty.step(0.05, 3.0, firing, {});
		with_rest = standing_by.step(0.05, 3.0, idle, {});
	}
	CHECK(with_none.tender_coal == 0.0);
	CHECK(with_none.fuel_on_grate == with_rest.fuel_on_grate);
	CHECK(with_none.boiler_pressure == with_rest.boiler_pressure);
	// the last of the coal: a kilogram in the tender is a kilogram on the grate, whatever the shovel asks for
	locomotive last;
	last.tender_coal = 1.0;
	locomotive fed;
	auto shovel{idle};
	for (auto step{0}; step < 100; ++step)
	{
		with_none = last.step(0.05, 3.0, firing, {});
		// 0.4 kg/s for the 2.5 s the kilogram lasts
		shovel.firing = step < 50 ? 0.4 : 0.0;
		with_rest = fed.step(0.05, 3.0, shovel, {});
	}
	CHECK(with_none.tender_coal == 0.0);
	CHECK(with_none.fuel_on_grate == doctest::Approx(with_rest.fuel_on_grate).epsilon(1.0e-9));
	// taking coal off the grate back into the tender isn't firing
	locomotive back;
	auto const grate{back.steam_boiler.fuel_mass};
	auto negative{idle};
	negative.firing = -5.0;
	auto const coal{back.tender_coal};
	back.step(0.05, 0.0, negative, {});
	CHECK(back.tender_coal == coal);
	CHECK(back.steam_boiler.fuel_mass <= grate);
}

TEST_CASE("locomotive: the injectors feed what the tender holds, and take no water while the boiler takes no feed")
{
	locomotive_controls feeding;
	feeding.live_steam_injector = 1.0;
	locomotive_controls const idle;
	// an empty tender with the injector on, and a full one with it off: the same boiler
	locomotive empty;
	empty.tender_water = 0.0;
	locomotive standing_by;
	locomotive_output with_none;
	locomotive_output with_rest;
	for (auto step{0}; step < 40; ++step)
	{
		with_none = empty.step(0.05, 0.0, feeding, {});
		with_rest = standing_by.step(0.05, 0.0, idle, {});
	}
	CHECK(with_none.tender_water == 0.0);
	CHECK(with_none.feed_flow == 0.0);
	CHECK(with_none.water_mass == with_rest.water_mass);
	// the last of the water: two kilograms in the tender are two kilograms in the boiler, whatever the injector could give
	locomotive last;
	last.tender_water = 2.0;
	auto fed{0.0};
	for (auto step{0}; step < 40; ++step)
	{
		with_none = last.step(0.05, 0.0, feeding, {});
		fed += with_none.feed_flow * 0.05;
	}
	CHECK(with_none.tender_water == 0.0);
	CHECK(fed == doctest::Approx(2.0).epsilon(1.0e-9));
	// (the boiler fed runs a little cooler, so it also blows a little less off: the two differ by a hair over the two kilograms)
	CHECK(with_none.water_mass - with_rest.water_mass == doctest::Approx(2.0).epsilon(0.05));
	// a boiler under the pressure the injectors need: the tender keeps its water, and no feeding is shown
	parameters const data;
	locomotive low;
	low.steam_boiler.set_state(2.0 * bar + data.ambient.pressure, data.boiler.water_volume_normal);
	auto const water{low.tender_water};
	auto const low_mass{low.steam_boiler.mass};
	with_none = low.step(0.05, 0.0, feeding, {});
	CHECK(with_none.feed_flow == 0.0);
	CHECK(low.tender_water == water);
	CHECK(low.steam_boiler.mass == doctest::Approx(low_mass).epsilon(1.0e-9));
}

TEST_CASE("locomotive: a time step that isn't a number changes nothing and gives numbers")
{
	locomotive engine;
	locomotive_controls controls;
	controls.regulator = 0.5;
	controls.reverser = 0.5;
	controls.live_steam_injector = 1.0;
	controls.firing = 0.4;
	controls.sanding = true;
	engine.step(0.05, 3.0, controls, {});
	auto const water{engine.tender_water};
	auto const coal{engine.tender_coal};
	auto const sand{engine.sand};
	for (auto const bad : {0.0, -0.05, std::numeric_limits<double>::quiet_NaN()})
	{
		auto const output{engine.step(bad, 3.0, controls, {})};
		CHECK(output.rim_force == 0.0);
		CHECK(std::isfinite(output.rim_power));
		CHECK(std::isfinite(output.boiler_pressure));
	}
	CHECK(std::isfinite(engine.step(0.05, std::numeric_limits<double>::quiet_NaN(), controls, {}).rim_power));
	CHECK(engine.tender_water < water); // the step with the wheels at no number still took its time: the injector fed
	CHECK(engine.tender_coal < coal);
	CHECK(std::isfinite(engine.steam_boiler.superheater_temperature));
	CHECK(engine.sand < sand);
}
