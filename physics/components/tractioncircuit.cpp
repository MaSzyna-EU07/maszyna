/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/tractioncircuit.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <span>

namespace physics
{

namespace
{

// the resistance of copper at the temperature, from that at the temperature it is given at
double copper(double const Resistance, double const From, double const Temperature)
{
	return Resistance * (235.0 + Temperature) / (235.0 + From);
}

// the voltage of the generator of the electromotive force on the branches of currents I = A U + B: a branch whose current
// would go back is held at none, so it is left out and the voltage found again without it
double solveVoltage(double const Emf, double const BrushDrop, double const Resistance, std::span<double> const A, std::span<double> const B)
{
	auto voltage{std::max(Emf, 0.0)};
	for (std::size_t pass = 0; pass <= A.size(); ++pass)
	{
		auto const sumA{std::accumulate(A.begin(), A.end(), 0.0)};
		if (sumA <= 0.0)
		{
			return std::max(Emf, 0.0);
		}
		auto const sumB{std::accumulate(B.begin(), B.end(), 0.0)};
		voltage = (Emf - BrushDrop - Resistance * sumB) / (1.0 + Resistance * sumA);
		if (Emf <= 0.0)
		{
			voltage = std::max(voltage, 0.0);
		}
		auto left{false};
		for (std::size_t k = 0; k < A.size(); ++k)
		{
			if (A[k] > 0.0 && A[k] * voltage + B[k] < 0.0)
			{
				A[k] = 0.0;
				B[k] = 0.0;
				left = true;
			}
		}
		if (false == left)
		{
			break;
		}
	}
	return voltage;
}

} // namespace

double TractionCircuit::share(int const Stage, double const Temperature) const
{
	auto const stage{std::clamp(Stage, 0, static_cast<int>(config.fieldShare.size()) - 1)};
	auto const shunt{config.shuntResistance[stage]};
	if (stage > 0 && shunt > 0.0)
	{
		// the shunt (fechral, its resistance all but steady with the heat) and the copper of the field in parallel
		auto const field{copper(config.fieldResistance, 15.0, Temperature)};
		return shunt / (shunt + field);
	}
	return config.fieldShare[stage];
}

double TractionCircuit::Flux(double const Current, int const Stage, double const Temperature) const
{
	auto const field{share(Stage, Temperature) * std::abs(Current)};
	return config.fluxA * std::tanh(field / config.fluxB) + config.fluxC * field;
}

double TractionCircuit::FieldResistance(int const Stage, double const Temperature) const
{
	// the field with its shunt in parallel takes the share alpha of the current: its resistance is alpha Rf
	return share(Stage, Temperature) * copper(config.fieldResistance, 15.0, Temperature);
}

double TractionCircuit::BranchResistance(int const Stage, double const Temperature) const
{
	return copper(config.armatureResistance, 15.0, Temperature) + FieldResistance(Stage, Temperature);
}

void TractionCircuit::Reset(std::size_t const Motors, double const Temperature)
{
	currents.assign(Motors, 0.0);
	moments.assign(Motors, 0.0);
	temperatures.assign(Motors, Temperature);
	generatorTemperature = Temperature;
	voltage = 0.0;
	current = 0.0;
	slipping = false;
}

std::span<double const> TractionCircuit::Update(Inputs const &In)
{
	auto const count{std::min(In.closed.size(), In.omega.size())};
	if (currents.size() != count)
	{
		Reset(count, In.ambient);
	}
	emf = In.emf;
	generatorRpm = In.generatorRpm;
	if (In.dt <= 0.0)
	{
		return moments;
	}
	auto const generatorResistance{copper(config.generatorResistance, 20.0, generatorTemperature)};
	// each closed branch: I_new = A U + B, its electromotive force linearised in the current
	std::vector<double> a(count, 0.0);
	std::vector<double> b(count, 0.0);
	for (std::size_t k = 0; k < count; ++k)
	{
		if (false == In.closed[k])
		{
			currents[k] *= std::exp(-In.dt / openTime);
			if (currents[k] < smallestCurrent)
			{
				currents[k] = 0.0;
			}
			continue;
		}
		auto const resistance{BranchResistance(In.stage, temperatures[k])};
		auto const before{std::max(currents[k], 0.0)};
		auto const omega{In.omega[k]};
		auto const counter{Flux(before, In.stage, temperatures[k]) * omega};
		// the rise of the electromotive force with the current [ohm]: the series motor stiffens at speed
		auto const stiffness{std::max((Flux(before + 1.0, In.stage, temperatures[k]) - Flux(before, In.stage, temperatures[k])) * omega, 0.0)};
		auto const denominator{1.0 + In.dt * (resistance + stiffness) / config.inductance};
		a[k] = In.dt / config.inductance / denominator;
		b[k] = (currents[k] - In.dt / config.inductance * (counter - stiffness * before + config.brushDrop)) / denominator;
	}
	voltage = solveVoltage(In.emf, config.generatorBrushDrop, generatorResistance, a, b);
	current = 0.0;
	moments.assign(count, 0.0);
	for (std::size_t k = 0; k < count; ++k)
	{
		if (In.closed[k])
		{
			// the current of a branch goes one way: the motors don't brake the generator
			currents[k] = std::max(a[k] * voltage + b[k], 0.0);
		}
		current += currents[k];
		auto const omega{In.omega[k]};
		auto const rpm{std::abs(omega) * 60.0 / (2.0 * std::numbers::pi)};
		auto const loss{rpm >= 1.0 ? config.constantLoss * std::min(1.0, rpm / config.minLossRpm) / std::abs(omega) : 0.0};
		moments[k] = Flux(currents[k], In.stage, temperatures[k]) * currents[k] - (omega >= 0.0 ? loss : -loss);
		if (currents[k] <= 0.0 && std::abs(omega) < 1.0)
		{
			moments[k] = 0.0;
		}
	}
	updateSlipRelays(In.stage, In.closed);
	updateTemperatures(In.ambient, In.stage, In.dt);
	return moments;
}

void TractionCircuit::updateSlipRelays(int const Stage, std::span<bool const> const Closed)
{
	if (config.slipRelayVoltage <= 0.0)
	{
		slipping = false;
		return;
	}
	auto bridge{0.0};
	for (std::size_t k = 0; k + 1 < currents.size(); k += 2)
	{
		// a pair with a branch open, running on part of the motors, has no bridge
		if (false == Closed[k] || false == Closed[k + 1])
		{
			continue;
		}
		auto const field{0.5 * (FieldResistance(Stage, temperatures[k]) + FieldResistance(Stage, temperatures[k + 1]))};
		bridge = std::max(bridge, field * std::abs(currents[k] - currents[k + 1]));
	}
	if (bridge >= config.slipRelayVoltage)
	{
		slipping = true;
	}
	else if (bridge < config.slipRelayVoltage * config.slipRelayReturn)
	{
		slipping = false;
	}
}

void TractionCircuit::updateTemperatures(double const Ambient, int const Stage, double const Dt)
{
	if (config.motorCapacity > 0.0 && config.motorTime > 0.0)
	{
		auto const conductance{config.motorCapacity / config.motorTime};
		for (std::size_t k = 0; k < currents.size(); ++k)
		{
			auto const heat{BranchResistance(Stage, temperatures[k]) * currents[k] * currents[k]};
			temperatures[k] += (heat - conductance * (temperatures[k] - Ambient)) / config.motorCapacity * Dt;
		}
	}
	if (config.generatorCapacity > 0.0)
	{
		auto const heat{copper(config.generatorResistance, 20.0, generatorTemperature) * current * current + 8000.0 * (voltage / 570.0) * (voltage / 570.0)};
		generatorTemperature += (heat - config.generatorConductance * (generatorTemperature - Ambient)) / config.generatorCapacity * Dt;
	}
}

double TractionCircuit::GeneratorMoment(double const Omega) const
{
	if (Omega < 1.0)
	{
		return 0.0;
	}
	auto const rpm{Omega * 60.0 / (2.0 * std::numbers::pi)};
	auto const ratio{config.generatorRpm > 0.0 ? rpm / config.generatorRpm : 0.0};
	auto const constant{config.generatorConstantLoss * std::pow(ratio, 1.5) * (0.4 + 0.6 * (emf / 500.0) * (emf / 500.0)) + 0.005 * std::max(voltage * current, 0.0)};
	return (emf * current + constant) / Omega;
}

void TractionCircuit::Restore(State const &Saved)
{
	currents = Saved.currents;
	temperatures = Saved.temperatures;
	moments.assign(currents.size(), 0.0);
	generatorTemperature = Saved.generatorTemperature;
	slipping = Saved.slipping;
	voltage = Saved.voltage;
	current = Saved.current;
	emf = Saved.emf;
}

} // namespace physics
