/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main generator of a diesel-electric which is a synchronous alternator with a rectifier (Alternator:,
// AlternatorLimit:), as the GST-1-2 of the SP32 ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32", vol. 1A, p. 97-101,
// 104): the rectified voltage it gives at its full excitation falls with the current along its limiting characteristic,
// which is given at RatedSpeed and goes with the revolutions; the field regulator (fieldregulator.h) leaves it a share of
// that excitation, and the voltage with it; the rectifier lets no current back. the manual gives neither the
// magnetisation curve of the machine nor its excitation circuit, so the excitation is this one share and not a current.
// held by physics::sp32::DieselElectricCircuit as `alternator`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, no state of its own

#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

#include "physics/components/groupedmotors/seriesmotorgroups.h"

namespace physics::sp32
{

class RectifiedAlternator
{
  public:
	// a row of AlternatorLimit:
	struct LimitPoint
	{
		double current{0.0}; // rectified [A]
		double voltage{0.0}; // rectified, at the full excitation and RatedSpeed [V]
	};

	struct Config
	{
		bool enabled{false}; // the section Alternator: is there
		double ratedSpeed{1500.0}; // RatedSpeed, at which AlternatorLimit: is given [rpm]
		double gearRatio{1.0}; // GearRatio, the revolutions of the alternator to those of the engine
		double maxVoltage{0.0}; // MaxVoltage, the rectified voltage the regulation doesn't let it go over [V]; 0, no such limit
		double efficiency{1.0}; // Efficiency, of the alternator with its rectifier
		std::vector<LimitPoint> limit; // AlternatorLimit:, by the current, from that of no load on
	};
	Config config;

	// what the rectifier takes the place of for a current the other way [ohm]: it lets next to none through
	static constexpr double blockingResistance{1000.0};

	bool IsDefined() const { return config.enabled && config.limit.size() > 1 && config.efficiency > 0.0 && config.ratedSpeed > 0.0; }

	// the voltage of the limiting characteristic [V] at the current [A]: linear between its rows, held past its ends
	double LimitVoltage(double const current) const
	{
		auto const next{nextPoint(current)};
		if (next == config.limit.begin())
		{
			return config.limit.front().voltage;
		}
		if (next == config.limit.end())
		{
			return config.limit.back().voltage;
		}
		auto const &previous{*std::prev(next)};
		return std::lerp(previous.voltage, next->voltage, (current - previous.current) / (next->current - previous.current));
	}
	// its slope by the current [V / A]
	double LimitSlope(double const current) const
	{
		auto const next{nextPoint(current)};
		if (next == config.limit.begin() || next == config.limit.end())
		{
			return 0.0;
		}
		auto const &previous{*std::prev(next)};
		return (next->voltage - previous.voltage) / (next->current - previous.current);
	}
	// the rectified voltage [V] at the revolutions of the alternator, the share of the full excitation and the current
	double Voltage(double const alternatorRpm, double const excitation, double const current) const
	{
		if (current < 0.0)
		{
			return Voltage(alternatorRpm, excitation, 0.0) - blockingResistance * current;
		}
		auto const unlimited{scale(alternatorRpm, excitation) * LimitVoltage(current)};
		return isCapped(unlimited) ? config.maxVoltage : unlimited;
	}
	// its slope by the current [V / A], not over 0
	double Slope(double const alternatorRpm, double const excitation, double const current) const
	{
		if (current < 0.0)
		{
			return -blockingResistance;
		}
		auto const factor{scale(alternatorRpm, excitation)};
		return isCapped(factor * LimitVoltage(current)) ? 0.0 : std::min(factor * LimitSlope(current), 0.0);
	}
	// the power the alternator takes from the crankshaft [W], giving the current at the voltage
	double ShaftPower(double const voltage, double const current) const { return std::max(voltage * current, 0.0) / config.efficiency; }

  private:
	// the first row over the current
	std::vector<LimitPoint>::const_iterator nextPoint(double const current) const
	{
		return std::ranges::find_if(config.limit, [current](LimitPoint const &point) { return point.current > current; });
	}
	// the electromotive force and the drop of the commutation both go with the frequency, so the whole characteristic goes
	// with the revolutions
	double scale(double const alternatorRpm, double const excitation) const { return std::clamp(excitation, 0.0, 1.0) * std::max(alternatorRpm, 0.0) / config.ratedSpeed; }
	bool isCapped(double const voltage) const { return config.maxVoltage > 0.0 && voltage > config.maxVoltage; }
};

// the alternator at its revolutions and excitation, as the groups of motors take it from its rectifier
// (seriesmotorgroups.h)
class AlternatorSource final : public VoltageSource
{
  public:
	AlternatorSource(RectifiedAlternator const &source, double const rpm, double const share) : alternator{&source}, alternatorRpm{rpm}, excitation{share} {}
	double Voltage(double const current) const override { return alternator->Voltage(alternatorRpm, excitation, current); }
	double Slope(double const current) const override { return alternator->Slope(alternatorRpm, excitation, current); }
	double OpenVoltage() const override { return alternator->Voltage(alternatorRpm, excitation, 0.0); }

  private:
	RectifiedAlternator const *alternator;
	double alternatorRpm;
	double excitation;
};

} // namespace physics::sp32
