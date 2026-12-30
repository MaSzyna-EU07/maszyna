/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the traction of an induction motor drive cut off over a speed. three thresholds which don't depend on each other, each
// from the .fiz of the vehicle and none without its key: one which always holds, one of the shunting mode of the drive and
// one of running on the genset. only the demand of traction is taken away, so the force falls and comes back at the rate of
// the drive, and the electrodynamic brake works as without it. held by physics::Vehicle as tractionCut: the definition in
// `config`, the state behind queries

#pragma once

#include <algorithm>
#include <cmath>

namespace physics
{

class TractionCut
{
  public:
	struct Config
	{
		// TractionCutSpeed: over this speed there is no traction [km/h]; 0, no such threshold
		double speed{0.0};
		// TractionCutReset: having been cut off, the traction comes back under this speed [km/h]
		double resetSpeed{0.0};
		// TractionCutZero: and only once the driver has asked for no power
		bool resetAtZero{false};
		// ShuntVmax: over this speed there is no traction in the shunting mode [km/h]; 0, the drive has no such mode
		double shuntSpeed{0.0};
		// ShuntForceRatio: the share of the force the shunting mode leaves
		double shuntForceRatio{1.0};
		// GensetVmax: over this speed there is no traction on the genset [km/h]; 0, no such threshold
		double gensetSpeed{0.0};
	};
	Config config;

	// what the drive does in the step
	struct Step
	{
		double speed{0.0}; // [km/h]
		double demand{0.0}; // the share of the force asked for, 0..1
		bool shunting{false}; // in the shunting mode
		bool genset{false}; // fed by the genset
		bool logarithmic{false}; // the force follows the demand by the logarithmic characteristic of the drive (eimclf)
	};

	bool HasShuntMode() const { return config.shuntSpeed > 0.0; }
	// over TractionCutSpeed, or not back from there yet
	bool IsTripped() const { return tripped; }
	// slow enough at the speed [km/h] for the traction to come back, once the driver asks for no power
	bool WaitsForZero(double const Speed) const { return tripped && config.resetAtZero && Speed <= config.resetSpeed; }
	void Restore(bool const Tripped) { tripped = Tripped; }

	// puts the values of the .fiz in the ranges they work in
	void Limit()
	{
		if (config.resetSpeed <= 0.0 || config.resetSpeed > config.speed)
		{
			config.resetSpeed = config.speed;
		}
		config.shuntForceRatio = std::clamp(config.shuntForceRatio, 0.0, 1.0);
	}

	// notes the speed [km/h] and whether the driver asks for no power (Released). called in every step, also while the
	// electrodynamic brake works or the line breaker is open: the driver may well have both behind them at the return speed
	void Follow(double const Speed, bool const Released)
	{
		if (config.speed <= 0.0)
		{
			return;
		}
		if (Speed > config.speed)
		{
			tripped = true;
		}
		else if (Speed <= config.resetSpeed && (false == config.resetAtZero || Released))
		{
			tripped = false;
		}
	}

	// the demand left to the drive in the step
	double Allow(Step const &Now) const
	{
		auto const shunting{Now.shunting && HasShuntMode()};
		if (tripped || (shunting && Now.speed > config.shuntSpeed) || (Now.genset && config.gensetSpeed > 0.0 && Now.speed > config.gensetSpeed))
		{
			return 0.0;
		}
		return shunting ? shuntDemand(Now) : Now.demand;
	}

  private:
	// the demand which gives the share shuntForceRatio of the force. by the logarithmic characteristic the force is
	// ln(1 + 4 * demand) / ln(5) of the most
	double shuntDemand(Step const &Now) const
	{
		return Now.logarithmic ? 0.25 * (std::pow(1.0 + 4.0 * Now.demand, config.shuntForceRatio) - 1.0) : Now.demand * config.shuntForceRatio;
	}

	bool tripped{false};
};

} // namespace physics
