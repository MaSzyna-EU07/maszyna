/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the revolutions of a diesel-electric's engine from the balance of its moments and its speed governor
// (DieselTorqueModel=Yes), as the Woodward PGEV of the SM31 (S. Węclewski, "Lokomotywy spalinowe serii SM31", ch. 3.4,
// p. 141): J dw/dt = rack Mmax - Pel / (GeneratorEff w) - Maux(n). the engine's own needs Maux take 0.15 of the greatest
// power of WWList at its greatest revolutions, in proportion to the revolutions; the moment at full load Mmax is the same
// at all revolutions, fullLoadReserve times that giving the greatest power of WWList through the generator, and the own
// needs, at the greatest revolutions. a governor PI on the revolutions set, which still go by AIM as before, sets the rack through its servo
// (RackTime).
// held by physics::Vehicle as dieselGovernor. as the parts of the main circuit (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

namespace physics
{

class DieselGovernor
{
  public:
	struct Config
	{
		bool enabled{false}; // DieselTorqueModel=Yes; without it the revolutions follow the ramp of AIM
		double inertia{210.0}; // of the engine with the rotor of the generator, EngineInertia [kg m2]
		double gain{3.0}; // of the governor, GovernorGain [rack per rad/s]
		double integralTime{1.2}; // of the governor, GovernorTi [s]
		double rackTime{0.12}; // of the servo of the rack, RackTime [s]
		double generatorEfficiency{0.94}; // GeneratorEff
	};
	Config config;

	// the share of the greatest power of WWList the engine's own needs take at the greatest revolutions
	static constexpr double auxiliaryShare{0.15};
	// how much more than the top of WWList the engine gives at full load: the reserve of its rack, without which an engine
	// loaded by the power of its position at its revolutions has nothing left to come back to them with
	static constexpr double fullLoadReserve{1.1};
	// the longest step of the integration [s]
	static constexpr double maxStep{0.005};

	// the greatest revolutions of WWList [rpm] and the greatest power of its generator [kW], which the power at full load
	// goes by
	void SetRating(double MaxRpm, double MaxGeneratorPower);
	bool HasRating() const { return maxRpm > 0.0; }

	// what a step goes by
	struct Inputs
	{
		double setRevolutions{0.0}; // the revolutions set, ramped [1/s]
		double revolutions{0.0}; // of the engine now [1/s]
		double load{0.0}; // the electric power the generator gives [kW]
		double dt{0.0}; // [s]
	};
	// a step: the revolutions of the engine after it [1/s]
	double Update(Inputs const &In);
	// the governor takes over at the revolutions given [1/s] with the load given [kW], its rack where it holds them
	void Engage(double Revolutions, double Load);
	// the engine stopped or starting: the revolutions by the ramp again
	void Disengage();

	bool IsEngaged() const { return engaged; }
	// the revolutions set of the last step [1/s]
	double SetRevolutions() const { return setRevolutions; }
	// the fill of the rack, 0 to 1
	double Rack() const { return rack; }
	// the power of the engine at full load at the revolutions given [W]
	double FullLoadPower(double Rpm) const;
	// the power the engine's own needs take at the revolutions given [W]
	double AuxiliaryPower(double Rpm) const;
	// the rack holding the revolutions given [1/s] with the load given [kW]
	double SteadyRack(double Revolutions, double Load) const;

  private:
	double maxRpm{0.0};
	double maxGeneratorPower{0.0};
	bool engaged{false};
	double integral{0.0}; // of the governor, as a fill of the rack
	double rack{0.0};
	double setRevolutions{0.0};
};

} // namespace physics
