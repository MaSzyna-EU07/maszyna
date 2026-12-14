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
// p. 141): J dw/dt = M - Pel / (GeneratorEff w) - Paux / w. the moment M of the engine is what the rack burns, at most
// what the air of the turbocharger burns, less its friction: DieselFullLoad gives them by the revolutions, the boost
// following the fuel the engine burns with TurboTime. without the table the moment at full load is the same at all
// revolutions, fullLoadReserve times that giving the greatest power of WWList through the generator and the own needs,
// at once. a governor PI on the error of the revolutions relative to the rated ones, which are still set by the ramp of
// AIM, moves the rack through its servo (RackTime). the starter turns the engine towards CrankingRpm until it fires.
// held by physics::Vehicle as dieselGovernor. as the parts of the main circuit (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace physics
{

class DieselGovernor
{
  public:
	// a row of DieselFullLoad: the net moment of the engine at full fuel and that the air burns without boost, and the
	// moment of its friction, which the fuel overcomes first
	struct FullLoadPoint
	{
		double rpm{0.0};
		double fuelMoment{0.0}; // [N m], net, the boost settled: what the fuel pump allows
		double airMoment{0.0}; // [N m], net, no boost: what the air of the atmosphere burns
		double friction{0.0}; // [N m]
	};

	// the most fills DieselPartLoad gives the moment at, besides the full one
	static constexpr std::size_t maxPartFills{4};
	// a row of DieselPartLoad: the net moment of the engine [N m] at each of its fills of the rack under the full one, and
	// the fuel it burns for the work it gives [g/kWh] at each of them and, last, at the full one (0, not given)
	struct PartLoadPoint
	{
		double rpm{0.0};
		std::array<double, maxPartFills> moments{};
		std::array<double, maxPartFills + 1> consumption{};
	};
	// a row of DieselFillSteps: what a position of the controller sets a governor with steps of the fill to
	struct FillStep
	{
		double noLoadRpm{0.0}; // the revolutions its spring holds with no load
		double rackStop{1.0}; // the fill its stop lets the rack up to
	};

	struct Config
	{
		bool enabled{false}; // DieselTorqueModel=Yes; without it the revolutions follow the ramp of AIM
		double inertia{210.0}; // of the engine with the rotor of the generator, EngineInertia [kg m2]
		// of the governor, GovernorGain: the rack for an error of the revolutions of the whole rated revolutions
		double gain{3.0};
		double integralTime{1.2}; // of the governor, GovernorTi [s]
		double rackTime{0.12}; // of the servo of the rack, RackTime [s]
		double generatorEfficiency{0.94}; // GeneratorEff
		// the engine's own needs at the greatest revolutions, AuxiliaryPower [kW]; less than 0, auxiliaryShare of the greatest
		// power of WWList
		double auxiliaryPower{-1.0};
		std::vector<FullLoadPoint> fullLoad; // DieselFullLoad:, by the revolutions
		double turboTime{0.0}; // TurboTime, of the boost [s]; 0, at once
		// BoostRatio: the boost pressure at full fuel at the greatest revolutions to that of the atmosphere; the air burns
		// that much more fuel with it
		double boostRatio{1.0};
		double crankingRpm{0.0}; // CrankingRpm, the speed the starter turns the engine at; 0, the jump of the old start
		double crankingTime{1.5}; // CrankingTime, how fast the starter gets there [s]

		// a centrifugal governor with a droop in place of the PI one, as that of the Ganz-Jendrassik XVI Jv 170/240 of
		// the SM41 (S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968, p. 114-116): the rack falls from
		// its stop to none as the revolutions rise by GovernorDroop of those its spring is set to with no load; pneumatic
		// cylinders set that spring and the stop of the rack for each step of the fill (DieselFillSteps:). what loads the
		// engine has to hold the revolutions under the droop for the rack to rest on its stop: the regulator of the
		// excitation does (exciterregulation.h)
		double droop{0.0}; // GovernorDroop, of the revolutions set; 0, the PI governor
		// GovernorDeadBand: the governor doesn't feel a change of the revolutions under this share of those set
		double deadBand{0.0};
		std::vector<FillStep> fillSteps; // DieselFillSteps:, from position 0 of the controller on
		// DieselPartLoad:, with its fills (Fill1, Fill2, ..., rising, under 1): the moment isn't taken to go with the rack
		// in a straight line from the friction to the full load, but through these
		std::vector<double> partFills;
		std::vector<PartLoadPoint> partLoad;
		// AuxiliaryCubicPower, AuxiliaryQuadraticPower: what the fans and the gears of the engine's own needs take at the
		// greatest revolutions, going with their cube and their square [kW], besides AuxiliaryPower
		double auxiliaryCubicPower{0.0};
		double auxiliaryQuadraticPower{0.0};
		// CompressorShaftPower: what a compressor the engine drives itself takes at the greatest revolutions against its
		// full pressure [kW]; CompressorIdleShare of it running light, its governor having cut it out
		double compressorPower{0.0};
		double compressorIdleShare{0.12};
	};
	Config config;

	// the share of the greatest power of WWList the engine's own needs take at the greatest revolutions, without
	// AuxiliaryPower
	static constexpr double auxiliaryShare{0.15};
	// without DieselFullLoad: how much more than the top of WWList the engine gives at full load, the reserve of its rack
	static constexpr double fullLoadReserve{1.1};
	// the share of CompressorShaftPower a pumping compressor takes against no pressure
	static constexpr double compressorLeastLoad{0.6};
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
		double rackLimit{1.0}; // with GovernorDroop: the stop of the rack
	};
	// a step: the revolutions of the engine after it [1/s]
	double Update(Inputs const &In);
	// the governor takes over at the revolutions given [1/s] with the load given [kW], its rack where it holds them; the
	// revolutions set those given, or those of the engine
	void Engage(double Revolutions, double Load, double SetRevolutions = -1.0);
	// while the starter turns the engine, the fuel already on: the revolutions set going up [1/s], the governor moving its
	// rack after them; it takes over from there when the engine fires
	void Prime(double SetRevolutions, double Revolutions, double dt);
	// the engine stopped or starting: the revolutions by the ramp again
	void Disengage();
	// a step of the starter turning the engine: the revolutions after it [1/s]
	double Crank(double Revolutions, double dt) const;

	bool IsEngaged() const { return engaged; }
	// the revolutions set of the last step [1/s]
	double SetRevolutions() const { return setRevolutions; }
	// the fill of the rack, 0 to 1
	double Rack() const { return rack; }
	// the boost, 0 to 1 of that at full fuel at the greatest revolutions
	double Boost() const { return boost; }
	// the power the engine gives its shaft now [kW]: the generator's and its own needs
	double ShaftPower() const { return shaftPower; }
	// the net moment of the engine at full fuel and that its air burns at the boost given, at the revolutions given [N m]
	double FuelMoment(double Rpm) const;
	double AirMoment(double Rpm, double Boost) const;
	// the moment of its friction [N m], none without DieselFullLoad
	double FrictionMoment(double Rpm) const;
	// the power of the engine at full load at the revolutions given, the boost settled [W]
	double FullLoadPower(double Rpm) const;
	// the power the engine's own needs take at the revolutions given [W]
	double AuxiliaryPower(double Rpm) const;
	// the rack holding the revolutions given [1/s] with the load given [kW]
	double SteadyRack(double Revolutions, double Load) const;
	// the governor has a droop and steps of the fill
	// steps of the fill, which act only with the governor itself (DieselTorqueModel=Yes)
	bool HasFillSteps() const { return config.enabled && config.droop > 0.0 && false == config.fillSteps.empty(); }
	// what the position of the controller sets; past the last one, that
	FillStep const &StepOf(int Position) const;
	// the net moment of the engine at the rack and the revolutions given, the boost settled [N m]
	double Moment(double Rack, double Rpm) const { return engineMoment(Rack, Rpm, 1.0); }
	// the rack giving the moment at the revolutions [N m]
	double RackFor(double NetMoment, double Rpm) const;
	// DieselPartLoad gives the fuel the engine burns
	bool HasFuelMap() const;
	// the fuel the engine burns at the rack and the revolutions given [kg/h]
	double FuelRate(double Rack, double Rpm) const;

	// the state of the governor, for a snapshot
	struct State
	{
		bool engaged{false};
		double integral{0.0};
		double rack{0.0};
		double setRevolutions{0.0};
		double boost{0.0};
	};
	State Save() const { return {engaged, integral, rack, setRevolutions, boost}; }
	void Restore(State const &Saved);

  private:
	// the moment the engine gives at the rack, the revolutions and the boost [N m]
	double engineMoment(double Rack, double Rpm, double Boost) const;
	// the error of the revolutions [1/s] relative to the rated ones
	double relativeError(double Error) const;
	// the rack of the governor with a droop a step later, at the revolutions of the engine [1/s]
	void droopRack(double SetRevolutions, double Revolutions, double RackLimit, double Step);
	// the net moment at a fill of DieselPartLoad, and the fuel for the work at it or at the full one [g/kWh]
	double partMoment(std::size_t Fill, double Rpm) const;
	double partConsumption(std::size_t Fill, double Rpm) const;

	double maxRpm{0.0};
	double maxGeneratorPower{0.0};
	bool engaged{false};
	// of the PI governor, as a fill of the rack; of the governor with a droop, the revolutions it feels [1/s]
	double integral{0.0};
	double rack{0.0};
	double setRevolutions{0.0};
	double boost{0.0};
	double shaftPower{0.0};
	bool primed{false}; // the rack moved while the starter turns the engine
};

} // namespace physics
