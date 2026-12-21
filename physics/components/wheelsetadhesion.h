/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the adhesion of each wheelset of a vehicle by the creep force law of Polach (O. Polach, "Creep forces in simulations of
// traction vehicles running on adhesion limit", Wear 258 (2005)), Wheels: AdhesionModel=Polach. each wheelset turns at
// its own speed: its slip against the rail, the speed of its rim less that of the vehicle, follows the moment of its motor
// and its brake against the creep force of the rail, solved implicitly, the law being steep at a small slip. the normal
// load of each wheelset is its share of the weight, less or more by the tractive force acting at the height of the
// couplers against the bogie pivots (between the bogies) and at the height of the pivots against the rails (within a
// bogie). the wheelsets follow the common acceleration of the vehicle without a moment of their own, the reduced mass
// of the vehicle carrying it. held by physics::Vehicle as wheelsetAdhesion. as the parts of the main circuit
// (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <cstddef>
#include <span>
#include <vector>

namespace physics
{

namespace polach
{

// the parameters of the law for a state of the rail (Polach, table 2)
struct Parameters
{
	double mu0{0.55}; // the friction coefficient at no slip
	double kA{1.0}; // the reduction of the gradient of the tangential stress in the area of adhesion
	double kS{0.4}; // and in the area of slip
	double A{0.4}; // the ratio of the friction at an infinite slip velocity to mu0
	double B{0.6}; // how fast the friction falls with the slip velocity [s/m]
};

// the coefficient of the creep force by the creep and the slip velocity [m/s], with the sign of the creep
double Coefficient(Parameters const &Rail, double Creep, double SlipVelocity, double ReferenceCreep);

} // namespace polach

class WheelsetAdhesion
{
  public:
	struct Config
	{
		bool enabled{false}; // Wheels: AdhesionModel=Polach
		polach::Parameters dry{}; // DryMu0, DryKA, DryKS, DryA, DryB
		polach::Parameters wet{0.30, 0.30, 0.10, 0.40, 0.20}; // WetMu0, WetKA, WetKS, WetA, WetB
		double sandMu0Add{0.10}; // SandMu0Add, of mu0 with the sand
		// SandMu0Gain: with the sand mu0 at least this many times what it is without, on a dry rail too; 1, the key isn't
		// there: the sand helps a slippery rail up to a dry one only
		double sandMu0Gain{1.0};
		// SandMu0GainTrailing: the sand before the leading wheelset of each bogie in the direction of travel, which takes
		// SandMu0Gain; the other wheelsets of the bogie run on what it leaves, at this many times their mu0. 0, the key
		// isn't there: all the wheelsets alike
		double sandMu0GainTrailing{0.0};
		double referenceCreep{0.004}; // the creep the shape of the law goes by
		double couplerHeight{1.06}; // CouplerHeight, over the rail [m]
		double pivotHeight{0.0}; // PivotHeight, of the bogie pivots over the rail [m]; 0, the radius of the wheels
		double pivotBase{0.0}; // PivotBase, between the bogie pivots [m]; 0, Bd of Wheels:
		double bogieBase{0.0}; // BogieBase, between the outer wheelsets of a bogie [m]; 0, Ad of Wheels:
		// SpeedMuA, SpeedMuB, SpeedMuC: mu0 falling with the speed of the vehicle as the design adhesion of a traction book has
		// it, mu(V) = A + B / (C + V) [V in km/h], taken relative to its value standing; SpeedMuB 0, none
		double speedA{0.0};
		double speedB{0.0};
		double speedC{1.0};
	};
	// the share of mu0 at the speed [m/s] by SpeedMu
	double SpeedFactor(double Speed) const
	{
		if (config.speedB <= 0.0 || config.speedC <= 0.0)
		{
			return 1.0;
		}
		auto const v{3.6 * (Speed < 0.0 ? -Speed : Speed)};
		return (config.speedA + config.speedB / (config.speedC + v)) / (config.speedA + config.speedB / config.speedC);
	}
	Config config;

	// the friction of a dry rail the parameters of DryMu0 go with: that of the track, Steel2Steel_friction
	static constexpr double dryFriction{0.15};
	// the speed the creep is taken against at the least [m/s]
	static constexpr double minCreepSpeed{0.5};
	// the slip velocity over which a wheelset slips [m/s], the micro-slip of the old law
	static constexpr double slipVelocity{0.25};
	// the speed of the rim under which a braked wheelset holds still [m/s]
	static constexpr double lockSpeed{0.02};

	// the parameters of the law for the friction of the track: mu0 in proportion to it, the shape from that of a wet rail
	// at the friction of WetMu0 to that of a dry one at the friction of a dry rail; with the sand mu0 more
	polach::Parameters Rail(double Friction, bool Sand) const { return Rail(Friction, Sand, config.sandMu0Gain); }
	// with the sand at the gain given, as the wheelsets behind the leading ones take it
	polach::Parameters Rail(double Friction, bool Sand, double Gain) const;
	// the wheelsets which lead their bogies, the first one at the front of the vehicle bit 0, by the way it goes (two
	// bogies alike); with SandMu0GainTrailing these take the sand
	static unsigned LeadingWheelsets(int Wheelsets, bool Forward);

	// what a step of the wheelsets goes by
	struct Inputs
	{
		double speed{0.0}; // of the vehicle [m/s], along its axis
		double radius{0.5}; // of the wheels [m]
		double inertia{0.0}; // of a wheelset with what turns with it [kg m2]
		double weight{0.0}; // of the vehicle on its wheelsets [N]
		int wheelsets{1};
		int powered{1}; // the first ones
		double tractiveForce{0.0}; // of the motors together at the rims [N], along the axis of the vehicle
		double brakeForce{0.0}; // of the brakes together at the rims [N], against the turning
		polach::Parameters rail{};
		// the wheelsets of the bits of leading run on leadingRail instead of rail, the first one bit 0
		unsigned leading{0};
		polach::Parameters leadingRail{};
		double dt{0.0}; // [s]
		double pivotBase{0.0}; // of the vehicle, Bd, taken without PivotBase; 0 as well, no transfer of the load
		double bogieBase{0.0}; // of the vehicle, Ad, taken without BogieBase
		// the share of the tractive force each wheelset carries, where its motors don't share it alike (dieselelectricmaincircuit.h);
		// empty, the powered ones carry it alike
		std::span<double const> forceShares{};
		// what the shares are divided by
		double forceDivisor{1.0};
	};
	// a step: the force of all the wheelsets on the rails along the axis of the vehicle [N]
	double Update(Inputs const &In);
	// the wheelsets as rolling with the vehicle, no slip
	void Reset();
	// the slip velocities of a snapshot [m/s]
	void RestoreSlips(std::span<double const> Slips) { slip.assign(Slips.begin(), Slips.end()); }

	// a wheelset slips: its slip velocity over slipVelocity
	bool IsSlipping() const;
	// the speed of the rims of the wheelsets together [m/s], the mean of them
	double RimSpeed(double Speed) const;
	// the slip velocities of the wheelsets [m/s], the first one at the front of the vehicle
	std::span<double const> SlipVelocities() const { return slip; }
	// the normal loads of the wheelsets in the last step [N]
	std::span<double const> NormalLoads() const { return loads; }
	// the creep forces of the wheelsets in the last step [N]
	std::span<double const> CreepForces() const { return forces; }

  private:
	// the rail a wheelset runs on in the step
	static polach::Parameters const &railOf(Inputs const &In, std::size_t Wheelset);
	// the normal loads by the tractive force
	void updateLoads(Inputs const &In);
	// the slip velocity of a wheelset after the step
	double solveWheelset(Inputs const &In, std::size_t Wheelset, double Moment, double BrakeMoment) const;

	std::vector<double> slip; // the slip velocity of each wheelset, the speed of its rim less that of the vehicle [m/s]
	std::vector<double> loads;
	std::vector<double> forces;
};

} // namespace physics
