/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the control of the slip of the BR 285 (TRAXX F140 DE, its KSR): the converter of a bogie feeds its two motors alike, so
// the control holds the share of the force it lets the bogie have by the greater slip of its two wheelsets, towards a
// share of the slip at which the rail gives the most, which it takes by the speed (it doesn't see the rail); and it asks
// for sand once it has had to hold the force back, for as long as the effort set asks for as much as it did then: the
// rail gives less and less with the speed, so it wouldn't give it without the sand either. TraxxSlipControl: ...
// END-TSC. as the parts of the main circuit (maincircuit.h): the definition in `config`, the state behind queries and
// operations

#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace physics::br285
{

class SlipController
{
  public:
	// a row of TraxxSlipControl: the slip at which the rail gives the most at the speed
	struct Point
	{
		double speed{0.0}; // [m/s]
		double optimum{0.0}; // [m/s]
	};
	struct Config
	{
		bool enabled{false}; // TraxxSlipControl: read
		std::vector<Point> optimum; // its rows, the speeds rising
		double target{0.0}; // SlipTarget: the share of the optimum the slip is held at
		double gain{0.0}; // SlipGain: how fast the share of the force falls for each m/s of the slip over that [1/s per m/s]
		double recovery{0.0}; // SlipRecovery: the fastest the share rises again [1/s]
		double leastShare{0.0}; // SlipLeast: the share is never less
		// the sand: asked for with the slip over sandSlip [m/s] or the share of a bogie held under sandRelease, then held
		// while the effort set is no less than the least it was asked for at, and for sandHold [s] after; never at
		// sandSpeed [m/s] and over it, and never without sandSlip
		double sandSlip{0.0}; // SandSlip
		double sandRelease{1.0}; // SandRelease
		double sandHold{0.0}; // SandHold
		double sandSpeed{0.0}; // SandMaxSpeed
		// SandPipe: the sand also while the brake pipe is under it [bar], the emergency braking, whatever the speed (the
		// automatic sanding of the TRAXX at the rapid, the emergency and the automatic braking); 0, none
		double sandPipe{0.0};
		// a row or more, the speeds rising, every optimum and the numbers of the control over 0, the least share not
		// over 1
		bool IsValid() const;
		// the slip at which the rail gives the most at the speed [m/s], held past the ends of the rows
		double Optimum(double speed) const;
	};
	Config config;

	static constexpr std::size_t bogies{2};

	struct Inputs
	{
		// of each wheelset, the speed of its rims over that of the vehicle in the direction driven [m/s]; those of the
		// first bogie first, alike many of each
		std::span<double const> slip;
		double speed{0.0}; // of the vehicle [m/s]
		// the force of the motors at the rims [N] in the direction driven: over 0 they drive, under 0 they brake, which
		// the slip is then taken against
		double force{0.0};
		double effort{0.0}; // set, 0 to 1 of the whole either way
		double brakePipePressure{5.0}; // [bar]
		double dt{0.0}; // [s]
	};
	void Update(Inputs const &in);

	// the share of the force the control lets the bogie have, 0 to 1
	double Share(std::size_t bogie) const { return bogie < bogies ? share[bogie] : 1.0; }
	// the slip the control went by at the last step [m/s], against the force
	double Slip(std::size_t bogie) const { return bogie < bogies ? slip[bogie] : 0.0; }
	// the sand asked for
	bool IsSanding() const { return sanding || emergencySand; }

	struct State
	{
		std::array<double, bogies> share{1.0, 1.0};
		bool sanding{false};
		double sandLeft{0.0};
		double sandEffort{0.0};
		std::array<double, bogies> slip{}; // what Slip() shows until the next step
	};
	State Save() const { return {share, sanding, sandLeft, sandEffort, slip}; }
	void Restore(State const &saved);

  private:
	// the sand after the step, by the slips and the shares of it
	void updateSand(Inputs const &in);

	std::array<double, bogies> share{1.0, 1.0};
	std::array<double, bogies> slip{};
	bool sanding{false};
	bool emergencySand{false}; // the brake pipe under SandPipe at the last step
	double sandLeft{0.0}; // how long the sand is still held for [s]
	double sandEffort{0.0}; // the least effort set the sand was asked for at
};

} // namespace physics::br285
