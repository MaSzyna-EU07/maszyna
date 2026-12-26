/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the braking of a consist driven by induction motors as a whole: the vehicle with the driver blends the electrodynamic
// (ED) brakes of the consist with its electropneumatic (EP) ones (the MED of the .fiz), and sets the holding brake.
// it works on the physics of the vehicles alone, given in the order of the consist from the occupied cab

#pragma once

#include <array>
#include <fstream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace physics
{

class Vehicle;

class ConsistBrakeBlending
{
  public:
	// what the blending needs to know beside the vehicles
	struct Inputs
	{
		// the vehicle whose controller an unpowered lead vehicle (a driving trailer) follows, nullptr when none
		Vehicle const *owner{nullptr};
		bool aiDriving{false}; // the AI drives: it brakes the locomotive brake of a TRAXX-like handle itself
	};

	// the step of the blending, from the lead vehicle over its consist (the lead among them). returns the most
	// deceleration of the service braking of the consist, which the driver goes by
	double Update(Vehicle &Lead, std::vector<Vehicle *> const &Consist, Inputs const &Given, double dt);

	// the figures of the last step for the debug screen, in the order of Labels
	static constexpr std::array<std::string_view, 8> Labels{"masa: ", "amax: ", "Fzad: ", "FmPN: ", "FmED: ", "FrED: ", "FzPN: ", "nPrF: "};
	std::array<double, 8> const &Figures() const { return figures; }
	// the demand of the ED brake of the step before [N], which the next one is held to: read and put back by a snapshot of the
	// simulation
	double LastElectrodynamicDemand() const { return lastEdDemand; }
	void RestoreLastElectrodynamicDemand(double const Demand) { lastEdDemand = Demand; }

  private:
	struct Step;

	static void SetControl(Step &State, Vehicle &Lead, Inputs const &Given, double dt);
	static void SumForces(Step &State, std::vector<Vehicle *> const &Consist);
	static void ComputeDeceleration(Step &State, Vehicle const &Lead);
	static void UpdateShuntMode(Step &State, Vehicle &Lead);
	static void ComputeDemand(Step &State, Vehicle &Lead, double dt);
	// whether the motors give enough for the holding brake to let go without the consist rolling back (HoldingRelease)
	static bool HoldsGrade(Step const &State, Vehicle const &Lead);
	void OpenLog(Step const &State, Vehicle const &Lead);
	void ComputeElectrodynamicDemand(Step &State, Vehicle &Lead, double dt) const;
	// the ED brake handed over to the EP one before a stop, by time (EdFadeRate): the demand of the ED brake lowered, and what
	// the EP brake counts on it for returned [N]
	static double FadeElectrodynamic(Step &State, Vehicle &Lead, double dt);
	void DistributeForces(Step &State, Vehicle const &Lead, std::vector<Vehicle *> const &Consist, double dt);
	// the EP force over what a vehicle takes moved on to the vehicles still under it, until none is over
	void SpreadOverLimits(Step &State, std::span<Vehicle *const> Consist);
	// the independent brake of a vehicle set for its share of the EP force
	static void SetIndependentPosition(Vehicle &Unit, Step const &State, float Force, double dt);
	void Record(Step const &State, Vehicle const &Lead, std::span<Vehicle *const> Consist, double dt);

	double lastEdDemand{0.0}; // the demand of the ED brake of the step before [N]
	std::array<double, 8> figures{};
	// what DistributeForces() works on, an entry for each vehicle of the consist; kept between the steps so that the
	// blending doesn't allocate on every one
	struct Distribution
	{
		std::vector<bool> saturated; // the vehicle takes no more of the EP force
		std::vector<float> ed; // the share of the ED brake
		std::vector<float> ep; // the EP force
		std::vector<float> maxEp; // the most pneumatic force
	};
	Distribution distribution;
	// the log of the braking (MEDLOGS/), opened while the consist brakes moving
	std::ofstream log;
	double logTime{0.0};
	double logInactiveTime{0.0};
	int logCount{0};
	bool logUnavailable{false}; // the log couldn't be opened (no MEDLOGS folder): it isn't tried again
};

} // namespace physics
