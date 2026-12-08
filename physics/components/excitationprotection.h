/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what takes the excitation of a diesel-electric's generator away, as on the SM31 (S. Węclewski, "Lokomotywy spalinowe
// serii SM31", p. 103-105 and 112): the overspeed relay PSM, worked by a contact of the speedometer, cuts it above the
// speed of OverspeedExcitationOff and gives it back once the speed is overspeedHysteresis under it; with
// SecurityExcitationOff=Yes it is cut too while the security system brakes. the tractive force is gone meanwhile, the
// engine runs on. held by physics::Vehicle as excitationProtection. as the parts of the main circuit (maincircuit.h): the
// definition in `config`, the state behind queries and operations

#pragma once

namespace physics
{

class ExcitationProtection
{
  public:
	struct Config
	{
		double overspeed{0.0}; // the speed the excitation goes off above [km/h]; 0, no overspeed relay
		bool securityBraking{false}; // the excitation off while the security system brakes
	};
	Config config;

	// how far under OverspeedExcitationOff the speed falls before the relay gives the excitation back [km/h]
	static constexpr double overspeedHysteresis{2.0};

	// a step: the speed [km/h] and whether the security system brakes
	void Update(double const Speed, bool const SecurityBraking)
	{
		if (config.overspeed > 0.0)
		{
			if (Speed > config.overspeed)
			{
				overspeedTripped = true;
			}
			else if (Speed < config.overspeed - overspeedHysteresis)
			{
				overspeedTripped = false;
			}
		}
		securityBraking = config.securityBraking && SecurityBraking;
	}

	// the excitation taken away
	bool IsCut() const { return overspeedTripped || securityBraking; }
	// the overspeed relay picked up
	bool IsOverspeedTripped() const { return overspeedTripped; }

  private:
	bool overspeedTripped{false};
	bool securityBraking{false};
};

} // namespace physics
