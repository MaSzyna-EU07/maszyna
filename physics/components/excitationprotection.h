/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what takes the excitation of a diesel-electric's generator away, as on the SM31 (S. Węclewski, "Lokomotywy spalinowe
// serii SM31", p. 103-105 and 112-113): the overspeed relay PSM, worked by the contacts S23 of the speedometer, picks up
// above the speed of OverspeedExcitationOff and drops the auxiliary contactor of the control SPR, which takes the
// excitation (SWW, SWP) and the line contactors (SPL, SL1-SL6) away. at a power position SPR holds only on its own
// contact, so it comes back only with the master controller at 0 (contacts G17-G18) and the speed no longer over the
// relay's: the cut holds until the driver takes the controller back to 0. with SecurityExcitationOff=Yes the excitation is
// cut too while the security system brakes. the tractive force is gone meanwhile, the engine runs on. held by
// physics::Vehicle as excitationProtection. as the parts of the main circuit (maincircuit.h): the definition in `config`,
// the state behind queries and operations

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
		// the engine held idling while the security system brakes, SecurityEngineIdle: the relay PBC of the SM42's vigilance
		// device in the circuit of the solenoids of the governor (S. Bolewski, E. Kowalczyk, "Lokomotywy spalinowe serii
		// SM42", p. 128; the schematic 2.2 of the SM/SP42)
		bool securityIdle{false};
	};
	Config config;

	// a step: the speed [km/h], whether the security system brakes and whether the master controller is at 0
	void Update(double const Speed, bool const SecurityBraking, bool const ControllerAtZero)
	{
		if (config.overspeed > 0.0)
		{
			if (Speed > config.overspeed)
			{
				overspeedTripped = true;
			}
			else if (ControllerAtZero)
			{
				// SPR picks up again through G17-G18 of the master controller at 0, with the contacts of PSM closed
				overspeedTripped = false;
			}
		}
		securityBraking = config.securityBraking && SecurityBraking;
		securityIdling = config.securityIdle && SecurityBraking;
	}

	// the excitation taken away
	bool IsCut() const { return overspeedTripped || securityBraking; }
	// the engine held idling by the security system braking
	bool IsEngineIdled() const { return securityIdling; }
	// the overspeed relay picked up, or its cut still held with the master controller not yet back at 0: the line contactors
	// open and stay open
	bool IsOverspeedTripped() const { return overspeedTripped; }

	// what a snapshot of the simulation keeps of it (physics/components/snapshot.cpp)
	bool SaveOverspeedTripped() const { return overspeedTripped; }
	void RestoreOverspeedTripped(bool const Tripped) { overspeedTripped = Tripped; }

  private:
	bool overspeedTripped{false};
	bool securityBraking{false};
	bool securityIdling{false};
};

} // namespace physics
