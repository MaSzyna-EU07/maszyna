/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the braking of a vehicle beside its air brake valves: the blending of the brakes of a unit, the holding brake, the
// spring brake. Held by physics::Vehicle as brakes

#pragma once

#include <memory>

class TReservoir;

namespace physics
{

// the blending of the electro-pneumatic and the electrodynamic brake of a unit (MED, the Blending section of the .fiz)
struct BrakeBlending
{
	double maxSpeed = 0; // MED_Vmax: the top speed the momentary force of the EP brake is computed for [km/h]
	double minSpeed = 0; // MED_Vmin: the lowest speed the momentary force of the EP brake is computed for [km/h]
	double referenceSpeed = 0; // MED_Vref: the speed the available force of the EP brake is computed for [km/h]
	double maxDeceleration{9.81}; // MED_amax: the most deceleration of the service braking [m/s2]
	bool epCorrection = false; // MED_EPVC: the force of the EP brake corrected while the ED brake is unavailable
	double epCorrectionTime = 7; // MED_EPVC_Time: how long that correction lasts [s]
	bool loadCorrection = false; // MED_Ncor: the braking force corrected by the load on the axles
	double minEdDemand = 0; // MED_MinBrakeReqED: below this demand only the EP brake brakes, the ED brake stays off
	double edForceFactor = 1; // MED_FrEDFactor: the factor of the force of the ED brake, to correct the blending
	double edFirstDelay = 0; // MED_FirstDelayED: the delay of the ED brake coming in, the first time [s]
	double edNextDelay = 0; // MED_ScndDelayED: the delay of the ED brake growing, the times after [s]
	// the state
	double epCorrectionTimer = 0; // how long the force of the EP brake has been corrected [s]
	double edDelayTimer = 0; // the count of the delay of the ED brake [s]
};

// the electrodynamic brake of a DC unit and the EP brake beside it (the DCEMUED section of the .fiz)
struct EmuDynamicBrake
{
	int checkedCoupler{0}; // CouplerCheck: the coupler the ED brake of the unit is checked on
	double epMaxSpeed{0.0}; // EP_max_Vel: the top speed the EP brake works at with the ED brake of the unit on (trailers)
	double epMinCurrent{0.0}; // EP_min_Im: the current the EP brake stops working at with the ED brake of the car on (motor cars)
	double epDelay{0.0}; // EP_delay: the delay of the EP brake coming in while the ED brake brakes
};

// the holding brake of a unit with the MED: it holds the unit standing, and lets go once power is demanded
struct HoldingBrake
{
	double deceleration = 0.0; // SBD: the deceleration it holds the unit with [m/s2]
	// SBDReleaseDelay: it lets go only once power has been demanded for this long [s]; 0 lets it go at the first demand
	double releaseDelay = 0.0;
	double releaseTimer = 0.0; // how long power has been demanded without a break [s]
};

// the spring brake: the spring of its cylinder brakes when the air leaves it (the SpringBrake section of the .fiz)
struct SpringBrake
{
	std::shared_ptr<TReservoir> cylinder;
	// the inputs
	bool activate{false}; // switched on or off in service: the main valve or switch
	bool shutOff{true}; // shut off for a fault: the valve in the pneumatic container
	bool release{false}; // the emergency release rod
	// the outputs
	bool isReady{false}; // ready to brake: the cylinder armed, the spring tensioned
	bool isActive{false}; // braking
	double pressure{0.0}; // the pressure in the cylinder
	// the configuration
	bool pneumaticConnection{false}; // connected to the cylinders of the air brake
	double maxSetPressure{0.0}; // MaxSP: the most pressure for the brake switched off
	double resetPressure{0.0}; // ResetP: the pressure that arms the cylinder
	double minForcePressure{0.1}; // MinFP: the least pressure of no force
	double maxForce{0.0}; // MBF: the most force of the spring on the brake shoes or pads
	double pressureOn{-2.0}; // PressOn: the pressure the brake turns on at
	double pressureOff{-1.0}; // PressOff: the pressure the brake turns off at
	double valveOffArea{0.0}; // the area of the filling valve (read from the key ValveOnArea)
	double valveOnArea{0.0}; // the area of the dumping valve (read from the key ValveOffArea)
	double valvePneumaticArea{0.0}; // ValvePNBArea: the area of the bypass to the cylinders of the air brake
	int controlCouplings{127}; // MTC: the couplings the command needs to pass on, the number of the couplings of the .fiz
	// of the vehicle with it
	bool releasesParking{false}; // ReleaseParkingBySpringBrake
	bool releasesParkingWithDoorOpen{false}; // ReleaseParkingBySpringBrakeWhenDoorIsOpen
	bool cutsOffDrive{true}; // SpringBrakeCutsOffDrive
	double driveEmergencySpeed{-1}; // SpringBrakeDriveEmergencyVel
};

// the braking of a vehicle beside its air brake valves
struct Braking
{
	BrakeBlending blending;
	EmuDynamicBrake emuDynamic;
	HoldingBrake holding;
	SpringBrake spring;
};

} // namespace physics
