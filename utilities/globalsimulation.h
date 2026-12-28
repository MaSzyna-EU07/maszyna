/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/globalsession.h"
#include "physics/weatherphysics.h"

#include <string>

// the settings of the physics, the drivers and the rules of the simulation (the layers of the settings: utilities/globalsession.h)
struct GlobalSimulation : GlobalSession {
    // settings
    // filesystem
    bool bLoadTraction{ true };
    // simulation
    bool RealisticControlMode{ false }; // controls ability to steer the vehicle from outside views
    // odometer.expiry: the saved odometer state of a vehicle not run for longer than this many days is dropped from the
    // store (vehicle/odometer.h); 0 = never
    int odometer_expiry{ 365 };
    bool bEnableTraction{ true };
    float fFriction{ 1.f }; // mnożnik tarcia - KURS90
    float FrictionWeatherFactor{ 1.f };
    bool bLiveTraction{ true };
    bool FullPhysics{ true }; // full calculations performed for each simulation step
    bool physics_sleepheld{ false }; // vehicles standing still and held by their brakes let their physics sleep, see physics::Vehicle::accelerating()
    bool physics_snow{ false }; // physics.snow: the snow lying on the tracks holds the vehicles back (TTrack::snow_at()); off (the default) as before
    weather_physics::settings physics_weather; // physics.weather.*: the weather in the physics of the vehicles (physics/weatherphysics.h)
    bool physics_fixedstep{ true }; // the physics in steps of 10 ms whatever the frame rate, the vehicles drawn between steps, see simulation/fixedstep.h
    bool physics_roadlod{ false }; // road vehicles far from the camera go by one step of the physics in a frame, see vehicle_table::update()
    // road vehicles the AI drives with nobody in them go by a light model instead of the forces of the train model, see
    // physics/roadmotion.h and TDynamicObject::roadSimpleEligible(). off by default
    bool physics_roadsimple{ false };
    bool physics_parallelupdate{ false }; // the update of the vehicles in stages, the movement of their physics on the threads, see vehicle_table::update_staged()
    // physics.lod: AI consists running a train order farther than this from the player's train and the camera [m] go
    // kinematically, at the speed their driver wants, without the forces and the brakes; 0 = off (the default, as it changes
    // how AI trains drive; 5000 is the distance measured in the PR). see vehicle_table::update()
    double physics_lod{ 0.0 };
    float physics_pipewake{ 0.f }; // bar: air flowing along a pipe wakes the physics of a vehicle when it changes its pressure by more than this. 0: any flow does
    bool performance_multithreading{ true }; // work split over the logical cores of the machine (worker_pool), as many as each job is worth
    bool bnewAirCouplers{ true };
    // the weather model (physics.weather, physics.snow, weather.mode, weather.scenerymodel) off where the run has to go as it did
    // before it. in a network session the model isn't kept the same on the machines yet: each would work out a weather of its own
    // from its own eu07.ini, its camera and the live reports, and the physics of the vehicles would go apart. in a test run (--test)
    // the eu07.ini of whoever runs it mustn't decide the result: the live weather would fetch a report and put the date and the
    // clock of the system in place of the scenario's, a random preset would change the run, the weather in the physics the braking
    // and the adhesion. what the model draws (gfx.snow, gfx.wetsurfaces, gfx.precipitation.flakes) changes nothing in the
    // simulation and is left alone. called by FinalizeConfig(), so after every parse: a config block of a scenery can't turn the
    // model back on. true when it changed anything
    bool restrain_weather_model() {
        if( ( false == network_session() ) && ( false == test.enabled ) ) { return false; }
        if( ( false == physics_weather.enabled ) && ( false == physics_snow ) && ( WeatherMode == weather_mode::scenery ) && ( false == WeatherSceneryModel ) ) { return false; }
        physics_weather.enabled = false;
        physics_snow = false;
        WeatherMode = weather_mode::scenery;
        WeatherSceneryModel = false;
        return true;
    }
    bool bInactivePause{ false }; // inactivepause: the simulation stops while no window of the game has the focus
    bool bRollFix{ true }; // czy wykonać przeliczanie przechyłki
    bool bJoinEvents{ false }; // czy grupować eventy o tych samych nazwach
    int iHiddenEvents{ 1 }; // czy łączyć eventy z torami poprzez nazwę toru
    bool AITrainman{ true }; // virtual assistant performing consist coupling/decoupling and other maintenance tasks
    bool DriverFigureFollowsDirection{ true }; // driverfigure.followsdirection: the player's lowpoly driver figure in a single desk vehicle faces the selected direction, no: the occupied cab as before eu07/maszyna#535
    bool AISignalScope{ true }; // ai.signalscope: the AI keeps to the speed of a signal written as a statement as far as its aspect says, no: as to any other signal
    bool AIPowerlessAhead{ true }; // ai.powerlessahead: the AI shuts off the current before a section run without power, no: once on it
    bool AIBrakeSettingCw1{ true }; // ai.brakesetting.cw1: the AI wagon inspector sets the brakes (G/P/R/Mg) by the instruction Cw-1, no: as before eu07/maszyna#350
	float ShakingMultiplierBF {1.f}; // mnożnik bujania kamera przod/tyl
	float ShakingMultiplierRL {1.f}; // mnożnik bujania kamera lewo/prawo
	float ShakingMultiplierUD {1.f}; // mnożnik bujania kamera gora/dol
    double fBrakeStep { 1.0 }; // krok zmiany hamulca innych niż FV4a dla klawiszy [Num3] i [Num9]
    double brake_speed { 3.0 }; // prędkość przesuwu hamulca dla FV4a
	bool crash_damage = true;
	// the buckling of welded track in the heat (physics.trackbuckling in eu07.ini, see world/TrackBuckle.h): off, none; scenery, the
	// buckles the scenery enters and its trackbuckle events; automatic, also by the temperature of the rails at the weak places
	enum class track_buckling_mode { off, scenery, automatic };
	track_buckling_mode track_buckling = track_buckling_mode::scenery;
	// the physical model of the couplings (physics/couplerphysics.h): progressive buffers and draw gear with hysteresis,
	// the play of the coupling, its yield and breaking; the legacy model of physics::Vehicle::CouplerForce() without it.
	// it covers the player's train and the trains it closes in on (vehicle_table::update_coupler_physics()), or every
	// train with coupler_physics_all
	bool coupler_physics = false;
	bool coupler_physics_all = false;
	// a vehicle too fast in a curve (physics.derailment in eu07.ini): new, it overturns or its flange climbs the rail
	// by the criteria of physics/derailment.h held over 2 m, and slides on with the friction of the ballast; old, the
	// legacy draw of the lateral acceleration against the gauge to the height of the vehicle in every step, which stops
	// it; off, it stays on the rails at any speed; monitor, the legacy draw decides and the log tells where the criteria
	// would derail a vehicle (derailment monitor:, once for a vehicle on a track), for the run of a scenery as it was.
	// new is the default: the tracks whose speed limit allows more than a vehicle survives in their curve (144 of them
	// in 12 bundled sceneries) don't derail a train driven at the limit, physics.derailment.trustlimits below; on a curve
	// without a limit the AI keeps to the one the curve takes (TController::curveSpeedLimit())
	enum class derailment_model { off, old, physical, monitor };
	derailment_model derailment = derailment_model::physical;
	// physics.derailment.trustlimits, with new: on a track whose speed limit (and 10 % and 5 km/h over it) the curve and
	// the cant alone don't take, a defect of the scenery, nothing the curve, the cant and the couplings bring about
	// derails a vehicle under that speed; the track is told once in the log (derailment monitor: data:). what a buckle or
	// the damage or unevenness of the track bring about derails at any speed, and so does everything on a track whose
	// limit the curve takes, see derailment::limit_answers_for(). no: the criteria decide at any speed
	bool derailment_trust_limits = true;
	// physics.derailment.runthrough: the damage of a switch run through from its frog end (world/switchfork.h) acts with
	// new, or is told with monitor: the throws of the events are refused for the rest of the run, and a vehicle running
	// onto the switch from its points splits on its loose blades. no (the default, as existing sceneries trail through
	// switches set against the train in ordinary play): the run-through is still told in the log, kept, and given to
	// the scenery, but the switch is thrown and run over as before
	bool derailment_run_through_damage = false;
	// the collisions of rail vehicles past their buffers (physics.collisions in eu07.ini): new, the ends crush, a vehicle
	// may ride up onto the other one or be pushed off the track (physics/collision.h); old, the legacy rule of the safe
	// closing speed weighed by the masses; monitor, the legacy rule decides and the log tells what the crush would be
	// (collision monitor:, once for a hit). the road vehicles of the traffic keep the legacy rule with any, but with new and
	// physics.collisions.road (below)
	enum class collision_model { old, physical, monitor };
	collision_model collisions = collision_model::physical;
	// physics.collisions.flank: with physics.collisions new, the vehicles on the rails at a switch, short of its fouling point,
	// meet by their sides (vehicle/flankcontact.h); with monitor they pass through each other and the log tells of it (flank
	// collision monitor:); no: they pass through each other there, as before, untold
	bool collisions_flank = true;
	// physics.collisions.road: with physics.collisions new, the road vehicles meet the trains at the level crossings (and one
	// another at the junctions, with physics.collisions.road.junctions) by their bodies, and run into the one ahead on a lane
	// by the same model (vehicle/roadcontact.h);
	// with monitor they pass through each other and the log tells of it (road collision monitor:); no: they pass through each
	// other, and the one ahead on a lane is hit by the legacy rule, as before
	bool collisionsRoad = true;
	// physics.collisions.road.junctions: with physics.collisions.road, the road vehicles meet one another at the crossings of
	// roads too. no (the default, as the traffic of the sceneries doesn't give way at the junctions and would wreck there):
	// they pass through each other there, as before
	bool collisionsRoadJunctions = false;
	// physics.collisions.road.yield: with physics.collisions new and physics.collisions.road, the AI of a road vehicle waits short
	// of a level crossing while a rail vehicle is on it or comes within 30 s (vehicle/crossingyield.h). no: it drives on over the
	// crossing whatever comes, as before
	bool collisionsRoadYield = true;
	// the buffer stops at the free ends of rail tracks (physics.bufferstops in eu07.ini, physics/bufferstop.h), with
	// physics.collisions new: marked, the ends the scenery marks with the attribute bufferstop1 / bufferstop2 of the
	// track; auto, those and the ends with a model of a stop placed at them; off, none. any other end keeps the
	// derailment off the end of the track. marked is the default until the table of the models of the stops is
	// checked against the models
	enum class bufferstop_mode { off, marked, automatic };
	bufferstop_mode buffer_stops = bufferstop_mode::marked;
	// physics.trackcheck: the geometry of the rail tracks the criteria of derailment find suspicious, to the log once the
	// scenery loaded (trackcheck:, see world/TrackCheck.h), and at the first update the vehicles standing foul of a switch
	// (vehicle_table::log_foul_vehicles())
	bool track_check = false;
	// physics.parallelchecks: the checks of every vehicle the update of the vehicles makes, for the pairs at the switches and the
	// crossings, the derailments to tell and the buffer stops ahead, on the threads of performance.multithreading when the
	// vehicles are many (vehicle/dynamic/parallelchecks.h); the results are those of one thread
	bool physics_parallelchecks = false;
	bool control_coupling_engine_check = true; // no multiple-unit control between electric and diesel traction vehicles (eu07/maszyna#520)
	int autosave_minutes{5}; // autosave: the game saves itself each that many minutes of play and when it's left, 0 for never
};

inline GlobalSimulation &GetGlobalSimulation()
{
	return static_cast<GlobalSimulation &>(GetGlobalSession());
}

#undef Global
#define Global (GetGlobalSimulation())
