/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <mutex>
#include <string_view>
#include <thread>

#include "simulation/simulationtestrules.h"

class TDynamicObject;
namespace derailment {
struct notice;
}

// integration test mode (eu07 --test -s <scenery>, eu07/maszyna#541): the scenery runs unattended in a tight
// fixed-step loop and the simulator quits with an exit code saying how the test went
namespace simulation {

class test_manager {

public:
	// name of the memory cell a scenery reports its result to
	static constexpr std::string_view result_cell { "__test.result" };
	// fixed simulation time step of one frame in test mode [s]: 3 physics steps of 10 ms, unless test.step says otherwise (see
	// test_frame_step())
	static constexpr double frame_step { default_test_frame_step };

	// creates the result cell; called with the other scripting interface cells, before the scenery is read
	void init_result_cell() const;
	// the simulation is ready: start the clocks
	void start();
	// checks the end conditions after a simulation frame of Deltatime seconds
	void update(double Deltatime);
	// reported by a driver whose train went past a signal showing stop
	void signal_passed_at_danger(std::string_view Vehicle, std::string_view Signal);
	// the vehicle derailed: a vehicle of the tested trains ends the test with test.fail_on_derailment
	void vehicle_derailed(TDynamicObject const &Vehicle, derailment::notice const &Notice);
	// ends the test with given result and closes the application; the first call wins
	void finish(test_result Result, std::string_view Reason);
	// ends the test with given result, without closing the application: for the ways out that close it anyway
	// (a bad command line, a failed start, an exception). returns false if the test had already ended
	bool conclude(test_result Result, std::string_view Reason);
	// (re)sets the real time limit of the run [s] since the start of the simulator, 0 = none. the first limit
	// starts the watchdog, which ends a run still going at the limit with the timeout code, whatever it's doing
	void watch_wall_clock(double Limit);

	bool finished() const { return m_finished; }
	// exit code of the process: the result, or error while the test hasn't finished
	int exit_code() const;

private:
	// the watchdog's check, at Elapsed seconds of real time since the start of the simulator
	void check_wall_clock(double Elapsed);
	// every vehicle of the tested trains stands: the consists of test.vehicle, or every vehicle without it
	bool tested_trains_at_rest() const;
	// the vehicle is one of the tested trains: in a consist of test.vehicle as it is now, any vehicle without it
	bool tested(TDynamicObject const &Vehicle) const;
	// what each train got to at the end: its timetable, the distance run, its speed, to the log
	void logTrains() const;
	// where each train is at Time [s] of the test: the distance run, its station, its speed, to the log, for comparing the course of
	// two runs (physics.lod on and off)
	void logTrainSamples(double Time) const;
	// hands the controls over to a person and back to the AI (test.handover), where its time came between Before and Time [s]
	static void handOver(double Before, double Time);

	// the watchdog may end the test from its own thread
	mutable std::mutex m_lock;
	bool m_started { false };
	std::atomic<bool> m_finished { false };
	test_result m_result { test_result::error };
	test_progress m_progress;
	std::atomic<double> m_walllimit { 0.0 }; // [s] since the start of the simulator, 0 = none
	double m_nextsample { 0.0 }; // [s] of the test, the time of the next logTrainSamples()
	std::jthread m_watchdog;
};

// the test of the run
test_manager &test();

// the settings of the test mode, over whatever the settings files and the scenery say: applied once the command
// line is read, and again after each config block of the scenery, which could turn the sound, the network or the
// program run at the end back on
void apply_test_mode_settings();

} // namespace simulation
