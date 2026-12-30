/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/Timer.h"
#include "utilities/globalsession.h"
#include "utilities/winheaders.h"

#include <algorithm>
#include <chrono>
#include <utility>

namespace Timer {

subsystem_stopwatches subsystem;

namespace {

// the clocks of the simulation and of the drawing, and the count of the frames
struct clock_state {
	double delta{0.0}; // length of the frame in the time of the simulation
	double renderdelta{0.0}; // and in the real time
	double overridedelta{-1.0}; // the delta given instead of the one of the frame, -1: none
	double simulation{0.0};
	double render{0.0};
	double sound{0.0};
	std::uint64_t count{0}; // the counter of the system at the frame
	double leftout{0.0}; // the real time since then which doesn't count, see leave_out()
	// the frame rate, updated once per second
	double fps{0.0};
	double fpstime{0.0};
	DWORD frames{0};
};
clock_state &clocks()
{
	static clock_state state;
	return state;
}

#ifdef __unix__
// the counter of the frames, which nothing sets back
std::uint64_t steady_nanoseconds()
{
	return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}
#endif

// when set (test mode), every frame lasts this long, see set_fixed_step()
double &fixed_step()
{
	static double step{0.0};
	return step;
}

// the simulation in frames of its own (physics.fixedstep), and the override of the delta the drawn frame had while one runs
struct simulation_frames {
	bool on{false};
	double savedoverride{-1.0};
};
simulation_frames &frames()
{
	static simulation_frames state;
	return state;
}

} // namespace

double GetTime()
{
    return clocks().simulation;
}

double GetRenderTime() {
    return clocks().render;
}

double GetDeltaTime()
{ // time of the simulation (stands still during a pause)
	if (clocks().overridedelta != -1.0f)
		return clocks().overridedelta;
    return clocks().delta;
}

double GetDeltaRenderTime()
{ // time of the rendering (for moving around)
    return clocks().renderdelta;
}

void set_delta_override(double t)
{
	clocks().overridedelta = t;
}

void set_fixed_step(double t)
{
	fixed_step() = t;
}

void set_simulation_frames(bool const On)
{
	frames().on = On;
}

void begin_simulation_frame(double const Length)
{
	frames().savedoverride = clocks().overridedelta;
	clocks().overridedelta = Length;
	clocks().simulation += Length;
}

void end_simulation_frame()
{
	clocks().overridedelta = frames().savedoverride;
}

void set_time(double t)
{
	clocks().simulation = t;
}

void ResetTimers()
{
    UpdateTimers( Global.iPause != 0 );
	clocks().delta = 0.0;
    clocks().renderdelta = 0.0;
}

void UpdateTimers(bool pause)
{
    static uint64_t oldCount{0};
    auto &state{clocks()};
    uint64_t fr{1};
#ifdef _WIN32
    QueryPerformanceFrequency((LARGE_INTEGER *)&fr);
    QueryPerformanceCounter((LARGE_INTEGER *)&state.count);
#elif __unix__
	state.count = steady_nanoseconds();
	fr = 1000000000;
#endif
    state.renderdelta = std::max(0.0, double(state.count - oldCount) / double(fr) - std::exchange(state.leftout, 0.0));
    auto const fixedstep{fixed_step()};
    if (fixedstep > 0.0)
    {
        // the frame lasts exactly as long as said, however long it took to compute; the time speed doesn't apply
        state.renderdelta = fixedstep;
    }
    state.render += state.renderdelta;
    if (!pause)
    {
        state.delta = (fixedstep > 0.0 || Global.ClockLocked ? 1.0 : Global.fTimeSpeed) * state.renderdelta;
        state.sound += state.delta;
        if (state.sound > 0.1)
            state.sound = 0.0;

        if (state.delta > 1.0)
            state.delta = 1.0;

		if (false == frames().on)
			state.simulation += GetDeltaTime();
    }
    else
        state.delta = 0.0; // everything stands still, as the time doesn't pass

    oldCount = state.count;
    // Keep track of the time lapse and frame count
#if __unix__
	auto fTime = (double)(state.count / 1000000000);
#elif _WIN32_WINNT >= _WIN32_WINNT_VISTA
    double fTime = ::GetTickCount64() * 0.001f; // Get current time in seconds
#elif _WIN32
    double fTime = ::GetTickCount() * 0.001f; // Get current time in seconds
#endif
    ++state.frames; // counter of frames
    // update the frame rate once per second
    if (fTime - state.fpstime > 1.0f)
    {
        state.fps = state.frames / (fTime - state.fpstime);
        state.fpstime = fTime;
        state.frames = 0L;
    }
};

double GetSinceUpdate()
{
	if (fixed_step() > 0.0)
		return 0.0;
	auto const framecount{clocks().count};
	std::uint64_t now{0};
	std::uint64_t frequency{1};
#ifdef _WIN32
	QueryPerformanceFrequency(reinterpret_cast<LARGE_INTEGER *>(&frequency));
	QueryPerformanceCounter(reinterpret_cast<LARGE_INTEGER *>(&now));
#elif __unix__
	now = steady_nanoseconds();
	frequency = 1000000000;
#endif
	return (now > framecount ? std::max(0.0, static_cast<double>(now - framecount) / static_cast<double>(frequency) - clocks().leftout) : 0.0);
}

void leave_out(double const Seconds)
{
	clocks().leftout += std::max(0.0, Seconds);
}

}; // namespace timer

//---------------------------------------------------------------------------
