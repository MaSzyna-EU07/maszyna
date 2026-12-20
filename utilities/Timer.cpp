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
#include "utilities/Globals.h"
#include "utilities/winheaders.h"

namespace Timer {

subsystem_stopwatches subsystem;

double DeltaTime = 0.0;
double DeltaRenderTime = 0.0;
double fFPS{ 0.0f };
double fLastTime{ 0.0f };
DWORD dwFrames{ 0 };
double fSimulationTime{ 0.0 };
double fRenderTime{ 0.0 };
double fSoundTimer{ 0.0 };
double fSinceStart{ 0.0 };
double override_delta = -1.0f;

namespace {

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
    return fSimulationTime;
}

double GetRenderTime() {
    return fRenderTime;
}

double GetDeltaTime()
{ // czas symulacji (stoi gdy pauza)
	if (override_delta != -1.0f)
		return override_delta;
    return DeltaTime;
}

double GetDeltaRenderTime()
{ // czas renderowania (do poruszania się)
    return DeltaRenderTime;
}

void set_delta_override(double t)
{
	override_delta = t;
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
	frames().savedoverride = override_delta;
	override_delta = Length;
	fSimulationTime += Length;
}

void end_simulation_frame()
{
	override_delta = frames().savedoverride;
}

void set_time(double t)
{
	fSimulationTime = t;
}

void ResetTimers()
{
    UpdateTimers( Global.iPause != 0 );
	DeltaTime = 0.0;
    DeltaRenderTime = 0.0;
}

uint64_t count;

void UpdateTimers(bool pause)
{
    static uint64_t oldCount{0};
    uint64_t fr{1};
#ifdef _WIN32
    QueryPerformanceFrequency((LARGE_INTEGER *)&fr);
    QueryPerformanceCounter((LARGE_INTEGER *)&count);
#elif __unix__
	timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	count = (uint64_t)ts.tv_sec * 1000000000 + (uint64_t)ts.tv_nsec;
	fr = 1000000000;
#endif
    DeltaRenderTime = double(count - oldCount) / double(fr);
    auto const fixedstep{fixed_step()};
    if (fixedstep > 0.0)
    {
        // the frame lasts exactly as long as said, however long it took to compute; the time speed doesn't apply
        DeltaRenderTime = fixedstep;
    }
    fRenderTime += DeltaRenderTime;
    if (!pause)
    {
        DeltaTime = (fixedstep > 0.0 || Global.ClockLocked ? 1.0 : Global.fTimeSpeed) * DeltaRenderTime;
        fSoundTimer += DeltaTime;
        if (fSoundTimer > 0.1)
            fSoundTimer = 0.0;

        if (DeltaTime > 1.0)
            DeltaTime = 1.0;

		if (false == frames().on)
			fSimulationTime += GetDeltaTime();
    }
    else
        DeltaTime = 0.0; // wszystko stoi, bo czas nie płynie

    oldCount = count;
    // Keep track of the time lapse and frame count
#if __unix__
	auto fTime = (double)(count / 1000000000);
#elif _WIN32_WINNT >= _WIN32_WINNT_VISTA
    double fTime = ::GetTickCount64() * 0.001f; // Get current time in seconds
#elif _WIN32
    double fTime = ::GetTickCount() * 0.001f; // Get current time in seconds
#endif
    ++dwFrames; // licznik ramek
    // update the frame rate once per second
    if (fTime - fLastTime > 1.0f)
    {
        fFPS = dwFrames / (fTime - fLastTime);
        fLastTime = fTime;
        dwFrames = 0L;
    }
};

double GetSinceUpdate()
{
	if (fixed_step() > 0.0)
		return 0.0;
	std::uint64_t now{0};
	std::uint64_t frequency{1};
#ifdef _WIN32
	QueryPerformanceFrequency(reinterpret_cast<LARGE_INTEGER *>(&frequency));
	QueryPerformanceCounter(reinterpret_cast<LARGE_INTEGER *>(&now));
#elif __unix__
	timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	now = static_cast<std::uint64_t>(ts.tv_sec) * 1000000000 + static_cast<std::uint64_t>(ts.tv_nsec);
	frequency = 1000000000;
#endif
	return (now > count ? static_cast<double>(now - count) / static_cast<double>(frequency) : 0.0);
}

}; // namespace timer

//---------------------------------------------------------------------------
