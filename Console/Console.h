/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once
#include <array>
#include <memory>
#include "application/application.h"
//---------------------------------------------------------------------------
class TConsoleDevice; // a device connected through a DLL
class TPoKeys55;
class TLPT;

class Console
{ // static class which gathers the control signals and the feedback
    // the inputs are changed with the keyboard or with a dedicated device,
    // the outputs (gauges, indicator lights) by the simulation
  private:
    static int iMode; // mode of operation
    static int iConfig; // additional information on the hardware (e.g. the LPT port)
    static int iBits; // basic set of indicator lights
    static std::array<std::unique_ptr<TPoKeys55>, 2> PoKeys55; // there can be more than one
    static std::unique_ptr<TLPT> LPT;
    static void BitsUpdate(int mask);
    // the state of the switches of a single cab, for a hardware console (PoKeys)
    // with the keyboard each vehicle should have its own state of the switches
    static std::array<int, 8> iSwitch; // latching switches of the cab, turned on with [Shift] and off without it
    static std::array<int, 8> iButton; // momentary switches of the cab, on while the key is held
  public:
    Console();
    ~Console();
    static void ModeSet(int m, int h = 0);
    static void BitsSet(int mask, int entry = 0);
    static void BitsClear(int mask, int entry = 0);
    static int On();
    static void Off();

	inline static bool Pressed(int x)
	{ // for now only the keyboard is read
	    if (glfwGetKey(Application.window(), x) == GLFW_TRUE)
	        return true;
	    else
	        return false;
	};

    static void ValueSet(int x, double y);
    static void Update();
	static float AnalogCalibrateGet(int x);
    static void OnKeyDown(int k);
    static void OnKeyUp(int k);
};
