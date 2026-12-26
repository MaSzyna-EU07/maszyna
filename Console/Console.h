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
class TConsoleDevice; // urządzenie podłączalne za pomocą DLL
class TPoKeys55;
class TLPT;

class Console
{ // Ra: klasa statyczna gromadząca sygnały sterujące oraz informacje zwrotne
    // Ra: stan wejścia zmieniany klawiaturą albo dedykowanym urządzeniem
    // Ra: stan wyjścia zmieniany przez symulację (mierniki, kontrolki)
  private:
    static int iMode; // tryb pracy
    static int iConfig; // dodatkowa informacja o sprzęcie (np. numer LPT)
    static int iBits; // podstawowy zestaw lampek
    static std::array<std::unique_ptr<TPoKeys55>, 2> PoKeys55; // może ich być kilka
    static std::unique_ptr<TLPT> LPT;
    static void BitsUpdate(int mask);
    // zmienne dla trybu "jednokabinowego", potrzebne do współpracy z pulpitem (PoKeys)
    // używając klawiatury, każdy pojazd powinien mieć własny stan przełączników
    // bazowym sterowaniem jest wirtualny strumień klawiatury
    // przy zmianie kabiny z PoKeys, do kabiny są wysyłane stany tych przycisków
    static std::array<int, 8> iSwitch; // bistabilne w kabinie, załączane z [Shift], wyłączane bez
    static std::array<int, 8> iButton; // monostabilne w kabinie, załączane podczas trzymania klawisza
  public:
    Console();
    ~Console();
    static void ModeSet(int m, int h = 0);
    static void BitsSet(int mask, int entry = 0);
    static void BitsClear(int mask, int entry = 0);
    static int On();
    static void Off();

	inline static bool Pressed(int x)
	{ // na razie tak - czyta się tylko klawiatura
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
