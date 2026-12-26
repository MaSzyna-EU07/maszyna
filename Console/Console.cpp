/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "Console/Console.h"
#include "utilities/Globals.h"
#include "application/application.h"
#include "LPT.h"
#include "utilities/Logs.h"
#include "PoKeys55.h"
#include "utilities/utilities.h"

//---------------------------------------------------------------------------
// static class which gathers the control signals and the feedback
// the inputs are changed with the keyboard or with a dedicated device,
// the outputs (gauges, indicator lights) by the simulation

// The outputs are bits of a single mask, iBits. BitsSet() and BitsClear() change the bits given in
// their mask, and the ones which really changed go to the device chosen with ModeSet(), see BitsUpdate().

// a gimmick: blinks the LEDs of the keyboard
void SetLedState( unsigned char Code, bool bOn ) {
#ifdef _WIN32
    if( bOn != ( ::GetKeyState( Code ) != 0 ) ) {
        keybd_event( Code, MapVirtualKey( Code, 0 ), KEYEVENTF_EXTENDEDKEY | 0, 0 );
        keybd_event( Code, MapVirtualKey( Code, 0 ), KEYEVENTF_EXTENDEDKEY | KEYEVENTF_KEYUP, 0 );
    }
#endif
};

//---------------------------------------------------------------------------

int Console::iBits = 0; // static, there is one common console
int Console::iMode = 0;
int Console::iConfig = 0;
std::array<TPoKeys55 *, 2> Console::PoKeys55{nullptr, nullptr};
TLPT *Console::LPT = nullptr;
std::array<int, 8> Console::iSwitch; // latching switches of the cab, turned on with [Shift] and off without it
std::array<int, 8> Console::iButton; // momentary switches of the cab, on while the key is held

Console::Console()
{
    PoKeys55[0] = PoKeys55[1] = nullptr;
    for (int i = 0; i < 8; ++i)
    { // clear the switches
        iSwitch[i] = 0; // bits 0..127 - without [Ctrl], 128..255 - with [Ctrl]
        iButton[i] = 0; // bits 0..127 - without [Shift], 128..255 - with [Shift]
    }
};

Console::~Console()
{
    Console::Off();
};

void Console::ModeSet(int m, int h)
{ // sets the mode of operation
    iMode = m;
    iConfig = h;
};

int Console::On()
{ // turns the console on (e.g. connects to the device)
    iSwitch[0] = iSwitch[1] = iSwitch[2] = iSwitch[3] = 0; // bits 0..127 - without [Ctrl]
    iSwitch[4] = iSwitch[5] = iSwitch[6] = iSwitch[7] = 0; // bits 128..255 - with [Ctrl]
	switch (iMode)
    {
    case 1: // keyboard LEDs
    case 2: // keyboard LEDs
        iConfig = 0; // counts the uses of Scroll Lock
        break;
    case 3: // LPT
        LPT = new TLPT(); // opens inpout32.dll
        if (LPT ? LPT->Connect(iConfig) : false)
        { // send 0?
            BitsUpdate(-1); // update the states, as the device could be inactive during loading
            WriteLog("Feedback Mode 3: InpOut32.dll OK");
        }
        else
        { // no connection, has to be null
            delete LPT;
            LPT = nullptr;
        }
        break;
    case 4: // PoKeys
        PoKeys55[0] = new TPoKeys55();
        if (PoKeys55[0] ? PoKeys55[0]->Connect() : false)
        {
            WriteLog("Found " + PoKeys55[0]->Version());
            BitsUpdate(-1); // update the states, as the device could be inactive during loading
        }
        else
        { // no connection, has to be null
            delete PoKeys55[0];
            PoKeys55[0] = nullptr;
			WriteLog("PoKeys not found!");
        }
        break;
    }

    return 0;
};

void Console::Off()
{ // turns the feedback off (resets the console)
    BitsClear(-1);
    if ((iMode == 1) || (iMode == 2))
        if (iConfig & 1) // counts the uses of Scroll Lock
        { // makes no sense, but it turns itself on
            SetLedState(VK_SCROLL, true); // pressed
            SetLedState(VK_SCROLL, false); // released
        }
    SafeDelete( PoKeys55[0] );
    SafeDelete( PoKeys55[1] );
    SafeDelete( LPT );
};

void Console::BitsSet(int mask, int entry)
{ // sets the bits of (mask) on the input (entry)
    if ((iBits & mask) != mask) // if anything changes
    {
        int old = iBits; // previous states
        iBits |= mask;
        BitsUpdate(old ^ iBits); // 1 for each changed bit
        if (iMode == 4)
            WriteLog("PoKeys::BitsSet: mask: " + std::to_string(mask) +
                     " iBits: " + std::to_string(iBits));
    }
};

void Console::BitsClear(int mask, int entry)
{ // clears the bits of (mask) on the input (entry)
    if (iBits & mask) // if anything changes
    {
        int old = iBits; // previous states
        iBits &= ~mask;
        BitsUpdate(old ^ iBits); // 1 for each changed bit
    }
};

void Console::BitsUpdate(int mask)
{ // updates the feedback device; (mask) - the bits which changed
    switch (iMode)
    {
    case 1: // keyboard LEDs: vigilance or SHP, and resistors
        if( mask & 3 ) {
            // SHP or vigilance
            SetLedState( VK_CAPITAL, ( iBits & 3 ) != 0 );
        }
        if (mask & 4) {
            // running on resistors
            SetLedState( VK_SCROLL, ( iBits & 4 ) != 0 );
            ++iConfig; // counts the uses of Scroll Lock
        }
        break;
    case 2: // keyboard LEDs: vigilance and SHP
        if( mask & 2 ) {
            // vigilance
            SetLedState( VK_CAPITAL, ( iBits & 2 ) != 0 );
        }
        if (mask & 1) {
            // SHP
            SetLedState( VK_SCROLL, ( iBits & 1 ) != 0 );
            ++iConfig; // counts the uses of Scroll Lock
        }
        break;
    case 3: // Marcel's LPT device, modified (running on resistors in place of the buzzer)
        if (LPT)
            LPT->Out(iBits);
        break;
    case 4: // Marcel's PoKeys55 device, second version from the end of 2012
        if (PoKeys55[0])
        { // this will probably need buffering and waiting for a confirmation
            if (mask & 0x0001) // b0 SHP
                PoKeys55[0]->Write(0x40, 23 - 1, (iBits & 0x0001) ? 1 : 0);
            if (mask & 0x0002) // b1 vigilance
                PoKeys55[0]->Write(0x40, 24 - 1, (iBits & 0x0002) ? 1 : 0);
            if (mask & 0x0004) // b2 running on resistors
                PoKeys55[0]->Write(0x40, 32 - 1, (iBits & 0x0004) ? 1 : 0);
            if (mask & 0x0008) // b3 light of the line breaker
                PoKeys55[0]->Write(0x40, 25 - 1, (iBits & 0x0008) ? 1 : 0);
            if (mask & 0x0010) // b4 light of the overload relay of the traction motors
                PoKeys55[0]->Write(0x40, 27 - 1, (iBits & 0x0010) ? 1 : 0);
            if (mask & 0x0020) // b5 light of the line contactors
                PoKeys55[0]->Write(0x40, 29 - 1, (iBits & 0x0020) ? 1 : 0);
            if (mask & 0x0040) // b6 light of the wheel slip
                PoKeys55[0]->Write(0x40, 30 - 1, (iBits & 0x0040) ? 1 : 0);
            if (mask & 0x0080) // b7 light of the converter
                PoKeys55[0]->Write(0x40, 28 - 1, (iBits & 0x0080) ? 1 : 0);
            if (mask & 0x0100) // b8 light of the overload relay of the compressor
                PoKeys55[0]->Write(0x40, 33 - 1, (iBits & 0x0100) ? 1 : 0);
            if (mask & 0x0200) // b9 light of the fans and resistors
                PoKeys55[0]->Write(0x40, 26 - 1, (iBits & 0x0200) ? 1 : 0);
            if (mask & 0x0400) // b10 light of the high start-up current
                PoKeys55[0]->Write(0x40, 31 - 1, (iBits & 0x0400) ? 1 : 0);
            if (mask & 0x0800) // b11 light of the train heating
                PoKeys55[0]->Write(0x40, 34 - 1, (iBits & 0x0800) ? 1 : 0);
            if (mask & 0x1000) // b12 pressure in the brake cylinders, for the marks of the Hasler speed recorder
                PoKeys55[0]->Write(0x40, 52 - 1, (iBits & 0x1000) ? 1 : 0);
            if (mask & 0x2000) // b13 current of the motors, for the marks of the Hasler speed recorder
                PoKeys55[0]->Write(0x40, 53 - 1, (iBits & 0x2000) ? 1 : 0);
            if (mask & 0x4000) // b14 buzzer of SHP or vigilance
                PoKeys55[0]->Write(0x40, 16 - 1, (iBits & 0x4000) ? 1 : 0);
        }
        break;
	}
};

void Console::ValueSet(int x, double y)
{ // sets the analog channel (x) to the value (y)
    if( iMode != 4 )  { return; }

    if (PoKeys55[0])
    {
        x = Global.iPoKeysPWM[x];
        if( Global.iCalibrateOutDebugInfo == x ) {
            WriteLog( "CalibrateOutDebugInfo: oryginal=" + std::to_string( y ) );
        }
        if (Global.fCalibrateOutMax[x] > 0)
        {
            y = std::clamp(y, 0.0, Global.fCalibrateOutMax[x]);
            if( Global.iCalibrateOutDebugInfo == x ) {
                WriteLog( " cutted=" + std::to_string( y ) );
            }
            // scale to <0,1> if the maximum value is given
            y = y / Global.fCalibrateOutMax[x];
            if( Global.iCalibrateOutDebugInfo == x ) {
                WriteLog( " fraction=" + std::to_string( y ) );
            }
        }
        double temp = (((((
              Global.fCalibrateOut[x][5]  * y)
            + Global.fCalibrateOut[x][4]) * y
            + Global.fCalibrateOut[x][3]) * y
            + Global.fCalibrateOut[x][2]) * y
            + Global.fCalibrateOut[x][1]) * y
            + Global.fCalibrateOut[x][0]; // range <0;1>
        if( Global.iCalibrateOutDebugInfo == x ) {
            WriteLog( " calibrated=" + std::to_string( temp ) );
        }
        PoKeys55[0]->PWM(x, temp);
    }
};

void Console::Update()
{ // should be called regularly, e.g. once per frame
    if (iMode == 4)
        if (PoKeys55[0])
            if (PoKeys55[0]->Update((Global.iPause & 8) > 0))
            { // detect moved switches?
                Global.iPause &= ~8;
            }
            else
            { // communication error - pause the simulation?
                if (!(Global.iPause & 8)) // if not flagged yet
                    Global.iTextMode = GLFW_KEY_F1; // show the time and the pause
                Global.iPause |= 8; // really???
                PoKeys55[0]->Connect(); // try to connect again
            }
};

float Console::AnalogCalibrateGet(int x)
{ // reads and calibrates an analog value, returns -1 without PoKeys
    if (iMode == 4 && PoKeys55[0])
    {
		float b = PoKeys55[0]->fAnalog[x];
		b = (((((
              Global.fCalibrateIn[x][5]  * b)
            + Global.fCalibrateIn[x][4]) * b
            + Global.fCalibrateIn[x][3]) * b
            + Global.fCalibrateIn[x][2]) * b
            + Global.fCalibrateIn[x][1]) * b
            + Global.fCalibrateIn[x][0];
		if (x == 0) return (b + 2) / 8;
		if (x == 1) return b/10;
		else return b;
	}
    return -1.0; // cut-off
};

void Console::OnKeyDown(int k)
{ // a key pressed alone turns the switch off, with [Shift] turns it on
    if (k & 0x10000) // with [Shift]
    { // set a bit in the table of latching switches
        if (k & 0x20000) // with [Ctrl] it is the additional set
            iSwitch[4 + (char(k) >> 5)] |= 1 << (k & 31); // turn on the additional latching switch
        else
        { // [Shift] turns on the latching bit and the additional momentary one
            iSwitch[char(k) >> 5] |= 1 << (k & 31); // turn on the basic latching switch
            iButton[4 + (char(k) >> 5)] |= (1 << (k & 31)); // turn on the additional momentary switch
        }
    }
    else
    { // clear a bit in the table of latching switches
        if (k & 0x20000) // with [Ctrl] it is the additional set
            iSwitch[4 + (char(k) >> 5)] &= ~(1 << (k & 31)); // turn off the additional latching switch
        else
        {
            iSwitch[char(k) >> 5] &= ~(1 << (k & 31)); // turn off the basic latching switch
            iButton[char(k) >> 5] |= 1 << (k & 31); // turn on the basic momentary switch
        }
    }
};

void Console::OnKeyUp(int k)
{ // releasing a key means nothing for iSwitch, but clears iButton
    if ((k & 0x20000) == 0) // the momentary ones only without [Ctrl]
        if (k & 0x10000) // with [Shift]
            iButton[4 + (char(k) >> 5)] &= ~(1 << (k & 31)); // turn off the additional momentary switch
        else
            iButton[char(k) >> 5] &= ~(1 << (k & 31)); // turn off the basic momentary switch
};
