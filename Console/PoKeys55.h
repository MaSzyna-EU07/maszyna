/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include <string>
//---------------------------------------------------------------------------
class TPoKeys55
{ // communication with PoKeys, without assigning a purpose to the pins
    unsigned char cRequest; // number of the request, to check the response with
    unsigned char OutputBuffer[65]; // Allocate a memory buffer equal to our endpoint size + 1
    unsigned char InputBuffer[65]; // Allocate a memory buffer equal to our endpoint size + 1
    int iPWM[8]; // 0-5: PWM outputs, 6: analog output, 7: PWM period
	int iPWMbits;
    int iLastCommand;
    int iPhase;
    int iRepeats; // number of repeats
    bool bNoError; // cleared when the counter of repeats overflows, set after a successful operation
  public:
    float fAnalog[7]; // analog inputs, state <0.0,1.0>
    int iInputs[8];
    TPoKeys55();
    ~TPoKeys55();
    bool Connect();
    void Close();
    bool Write(unsigned char c, unsigned char b3, unsigned char b4 = 0, unsigned char b5 = 0);
	bool Read();
    bool ReadLoop(int i);
    std::string Version();
    bool PWM(int x, float y);
	bool Update(bool pause);
};
//---------------------------------------------------------------------------
