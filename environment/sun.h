#pragma once

#include "environment/celestialbody.h"

//////////////////////////////////////////////////////////////////////////////////////////
// cSun -- class responsible for dynamic calculation of position and intensity of the Sun,
//         given current weather, time and geographic location.

class cSun : public celestial_body {

public:
// types:

// methods:
    void init();
    void update();
    // returns current intensity of the sun
	float getIntensity();

private:
// types:

// methods:
	// calculates sun position on the sky given specified time and location
	void move();
};
