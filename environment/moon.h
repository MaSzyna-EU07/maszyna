#pragma once

#include "environment/celestialbody.h"

class cMoon : public celestial_body {

public:
// types:

// methods:
    void init();
    void update( bool const Includephase = false );
	// returns current intensity of the sun
	float getIntensity();
    // returns current phase of the moon: age in days from the new moon (50 on May 4th)
    float getPhase() const { return m_phase; }
    // returns current phase angle (sun - moon - earth), degrees: 0 at the full moon, 180 at the new moon
    float getPhaseAngle() const { return m_phaseangle; }
    // returns lit fraction of the disc, 0...1
    float getIllumination() const;
    // returns brightness of the moon relative to the full moon, 0...1
    float getBrightness() const;
    // returns angular radius of the disc, radians
    float getAngularRadius() const;

private:
// types:

// methods:
	// calculates moon position on the sky given specified time and location
	void move();
    void phase();
    // helper, normalize values to range 0...1
    float normalize( const float Value ) const;

// members:

    float m_phase{ 0.f };
    double m_elongation{ 0.0 }; // ecliptic longitude of the moon less that of the sun, degrees 0...360
    float m_phaseangle{ 0.f };
};
