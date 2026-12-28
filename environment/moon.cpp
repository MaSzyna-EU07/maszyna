#include "stdafx.h"
#include "environment/moon.h"
#include "environment/degrees.h"
#include "utilities/globalsession.h"
#include "utilities/utilities.h"
#include "simulation/simulationtime.h"

//////////////////////////////////////////////////////////////////////////////////////////
// cMoon -- class responsible for dynamic calculation of position, phase and intensity of the Moon

void
cMoon::init() {

    init_time_zone();
    move();
    phase();
}

void
cMoon::update( [[maybe_unused]] bool const Includephase ) {

    setTemperature( Global.AirTemperature );

    move();
    // the phase follows the positions of the moon and the sun, worked out in move(); the moon is drawn lit from the side
    // of the sun, so it changes smoothly and is kept up to date on every update
    phase();
    update_direction();
}

float cMoon::getIntensity() {

    // NOTE: we don't have irradiance model for the moon so we cheat here
    // calculating intensity of the sun instead, and returning 15% of the value,
    // which roughly matches how much sunlight is reflected by the moon
    // We alter the intensity further based on current phase of the moon
	return static_cast<float>( irradiance() / 1399.0 * getBrightness() * 0.15 ); // arbitrary scaling factor taken from etrn value
}

// brightness of the moon relative to the full moon. it falls with the phase much faster than the lit part of the disc
// shrinks, the quarter moon gives about a tenth of the light of the full one (phase law of the lunar magnitude, Allen 1976)
float
cMoon::getBrightness() const {

    auto const angle { std::abs( m_phaseangle ) };
    return std::pow( 10.f, -0.4f * ( 0.026f * angle + 4.0e-9f * angle * angle * angle * angle ) );
}

// lit fraction of the disc, 0 at the new moon, 1 at the full moon
float
cMoon::getIllumination() const {

    return 0.5f * ( 1.f + std::cos( glm::radians( m_phaseangle ) ) );
}

// angular radius of the disc seen from the earth, radians
float
cMoon::getAngularRadius() const {

    // radius of the moon in earth radii, over the distance in earth radii
    return static_cast<float>( std::asin( 0.2725 / std::max( elements().distance, 50.0 ) ) );
}

void cMoon::move() {

    double const daynumber = day_number();
    auto &body { elements() };

    // obliquity of the ecliptic
    body.oblecl = clamp_circular( 23.4393 - 3.563e-7 * daynumber );
    // moon parameters
    double longascnode = clamp_circular( 125.1228 - 0.0529538083  * daynumber ); // N, degrees
    double const inclination = 5.1454; // i, degrees
    double const mndistance = 60.2666; // a, in earth radii
    // argument of perigee
    double const perigeearg = clamp_circular( 318.0634 + 0.1643573223  * daynumber ); // w, degrees
    // mean anomaly
    body.mnanom = clamp_circular( 115.3654 + 13.0649929509 * daynumber ); // M, degrees
    // eccentricity
    double constexpr e = 0.054900;
    // eccentric anomaly
    double E0 = body.mnanom + radtodeg * e * std::sin( degtorad * body.mnanom ) * ( 1.0 + e * std::cos( degtorad * body.mnanom ) );
    double E1 = E0 - ( E0 - radtodeg * e * std::sin( degtorad * E0 ) - body.mnanom ) / ( 1.0 - e * std::cos( degtorad * E0 ) );
    while( std::abs( E0 - E1 ) > 0.005 ) { // arbitrary precision tolerance threshold
        E0 = E1;
        E1 = E0 - ( E0 - radtodeg * e * std::sin( degtorad * E0 ) - body.mnanom ) / ( 1.0 - e * std::cos( degtorad * E0 ) );
    }
    double const E = E1;
    // lunar orbit plane rectangular coordinates
    double const xv = mndistance * ( std::cos( degtorad * E ) - e );
    double const yv = mndistance * std::sin( degtorad * E ) * std::sqrt( 1.0 - sq(e) );
    // distance
	body.distance = std::sqrt( xv*xv + yv*yv ); // r
    // true anomaly
    body.tranom = clamp_circular( radtodeg * std::atan2( yv, xv ) ); // v
    // ecliptic rectangular coordinates
    double const vpluswinrad = degtorad * ( body.tranom + perigeearg );
    double const xeclip = body.distance * ( std::cos( degtorad * longascnode ) * std::cos( vpluswinrad ) - std::sin( degtorad * longascnode ) * std::sin( vpluswinrad ) * std::cos( degtorad * inclination ) );
    double const yeclip = body.distance * ( std::sin( degtorad * longascnode ) * std::cos( vpluswinrad ) + std::cos( degtorad * longascnode ) * std::sin( vpluswinrad ) * std::cos( degtorad * inclination ) );
    double const zeclip = body.distance * std::sin( vpluswinrad ) * std::sin( degtorad * inclination );
    // ecliptic coordinates
    body.eclong = clamp_circular( radtodeg * std::atan2( yeclip, xeclip ) );
    // distance
    body.distance = std::sqrt( xeclip*xeclip + yeclip*yeclip + zeclip*zeclip );
    // perturbations
    // NOTE: perturbation calculation can be safely disabled if we don't mind error of 1-2 degrees
    // Sun's  mean anomaly:          Ms     (already computed)
    double const sunmnanom = clamp_circular( 356.0470 + 0.9856002585 * daynumber ); // M
    // Sun's  mean longitude:        Ls     (already computed)
    double const sunphlong = clamp_circular( 282.9404 + 4.70935e-5 * daynumber );
    double const sunmnlong = clamp_circular( sunphlong + sunmnanom ); // L = w + M
    // Moon's mean anomaly:          Mm     (already computed)
    // Moon's mean longitude:        Lm  =  N + w + M (for the Moon)
    body.mnlong = clamp_circular( longascnode + perigeearg + body.mnanom );
    // Moon's mean elongation:       D   =  Lm - Ls
    double const mnelong = clamp_circular( body.mnlong - sunmnlong );
    // longitude perturbations
    double const pertevection = -1.274 * std::sin( degtorad * ( body.mnanom - 2.0 * mnelong ) ); // Evection
    double const pertvariation = +0.658 * std::sin( degtorad * ( 2.0 * mnelong ) ); // Variation
    double const pertyearlyeqt = -0.186 * std::sin( degtorad * sunmnanom ); // Yearly equation
    // smaller longitude perturbations, all of them together up to about a quarter of a degree
    // Moon's argument of latitude:  F   =  Lm - N
    double const latarg = clamp_circular( body.mnlong - longascnode );
    auto const sindeg = [&]( double const Angle ) { return std::sin( degtorad * Angle ); };
    double const pertsmall =
        - 0.059 * sindeg( 2.0 * body.mnanom - 2.0 * mnelong )
        - 0.057 * sindeg( body.mnanom - 2.0 * mnelong + sunmnanom )
        + 0.053 * sindeg( body.mnanom + 2.0 * mnelong )
        + 0.046 * sindeg( 2.0 * mnelong - sunmnanom )
        + 0.041 * sindeg( body.mnanom - sunmnanom )
        - 0.035 * sindeg( mnelong ) // Parallactic equation
        - 0.031 * sindeg( body.mnanom + sunmnanom )
        - 0.015 * sindeg( 2.0 * latarg - 2.0 * mnelong )
        + 0.011 * sindeg( body.mnanom - 4.0 * mnelong );
    // latitude perturbations
    double const pertlatitude =
        - 0.173 * sindeg( latarg - 2.0 * mnelong )
        - 0.055 * sindeg( body.mnanom - latarg - 2.0 * mnelong )
        - 0.046 * sindeg( body.mnanom + latarg - 2.0 * mnelong )
        + 0.033 * sindeg( latarg + 2.0 * mnelong )
        + 0.017 * sindeg( 2.0 * body.mnanom + latarg );
    // distance perturbations, earth radii
    body.distance +=
        - 0.58 * std::cos( degtorad * ( body.mnanom - 2.0 * mnelong ) )
        - 0.46 * std::cos( degtorad * ( 2.0 * mnelong ) );

    body.eclong = clamp_circular( body.eclong + pertevection + pertvariation + pertyearlyeqt + pertsmall );
    // ecliptic latitude: the orbit is tilted by about 5 degrees, which moves the moon as much off the ecliptic
    body.eclat = radtodeg * std::atan2( zeclip, std::sqrt( xeclip * xeclip + yeclip * yeclip ) ) + pertlatitude;

    // equatorial coordinates
    double const xequat = std::cos( degtorad * body.eclong ) * std::cos( degtorad * body.eclat );
    double const yeclon = std::sin( degtorad * body.eclong ) * std::cos( degtorad * body.eclat );
    double const zeclat = std::sin( degtorad * body.eclat );
    double const yequat = yeclon * std::cos( degtorad * body.oblecl ) - zeclat * std::sin( degtorad * body.oblecl );
    double const zequat = yeclon * std::sin( degtorad * body.oblecl ) + zeclat * std::cos( degtorad * body.oblecl );
    // declination
    body.declin = radtodeg * std::atan2( zequat, std::sqrt( xequat * xequat + yequat * yequat ) );
    // right ascension
    body.rascen = clamp_circular( radtodeg * std::atan2( yequat, xequat ) );

    // phase: the angle between the sun and the moon seen from the earth (elongation), from the true longitude of the sun
    double const sunlong = sunmnlong + 1.915 * sindeg( sunmnanom ) + 0.020 * sindeg( 2.0 * sunmnanom );
    m_elongation = clamp_circular( body.eclong - sunlong );
    double const coselongation = std::cos( degtorad * body.eclat ) * std::cos( degtorad * m_elongation );
    // the phase angle (sun - moon - earth) is the supplement of the elongation, closely enough at the distance of the sun
    m_phaseangle = static_cast<float>( 180.0 - radtodeg * std::acos( std::clamp( coselongation, -1.0, 1.0 ) ) );

    place_over_horizon( daynumber );
    // topocentric parallax: the moon is close enough to be seen about a degree lower than from the centre of the earth
    body.elevetr -= radtodeg * std::asin( 1.0 / body.distance ) * std::cos( degtorad * body.elevetr );
    refract();
}

void
cMoon::phase() {
    SYSTEMTIME lt = simulation::Time.data();
	if (lt.wMonth == 5 && lt.wDay == 4) //May the forth be with you!
		m_phase = 50;
	else {
		// moon's age in days from new moon, from the elongation worked out in move()
		m_phase = normalize( static_cast<float>( m_elongation / 360.0 ) ) * 29.53f;
	}
}

// normalize values to range 0...1
float
cMoon::normalize( const float Value ) const {

    auto value = static_cast<float>(Value - floor( Value ));
    if( value < 0.f ) { ++value; }

    return value;
}
