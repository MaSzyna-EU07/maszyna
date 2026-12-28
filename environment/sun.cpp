#include "stdafx.h"
#include "environment/sun.h"
#include "environment/degrees.h"
#include "utilities/globalsession.h"
#include "utilities/utilities.h"

//////////////////////////////////////////////////////////////////////////////////////////
// cSun -- class responsible for dynamic calculation of position and intensity of the Sun,

void
cSun::init() {

    init_time_zone();
}

void
cSun::update() {

    setTemperature( Global.AirTemperature );

    move();
    update_direction();
}

float cSun::getIntensity() {

	return static_cast<float>( irradiance() / 1399.0 );	// arbitrary scaling factor taken from etrn value
}

void cSun::move() {

    double const daynumber = day_number();
    auto &body { elements() };
    // perihelion longitude
    body.phlong = 282.9404 + 4.70935e-5 * daynumber; // w
    // orbit eccentricity
    double const e = 0.016709 - 1.151e-9 * daynumber;
    // mean anomaly
    body.mnanom = clamp_circular( 356.0470 + 0.9856002585 * daynumber ); // M
    // obliquity of the ecliptic
    body.oblecl = 23.4393 - 3.563e-7 * daynumber;
    // mean longitude
    body.mnlong = clamp_circular( body.phlong + body.mnanom ); // L = w + M
    // eccentric anomaly
    double const E = body.mnanom + radtodeg * e * std::sin( degtorad * body.mnanom ) * ( 1.0 + e * std::cos( degtorad * body.mnanom ) );
    // ecliptic plane rectangular coordinates
    double const xv = std::cos( degtorad * E ) - e;
    double const yv = std::sin( degtorad * E ) * std::sqrt( 1.0 - e*e );
    // distance
    body.distance = std::sqrt( xv*xv + yv*yv ); // r
    // true anomaly
    body.tranom = radtodeg * std::atan2( yv, xv ); // v
    // ecliptic longitude
    body.eclong = clamp_circular( body.tranom + body.phlong ); // lon = v + w
    // declination
    body.declin = radtodeg * std::asin( std::sin( body.oblecl * degtorad ) * std::sin( body.eclong * degtorad ) );

    // right ascension
    double top = std::cos( degtorad * body.oblecl ) * std::sin( degtorad * body.eclong );
    double bottom = std::cos( degtorad * body.eclong );

    body.rascen = clamp_circular( radtodeg * std::atan2( top, bottom ) );

    place_over_horizon( daynumber );
    refract();
}
