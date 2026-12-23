/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/powerlesssection.h"

namespace powerless_section {

namespace {

// [s] what it takes to wind the controller back, and to bring the pantographs down
double constexpr shutOffTime { 5.0 };
double constexpr loweringTime { 12.0 };
// [km/h] a slower train shuts off once its pantograph is on the section: it needs its speed to run through it, and one standing before
// it, or with only its head on it, has to start
double constexpr leastSpeed { 20.0 };

} // namespace

Running AskedBy( float const Overhead ) {

	if( Overhead < 0.f ) { return Running::usual; }
	return Overhead > 0.f ? Running::lowered : Running::coasting;
}

Running Before( Running const Section, double const Distance, double const Speed ) {

	if( Section == Running::usual || Speed < leastSpeed ) { return Running::usual; }
	auto const timeleft { Distance / ( Speed / 3.6 ) };
	if( Section == Running::lowered && timeleft < loweringTime ) { return Running::lowered; }
	return timeleft < shutOffTime ? Running::coasting : Running::usual;
}

} // namespace powerless_section
