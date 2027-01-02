/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/timebrakevalve.h"

#include <algorithm>

double time_brake_valve::HandlePosition(double const askedPressure, double const pressure, double const cylinderPressure, double const step) {

	if (askedPressure - pressure > pressureTolerance) {
		return fillPosition;
	}
	if (askedPressure <= pressureTolerance || std::min(pressure, cylinderPressure) - askedPressure > step) {
		return releasePosition;
	}
	return lapPosition;
}

double time_brake_valve::HandOverPosition(double const askedPressure, double const pressure) {

	if (askedPressure > pressureTolerance && pressure > pressureTolerance) {
		return lapPosition;
	}
	return releasePosition;
}

double time_brake_valve::TakeOverPosition(double const handlePosition, double const pressure, double const maxPressure) {

	if (handlePosition <= 0.5 || maxPressure <= 0.0) {
		return releasePosition;
	}
	return std::clamp(pressure / maxPressure, releasePosition, fillPosition);
}
