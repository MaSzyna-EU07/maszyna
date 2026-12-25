/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the arms of a pantograph: the angles and the height of the strip they give, shared with the unit tests

#include "stdafx.h"
#include "vehicle/DynObj.h"

#include <cmath>
#include <numbers>

void TAnimPant::SetLowerArm(double const Angle)
{
	if (Angle + fAngleU < std::numbers::pi)
	{ // o ile nie został osiągnięty kąt maksymalny
		fAngleL = Angle; // zmieniony kąt
		// wyliczyć kąt górnego ramienia z wzoru (a)cosinusowego
		//=acos((b*cos()+c)/a)
		fAngleU = acos((fLenL1 * cos(Angle) + fHoriz) / fLenU1); // górne ramię
		// wyliczyć aktualną wysokość z wzoru sinusowego
		// h=a*sin()+b*sin()
		PantWys = fLenL1 * sin(Angle) + fLenU1 * sin(fAngleU) + fHeight;
	}
}

double TAnimPant::RestHeight() const
{
	return fLenL1 * sin(fAngleL0) + fLenU1 * sin(fAngleU0) + fHeight;
}

void TAnimPant::ReachWire()
{
	// the steps of TDynamicObject::updatePantographMotion() without the limit of the speed of the arms: up by about the derivative of
	// the angle by the height, down by less
	for (int step = 0; step < 50; ++step)
	{
		auto const difference{PantTraction - PantWys};
		if (std::abs(difference) <= 0.001)
		{
			return;
		}
		auto const angle{fAngleL + (difference > 0.0 ? 0.55 : 0.4) * difference};
		if (angle + fAngleU >= std::numbers::pi)
		{
			// as far as the arms open
			return;
		}
		SetLowerArm(angle);
	}
}
