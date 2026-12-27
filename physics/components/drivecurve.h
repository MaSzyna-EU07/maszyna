/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the drive of asynchronous motors fed by inverters (ElectricInductionMotor): its definition from the .fiz and its state

#pragma once

#include <cmath>
#include <iterator>
#include <map>

// a figure of the drive by another one, given by points: in straight lines between them, level past the first and the last
class DriveCurve
{
  public:
	bool IsDefined() const { return false == points.empty(); }
	void Clear() { points.clear(); }
	// a point given again takes the place of the one before
	void Add(double const Argument, double const Value) { points.insert_or_assign(Argument, Value); }
	double At(double const Argument) const
	{
		if (points.empty())
		{
			return 0.0;
		}
		auto const upper{points.upper_bound(Argument)};
		if (upper == points.begin())
		{
			return upper->second;
		}
		auto const lower{std::prev(upper)};
		if (upper == points.end())
		{
			return lower->second;
		}
		return std::lerp(lower->second, upper->second, (Argument - lower->first) / (upper->first - lower->first));
	}

  private:
	std::map<double, double> points;
};
