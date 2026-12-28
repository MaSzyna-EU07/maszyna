/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/glassinsects.h"
#include "rendering/common/wiperrubber.h"

#include "gl/ubo.h"

#include <algorithm>
#include <cmath>

class TDynamicObject;

namespace gfx
{

class windscreen_water;

// the rain the glasses of the vehicle meet (mat_rain_windscreen): counted in seconds of the heaviest rain standing still, more at
// speed (the glass runs into it). the glass fills with it up to as many drops as it gets (a lighter rain only fills it more slowly)
// while it rains, and is clear at once when it doesn't (the rain stopped, or the glass holds snow)
class GlassRain
{
  public:
	static constexpr double fillRate{0.3};  // per second of the heaviest rain: 95% full in 10 s (20 s at cloud cover 1.5)
	static constexpr double fillSpeed{1.5}; // at 100 km/h and more the glass meets x (1 + fillSpeed) as much rain

	// Step seconds of the rain or the snow of Intensity (0..1) at Speed m/s. Rains: it's rain that falls
	void Fall(double const Step, float const Intensity, double const Speed, bool const Rains)
	{
		auto const speed{std::min(std::abs(Speed) * 3.6 / 100.0, 1.0)};
		auto const meets{static_cast<double>(Intensity) * (1.0 + fillSpeed * speed)};
		met += Step * meets;
		if ((Intensity > 0.f) && Rains)
		{
			wet += (1.0 - wet) * (1.0 - std::exp(-fillRate * Step * meets));
		}
		else
		{
			wet = 0.0;
		}
	}
	// the rain met so far, and how wet the glass is (0..1)
	double Met() const
	{
		return met;
	}
	double Wet() const
	{
		return wet;
	}

  private:
	double met{0.0};
	double wet{0.0};
};

// the weather on the glasses of the vehicle for the scene block of a frame: the rain and the snow, the insects, and what the blades
// of its wipers left of them
class GlassWeather
{
  public:
	// for the time of the scene block (scene_ubs::time). Water: the water of the glasses, which bakes the masks anew once they
	// changed; Cellsvalid: its cells of the rain are worked out in this frame, the glasses read them only then
	void Update(gl::scene_ubs &Scene, windscreen_water &Water, bool Cellsvalid);

	double Wet() const
	{
		return rain.Wet();
	}

	wiper_rubber::Masks masks; // the masks of the wipers of the glasses of the cab from the rubbers of the blades

  private:
	// the vehicle whose wipers the timers of the blades in the scene block (wiper_timer_out / wiper_timer_return) follow
	TDynamicObject const *vehicle{nullptr};
	GlassInsects insects; // which its glasses met, and the memory of the blades of each of its cabs
	GlassRain rain;
	double time{-1.0}; // of the frame the glass last met the insects and the rain in
};

} // namespace gfx
