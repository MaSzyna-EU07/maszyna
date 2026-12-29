#include "stdafx.h"
#include "doctest.h"
#include "vehicle/snowahead.h"

#include <algorithm>

// the snow an axle runs into (vehicle/snowahead.h), on a track which one passage clears as TTrack::snow_cleared() does it (without
// the end of a passage, after 30 s with no wheels)

namespace {

struct Track {
	double length{100.0};
	double snow{0.2};
	double from{1.0};
	double to{0.0};

	double At(double const Distance) const
	{
		return ((from <= to) && (Distance >= from) && (Distance <= to)) ? 0.0 : snow;
	}
	void Clear(double const Distance)
	{
		auto const begun{from <= to};
		from = begun ? std::min(from, Distance) : Distance;
		to = begun ? std::max(to, Distance) : Distance;
	}
	double Meet(snow_ahead::Axle &Axle, double const Distance) const
	{
		return Axle.Meet(this, Distance, length, [this](double const Place) { return At(Place); });
	}
};

} // namespace

TEST_CASE("snow ahead: the leading axle meets the snow in every frame, whichever way it goes")
{
	// 72 km/h at 60 frames a second, and a crawl of a millimetre a frame
	for (auto const step : {20.0 / 60.0, 0.001})
	{
		for (auto const way : {1, -1})
		{
			CAPTURE(step);
			CAPTURE(way);
			Track track;
			snow_ahead::Axle axle;
			auto const start{way > 0 ? 1.0 : track.length - 1.0};
			auto least{track.snow};
			for (int frame = 0; frame < 300; ++frame)
			{
				auto const place{start + way * step * frame};
				least = std::min(least, track.Meet(axle, place));
				track.Clear(place);
			}
			CHECK(least == track.snow);
		}
	}
}

TEST_CASE("snow ahead: the axles behind meet none, up to the end of the track")
{
	Track track;
	track.length = 99.8;
	snow_ahead::Axle leading;
	snow_ahead::Axle following;
	auto most{0.0};
	// 14.3 m behind, at 40 m/s and 20 frames a second: the leading one comes to the track and leaves it 1.9 m from its ends
	for (int frame = 0; frame < 60; ++frame)
	{
		auto const place{1.9 + frame * 2.0};
		if (place <= track.length)
		{
			track.Meet(leading, place);
			track.Clear(place);
		}
		if (auto const behind{place - 14.3}; (behind >= 0.0) && (behind <= track.length))
		{
			most = std::max(most, track.Meet(following, behind));
			track.Clear(behind);
		}
	}
	CHECK(most == 0.0);
}

TEST_CASE("snow ahead: standing on a track it just came to, the snow of either side")
{
	Track track;
	snow_ahead::Axle axle;
	track.from = 40.0;
	track.to = 50.0;
	CHECK(track.Meet(axle, 50.0) == track.snow);
	CHECK(track.Meet(axle, 50.0) == track.snow);
	// it goes back over what was cleared
	CHECK(track.Meet(axle, 49.0) == 0.0);
	// and stands there facing the same way
	CHECK(track.Meet(axle, 49.0) == 0.0);
	// and forward again
	CHECK(track.Meet(axle, 49.5) == track.snow);
}

TEST_CASE("snow ahead: from track to track the snow goes on, off them there is none")
{
	Track first;
	Track second;
	second.snow = 0.3;
	Track piece;
	piece.length = 1.0;
	snow_ahead::Axle axle;
	first.Meet(axle, 90.0);
	CHECK(first.Meet(axle, 99.5) == first.snow);
	// a track too short to read anything on
	CHECK(piece.Meet(axle, 0.5) == first.snow);
	CHECK(second.Meet(axle, 0.2) == first.snow);
	CHECK(second.Meet(axle, 0.9) == second.snow);
	axle.Clear();
	CHECK(axle.Snow() == 0.0);
}
