/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

class TTrack;

namespace vehicle_dynamic
{

// the track a search along the tracks goes on to past the end of the given one, none where there is no track; the direction of
// the search (> 0: towards point 2 of the track) turns over where the next track is joined the other way round
TTrack const *NextTrack(TTrack const *track, int &direction);

// [m] the length of the track; of a crossroads, that of the way of the code Way through it, whichever one a vehicle drove last
double WayLength(TTrack const &Track, int Way);

// a walk along the tracks from the one a vehicle is on, track by track, the way the vehicle is to go: through a crossroads by the way
// it wishes for. it only looks: no way is picked, no switch or crossroads is set. off the crossroads of roads it's NextTrack()
class TrackWalk
{
public:
	// Way: on a crossroads, the code of the way the vehicle is on, its sign the direction (world/crossways.h); 0 on any other track
	TrackWalk(TTrack const *Track, int Direction, int Way);
	TTrack const *Track() const { return track; }
	int Direction() const { return direction; }
	int Way() const { return way; }
	double Length() const { return WayLength(*track, way); }
	// a crossroads lies behind, the track the walk started on among them
	bool Crossed() const { return crossed; }
	// goes on to the next track. Wish: the code of the way the vehicle wishes to take through the crossroads given to it, 0 if it
	// picked none; it's asked only at a crossroads. returns: false where there's no track
	template <typename Wish_> bool Next(Wish_ const &Wish)
	{
		auto const entry{Leave()};
		if (OnCrossroads())
		{
			GetOn(entry, Wish(*track));
		}
		return track != nullptr;
	}

private:
	bool OnCrossroads() const;
	int Leave(); // returns: the number of the end of the next track the walk gets to
	void GetOn(int Entry, int Wish);

	TTrack const *track;
	int direction;
	int way;
	bool crossed{false};
};

} // namespace vehicle_dynamic
