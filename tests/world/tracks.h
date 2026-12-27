#pragma once

#include "world/Track.h"

#include <memory>
#include <string>
#include <vector>

namespace test {

// whether a track is as large as its ends are away from its middle, for the tests which look for tracks in the region; without it all
// tracks are points
bool &measured_tracks();

// the end of a path a neighbour is joined to, as the scenery numbers them: the start, the end, the end of the second path of a switch
enum class PathEnd
{
	start = 0,
	end = 1,
	diverging = 3
};

// tracks made of what world/Track.h holds, with the paths of the game (world/Segment.cpp) but with nothing of the drawing, laid and
// joined by the test. what's asked of them goes to the journal
class Railway
{
  public:
	// a track without a path
	TTrack &add(std::string const &Name, TTrackType Type = tt_Normal);
	// a straight one and one along a bezier curve, by its four points
	TTrack &straight(std::string const &Name, glm::dvec3 const &From, glm::dvec3 const &To);
	TTrack &curve(std::string const &Name, std::array<glm::dvec3, 4> const &Points);
	// a switch from the Points, straight on to Straight, and off to Diverging
	TTrack &turnout(std::string const &Name, glm::dvec3 const &Points, glm::dvec3 const &Straight, glm::dvec3 const &Diverging);
	// crossroads of three or four Ends, the roads joined to them in the order of the ends in the table of the game
	TTrack &crossroads(std::string const &Name, std::vector<glm::dvec3> const &Ends);
	// joins the ends of two tracks, either way
	void join(TTrack &First, PathEnd Firstend, TTrack &Second, PathEnd Secondend) const;
	// joins the end of a road to the crossroads, at its End [0..3]
	void join_road(TTrack &Road, PathEnd Roadend, TTrack &Crossroads, int End) const;
	// a section which counts the axles on the track
	void isolate(TTrack &Track, std::string const &Section);
	std::vector<std::unique_ptr<TTrack>> const &tracks() const { return m_tracks; }

  private:
	void join_end(TTrack &Track, PathEnd End, TTrack *Neighbour, PathEnd Neighbourend) const;

	std::vector<std::unique_ptr<TTrack>> m_tracks;
	std::vector<std::unique_ptr<TIsolated>> m_sections;
};

// sets the switch, without a word in the journal
void set_switch(TTrack &Switch, int Path);
std::string name_of(TTrack const *Track);

} // namespace test
