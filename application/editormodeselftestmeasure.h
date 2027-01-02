/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorInfra.hpp"
#include "editor/editorTrack.hpp"

#include <functional>
#include <limits>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class sweep_node;
class TTrack;

// what the self-test commands of the tracks measure on the scenery before they write it to the log
namespace editor_selftest
{

// a stretch along a sweep: where the edge of its model comes nearest to the axis
struct SweepStretch
{
	double edge{std::numeric_limits<double>::max()};
	std::vector<std::pair<double, double>> points; // lateral, height over the axis

	// the height of the highest point next to the edge
	double top() const;
};

// the stretches of Step metres the model of the sweep has points in, by their number
std::map<int, SweepStretch> sweepStretches(sweep_node const &Sweep, double Step);
// the lowest and the highest point over the rail head in each 0.1 m across the sweep, within a metre from Station
std::map<int, std::pair<double, double>> sweepColumns(sweep_node const &Sweep, double Station);

// the plain track nearest to the point, nullptr: the scenery has none
TTrack *nearestPlainTrack(glm::dvec3 const &Point);
// the first plain track which lies over an element of an alignment of this kind
TTrack *trackOverKind(std::string_view Kind);

// an end of a path at a joint
struct PathEnd
{
	TTrack *track;
	std::size_t path;
	bool last;
	glm::dvec3 position;
	double roll; // along the direction leaving the joint
};

std::vector<PathEnd> pathEndsNear(glm::dvec3 const &Point, double Radius);
// writes the joints where the cant of the paths doesn't match. returns: all the joints, and those of them
std::pair<std::size_t, std::size_t> checkRolls(std::vector<PathEnd> const &Ends);

// the end of another track nearest to an end of a track: how far, and how much higher
struct OtherEnd
{
	double distance{std::numeric_limits<double>::max()};
	double rise{0.0};
};

OtherEnd nearestOtherEnd(TTrack const *Own, glm::dvec3 const &Position);

// writes the paths of the track with an end within Radius from the point
void logPathsNear(TTrack const &Track, glm::dvec3 const &Point, double Radius);
// writes the ends and the radius of each track of the chain
void logCurveTracks(editor_track::chain const &Chain);

// how the objects made of one template or model stand by the tracks
struct TemplateUse
{
	std::string kind;
	std::string group;
	std::vector<double> offsets;
	std::vector<double> heights;
	std::vector<double> turns;
};

// the file of the template or the model bound, Missing: for an object without a model; the kind of any other object
std::string boundFile(infra::binding const &Binding, std::string_view Missing);
void addUse(std::map<std::string, TemplateUse, std::less<>> &Uses, infra::binding const &Binding);

// the tracks changed together and how they were before
struct MovedTracks
{
	std::vector<TTrack *> tracks;
	std::vector<std::pair<TTrack *, editor_track::state>> before;
};

// moves the track with the ends of its neighbours joined to it; the caller commits the change
MovedTracks moveWithNeighbours(TTrack &Track, glm::dvec3 const &Offset);

} // namespace editor_selftest
