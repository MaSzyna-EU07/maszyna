/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <vector>
#include <glm/glm.hpp>

#include "editor/editorPhotoSnap.hpp"

// A track followed along the aerial photo from a point on its axis: step after step the axis is looked for where the way it ran and
// bent over the last metres leads, near there alone (editor/editorPhotoSnap). It goes straight on through the turnouts, over what hides
// the track (a turnout, a road, trees, a bridge) it's looked for further on at the same azimuth till it's caught again, and ends where it
// isn't, at a track laid already or at the edge of the photo. The points found are the clicks the line is traced through.
//
// The domain alone: the photo comes from the caller, a patch of it around each point asked for; no scene, no tracks; the plan in metres.
namespace photo_follow
{

// the photo around a point of the plan, Half metres every way; empty (no pixels) where there's none
using photo_source = std::function<photo_snap::raster(glm::dvec2 const &Centre, double Half)>;
// a track laid already, or a free end, at the point, the run going the way there: the run stops
using stop_test = std::function<bool(glm::dvec2 const &Point, glm::dvec2 const &Way)>;
// told how far the run is, m; false: given up
using progress = std::function<bool(double Along)>;

struct settings
{
	double rails{1.5};    // m between the axes of the two rails
	double step{5.0};     // m between the points the axis is looked for at
	double lateral{0.35}; // m the axis may lie off where it was led to at a step: a track alongside is never one
	double turn{3.0};     // degrees the way may turn off the one led to at a step
	double probe{10.0};   // m further on at the same azimuth it's looked for at once it isn't seen
	double gap{150.0};    // m the run goes on so before the track is given up
	double led{1500.0};   // m it goes on where a track alongside leads it, the track itself hidden by a train standing on it
	double back{60.0};    // m back the way and the bend of the track are taken over, to lead it on
	double free{12.0};    // m from the start the run doesn't stop at a track laid: it starts by one
	// the points handed to the tracer: one this many metres apart along a curve, along a straight that many
	double on_curves{20.0};
	double on_straights{50.0};
};

enum class end
{
	lost, // the track not seen any more, longer than the gap
	laid, // a track laid, or a free end, reached
	edge, // the edge of the photo
	closed, // back on the track it followed already: a loop
	stopped // given up by the caller
};

struct point
{
	glm::dvec2 position{0.0};
	glm::dvec2 direction{0.0, 1.0};
	double sigma{0.05}; // m the axis is known within there
	double along{0.0};  // m from the start
	bool guard_rails{false};
	bool led{false}; // not seen there: from the track alongside, at the spacing the two had before
};

struct result
{
	std::vector<point> found; // every point the axis was found at, from the start
	std::vector<point> clicks; // of them the ones the line is traced through: thinned, the last one always
	end ending{end::lost};
	double length{0.0};     // m from the start to the last point found
	glm::dvec2 stopped{0.0}; // where it stopped: the last point found
	int looked{0};          // the points the axis was looked for at
};

// the track followed from Start, a point of its axis, the way given
result follow(photo_source const &Photo, glm::dvec2 const &Start, glm::dvec2 const &Way, settings const &Settings, stop_test const &Stop = {}, progress const &Progress = {});

// the points kept for the tracer: one along a curve every on_curves metres, along a straight every on_straights, the first and the last
std::vector<point> thinned(std::vector<point> const &Found, settings const &Settings);

} // namespace photo_follow
