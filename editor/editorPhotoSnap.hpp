/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <optional>
#include <vector>
#include <glm/glm.hpp>

// The axis of a track seen on the aerial photo, for the cursor of the lay tool tracing it: the point given snaps onto the middle
// between the two rails of the track nearest to it on the photo.
//
// The photo is read across the track: the grey of a strip of it averaged along the track over some metres, which smooths the sleepers,
// the noise and the stones of the ballast away and leaves what runs along it, the rails among it. Seen from above, the two rails are
// two thin lines, lighter or darker than what's beside them, a rail spacing apart: the response to a ridge (or a furrow) of the
// averaged grey at half the rail spacing on either side of a point, the same both sides, tells the axis of a track there; a platform
// edge, a road or a field boundary makes a ridge on one side alone. The way the track runs is the one the averaged grey is the
// sharpest along, looked for around the way the line runs, or all round for its first point.
//
// The domain alone: no photo tiles, no scene; the plan in metres.
namespace photo_snap
{

// the grey of a patch of the photo, rows and columns along the plan: the value at (column, row) is the grey at origin + (column,
// row) * step, in the world (x, z). NaN where the photo has nothing
struct raster
{
	glm::dvec2 origin{0.0};
	double step{0.25}; // m a pixel
	int width{0};
	int height{0};
	std::vector<float> values;
	// bilinear between the pixels; false outside or where a pixel around it has nothing
	bool sample(glm::dvec2 const &Point, float &Grey) const;
	float &at(int const Column, int const Row) { return values[static_cast<std::size_t>(Row) * width + Column]; }
};

struct settings
{
	double rails{1.5};  // m between the axes of the two rails: 1.5 for the standard gauge (1435 mm and the head of the rail)
	double reach{2.5};  // m from the cursor the axis is looked for within
	// the way the line goes there, as the line traced runs to the cursor: the track is looked for running about so. None: all round
	std::optional<glm::dvec2> heading;
	double spread{12.0}; // degrees either side of the heading the track is looked for
	double strength{4.0}; // how far the response stands above the rest of the strip read across, in the spread of it, at least
	bool quick{false}; // the clear axes alone: for a search over many places
	double near_by{1.5}; // m, of two axes the nearer one is taken, the farther counting less by this: small where it's known where to look
};

struct result
{
	bool found{false};
	glm::dvec2 point{0.0};          // on the axis, square to the cursor
	glm::dvec2 direction{0.0, 1.0}; // the way the track runs there, a unit vector, the one nearer the heading
	double offset{0.0};             // m from the cursor to the axis
	double strength{0.0};           // how far the response stands above the rest of the strip, in the spread of it
	double sigma{0.0};              // m the axis is known within, one sigma
	bool sleepers{false};           // their rhythm seen under the track, on the 4K photo alone
	bool guard_rails{false};        // two more rails between the two, as on a bridge
	// why none: no photo there, nothing standing out, two tracks alike either side of the cursor
	enum class miss
	{
		none,
		no_photo,
		nothing,
		ambiguous
	};
	miss why{miss::none};
};

// the axis of the track nearest the cursor on the photo, within the reach
result find_axis(raster const &Photo, glm::dvec2 const &Cursor, settings const &Settings);

// --- the parts, open to the tests ---

// the grey averaged along a strip of the photo, read across it: Across m apart from -Half to Half, square to Direction, each the
// average along it over Length m either side of the line through Through + the offset (Along m apart). NaN where the photo leaves
// out too much of the strip
std::vector<double> profile(raster const &Photo, glm::dvec2 const &Through, glm::dvec2 const &Direction, double Half, double Across, double Length, double Along);

// the response of a profile (Across m apart) to two rails Rails apart, at each point of it: lines lighter (Lines 1) or darker (-1)
// than beside them, or either (0), alike on both sides; smoothed over Smooth m
std::vector<double> response(std::vector<double> const &Profile, double Across, double Rails, double Smooth, int Lines = 0);

} // namespace photo_snap
