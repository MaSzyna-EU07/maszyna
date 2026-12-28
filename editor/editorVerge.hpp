/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the verge of a line: what lies beside its track bed (the dirty shoulder, the grass, the bushes), laid out in zones side by side
// from the edge of the bed outwards. This is the geometry of it: how much of each zone there is at a place, and where the models of
// a zone stand. Nothing here knows of the editor or the scene, so it's tested on its own (tests/unit/test_verge.cpp).
// Everything is worked out for a place by itself, from its coordinates: a strip done piece by piece comes out as done at once, and
// a change in one place leaves the others as they were

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorTrackBed.hpp"

namespace verge
{

// a zone of the verge; the first one starts at the edge of the track bed, each next one where the one before it ends
struct Zone
{
	double width{2.0}; // m
	// the outer border of the zone, shared with the next one (of the last zone: with the ground around)
	double feather{0.5}; // m the transition takes, half of it each side of the border
	double noise{0.0}; // m the border wanders in and out by at most
	double noiseScale{4.0}; // m, about how long its waves are
	// the clumps of the plants
	double clumps{0.0}; // 0: the plants grow evenly, 1: down to nothing between the clumps
	double clumpScale{3.0}; // m, about how large they are
	// the models
	double density{0.0}; // models a 100 m², 0: none
	double spacing{1.0}; // m between two of them at least
	bool operator==(Zone const &) const = default;
};

// the part of the line the strip runs along, and the sides of it
struct Section
{
	// m along the axis; a strip from 0 (or less) or to the length of the axis (or more) reaches the very end of it
	double from{0.0};
	double to{0.0};
	std::array<bool, 2> sides{true, true}; // the right and the left, looking the way the axis runs
	double across{40.0}; // m from the axis at most, so the strip doesn't follow a track which leaves the line
};

// where a place lies by the line
struct Spot
{
	double outside{0.0}; // m from the edge of the nearest track bed
	double station{0.0}; // m along the axis
	int side{0}; // 0 right, 1 left
};

// a model of a zone
struct Plant
{
	// the plant is told from the others by these: the same place of the same strip gives the same ones, whatever else changes
	std::int64_t cellX{0};
	std::int64_t cellZ{0};
	int candidate{0};
	std::size_t zone{0};
	glm::dvec2 at{0.0}; // x, z
	// drawn for the plant, 0 to 1: which of the models it is, its turn and its size
	double pick{0.0};
	double turn{0.0};
	double size{0.0};
};

// how far a place is to be painted with the texture of the zone, 0 to 1, when the zones are painted one after another, each over the
// ones before: every zone ends up with its share, and the ground keeps the share of the zones not painted
double PaintAmount(std::vector<double> const &shares, std::vector<bool> const &painted, std::size_t zone);
// the most models a 100 m² which can stand Spacing apart, placed at random
double MostDensity(double spacing);

// the place on the axis Station m along it, within its ends
glm::dvec2 PointAt(track_bed::Axis const &axis, double station);
// m along the axis to the point of it nearest to the place
double StationOf(track_bed::Axis const &axis, glm::dvec2 const &place);

// what has to stay in sight of a train coming up to a signal
struct Sight
{
	glm::dvec2 signal{0.0}; // x, z
	std::vector<glm::dvec2> eyes; // where the driver looks at it from, along the track
};
// how far ahead a signal is to be seen, m, by its kind as the templates of the signals name it. The least of WTB-E10, § 9 item 2
// (Technical guidelines for signalling installations of PKP), for trains up to 80 km/h, and up to 120 km/h at an entry signal
double SightWanted(std::string_view kind);
// whether something at the place, as wide as Room each way, comes in between
bool InSight(std::vector<Sight> const &sights, glm::dvec2 const &place, double room);

class Strip
{
  public:
	// line: the axis the strip is measured along, between the tracks of a double-track line; its half widths don't count.
	// beds: the track beds the zones start from, those of the line and of the other tracks near it; none where a track runs
	// over a bridge, so nothing is laid under it. seed: of the places of the models
	Strip(track_bed::Axis const &line, std::vector<track_bed::Axis> const &beds, Section const &section, std::vector<Zone> zones, std::uint32_t seed);

	// where the place lies by the line; none where the strip doesn't reach: on a track bed, past the end of the section, on a side
	// not wanted, farther out than its zones or too far from the axis
	std::optional<Spot> At(glm::dvec2 const &place) const;
	// the share of the ground each zone has at the place, by the order of the zones: 0 to 1, together 1 at most. Empty where the
	// strip doesn't reach
	std::vector<double> Shares(glm::dvec2 const &place) const;
	// how thick the plants of the zone grow at the place, 0 to 1: its share there, thinned out between the clumps
	double Growth(std::size_t zone, glm::dvec2 const &place) const;
	// the same with the shares at the place known already
	double Growth(std::size_t zone, glm::dvec2 const &place, std::vector<double> const &shares) const;
	// the models within the rectangle (x, z; its low edges belong to it, the high ones don't), those of one zone no nearer each
	// other than its spacing
	std::vector<Plant> Plants(glm::dvec2 const &low, glm::dvec2 const &high) const;
	// m from the edge of a track bed, the farthest the strip reaches
	double Reach() const { return m_reach; }

  private:
	struct Segment
	{
		glm::dvec2 from{0.0};
		glm::dvec2 to{0.0};
		double halfFrom{0.0}; // the half width of the bed at its ends
		double halfTo{0.0};
		double station{0.0}; // of its start, along its axis
		double length{0.0};
		bool measure{false}; // of the axis the strip is measured along, else of a track bed
		bool first{false}; // of its axis
		bool last{false};
	};
	struct Candidate
	{
		glm::dvec2 at{0.0};
		double rank{1.0}; // drawn for it: it stands where the share of the places taken is over it, unless a lower one is too near
	};

	void findBounds(track_bed::Axis const &line);
	void add(track_bed::Axis const &axis, bool measure);
	std::uint64_t draw(std::size_t zone, std::int64_t x, std::int64_t z, int number) const;
	Candidate candidateOf(std::size_t zone, std::int64_t x, std::int64_t z, int number) const;
	bool grows(std::size_t zone, Candidate const &candidate) const;
	bool crowded(std::size_t zone, std::int64_t x, std::int64_t z, int number, Candidate const &candidate) const;
	void plantCell(std::size_t zone, std::int64_t x, std::int64_t z, std::vector<Plant> &out) const;

	Section m_section;
	std::vector<Zone> m_zones;
	std::vector<double> m_borders; // m from the edge of the bed, the outer border of each zone
	std::vector<double> m_taken; // of each zone: the share of its candidates which stand where it grows fully, before the spacing
	std::uint32_t m_seed;
	double m_reach{0.0};
	double m_length{0.0}; // of the axis
	// the rectangle the strip lies in, by the part of the axis the section takes
	glm::dvec2 m_low{0.0};
	glm::dvec2 m_high{0.0};
	std::vector<Segment> m_segments;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> m_cells; // the segments which reach into a square
};

} // namespace verge
