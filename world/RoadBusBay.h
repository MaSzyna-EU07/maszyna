/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// bays for the buses to stop in, beside the lanes of a road: the edge of the surface is led away from the lanes, runs along
// them and comes back, and what lies along that edge (a kerb, a sidewalk, a shoulder, a bank) goes with it. a safety barrier is broken along the bay.
// a bay belongs to the piece the middle of it is at. it can be longer than what's left of that piece on either side: the pieces
// next to it are widened as well, which is found out when their shapes are made, so there's nothing to keep in step.
// scenery entry, among the properties of a road:
// busbay <side>:<at>:<start>:<length>:<end>:<depth>:<gap>:<shelter>[:nostop]
// side: left, right (facing along the axis), at: m along the axis to the middle of the part the buses stop at,
// length: of that part, start, end: m the edge takes to get there and back, in the order of the axis,
// depth: m the edge is led away by, gap: m from the edge of the bay to the middle of the shelter,
// shelter: name of the model node of the shelter, none without one. the shelter is an ordinary model of the scenery.
// nostop: the buses pass the bay by; without it they stop in it, where it has the room (see ways()).
// it's a single token past the keyword, so a release which doesn't know it reads on in step
namespace road_busbay
{

enum class side
{
	left,
	right
};

struct entry
{
	side where{side::right};
	float at{0.f};
	float start{24.f};
	float length{20.f};
	float end{12.f};
	float depth{3.f};
	float gap{2.5f};
	std::string shelter{"none"};
	bool stops{true}; // the buses stop in it

	bool operator==(entry const &Other) const = default;
};

constexpr float longest_taper{60.f};
constexpr float longest_stop{100.f};
constexpr float deepest{10.f};
constexpr double junction_clearance{15.0}; // the least there is between a junction and the nearest end of a bay
constexpr double reach{longest_taper + 0.5 * longest_stop}; // the furthest a bay gets past the piece it belongs to

// a bay as it lies along a piece of a road, not necessarily the one it belongs to: distances from the start of the axis of that
// piece, below 0 or over its length where the bay lies past its ends
struct span
{
	bool onleft{false};
	double from{0.0};
	double start{0.0};
	double length{0.0};
	double end{0.0};
	double depth{0.0};

	double to() const
	{
		return from + start + length + end;
	}
};

// reads an entry from the text it's kept as in a scenery. returns: false if it isn't one
bool parse(std::string_view Text, entry &Entry);
// the text an entry is kept as
std::string format(entry const &Entry);
// brings the bays of a piece to the form they're kept in: within their limits, with their middles on the piece.
// Length: of the axis, 0 if it isn't known
void normalize(std::vector<entry> &Entries, double const Length);
// the bays which belong to a part of a piece, between two distances from the start of its axis
std::vector<entry> part(std::vector<entry> const &Entries, double const Length, double const From, double const To);
// the same bays for the axis laid out the other way
std::vector<entry> flipped(std::vector<entry> const &Entries, double const Length);
// the bays of two pieces made one, the second going on from the end of the first. Length: of the axis of the two together
std::vector<entry> joined(std::vector<entry> const &First, double const Firstlength, std::vector<entry> const &Second, double const Length);

// the bay along the piece it belongs to
span placed(entry const &Entry);
// the same bay along another piece. a place s metres from the start of the one is s + Shift metres from the start of the other,
// or Shift - s metres where that one is laid out the other way (Turned)
span moved(span const &Span, double const Shift, bool const Turned);
// how far the edge of the surface is led away from the lanes at a distance from the start of the axis
double push(std::vector<span> const &Spans, bool const Onleft, double const Station);
// adds the distances between From and To the edges of the surface bend at, and puts the lot in order
void add_bends(std::vector<double> &Stations, std::vector<span> const &Spans, double const From, double const To);

// the Shift for moved() of a piece the road goes on to. Forward: past the end of the axis of the piece the bay belongs to, or past
// its start; Edge: how far along that axis the road has been followed, Length: of the next piece, Turned: laid out the other way
double shift_past(bool const Forward, double const Edge, double const Length, bool const Turned);
// a piece of a road a bay of another piece reaches over, with the Shift and Turned moved() takes
template <class Piece_> struct place
{
	Piece_ const *piece{nullptr};
	double shift{0.0};
	bool turned{false};
};
// the piece a road goes on to from an end of another, nullptr where the road ends
template <class Piece_> struct next_piece
{
	Piece_ const *piece{nullptr};
	bool atend{false}; // joined by the end of its axis
	double length{0.0};
};
// follows the road past an end of a piece for as long as a bay lying Excess metres past that end goes on.
// Length: of the piece of the bay, Forward: past the end of its axis, or past its start, Excess: receives what's left of it where the
// road ends, Places: receives the pieces, Next: gives the next_piece past an end (true: of the axis) of a piece
template <class Piece_, class Next_> void follow(Piece_ const &Own, double const Length, bool const Forward, double &Excess, std::vector<place<Piece_>> &Places, Next_ const &Next)
{
	auto const *at{&Own};
	auto atend{Forward};
	auto edge{Forward ? Length : 0.0}; // how far along the piece of the bay the road has been followed
	while (Excess > 0.0)
	{
		next_piece<Piece_> const next{Next(*at, atend)};
		auto const been = [&next](place<Piece_> const &Place) { return Place.piece == next.piece; };
		if (next.piece == nullptr || next.piece == &Own || std::ranges::any_of(Places, been))
			return;
		auto const turned{next.atend == Forward};
		Places.push_back({next.piece, shift_past(Forward, edge, next.length, turned), turned});
		edge += (Forward ? next.length : -next.length);
		Excess -= next.length;
		at = next.piece;
		atend = (false == next.atend);
	}
}
// the way of the buses through a bay which lies on its piece whole, with the lane it leaves and comes back to
struct way
{
	std::size_t bay{0}; // its place on the list of the bays of the piece
	std::size_t lane{0};
	bool along{true}; // the lane goes along the axis
	bool onleft{false};
	double depth{0.0};
	// distances from the start of the axis, in the order the traffic gets there: where the way leaves the lane, where it's in the
	// bay, where it leaves the bay and where it's back in the lane
	std::array<double, 4> stations{};

	bool operator==(way const &Other) const = default;
};
// how short and shallow a bay can be for the buses to drive into it: the ways in and out, the part they stop at and the depth
constexpr double shortest_drive{10.0};
constexpr double shortest_stand{10.0};
constexpr double shallowest_stand{2.5};
constexpr double lane_left{1.0}; // of the lane before a way and past it
constexpr double lane_between{20.0}; // of the lane between two ways: a bus coming out of a bay can stop there, ahead of the next one which is taken
// the ways through the bays of a piece, by the lanes and in the order of the traffic of each. there's none through a bay which is
// too small, reaches past an end of the piece or is too close to the bay before it. Lanes: how many the piece has, Backward: how many
// of these go against the axis, Length: of the axis
std::vector<way> ways(std::vector<entry> const &Entries, std::size_t const Lanes, int const Backward, double const Length);

// parts of a piece the line along an edge of its surface is painted on: all of it, but for the gaps between the dashes along the bays
std::vector<std::pair<double, double>> line_parts(std::vector<span> const &Spans, bool const Onleft, double const Length);
// parts of a range of a piece with no bay on that side of it
std::vector<std::pair<double, double>> clear_parts(std::vector<span> const &Spans, bool const Onleft, std::pair<double, double> const &Range);
// how much of a range is clear of the bays on that side, from its start to the first bay, or from its end back (Fromend). all of it without one
double first_clear(std::vector<span> const &Spans, bool const Onleft, std::pair<double, double> const &Range, bool const Fromend);
// true if the bay lies over one of the others on its side
bool overlaps(std::vector<span> const &Spans, span const &Span);
// where the middle of a new bay can be tried along a piece: in the middle of it, then right past and right before each of the others,
// then every few metres of it
std::vector<float> places(entry const &Entry, std::vector<span> const &Spans, double const Length);
// the bay made short enough for the buses to stop in it on a piece of specified length; the same bay where it is, or where it can't be
entry shortened(entry const &Entry, double const Length);
// where the middle of the bay has to be for all of it to lie on the piece with a bit of the lane past each end; where it is if it's too long
float kept_inside(entry const &Entry, double const Length);

} // namespace road_busbay
