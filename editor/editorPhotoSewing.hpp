/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorPhotoSearch.hpp"

#include <optional>
#include <set>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

// The tracks of a whole line found on the aerial photo square by square: each square is searched with a margin around it, so a track over
// the border of two is found in both, in the same place, and the two parts are sewn into one. The squares to search go on from where the
// tracks leave the ones done, so the search keeps to the railway and takes no photo without tracks.
//
// The domain alone: what finds the tracks of a square is the caller's. Positions in the plan of the scenery, in metres.
namespace photo_line_search
{

using square = std::pair<int, int>; // its column and its row

struct grid
{
	double side{1024.0}; // m, of a square
	double margin{160.0}; // m around it, searched too: a turnout by the border is seen whole

	square at(glm::dvec2 const &Point) const;
	photo_search::area core(square const &Square) const;
	photo_search::area searched(square const &Square) const;
};

class sewing
{
  public:
	explicit sewing(grid const &Grid) : m_grid{Grid} {}
	// what was found in the square and the margin around it: of the tracks what lies in the square itself, sewn to the tracks of the squares
	// done before it; the turnouts whose branch begins in it, and its slips
	void add(square const &Square, photo_lay::found const &Found);
	// the squares to search next: beside the ones done, where a track goes on over the border
	std::vector<square> next() const;
	// where the tracks of the squares done run into this one
	std::vector<photo_auto::seed> seeds(square const &Square) const;
	std::set<square> const &done() const { return m_done; }
	// all of it so far; the tracks sewn whole
	photo_lay::found result() const;

  private:
	// a part of a track within one square, and what its ends are sewn to: the part, and whether its last point
	struct part
	{
		photo_auto::track track;
		square home;
		std::optional<std::pair<int, bool>> before; // at its first point
		std::optional<std::pair<int, bool>> after; // at its last one
		bool cut_first{false}; // at the border, the track going on over it
		bool cut_last{false};
	};
	grid m_grid;
	std::vector<part> m_parts;
	std::vector<photo_auto::turnout> m_turnouts; // of the parts
	std::vector<photo_auto::slip> m_slips;
	std::set<square> m_done;

	std::vector<int> keep(square const &Square, photo_auto::track const &Track);
	// of the parts of each track kept, the one of that track the point lies on; -1 where the track is there in a square beside alone
	int part_at(std::vector<std::vector<int>> const &Parts, int Track, glm::dvec2 const &Point) const;
	void add_turnout(square const &Square, photo_auto::turnout Turnout, std::vector<std::vector<int>> const &Parts);
	void add_slip(square const &Square, photo_auto::slip Slip, std::vector<std::vector<int>> const &Parts);
	void sew(int Part, bool Last);
	void sew_ends(int Part);
	std::optional<std::pair<int, bool>> &sewn(int const Part, bool const Last) { return Last ? m_parts[Part].after : m_parts[Part].before; }
	photo_follow::point const &end_of(int Part, bool Last) const;
	// the square the track goes on into over the border it's cut at there
	std::optional<square> beyond(int Part, bool Last) const;
	// the part a track sewn begins with, told by any of its parts, and whether it's gone along the other way about
	std::pair<int, bool> first_of(int Part) const;
	// the track sewn of the parts from the first one on, that number put to the places of each
	photo_auto::track sewn_from(std::pair<int, bool> const &First, int Number, std::vector<std::pair<int, bool>> &Places) const;
};

// the turnouts and the slips of a square which can't be laid, put to the ones of the squares done before it: one by the border is seen from
// both sides of it and told once
void tell_once(std::vector<photo_lay::left_out> &Told, std::vector<photo_lay::left_out> const &Found);

} // namespace photo_line_search
