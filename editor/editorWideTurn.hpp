/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>
#include <vector>
#include "editor/editorAlignment.hpp"

// a design while it's being changed, in the view or in the panel

namespace alignment
{

// the vertices of the curve between the straights of the design, where they lie: Whole itself, or the two halves of a wide turn, as large as
// fits between them
std::vector<vertex> turn_vertices(design const &Between, vertex const &Whole, double const Turn);

// a turn of about a half circle or more has no single vertex: it's laid with two, the halves of one curve. Whether the design is such a turn
// is told by its history, two curves of their own may look the same, so it's kept here and nowhere else
class wide_turn
{
  public:
	// another design taken in place of the one before
	void reset() { halves = false; }
	// a curve read from the paths turning by Turn, the line it's on Length m long: halved where it's wide; false where it stays as it is
	bool take(design &Design, double const Turn, double const Length);
	// a design read or kept whose two curves go over into one another
	void recognise(design const &Design, result const &Result);
	bool joined(design const &Design) const;
	// before the design is computed: a turn no single vertex lays gets two, the halves of one follow one another
	void settle(design &Design);
	// what was changed of one half goes for the other one
	void follow(design &Design, int const Half) const;
	// one of the vertices dragged to the point from where the drag found them: the turn slides as a whole. Filling: the arc goes on filling
	// the room between the straights
	void slide(design &Design, design const &From, bool const Atend, glm::dvec2 const &Point, bool const Filling) const;

  private:
	bool halves{false};
};

// the last design which could be laid, to go back to from one which can't
class last_laid
{
  public:
	void reset() { *this = {}; }
	void keep(design const &Design, result const &Result);
	bool kept() const { return laid.has_value(); }
	// the design put back; false where none was laid before
	bool restore(design &Design);
	// the change made last was taken back
	bool restored() const { return back; }

  private:
	std::optional<design> laid;
	bool back{false};
};

} // namespace alignment
