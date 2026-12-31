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
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packagerecordview.h"
#include "tools/package/packageui.h"
#include "world/RailProfileFile.h"

// the view of a profile of the rails (world/RailProfileFile.h) in eu07-package: its outline across, the rail and the blade of a switch
// (the first and the second half of the points, as the game takes them), over the table of its points, with the point chosen marked in
// both, and the one with a fault
namespace package_tool {

// the points of a text being written, a line each: those of the lines with five numbers, up to there; and the first line with a fault
struct ProfileLines {
	std::vector<rail_profile::Point> points;
	// the fault: why, its line (from 1) and its point (from 0), which is among the points where its line has a place at least
	std::string fault;
	std::size_t line{0};
	std::size_t point{0};
};
ProfileLines ReadProfileLines(std::string_view text);

class ProfileView {
public:
	// the outline and the table of the points, an edit of which goes into the document; what it did, for the status line
	std::optional<ViewStatus> Draw(Document &document, Node const &node, Area const &area);
	// the outline over the text of the points while it is edited by hand, in the first part of the area; the rest is given back for the
	// text
	Area DrawOverText(std::string_view text, Area const &area);
	// whether the points are asked for as text; once
	bool TextAsked() { return std::exchange(m_textAsked, false); }
	// chooses the point, from 1
	void Select(std::size_t point);
	// whether the numbers in the table are changed so that the document can't take them
	bool Pending() const { return false == m_refusal.empty(); }
	// those numbers as text, a point in a line, empty for none
	std::string Unsaved() const;
	void Reset();

private:
	std::optional<ViewStatus> drawTable(Document &document, Node const &node, Area const &area);
	// a point put after the chosen one, or at the end, where that point is
	void addPoint(std::vector<double> &numbers);
	void drawOutline(std::vector<rail_profile::Point> const &points, std::optional<std::size_t> fault, Area const &area);
	std::optional<ViewStatus> take(Document &document, Node const &node);

	// the points as the table has them, and the text of the document they were read from
	std::optional<world_source_record::Record> m_record;
	std::string m_text;
	std::string m_refusal;
	VertexTable m_table;
	bool m_textAsked{false};
	float m_outlineShare{.48f};
};

} // namespace package_tool
