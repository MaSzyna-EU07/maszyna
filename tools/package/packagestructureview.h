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
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageui.h"

// the contents of a package which keeps records, as its files hold them: its header, the files of its regions, and of each run its pieces
// with their sizes, the fields of the one selected beside its bytes. read from the files on the disk, not made of a text: a piece which
// is still a text is told
namespace package_tool {

// a value of a record as it is stored, with where it is among its fields ("events 2, event")
struct StoredValue {
	std::string name;
	std::string value;
};
// shown for a value left out
inline constexpr char const *absentValue{"\xE2\x80\x93"};
std::vector<StoredValue> StoredValues(world_source_record::Record const &record);
// the bytes a line, sixteen or as many as given: the place of the first, the bytes as hexadecimal digits, and as letters where they are of ASCII
std::string HexLine(std::string_view bytes, std::size_t line, std::size_t ofLine = 16);

class StructureView {
public:
	void Draw(Document const &document, std::size_t node, Area const &area);
	void Reset();
	// selects the piece of the run shown, from 1
	void SelectPiece(std::size_t piece) { m_piece = piece == 0 ? 0 : piece - 1; }

private:
	// what a region file holds, counted once
	struct Summary {
		int version{0};
		std::size_t packed{0};
		std::size_t unpacked{0};
		std::size_t texts{0};
		std::size_t objects{0};
		std::map<std::string, std::size_t, std::less<>> records;
		std::string problem;
	};
	Summary const &summaryOf(Document const &document, std::size_t region);
	world_source::StoredRunPieces const *readRun(Document const &document, std::size_t run);
	void drawPackage(Document const &document, Area const &area);
	void drawRegions(Document const &document);
	void drawRegion(Document const &document, std::size_t region, Area const &area);
	void drawRun(Document const &document, std::size_t run, Area const &area);
	void drawPieces(world_source::StoredRunPieces const &run, Area const &area);
	void drawValues(world_source::StoredPiece const &piece, Area const &area) const;
	void drawBytes(world_source::StoredPiece const &piece, Area const &area) const;

	std::map<std::size_t, Summary> m_summaries;
	// the region file read last, whole, and the run its pieces are shown of
	std::optional<std::size_t> m_region;
	world_source::StoredRegion m_stored;
	std::string m_problem;
	std::optional<std::size_t> m_run;
	std::size_t m_piece{0};
	bool m_scrollToPiece{true};
	float m_piecesShare{.48f};
	float m_valuesShare{.46f};
};

} // namespace package_tool
