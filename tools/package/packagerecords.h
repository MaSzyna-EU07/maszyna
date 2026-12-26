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
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tools/package/packageevents.h"
#include "utilities/stringhash.h"
#include "world/worldsourcerecord.h"

// the records of the texts of a package in eu07-package: each statement of a type of records (world/worldsourcerecord.h) which the
// game's own reading makes into its fields, where it is in its run, its name, and what it names. the form of the window edits a
// record by the schema of its type (Field), whatever the type is, and the document writes the edited statement in place of its bytes
namespace package_tool {

// a record of a run: its bytes in the run (its lead, the comments ahead of the statement, on), and its fields
struct RecordEntry {
	std::size_t source{0};
	std::size_t begin{0};
	std::size_t end{0};
	world_source_record::Record record;
	// the name it goes by as written, empty for none (RecordName())
	std::string name;
	// its place among the pieces of its run, in a package which keeps records
	std::optional<std::size_t> piece{};
};
// the length of the text of a piece, as it is in the text of its run (world_source_record::Text())
std::size_t TextSize(world_source_record::Piece const &piece);

// the comments ahead of a statement as they may go into the package: white space and closed comments alone, one to the end of its line
// with a line end after it, which is added where it is missing. the reason why the text can't be a comment otherwise
std::string MendComments(std::string &comments);
// whether the word names nothing: none, or an empty one, as the nodes without a name and the fields which refer to nothing have it
bool NamesNothing(std::string_view word);
// whether the record begins or ends a placement in force until its end: origin, endorigin, scale, endscale
bool IsPairedPlacement(world_source_record::Record const &record);
// the names the record refers to with what each is of (world_source_record::References()), those which name nothing left out
std::vector<std::pair<std::string_view, std::string>> NamesReferred(world_source_record::Record const &record);
// the name of a record as written: the value of its field "name", or else of its first field of a text or a name; empty for none
std::string RecordName(world_source_record::Record const &record);
// the type of the record by its name, "?" for one this build doesn't know, with its form where the type has several
std::string RecordKind(world_source_record::Record const &record);
// a new record of the type and form: the fields with nothing optional, no item of a list, the first choice, 0, the word "none" of a
// name and "new" of a text
world_source_record::Record NewRecord(world_source_record::Type const &type, std::uint32_t form);
// a value of the field, as NewRecord() makes it, also of an optional one (which NewRecord() leaves absent)
world_source_record::Value NewValue(world_source_record::Field const &field);
// the record of another form of its type: the fields of the same name and kind keep their values, the others are new
world_source_record::Record WithForm(world_source_record::Record const &record, std::uint32_t form);
// each word of the record (its texts, the words of its texts of parameters, its lead) through the conversion; false if one fails
bool ConvertWords(world_source_record::Record &record, std::function<bool(std::string &)> const &convert);
// a slot of a prefab as a text: a parameter (pN), words and parameters ("track_(p1)_a"), and back: none if the text holds no (pN)
std::string SlotText(world_source_record::Scalar const &value);
std::optional<world_source_record::Scalar> SlotOf(std::string_view text);

// the records of the texts of a file
class RecordIndex {
public:
	explicit RecordIndex(std::vector<EventSource> const &sources);

	std::vector<RecordEntry> const &Records() const { return m_records; }
	std::uint64_t Serial() const { return m_serial; }
	// the records of the type (0 for all) whose name, type or a name they refer to holds the text (case aside); all for an empty one
	std::vector<std::size_t> Filter(std::uint32_t type, std::string_view text) const;
	// the other records which refer to the name of the record (case aside)
	std::vector<std::size_t> Referrers(std::size_t record) const;
	// whether each origin and scale of the run has its end after it: one left open is in force for the runs after it
	bool PlacementsPaired(std::size_t source) const;
	// whether a record has the name (case aside)
	bool Knows(std::string_view name) const;
	// the first record of the name (case aside), none for none
	std::optional<std::size_t> Find(std::string_view name) const;
	// the runs whose statements of the types of records couldn't be found again in their bytes, which then have no records
	std::vector<std::size_t> const &Unplaced() const { return m_unplaced; }

private:
	std::vector<RecordEntry> m_records;
	std::vector<std::size_t> m_unplaced;
	// the first record of each name, lower case
	std::unordered_map<std::string, std::size_t, string_hash, std::equal_to<>> m_names;
	std::uint64_t m_serial{NextSerial()};
};

} // namespace package_tool
