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
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageeventview.h"
#include "tools/package/packageui.h"

// the view of the records of eu07-package's window: the records of the package on the left, of a type or all, filtered by a name, a
// type or a name they refer to; the record selected on the right as a form made of the schema of its type (world_source_record::Field),
// whatever the type is: a field of each kind, the lists, the optional ones, the groups, the vertices as a table, and the slots of a
// prefab (a parameter, a text of parameters). edited, deleted or a new one added through the document (Document::EditRecord() and the
// rest), checked as it is typed, with what it names and who names it; its statement is shown, not edited
namespace package_tool {

// how the form of a record is drawn
enum class FormUse {
	// a record of a run: what a field holds (a value, a parameter, a text of parameters) is chosen only where it holds a slot already
	record,
	// a record of the definition of a prefab: chosen for each field which can hold a slot
	definition,
	// only to read: the fields which are there, nothing to add or take away
	preview
};
// the fields of the record as the form draws them, by the schema of its type, its lead after them, each with its fault under it; true
// if one changed. nothing for a record of a type or a form this build doesn't know
bool DrawFields(world_source_record::Record &record, FormUse use);

class RecordView {
public:
	// draws the view in the area; what an action did, for the status line
	std::optional<ViewStatus> Draw(Document &document, Area const &area);
	// forgets the record selected and the edit, as another file opens or the document is read again
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// shows the records of the type of the name (all for an empty one or a name of no type)
	void SetType(std::string_view name);
	// selects the first record of the name shown, if there is one
	void Select(Document const &document, std::string_view name);
	// whether the record in the form is changed but not applied, which a save would leave out
	bool Pending() const;
	// begins a new record of the type shown (the first type with all shown)
	void BeginNew();
	// the record in the form, and the actions of the buttons
	world_source_record::Record &Edited() { return m_edited; }
	void ShowStatement(bool show) { m_showStatement = show; }
	std::optional<ViewStatus> Apply(Document &document);
	std::optional<ViewStatus> Delete(Document &document);

private:
	void drawList(Document const &document, Area const &area);
	std::optional<ViewStatus> drawForm(Document &document, Area const &area);
	std::optional<ViewStatus> drawFormHeading(Document &document, world_source_record::Type const &type, world_source_record::Form const &form);
	void drawStatement();
	void drawTypeFilter(std::vector<RecordEntry> const &records);
	std::optional<ViewStatus> drawButtons(Document &document);
	void drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form);
	void drawFormChoice(world_source_record::Type const &type, world_source_record::Form const &form);
	void drawCheck(Document const &document);
	void drawLinks(Document const &document, Area const &area);
	void drawNames(Document const &document) const;
	std::optional<std::size_t> drawReferrers(Document const &document) const;
	void selectRecord(Document const &document, std::size_t record);
	void edited();

	std::uint32_t m_type{0};
	std::string m_filter;
	std::vector<std::size_t> m_shown;
	// the record selected (an index into Document::Records().Records()), none while a new one is written
	std::optional<std::size_t> m_selected;
	bool m_adding{false};
	world_source_record::Record m_original;
	world_source_record::Record m_edited;
	// the check of the record in the form as it is now, and the names it refers to that the package hasn't
	std::string m_check;
	std::vector<std::string> m_unknown;
	// the records naming the one selected, and the events and nodes of the texts naming it
	std::vector<std::size_t> m_referrers;
	std::vector<EventCaller> m_callers;
	std::vector<std::string> m_warnings;
	std::string m_refusal;
	bool m_showStatement{false};
	bool m_scrollToSelected{false};
	bool m_checked{false};
	// the part of the width the list has, and of the rest the form
	float m_listShare{.28f};
	float m_formShare{.68f};
};

} // namespace package_tool
