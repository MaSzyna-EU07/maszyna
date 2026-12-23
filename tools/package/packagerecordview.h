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

// the view of the records of eu07-package's window: the records of the package on the left, of a type or all, filtered by a name, a
// type or a name they refer to; the record selected on the right as a form made of the schema of its type (world_source_record::Field),
// whatever the type is: a field of each kind, the lists, the optional ones, the groups, the vertices as a table, and the slots of a
// prefab (a parameter, a text of parameters). edited, deleted or a new one added through the document (Document::EditRecord() and the
// rest), checked as it is typed, with what it names and who names it; its statement is shown, not edited
namespace package_tool {

// the fields of the record as the form draws them, by the schema of its type, its lead after them; true if one changed. nothing for a
// record of a type or a form this build doesn't know. OfferSlots: a field which can hold a parameter offers one (a record of a template);
// without, only a slot the record holds is shown as one (a record of a package, which no instance gives values)
bool DrawFields(world_source_record::Record &record, bool offerSlots = false);

class RecordView {
public:
	// draws the view in the space left down to Bottom (on the screen); what an action did, for the status line
	std::optional<ViewStatus> Draw(Document &document, float bottom);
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
	void drawList(Document const &document, float bottom);
	std::optional<ViewStatus> drawForm(Document &document, float bottom);
	void drawTypeFilter(std::vector<RecordEntry> const &records);
	std::optional<ViewStatus> drawButtons(Document &document);
	void drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form);
	void drawCheck(Document const &document);
	void drawLinks(Document const &document);
	void selectRecord(Document const &document, std::size_t record);
	// another record, or a new one (newRecord), asked for: taken at once, or asked about while the form holds changes not applied
	void requestRecord(Document const &document, std::size_t record);
	void takeRecord(Document const &document, std::size_t record);
	void drawSelectQuestion(Document const &document);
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
	// another record clicked while the form isn't applied: the question whether to drop it
	static constexpr std::size_t newRecord{static_cast<std::size_t>(-1)};
	std::optional<std::size_t> m_askedRecord;
	bool m_askRecord{false};
	bool m_checked{false};
};

} // namespace package_tool
