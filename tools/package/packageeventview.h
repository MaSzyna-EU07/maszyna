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
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packagerecordview.h"
#include "tools/package/packageui.h"

// the view of the events of eu07-package's window: the events of the package on the left, of a kind or all, filtered by a name or a name
// they refer to; the one selected as the form of its record on the right (RecordView), with what it refers to and what uses it. an event
// which isn't a record (the game's reading doesn't take it whole) is shown and edited as its text, and so are all of them, where asked,
// in a package which holds its statements as text (before version 7)
namespace package_tool {

class EventView {
public:
	// draws the view in the area; what an action did, for the status line
	std::optional<ViewStatus> Draw(Document &document, Area const &area);
	// forgets the event selected and the edit, as another file opens or the document is read again
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// selects the first event of the name shown, if there is one
	void Select(Document const &document, std::string_view name);
	// whether an event is edited but the edit isn't applied, which a save would leave out
	bool Pending(Document const &document) const;
	// the statement edited and not applied, empty for none
	std::string Unsaved(Document const &document) const;
	// the event selected (its place among Document::Events().Events()), and the form of its record
	std::optional<std::size_t> Selected() const { return m_selected; }
	RecordView &Form() { return m_form; }
	// begins a new event as text
	void BeginNew();
	// the text of the event edited, shown in place of its form, and the actions of its buttons
	void SetText(std::string_view text);
	std::optional<ViewStatus> Apply(Document &document);
	std::optional<ViewStatus> Delete(Document &document);
	// applies what is changed, in the form or in the text
	std::optional<ViewStatus> ApplyPending(Document &document);

private:
	void filter(Document const &document);
	void drawList(Document const &document, Area const &area);
	void drawKindFilter(Document const &document);
	void drawRows(Document const &document);
	void beginNewForm(Document const &document);
	bool textShown(Document const &document) const;
	std::optional<ViewStatus> drawText(Document &document, Area const &area);
	std::optional<ViewStatus> drawStatement(Document &document, Area const &area);
	std::optional<ViewStatus> drawButtons(Document &document);
	void drawCallers(Document const &document, Area const &area) const;
	std::optional<ViewStatus> drawForm(Document &document, Area const &area);
	void selectEvent(Document const &document, std::size_t event);
	// the event of the record the form has open is the one selected, after the form was applied, closed or opened on another record
	void followForm(Document const &document);
	// does what was asked for at once, or after the question about the changes which aren't applied, of the form or of the text
	void leave(Document const &document, std::function<void()> go);
	std::optional<ViewStatus> answerLeave(Document &document);
	std::string kindOf(Document const &document, std::size_t event) const;

	std::string m_filter;
	// the kind shown, by its keyword; empty for all
	std::string m_kind;
	std::vector<std::size_t> m_shown;
	// what the list is of, made anew when it changes: the events, the records, the kind and the filter
	std::tuple<std::uint64_t, std::uint64_t, std::string, std::string> m_shownOf;
	LeaveQuestion m_leave;
	// the record of each event, none for one which isn't a record, as of the frame drawn
	std::vector<std::optional<std::size_t>> m_records;
	// the event selected (an index into Document::Events().Events()), none while a new one is written
	std::optional<std::size_t> m_selected;
	// the form of the record of the event selected, or of a new one
	RecordView m_form;
	// the events as text, where the package holds them so; and the text of this one, as it was set
	bool m_asText{false};
	bool m_typed{false};
	bool m_adding{false};
	std::string m_buffer;
	std::vector<std::string> m_warnings;
	// the event selected other than by a click is brought into view
	bool m_scrollToSelected{false};
	// the part of the width the list has, and of the rest the text
	float m_listShare{.28f};
	float m_statementShare{.68f};
	// why the last text applied wasn't taken, empty if it was
	std::string m_refusal;
};

} // namespace package_tool
