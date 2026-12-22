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
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageui.h"

// the view of the events of eu07-package's window: the events of the package on the left, filtered by a name, a type or a name they
// refer to; the statement of the one selected on the right, edited, deleted or a new one added through the document
// (Document::EditEvent() and the rest), with what names it
namespace package_tool {

// what the window's status line says after an action of the view
struct ViewStatus {
	std::string text;
	bool error{false};
};

class EventView {
public:
	// draws the view in the area; what an action did, for the status line
	std::optional<ViewStatus> Draw(Document &document, Area const &area);
	// forgets the event selected and the edit, as another file opens or the document is read again
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// selects the first event of the name shown, if there is one
	void Select(Document const &document, std::string_view name);
	// whether the statement in the view is written but not applied, which a save would leave out
	bool Pending(Document const &document) const;
	// begins a new event
	void BeginNew();
	// the statement edited, and the actions of the buttons
	void SetText(std::string_view text) { m_buffer = text; }
	std::optional<ViewStatus> Apply(Document &document);
	std::optional<ViewStatus> Delete(Document &document);

private:
	void drawList(Document const &document, Area const &area);
	std::optional<ViewStatus> drawStatement(Document &document, Area const &area);
	std::optional<ViewStatus> drawButtons(Document &document);
	void drawCallers(Document const &document, Area const &area) const;
	void selectEvent(Document const &document, std::size_t event);

	std::string m_filter;
	std::vector<std::size_t> m_shown;
	// the event selected (an index into Document::Events().Events()), none while a new one is written
	std::optional<std::size_t> m_selected;
	bool m_adding{false};
	std::string m_buffer;
	std::vector<std::string> m_warnings;
	// the event selected other than by a click is brought into view
	bool m_scrollToSelected{false};
	// the part of the width the list has, and of the rest the statement
	float m_listShare{.32f};
	float m_statementShare{.68f};
	// why the last statement applied wasn't taken, empty if it was
	std::string m_refusal;
};

} // namespace package_tool
