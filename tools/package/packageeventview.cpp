/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageeventview.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <format>
#include <iterator>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"

namespace package_tool {

namespace {

constexpr std::string_view newEvent{"event new_event multiple 0 none\nendevent"};

// what an action says: the warnings after it, when there are any
ViewStatus outcome(std::string_view const done, std::vector<std::string> const &warnings) {
	if (warnings.empty())
		return {std::format("{}, not saved (Ctrl+S).", done), false};
	return {std::format("{}, not saved (Ctrl+S); {} warning(s), see the view.", done, warnings.size()), false};
}

} // namespace

void EventView::Reset() {
	m_selected.reset();
	m_adding = false;
	m_buffer.clear();
	m_warnings.clear();
	m_refusal.clear();
}

void EventView::selectEvent(Document const &document, std::size_t const event) {
	m_selected = event;
	m_adding = false;
	m_buffer = document.EventText(event);
	m_warnings.clear();
	m_refusal.clear();
}

void EventView::Select(Document const &document, std::string_view const name) {
	auto const &events{document.Events().Events()};
	if (auto const found{std::ranges::find_if(events, [name](EventEntry const &entry) { return entry.statement.name == name; })}; found != events.end()) {
		selectEvent(document, static_cast<std::size_t>(found - events.begin()));
		m_scrollToSelected = true;
	}
}

bool EventView::Pending(Document const &document) const {
	if (m_adding)
		return m_buffer != newEvent;
	return m_selected.has_value() && m_buffer != document.EventText(*m_selected);
}

void EventView::BeginNew() {
	m_selected.reset();
	m_adding = true;
	m_buffer = newEvent;
	m_warnings.clear();
	m_refusal.clear();
}

std::optional<ViewStatus> EventView::Apply(Document &document) {
	std::vector<std::string> warnings;
	std::string failure;
	// the event again, where it is now: an edit keeps its place among the events, a new one is given its own
	auto event{m_selected.value_or(0)};
	if (m_adding)
		failure = document.AddEvent(m_buffer, warnings, event);
	else if (m_selected.has_value())
		failure = document.EditEvent(*m_selected, m_buffer, warnings);
	else
		return std::nullopt;
	if (false == failure.empty()) {
		m_refusal = failure;
		return ViewStatus{std::format("The event isn't taken: {}", failure), true};
	}
	auto const done{m_adding ? "The event is added" : "The event is changed"};
	Reset();
	if (event < document.Events().Events().size()) {
		selectEvent(document, event);
		m_scrollToSelected = true;
	}
	m_warnings = std::move(warnings);
	return outcome(done, m_warnings);
}

std::optional<ViewStatus> EventView::Delete(Document &document) {
	if (false == m_selected.has_value())
		return std::nullopt;
	if (auto const failure{document.DeleteEvent(*m_selected)}; false == failure.empty())
		return ViewStatus{std::format("The event isn't deleted: {}", failure), true};
	Reset();
	return ViewStatus{"The event is deleted, not saved (Ctrl+S).", false};
}

std::optional<ViewStatus> EventView::Draw(Document &document, Area const &area) {
	auto const [list, rest]{SplitColumns("##eventsplit", area, m_listShare, Scaled(240.f))};
	auto const [statement, callers]{SplitColumns("##callersplit", rest, m_statementShare, Scaled(220.f))};
	drawList(document, list);
	// the callers first: an action of the statement may take the event away
	drawCallers(document, callers);
	return drawStatement(document, statement);
}

void EventView::drawList(Document const &document, Area const &area) {
	auto const &events{document.Events().Events()};
	m_shown = document.Events().Filter(m_filter);
	// a name of Windows-1250 in the texts, as the filter is typed in UTF-8
	if (std::string cp1250; Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Events().Filter(cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	BeginIsland("eventlist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	constexpr std::array<char const *, 1> labels{"New event"};
	HeadingWithButtons("Events", CountText(m_shown.size(), events.size()), labels, [this, &labels]() {
		if (ImGui::Button(labels.front()))
			BeginNew();
		Describe(labels.front(), "Begins a new event, whose statement you write on the right. It is added to the run of the first node it names, or to the end of the logic of the package.");
	});
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", "Filter: a name, a type, a name it refers to", m_filter, ImGuiInputTextFlags_None);
	BeginRows("rows");
	if (m_scrollToSelected && m_selected.has_value()) {
		ScrollToRow(std::ranges::find(m_shown, *m_selected) - m_shown.begin());
		m_scrollToSelected = false;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_shown.size()));
	std::optional<std::size_t> clicked;
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_shown[static_cast<std::size_t>(row)]};
			auto const &entry{events[index]};
			Row shown{.text = document.ShownName(entry.statement.name), .detail = entry.statement.type};
			shown.tooltip = std::format("{}\n{}\n{}", shown.text, shown.detail, document.RunLabel(entry.source));
			if (false == entry.check.refusal.empty())
				shown.colour = ErrorColour();
			if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
				clicked = index;
		}
	}
	EndRows();
	EndIsland();
	if (clicked.has_value())
		selectEvent(document, *clicked);
}

std::optional<ViewStatus> EventView::drawButtons(Document &document) {
	std::optional<ViewStatus> status;
	auto const *const apply{m_adding ? "Add" : "Apply"};
	if (MainButton(apply, m_adding || Pending(document)))
		status = Apply(document);
	Describe(apply, "Takes the statement into the package, if the game's parser of the events reads it. It is written to the disk with Save.");
	if (m_selected.has_value()) {
		ImGui::SameLine();
		if (ImGui::Button("Delete"))
			status = Delete(document);
		Describe("Delete", "Takes the statement of the event out of its run. What names the event stays as it is.");
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel"))
		Reset();
	Describe("Cancel", "Leaves the event as it was, and closes it.");
	return status;
}

std::optional<ViewStatus> EventView::drawStatement(Document &document, Area const &area) {
	BeginIsland("statement", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (false == m_selected.has_value() && false == m_adding) {
		Heading("Statement", "No event is selected");
		ImGui::TextWrapped("%zu events. Select one to see its statement and what names it, or add a new one.", document.Events().Events().size());
		EndIsland();
		return std::nullopt;
	}
	std::string kind{"New event"};
	std::string name{"not added yet"};
	if (m_selected.has_value()) {
		auto const &entry{document.Events().Events()[*m_selected]};
		kind = std::format("Event {}, {}", entry.statement.type, document.RunLabel(entry.source));
		name = document.ShownName(entry.statement.name);
	}
	std::optional<ViewStatus> status;
	std::vector<char const *> labels{m_adding ? "Add" : "Apply", "Cancel"};
	if (m_selected.has_value())
		labels.push_back("Delete");
	HeadingWithButtons(kind, name, labels, [this, &document, &status]() { status = drawButtons(document); });
	// an action may have closed the event
	if (m_selected.has_value()) {
		if (auto const &refusal{document.Events().Events()[*m_selected].check.refusal}; false == refusal.empty())
			Wrapped(ErrorColour(), std::format("The game's parser doesn't take it: {}", refusal));
	}
	if (false == m_refusal.empty())
		Wrapped(ErrorColour(), std::format("Not taken: {}", m_refusal));
	for (auto const &warning : m_warnings)
		Wrapped(WarningColour(), warning);
	PushMono();
	InputMultiline("##statement", m_buffer, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_AllowTabInput);
	ImGui::PopFont();
	EndIsland();
	return status;
}

void EventView::drawCallers(Document const &document, Area const &area) const {
	BeginIsland("callers", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (false == m_selected.has_value()) {
		Heading("References", "Named by");
		ImGui::TextDisabled("Shown for the event selected.");
		EndIsland();
		return;
	}
	auto const callers{document.Events().Callers(document.Events().Events()[*m_selected].statement.name)};
	Heading("References", std::format("Named by {}", callers.size()));
	BeginRows("rows");
	for (auto const &caller : callers)
		PlainRow({.text = document.ShownName(caller.name), .detail = caller.kind, .tooltip = std::format("{}\n{}\n{}", document.ShownName(caller.name), caller.kind, document.RunLabel(caller.source))});
	EndRows();
	EndIsland();
}

} // namespace package_tool
