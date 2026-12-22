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
#include <cfloat>
#include <format>
#include <iterator>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"

namespace package_tool {

namespace {

constexpr ImVec4 errorColour{1.f, .45f, .4f, 1.f};
constexpr ImVec4 warningColour{.95f, .8f, .35f, 1.f};
constexpr ImVec4 quietColour{.65f, .65f, .65f, 1.f};
constexpr std::string_view newEvent{"event new_event multiple 0 none\nendevent"};

// a line of the colour, wrapped at the edge of the pane
void wrapped(ImVec4 const &colour, std::string const &text) {
	ImGui::PushStyleColor(ImGuiCol_Text, colour);
	ImGui::TextWrapped("%s", text.c_str());
	ImGui::PopStyleColor();
}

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

std::optional<ViewStatus> EventView::Draw(Document &document, float const bottom) {
	std::optional<ViewStatus> status;
	if (ImGui::BeginTable("events", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
		ImGui::TableSetupColumn("list", ImGuiTableColumnFlags_WidthStretch, .4f);
		ImGui::TableSetupColumn("statement", ImGuiTableColumnFlags_WidthStretch, .6f);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		drawList(document, bottom);
		ImGui::TableSetColumnIndex(1);
		status = drawStatement(document, bottom);
		ImGui::EndTable();
	}
	return status;
}

void EventView::drawList(Document const &document, float const bottom) {
	auto const &events{document.Events().Events()};
	ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * .6f);
	InputText("##filter", m_filter, ImGuiInputTextFlags_None);
	ImGui::SameLine();
	if (ImGui::Button("New event"))
		BeginNew();
	ImGui::TextColored(quietColour, "filter: a name, a type, a name it refers to");
	m_shown = document.Events().Filter(m_filter);
	// a name of Windows-1250 in the texts, as the filter is typed in UTF-8
	if (std::string cp1250; Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Events().Filter(cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	ImGui::BeginChild("eventlist", ImVec2{0.f, bottom - ImGui::GetCursorScreenPos().y}, ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
	if (m_scrollToSelected && m_selected.has_value()) {
		auto const row{std::ranges::find(m_shown, *m_selected) - m_shown.begin()};
		ImGui::SetScrollY(std::max(0.f, static_cast<float>(row) * ImGui::GetTextLineHeightWithSpacing() - ImGui::GetWindowHeight() * .3f));
		m_scrollToSelected = false;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_shown.size()));
	std::optional<std::size_t> clicked;
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_shown[static_cast<std::size_t>(row)]};
			auto const &entry{events[index]};
			auto const refused{false == entry.check.refusal.empty()};
			if (refused)
				ImGui::PushStyleColor(ImGuiCol_Text, errorColour);
			auto const label{std::format("{}  {}  ({})##{}", document.ShownName(entry.statement.name), entry.statement.type, document.RunLabel(entry.source), index)};
			if (ImGui::Selectable(label.c_str(), m_selected == index))
				clicked = index;
			if (refused)
				ImGui::PopStyleColor();
		}
	}
	ImGui::EndChild();
	if (clicked.has_value())
		selectEvent(document, *clicked);
}

std::optional<ViewStatus> EventView::drawStatement(Document &document, float const bottom) {
	if (false == m_selected.has_value() && false == m_adding) {
		ImGui::TextWrapped("%zu events. Select one to see its statement and what names it, or add a new one.", document.Events().Events().size());
		return std::nullopt;
	}
	std::optional<ViewStatus> status;
	if (ImGui::Button(m_adding ? "Add" : "Apply"))
		status = Apply(document);
	if (m_selected.has_value()) {
		ImGui::SameLine();
		if (ImGui::Button("Delete"))
			status = Delete(document);
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel"))
		Reset();
	if (m_selected.has_value()) {
		auto const &entry{document.Events().Events()[*m_selected]};
		ImGui::SameLine();
		ImGui::TextColored(quietColour, "%s", document.RunLabel(entry.source).c_str());
		if (false == entry.check.refusal.empty())
			wrapped(errorColour, std::format("The game's parser doesn't take it: {}", entry.check.refusal));
	}
	if (false == m_refusal.empty())
		wrapped(errorColour, std::format("Not taken: {}", m_refusal));
	for (auto const &warning : m_warnings)
		wrapped(warningColour, warning);
	InputMultiline("##statement", m_buffer, ImVec2{-FLT_MIN, (bottom - ImGui::GetCursorScreenPos().y) * .6f}, ImGuiInputTextFlags_AllowTabInput);
	if (m_selected.has_value())
		drawCallers(document);
	return status;
}

void EventView::drawCallers(Document const &document) const {
	auto const &entry{document.Events().Events()[*m_selected]};
	auto const callers{document.Events().Callers(entry.statement.name)};
	ImGui::Text("Named by %zu:", callers.size());
	ImGui::BeginChild("callers", ImVec2{0.f, 0.f}, ImGuiChildFlags_Borders);
	for (auto const &caller : callers)
		ImGui::Text("%s %s  (%s)", caller.kind.c_str(), document.ShownName(caller.name).c_str(), document.RunLabel(caller.source).c_str());
	ImGui::EndChild();
}

} // namespace package_tool
