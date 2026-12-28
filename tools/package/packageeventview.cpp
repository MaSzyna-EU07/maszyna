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
#include <map>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagetexts.h"
#include "world/worldsourceevents.h"

namespace package_tool {

namespace {

constexpr std::string_view newEvent{"event new_event multiple 0 none\nendevent"};

// what an action says: the warnings after it, when there are any
ViewStatus outcome(std::string_view const done, std::vector<std::string> const &warnings) {
	if (warnings.empty())
		return {std::format("{}, not saved yet (Ctrl+S).", done), false};
	return {std::format("{}, not saved yet (Ctrl+S). Warnings: {}, see above the fields.", done, warnings.size()), false};
}

// the record of each event: the records and the events are both in the order of the texts, a record from the comments ahead of its
// statement on
std::vector<std::optional<std::size_t>> recordsOfEvents(Document const &document) {
	auto const &records{document.Records().Records()};
	std::vector<std::optional<std::size_t>> result;
	std::size_t at{0};
	for (auto const &event : document.Events().Events()) {
		while (at < records.size() && (records[at].source < event.source || (records[at].source == event.source && records[at].end < event.statement.end)))
			++at;
		auto const same{at < records.size() && records[at].source == event.source && records[at].begin <= event.statement.begin && records[at].record.type == world_source_events::event_tag};
		result.push_back(same ? std::optional{at} : std::nullopt);
	}
	return result;
}

} // namespace

void EventView::Reset() {
	m_selected.reset();
	m_form.Reset();
	m_leave.Reset();
	m_typed = false;
	m_adding = false;
	m_buffer.clear();
	m_warnings.clear();
	m_refusal.clear();
}

void EventView::selectEvent(Document const &document, std::size_t const event) {
	Reset();
	m_selected = event;
	m_buffer = document.EventText(event);
	if (auto const records{recordsOfEvents(document)}; records[event].has_value())
		m_form.SelectRecord(document, *records[event]);
}

void EventView::SetText(std::string_view const text) {
	m_buffer = text;
	m_typed = true;
}

void EventView::Select(Document const &document, std::string_view const name) {
	auto const &events{document.Events().Events()};
	if (auto const found{std::ranges::find_if(events, [lower = world_source_record::Lowered(name)](EventEntry const &entry) { return entry.statement.name == lower; })}; found != events.end()) {
		selectEvent(document, static_cast<std::size_t>(found - events.begin()));
		m_scrollToSelected = true;
	}
}

bool EventView::Pending(Document const &document) const {
	if (m_form.Pending())
		return true;
	if (m_adding)
		return m_buffer != newEvent;
	return m_selected.has_value() && m_buffer != document.EventText(*m_selected);
}

void EventView::BeginNew() {
	Reset();
	m_adding = true;
	m_buffer = newEvent;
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
		return ViewStatus{std::format("The event can't be taken: {}", failure), true};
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
		return ViewStatus{std::format("The event can't be deleted: {}", failure), true};
	Reset();
	return ViewStatus{"The event is deleted, not saved yet (Ctrl+S).", false};
}

bool EventView::textShown(Document const &document) const {
	if (m_adding || m_typed)
		return true;
	if (false == m_selected.has_value())
		return false;
	return false == m_form.Selected().has_value() || (m_asText && false == document.HoldsRecords());
}

std::optional<ViewStatus> EventView::Draw(Document &document, Area const &area) {
	auto const [list, rest]{SplitColumns("##eventsplit", area, m_listShare, Scaled(240.f))};
	drawList(document, list);
	auto status{textShown(document) ? drawText(document, rest) : drawForm(document, rest)};
	if (auto const answered{answerLeave(document)}; answered.has_value())
		return answered;
	return status;
}

std::optional<ViewStatus> EventView::drawForm(Document &document, Area const &area) {
	if (false == m_form.Selected().has_value() && false == m_form.Adding()) {
		BeginIsland("noevent", area);
		EmptyState(Text("Event"), Text("Choose an event from the list"),
		           Text("Events are what happens in the scenery: a signal changes, a sound plays, a switch moves. Click one to see what it does, what it acts on and what sets it off. To make a new one, use Add an "
		                "event above the list."));
		EndIsland();
		return std::nullopt;
	}
	auto const before{m_form.Selected()};
	auto const event{m_selected};
	auto status{m_form.DrawForm(document, area)};
	// nothing changed, or the question about the form was answered and the event chosen in the list is the one selected already
	if ((false == status.has_value() && before == m_form.Selected()) || m_selected != event)
		return status;
	followForm(document);
	return status;
}

void EventView::followForm(Document const &document) {
	m_selected.reset();
	m_buffer.clear();
	if (m_form.Selected().has_value()) {
		m_records = recordsOfEvents(document);
		if (auto const event{std::ranges::find(m_records, m_form.Selected())}; event != m_records.end()) {
			m_selected = static_cast<std::size_t>(event - m_records.begin());
			m_buffer = document.EventText(*m_selected);
			m_scrollToSelected = true;
		}
	}
}

std::string EventView::Unsaved(Document const &document) const {
	if (m_form.Pending())
		return m_form.Unsaved();
	return Pending(document) ? m_buffer : std::string{};
}

std::optional<ViewStatus> EventView::ApplyPending(Document &document) {
	if (false == m_form.Pending())
		return Apply(document);
	auto status{m_form.Apply(document)};
	followForm(document);
	return status;
}

std::optional<ViewStatus> EventView::drawText(Document &document, Area const &area) {
	auto const [statement, callers]{SplitColumns("##callersplit", area, m_statementShare, Scaled(220.f))};
	// the callers first: an action of the text may take the event away
	drawCallers(document, callers);
	return drawStatement(document, statement);
}

std::string EventView::kindOf(Document const &document, std::size_t const event) const {
	auto const &record{m_records[event]};
	return record.has_value() ? KeywordOf(document.Records().Records()[*record].record) : document.Events().Events()[event].statement.type;
}

void EventView::filter(Document const &document) {
	std::tuple shownOf{document.Events().Serial(), document.Records().Serial(), m_kind, m_filter};
	if (shownOf == m_shownOf)
		return;
	m_shownOf = std::move(shownOf);
	m_records = recordsOfEvents(document);
	m_shown = document.Events().Filter(m_filter);
	// a name of Windows-1250 in the texts, as the filter is typed in UTF-8
	if (std::string cp1250; Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Events().Filter(cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	if (false == m_kind.empty())
		std::erase_if(m_shown, [this, &document](std::size_t const event) { return kindOf(document, event) != m_kind; });
}

void EventView::beginNewForm(Document const &document) {
	if (m_asText && false == document.HoldsRecords()) {
		BeginNew();
		return;
	}
	Reset();
	// of the kind shown, else a multiple, which sets off others
	auto const &type{world_source_events::EventType()};
	auto const form{std::ranges::find(type.forms, m_kind, [](world_source_record::Form const &each) { return std::string{each.name}; })};
	m_form.BeginNew(type, form == type.forms.end() ? static_cast<std::uint32_t>(world_source_events::EventForm::multiple) : static_cast<std::uint32_t>(form - type.forms.begin()));
}

void EventView::drawKindFilter(Document const &document) {
	auto const named{[](std::string const &kind) { return std::format("{}  \xC2\xB7  {}", FormText("event", kind), kind); }};
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (false == ImGui::BeginCombo("##kind", m_kind.empty() ? Text("all kinds") : named(m_kind).c_str(), ImGuiComboFlags_HeightLarge)) {
		Describe("The kind shown", "Shows the events of one kind, such as those which change a signal, or all of them.");
		return;
	}
	std::map<std::string, std::size_t, std::less<>> kinds;
	for (std::size_t event = 0; event < m_records.size(); ++event)
		++kinds[kindOf(document, event)];
	if (ImGui::Selectable(Text("all kinds"), m_kind.empty()))
		m_kind.clear();
	for (auto const &[kind, count] : kinds) {
		if (ImGui::Selectable(std::format("{}  ({})##{}", named(kind), count, kind).c_str(), kind == m_kind))
			m_kind = kind;
	}
	ImGui::EndCombo();
}

void EventView::drawList(Document const &document, Area const &area) {
	filter(document);
	BeginIsland("eventlist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	static constexpr std::array<char const *, 1> labels{"Add an event"};
	HeadingWithButtons(Text("Events"), CountText(m_shown.size(), document.Events().Events().size()), {}, labels, [this, &document]() {
		auto const readOnly{false == document.ReadOnly().empty()};
		ImGui::BeginDisabled(readOnly);
		if (PlainButton(labels.front()))
			leave(document, [this, &document]() { beginNewForm(document); });
		ImGui::EndDisabled();
		Describe(labels.front(), "Begins a new event of the kind chosen below. You fill in its fields and add it to the package.", readOnly ? "This file can only be read here." : nullptr);
	});
	if (false == document.HoldsRecords()) {
		constexpr std::array<char const *, 2> ways{"As a form", "As text"};
		m_asText = Segments(ways, m_asText ? 1 : 0) == 1;
	}
	drawKindFilter(document);
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", Text("Search: a name, a name used"), m_filter, ImGuiInputTextFlags_None);
	drawRows(document);
	EndIsland();
}

void EventView::drawRows(Document const &document) {
	auto const &events{document.Events().Events()};
	BeginRows("rows");
	std::optional<std::size_t> scrollTo;
	if (m_scrollToSelected && m_selected.has_value()) {
		auto const place{std::ranges::find(m_shown, *m_selected)};
		// opened from elsewhere (a reference), and left out of the list by the search: the search ends
		if (place == m_shown.end()) {
			m_kind.clear();
			m_filter.clear();
		}
		else {
			scrollTo = static_cast<std::size_t>(place - m_shown.begin());
			m_scrollToSelected = false;
		}
	}
	std::optional<std::size_t> clicked;
	DrawRows(m_shown.size(), scrollTo, [this, &document, &events, &clicked](std::size_t const row) {
		auto const index{m_shown[row]};
		auto const &entry{events[index]};
		auto const kind{kindOf(document, index)};
		Row shown{.text = document.ShownName(entry.statement.written), .detail = FormText("event", kind)};
		shown.tooltip = std::format("{}\n{} \xC2\xB7 {}\n{}", shown.text, shown.detail, kind, Message(document.RunLabel(entry.source)));
		if (false == entry.check.refusal.empty())
			shown.colour = ErrorColour();
		if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
			clicked = index;
	});
	EndRows();
	if (clicked.has_value() && clicked != m_selected)
		leave(document, [this, &document, event{*clicked}]() { selectEvent(document, event); });
}

void EventView::leave(Document const &document, std::function<void()> go) {
	if (m_form.Pending())
		m_form.Leave(std::move(go));
	else if (Pending(document))
		m_leave.Ask(std::move(go));
	else
		go();
}

std::optional<ViewStatus> EventView::answerLeave(Document &document) {
	auto const answer{m_leave.Draw()};
	if (answer == LeaveQuestion::Answer::none)
		return std::nullopt;
	auto const go{m_leave.Take()};
	std::optional<ViewStatus> status;
	if (answer == LeaveQuestion::Answer::apply) {
		// a new event moves the places of those after it: it stays open itself
		auto const adding{m_adding};
		status = Apply(document);
		if (adding || false == m_refusal.empty())
			return status;
	}
	if (go)
		go();
	return status;
}

std::optional<ViewStatus> EventView::drawButtons(Document &document) {
	std::optional<ViewStatus> status;
	auto const *const apply{m_adding ? "Add" : "Apply"};
	auto const readOnly{false == document.ReadOnly().empty()};
	auto const ready{false == readOnly && (m_adding || Pending(document))};
	auto const *const unready{readOnly ? "This file can only be read here." : "The text hasn't been changed yet."};
	ImGui::BeginDisabled(false == ready);
	if (MainButton(apply, ready))
		status = Apply(document);
	ImGui::EndDisabled();
	Describe(apply, "Puts the text into the package, once the game can read it. Save then writes it to the disk.", ready ? nullptr : unready);
	if (m_selected.has_value()) {
		ImGui::SameLine();
		ImGui::BeginDisabled(readOnly);
		if (PlainButton("Delete"))
			status = Delete(document);
		ImGui::EndDisabled();
		Describe("Delete", "Takes the event out of the package. What refers to it stays, so look at Used by on the right first.", readOnly ? "This file can only be read here." : nullptr);
	}
	ImGui::SameLine();
	if (PlainButton("Cancel"))
		Reset();
	Describe("Cancel", "Closes the text and leaves the event as it was.");
	return status;
}

std::optional<ViewStatus> EventView::drawStatement(Document &document, Area const &area) {
	BeginIsland("statement", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	std::string kind{Text("Event as text")};
	std::string name{Text("New, not added yet")};
	std::string where;
	if (m_selected.has_value()) {
		auto const &entry{document.Events().Events()[*m_selected]};
		kind = std::format("{} \xC2\xB7 {}", FormText("event", kindOf(document, *m_selected)), entry.statement.type);
		name = document.ShownName(entry.statement.written);
		where = Message(document.RunLabel(entry.source));
	}
	std::optional<ViewStatus> status;
	std::vector<char const *> labels{m_adding ? "Add" : "Apply", "Cancel"};
	if (m_selected.has_value())
		labels.push_back("Delete");
	HeadingWithButtons(kind, name, where, labels, [this, &document, &status]() { status = drawButtons(document); });
	// an action may have closed the event
	if (m_selected.has_value()) {
		if (auto const &refusal{document.Events().Events()[*m_selected].check.refusal}; false == refusal.empty())
			Wrapped(ErrorColour(), Message(std::format("The game can't read this event: {}", refusal)));
	}
	if (false == m_refusal.empty())
		Wrapped(ErrorColour(), Message(std::format("Not taken: {}", m_refusal)));
	for (auto const &warning : m_warnings)
		Wrapped(WarningColour(), Message(warning));
	PushMono();
	InputMultiline("##statement", m_buffer, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_AllowTabInput);
	ImGui::PopFont();
	EndIsland();
	return status;
}

void EventView::drawCallers(Document const &document, Area const &area) const {
	BeginIsland("callers", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Links"), Text("What it is linked with"));
	if (m_selected.has_value()) {
		auto const callers{document.Events().Callers(document.Events().Events()[*m_selected].statement.name)};
		BeginRows("rows");
		SmallHeading(Format("Used by ({})", callers.size()));
		for (auto const &caller : callers)
			PlainRow(CallerRow(document, caller));
		EndRows();
	}
	EndIsland();
}

} // namespace package_tool
