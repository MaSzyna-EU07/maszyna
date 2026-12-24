/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagegui.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cfloat>
#include <format>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packageprofileview.h"

namespace package_tool {

namespace {

// more places of the text looked for than this aren't counted
constexpr std::size_t matchLimit{100'000};
// a region file with more runs than this is shown folded at first
constexpr std::size_t unfoldedRuns{64};
constexpr ImU32 matchColour{IM_COL32(200, 160, 40, 90)};
constexpr ImVec4 errorColour{1.f, .45f, .4f, 1.f};
constexpr ImVec4 quietColour{.65f, .65f, .65f, 1.f};

char lower(char const letter) {
	return static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
}

// the mark of a region file, folded or open, ahead of its label
std::string_view foldMark(Node const &node, bool const expanded) {
	if (node.type != NodeType::regionFile)
		return {};
	return expanded ? "- " : "+ ";
}

// the files whose events the view of the events shows: a package, a region file
bool holdsEvents(Document const &document) {
	return document.Kind() == FileKind::package || document.Kind() == FileKind::region;
}

} // namespace

void Window::Open(std::filesystem::path const &path) {
	// the file open now stays open when the other can't be opened
	Document next;
	if (auto const failure{next.Open(path)}; false == failure.empty()) {
		setStatus(failure, true);
		return;
	}
	m_document = std::move(next);
	m_opened = true;
	m_editing = false;
	m_view = View::text;
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_expanded.assign(m_document.Nodes().size(), 0);
	for (std::size_t node = 0; node < m_document.Nodes().size(); ++node) {
		if (auto const &item{m_document.Nodes()[node]}; item.type == NodeType::regionFile)
			m_expanded[node] = (m_document.Kind() == FileKind::region || m_document.Regions()[item.index].runs.size() <= unfoldedRuns) ? 1 : 0;
	}
	refreshVisible();
	setStatus(m_document.ReadOnly().empty() ? std::string{"Opened."} : std::format("Read only: {}", m_document.ReadOnly()), false);
	Select(m_document.FirstNode());
}

void Window::showView(View const view) {
	m_view = holdsEvents(m_document) ? view : View::text;
	m_editing = false;
	// what one view changed shows in the other: the text of the node with the edits of the events, the events with the edits of the
	// text, whose places among the events may have moved
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	refreshText();
}

void Window::ShowEvents(bool const show) {
	showView(show ? View::events : View::text);
}

void Window::ShowRecords(bool const show) {
	showView(show ? View::records : View::text);
}

void Window::ShowPrefabs(bool const show) {
	showView(show ? View::prefabs : View::text);
}

std::string Window::pendingView() const {
	using enum View;
	if (m_view == events && m_eventView.Pending(m_document))
		return "the statement in the view of the events isn't applied";
	if (m_view == records && m_recordView.Pending())
		return "the record in the form isn't applied";
	if (m_view == prefabs && m_prefabView.Pending())
		return "the values of the instance aren't applied";
	if (m_view == prefabs && m_prefabView.DefinitionPending())
		return "the definition edited is neither saved as a new one nor reverted";
	return {};
}

void Window::ApplyEvent() {
	Report(m_eventView.Apply(m_document));
}

void Window::Report(std::optional<ViewStatus> const &status) {
	if (status.has_value())
		setStatus(status->text, status->error);
}

void Window::setStatus(std::string text, bool const error) {
	m_status = std::move(text);
	m_statusError = error;
}

void Window::refreshVisible() {
	m_visible.clear();
	auto const &nodes{m_document.Nodes()};
	bool folded{false};
	for (std::size_t node = 0; node < nodes.size(); ++node) {
		if (nodes[node].depth == 0)
			folded = nodes[node].type == NodeType::regionFile && m_expanded[node] == 0;
		else if (folded)
			continue;
		m_visible.push_back(node);
	}
}

void Window::refreshText() {
	m_text = m_document.Nodes().empty() ? std::string{} : m_document.NodeText(m_document.Nodes()[m_selected]);
	m_lineStarts.assign(1, 0);
	for (std::size_t place = 0; place < m_text.size(); ++place) {
		if (m_text[place] == '\n')
			m_lineStarts.push_back(place + 1);
	}
	if (m_lineStarts.size() > 1 && m_lineStarts.back() == m_text.size())
		m_lineStarts.pop_back();
	findMatches();
}

void Window::Select(std::size_t const node) {
	if (node >= m_document.Nodes().size())
		return;
	m_selected = node;
	m_editing = false;
	// a run of a folded region file is shown with it
	for (auto region{node}; region-- > 0 && m_document.Nodes()[node].depth > 0;) {
		if (m_document.Nodes()[region].depth == 0) {
			m_expanded[region] = 1;
			break;
		}
	}
	refreshVisible();
	refreshText();
	m_scrollToLine = 0;
	m_scrollTreeToSelected = true;
}

float Window::paneHeight() const {
	return std::max(ImGui::GetTextLineHeight(), m_panesBottom - ImGui::GetCursorScreenPos().y);
}

std::size_t Window::FindNode(std::string_view const label) const {
	auto const &nodes{m_document.Nodes()};
	auto const found{std::ranges::find_if(nodes, [label](Node const &node) { return node.label.find(label) != std::string::npos; })};
	return static_cast<std::size_t>(found - nodes.begin());
}

void Window::Search(std::string_view const text) {
	m_query = text;
	findMatches();
	if (false == m_matches.empty())
		goToMatch(0);
}

void Window::BeginEdit() {
	if (false == m_opened || false == m_document.NodeReadOnly(m_document.Nodes()[m_selected]).empty())
		return;
	m_editing = true;
	m_editBuffer = m_text;
}

void Window::findMatches() {
	m_matches.clear();
	m_match = 0;
	if (m_query.empty())
		return;
	std::string query;
	std::ranges::transform(m_query, std::back_inserter(query), lower);
	auto const equal{[](char const left, char const right) { return lower(left) == right; }};
	auto from{m_text.begin()};
	while (m_matches.size() < matchLimit) {
		auto const found{std::search(from, m_text.end(), query.begin(), query.end(), equal)};
		if (found == m_text.end())
			break;
		m_matches.push_back(static_cast<std::size_t>(found - m_text.begin()));
		from = found + 1;
	}
}

void Window::goToMatch(std::size_t const match) {
	if (m_matches.empty())
		return;
	m_match = match % m_matches.size();
	auto const line{std::ranges::upper_bound(m_lineStarts, m_matches[m_match]) - m_lineStarts.begin() - 1};
	m_scrollToLine = static_cast<long long>(line);
}

void Window::save() {
	if (auto const pending{pendingView()}; false == pending.empty()) {
		setStatus(std::format("Not saved: {}: apply it or cancel it first.", pending), true);
		return;
	}
	if (false == m_document.Dirty())
		return;
	auto const selected{m_selected};
	if (auto const failure{m_document.Save()}; false == failure.empty()) {
		setStatus(std::format("Not saved: {}", failure), true);
		return;
	}
	auto const expanded{m_expanded};
	m_expanded.assign(m_document.Nodes().size(), 0);
	std::copy_n(expanded.begin(), std::min(expanded.size(), m_expanded.size()), m_expanded.begin());
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	if (m_document.Nodes().empty()) {
		m_opened = false;
		setStatus("Saved, but the file can't be shown again.", true);
		return;
	}
	refreshVisible();
	Select(std::min(selected, m_document.Nodes().size() - 1));
	if (false == m_document.ReadOnly().empty()) {
		setStatus(std::format("Saved. Read only now: {}", m_document.ReadOnly()), true);
		return;
	}
	auto status{std::format("Saved. The first copies of this session of the files replaced are kept {}.", m_document.Kind() == FileKind::package ? "beside the folder of the package (.backup)" : "beside the file (.bak)")};
	if (m_document.MapFilesThere())
		status += " The files of its map are there: a compile of the scenario makes the package anew from them, without this edit.";
	setStatus(std::move(status), false);
}

void Window::RequestOpen(std::filesystem::path const &path) {
	if (false == m_document.Dirty() && pendingView().empty()) {
		Open(path);
		return;
	}
	m_pendingOpen = path;
	m_askClose = true;
}

bool Window::RequestClose() {
	if (m_closeConfirmed || (false == m_document.Dirty() && pendingView().empty()))
		return true;
	m_askClose = true;
	return false;
}

void Window::shortcuts() {
	auto const &io{ImGui::GetIO()};
	if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
		save();
	if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false))
		m_focusSearch = true;
	if (ImGui::IsKeyPressed(ImGuiKey_F3, false))
		goToMatch(io.KeyShift ? m_match + m_matches.size() - 1 : m_match + 1);
}

void Window::Draw() {
	auto const *const viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(viewport->WorkPos);
	ImGui::SetNextWindowSize(viewport->WorkSize);
	constexpr ImGuiWindowFlags flags{ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus};
	ImGui::Begin("eu07-package", nullptr, flags);
	shortcuts();
	drawToolbar();
	if (m_opened) {
		auto const statusHeight{ImGui::GetFrameHeightWithSpacing()};
		// the panes end above the status line: a child in a cell of a table would take the height of the window
		m_panesBottom = ImGui::GetCursorScreenPos().y + ImGui::GetContentRegionAvail().y - statusHeight;
		if (m_view != View::text) {
			ImGui::BeginChild("packageview", ImVec2{0.f, -statusHeight});
			if (m_view == View::events)
				Report(m_eventView.Draw(m_document, m_panesBottom));
			else if (m_view == View::records)
				Report(m_recordView.Draw(m_document, m_panesBottom));
			else
				Report(m_prefabView.Draw(m_document, m_panesBottom));
			ImGui::EndChild();
		}
		else if (ImGui::BeginTable("panes", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2{0.f, -statusHeight})) {
			ImGui::TableSetupColumn("tree", ImGuiTableColumnFlags_WidthStretch, .34f);
			ImGui::TableSetupColumn("text", ImGuiTableColumnFlags_WidthStretch, .66f);
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(0);
			drawTree();
			ImGui::TableSetColumnIndex(1);
			drawTextPane();
			ImGui::EndTable();
		}
	}
	else {
		ImGui::TextWrapped("Drop a file of the source of the world format here (package.eu07, a region file, a stored file, the index of a scenario, a profile of the rails), or open one "
		                   "with eu07-package <file>.");
		ImGui::SetCursorPosY(ImGui::GetWindowHeight() - ImGui::GetFrameHeightWithSpacing());
	}
	drawStatus();
	drawCloseQuestion();
	drawViewQuestion();
	ImGui::End();
}

void Window::drawToolbar() {
	ImGui::BeginDisabled(false == m_document.Dirty());
	if (ImGui::Button("Save"))
		save();
	ImGui::SameLine();
	if (ImGui::Button("Revert")) {
		m_document.Revert();
		m_eventView.Reset();
		m_recordView.Reset();
		m_prefabView.Reset();
		m_editing = false;
		refreshText();
		setStatus("The edits are dropped.", false);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (m_opened && holdsEvents(m_document)) {
		auto view{static_cast<int>(m_view)};
		constexpr std::array<char const *, 4> names{"Text", "Events", "Records", "Prefabs"};
		for (std::size_t index = 0; index < names.size(); ++index) {
			if (ImGui::RadioButton(names[index], &view, static_cast<int>(index)))
				requestView(static_cast<View>(view));
			ImGui::SameLine();
		}
	}
	if (m_opened)
		ImGui::TextUnformatted(PathText(m_document.Path()).c_str());
	ImGui::Separator();
}

void Window::drawTree() {
	ImGui::BeginChild("tree", ImVec2{0.f, paneHeight()}, ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
	auto const &nodes{m_document.Nodes()};
	// the node selected other than by a click (opening a region file, a test) is brought into view
	if (m_scrollTreeToSelected) {
		auto const row{std::ranges::find(m_visible, m_selected) - m_visible.begin()};
		ImGui::SetScrollY(std::max(0.f, static_cast<float>(row) * ImGui::GetTextLineHeightWithSpacing() - ImGui::GetWindowHeight() * .3f));
		m_scrollTreeToSelected = false;
	}
	auto const indent{ImGui::GetStyle().IndentSpacing};
	auto const start{ImGui::GetCursorPosX()};
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_visible.size()));
	std::size_t clicked{nodes.size()};
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_visible[static_cast<std::size_t>(row)]};
			auto const &node{nodes[index]};
			ImGui::SetCursorPosX(start + indent * static_cast<float>(node.depth));
			auto const label{std::format("{}{}{}##{}", foldMark(node, m_expanded[index] != 0), m_document.Edited(node) ? "* " : "", node.label, index)};
			if (ImGui::Selectable(label.c_str(), index == m_selected))
				clicked = index;
		}
	}
	ImGui::EndChild();
	if (clicked == nodes.size())
		return;
	// a click on the region file selected folds it or opens it
	if (clicked == m_selected && nodes[clicked].type == NodeType::regionFile) {
		m_expanded[clicked] = m_expanded[clicked] != 0 ? 0 : 1;
		refreshVisible();
		return;
	}
	Select(clicked);
	m_scrollTreeToSelected = false;
}

void Window::drawTextPane() {
	if (m_document.Nodes().empty())
		return;
	auto const &node{m_document.Nodes()[m_selected]};
	auto const readOnly{m_document.NodeReadOnly(node)};
	ImGui::TextUnformatted(node.label.c_str());
	ImGui::SameLine();
	ImGui::TextColored(quietColour, "%s", m_document.NodeIsCp1250(node) ? "Windows-1250" : "UTF-8");
	ImGui::SameLine();
	if (false == readOnly.empty()) {
		ImGui::TextColored(quietColour, "(read only)");
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", readOnly.c_str());
	}
	else if (m_editing) {
		if (ImGui::Button("Done"))
			m_editing = false;
	}
	else if (ImGui::Button("Edit")) {
		BeginEdit();
	}
	ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * .5f);
	if (m_focusSearch) {
		ImGui::SetKeyboardFocusHere();
		m_focusSearch = false;
	}
	if (InputText("##search", m_query, ImGuiInputTextFlags_EnterReturnsTrue))
		goToMatch(m_match + 1);
	if (ImGui::IsItemEdited())
		Search(m_query);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##previous", ImGuiDir_Up))
		goToMatch(m_match + m_matches.size() - 1);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##next", ImGuiDir_Down))
		goToMatch(m_match + 1);
	ImGui::SameLine();
	if (m_query.empty())
		ImGui::TextColored(quietColour, "Ctrl+F: search, F3: next");
	else if (m_matches.empty())
		ImGui::TextColored(quietColour, "not found");
	else
		ImGui::Text("%zu of %zu%s", m_match + 1, m_matches.size(), m_matches.size() == matchLimit ? "+" : "");
	if (m_document.Kind() == FileKind::railProfile && node.type == NodeType::file)
		DrawRailProfile(m_document.ProfilePoints(), std::min(320.f, paneHeight() * .5f));
	if (m_editing)
		drawEditor();
	else
		drawTextLines();
}

void Window::EditText(std::string_view const text) {
	if (false == m_editing)
		return;
	m_editBuffer = text;
	takeEdit();
}

void Window::takeEdit() {
	if (auto const failure{m_document.Edit(m_document.Nodes()[m_selected], m_editBuffer)}; false == failure.empty())
		setStatus(std::format("The edit isn't taken: {}", failure), true);
	else
		setStatus(m_document.Dirty() ? "Edited, not saved (Ctrl+S)." : "As saved.", false);
	refreshText();
}

void Window::drawEditor() {
	if (InputMultiline("##edit", m_editBuffer, ImVec2{-FLT_MIN, paneHeight()}, ImGuiInputTextFlags_AllowTabInput))
		takeEdit();
}

void Window::drawTextLines() {
	ImGui::BeginChild("text", ImVec2{0.f, paneHeight()}, ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar);
	auto const lineHeight{ImGui::GetTextLineHeightWithSpacing()};
	if (m_scrollToLine >= 0) {
		ImGui::SetScrollY(std::max(0.f, static_cast<float>(m_scrollToLine) * lineHeight - ImGui::GetWindowHeight() * .4f));
		m_scrollToLine = -1;
	}
	auto const matchLine{m_matches.empty() ? m_lineStarts.size() : static_cast<std::size_t>(std::ranges::upper_bound(m_lineStarts, m_matches[m_match]) - m_lineStarts.begin() - 1)};
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_lineStarts.size()), lineHeight);
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const line{static_cast<std::size_t>(row)};
			auto const begin{m_lineStarts[line]};
			auto end{line + 1 < m_lineStarts.size() ? m_lineStarts[line + 1] : m_text.size()};
			while (end > begin && (m_text[end - 1] == '\n' || m_text[end - 1] == '\r'))
				--end;
			if (line == matchLine) {
				auto const corner{ImGui::GetCursorScreenPos()};
				ImGui::GetWindowDrawList()->AddRectFilled(corner, ImVec2{corner.x + ImGui::GetContentRegionAvail().x + ImGui::GetScrollX(), corner.y + lineHeight}, matchColour);
			}
			ImGui::TextUnformatted(m_text.data() + begin, m_text.data() + end);
		}
	}
	ImGui::EndChild();
}

void Window::drawStatus() const {
	if (m_document.Dirty()) {
		ImGui::TextColored(errorColour, "Not saved.");
		ImGui::SameLine();
	}
	if (m_statusError)
		ImGui::TextColored(errorColour, "%s", m_status.c_str());
	else
		ImGui::TextUnformatted(m_status.c_str());
}

void Window::drawCloseQuestion() {
	if (m_askClose) {
		ImGui::OpenPopup("Edits not saved");
		m_askClose = false;
	}
	if (false == ImGui::BeginPopupModal("Edits not saved", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(m_pendingOpen.has_value() ? "The file has edits that aren't saved. Save them before another file opens?" : "The file has edits that aren't saved.");
	if (auto const pending{pendingView()}; false == pending.empty())
		ImGui::TextColored(errorColour, "Also %s: nothing is saved until it is applied or cancelled; Don't save drops it.", pending.c_str());
	if (ImGui::Button("Save")) {
		save();
		// a form not applied keeps the save from happening (save()): the window stays, with the form and the edits
		answerQuestion(false == m_document.Dirty() && pendingView().empty());
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Don't save")) {
		m_document.Revert();
		m_eventView.Reset();
		m_recordView.Reset();
		m_prefabView.Reset();
		answerQuestion(true);
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel")) {
		m_pendingOpen.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void Window::requestView(View const view) {
	if (view == m_view)
		return;
	if (pendingView().empty()) {
		showView(view);
		return;
	}
	m_askedView = view;
	m_askView = true;
}

void Window::drawViewQuestion() {
	if (m_askView) {
		ImGui::OpenPopup("Form not applied");
		m_askView = false;
	}
	if (false == ImGui::BeginPopupModal("Form not applied", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::Text("%s. Drop it and change the view?", pendingView().c_str());
	if (ImGui::Button("Drop it")) {
		if (m_askedView.has_value())
			showView(*m_askedView);
		m_askedView.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Keep editing")) {
		m_askedView.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void Window::answerQuestion(bool const goOn) {
	auto const pending{std::exchange(m_pendingOpen, std::nullopt)};
	if (false == goOn)
		return;
	if (pending.has_value())
		Open(*pending);
	else
		m_closeConfirmed = true;
}

} // namespace package_tool
