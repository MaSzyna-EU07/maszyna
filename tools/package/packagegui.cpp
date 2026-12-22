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
#include <cmath>
#include <format>
#include <utility>

#include "application/uistyle.h"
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
constexpr ImU32 white{IM_COL32(255, 255, 255, 255)};
// what is behind the islands, on the dark and on the light panels
constexpr ImVec4 darkBackdrop{.055f, .063f, .078f, 1.f};
constexpr ImVec4 lightBackdrop{.894f, .910f, .933f, 1.f};

char lower(char const letter) {
	return static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
}

// the triangle of a region file, folded or open, in the row drawn last, ahead of its label
void drawFold(bool const expanded) {
	auto const min{ImGui::GetItemRectMin()};
	auto const middle{(min.y + ImGui::GetItemRectMax().y) * .5f};
	auto const x{min.x + Scaled(12.f)};
	auto const r{Scaled(3.5f)};
	auto &list{*ImGui::GetWindowDrawList()};
	auto const colour{ImGui::GetColorU32(ImGuiCol_TextDisabled)};
	if (expanded)
		list.AddTriangleFilled({x - r, middle - r * .6f}, {x + r, middle - r * .6f}, {x, middle + r * .8f}, colour);
	else
		list.AddTriangleFilled({x - r * .6f, middle - r}, {x + r * .8f, middle}, {x - r * .6f, middle + r}, colour);
}

// an item of the capsule: its text, a dot of the colour or a picture ahead of it, the cap of its key after it
struct CapsuleItem {
	char const *label;
	char const *key{nullptr};
	// the colour as 0xRRGGBB it is filled with when chosen, and its dot otherwise; below 0 for none
	int accent{-1};
	bool chosen{false};
	bool enabled{true};
	bool arrow{false};
};

ImU32 capsuleTextColour(CapsuleItem const &item, bool const hovered) {
	if (item.chosen)
		return white;
	if (false == item.enabled)
		return ImGui::GetColorU32(ImGuiCol_TextDisabled, .6f);
	return ImGui::GetColorU32(ImGuiCol_Text, hovered ? 1.f : .72f);
}

bool drawCapsuleItem(CapsuleItem const &item, float const height) {
	auto const pad{Scaled(12.f)};
	auto const picture{item.accent >= 0 || item.arrow ? Scaled(16.f) : 0.f};
	auto const textWidth{ImGui::CalcTextSize(item.label).x};
	auto const keyWidth{item.key == nullptr ? 0.f : Scaled(7.f) + ui_style::KeyCapWidth(item.key, CurrentLook().scale)};
	ImVec2 const size{2.f * pad + picture + textWidth + keyWidth, height};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(item.label, size) && item.enabled};
	auto const hovered{ImGui::IsItemHovered() && item.enabled};
	auto &list{*ImGui::GetWindowDrawList()};
	ImVec2 const end{position.x + size.x, position.y + size.y};
	auto const accent{item.accent >= 0 ? ImGui::GetColorU32(ui_style::Colour(item.accent, item.enabled ? 1.f : .4f)) : 0};
	if (item.chosen)
		list.AddRectFilled(position, end, accent, Scaled(10.f));
	else if (hovered)
		list.AddRectFilled(position, end, ImGui::GetColorU32(ImGuiCol_FrameBg), Scaled(10.f));
	auto const colour{capsuleTextColour(item, hovered)};
	auto const middle{position.y + height * .5f};
	auto x{position.x + pad};
	if (item.arrow)
		ui_style::DrawHistoryArrow(list, {x + Scaled(4.f), middle}, Scaled(6.f), false, colour, CurrentLook().scale);
	else if (item.accent >= 0)
		list.AddCircleFilled({x + Scaled(4.f), middle}, Scaled(3.5f), item.chosen ? white : accent);
	x += picture;
	list.AddText({x, std::round(middle - ImGui::GetFontSize() * .5f)}, colour, item.label);
	if (item.key != nullptr)
		ui_style::DrawKeyCap(list, {x + textWidth + Scaled(7.f), middle}, item.key, colour, CurrentLook().scale);
	return clicked;
}

// a line between the groups of the capsule
void drawCapsuleLine(float const height) {
	ImGui::SameLine(0.f, Scaled(6.f));
	auto const position{ImGui::GetCursorScreenPos()};
	ImGui::GetWindowDrawList()->AddLine({position.x, position.y + height * .25f}, {position.x, position.y + height * .75f}, ImGui::GetColorU32(ImGuiCol_Separator), Scaled(1.f));
	ImGui::Dummy(ImVec2{Scaled(1.f), height});
	ImGui::SameLine(0.f, Scaled(6.f));
}

constexpr char const *saveDescription{"Writes the edits into the files they are of. The first copies of this session of the files replaced are kept: of a package beside its folder (.backup), of another "
                                      "file beside it (.bak). An edit in a form that isn't applied yet is not saved: the status line says so."};
constexpr char const *revertDescription{"Drops every edit since the file was opened or saved last, in all the views."};

// the files whose events the view of the events shows: a package, a region file
bool holdsEvents(Document const &document) {
	return document.Kind() == FileKind::package || document.Kind() == FileKind::region;
}

} // namespace

struct Window::ViewInfo {
	View view;
	char const *name;
	ui_style::Accent accent;
	char const *description;
};

std::span<Window::ViewInfo const> Window::views() {
	static constexpr std::array<ViewInfo, 4> all{
	    {{View::text, "Text", ui_style::blue, "The tree of the file: what the package says of itself, the files of its regions and their runs. The text of the run selected is searched and edited as it is."},
	     {View::events, "Events", ui_style::orange, "The events of the package as the game reads them, with a filter. The statement of the event selected is edited as text and checked by the game's parser; what names it is listed beside it."},
	     {View::records, "Records", ui_style::teal, "The statements which are records (events, memory cells and the others) as forms: a field for each value, checked as it is typed, with what the record names and who names it."},
	     {View::prefabs, "Prefabs", ui_style::violet, "The instances of the templates with the values of their parameters and the records they make, and the definitions of the templates."}}};
	return all;
}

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

void Window::revert() {
	m_document.Revert();
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_editing = false;
	refreshText();
	setStatus("The edits are dropped.", false);
}

void Window::RequestOpen(std::filesystem::path const &path) {
	if (false == m_document.Dirty()) {
		Open(path);
		return;
	}
	m_pendingOpen = path;
	m_askClose = true;
}

bool Window::RequestClose() {
	if (m_closeConfirmed || false == m_document.Dirty())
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
	auto const &shown{views()[static_cast<std::size_t>(m_view)]};
	ApplyLook(m_look, shown.accent.On(m_look.Dark()));
	drawMenu();
	auto const *const viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(viewport->WorkPos);
	ImGui::SetNextWindowSize(viewport->WorkSize);
	constexpr ImGuiWindowFlags flags{ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollWithMouse |
	                                 ImGuiWindowFlags_NoDocking};
	ImGui::PushStyleColor(ImGuiCol_WindowBg, m_look.Dark() ? darkBackdrop : lightBackdrop);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
	ImGui::Begin("eu07-package", nullptr, flags);
	ImGui::PopStyleVar(2);
	ImGui::PopStyleColor();
	shortcuts();
	auto const gap{Scaled(10.f)};
	auto const capsuleHeight{Scaled(44.f)};
	auto const statusHeight{RowHeight()};
	ImVec2 const origin{viewport->WorkPos.x + gap, viewport->WorkPos.y + gap};
	auto const width{viewport->WorkSize.x - 2.f * gap};
	drawCapsule({origin, {width, capsuleHeight}});
	auto const top{origin.y + capsuleHeight + gap};
	auto const statusTop{viewport->WorkPos.y + viewport->WorkSize.y - gap * .7f - statusHeight};
	drawView({{origin.x, top}, {width, statusTop - gap * .7f - top}});
	drawStatus({{origin.x, statusTop}, {width, statusHeight}});
	drawCloseQuestion();
	ImGui::End();
}

void Window::drawView(Area const &area) {
	if (false == m_opened) {
		BeginIsland("nofile", area);
		Heading("eu07-package", "No file is open");
		ImGui::TextWrapped("Drop a file of the source of the world format here (package.eu07, a region file, a stored file, the index of a scenario), or open one "
		                   "with eu07-package <file>.");
		EndIsland();
		return;
	}
	using enum View;
	if (m_view == events) {
		Report(m_eventView.Draw(m_document, area));
		return;
	}
	if (m_view == records) {
		Report(m_recordView.Draw(m_document, area));
		return;
	}
	if (m_view == prefabs) {
		Report(m_prefabView.Draw(m_document, area));
		return;
	}
	auto const [tree, pane]{SplitColumns("##textsplit", area, m_treeShare, Scaled(240.f))};
	drawTree(tree);
	drawTextPane(pane);
}

void Window::drawMenu() {
	if (false == ImGui::BeginMainMenuBar())
		return;
	if (ImGui::BeginMenu("File")) {
		if (ImGui::MenuItem("Save", "Ctrl+S", false, m_document.Dirty()))
			save();
		Describe("Save  [Ctrl+S]", saveDescription);
		if (ImGui::MenuItem("Revert", nullptr, false, m_document.Dirty()))
			revert();
		Describe("Revert", revertDescription);
		ImGui::EndMenu();
	}
	drawViewMenu();
	drawPaletteMenu();
	ImGui::EndMainMenuBar();
}

void Window::drawViewMenu() {
	if (false == ImGui::BeginMenu("View"))
		return;
	auto const several{m_opened && holdsEvents(m_document)};
	for (auto const &each : views()) {
		if (ImGui::MenuItem(each.name, nullptr, m_view == each.view, several))
			showView(each.view);
		Describe(each.name, each.description);
	}
	ImGui::Separator();
	auto const text{m_opened && m_view == View::text};
	if (ImGui::MenuItem("Find in the text", "Ctrl+F", false, text))
		m_focusSearch = true;
	Describe("Find in the text  [Ctrl+F]", "Goes to the search over the text of the node selected. The places found are counted, whatever the case of their letters.");
	if (ImGui::MenuItem("Next place", "F3", false, text && false == m_matches.empty()))
		goToMatch(m_match + 1);
	Describe("Next place  [F3]", "Goes to the next place of the text looked for; after the last one to the first.");
	if (ImGui::MenuItem("Previous place", "Shift+F3", false, text && false == m_matches.empty()))
		goToMatch(m_match + m_matches.size() - 1);
	Describe("Previous place  [Shift+F3]", "Goes to the place before of the text looked for; before the first one to the last.");
	ImGui::EndMenu();
}

void Window::drawPaletteMenu() {
	if (false == ImGui::BeginMenu("Colours"))
		return;
	struct Choice {
		Palette palette;
		char const *name;
		char const *description;
	};
	constexpr std::array<Choice, 3> choices{
	    {{Palette::asEditor, "As in the scenery editor", "The light or the dark palette, as chosen in the settings of the scenery editor; the dark one where the editor has its green or amber colours, or was never started."},
	     {Palette::dark, "Dark", "The dark palette, whatever the scenery editor has."},
	     {Palette::light, "Light", "The light palette, whatever the scenery editor has."}}};
	for (auto const &choice : choices) {
		if (ImGui::MenuItem(choice.name, nullptr, m_look.palette == choice.palette))
			m_look.palette = choice.palette;
		Describe(choice.name, choice.description);
	}
	ImGui::EndMenu();
}

void Window::drawCapsule(Area const &area) {
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2{Scaled(5.f), Scaled(5.f)});
	BeginIsland("capsule", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	ImGui::PopStyleVar();
	auto const height{ImGui::GetContentRegionAvail().y};
	if (m_opened && holdsEvents(m_document)) {
		drawCapsuleViews(height);
		drawCapsuleLine(height);
	}
	drawCapsuleActions(height);
	if (m_opened) {
		drawCapsuleLine(height);
		drawFileName(height);
	}
	EndIsland();
}

void Window::drawCapsuleViews(float const height) {
	auto next{m_view};
	for (auto const &each : views()) {
		if (each.view != View::text)
			ImGui::SameLine(0.f, Scaled(2.f));
		CapsuleItem const item{.label = each.name, .accent = each.accent.On(m_look.Dark()), .chosen = m_view == each.view};
		if (drawCapsuleItem(item, height))
			next = each.view;
		Describe(each.name, each.description);
	}
	if (next != m_view)
		showView(next);
}

void Window::drawCapsuleActions(float const height) {
	auto const dirty{m_document.Dirty()};
	auto const accent{views()[static_cast<std::size_t>(m_view)].accent.On(m_look.Dark())};
	if (drawCapsuleItem({.label = "Save", .key = "Ctrl+S", .accent = dirty ? accent : -1, .chosen = dirty, .enabled = dirty}, height))
		save();
	Describe("Save  [Ctrl+S]", saveDescription);
	ImGui::SameLine(0.f, Scaled(2.f));
	if (drawCapsuleItem({.label = "Revert", .enabled = dirty, .arrow = true}, height))
		revert();
	Describe("Revert", revertDescription);
}

void Window::drawFileName(float const height) const {
	auto const path{PathText(m_document.Path())};
	auto const readOnly{false == m_document.ReadOnly().empty()};
	auto const *const mark{readOnly ? "read only" : "edited, not saved"};
	auto const marked{readOnly || m_document.Dirty()};
	auto const markWidth{marked ? ImGui::CalcTextSize(mark).x + Scaled(20.f) : 0.f};
	auto const y{ImGui::GetCursorPosY() + std::round((height - ImGui::GetFontSize()) * .5f)};
	auto const right{ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x};
	ImGui::SetCursorPosY(y);
	ImGui::TextUnformatted(CutMiddle(path, ImGui::GetContentRegionAvail().x - markWidth - Scaled(6.f)).c_str());
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", path.c_str());
	if (false == marked)
		return;
	ImGui::SameLine();
	ImGui::SetCursorPos({right - markWidth + Scaled(12.f), y});
	ImGui::TextColored(readOnly ? QuietColour() : WarningColour(), "%s", mark);
	if (readOnly && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", m_document.ReadOnly().c_str());
}

void Window::drawTree(Area const &area) {
	auto const &nodes{m_document.Nodes()};
	BeginIsland("tree", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("Contents", PathText(m_document.Path().filename()));
	BeginRows("nodes");
	// the node selected other than by a click (opening a region file, a test) is brought into view
	if (m_scrollTreeToSelected) {
		ScrollToRow(std::ranges::find(m_visible, m_selected) - m_visible.begin());
		m_scrollTreeToSelected = false;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_visible.size()));
	std::size_t clicked{nodes.size()};
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_visible[static_cast<std::size_t>(row)]};
			auto const &node{nodes[index]};
			Row shown{.text = node.label, .detail = m_document.Edited(node) ? "edited" : "", .indent = Scaled(14.f) * static_cast<float>(node.depth + 1)};
			if (SelectableRow(static_cast<int>(index), shown, index == m_selected))
				clicked = index;
			if (node.type == NodeType::regionFile)
				drawFold(m_expanded[index] != 0);
		}
	}
	EndRows();
	EndIsland();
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

void Window::drawTextPane(Area const &area) {
	if (m_document.Nodes().empty())
		return;
	auto const &node{m_document.Nodes()[m_selected]};
	auto const readOnly{m_document.NodeReadOnly(node)};
	auto const kind{std::format("Text in {}{}", m_document.NodeIsCp1250(node) ? "Windows-1250" : "UTF-8", readOnly.empty() ? "" : ", read only")};
	BeginIsland("textpane", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	std::array<char const *, 1> const labels{m_editing ? "Done" : "Edit"};
	HeadingWithButtons(kind, node.label, labels, [this, &labels, &readOnly]() {
		ImGui::BeginDisabled(false == readOnly.empty());
		if (MainButton(labels.front(), readOnly.empty())) {
			if (m_editing)
				m_editing = false;
			else
				BeginEdit();
		}
		ImGui::EndDisabled();
		if (readOnly.empty())
			Describe(labels.front(), "Edits the text shown, as it is in the file. An edit is taken as it is typed and written with Save.");
		else if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", readOnly.c_str());
	});
	drawSearch();
	if (m_document.Kind() == FileKind::railProfile && node.type == NodeType::file)
		DrawRailProfile(m_document.ProfilePoints(), std::min(Scaled(260.f), ImGui::GetContentRegionAvail().y * .5f));
	if (m_editing)
		drawEditor();
	else
		drawTextLines();
	EndIsland();
}

void Window::drawSearch() {
	ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * .5f);
	if (m_focusSearch) {
		ImGui::SetKeyboardFocusHere();
		m_focusSearch = false;
	}
	if (InputTextHint("##search", "Search the text (Ctrl+F)", m_query, ImGuiInputTextFlags_EnterReturnsTrue))
		goToMatch(m_match + 1);
	if (ImGui::IsItemEdited())
		Search(m_query);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##previous", ImGuiDir_Up))
		goToMatch(m_match + m_matches.size() - 1);
	Describe("Previous place  [Shift+F3]", "Goes to the place before of the text looked for; before the first one to the last.");
	ImGui::SameLine();
	if (ImGui::ArrowButton("##next", ImGuiDir_Down))
		goToMatch(m_match + 1);
	Describe("Next place  [F3]", "Goes to the next place of the text looked for; after the last one to the first.");
	ImGui::SameLine();
	ImGui::AlignTextToFramePadding();
	if (m_query.empty())
		ImGui::TextDisabled("%zu lines", m_lineStarts.size());
	else if (m_matches.empty())
		ImGui::TextColored(WarningColour(), "not found");
	else
		ImGui::Text("%zu of %zu%s", m_match + 1, m_matches.size(), m_matches.size() == matchLimit ? "+" : "");
}

void Window::drawEditor() {
	PushMono();
	auto const typed{InputMultiline("##edit", m_editBuffer, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_AllowTabInput)};
	ImGui::PopFont();
	if (typed) {
		if (auto const failure{m_document.Edit(m_document.Nodes()[m_selected], m_editBuffer)}; false == failure.empty())
			setStatus(std::format("The edit isn't taken: {}", failure), true);
		else
			setStatus(m_document.Dirty() ? "Edited, not saved (Ctrl+S)." : "As saved.", false);
		refreshText();
	}
}

void Window::drawTextLines() {
	ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
	ImGui::BeginChild("text", ImVec2{0.f, 0.f}, ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_HorizontalScrollbar);
	ImGui::PopStyleColor();
	PushMono();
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
	ImGui::PopFont();
	ImGui::EndChild();
}

void Window::drawStatus(Area const &area) const {
	if (m_status.empty())
		return;
	// a caption as wide as its text, as the editor has at the bottom of its view
	auto const pad{Scaled(12.f)};
	auto const shown{CutMiddle(m_status, area.size.x - 2.f * pad)};
	auto &list{*ImGui::GetWindowDrawList()};
	auto const width{ImGui::CalcTextSize(shown.c_str()).x + 2.f * pad};
	list.AddRectFilled(area.min, {area.min.x + width, area.min.y + area.size.y}, ImGui::GetColorU32(ImGuiCol_WindowBg), area.size.y * .5f);
	ImGui::SetCursorScreenPos({area.min.x + pad, area.min.y + std::round((area.size.y - ImGui::GetFontSize()) * .5f)});
	ImGui::TextColored(m_statusError ? ErrorColour() : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%s", shown.c_str());
	if (shown != m_status && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", m_status.c_str());
}

void Window::drawCloseQuestion() {
	if (m_askClose) {
		ImGui::OpenPopup("Edits not saved");
		m_askClose = false;
	}
	if (false == ImGui::BeginPopupModal("Edits not saved", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(m_pendingOpen.has_value() ? "The file has edits that aren't saved. Save them before another file opens?" : "The file has edits that aren't saved.");
	ImGui::Spacing();
	if (MainButton("Save", true)) {
		save();
		answerQuestion(false == m_document.Dirty());
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Don't save")) {
		m_document.Revert();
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
