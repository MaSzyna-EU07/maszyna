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
#include <exception>
#include <format>
#include <functional>
#include <iostream>
#include <sstream>
#include <utility>

#include "application/uistyle.h"
#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packageprofileview.h"
#include "tools/package/packagetexts.h"
#include "utilities/utilities.h"
#include "world/worldsourcepaths.h"

namespace package_tool {

namespace {

namespace fs = std::filesystem;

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

// a node of the tree as a row: the name of the file a run is of, without its folder, and the number of the run; all of it in the tooltip
Row nodeRow(Node const &node) {
	Row row{.text = Message(node.label), .tooltip = Message(node.label)};
	constexpr std::string_view gap{"  "};
	auto const size{node.label.rfind(std::string{gap} + "(")};
	if (size == std::string::npos)
		return row;
	auto const name{node.label.substr(0, size)};
	if (node.type == NodeType::regionFile) {
		row.text = name;
		return row;
	}
	auto const at{name.find(gap)};
	if (node.type != NodeType::run || at == std::string::npos)
		return row;
	auto const path{name.substr(at + gap.size())};
	row.text = Text(path.substr(path.find_last_of('/') + 1));
	row.detail = Message(name.substr(0, at));
	return row;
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
	auto const *const label{Text(item.label)};
	auto const textWidth{ImGui::CalcTextSize(label).x};
	auto const keyWidth{item.key == nullptr ? 0.f : Scaled(7.f) + ui_style::KeyCapWidth(item.key, CurrentLook().scale)};
	ImVec2 const size{2.f * pad + picture + textWidth + keyWidth, height};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(item.label, size) && item.enabled};
	auto const hovered{ImGui::IsItemHovered() && item.enabled};
	auto &list{*ImGui::GetWindowDrawList()};
	ImVec2 const end{position.x + size.x, position.y + size.y};
	auto const alpha{item.enabled ? 1.f : .4f};
	auto const accent{item.accent >= 0 ? ImGui::GetColorU32(ui_style::Colour(item.accent, alpha)) : 0};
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
	list.AddText({x, std::round(middle - ImGui::GetFontSize() * .5f)}, colour, label);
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

constexpr char const *saveDescription{"Writes all your changes to the disk. A copy of each file as it was is kept, beside the folder of the package (.backup) or beside the file (.bak). Changes in a form which "
                                      "you haven't applied yet aren't saved."};
constexpr char const *revertDescription{"Drops all the changes made since the file was opened or saved, in every view."};
constexpr char const *findDescription{"Looks for a word in the text shown, whatever the case of its letters."};
constexpr char const *nextDescription{"Goes to the next place where the word is; after the last one to the first."};
constexpr char const *previousDescription{"Goes to the place before; before the first one to the last."};
constexpr char const *nothingChanged{"Nothing has been changed yet."};

// the files whose events the view of the events shows: a package, a region file
bool holdsEvents(Document const &document) {
	return document.Kind() == FileKind::package || document.Kind() == FileKind::region;
}

// whether the file keeps its objects as objects, though not in the newest version: the writer gives a file the lowest one which holds
// what is in it
bool keepsObjects(Document const &document) {
	return document.FormatVersion() >= static_cast<int>(world_source_binary::record_version);
}

// the version of the format of the file, for its place beside the name; the newest one with it where the file is older
std::string formatText(Document const &document) {
	auto const version{document.FormatVersion()};
	if (version == 0)
		return Text("format: text");
	auto const latest{document.LatestVersion()};
	if (keepsObjects(document))
		return Format("format {}", latest);
	auto const versions{latest > version ? std::format("{}-{}", version, latest) : std::format("{}", version)};
	return document.Outdated() ? Format("format {}, newest {}", versions, document.NewestVersion()) : Format("format {}", versions);
}

std::string formatHelp(Document const &document) {
	if (document.FormatVersion() == 0)
		return Text("This file is kept as text, as it was before the binary format.");
	if (keepsObjects(document) && document.LatestVersion() > document.FormatVersion())
		return Format("The file keeps its objects as objects. Some files of this package are of version {}, which is enough for what they hold.", document.FormatVersion());
	if (keepsObjects(document))
		return Text("The file keeps its objects as objects.");
	if (document.Outdated())
		return Text(document.LatestVersion() > document.FormatVersion() ? "The files of this package are of different versions of the format, and the older ones keep text. A save writes them all in the newest one."
		                                                                : "An older version of the format, which keeps its objects as text. A save writes the whole package in the newest one.");
	return Text("The newest version of the format for this kind of file. A save keeps it.");
}

// whether a problem is one of a file newer than the program
bool fromNewer(std::string_view const problem) {
	return problem.find("newer than this build reads") != std::string_view::npos || problem.find("this build doesn't know") != std::string_view::npos;
}

// the text of the node; the description the tool makes of the file itself, line by line in the language of the window
std::string shownText(Document const &document, Node const &node) {
	auto text{document.NodeText(node)};
	if (node.type != NodeType::header || false == PolishShown())
		return text;
	std::string shown;
	std::istringstream lines{text};
	std::string line;
	while (std::getline(lines, line))
		shown += Message(line) + "\n";
	return shown;
}

} // namespace

struct Window::ViewInfo {
	View view;
	char const *name;
	ui_style::Accent accent;
	char const *description;
};

std::span<Window::ViewInfo const> Window::views() {
	using enum View;
	static constexpr std::array<ViewInfo, 5> all{
	    {{records, "Objects", ui_style::teal, "Everything this package describes field by field: events, memory cells, tracks and others. Choose one to change its fields, or add a new one."},
	     {events, "Events", ui_style::orange, "All the events of this package. Choose one to change what it does and to see what sets it off, or add a new one."},
	     {prefabs, "Prefabs", ui_style::violet, "Ready-made elements put into the scenery from templates (.inc), such as a level crossing or a signal. Change the values of one, or the template they are all made from."},
	     {script, "Script", ui_style::leaf, "The file as a script to write in, with its words in colours and what is wrong told as you type. What you write is kept in the file as it keeps it: as objects, or as the text."},
	     {text, "File contents", ui_style::blue, "What the file is made of, for the curious and for repairs: its header, its regions and the text the game reads of each part. For everyday changes use the other views."}}};
	return all;
}

void Window::Open(std::filesystem::path const &path) {
	// the file open now stays open when the other can't be opened
	Document next;
	// what is made of the file as it opens is in the language shown
	ShowPolish(m_look.Polish());
	// the names of the one open aren't read on meanwhile: what the thread reads would be noted among the templates of the next
	m_names.Forget();
	m_uses.Forget();
	m_findingUses = false;
	m_namesOf = {};
	if (auto const failure{next.Open(path)}; false == failure.empty()) {
		setStatus(failure, true);
		readNames();
		return;
	}
	m_document = std::move(next);
	// a question about the template of the file before isn't one of this
	m_askUses = false;
	m_goOnAfterUses = false;
	m_templateUses.clear();
	m_scenarioUses.clear();
	m_usesFailures.clear();
	m_opened = true;
	m_editing = false;
	m_view = View::text;
	if (m_document.Kind() == FileKind::package)
		m_view = View::records;
	else if (m_document.HoldsScript() || m_document.Kind() == FileKind::region)
		m_view = View::script;
	m_scriptChanged.reset();
	m_scriptRegion.reset();
	m_scriptView.SetText({});
	m_toPutRight.clear();
	auto const stored{m_document.Kind() == FileKind::stored || m_document.HoldsRecords()};
	m_scriptView.SetWasThere(stored && m_document.ReadOnly().empty() ? std::function<bool(std::string_view)>{[this](std::string_view const statement) { return m_document.WasText(statement); }} : nullptr);
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_profileView.Reset();
	m_structureView.Reset();
	m_expanded.assign(m_document.Nodes().size(), 0);
	for (std::size_t node = 0; node < m_document.Nodes().size(); ++node) {
		if (auto const &item{m_document.Nodes()[node]}; item.type == NodeType::regionFile)
			m_expanded[node] = (m_document.Kind() == FileKind::region || m_document.Regions()[item.index].runs.size() <= unfoldedRuns) ? 1 : 0;
	}
	refreshVisible();
	auto const viewed{m_document.ReadOnly().empty() || m_document.Kind() == FileKind::text};
	setStatus(viewed ? std::string{"The file is open."} : std::format("Only to read: {}", m_document.ReadOnly()), false);
	Select(m_document.FirstNode());
	loadScript();
}

void Window::requestView(View const view) {
	if (view != m_view && editorDone())
		leaveForms([this, view]() { showView(view); });
}

void Window::leaveForms(std::function<void()> go) {
	if (pendingView().empty())
		go();
	else
		m_leave.Ask(std::move(go), false == m_prefabView.TemplateEdited());
}

void Window::drawLeaveQuestion() {
	auto const answer{m_leave.Draw()};
	if (answer == LeaveQuestion::Answer::none)
		return;
	auto const go{m_leave.Take()};
	if (answer == LeaveQuestion::Answer::apply) {
		using enum View;
		if (m_view == events)
			Report(m_eventView.ApplyPending(m_document));
		else if (m_view == records)
			Report(m_recordView.Apply(m_document));
		else
			Report(m_prefabView.Apply(m_document));
		// refused: the form stays
		if (false == pendingView().empty())
			return;
	}
	if (go)
		go();
}

bool Window::viewShown(View const view) const {
	if (view == View::text)
		return true;
	return holdsEvents(m_document) || (view == View::script && m_document.HoldsScript());
}

void Window::ShowScript() {
	showView(View::script);
}

void Window::TakeAndSave() {
	save();
}

void Window::ShowScriptOf(std::string_view const region) {
	showView(View::script);
	auto const &nodes{m_document.Nodes()};
	if (auto const found{std::ranges::find_if(nodes, [region](Node const &node) { return node.type == NodeType::regionFile && node.label.find(region) != std::string::npos; })}; found != nodes.end())
		Select(static_cast<std::size_t>(found - nodes.begin()));
	loadScript();
}

std::optional<std::size_t> Window::regionOf(std::size_t const node) const {
	auto const &nodes{m_document.Nodes()};
	for (auto each{node}; each < nodes.size(); --each) {
		if (nodes[each].type == NodeType::regionFile)
			return nodes[each].index;
		if (nodes[each].type != NodeType::run)
			break;
	}
	return std::nullopt;
}

void Window::loadScript() {
	m_scriptChanged.reset();
	m_scriptRefusal.clear();
	readNames();
	m_scriptRegion = holdsEvents(m_document) ? regionOf(m_selected) : std::nullopt;
	if (m_scriptRegion.has_value()) {
		m_scriptName = m_document.Kind() == FileKind::region ? PathText(m_document.Path().filename()) : m_document.Regions()[*m_scriptRegion].name;
		auto runs{m_document.RegionScript(*m_scriptRegion)};
		for (auto &run : runs)
			run.heading = Message(run.heading);
		m_scriptView.SetRuns(runs);
		return;
	}
	if (false == m_document.HoldsScript())
		return;
	m_scriptName = m_document.Nodes().back().label;
	if (m_document.ScriptIsStored() && false == m_document.ReadOnly().empty()) {
		// a scenario put together by the game, only to look at: its tracks point by point, its long lists folded
		m_scriptView.SetRuns({{{}, m_document.ScriptText()}}, true);
		return;
	}
	m_scriptView.SetText(m_document.ScriptText());
	if (m_document.Kind() != FileKind::prefab)
		return;
	auto const name{m_document.TemplateName()};
	m_scriptName = name.empty() ? std::format("{} {}", Text("template"), PathText(m_document.Path().stem())) : TemplateTitle(name);
	auto names{ParameterNames(m_scriptView.Current())};
	// the names their author gave go ahead of what their places say
	for (auto const &declaration : m_document.DeclaredParameters()) {
		if (declaration.number == 0 || declaration.name.empty())
			continue;
		names.resize(std::max<std::size_t>(names.size(), declaration.number));
		names[declaration.number - 1] = m_document.ShownName(declaration.name);
	}
	m_scriptView.SetParameters(std::move(names));
}

void Window::readNames() {
	std::pair const of{m_document.SceneryFolderOfScript(), m_document.SceneryFile()};
	if (of == m_namesOf)
		return;
	m_namesOf = of;
	m_names.Forget();
	if (false == of.second.empty())
		m_names.Begin([of](std::stop_token const &stop) { return ReadSceneryNames(of.first, of.second, stop); });
}

// what the threads have found, and what the script asks for
std::array<ScriptView *, 4> Window::scripts() {
	return {&m_scriptView, &m_recordView.ObjectScript(), &m_eventView.Form().ObjectScript(), &m_prefabView.TemplateScript()};
}

void Window::followScript() {
	auto const names{m_names.Result()};
	for (auto *const script : scripts()) {
		if (names != script->Names())
			script->SetNames(names);
		if (auto const asked{script->TakeAsked()}; asked.has_value()) {
			m_asking = script;
			answerScript(*asked);
		}
	}
	if (auto const found{m_uses.Result()}; m_findingUses && found != nullptr) {
		m_findingUses = false;
		auto uses{m_packageUses};
		uses.insert(uses.end(), found->begin(), found->end());
		m_asking->SetUses(std::move(uses));
	}
}

void Window::WaitForNames() {
	m_names.Wait();
	m_uses.Wait();
	followScript();
}

void Window::answerScript(ScriptView::Asked const &asked) {
	using enum ScriptView::Asked::What;
	if (asked.what == lineOfFile) {
		openAt(asked.file, asked.line);
		return;
	}
	auto const name{world_source_record::Lowered(asked.name)};
	auto const &records{m_document.Records().Records()};
	auto const named{std::ranges::find_if(records, [&name](RecordEntry const &entry) { return world_source_record::Lowered(entry.name) == name; })};
	if (asked.what == definition) {
		if (named != records.end()) {
			auto const record{static_cast<std::size_t>(named - records.begin())};
			if (m_asking == &m_scriptView)
				showInScript(record);
			else if (editorDone())
				leaveForms([this, record]() {
					showView(View::script);
					showInScript(record);
				});
			return;
		}
		if (auto const *const known{m_names.Result() == nullptr ? nullptr : m_names.Result()->Find(name)}; known == nullptr)
			setStatus(m_names.Result() == nullptr && false == m_namesOf.second.empty() ? "The names of the scenery are still being read." : std::format("Nothing is called \"{}\" here.", asked.name), true);
		else
			openAt(known->places.front().file, known->places.front().line);
		return;
	}
	// what uses it: the objects of the package, and the lines of the other files of the scenarios
	m_packageUses.clear();
	if (named != records.end()) {
		auto const record{static_cast<std::size_t>(named - records.begin())};
		for (auto const referrer : m_document.Records().Referrers(record))
			m_packageUses.emplace_back(m_document.RunLabel(records[referrer].source), 0, std::format("{}  {}", KindText(records[referrer].record), records[referrer].name));
	}
	m_findingUses = true;
	std::vector<std::string> files;
	if (auto const names{m_names.Result()}; names != nullptr) {
		files = names->Files();
		std::erase_if(files, [this](std::string const &file) { return world_source_record::Lowered(file) == world_source_record::Lowered(m_namesOf.second); });
	}
	constexpr std::size_t most{500};
	m_uses.Begin([folder = m_namesOf.first, files = std::move(files), wanted = asked.name](std::stop_token const &stop) { return FindNameUses(folder, files, wanted, most, stop); });
}

void Window::openAt(std::string const &file, std::size_t const line) {
	std::error_code error;
	auto path{world_source_paths::In(m_namesOf.first, file)};
	if (path.has_value() && false == fs::exists(*path, error))
		path = m_namesOf.first / "source" / "files" / fs::path{file + ".eu07"};
	if (false == path.has_value() || false == fs::exists(*path, error)) {
		setStatus(std::format("It is in \"{}\", line {}, which can't be opened here.", file, line), false);
		return;
	}
	m_openLine = line;
	m_openFile = *path;
	RequestOpen(*path);
}

std::optional<std::size_t> Window::recordInScript() const {
	auto const place{m_scriptRegion.has_value() ? m_scriptView.AtCursor() : std::nullopt};
	if (false == place.has_value())
		return std::nullopt;
	auto const runs{m_document.RegionRuns(*m_scriptRegion)};
	return place->run < runs.size() ? m_document.RecordAt(runs[place->run], place->offset) : std::nullopt;
}

void Window::showInScript(std::size_t const record) {
	auto const run{m_document.Records().Records()[record].source};
	auto const &nodes{m_document.Nodes()};
	auto const node{std::ranges::find_if(nodes, [run](Node const &each) { return each.type == NodeType::run && each.index == run; })};
	if (node == nodes.end())
		return;
	Select(static_cast<std::size_t>(node - nodes.begin()));
	loadScript();
	if (false == m_scriptRegion.has_value())
		return;
	auto const runs{m_document.RegionRuns(*m_scriptRegion)};
	m_scriptView.GoToWritten({static_cast<std::size_t>(std::ranges::find(runs, run) - runs.begin()), m_document.ScriptPlace(record)});
}

std::string Window::takeScript() {
	// a change of this very frame, which drawing the script would see
	if (m_scriptView.TakeChanged()) {
		m_scriptChanged = std::chrono::steady_clock::now();
		m_scriptRefusal.clear();
	}
	// one refused stays a change, and isn't tried again until something else is typed
	if (false == m_scriptChanged.has_value() || false == m_scriptRefusal.empty())
		return m_scriptRefusal;
	m_scriptRefusal = m_scriptRegion.has_value() ? m_document.EditRegionScript(*m_scriptRegion, m_scriptView.WrittenRuns()) : m_document.EditScript(m_scriptView.Written());
	if (m_scriptRefusal.empty())
		m_scriptChanged.reset();
	return m_scriptRefusal;
}

void Window::selectRegion(std::size_t const region) {
	auto const &nodes{m_document.Nodes()};
	auto const node{std::ranges::find_if(nodes, [region](Node const &each) { return each.type == NodeType::regionFile && each.index == region; })};
	if (node != nodes.end())
		Select(static_cast<std::size_t>(node - nodes.begin()));
}

bool Window::drawScriptTree(Area &script) {
	auto const [tree, pane]{SplitColumns("##scripttree", script, m_treeShare, Scaled(240.f))};
	auto const before{m_selected};
	drawTree(tree);
	if (auto const region{regionOf(m_selected)}; region != m_scriptRegion) {
		if (scriptDone())
			loadScript();
		else if (m_scriptRegion.has_value())
			selectRegion(*m_scriptRegion);
	}
	if (false == m_scriptRegion.has_value()) {
		drawTextPane(pane);
		return false;
	}
	// a fragment chosen in the tree comes to the top
	if (auto const &node{m_document.Nodes()[m_selected]}; m_selected != before && node.type == NodeType::run) {
		auto const runs{m_document.RegionRuns(*m_scriptRegion)};
		m_scriptView.GoToRun(static_cast<std::size_t>(std::ranges::find(runs, node.index) - runs.begin()));
	}
	script = pane;
	return true;
}

char const *Window::scriptKind() const {
	if (m_document.Kind() == FileKind::prefab)
		return "Script of a template: this is how it is written, the file keeps objects";
	if (m_document.ScriptIsStored() || m_document.HoldsRecords())
		return "Script: this is how you write it, the file keeps objects";
	return holdsEvents(m_document) ? "Script of a part of the map" : "Script: a text file";
}

void Window::drawScript(Area const &area) {
	auto script{area};
	if (holdsEvents(m_document) && false == drawScriptTree(script))
		return;
	if (m_document.Kind() == FileKind::text) {
		auto const height{ImGui::GetFrameHeight() + 2.f * ImGui::GetStyle().WindowPadding.y};
		drawTextFileNote({script.min, {script.size.x, height}});
		auto const gap{ImGui::GetStyle().ItemSpacing.y + Scaled(4.f)};
		script.min.y += height + gap;
		script.size.y -= height + gap;
	}
	auto const *const kind{scriptKind()};
	// the file may wait for an answer about the one open
	if (m_openLine > 0 && m_document.Path() == m_openFile)
		m_scriptView.GoToLine(std::exchange(m_openLine, 0));
	// a fragment the document can't take an edit of makes the whole script one to read, and says why
	auto const readOnly{m_scriptRegion.has_value() ? m_document.RegionReadOnly(*m_scriptRegion) : std::string{}};
	m_scriptView.Draw(readOnly.empty() ? std::string{Text(kind)} : std::format("{}. {}", Text(kind), Message(std::format("Only to read: {}", readOnly))), m_scriptName, false == m_document.ReadOnly().empty() || false == readOnly.empty(), script);
	auto const now{std::chrono::steady_clock::now()};
	if (m_scriptView.TakeChanged()) {
		m_scriptChanged = now;
		m_scriptRefusal.clear();
	}
	// a long text is taken in a pause of the typing
	if (m_scriptChanged.has_value() && m_scriptRefusal.empty() && now - *m_scriptChanged > std::chrono::milliseconds{400}) {
		if (auto const failure{takeScript()}; false == failure.empty())
			setStatus(std::format("This change can't be taken: {}", failure), true);
		else
			setStatus(m_document.Dirty() ? "Changed, not saved yet (Ctrl+S)." : "The same as on the disk.", false);
	}
}

void Window::askWhereUsed() {
	m_scriptName = TemplateTitle(m_document.TemplateName());
	m_newTemplate = m_scriptName;
	m_templateUses.clear();
	m_scenarioUses.clear();
	m_templateNames.clear();
	m_usesFailures.clear();
	m_otherUses = 0;
	if (auto const &stored{m_document.Stored()}; stored.has_value() && false == stored->file.empty()) {
		for (auto const &use : FindPackageUses(m_document.SceneryFolder(), stored->file, stored->before)) {
			if (use.uses > 0)
				m_templateUses.emplace_back(use.package, use.uses, use.older, false);
			else
				++m_otherUses;
		}
		m_scenarioUses = FindScenarioUses(m_document.SceneryFolder(), stored->file);
		m_templateNames = m_document.TakenTemplateNames();
		m_newTemplate = TemplateTitle(ProposedTemplateName(m_document.SceneryFolder(), m_templateNames, stored->file, stored->definition));
	}
	m_askUses = false == m_templateUses.empty() || false == m_scenarioUses.empty();
	setStatus(m_askUses ? "Saved as a new template." : "Saved as a new template. Nothing in this folder uses the one before.", false);
}

std::string Window::NewTemplateFault() const {
	if (false == m_document.Stored().has_value())
		return "a template needs a name";
	return TemplateNameFault(m_document.SceneryFolder(), m_templateNames, TemplateFile(m_newTemplate), m_document.Stored()->definition);
}

void Window::PointTemplateUses() {
	if (false == NewTemplateFault().empty())
		return;
	std::vector<std::filesystem::path> packages;
	for (auto const &use : m_templateUses) {
		if (use.chosen)
			packages.push_back(use.package);
	}
	// the threads read packages too, whose templates would be noted among those of the package saved
	m_names.Wait();
	m_uses.Wait();
	auto const stored{*m_document.Stored()};
	auto const result{RepointUses(stored.file, TemplateFile(m_newTemplate), stored.definition, packages)};
	m_saveNotes.Add(result.notes);
	m_usesFailures = result.failures;
	// the maps it failed for stay to be chosen again; the others are done with
	std::erase_if(m_templateUses, [&packages, &result](TemplateUses const &use) { return std::ranges::find(packages, use.package) != packages.end() && std::ranges::find(result.failed, use.package) == result.failed.end(); });
	if (result.packages > 0) {
		m_document.NameTemplate(TemplateFile(m_newTemplate));
		m_scriptName = m_newTemplate;
	}
	if (false == result.failures.empty())
		setStatus(std::format("Not everywhere: {}", result.failures.front()), true);
	else
		setStatus(std::format("The new template is used in {} places of {} maps. The files as they were are kept beside them (.backup).", result.instances, result.packages), false);
}

void Window::usesAnswered() {
	m_templateUses.clear();
	m_scenarioUses.clear();
	m_usesFailures.clear();
	m_showNotes = m_showNotes || false == m_saveNotes.Empty();
	if (std::exchange(m_goOnAfterUses, false))
		answerQuestion(true);
}

void Window::drawUsesQuestion() {
	auto const title{std::format("{}###uses", Text("Where is the changed template to be used?"))};
	if (m_scriptView.Settled() && std::exchange(m_askUses, false))
		ImGui::OpenPopup(title.c_str());
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(Text("It is saved as a new template beside the one before, and nothing uses it yet."));
	for (auto const &failure : m_usesFailures)
		Wrapped(ErrorColour(), Message(failure));
	ImGui::Spacing();
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(Text("Its name"));
	ImGui::SameLine();
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputText("##name", m_newTemplate, ImGuiInputTextFlags_None);
	auto const fault{NewTemplateFault()};
	ImGui::TextColored(fault.empty() ? QuietColour() : ErrorColour(), "%s", fault.empty() ? Text("The name is kept only once something uses the template.") : Message(fault).c_str());
	ImGui::TextDisabled("%s", Text("Choose the maps in which it replaces the one before. The others stay as they are."));
	ImGui::Spacing();
	for (std::size_t place = 0; place < m_templateUses.size(); ++place) {
		auto &use{m_templateUses[place]};
		ImGui::PushID(static_cast<int>(place));
		auto const label{Format("{}, uses: {}", PathText(use.package.filename()), use.uses)};
		ImGui::Checkbox(use.older ? std::format("{} ({})", label, Text("older format")).c_str() : label.c_str(), &use.chosen);
		ImGui::PopID();
	}
	if (std::ranges::any_of(m_templateUses, [](TemplateUses const &use) { return use.older && use.chosen; }))
		Wrapped(WarningColour(), Text("A map of an older format is saved whole in the newest one. Older versions of the game won't read it."));
	if (m_otherUses > 0)
		ImGui::TextDisabled("%s", Format("Maps with another template of this name, which stay as they are: {}", m_otherUses).c_str());
	if (false == m_scenarioUses.empty()) {
		// they go on using the one before, whatever is chosen
		ImGui::BeginDisabled();
		for (auto const &use : m_scenarioUses) {
			auto none{false};
			ImGui::PushID(use.scenario.c_str());
			ImGui::Checkbox(Format("{}, uses: {}", use.scenario, use.uses).c_str(), &none);
			ImGui::PopID();
		}
		ImGui::EndDisabled();
		ImGui::TextDisabled("%s", Text("A scenario can't be saved here yet: it goes on using the one before."));
	}
	ImGui::Spacing();
	auto const any{fault.empty() && std::ranges::any_of(m_templateUses, &TemplateUses::chosen)};
	ImGui::BeginDisabled(false == any);
	auto answered{false};
	if (MainButton("Use it there", any)) {
		PointTemplateUses();
		answered = m_usesFailures.empty();
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (PlainButton(m_usesFailures.empty() ? "Nowhere for now" : "Leave the others"))
		answered = true;
	if (answered)
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
	if (answered)
		usesAnswered();
}

void Window::showStatement(std::string_view const words) {
	if (m_view != View::script)
		showView(View::script);
	auto const &script{m_scriptView.Current()};
	for (auto const &part : script.Parts()) {
		std::string own;
		for (std::size_t word = 0; word < part.words.size(); ++word)
			own += std::format("{}{}", word == 0 ? "" : " ", script.Word(part, word));
		if (own != words)
			continue;
		m_scriptView.GoTo(part.begin + part.words.front().begin, part.end);
		return;
	}
}

void Window::drawErrorsQuestion() {
	auto const title{std::format("{}###errors", Text("Not saved yet"))};
	if (m_scriptView.Settled() && std::exchange(m_askErrors, false))
		ImGui::OpenPopup(title.c_str());
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(Format("Entries to put right before the file can be saved: {}", m_toPutRight.size()).c_str());
	ImGui::TextDisabled("%s", Text("The file keeps objects, and the game can't make one of these. What you wrote stays here in the window."));
	ImGui::Spacing();
	constexpr std::size_t mostShown{6};
	auto const width{Scaled(620.f)};
	for (std::size_t each = 0; each < std::min(m_toPutRight.size(), mostShown); ++each)
		ImGui::TextColored(ErrorColour(), "%s", CutMiddle(m_toPutRight[each], width).c_str());
	if (m_toPutRight.size() > mostShown)
		ImGui::TextDisabled("...");
	ImGui::Spacing();
	if (MainButton("Show the first one", true)) {
		showStatement(m_toPutRight.front());
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Close"))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void Window::AskToConvert() {
	std::error_code error;
	if (auto const stored{StoredFileOf(m_document.Path())}; false == stored.empty() && fs::exists(stored, error))
		m_askConvert = true;
	else
		ConvertOpened();
}

void Window::ConvertOpened() {
	auto const from{m_document.Path()};
	fs::path stored;
	if (auto const failure{ConvertTextFile(from, stored)}; false == failure.empty()) {
		setStatus(std::format("Not converted: {}", failure), true);
		return;
	}
	Open(stored);
	m_convertedFrom = from;
	m_showConverted = true;
	setStatus("Converted. The game uses the new file once the text file isn't there.", false);
}

void Window::drawConvertQuestion() {
	auto const title{std::format("{}###convert", Text("There is a converted file already"))};
	if (std::exchange(m_askConvert, false))
		ImGui::OpenPopup(title.c_str());
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(PathText(StoredFileOf(m_document.Path())).c_str());
	ImGui::TextDisabled("%s", Text("What was changed in it would be gone from it. The file as it is now is kept beside it (.bak)."));
	ImGui::Spacing();
	if (MainButton("Replace it", true)) {
		ConvertOpened();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Open the one there")) {
		Open(StoredFileOf(m_document.Path()));
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Cancel"))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void Window::drawConverted() {
	auto const title{std::format("{}###converted", Text("Converted"))};
	if (std::exchange(m_showConverted, false))
		ImGui::OpenPopup(title.c_str());
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(Text("This file is the converted one, and can be edited here."));
	ImGui::TextUnformatted(PathText(m_document.Path()).c_str());
	ImGui::Spacing();
	ImGui::TextColored(WarningColour(), "%s", Text("The game uses it only once the text file isn't there any more:"));
	ImGui::TextUnformatted(PathText(m_convertedFrom).c_str());
	ImGui::TextDisabled("%s", Text("The text file stays as it is. Until you take it away, the game goes on reading it."));
	ImGui::Spacing();
	if (MainButton("Close", true))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void Window::drawTextFileNote(Area const &area) {
	BeginIsland("textnote", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	auto const refusal{ConversionRefusal(m_document.Path())};
	ImGui::AlignTextToFramePadding();
	ImGui::TextColored(WarningColour(), "%s", Text("A text file: only to view."));
	ImGui::SameLine();
	ImGui::TextDisabled("%s", refusal.empty() ? Text("Editing is for files of objects (.eu07).") : Message(refusal).c_str());
	if (refusal.empty()) {
		auto const width{ImGui::CalcTextSize(Text("Convert to .eu07")).x + 2.f * ImGui::GetStyle().FramePadding.x};
		ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x - width);
		if (MainButton("Convert to .eu07", true))
			AskToConvert();
		Describe("Convert to .eu07", "Writes a file with the objects where the game looks for it (source/files of the scenery), and opens it. The text file stays as it is.");
	}
	EndIsland();
}

void Window::showView(View const view) {
	using enum View;
	auto const other{m_view != view};
	if (other && false == scriptDone())
		return;
	// the object chosen stays chosen between its form and its script
	std::optional<std::size_t> record;
	if (other && m_view == records && view == script)
		record = m_recordView.Selected();
	else if (other && m_view == script && view == records)
		record = recordInScript();
	m_view = viewShown(view) ? view : text;
	// another view may have changed what the script shows
	if (m_view == script && other)
		loadScript();
	if (m_view == script && record.has_value())
		showInScript(*record);
	m_editing = false;
	// what one view changed shows in the other: the text of the node with the edits of the events, the events with the edits of the
	// text, whose places among the events may have moved
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_profileView.Reset();
	m_structureView.Reset();
	refreshText();
	if (m_view == records && record.has_value())
		m_recordView.SelectRecord(m_document, *record);
}

void Window::ShowContents() {
	if (m_view != View::text)
		showView(View::text);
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
	// of any view: a save and another file end them all
	if (m_eventView.Pending(m_document))
		return "the changes of the event aren't applied";
	if (m_recordView.Pending())
		return "the changes of the object aren't applied";
	if (m_prefabView.Pending())
		return "the values of the prefab aren't applied";
	if (m_prefabView.TemplateEdited())
		return "the changes of the template aren't saved as a new one";
	if (m_profileView.Pending())
		return "the numbers of the profile can't be taken";
	if (false == m_scriptRefusal.empty())
		return "the text typed in the script can't be taken";
	return {};
}

bool Window::Changed() const {
	return m_document.Dirty() || m_scriptChanged.has_value() || m_scriptView.Changed() || false == pendingView().empty();
}

bool Window::scriptDone() {
	auto const failure{takeScript()};
	if (false == failure.empty())
		setStatus(std::format("The text you typed can't be taken: {}. Put it right first, or drop it with Undo all changes.", failure), true);
	return failure.empty();
}

bool Window::editorDone() {
	if (m_view == View::script)
		return scriptDone();
	if (false == m_editing || m_document.RefusedEdit().empty())
		return true;
	setStatus(std::format("The text you typed can't be taken: {}. Put it right first, or drop it with Undo all changes.", m_document.RefusedEdit()), true);
	return false;
}

std::string Window::unsavedText() const {
	auto text{m_document.UnsavedText()};
	auto const add{[&text](char const *const what, std::string const &typed) {
		if (false == typed.empty())
			text += std::format("// {}\n{}\n", Text(what), typed);
	}};
	// what the document has had no word of yet
	if (m_editing && false == m_document.RefusedEdit().empty())
		add("the text typed", m_editBuffer);
	// without a word of the script: the window may be ending on an exception of its own
	if (m_scriptChanged.has_value() || m_scriptView.Changed())
		add("the script", m_scriptView.Written());
	add("the event", m_eventView.Unsaved(m_document));
	add("the object", m_recordView.Unsaved());
	add("the prefab", m_prefabView.Unsaved(m_document));
	add("the profile", m_profileView.Unsaved());
	return text;
}

std::optional<std::filesystem::path> Window::Rescue(std::filesystem::path const &otherFolder) const {
	try {
		auto const text{unsavedText()};
		if (text.empty())
			return std::nullopt;
		// beside the file, or beside the folder of a package, which holds nothing but its own files
		if (auto const beside{FreePath(m_document.Kind() == FileKind::package ? m_document.Folder() : m_document.Path(), ".unsaved.txt")}; WriteFileWhole(beside, text))
			return beside;
		if (otherFolder.empty())
			return std::nullopt;
		std::filesystem::create_directories(otherFolder);
		auto const kept{FreePath(otherFolder / m_document.Path().filename(), ".unsaved.txt")};
		if (WriteFileWhole(kept, text))
			return kept;
	}
	catch (std::exception const &error) {
		// the program is ending already: nothing is left to do but say so
		std::cerr << "eu07-package: " << error.what() << "\n";
	}
	return std::nullopt;
}

std::string Window::saveBlocked() const {
	if (auto const refused{m_document.RefusedEdit()}; false == refused.empty())
		return Message(std::format("This change can't be taken: {}", refused));
	if (auto const pending{pendingView()}; false == pending.empty())
		return Message(std::format("{}. Apply or cancel them first.", pending));
	return m_document.Dirty() ? std::string{} : std::string{Text(nothingChanged)};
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
	// while the text is edited, as it is written: the document keeps the last one it could take
	if (m_editing)
		m_text = m_editBuffer;
	else
		m_text = m_document.Nodes().empty() ? std::string{} : shownText(m_document, m_document.Nodes()[m_selected]);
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

std::string Window::editBlocked(Node const &node) const {
	if (node.type == NodeType::run && m_document.HoldsRecords())
		return "This package keeps objects, and this text is made of them: change it under Objects or Events.";
	return m_document.NodeReadOnly(node);
}

bool Window::SearchEverywhere() {
	std::string query;
	std::ranges::transform(m_query, std::back_inserter(query), lower);
	auto const &nodes{m_document.Nodes()};
	if (query.empty() || nodes.empty())
		return false;
	// each part after the one shown, round to it again; a region file is the parts under it
	for (std::size_t step = 1; step <= nodes.size(); ++step) {
		auto const node{(m_selected + step) % nodes.size()};
		if (nodes[node].type == NodeType::regionFile)
			continue;
		if (auto const text{m_document.NodeText(nodes[node])}; std::ranges::search(text, query, {}, lower).empty())
			continue;
		Select(node);
		goToMatch(0);
		return true;
	}
	return false;
}

void Window::BeginEdit() {
	if (false == m_opened || false == editBlocked(m_document.Nodes()[m_selected]).empty())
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
	if (false == Changed() || false == scriptDone())
		return;
	// what was typed is taken back: the file is as it was, and isn't written, nor its format asked about
	if (false == Changed()) {
		setStatus({}, false);
		return;
	}
	saveNewest();
}

void Window::SaveNewest(bool const accepted) {
	m_formatAccepted = accepted;
	saveNewest();
}

void Window::saveNewest() {
	auto const accepted{std::exchange(m_formatAccepted, false)};
	if (false == scriptDone())
		return;
	// the save ends the forms: what isn't applied in one would be gone
	if (auto const pending{pendingView()}; false == pending.empty()) {
		setStatus(std::format("Not saved: {}. Apply or cancel them first.", pending), true);
		return;
	}
	// the threads read packages too, whose templates would be noted among those of this one while the check and the save read it again
	m_names.Wait();
	m_uses.Wait();
	if (m_document.Dirty())
		m_toPutRight = m_document.NewTexts();
	else
		m_toPutRight.clear();
	if (false == m_toPutRight.empty()) {
		m_askErrors = true;
		setStatus(std::format("Not saved yet: entries to put right: {}", m_toPutRight.size()), true);
		return;
	}
	// the version changes: what it means is told first. an edited definition is a file of its own, and the one before stays
	if (m_document.Kind() != FileKind::prefab && m_document.Outdated() && false == accepted) {
		m_askFormat = true;
		return;
	}
	if (auto const failure{m_document.SaveNewest()}; false == failure.empty()) {
		setStatus(std::format("Not saved: {}", failure), true);
		return;
	}
	savedAnew();
	m_saveNotes = m_document.Notes();
	if (m_opened && m_document.Kind() == FileKind::prefab)
		askWhereUsed();
	// with those of the maps, once it is answered what is to use the template
	m_showNotes = m_opened && false == m_askUses && false == m_saveNotes.Empty();
}

void Window::exportText() {
	if (false == takeScript().empty() || m_document.Dirty() || false == pendingView().empty()) {
		setStatus("Not exported: the export takes the package from the disk, so save your changes or drop them first.", true);
		return;
	}
	auto const out{ExportFolder(m_document.Folder())};
	if (auto const failure{UnpackPackage(m_document.Folder(), out)}; false == failure.empty())
		setStatus(std::format("Not exported: {}", failure), true);
	else
		setStatus(std::format("Exported as text into the folder {}", PathText(out)), false);
}

void Window::savedAnew() {
	auto const selected{m_selected};
	auto const expanded{m_expanded};
	m_expanded.assign(m_document.Nodes().size(), 0);
	std::copy_n(expanded.begin(), std::min(expanded.size(), m_expanded.size()), m_expanded.begin());
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_profileView.Reset();
	m_structureView.Reset();
	if (m_document.Nodes().empty()) {
		m_opened = false;
		setStatus("Saved, but the file can't be shown again.", true);
		return;
	}
	refreshVisible();
	Select(std::min(selected, m_document.Nodes().size() - 1));
	if (false == m_document.ReadOnly().empty()) {
		setStatus(std::format("Saved. Only to read from now on: {}", m_document.ReadOnly()), true);
		return;
	}
	std::string const status{m_document.Kind() == FileKind::package ? "Saved. The files as they were are kept beside the folder of the package (.backup)." : "Saved. The file as it was is kept beside it (.bak)."};
	if (m_document.MapFilesThere())
		setStatus(std::format("{} The map files of this package are there too: when the game compiles them again, this change is lost.", status), false);
	else
		setStatus(status, false);
}

void Window::revert() {
	m_document.Revert();
	loadScript();
	m_eventView.Reset();
	m_recordView.Reset();
	m_prefabView.Reset();
	m_profileView.Reset();
	m_structureView.Reset();
	m_editing = false;
	refreshText();
	setStatus("The changes are dropped.", false);
}

void Window::RequestOpen(std::filesystem::path const &path) {
	static_cast<void>(takeScript());
	if (false == m_document.Dirty() && pendingView().empty()) {
		Open(path);
		return;
	}
	m_pendingOpen = path;
	m_askClose = true;
}

bool Window::RequestClose() {
	static_cast<void>(takeScript());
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
		m_focusSearch = m_view == View::text;
	if (m_view == View::text && ImGui::IsKeyPressed(ImGuiKey_F3, false))
		goToMatch(io.KeyShift ? m_match + m_matches.size() - 1 : m_match + 1);
}

void Window::Draw() {
	auto const &shown{views()[static_cast<std::size_t>(m_view)]};
	auto const polish{PolishShown()};
	ApplyLook(m_look, shown.accent.On(m_look.Dark()));
	// the description of a file is made in the language it was shown in
	if (polish != PolishShown() && m_opened && false == m_editing)
		refreshText();
	// so are the headings and the names in a script
	// a text not taken stays, its headings in the language before
	if (polish != PolishShown() && m_opened && takeScript().empty())
		loadScript();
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
	followScript();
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
	drawFormatQuestion();
	drawLeaveQuestion();
	drawErrorsQuestion();
	drawUsesQuestion();
	drawConvertQuestion();
	drawConverted();
	drawSaveNotes();
	ImGui::End();
}

void Window::drawView(Area const &area) {
	if (false == m_opened) {
		BeginIsland("nofile", area);
		EmptyState("eu07-package", Text("No file is open"), Text("Drag a .eu07 file of a scenery here, or open one with this program: package.eu07 holds a part of the scenery, its events, tracks and prefabs."));
		EndIsland();
		return;
	}
	if (auto const &problem{m_document.Problem()}; false == problem.empty()) {
		BeginIsland("unreadable", area);
		EmptyState(Text("This file can't be opened"), PathText(m_document.Path().filename()), PathText(m_document.Path()));
		ImGui::Spacing();
		if (fromNewer(problem))
			Wrapped(WarningColour(), Text("It was probably written by a newer version of the game or of this program. Update this program to open it."));
		Wrapped(ErrorColour(), Message(problem));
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
	if (m_view == script) {
		drawScript(area);
		return;
	}
	auto const [tree, pane]{SplitColumns("##textsplit", area, m_treeShare, Scaled(240.f))};
	drawTree(tree);
	if (m_document.HoldsRecords()) {
		m_structureView.Draw(m_document, m_selected, pane);
		return;
	}
	if (false == profileShown()) {
		drawTextPane(pane);
		return;
	}
	if (m_editing) {
		drawTextPane(m_profileView.DrawOverText(m_editBuffer, pane));
		return;
	}
	Report(m_profileView.Draw(m_document, m_document.Nodes()[m_selected], pane));
	if (m_profileView.TextAsked()) {
		refreshText();
		BeginEdit();
	}
}

bool Window::profileShown() const {
	return m_document.Kind() == FileKind::railProfile && m_selected < m_document.Nodes().size() && m_document.Nodes()[m_selected].type == NodeType::file;
}

void Window::drawMenu() {
	if (false == ImGui::BeginMainMenuBar())
		return;
	auto const *const blocked{Changed() ? nullptr : nothingChanged};
	auto const unsavable{saveBlocked()};
	if (ImGui::BeginMenu(Text("File"))) {
		if (ImGui::MenuItem(Text("Save"), "Ctrl+S", false, unsavable.empty()))
			save();
		Describe("Save", saveDescription, unsavable.empty() ? nullptr : unsavable.c_str());
		auto const older{m_opened && m_document.Kind() == FileKind::package && m_document.Outdated() && m_document.ReadOnly().empty()};
		if (ImGui::MenuItem(Text("Save in the newest format"), nullptr, false, older))
			saveNewest();
		Describe("Save in the newest format", "Writes the whole package in the newest version of the format, without any other change. The files as they were are kept beside its folder (.backup).",
		         older ? nullptr : "This file is in the newest format already.");
		auto const package{m_opened && m_document.Kind() == FileKind::package};
		if (ImGui::MenuItem(Text("Export as .scm"), nullptr, false, package))
			exportText();
		Describe("Export as .scm", "Writes the package as text files into the folder exported/ of the scenery. The package itself stays as it is, and the game doesn't read the exported files.", package ? nullptr : "Only a package can be exported.");
		if (ImGui::MenuItem(Text("Undo all changes"), nullptr, false, Changed()))
			revert();
		Describe("Undo all changes", revertDescription, blocked);
		ImGui::EndMenu();
	}
	drawViewMenu();
	drawPaletteMenu();
	drawLanguageMenu();
	ImGui::EndMainMenuBar();
}

void Window::drawViewMenu() {
	if (false == ImGui::BeginMenu(Text("View")))
		return;
	for (auto const &each : views()) {
		auto const shown{m_opened && viewShown(each.view)};
		if (ImGui::MenuItem(Text(each.name), nullptr, m_view == each.view, shown))
			requestView(each.view);
		Describe(each.name, each.description, shown ? nullptr : "This file holds text alone: the other views are for a package.");
	}
	ImGui::Separator();
	auto const text{m_opened && m_view == View::text};
	auto const *const blocked{text ? nullptr : "Works in the view File contents."};
	if (ImGui::MenuItem(Text("Find"), "Ctrl+F", false, text))
		m_focusSearch = true;
	Describe("Find", findDescription, blocked);
	auto const found{text && false == m_matches.empty()};
	if (ImGui::MenuItem(Text("Next found"), "F3", false, found))
		goToMatch(m_match + 1);
	Describe("Next found", nextDescription, found ? nullptr : "Look for something in the view File contents first.");
	if (ImGui::MenuItem(Text("Previous found"), "Shift+F3", false, found))
		goToMatch(m_match + m_matches.size() - 1);
	Describe("Previous found", previousDescription, found ? nullptr : "Look for something in the view File contents first.");
	ImGui::EndMenu();
}

void Window::drawPaletteMenu() {
	if (false == ImGui::BeginMenu(Text("Look")))
		return;
	struct Choice {
		Palette palette;
		char const *name;
		char const *description;
	};
	constexpr std::array<Choice, 3> choices{
	    {{Palette::asEditor, "As in the scenery editor", "Light or dark, as you chose in the settings of the scenery editor. Dark where the editor has its older green or amber look."},
	     {Palette::dark, "Dark", "Always dark, whatever the scenery editor has."},
	     {Palette::light, "Light", "Always light, whatever the scenery editor has."}}};
	for (auto const &choice : choices) {
		if (ImGui::MenuItem(Text(choice.name), nullptr, m_look.settings.palette == choice.palette))
			m_look.settings.palette = choice.palette;
		Describe(choice.name, choice.description);
	}
	ImGui::EndMenu();
}

void Window::drawLanguageMenu() {
	if (false == ImGui::BeginMenu(Text("Language")))
		return;
	using enum Language;
	if (ImGui::MenuItem(Text("As in the game"), nullptr, m_look.settings.language == asGame))
		m_look.settings.language = asGame;
	Describe("As in the game", "The language set in the game, or the one of the system where the game isn't set up.");
	// each in its own language, so that it is found whatever the window speaks
	if (ImGui::MenuItem("Polski", nullptr, m_look.settings.language == polish))
		m_look.settings.language = polish;
	if (ImGui::MenuItem("English", nullptr, m_look.settings.language == english))
		m_look.settings.language = english;
	ImGui::EndMenu();
}

void Window::drawCapsule(Area const &area) {
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2{Scaled(5.f), Scaled(5.f)});
	BeginIsland("capsule", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	ImGui::PopStyleVar();
	auto const height{ImGui::GetContentRegionAvail().y};
	if (m_opened && (holdsEvents(m_document) || m_document.HoldsScript())) {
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
	auto first{true};
	for (auto const &each : views()) {
		if (false == viewShown(each.view))
			continue;
		if (false == std::exchange(first, false))
			ImGui::SameLine(0.f, Scaled(2.f));
		if (CapsuleItem const item{.label = each.name, .accent = each.accent.On(m_look.Dark()), .chosen = m_view == each.view};
		    drawCapsuleItem(item, height))
			next = each.view;
		Describe(each.name, each.description);
	}
	if (next != m_view)
		requestView(next);
}

void Window::drawCapsuleActions(float const height) {
	auto const dirty{Changed()};
	auto const accent{views()[static_cast<std::size_t>(m_view)].accent.On(m_look.Dark())};
	auto const unsavable{saveBlocked()};
	auto const ready{unsavable.empty()};
	if (drawCapsuleItem({.label = "Save", .key = "Ctrl+S", .accent = ready ? accent : -1, .chosen = ready, .enabled = ready}, height))
		save();
	Describe("Save", saveDescription, ready ? nullptr : unsavable.c_str());
	ImGui::SameLine(0.f, Scaled(2.f));
	if (drawCapsuleItem({.label = "Undo all changes", .enabled = dirty, .arrow = true}, height))
		revert();
	Describe("Undo all changes", revertDescription, dirty ? nullptr : nothingChanged);
}

void Window::drawFileName(float const height) const {
	auto const path{PathText(m_document.Path())};
	auto const readOnly{false == m_document.ReadOnly().empty()};
	auto const *const readMark{m_document.Kind() == FileKind::text ? "a text file: only to view" : "only to read"};
	auto const *const mark{Text(readOnly ? readMark : "not saved")};
	auto const marked{readOnly || m_document.Dirty()};
	auto const format{formatText(m_document)};
	auto const formatWidth{format.empty() ? 0.f : ImGui::CalcTextSize(format.c_str()).x + Scaled(20.f)};
	auto const markWidth{(marked ? ImGui::CalcTextSize(mark).x + Scaled(20.f) : 0.f) + formatWidth};
	auto const y{ImGui::GetCursorPosY() + std::round((height - ImGui::GetFontSize()) * .5f)};
	auto const right{ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x};
	ImGui::SetCursorPosY(y);
	ImGui::TextUnformatted(CutMiddle(path, ImGui::GetContentRegionAvail().x - markWidth - Scaled(6.f)).c_str());
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", path.c_str());
	if (false == format.empty()) {
		ImGui::SameLine();
		ImGui::SetCursorPos({right - formatWidth + Scaled(12.f), y});
		ImGui::TextColored(m_document.Outdated() && false == keepsObjects(m_document) ? WarningColour() : QuietColour(), "%s", format.c_str());
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", formatHelp(m_document).c_str());
	}
	if (false == marked)
		return;
	ImGui::SameLine();
	ImGui::SetCursorPos({right - markWidth + Scaled(12.f), y});
	ImGui::TextColored(readOnly ? QuietColour() : WarningColour(), "%s", mark);
	if (readOnly && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", Message(m_document.ReadOnly()).c_str());
}

void Window::drawTree(Area const &area) {
	auto const &nodes{m_document.Nodes()};
	BeginIsland("tree", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Contents"), PathText(m_document.Path().filename()), PathText(m_document.Path()));
	BeginRows("nodes");
	// the node selected other than by a click (opening a region file, a test) is brought into view
	std::optional<std::size_t> scrollTo;
	if (std::exchange(m_scrollTreeToSelected, false))
		scrollTo = static_cast<std::size_t>(std::ranges::find(m_visible, m_selected) - m_visible.begin());
	auto clicked{nodes.size()};
	DrawRows(m_visible.size(), scrollTo, [this, &nodes, &clicked](std::size_t const row) {
		auto const index{m_visible[row]};
		auto const &node{nodes[index]};
		auto shown{nodeRow(node)};
		if (m_document.Edited(node))
			shown.detail = Text("changed");
		shown.indent = Scaled(14.f) * static_cast<float>(node.depth + 1);
		if (SelectableRow(static_cast<int>(index), shown, index == m_selected))
			clicked = index;
		if (node.type == NodeType::regionFile)
			drawFold(m_expanded[index] != 0);
	});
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
	if (false == editorDone())
		return;
	Select(clicked);
	m_scrollTreeToSelected = false;
}

void Window::drawTextPane(Area const &area) {
	if (m_document.Nodes().empty())
		return;
	auto const &node{m_document.Nodes()[m_selected]};
	auto const readOnly{Message(editBlocked(node))};
	auto const *const encoding{m_document.NodeIsCp1250(node) ? "Windows-1250" : "UTF-8"};
	auto const kind{readOnly.empty() ? Format("Text ({})", encoding) : Format("Text ({}), only to read", encoding)};
	BeginIsland("textpane", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	std::array<char const *, 1> const labels{m_editing ? "Done" : "Edit"};
	HeadingWithButtons(kind, Message(node.label), {}, labels, [this, &labels, &readOnly]() {
		ImGui::BeginDisabled(false == readOnly.empty());
		if (MainButton(labels.front(), readOnly.empty())) {
			if (m_editing && editorDone()) {
				m_editing = false;
				refreshText();
			}
			else if (false == m_editing)
				BeginEdit();
		}
		ImGui::EndDisabled();
		Describe(labels.front(), "Lets you change the text by hand. Each change counts as you type it; Save writes it to the disk.", readOnly.empty() ? nullptr : readOnly.c_str());
	});
	if (m_editing && profileShown()) {
		if (auto const read{ReadProfileLines(m_editBuffer)}; false == read.fault.empty())
			Wrapped(ErrorColour(), Format("Point {}, line {}: {}", read.point + 1, read.line, Message(read.fault)));
	}
	drawSearch();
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
	auto everywhere{false};
	if (InputTextHint("##search", Text("Find in this part (Ctrl+F)"), m_query, ImGuiInputTextFlags_EnterReturnsTrue)) {
		if (m_matches.empty())
			everywhere = true;
		else
			goToMatch(m_match + 1);
	}
	if (ImGui::IsItemEdited())
		Search(m_query);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##previous", ImGuiDir_Up))
		goToMatch(m_match + m_matches.size() - 1);
	Describe("Previous found", previousDescription);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##next", ImGuiDir_Down))
		goToMatch(m_match + 1);
	Describe("Next found", nextDescription);
	ImGui::SameLine();
	ImGui::AlignTextToFramePadding();
	if (m_query.empty())
		ImGui::TextDisabled("%s", Format("lines: {}", m_lineStarts.size()).c_str());
	else if (m_matches.empty())
		ImGui::TextColored(WarningColour(), "%s", Text("not in this part"));
	else
		ImGui::Text("%s%s", Format("{} of {}", m_match + 1, m_matches.size()).c_str(), m_matches.size() == matchLimit ? "+" : "");
	// a file of one part has nowhere else to look
	if (m_query.empty() || m_editing || m_document.Nodes().size() < 3)
		return;
	ImGui::SameLine();
	if (PlainButton("Search everywhere"))
		everywhere = true;
	Describe("Search everywhere", "Goes to the next part of the file which has the word. Pressed again, it goes on to the one after.");
	if (everywhere && editorDone() && false == SearchEverywhere())
		setStatus(std::format("There is no \"{}\" anywhere in this file.", m_query), true);
}

void Window::drawEditor() {
	PushMono();
	auto const typed{InputMultiline("##edit", m_editBuffer, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_AllowTabInput)};
	ImGui::PopFont();
	if (typed)
		takeEdit();
}

void Window::EditText(std::string_view const text) {
	BeginEdit();
	if (false == m_editing)
		return;
	m_editBuffer = text;
	takeEdit();
}

void Window::takeEdit() {
	if (auto const failure{m_document.Edit(m_document.Nodes()[m_selected], m_editBuffer)}; false == failure.empty())
		setStatus(std::format("This change can't be taken: {}", failure), true);
	else
		setStatus(m_document.Dirty() ? "Changed, not saved yet (Ctrl+S)." : "The same as on the disk.", false);
	refreshText();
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
	auto const status{Message(m_status)};
	auto const shown{CutMiddle(status, area.size.x - 2.f * pad)};
	auto &list{*ImGui::GetWindowDrawList()};
	auto const width{ImGui::CalcTextSize(shown.c_str()).x + 2.f * pad};
	list.AddRectFilled(area.min, {area.min.x + width, area.min.y + area.size.y}, ImGui::GetColorU32(ImGuiCol_WindowBg), area.size.y * .5f);
	ImGui::SetCursorScreenPos({area.min.x + pad, area.min.y + std::round((area.size.y - ImGui::GetFontSize()) * .5f)});
	ImGui::TextColored(m_statusError ? ErrorColour() : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%s", shown.c_str());
	if (shown != status && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", status.c_str());
}

void Window::drawCloseQuestion() {
	auto const title{std::format("{}###notsaved", Text("Changes not saved"))};
	if (m_askClose) {
		ImGui::OpenPopup(title.c_str());
		m_askClose = false;
	}
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(Text(m_pendingOpen.has_value() ? "This file has changes you haven't saved. Save them before the other file opens?" : "This file has changes you haven't saved."));
	if (auto const pending{pendingView()}; false == pending.empty())
		ImGui::TextColored(WarningColour(), "%s", Format("Also {}: apply them first, a save leaves them out.", Message(pending)).c_str());
	ImGui::Spacing();
	if (MainButton("Save", true)) {
		save();
		// a template saved: first what is to use it, which the other file would leave unasked
		if (auto const saved{false == Changed()}; saved && m_askUses)
			m_goOnAfterUses = true;
		else
			answerQuestion(saved);
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Don't save")) {
		m_document.Revert();
		loadScript();
		m_eventView.Reset();
		m_recordView.Reset();
		m_prefabView.Reset();
		answerQuestion(true);
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Cancel")) {
		m_pendingOpen.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void Window::drawFormatQuestion() {
	auto const title{std::format("{}###format", Text("The format of the package will change"))};
	if (std::exchange(m_askFormat, false))
		ImGui::OpenPopup(title.c_str());
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted(Format("Saving changes the format from {} to {}. Older versions of the game won't read this package.", m_document.FormatVersion(), m_document.NewestVersion()).c_str());
	ImGui::TextDisabled("%s", Text("The files as they are now are kept beside the folder of the package (.backup)."));
	ImGui::Spacing();
	if (MainButton("Save", true)) {
		m_formatAccepted = true;
		saveNewest();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (PlainButton("Cancel"))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void Window::drawSaveNotes() {
	auto const title{std::format("{}###savenotes", Text("Saved: worth checking"))};
	if (std::exchange(m_showNotes, false))
		ImGui::OpenPopup(title.c_str());
	ImGui::SetNextWindowSize(ImVec2{Scaled(760.f), 0.f}, ImGuiCond_Always);
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_NoResize))
		return;
	auto const list{[](char const *id, std::vector<std::string> const &notes) {
		auto const lines{std::min(notes.size(), std::size_t{6})};
		ImGui::BeginChild(id, ImVec2{0.f, static_cast<float>(lines) * 2.f * ImGui::GetTextLineHeightWithSpacing() + 2.f * ImGui::GetStyle().WindowPadding.y}, ImGuiChildFlags_AlwaysUseWindowPadding);
		for (auto const &note : notes)
			Wrapped(QuietColour(), Message(IsDataUtf8(note) ? note : Cp1250ToUtf8(note)));
		ImGui::EndChild();
	}};
	auto const &[passed, readOtherwise, texts]{m_saveNotes};
	if (false == passed.empty()) {
		Wrapped(WarningColour(), Format("Words the game doesn't use: {}. They stay in a comment at their object. Some may be misspelt.", passed.size()));
		list("##passed", passed);
	}
	if (false == readOtherwise.empty()) {
		Wrapped(WarningColour(), Format("Words the game reads as something else: {}. The objects hold what the game reads, with the word in a comment.", readOtherwise.size()));
		list("##otherwise", readOtherwise);
	}
	if (false == texts.empty()) {
		Wrapped(WarningColour(), Format("Entries which couldn't become objects and stay text: {}.", texts.size()));
		list("##texts", texts);
	}
	ImGui::Spacing();
	if (MainButton("Close", true))
		ImGui::CloseCurrentPopup();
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
