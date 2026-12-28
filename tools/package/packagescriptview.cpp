/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagescriptview.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <charconv>
#include <cmath>
#include <format>
#include <iterator>
#include <ranges>
#include <tuple>
#include <utility>

#include "application/uistyle.h"
#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagetexts.h"

namespace package_tool {

namespace {

using namespace std::chrono_literals;

// typing within the time is undone in one step
constexpr auto oneEdit{900ms};
// the checks wait for a pause of the typing, then take a part of each frame
constexpr auto pauseOfTyping{180ms};
constexpr auto checksOfFrame{6ms};
constexpr std::size_t mostEdits{2000};

ImVec4 colourOf(WordClass const word) {
	using enum WordClass;
	auto const dark{CurrentLook().Dark()};
	switch (word) {
	case keyword:
		return ui_style::Colour(ui_style::blue.On(dark));
	case type:
		return ui_style::Colour(ui_style::violet.On(dark));
	case name:
		return ui_style::Colour(ui_style::teal.On(dark));
	case number:
		return ui_style::Colour(ui_style::orange.On(dark));
	case attribute:
		return ui_style::Colour(ui_style::gold.On(dark));
	case file:
		return ui_style::Colour(ui_style::leaf.On(dark));
	case parameter:
		return SlotColour();
	case quoted:
		return FineColour();
	default:
		return ImGui::GetStyleColorVec4(ImGuiCol_Text);
	}
}

ImVec4 severityColour(Severity const severity) {
	if (severity == Severity::error)
		return ErrorColour();
	return severity == Severity::warning ? WarningColour() : QuietColour();
}

// what the proposal does: "insert endevent", "multipel -> multiple", "remove none"
std::string fixText(Script const &script, ScriptFix const &fix) {
	auto const trimmed{[](std::string_view text) {
		auto const begin{std::min(text.find_first_not_of(" \t"), text.size())};
		text.remove_prefix(begin);
		return std::string{text.substr(0, text.find_last_not_of(" \t") + 1)};
	}};
	auto const before{trimmed(std::string_view{script.Text()}.substr(fix.begin, fix.end - fix.begin))};
	auto const now{trimmed(fix.text)};
	if (before.empty())
		return now.empty() ? Text("insert a space") : Format("insert \"{}\"", now);
	return now.empty() ? Format("remove \"{}\"", before) : Format(R"("{}" to "{}")", before, now);
}

// the text drawn over the input: one piece after another along its lines, each in its colour
class Pen {
public:
	Pen(Script const &script, ImDrawList &list, ImVec2 const origin, ImVec4 const &clip) : m_script{script}, m_list{list}, m_origin{origin}, m_clip{clip} {}

	// where the place is on the screen
	ImVec2 At(std::size_t const place) {
		auto const line{m_script.LineOf(place)};
		if (line != m_line || place < m_place) {
			m_line = line;
			m_place = m_script.LineStart(line);
			m_x = 0.f;
		}
		m_x += width(m_place, place);
		m_place = place;
		return {m_origin.x + m_x, m_origin.y + static_cast<float>(line) * m_height};
	}
	void Write(std::size_t begin, std::size_t const end, ImVec4 const &colour) {
		auto const &text{m_script.Text()};
		while (begin < end) {
			auto const lineEnd{std::min(text.find('\n', begin), end)};
			if (lineEnd > begin) {
				if (auto const position{At(begin)}; position.x < m_clip.z && position.y < m_clip.w && position.y + m_height > m_clip.y)
					m_list.AddText(position, ImGui::GetColorU32(colour), text.data() + begin, text.data() + lineEnd);
			}
			begin = lineEnd + 1;
		}
	}
	// a word of the window's own after the place, which isn't of the text
	void Note(std::size_t const place, std::string const &note) {
		auto const position{At(place)};
		auto colour{QuietColour()};
		colour.w *= .75f;
		m_list.AddText({position.x + Scaled(28.f), position.y}, ImGui::GetColorU32(colour), note.c_str());
	}
	// a wave under the words, on the first of their lines
	void Underline(std::size_t const begin, std::size_t end, ImVec4 const &colour) {
		auto const &text{m_script.Text()};
		end = std::min({end, text.find('\n', begin), text.size()});
		auto const from{At(begin)};
		auto const to{std::max(At(end).x, from.x + Scaled(6.f))};
		auto const step{Scaled(2.f)};
		auto const bottom{from.y + m_height - Scaled(1.f)};
		auto const steps{static_cast<int>(std::ceil((std::min(to, m_clip.z) - from.x) / step))};
		for (auto each = 0; each < steps; ++each) {
			auto const x{from.x + step * static_cast<float>(each)};
			auto const up{each % 2 != 0};
			m_list.AddLine({x, up ? bottom - step : bottom}, {x + step, up ? bottom : bottom - step}, ImGui::GetColorU32(colour), Scaled(1.2f));
		}
	}

private:
	Script const &m_script;
	ImDrawList &m_list;
	ImVec2 m_origin;
	ImVec4 m_clip;
	float m_height{ImGui::GetTextLineHeight()};
	std::size_t m_line{static_cast<std::size_t>(-1)};
	std::size_t m_place{0};
	float m_x{0.f};

	float width(std::size_t const begin, std::size_t const end) const {
		auto const *const text{m_script.Text().data()};
		return begin >= end ? 0.f : ImGui::GetFont()->CalcTextSizeA(ImGui::GetFontSize(), FLT_MAX, 0.f, text + begin, text + end).x;
	}
};

// a mark on its line: a heading of a fragment, or what is folded
void drawMark(ImDrawList &list, ImVec2 const corner, ShownScript::Mark const &mark, float const right) {
	auto const height{ImGui::GetTextLineHeight()};
	auto const label{(mark.heading ? std::string{} : std::string{"+  "}) + mark.label};
	auto const width{ImGui::CalcTextSize(label.c_str()).x};
	auto const colour{mark.heading ? ui_style::Colour(ui_style::blue.On(CurrentLook().Dark())) : ImGui::GetStyleColorVec4(ImGuiCol_Text)};
	auto back{colour};
	back.w = mark.heading ? .16f : .09f;
	list.AddRectFilled({corner.x - Scaled(4.f), corner.y}, {mark.heading ? right : corner.x + width + Scaled(8.f), corner.y + height}, ImGui::GetColorU32(back), Scaled(4.f));
	list.AddText(corner, ImGui::GetColorU32(colour), label.c_str());
}

// the number of the parameter a word at the place begins with, (p4); 0 for none
std::size_t parameterAt(std::string_view const text, std::size_t const place) {
	std::size_t number{0};
	auto const digits{text.substr(std::min(place + 2, text.size()), 6)};
	return std::from_chars(digits.data(), digits.data() + digits.size(), number).ec == std::errc{} ? number : 0;
}

// the parameters of the line with their names, where it has several one after another and nothing says which is which: "p2: x   p3: y"
std::string parameterNames(std::string_view const line, std::vector<std::string> const &names) {
	std::string shown;
	std::vector<std::size_t> seen;
	for (auto place{line.find("(p")}; place != std::string_view::npos; place = line.find("(p", place + 1)) {
		auto const number{parameterAt(line, place)};
		if (number == 0 || number > names.size() || names[number - 1].empty() || std::ranges::find(seen, number) != seen.end())
			continue;
		seen.push_back(number);
		shown += std::format("{}p{}: {}", shown.empty() ? "" : "   ", number, names[number - 1]);
	}
	return seen.size() > 1 && false == line.starts_with("//") ? shown : std::string{};
}

// what is between the words of the script: comments, and the marks as their labels, which a click opens
class GapWriter {
public:
	struct Where {
		float right{0.f};
		float height{0.f};
		// whether the mouse is over the text, and where it is
		bool inText{false};
		ImVec2 mouse;
	};
	GapWriter(Script const &script, ShownScript const &shown, Pen &pen, ImDrawList &list, Where const &where) : m_script{script}, m_shown{shown}, m_pen{pen}, m_list{list}, m_where{where} {}

	void Write(std::size_t from, std::size_t const to) {
		auto const &all{m_script.Text()};
		for (auto place{m_shown.Empty() ? std::string::npos : all.find("/*\x01", from)}; place < to; place = all.find("/*\x01", from)) {
			m_pen.Write(from, place, QuietColour());
			from = place + 1;
			auto const mark{m_shown.MarkAt(all, place)};
			if (false == mark.has_value())
				continue;
			from = place + mark->second;
			drawOne(place, *mark->first);
		}
		m_pen.Write(from, to, QuietColour());
	}
	// the place of the mark clicked
	std::optional<std::size_t> const &Opened() const { return m_opened; }

private:
	Script const &m_script;
	ShownScript const &m_shown;
	Pen &m_pen;
	ImDrawList &m_list;
	Where m_where;
	std::optional<std::size_t> m_opened;

	void drawOne(std::size_t const place, ShownScript::Mark const &mark) {
		auto const corner{m_pen.At(place)};
		drawMark(m_list, corner, mark, m_where.right);
		auto const over{m_where.inText && m_where.mouse.y >= corner.y && m_where.mouse.y < corner.y + m_where.height && m_where.mouse.x >= corner.x};
		if (mark.heading || false == over)
			return;
		ImGui::SetTooltip("%s", Text("Click to open it; Ctrl+Z folds it again."));
		if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) && ImGui::GetIO().MouseDragMaxDistanceSqr[0] < 16.f)
			m_opened = place;
	}
};

// the keys of the list aren't down for the input while there is a list: it claims them for itself each frame, whoever owns them
class KeysOfList {
public:
	explicit KeysOfList(bool const hidden) {
		constexpr std::array keys{ImGuiKey_DownArrow, ImGuiKey_UpArrow, ImGuiKey_Enter, ImGuiKey_Tab};
		for (std::size_t key = 0; hidden && key < keys.size(); ++key) {
			m_keys[key] = ImGui::GetKeyData(keys[key]);
			m_down[key] = std::exchange(m_keys[key]->Down, false);
		}
	}
	~KeysOfList() {
		for (std::size_t key = 0; key < m_keys.size(); ++key) {
			if (m_keys[key] != nullptr)
				m_keys[key]->Down = m_down[key];
		}
	}
	KeysOfList(KeysOfList const &) = delete;
	KeysOfList &operator=(KeysOfList const &) = delete;

private:
	std::array<ImGuiKeyData *, 4> m_keys{};
	std::array<bool, 4> m_down{};
};

// where the text holds what is searched for, from the place on, the letters small or not; npos for nowhere
std::size_t findIn(std::string_view const text, std::string_view const wanted, std::size_t const from) {
	auto const lower{[](char const letter) { return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter; }};
	auto const rest{text.substr(std::min(from, text.size()))};
	auto const found{std::ranges::search(rest, wanted, {}, lower, lower)};
	return wanted.empty() || found.empty() ? std::string_view::npos : from + static_cast<std::size_t>(found.begin() - rest.begin());
}

// what imgui keeps of the text of the input before is dropped
void forgetInput(ImGuiID const id) {
	// what imgui keeps of the text before would go on: into the new one as typed, or as nothing where the one before was only to read
	auto &context{*ImGui::GetCurrentContext()};
	if (ImGui::GetActiveID() == id)
		ImGui::ClearActiveID();
	if (context.InputTextState.ID == id)
		context.InputTextState.ID = 0;
	if (context.InputTextDeactivatedState.ID == id)
		context.InputTextDeactivatedState.ID = 0;
}

// whether the mouse is over the words of a line from the corner to the right
bool isOver(ImVec2 const mouse, ImVec2 const corner, float const right) {
	return mouse.y >= corner.y && mouse.y < corner.y + ImGui::GetTextLineHeight() && mouse.x >= corner.x && mouse.x < right;
}

// whether the cursor of the input is in the half of its blinking in which it's seen
bool isBlinkOn(ImGuiInputTextState const *const state) {
	return state != nullptr && (state->CursorAnim <= 0.f || std::fmod(state->CursorAnim, 1.2f) <= .8f);
}

// the names of the parameters of a template, at the end of the lines which have them, where they fit beside the line
void drawParameterNames(Script const &script, Pen &pen, std::vector<std::string> const &parameters, std::pair<std::size_t, std::size_t> const lines, float const right) {
	for (auto line{lines.first}; false == parameters.empty() && line <= lines.second; ++line) {
		auto const begin{script.LineStart(line)};
		auto const end{std::min(script.Text().find('\n', begin), script.Text().size())};
		if (auto const names{parameterNames(std::string_view{script.Text()}.substr(begin, end - begin), parameters)}; false == names.empty() && pen.At(end).x + ImGui::CalcTextSize(names.c_str()).x + Scaled(40.f) < right)
			pen.Note(end, names);
	}
}

// what the parameter of a template is, where the mouse is over the word which has it
void describeParameter(std::string_view const written, Pen &pen, std::size_t const begin, std::vector<std::string> const &parameters, ImVec2 const mouse) {
	auto const place{written.find("(p")};
	if (parameters.empty() || place == std::string_view::npos)
		return;
	auto const number{parameterAt(written, place)};
	auto const corner{pen.At(begin)};
	if (number > 0 && number <= parameters.size() && false == parameters[number - 1].empty() && isOver(mouse, corner, pen.At(begin + written.size()).x))
		ImGui::SetTooltip("p%d: %s", static_cast<int>(number), parameters[number - 1].c_str());
}

// what each line of a statement laid out is, at the end of the line
void drawLabels(Script const &script, Pen &pen, ScriptPart const &part, std::size_t const first, std::size_t const last) {
	if (constexpr std::size_t mostWords{400}; part.words.size() > mostWords)
		return;
	auto const lines{LinesOf(script, part)};
	for (std::size_t line = 0; line < lines.size(); ++line) {
		auto const next{line + 1 < lines.size() ? lines[line + 1].word : part.words.size()};
		auto const end{part.begin + part.words[next - 1].end};
		auto const lineEnd{std::min(script.Text().find('\n', end), script.Text().size())};
		auto const alone{std::string_view{script.Text()}.substr(end, lineEnd - end).find_first_not_of(" \t") == std::string_view::npos};
		auto const begin{part.begin + part.words[lines[line].word].begin};
		auto const lineBegin{begin == 0 ? std::string::npos : script.Text().rfind('\n', begin - 1)};
		auto const from{lineBegin == std::string::npos ? 0 : lineBegin + 1};
		auto const starts{std::string_view{script.Text()}.substr(from, begin - from).find_first_not_of(" \t") == std::string_view::npos};
		if (false == lines[line].label.empty() && alone && starts && end >= first && end < last)
			pen.Note(end, lines[line].label);
	}
}

} // namespace

void ScriptView::SetText(std::string text) {
	m_shown = {};
	m_parameters.clear();
	setShown(std::move(text));
}

void ScriptView::SetRuns(std::vector<ScriptRun> const &runs, bool const anew) {
	m_parameters.clear();
	setShown(m_shown.Show(runs, anew));
}

void ScriptView::GoToRun(std::size_t run) {
	auto const &text{m_script.Text()};
	for (auto place{text.find("/*\x01")}; place != std::string::npos; place = text.find("/*\x01", place + 1)) {
		auto const mark{m_shown.MarkAt(text, place)};
		if (false == mark.has_value() || false == mark->first->heading)
			continue;
		if (run-- == 0) {
			m_cursor = place;
			m_top = place;
			return;
		}
	}
}

void ScriptView::GoToWritten(ShownScript::WrittenPlace const &place) {
	if (auto const found{m_shown.ShownAt(m_script, place)}; found.has_value())
		GoTo(*found, *found);
}

// what the mark at the place stands for in its place; an undo folds it again
void ScriptView::openMark(std::size_t const place) {
	auto const mark{m_shown.MarkAt(m_script.Text(), place)};
	if (false == mark.has_value() || mark->first->heading)
		return;
	ScriptChange change{place, m_script.Text().substr(place, mark->second), {}};
	change.inserted = m_shown.Opened(*mark->first);
	auto const wasChanged{m_changed};
	m_undo.push_back({{change}, place, {}});
	m_redo.clear();
	replace(change);
	replaced(place);
	// what is written stays the same
	m_changed = wasChanged;
}

bool ScriptView::OpenFirstFold() {
	auto const &text{m_script.Text()};
	for (auto place{text.find("/*\x01")}; place != std::string::npos; place = text.find("/*\x01", place + 1)) {
		if (auto const mark{m_shown.MarkAt(text, place)}; mark.has_value() && false == mark->first->heading) {
			openMark(place);
			return true;
		}
	}
	return false;
}

void ScriptView::setShown(std::string text) {
	m_script.SetText(std::move(text));
	m_buffer = m_script.Text();
	m_undo.clear();
	m_redo.clear();
	m_changed = false;
	m_cursor = 0;
	m_goTo.reset();
	m_problem.reset();
	m_problems.clear();
	m_problemsOf = 0;
	m_reload = true;
	m_typed = {};
	m_keptMark = false;
	m_linesOf = 0;
	refreshProblems();
	m_completing = false;
	m_usesOf.clear();
	m_anew = true;
}

std::size_t ScriptView::CheckAll() {
	m_script.CheckAll();
	m_checking = false;
	refreshProblems();
	return m_errors;
}

void ScriptView::GoTo(std::size_t const begin, std::size_t const end) {
	m_focusAsked = false;
	m_goTo = {begin, end};
	m_scroll = true;
}

void ScriptView::GoToProblem(std::size_t const problem) {
	if (problem >= m_problems.size())
		return;
	m_problem = problem;
	m_scrollList = true;
	GoTo(m_problems[problem].begin, m_problems[problem].end);
}

void ScriptView::Fix(std::size_t const problem) {
	if (problem < m_problems.size() && m_problems[problem].fix.has_value())
		take({*m_problems[problem].fix});
}

void ScriptView::FixAlike(std::size_t const problem) {
	if (problem >= m_problems.size())
		return;
	auto const kind{KindOf(m_problems[problem])};
	std::vector<ScriptFix> fixes;
	for (auto const &each : m_problems) {
		if (each.fix.has_value() && KindOf(each) == kind)
			fixes.push_back(*each.fix);
	}
	take(fixes);
}

bool ScriptView::ReplaceFirst(std::string_view const text, std::string_view const by) {
	auto const place{m_script.Text().find(text)};
	if (place == std::string::npos)
		return false;
	take({ScriptFix{place, place + text.size(), std::string{by}}});
	return true;
}

// the proposals taken from the last one in the text on, so that the places of the others stay
void ScriptView::take(std::vector<ScriptFix> const &fixes) {
	if (fixes.empty() || m_readOnly)
		return;
	Edit edit{{}, m_cursor, {}};
	for (auto const &[begin, end, text] : fixes | std::views::reverse) {
		edit.changes.emplace_back(begin, m_script.Text().substr(begin, end - begin), text);
		replace(edit.changes.back());
	}
	m_undo.push_back(std::move(edit));
	m_redo.clear();
	m_problem.reset();
	replaced(fixes.front().begin + fixes.front().text.size());
}

void ScriptView::findBetween(std::size_t const from, std::size_t const to, std::vector<Found> &found) const {
	auto const text{std::string_view{m_script.Text()}.substr(0, to)};
	for (auto place{findIn(text, m_query, from)}; place != std::string_view::npos; place = findIn(text, m_query, place + 1))
		found.emplace_back(place, false);
}

std::vector<ScriptView::Found> ScriptView::findAll(std::size_t const begin, std::size_t const end) const {
	std::vector<Found> found;
	std::string_view const all{m_script.Text()};
	auto from{begin};
	for (auto place{m_shown.Empty() ? std::string_view::npos : all.find("/*\x01", begin)}; place < end; place = all.find("/*\x01", std::max(from, place + 1))) {
		auto const mark{m_shown.MarkAt(all, place)};
		if (false == mark.has_value())
			continue;
		findBetween(from, place, found);
		from = place + mark->second;
		if (false == mark->first->heading && findIn(mark->first->text, m_query, 0) != std::string_view::npos)
			found.emplace_back(place, true);
	}
	findBetween(from, end, found);
	return found;
}

void ScriptView::FindNext(bool const back) {
	m_notFound = false;
	if (m_query.empty())
		return;
	auto found{findAll(0, m_script.Text().size())};
	m_notFound = found.empty();
	if (m_notFound)
		return;
	// the first one from the cursor on, or the last one before the one selected, whose end the cursor is at; from the other end after that
	auto const cursor{back ? m_cursor - std::min(m_cursor, m_query.size()) : m_cursor};
	auto const next{std::ranges::lower_bound(found, cursor, {}, &Found::place)};
	auto at{found.front()};
	if (back)
		at = next == found.begin() ? found.back() : *std::prev(next);
	else if (next != found.end())
		at = *next;
	// what is folded opens until the find is in the text shown
	while (at.folded) {
		auto const before{m_script.Text().size()};
		auto const size{m_shown.MarkAt(m_script.Text(), at.place)->second};
		openMark(at.place);
		found = findAll(at.place, at.place + size + m_script.Text().size() - before);
		if (found.empty())
			return;
		at = back ? found.back() : found.front();
	}
	GoTo(at.place, at.place + m_query.size());
}

std::size_t ScriptView::FileLineOf(std::size_t const place) const {
	auto line{std::min(m_script.LineOf(place), m_fileLines.size() - 1)};
	while (line > 0 && m_fileLines[line] == 0)
		--line;
	return m_fileLines[line];
}

void ScriptView::GoToLine(std::size_t const line) {
	// a group opens to its statements, and one of them to its lines
	constexpr auto mostOpened{3};
	for (auto opened = 0; opened <= mostOpened; ++opened) {
		std::size_t shown{0};
		std::optional<std::size_t> after;
		for (std::size_t each = 0; each < m_fileLines.size() && false == after.has_value(); ++each) {
			if (m_fileLines[each] > line)
				after = each;
			else if (m_fileLines[each] != 0)
				shown = each;
		}
		auto const begin{m_script.LineStart(shown)};
		auto const end{std::min(m_script.Text().find('\n', begin), m_script.Text().size())};
		auto const place{std::string_view{m_script.Text()}.substr(begin, end - begin).find("/*\x01")};
		auto const mark{place == std::string_view::npos ? std::nullopt : m_shown.MarkAt(m_script.Text(), begin + place)};
		if (opened == mostOpened || false == mark.has_value() || mark->first->heading) {
			GoTo(begin, begin);
			return;
		}
		openMark(begin + place);
	}
}

void ScriptView::drawGoToLine() {
	if (std::exchange(m_askLine, false)) {
		m_line.clear();
		ImGui::OpenPopup("##line");
	}
	if (false == ImGui::BeginPopup("##line"))
		return;
	ImGui::TextUnformatted(Text("Go to the line"));
	if (ImGui::IsWindowAppearing())
		ImGui::SetKeyboardFocusHere();
	ImGui::SetNextItemWidth(Scaled(160.f));
	if (InputText("##number", m_line, ImGuiInputTextFlags_CharsDecimal | ImGuiInputTextFlags_EnterReturnsTrue)) {
		if (std::size_t line{0}; std::from_chars(m_line.data(), m_line.data() + m_line.size(), line).ec == std::errc{} && line > 0)
			GoToLine(line);
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

int ScriptView::callback(ImGuiInputTextCallbackData *const data) {
	auto &view{*static_cast<ScriptView *>(data->UserData)};
	if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
		view.m_buffer.resize(static_cast<std::size_t>(data->BufTextLen));
		data->Buf = view.m_buffer.data();
		return 0;
	}
	if (view.m_goTo.has_value()) {
		auto const length{data->BufTextLen};
		data->SelectionStart = std::min(static_cast<int>(view.m_goTo->first), length);
		data->SelectionEnd = std::min(static_cast<int>(view.m_goTo->second), length);
		data->CursorPos = data->SelectionEnd;
		view.m_goTo.reset();
	}
	view.m_cursor = static_cast<std::size_t>(data->CursorPos);
	return 0;
}

// what was typed: the script read again where it changed, and the edit kept to be undone
void ScriptView::changed() {
	auto change{m_script.Edit(m_buffer)};
	if (change.Empty())
		return;
	m_keptMark = false == m_shown.KeepsMarks(m_script.Text(), change);
	// a mark taken away right ahead of another one: what both begin with was found the same, and what is gone ends with it
	for (std::size_t back = 1; m_keptMark && back <= std::min({change.begin, change.removed.size(), ShownScript::MarkOpening}); ++back) {
		auto const same{m_script.Text().substr(change.begin - back, back)};
		if (false == change.inserted.empty() || false == change.removed.ends_with(same))
			break;
		ScriptChange moved{change.begin - back, same + change.removed.substr(0, change.removed.size() - back), {}};
		if (m_shown.KeepsMarks(m_script.Text(), moved)) {
			change = std::move(moved);
			m_keptMark = false;
		}
	}
	if (m_keptMark) {
		// a part of a mark means nothing: the edit is taken back
		replace({change.begin, change.inserted, change.removed});
		replaced(change.begin);
		return;
	}
	auto const now{std::chrono::steady_clock::now()};
	m_changed = true;
	m_problem.reset();
	m_redo.clear();
	// letters typed one after another, or taken away so, are one edit
	if (false == m_undo.empty() && m_undo.back().changes.size() == 1 && now - m_typed < oneEdit) {
		auto &last{m_undo.back().changes.front()};
		// a letter, of up to four bytes: what comes in whole (the clipboard) is an edit of its own
		if (change.removed.empty() && change.begin == last.begin + last.inserted.size() && change.inserted.size() <= 4 && change.inserted != "\n") {
			last.inserted += change.inserted;
			m_typed = now;
			return;
		}
		if (change.inserted.empty() && last.inserted.empty() && change.begin + change.removed.size() == last.begin) {
			last.removed.insert(0, change.removed);
			last.begin = change.begin;
			m_typed = now;
			return;
		}
	}
	m_typed = now;
	auto const before{change.begin + change.removed.size()};
	m_undo.push_back({{std::move(change)}, before, now});
	if (m_undo.size() > mostEdits)
		m_undo.erase(m_undo.begin());
}

void ScriptView::replace(ScriptChange const &change) {
	m_script.Replace(change.begin, change.begin + change.removed.size(), change.inserted);
}

void ScriptView::replaced(std::size_t const cursor) {
	refreshProblems();
	m_buffer = m_script.Text();
	m_reload = true;
	m_changed = true;
	m_typed = {};
	GoTo(cursor, cursor);
}

void ScriptView::undo() {
	if (m_undo.empty())
		return;
	auto edit{std::move(m_undo.back())};
	m_undo.pop_back();
	for (auto const &[begin, removed, inserted] : edit.changes | std::views::reverse)
		replace({begin, inserted, removed});
	m_problem.reset();
	replaced(edit.cursor);
	m_redo.push_back(std::move(edit));
}

void ScriptView::redo() {
	if (m_redo.empty())
		return;
	auto edit{std::move(m_redo.back())};
	m_redo.pop_back();
	for (auto const &change : edit.changes)
		replace(change);
	m_problem.reset();
	replaced(edit.changes.back().begin + edit.changes.back().inserted.size());
	m_undo.push_back(std::move(edit));
}

bool ScriptView::shown(ScriptProblem const &problem) const {
	if (problem.severity == Severity::error)
		return m_showErrors;
	return problem.severity == Severity::warning ? m_showWarnings : m_showNotes;
}

void ScriptView::refreshProblems() {
	if (m_linesOf != m_script.Revision()) {
		m_linesOf = m_script.Revision();
		m_fileLines = m_shown.FileLines(m_script);
	}
	// the names are looked at once all is checked, as a statement not read yet may define one
	auto const whole{false == m_checking};
	if (m_problemsOf == m_script.Checks() && m_problemsWhole == whole && m_problemNames == m_help.Names())
		return;
	m_problemsOf = m_script.Checks();
	m_problemsWhole = whole;
	m_problemNames = m_help.Names();
	m_problems = m_script.Problems();
	if (whole) {
		auto const ofNames{m_help.NameProblems(m_script)};
		auto const middle{static_cast<std::ptrdiff_t>(m_problems.size())};
		m_problems.insert(m_problems.end(), ofNames.begin(), ofNames.end());
		std::ranges::inplace_merge(m_problems, m_problems.begin() + middle, {}, &ScriptProblem::begin);
	}
	m_errors = static_cast<std::size_t>(std::ranges::count(m_problems, Severity::error, &ScriptProblem::severity));
	m_warnings = static_cast<std::size_t>(std::ranges::count(m_problems, Severity::warning, &ScriptProblem::severity));
	m_notes = m_problems.size() - m_errors - m_warnings;
	m_old.clear();
	for (std::size_t problem = 0; m_wasThere && problem < m_problems.size(); ++problem) {
		if (m_problems[problem].severity != Severity::error)
			continue;
		auto const &part{m_script.Parts()[m_script.PartAt(m_problems[problem].begin)]};
		if (false == part.words.empty() && m_wasThere(std::string_view{m_script.Text()}.substr(part.begin, part.end - part.begin)))
			m_old.push_back(problem);
	}
	if (m_problem.has_value() && *m_problem >= m_problems.size())
		m_problem.reset();
}

// the first one after the cursor or the one chosen, or before it, among those listed
void ScriptView::goToNextProblem(bool const back) {
	auto const count{m_listed.size()};
	auto const place{m_problem.has_value() ? std::ranges::lower_bound(m_listed, *m_problem) - m_listed.begin()
	                                       : std::ranges::upper_bound(m_listed, m_cursor, {}, [this](std::size_t const problem) { return m_problems[problem].begin; }) - m_listed.begin()};
	auto const at{static_cast<std::size_t>(place)};
	auto const next{(m_problem.has_value() ? at + 1 : at) % count};
	GoToProblem(m_listed[back ? (at + count - 1) % count : next]);
}

void ScriptView::keys(bool const readOnly) {
	auto const &io{ImGui::GetIO()};
	if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false))
		m_focusSearch = true;
	if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_G, false))
		m_askLine = true;
	if (ImGui::IsKeyPressed(ImGuiKey_F12, false)) {
		if (io.KeyShift)
			ShowUses();
		else
			GoToDefinition();
	}
	if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Space, false) && false == readOnly)
		Complete();
	if (ImGui::IsKeyPressed(ImGuiKey_F3, true))
		FindNext(io.KeyShift);
	if (ImGui::IsKeyPressed(ImGuiKey_F8, true) && false == m_listed.empty())
		goToNextProblem(io.KeyShift);
	if (readOnly || false == io.KeyCtrl)
		return;
	if (ImGui::IsKeyPressed(ImGuiKey_Z, true))
		io.KeyShift ? redo() : undo();
	else if (ImGui::IsKeyPressed(ImGuiKey_Y, true))
		redo();
	else if (ImGui::IsKeyPressed(ImGuiKey_Period, false) && m_problem.has_value())
		Fix(*m_problem);
}

void ScriptView::Draw(std::string const &kind, std::string const &name, bool const readOnly, Area const &area) {
	m_readOnly = readOnly;
	auto const paused{std::chrono::steady_clock::now() - m_typed > pauseOfTyping};
	m_checking = false == (paused && m_script.Check(m_script.Parts().empty() ? 0 : std::min(m_cursor, m_script.Text().size()), checksOfFrame));
	refreshProblems();
	// with nothing wrong the list is one line
	Area text{area};
	Area problems{area};
	if (m_problems.empty() && m_usesOf.empty()) {
		auto const line{ImGui::GetFontSize() + 2.f * ImGui::GetStyle().WindowPadding.y};
		text.size.y = area.size.y - line - ImGui::GetStyle().ItemSpacing.y;
		problems.size.y = line;
		problems.min.y = area.min.y + area.size.y - line;
	}
	else
		std::tie(text, problems) = SplitRows("##scriptsplit", area, m_textShare, Scaled(110.f));
	BeginIsland("script", text, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	keys(readOnly);
	if (false == m_compact)
		drawHeading(kind, name);
	drawGoToLine();
	drawParameters();
	drawText(readOnly);
	EndIsland();
	// what was typed in this frame has moved the places of the problems, or taken them away
	refreshProblems();
	if (m_usesOf.empty())
		drawProblems(problems);
	else
		drawUses(problems);
}

void ScriptView::drawHeading(std::string const &kind, std::string const &name) {
	auto const search{Scaled(260.f)};
	auto const top{ImGui::GetCursorPosY()};
	Heading(kind, name, {}, search);
	auto const below{ImGui::GetCursorPosY()};
	ImGui::SetCursorPos({ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x - search, top});
	ImGui::SetNextItemWidth(search);
	if (std::exchange(m_focusSearch, false))
		ImGui::SetKeyboardFocusHere();
	if (InputTextHint("##search", Text("Search (Ctrl+F, F3 for the next)"), m_query, ImGuiInputTextFlags_EnterReturnsTrue))
		FindNext(ImGui::GetIO().KeyShift);
	if (m_notFound) {
		ImGui::SetCursorPosX(ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x - search);
		ImGui::TextColored(WarningColour(), "%s", Text("not found"));
	}
	ImGui::SetCursorPosY(std::max(below, top + ImGui::GetFrameHeightWithSpacing()));
}

// what the parameters of a template are, once, above it
void ScriptView::drawParameters() const {
	std::string all;
	for (std::size_t number = 0; number < m_parameters.size(); ++number)
		all += std::format("{}p{}: {}", all.empty() ? "" : "     ", number + 1, m_parameters[number].empty() ? Text("not told by its place") : m_parameters[number].c_str());
	if (false == all.empty())
		Wrapped(QuietColour(), all);
}

void ScriptView::askFocus(ImGuiID const id) {
	// SetKeyboardFocusHere() counts as the key Tab, which an input taking tabs into its text doesn't answer. it takes effect in the
	// next frame: asked for again in that one, it would take the focus from a question opened meanwhile
	m_focusAsked = false == m_focusAsked;
	if (m_focusAsked) {
		ImGui::ActivateItemByID(id);
		ImGui::GetCurrentContext()->NavNextActivateFlags = ImGuiActivateFlags_PreferInput;
	}
}

void ScriptView::drawShown(ImGuiWindow &child, ImGuiInputTextState const *const state, float const bar, float const numbers) {
	auto const active{ImGui::GetActiveID() == child.ChildId};
	if (m_top.has_value()) {
		ImGui::SetScrollY(&child, static_cast<float>(m_script.LineOf(*m_top)) * ImGui::GetTextLineHeight());
		m_top.reset();
	}
	if (m_goTo.has_value() && false == active)
		m_cursor = m_goTo->second;
	if (m_scroll) {
		m_scroll = false;
		auto const line{static_cast<float>(m_script.LineOf(std::min(m_cursor, m_script.Text().size()))) * ImGui::GetTextLineHeight()};
		auto const height{child.InnerRect.GetHeight()};
		if (line < child.Scroll.y + ImGui::GetTextLineHeight() || line > child.Scroll.y + height - 3.f * ImGui::GetTextLineHeight())
			ImGui::SetScrollY(&child, std::max(0.f, line - height * .35f));
	}
	drawSideways(child, child.ChildId, bar);
	drawOver(child, state != nullptr ? state->Scroll.x : 0.f, active);
	drawNumbers(child, numbers);
	drawCompletions(child, state != nullptr ? state->Scroll.x : 0.f);
}

void ScriptView::drawText(bool const readOnly) {
	// a word put in is in the text the input reads below; the key which put it in goes no further
	auto const listed{m_completing};
	completionKeys();
	PushMono();
	auto const digits{std::max<std::size_t>(std::to_string(FileLineOf(m_script.Text().size())).size(), 3)};
	auto const numbers{ImGui::CalcTextSize("0").x * static_cast<float>(digits) + Scaled(22.f)};
	auto const corner{ImGui::GetCursorScreenPos()};
	auto const bar{Scaled(12.f)};
	ImGui::SetCursorScreenPos({corner.x + numbers, corner.y});
	auto const id{ImGui::GetID("##script")};
	if (std::exchange(m_anew, false))
		forgetInput(id);
	auto *const state{ImGui::GetInputTextState(id)};
	if (std::exchange(m_reload, false) && state != nullptr && ImGui::GetActiveID() == id)
		state->ReloadUserBufAndKeepSelection();
	// not over a question: the focus taken would close it
	if (m_goTo.has_value() && ImGui::GetActiveID() != id && false == ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
		askFocus(id);
	// Escape would take the text back to what it was when the typing began
	ImGui::SetKeyOwner(ImGuiKey_Escape, ImGui::GetID("##keep"), ImGuiInputFlags_LockThisFrame);
	auto constexpr flags{ImGuiInputTextFlags_AllowTabInput | ImGuiInputTextFlags_NoUndoRedo | ImGuiInputTextFlags_CallbackResize | ImGuiInputTextFlags_CallbackAlways};
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4{0.f, 0.f, 0.f, 0.f});
	auto typed{false};
	{
		KeysOfList const keysOfList{listed};
		typed = ImGui::InputTextMultiline("##script", m_buffer.data(), m_buffer.capacity() + 1, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y - bar},
		                                           flags | (readOnly ? ImGuiInputTextFlags_ReadOnly : ImGuiInputTextFlags_None), &ScriptView::callback, this);
	}
	ImGui::PopStyleColor();
	if (typed)
		changed();
	// what is folded goes to the clipboard as it is
	if (auto const &io{ImGui::GetIO()}; false == m_shown.Empty() && io.KeyCtrl && (ImGui::IsKeyPressed(ImGuiKey_C, false) || ImGui::IsKeyPressed(ImGuiKey_X, false))) {
		if (auto const *const copied{ImGui::GetClipboardText()}; copied != nullptr && std::string_view{copied}.find('\x01') != std::string_view::npos)
			ImGui::SetClipboardText(m_shown.Expanded(copied).c_str());
	}
	for (auto *const child : ImGui::GetCurrentWindow()->DC.ChildWindows) {
		if (child->ChildId == id)
			drawShown(*child, state, bar, numbers);
	}
	ImGui::PopFont();
}

// the lines longer than the view: the bar below it, and the wheel with Shift. the input keeps how far it is moved, and follows the cursor
void ScriptView::drawSideways(ImGuiWindow const &text, ImGuiID const id, float const height) {
	if (m_longestOf != m_script.Revision()) {
		m_longestOf = m_script.Revision();
		m_longest = 0;
		for (std::size_t line = 0; line < m_script.Lines(); ++line)
			m_longest = std::max(m_longest, (line + 1 < m_script.Lines() ? m_script.LineStart(line + 1) : m_script.Text().size() + 1) - m_script.LineStart(line));
	}
	auto *const state{ImGui::GetInputTextState(id)};
	auto const visible{text.InnerRect.GetWidth()};
	auto const whole{static_cast<float>(m_longest + 2) * ImGui::CalcTextSize("0").x + 2.f * ImGui::GetStyle().FramePadding.x};
	if (state == nullptr || whole <= visible)
		return;
	if (auto const &io{ImGui::GetIO()}; io.KeyShift && io.MouseWheel != 0.f && text.InnerRect.Contains(io.MousePos))
		state->Scroll.x -= io.MouseWheel * ImGui::GetFontSize() * 5.f;
	state->Scroll.x = std::clamp(state->Scroll.x, 0.f, whole - visible);
	auto moved{static_cast<ImS64>(state->Scroll.x)};
	ImRect const bar{text.Pos.x, text.Pos.y + text.Size.y + Scaled(2.f), text.Pos.x + text.Size.x, text.Pos.y + text.Size.y + height};
	if (ImGui::ScrollbarEx(bar, ImGui::GetID("##sideways"), ImGuiAxis_X, &moved, static_cast<ImS64>(visible), static_cast<ImS64>(whole), ImDrawFlags_RoundCornersAll))
		state->Scroll.x = static_cast<float>(moved);
}

// the words in their colours, what is wrong underlined, the cursor: over the text of the input, which is drawn clear
void ScriptView::drawOver(ImGuiWindow &text, float const scrolled, bool const active) {
	auto const &style{ImGui::GetStyle()};
	auto const height{ImGui::GetTextLineHeight()};
	auto clip{text.InnerClipRect};
	clip.Min.y += style.FramePadding.y * .5f;
	ImVec2 const origin{text.DC.CursorStartPos.x + style.FramePadding.x - scrolled, text.DC.CursorStartPos.y + style.FramePadding.y};
	auto const lineAt{[top = origin.y, height, last = static_cast<float>(m_script.Lines() - 1)](float const y) { return static_cast<std::size_t>(std::clamp((y - top) / height, 0.f, last)); }};
	auto const first{m_script.LineStart(lineAt(clip.Min.y))};
	auto const lastLine{lineAt(clip.Max.y)};
	auto const last{lastLine + 1 < m_script.Lines() ? m_script.LineStart(lastLine + 1) : m_script.Text().size()};
	auto &list{*text.DrawList};
	list.PushClipRect(clip.Min, clip.Max, false);
	Pen pen{m_script, list, origin, clip.ToVec4()};
	auto const mouse{ImGui::GetIO().MousePos};
	auto const inText{ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows) && clip.Contains(mouse)};
	GapWriter gaps{m_script, m_shown, pen, list, {clip.Max.x, height, inText, mouse}};
	drawParameterNames(m_script, pen, m_parameters, {m_script.LineOf(first), lastLine}, clip.Max.x);
	auto const &parts{m_script.Parts()};
	for (auto index{m_script.PartAt(first)}; index < parts.size() && parts[index].begin < last; ++index) {
		auto const &part{parts[index]};
		auto at{std::max(part.begin, first)};
		auto const from{static_cast<std::uint32_t>(at - part.begin)};
		WordClasses classes{m_script, part};
		auto word{static_cast<std::size_t>(std::ranges::lower_bound(part.words, from, {}, &ScriptWord::end) - part.words.begin())};
		for (; word < part.words.size() && part.begin + part.words[word].begin < last; ++word) {
			auto const &[begin, end]{part.words[word]};
			gaps.Write(at, part.begin + begin);
			pen.Write(std::max(part.begin + begin, first), part.begin + end, colourOf(classes.Of(word)));
			if (inText)
				describeParameter(m_script.Word(part, word), pen, part.begin + begin, m_parameters, mouse);
			at = std::max(at, part.begin + end);
		}
		// what is ahead of the next word, which may be below what is shown
		gaps.Write(at, std::min(word == part.words.size() ? part.end : part.begin + part.words[word].begin, last));
		drawLabels(m_script, pen, part, first, last);
	}
	for (auto problem{std::ranges::lower_bound(m_problems, first, {}, &ScriptProblem::begin)}; problem != m_problems.end() && problem->begin < last; ++problem) {
		if (false == shown(*problem))
			continue;
		auto const end{std::min({problem->end, m_script.Text().find('\n', problem->begin), m_script.Text().size()})};
		pen.Underline(problem->begin, problem->end, severityColour(problem->severity));
		auto const corner{pen.At(problem->begin)};
		if (inText && isOver(mouse, corner, std::max(pen.At(end).x, corner.x + Scaled(6.f))))
			ImGui::SetTooltip("%s", Message(problem->message).c_str());
	}
	if (active && isBlinkOn(ImGui::GetInputTextState(text.ChildId))) {
		auto const cursor{pen.At(std::min(m_cursor, m_script.Text().size()))};
		list.AddLine({std::trunc(cursor.x) + .5f, cursor.y + .5f}, {std::trunc(cursor.x) + .5f, cursor.y + height - .5f}, ImGui::GetColorU32(ImGuiCol_Text), Scaled(1.2f));
	}
	list.PopClipRect();
	if (gaps.Opened().has_value())
		openMark(*gaps.Opened());
	else if (inText && active && ImGui::GetIO().KeyCtrl && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && ImGui::GetIO().MouseDragMaxDistanceSqr[0] < 16.f)
		GoToDefinition();
}

void ScriptView::SetNames(std::shared_ptr<SceneryNames const> names) {
	m_help.SetNames(std::move(names));
	refreshProblems();
}

void ScriptView::PlaceCursor(std::string_view const behind) {
	if (auto const place{m_script.Text().find(behind)}; place != std::string::npos) {
		m_cursor = place + behind.size();
		GoTo(m_cursor, m_cursor);
	}
}

void ScriptView::Complete() {
	m_completions = m_help.Complete(m_script, m_cursor);
	m_completion = 0;
	m_completing = false == m_completions.words.empty();
	m_completedOf = m_script.Revision();
	m_completedAt = m_cursor;
}

void ScriptView::TakeCompletion(std::size_t const place) {
	m_completing = false;
	if (place >= m_completions.words.size())
		return;
	take({ScriptFix{m_completions.begin, m_completions.end, m_completions.words[place].text}});
}

// the keys of the list go ahead of those of the text while it is open
void ScriptView::completionKeys() {
	if (false == m_completing)
		return;
	auto const count{m_completions.words.size()};
	if (ImGui::IsKeyPressed(ImGuiKey_DownArrow, true))
		m_completion = (m_completion + 1) % count;
	if (ImGui::IsKeyPressed(ImGuiKey_UpArrow, true))
		m_completion = (m_completion + count - 1) % count;
	if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		m_completing = false;
	else if (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_Tab, false))
		TakeCompletion(m_completion);
}

void ScriptView::drawCompletions(ImGuiWindow const &text, float const scrolled) {
	if (false == m_completing)
		return;
	// the list goes on with what is typed, and ends where the cursor goes elsewhere
	if (m_completedOf != m_script.Revision() || m_completedAt != m_cursor) {
		auto const line{m_script.LineOf(std::min(m_completedAt, m_script.Text().size()))};
		auto const typed{m_completedOf != m_script.Revision()};
		Complete();
		if (false == typed || line != m_script.LineOf(std::min(m_cursor, m_script.Text().size())))
			m_completing = false;
		if (false == m_completing)
			return;
	}
	auto const &style{ImGui::GetStyle()};
	auto const line{m_script.LineOf(m_completions.begin)};
	auto const lineBegin{m_script.LineStart(line)};
	auto const across{ImGui::CalcTextSize(m_script.Text().data() + lineBegin, m_script.Text().data() + m_completions.begin).x};
	auto const lineHeight{ImGui::GetTextLineHeight()};
	ImVec2 const corner{text.DC.CursorStartPos.x + style.FramePadding.x - scrolled + across, text.DC.CursorStartPos.y + style.FramePadding.y + static_cast<float>(line) * lineHeight};
	// the list in the font of the window, not of the text
	ImGui::PushFont(nullptr);
	constexpr std::size_t mostRows{12};
	auto const rows{std::min(m_completions.words.size(), mostRows)};
	ImVec2 const size{Scaled(560.f), static_cast<float>(rows) * RowHeight() + 2.f * style.WindowPadding.y + Scaled(4.f)};
	// under the line, or over it where there is no room under it
	auto const below{corner.y + lineHeight + Scaled(3.f)};
	auto const fits{below + size.y < text.InnerClipRect.Max.y + Scaled(180.f)};
	ImGui::SetNextWindowPos({std::min(corner.x, text.InnerClipRect.Max.x - size.x), fits ? below : corner.y - size.y - Scaled(3.f)});
	ImGui::SetNextWindowSize(size);
	constexpr ImGuiWindowFlags flags{ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav |
	                                 ImGuiWindowFlags_NoDocking};
	std::optional<std::size_t> clicked;
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, Scaled(1.f));
	ImGui::Begin("##completion", nullptr, flags);
	ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
	DrawRows(m_completions.words.size(), m_completion, [this, &clicked](std::size_t const row) {
		auto const &word{m_completions.words[row]};
		if (SelectableRow(static_cast<int>(row), {.text = word.text, .detail = Message(word.detail)}, row == m_completion))
			clicked = row;
	});
	ImGui::End();
	ImGui::PopStyleVar();
	ImGui::PopFont();
	if (clicked.has_value())
		TakeCompletion(*clicked);
}

void ScriptView::GoToDefinition() {
	auto const name{m_help.NameAt(m_script, m_cursor)};
	if (name.empty())
		return;
	if (auto const own{m_help.DefinedAt(m_script, name)}; own.has_value())
		GoTo(*own, *own + name.size());
	else
		m_asked = Asked{Asked::What::definition, name, {}, 0};
}

void ScriptView::ShowUses() {
	auto const name{m_help.NameAt(m_script, m_cursor)};
	if (name.empty())
		return;
	m_usesOf = name;
	m_ownUses = m_help.UsedAt(m_script, name);
	m_usesAt = m_script.Revision();
	m_uses.clear();
	m_usesFound = false;
	m_asked = Asked{Asked::What::uses, name, {}, 0};
}

void ScriptView::SetUses(std::vector<NameUse> uses) {
	m_uses = std::move(uses);
	m_usesFound = true;
}

// what uses the name, in the place of the problems
void ScriptView::drawUses(Area const &area) {
	BeginIsland("uses", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	auto back{false};
	static constexpr std::array<char const *, 1> labels{"Back to the problems"};
	HeadingWithButtons(Text("Used by"), m_usesOf, {}, labels, [&back]() { back = PlainButton(labels.front()); });
	// their places in the text as it is now
	if (m_usesAt != m_script.Revision()) {
		m_ownUses = m_help.UsedAt(m_script, m_usesOf);
		m_usesAt = m_script.Revision();
	}
	std::optional<std::size_t> clicked;
	BeginRows("rows");
	DrawRows(m_ownUses.size() + m_uses.size(), std::nullopt, [this, &clicked](std::size_t const row) {
		Row shown;
		if (row < m_ownUses.size()) {
			auto const line{m_script.LineOf(m_ownUses[row])};
			auto const begin{m_script.LineStart(line)};
			auto const end{std::min(m_script.Text().find('\n', begin), m_script.Text().size())};
			shown = {.text = std::format("{}   {}", FileLineOf(m_ownUses[row]), m_script.Text().substr(begin, end - begin)), .detail = Text("here")};
		}
		else {
			auto const &use{m_uses[row - m_ownUses.size()]};
			shown = {.text = use.line == 0 ? use.text : std::format("{}   {}", use.line, use.text), .detail = use.file};
		}
		if (SelectableRow(static_cast<int>(row), shown, false))
			clicked = row;
	});
	EndRows();
	if (false == m_usesFound)
		ImGui::TextDisabled("%s", Text("Looking through the other files..."));
	else if (m_ownUses.empty() && m_uses.empty())
		ImGui::TextDisabled("%s", Text("Nothing uses it."));
	EndIsland();
	if (back)
		m_usesOf.clear();
	else if (clicked.has_value() && *clicked < m_ownUses.size())
		GoTo(m_ownUses[*clicked], m_ownUses[*clicked] + m_usesOf.size());
	else if (clicked.has_value()) {
		auto const &use{m_uses[*clicked - m_ownUses.size()]};
		m_asked = Asked{Asked::What::lineOfFile, m_usesOf, use.file, use.line};
	}
}

void ScriptView::drawNumbers(ImGuiWindow const &text, float const width) const {
	auto const height{ImGui::GetTextLineHeight()};
	auto const top{text.DC.CursorStartPos.y + ImGui::GetStyle().FramePadding.y};
	auto clip{text.InnerClipRect};
	clip.Min.y += ImGui::GetStyle().FramePadding.y * .5f;
	auto &list{*ImGui::GetWindowDrawList()};
	list.PushClipRect({clip.Min.x - width, clip.Min.y}, clip.Max, true);
	auto const cursorLine{m_script.LineOf(std::min(m_cursor, m_script.Text().size()))};
	auto line{static_cast<std::size_t>(std::max((clip.Min.y - top) / height, 0.f))};
	auto problem{line < m_script.Lines() ? std::ranges::lower_bound(m_problems, m_script.LineStart(line), {}, &ScriptProblem::begin) : m_problems.end()};
	for (; line < m_script.Lines(); ++line) {
		auto const y{top + static_cast<float>(line) * height};
		if (y > clip.Max.y)
			break;
		auto const fileLine{line < m_fileLines.size() ? m_fileLines[line] : 0};
		auto const number{fileLine == 0 ? std::string{} : std::to_string(fileLine)};
		auto const right{clip.Min.x - Scaled(8.f)};
		list.AddText({right - ImGui::CalcTextSize(number.c_str()).x, y}, line == cursorLine ? ImGui::GetColorU32(ImGuiCol_Text) : ImGui::GetColorU32(QuietColour()), number.c_str());
		// a dot for the worst of the line
		auto const next{line + 1 < m_script.Lines() ? m_script.LineStart(line + 1) : m_script.Text().size() + 1};
		std::optional<Severity> worst;
		for (; problem != m_problems.end() && problem->begin < next; ++problem) {
			if (shown(*problem))
				worst = std::min(worst.value_or(problem->severity), problem->severity);
		}
		if (worst.has_value())
			list.AddCircleFilled({clip.Min.x - width + Scaled(6.f), y + height * .5f}, Scaled(3.f), ImGui::GetColorU32(severityColour(*worst)));
	}
	list.PopClipRect();
}

std::size_t ScriptView::alike() const {
	if (m_readOnly || false == m_problem.has_value() || false == m_problems[*m_problem].fix.has_value())
		return 0;
	auto const kind{KindOf(m_problems[*m_problem])};
	return static_cast<std::size_t>(std::ranges::count_if(m_problems, [&kind](ScriptProblem const &problem) { return problem.fix.has_value() && KindOf(problem) == kind; }));
}

void ScriptView::drawKinds() {
	Tick("Errors", m_showErrors);
	ImGui::SameLine();
	Tick("Warnings", m_showWarnings);
	if (m_notes > 0) {
		ImGui::SameLine();
		Tick("Notes", m_showNotes);
	}
}

void ScriptView::drawProblem(std::size_t const index, std::optional<std::size_t> &clicked, std::optional<std::size_t> &fixed) {
	auto const &problem{m_problems[index]};
	auto const old{std::ranges::binary_search(m_old, index)};
	Row shown{.text = std::format("{}   {}{}", FileLineOf(problem.begin), Message(problem.message), old ? std::format("  ({})", Text("was in the file already")) : std::string{}), .colour = severityColour(problem.severity)};
	auto const fixable{problem.fix.has_value() && false == m_readOnly};
	if (fixable) {
		shown.detail = fixText(m_script, *problem.fix);
		shown.detailColour = ImGui::GetStyleColorVec4(ImGuiCol_SliderGrab);
	}
	auto const corner{ImGui::GetCursorScreenPos()};
	auto const width{ImGui::GetContentRegionAvail().x};
	if (fixable)
		ImGui::SetNextItemAllowOverlap();
	if (SelectableRow(static_cast<int>(index), shown, m_problem == index))
		clicked = index;
	if (false == fixable)
		return;
	// the proposal at the right end of the row, one click for this problem alone
	auto const after{ImGui::GetCursorScreenPos()};
	auto const room{std::min(ImGui::CalcTextSize(shown.detail.c_str()).x + Scaled(20.f), width * .5f)};
	ImGui::SetCursorScreenPos({corner.x + width - room, corner.y});
	ImGui::PushID(static_cast<int>(index));
	if (ImGui::InvisibleButton("##fix", ImVec2{room, RowHeight()}))
		fixed = index;
	if (ImGui::IsItemHovered()) {
		ImGui::GetWindowDrawList()->AddRect({corner.x + width - room, corner.y}, {corner.x + width, corner.y + RowHeight()}, ImGui::GetColorU32(ImGuiCol_SliderGrab), ImGui::GetStyle().FrameRounding);
		ImGui::SetTooltip("%s", Format("Put it right: {} (line {})", shown.detail, FileLineOf(problem.begin)).c_str());
	}
	ImGui::PopID();
	ImGui::SetCursorScreenPos(after);
}

std::optional<std::size_t> ScriptView::listProblems() {
	m_listed.clear();
	for (std::size_t problem = 0; problem < m_problems.size(); ++problem) {
		if (shown(m_problems[problem]))
			m_listed.push_back(problem);
	}
	if (std::exchange(m_scrollList, false) && m_problem.has_value()) {
		if (auto const place{std::ranges::find(m_listed, *m_problem)}; place != m_listed.end())
			return static_cast<std::size_t>(place - m_listed.begin());
	}
	return std::nullopt;
}

void ScriptView::drawProblems(Area const &area) {
	BeginIsland("problems", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (m_problems.empty()) {
		m_listed.clear();
		ImGui::TextColored(m_checking ? QuietColour() : FineColour(), "%s", Text(m_checking ? "Checking..." : "No problems"));
		EndIsland();
		return;
	}
	auto counts{Format("errors: {}, warnings: {}", m_errors, m_warnings)};
	if (m_notes > 0)
		counts += Format(", notes: {}", m_notes);
	if (m_checking)
		counts += std::string{"  "} + Text("(still checking)");
	auto const alikeCount{alike()};
	static constexpr std::array<char const *, 1> labels{"Put all alike right"};
	auto fixAlike{false};
	auto const buttons{[&fixAlike, alikeCount]() {
		ImGui::BeginDisabled(alikeCount < 2);
		if (MainButton(labels.front(), alikeCount > 1))
			fixAlike = true;
		ImGui::EndDisabled();
		Describe(labels.front(), "Takes the proposals of all the problems of the same kind as the one chosen. One undo takes them back.", alikeCount > 1 ? nullptr : "Choose a problem of which there are several with a proposal.");
	}};
	if (m_readOnly)
		Heading(Text("Problems"), counts);
	else
		HeadingWithButtons(Text("Problems"), counts, {}, labels, buttons);
	if (m_problems.size() > 1 || m_notes > 0)
		drawKinds();
	auto const scrollTo{listProblems()};
	BeginRows("rows");
	std::optional<std::size_t> clicked;
	std::optional<std::size_t> fixed;
	DrawRows(m_listed.size(), scrollTo, [this, &clicked, &fixed](std::size_t const row) { drawProblem(m_listed[row], clicked, fixed); });
	EndRows();
	EndIsland();
	if (fixed.has_value())
		Fix(*fixed);
	else if (fixAlike && m_problem.has_value())
		FixAlike(*m_problem);
	else if (clicked.has_value())
		GoToProblem(*clicked);
}

} // namespace package_tool
