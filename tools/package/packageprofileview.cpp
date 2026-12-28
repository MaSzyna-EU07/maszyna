/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageprofileview.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <span>

#include "imgui/imgui.h"
#include "tools/package/packagetexts.h"
#include "utilities/parser.h"

namespace package_tool {

namespace {

using rail_profile::Point;

constexpr std::size_t numbersOfPoint{5};

struct Colours {
	ImU32 rail;
	ImU32 blade;
	ImU32 normal;
	ImU32 axis;
};
Colours colours() {
	auto const dark{CurrentLook().Dark()};
	return {ImGui::GetColorU32(ImGuiCol_Text), dark ? IM_COL32(255, 160, 70, 255) : IM_COL32(200, 90, 20, 255), dark ? IM_COL32(90, 160, 240, 200) : IM_COL32(40, 100, 200, 200),
	        ImGui::GetColorU32(ImGuiCol_TextDisabled, .6f)};
}

// where the points of the profile go in the area: the scale and the corner of the area its smallest x and largest y go to
struct Mapping {
	float scale{1.f};
	float left{0.f};
	float top{0.f};
	ImVec2 origin{};

	ImVec2 Place(float const x, float const y) const { return {origin.x + (x - left) * scale, origin.y + (top - y) * scale}; }
};

Mapping mappingOf(std::vector<Point> const &points, ImVec2 const corner, ImVec2 const size) {
	auto const [left, right]{std::ranges::minmax(points, {}, &Point::x)};
	auto const [bottom, top]{std::ranges::minmax(points, {}, &Point::y)};
	auto const margin{Scaled(18.f)};
	auto const spanX{std::max(right.x - left.x, 1e-4f)};
	auto const spanY{std::max(top.y - bottom.y, 1e-4f)};
	Mapping mapping;
	mapping.scale = std::max(std::min((size.x - 2.f * margin) / spanX, (size.y - 2.f * margin) / spanY), 1.f);
	mapping.left = left.x;
	mapping.top = top.y;
	mapping.origin = {corner.x + (size.x - spanX * mapping.scale) * .5f, corner.y + (size.y - spanY * mapping.scale) * .5f};
	return mapping;
}

void drawHalf(ImDrawList &draw, Mapping const &mapping, std::span<Point const> const points, ImU32 const colour, ImU32 const normal) {
	auto const length{Scaled(9.f)};
	for (std::size_t point = 0; point < points.size(); ++point) {
		auto const at{mapping.Place(points[point].x, points[point].y)};
		if (point + 1 < points.size())
			draw.AddLine(at, mapping.Place(points[point + 1].x, points[point + 1].y), colour, Scaled(1.8f));
		draw.AddLine(at, {at.x + points[point].normalX * length, at.y - points[point].normalY * length}, normal, Scaled(1.f));
		draw.AddCircleFilled(at, Scaled(2.2f), colour);
	}
}

// the point with a ring around it and its number
void drawMark(ImDrawList &draw, Mapping const &mapping, std::vector<Point> const &points, std::size_t const point, ImU32 const colour) {
	if (point >= points.size())
		return;
	auto const at{mapping.Place(points[point].x, points[point].y)};
	draw.AddCircleFilled(at, Scaled(4.f), colour);
	draw.AddCircle(at, Scaled(8.f), colour, 0, Scaled(2.f));
	draw.AddText({at.x + Scaled(11.f), at.y - ImGui::GetFontSize() - Scaled(3.f)}, colour, std::format("{}", point + 1).c_str());
}

// what the colours of the lines stand for, in a row, a dash of the colour ahead of each
void drawLegend(ImDrawList &draw, ImVec2 at) {
	auto const [rail, blade, normal, axis]{colours()};
	std::array<std::pair<char const *, ImU32>, 3> const entries{{{"rail", rail}, {"blade of the switch", blade}, {"directions of the surface", normal}}};
	for (auto const &[name, colour] : entries) {
		auto const middle{at.y + ImGui::GetFontSize() * .5f};
		draw.AddLine({at.x, middle}, {at.x + Scaled(16.f), middle}, colour, Scaled(3.f));
		draw.AddText({at.x + Scaled(22.f), at.y}, ImGui::GetColorU32(ImGuiCol_Text), Text(name));
		at.x += Scaled(46.f) + ImGui::CalcTextSize(Text(name)).x;
	}
}

std::optional<std::size_t> nearestPoint(Mapping const &mapping, std::vector<Point> const &points, ImVec2 const mouse) {
	std::optional<std::size_t> nearest;
	auto least{Scaled(14.f) * Scaled(14.f)};
	for (std::size_t point = 0; point < points.size(); ++point) {
		auto const at{mapping.Place(points[point].x, points[point].y)};
		if (auto const distance{(at.x - mouse.x) * (at.x - mouse.x) + (at.y - mouse.y) * (at.y - mouse.y)}; distance < least) {
			least = distance;
			nearest = point;
		}
	}
	return nearest;
}

// the points of the record as they can be drawn: a number which isn't one where the point before has it
std::vector<Point> drawable(std::vector<double> const &numbers) {
	std::vector<Point> points;
	std::array<float, numbersOfPoint> kept{};
	for (std::size_t at = 0; at + numbersOfPoint <= numbers.size(); at += numbersOfPoint) {
		for (std::size_t number = 0; number < numbersOfPoint; ++number) {
			if (std::isfinite(numbers[at + number]))
				kept[number] = static_cast<float>(numbers[at + number]);
		}
		points.push_back({kept[0], kept[1], kept[2], kept[3], kept[4]});
	}
	return points;
}

// the first point with a number which isn't one
std::optional<std::size_t> faultyPoint(std::vector<double> const &numbers) {
	auto const found{std::ranges::find_if_not(numbers, [](double const number) { return std::isfinite(number); })};
	return found == numbers.end() ? std::nullopt : std::optional{static_cast<std::size_t>(found - numbers.begin()) / numbersOfPoint};
}

world_source_record::Field const &pointsField(world_source_record::Record const &record) {
	return world_source_record::FormOf(record)->fields.front();
}

// the words of a line of the text of a profile, its comment left out
std::vector<std::string_view> wordsOfLine(std::string_view line) {
	line = line.substr(0, line.find("//"));
	std::vector<std::string_view> words;
	std::size_t from{0};
	while ((from = line.find_first_not_of(rail_profile::text_breaks, from)) != std::string_view::npos) {
		auto const end{std::min(line.find_first_of(rail_profile::text_breaks, from), line.size())};
		words.push_back(line.substr(from, end - from));
		from = end;
	}
	return words;
}

} // namespace

ProfileLines ReadProfileLines(std::string_view const text) {
	ProfileLines read;
	std::size_t from{0};
	std::size_t line{0};
	while (from < text.size()) {
		auto const end{std::min(text.find('\n', from), text.size())};
		auto const words{wordsOfLine(text.substr(from, end - from))};
		from = end + 1;
		++line;
		if (words.empty())
			continue;
		std::array<float, numbersOfPoint> numbers{};
		std::string fault;
		std::size_t good{0};
		for (; good < std::min(words.size(), numbers.size()); ++good) {
			double number{0.};
			if (std::string const word{words[good]}; false == cParser::parseNumber(word, number) || false == std::isfinite(number)) {
				fault = std::format("\"{}\" isn't a number", word);
				break;
			}
			numbers[good] = static_cast<float>(number);
		}
		if (fault.empty() && words.size() != numbers.size())
			fault = std::format("{} numbers instead of five: x, y, normal x, normal y and u", words.size());
		if (fault.empty() || good >= 2)
			read.points.push_back({numbers[0], numbers[1], numbers[2], numbers[3], numbers[4]});
		if (false == fault.empty() && read.fault.empty()) {
			read.fault = std::move(fault);
			read.line = line;
			read.point = good >= 2 ? read.points.size() - 1 : read.points.size();
		}
	}
	return read;
}

void ProfileView::Reset() {
	m_record.reset();
	m_text.clear();
	m_refusal.clear();
	m_table.selected.reset();
	m_table.fault.reset();
}

void ProfileView::Select(std::size_t const point) {
	if (point == 0)
		return;
	m_table.selected = point - 1;
	m_table.scrollToSelected = true;
}

std::optional<ViewStatus> ProfileView::Draw(Document &document, Node const &node, Area const &area) {
	// read anew when the document has another text, as a change taken or dropped gives it
	if (auto text{document.NodeText(node)}; false == m_record.has_value() || text != m_text) {
		auto const selected{m_table.selected};
		Reset();
		m_table.selected = selected;
		m_record = rail_profile::RecordOf(ReadProfileLines(text).points);
		m_text = std::move(text);
	}
	auto const [outline, table]{SplitRows("##profilesplit", area, m_outlineShare, Scaled(160.f))};
	auto status{drawTable(document, node, table)};
	drawOutline(drawable(m_record->values.front().numbers), m_table.fault, outline);
	return status;
}

Area ProfileView::DrawOverText(std::string_view const text, Area const &area) {
	auto const [outline, rest]{SplitRows("##profilesplit", area, m_outlineShare, Scaled(160.f))};
	auto const read{ReadProfileLines(text)};
	auto const last{read.points.empty() ? 0 : read.points.size() - 1};
	drawOutline(read.points, read.fault.empty() ? std::nullopt : std::optional{std::min(read.point, last)}, outline);
	return rest;
}

std::string ProfileView::Unsaved() const {
	std::string text;
	if (false == Pending() || false == m_record.has_value())
		return text;
	auto const &numbers{m_record->values.front().numbers};
	for (std::size_t number = 0; number < numbers.size(); ++number)
		text += std::format("{}{}", numbers[number], number % numbersOfPoint + 1 == numbersOfPoint ? "\n" : " ");
	return text;
}

std::optional<ViewStatus> ProfileView::take(Document &document, Node const &node) {
	std::vector<Point> points;
	m_table.fault = faultyPoint(m_record->values.front().numbers);
	m_refusal = m_table.fault.has_value() ? std::format("Point {}: a number is missing or too large", *m_table.fault + 1) : rail_profile::PointsOf(*m_record, points);
	if (m_refusal.empty())
		m_refusal = document.Edit(node, rail_profile::Text(points));
	if (false == m_refusal.empty())
		return ViewStatus{std::format("This change can't be taken: {}", m_refusal), true};
	m_text = document.NodeText(node);
	return ViewStatus{document.Dirty() ? "Changed, not saved yet (Ctrl+S)." : "The same as on the disk.", false};
}

void ProfileView::addPoint(std::vector<double> &numbers) {
	auto const last{numbers.size() / numbersOfPoint};
	auto const from{std::min(m_table.selected.value_or(last), last == 0 ? 0 : last - 1)};
	std::vector point(numbersOfPoint, 0.);
	if (last > 0)
		std::copy_n(numbers.begin() + static_cast<std::ptrdiff_t>(from * numbersOfPoint), numbersOfPoint, point.begin());
	auto const place{last == 0 ? 0 : from + 1};
	numbers.insert(numbers.begin() + static_cast<std::ptrdiff_t>(place * numbersOfPoint), point.begin(), point.end());
	Select(place + 1);
}

std::optional<ViewStatus> ProfileView::drawTable(Document &document, Node const &node, Area const &area) {
	auto &numbers{m_record->values.front().numbers};
	auto changed{false};
	auto const readOnly{document.NodeReadOnly(node)};
	BeginIsland("points", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	constexpr std::array<char const *, 2> labels{"Add a point", "Edit as text"};
	HeadingWithButtons(Text("Points of the outline"), std::format("{}", numbers.size() / numbersOfPoint), {}, labels, [this, &numbers, &changed, &readOnly]() {
		auto const *const blocked{readOnly.empty() ? nullptr : readOnly.c_str()};
		ImGui::BeginDisabled(blocked != nullptr);
		if (PlainButton("Add a point")) {
			addPoint(numbers);
			changed = true;
		}
		Describe("Add a point", "Adds a point after the chosen one, at the same place. The first half of the points is the rail, the second the blade of a switch, so add one to each.", blocked);
		ImGui::SameLine();
		m_textAsked = PlainButton("Edit as text") || m_textAsked;
		ImGui::EndDisabled();
		Describe("Edit as text", "Shows the points as lines of five numbers, to paste or change many at once.", blocked);
	});
	if (false == m_refusal.empty())
		Wrapped(ErrorColour(), Message(std::format("Not taken: {}", m_refusal)));
	m_table.height = ImGui::GetContentRegionAvail().y;
	m_table.editable = readOnly.empty();
	changed = DrawVertices(pointsField(*m_record), m_record->values.front(), m_table) || changed;
	EndIsland();
	return changed ? take(document, node) : std::nullopt;
}

void ProfileView::drawOutline(std::vector<Point> const &points, std::optional<std::size_t> const fault, Area const &area) {
	BeginIsland("outline", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	std::string size;
	if (points.size() >= 2) {
		auto const [left, right]{std::ranges::minmax(points, {}, &Point::x)};
		auto const [bottom, top]{std::ranges::minmax(points, {}, &Point::y)};
		size = std::format("{:.1f} \xC3\x97 {:.1f} mm", (right.x - left.x) * 1000.f, (top.y - bottom.y) * 1000.f);
	}
	Heading(Text("Rail profile, seen along the track"), size);
	auto &draw{*ImGui::GetWindowDrawList()};
	drawLegend(draw, ImGui::GetCursorScreenPos());
	ImGui::Dummy(ImVec2{1.f, ImGui::GetFontSize()});
	auto const corner{ImGui::GetCursorScreenPos()};
	auto const room{ImGui::GetContentRegionAvail()};
	ImGui::InvisibleButton("##outline", ImVec2{std::max(room.x, 1.f), std::max(room.y, 1.f)});
	if (points.size() < 2) {
		draw.AddText(corner, ImGui::GetColorU32(ErrorColour()), Text("A profile needs two points at least."));
		EndIsland();
		return;
	}
	auto const mapping{mappingOf(points, corner, room)};
	auto const [rail, blade, normal, axis]{colours()};
	// the axes of the profile: the inner edge of the rail and the top of its head
	draw.PushClipRect(corner, {corner.x + room.x, corner.y + room.y}, true);
	draw.AddLine({mapping.Place(0.f, 0.f).x, corner.y}, {mapping.Place(0.f, 0.f).x, corner.y + room.y}, axis);
	draw.AddLine({corner.x, mapping.Place(0.f, 0.f).y}, {corner.x + room.x, mapping.Place(0.f, 0.f).y}, axis);
	std::span<Point const> const all{points};
	auto const half{points.size() / 2};
	drawHalf(draw, mapping, all.first(half), rail, normal);
	drawHalf(draw, mapping, all.subspan(half), blade, normal);
	if (m_table.selected.has_value() && m_table.selected != fault)
		drawMark(draw, mapping, points, *m_table.selected, ImGui::GetColorU32(ImGuiCol_CheckMark));
	if (fault.has_value())
		drawMark(draw, mapping, points, *fault, ImGui::GetColorU32(ErrorColour()));
	draw.PopClipRect();
	if (ImGui::IsItemHovered()) {
		auto const mouse{ImGui::GetIO().MousePos};
		auto const nearest{nearestPoint(mapping, points, mouse)};
		if (nearest.has_value())
			ImGui::SetTooltip("%s", Format("point {}: x {} m, y {} m", *nearest + 1, points[*nearest].x, points[*nearest].y).c_str());
		if (nearest.has_value() && ImGui::IsItemClicked())
			Select(*nearest + 1);
	}
	EndIsland();
}

} // namespace package_tool
