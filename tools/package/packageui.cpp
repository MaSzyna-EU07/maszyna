/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageui.h"

#include <algorithm>
#include <cmath>
#include <format>

#include "application/uidescription.h"
#include "application/uistyle.h"

namespace package_tool {

namespace {

Look &currentLook() {
	static Look look; // NOSONAR: the look of the frame, touched by the thread of the window only
	return look;
}

ImVec4 toned(int const onDark, int const onLight) {
	return ui_style::Colour(currentLook().Dark() ? onDark : onLight);
}

bool isLetterStart(char const byte) {
	return (static_cast<unsigned char>(byte) & 0xC0U) != 0x80U;
}

// the bar between two parts, dragged along the axis (0: x, 1: y): a short grip which lights up under the cursor
void splitBar(char const *id, Area const &bar, int const axis, float const room, float const least, float &share) {
	ImGui::SetCursorScreenPos(bar.min);
	ImGui::InvisibleButton(id, ImVec2{std::max(bar.size.x, 1.f), std::max(bar.size.y, 1.f)});
	auto const active{ImGui::IsItemActive()};
	auto const hovered{ImGui::IsItemHovered()};
	if (active && room > 0.f) {
		auto const moved{axis == 0 ? ImGui::GetIO().MouseDelta.x : ImGui::GetIO().MouseDelta.y};
		share = std::clamp(share + moved / room, least / room, 1.f - least / room);
	}
	if (active || hovered)
		ImGui::SetMouseCursor(axis == 0 ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
	ImVec2 const centre{bar.min.x + bar.size.x * .5f, bar.min.y + bar.size.y * .5f};
	auto const half{Scaled(14.f)};
	auto const thick{Scaled(1.5f)};
	ImVec2 const reach{axis == 0 ? thick : half, axis == 0 ? half : thick};
	auto const colour{ImGui::GetColorU32(active || hovered ? ImGuiCol_SeparatorHovered : ImGuiCol_ScrollbarGrab)};
	ImGui::GetWindowDrawList()->AddRectFilled({centre.x - reach.x, centre.y - reach.y}, {centre.x + reach.x, centre.y + reach.y}, colour, thick);
}

// the lengths of the first part and of the bar, of the length of the area
std::pair<float, float> splitLengths(float const length, float &share, float const least, float &kept) {
	auto const bar{Scaled(10.f)};
	auto const room{std::max(length - bar, 1.f)};
	kept = std::min(least, room / 3.f);
	return {std::round(std::clamp(share * room, kept, room - kept)), bar};
}

void drawRow(ImVec2 const position, float const width, Row const &row) {
	auto &list{*ImGui::GetWindowDrawList()};
	auto const pad{Scaled(8.f)};
	auto const y{std::round(position.y + (RowHeight() - ImGui::GetFontSize()) * .5f)};
	auto const left{position.x + pad + row.indent};
	auto right{position.x + width - pad};
	if (false == row.detail.empty()) {
		// the detail has the room the text leaves, and a third of the row at the least
		auto const textWidth{ImGui::CalcTextSize(row.text.c_str()).x};
		auto const room{std::max((right - left) * .33f, right - left - textWidth - 2.f * pad)};
		auto const detailWidth{std::min(ImGui::CalcTextSize(row.detail.c_str()).x, room)};
		ImVec2 const at{right - detailWidth, y};
		ImGui::PushStyleColor(ImGuiCol_Text, QuietColour());
		ImGui::RenderTextEllipsis(&list, at, {right, y + ImGui::GetFontSize()}, right, right, row.detail.c_str(), nullptr, nullptr);
		ImGui::PopStyleColor();
		right = at.x - pad;
	}
	if (row.colour.w > 0.f)
		ImGui::PushStyleColor(ImGuiCol_Text, row.colour);
	// cut in the middle: the names of a list often differ at their ends
	auto const shown{CutMiddle(row.text, right - left)};
	ImGui::RenderTextEllipsis(&list, {left, y}, {right, y + ImGui::GetFontSize()}, right, right, shown.c_str(), nullptr, nullptr);
	if (row.colour.w > 0.f)
		ImGui::PopStyleColor();
}

void rowTooltip(Row const &row, float const width) {
	if (false == ImGui::IsItemHovered())
		return;
	auto const cut{ImGui::CalcTextSize(row.text.c_str()).x + ImGui::CalcTextSize(row.detail.c_str()).x + row.indent + Scaled(32.f) > width};
	if (false == row.tooltip.empty())
		ImGui::SetTooltip("%s", row.tooltip.c_str());
	else if (cut)
		ImGui::SetTooltip("%s\n%s", row.text.c_str(), row.detail.c_str());
}

} // namespace

void ApplyLook(Look const &look, int const accent) {
	currentLook() = look;
	ui_style::SetGeometry(true, look.scale);
	ui_style::SetColours(look.Dark() ? ui_style::dark : ui_style::light, accent, 1.f);
}

Look const &CurrentLook() {
	return currentLook();
}

float Scaled(float const length) {
	return length * currentLook().scale;
}

ImVec4 ErrorColour() {
	return toned(0xff7a70, 0xc2281f);
}

ImVec4 WarningColour() {
	return toned(0xf2c230, 0x8f6400);
}

ImVec4 FineColour() {
	return toned(0x86c447, 0x3f7a12);
}

ImVec4 SlotColour() {
	return toned(0x8cb4ff, 0x2a55e5);
}

ImVec4 QuietColour() {
	return ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
}

std::pair<Area, Area> SplitColumns(char const *id, Area const &area, float &share, float const least) {
	auto kept{0.f};
	auto const [first, bar]{splitLengths(area.size.x, share, least, kept)};
	splitBar(id, {{area.min.x + first, area.min.y}, {bar, area.size.y}}, 0, area.size.x - bar, kept, share);
	return {{area.min, {first, area.size.y}}, {{area.min.x + first + bar, area.min.y}, {area.size.x - first - bar, area.size.y}}};
}

std::pair<Area, Area> SplitRows(char const *id, Area const &area, float &share, float const least) {
	auto kept{0.f};
	auto const [first, bar]{splitLengths(area.size.y, share, least, kept)};
	splitBar(id, {{area.min.x, area.min.y + first}, {area.size.x, bar}}, 1, area.size.y - bar, kept, share);
	return {{area.min, {area.size.x, first}}, {{area.min.x, area.min.y + first + bar}, {area.size.x, area.size.y - first - bar}}};
}

void BeginIsland(char const *id, Area const &area, ImGuiWindowFlags const flags) {
	auto const &style{ImGui::GetStyle()};
	auto const rounding{style.WindowRounding};
	// a size of 0 is the room left to imgui
	ImVec2 const size{std::max(area.size.x, 1.f), std::max(area.size.y, 1.f)};
	ui_style::DrawShadow(*ImGui::GetWindowDrawList(), area.min, size, rounding, CurrentLook().scale, CurrentLook().Dark());
	ImGui::SetCursorScreenPos(area.min);
	ImGui::PushStyleColor(ImGuiCol_ChildBg, style.Colors[ImGuiCol_WindowBg]);
	ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, rounding);
	ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, style.WindowBorderSize);
	ImGui::BeginChild(id, size, ImGuiChildFlags_Borders, flags);
	ImGui::PopStyleVar(2);
	ImGui::PopStyleColor();
}

void EndIsland() {
	ImGui::EndChild();
}

void Heading(std::string const &kind, std::string const &name, float const room) {
	auto *const bold{CurrentLook().bold};
	auto const width{ImGui::GetContentRegionAvail().x - room};
	if (bold != nullptr)
		ImGui::PushFont(bold);
	auto const shown{CutMiddle(name, width)};
	if (bold != nullptr)
		ImGui::PopFont();
	ImGui::BeginGroup();
	ui_style::IslandHeading(kind.c_str(), shown.c_str(), bold);
	ImGui::EndGroup();
	if (shown != name && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", name.c_str());
}

void HeadingWithButtons(std::string const &kind, std::string const &name, std::span<char const *const> const labels, std::function<void()> const &buttons) {
	auto const &style{ImGui::GetStyle()};
	auto width{0.f};
	for (auto const *const label : labels)
		width += ImGui::CalcTextSize(label, nullptr, true).x + 2.f * style.FramePadding.x + style.ItemSpacing.x;
	auto const top{ImGui::GetCursorPos()};
	auto const right{top.x + ImGui::GetContentRegionAvail().x};
	Heading(kind, name, width);
	auto const below{ImGui::GetCursorPos()};
	ImGui::SetCursorPos({std::max(top.x, right - width + style.ItemSpacing.x), top.y});
	buttons();
	ImGui::SetCursorPos(below);
}

void SmallHeading(std::string const &text) {
	ImGui::Dummy(ImVec2{1.f, Scaled(4.f)});
	ImGui::TextDisabled("%s", text.c_str());
}

std::string CountText(std::size_t const shown, std::size_t const all) {
	return shown == all ? std::format("{}", all) : std::format("{} of {}", shown, all);
}

std::string CutMiddle(std::string_view const text, float const width, std::function<float(std::string_view)> const &measure) {
	if (measure(text) <= width)
		return std::string{text};
	// the most letters which fit, more of them from the end: a path ends with the name of its file
	auto const cut{[text](std::size_t const kept) {
		auto head{kept * 2 / 5};
		auto tail{text.size() - (kept - head)};
		while (head > 0 && false == isLetterStart(text[head]))
			--head;
		while (tail < text.size() && false == isLetterStart(text[tail]))
			++tail;
		return std::string{text.substr(0, head)} + "\xE2\x80\xA6" + std::string{text.substr(tail)};
	}};
	std::size_t least{0};
	auto most{text.size()};
	while (least + 1 < most) {
		auto const middle{(least + most) / 2};
		if (measure(cut(middle)) <= width)
			least = middle;
		else
			most = middle;
	}
	return cut(least);
}

std::string CutMiddle(std::string_view const text, float const width) {
	return CutMiddle(text, width, [](std::string_view const part) { return ImGui::CalcTextSize(part.data(), part.data() + part.size()).x; });
}

void CutText(std::string const &text, float const width) {
	auto const shown{CutMiddle(text, width)};
	ImGui::TextUnformatted(shown.c_str());
	if (shown != text && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", text.c_str());
}

void Wrapped(ImVec4 const &colour, std::string const &text) {
	ImGui::PushStyleColor(ImGuiCol_Text, colour);
	ImGui::TextWrapped("%s", text.c_str());
	ImGui::PopStyleColor();
}

void BeginRows(char const *id, float const height) {
	ImGui::BeginChild(id, ImVec2{0.f, height});
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2{ImGui::GetStyle().ItemSpacing.x, Scaled(1.f)});
}

void EndRows() {
	ImGui::PopStyleVar();
	ImGui::EndChild();
}

void ScrollToRow(std::ptrdiff_t const row) {
	ImGui::SetScrollY(std::max(0.f, static_cast<float>(row) * (RowHeight() + ImGui::GetStyle().ItemSpacing.y) - ImGui::GetWindowHeight() * .3f));
}

float RowHeight() {
	return std::round(ImGui::GetFontSize() + Scaled(8.f));
}

bool SelectableRow(int const id, Row const &row, bool const selected) {
	auto const position{ImGui::GetCursorScreenPos()};
	auto const width{ImGui::GetContentRegionAvail().x};
	ImGui::PushID(id);
	// the background of the row drawn by hand: a selectable has square corners
	auto const clicked{ImGui::InvisibleButton("##row", ImVec2{std::max(width, 1.f), RowHeight()})};
	auto const hovered{ImGui::IsItemHovered()};
	if (selected || hovered)
		ImGui::GetWindowDrawList()->AddRectFilled(position, {position.x + width, position.y + RowHeight()}, ImGui::GetColorU32(selected ? ImGuiCol_Header : ImGuiCol_HeaderHovered),
		                                          ImGui::GetStyle().FrameRounding);
	drawRow(position, width, row);
	rowTooltip(row, width);
	ImGui::PopID();
	return clicked;
}

void PlainRow(Row const &row) {
	auto const position{ImGui::GetCursorScreenPos()};
	auto const width{ImGui::GetContentRegionAvail().x};
	ImGui::Dummy(ImVec2{std::max(width, 1.f), RowHeight()});
	drawRow(position, width, row);
	rowTooltip(row, width);
}

void Describe(char const *title, char const *description) {
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", title);
	ui::rest_description(description, title, CurrentLook().bold);
}

bool MainButton(char const *label, bool const ready) {
	if (false == ready)
		return ImGui::Button(label);
	auto const accent{ImGui::GetStyleColorVec4(ImGuiCol_SliderGrab)};
	ImGui::PushStyleColor(ImGuiCol_Button, accent);
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4{accent.x, accent.y, accent.z, .85f});
	ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4{accent.x, accent.y, accent.z, .7f});
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4{1.f, 1.f, 1.f, 1.f});
	auto const clicked{ImGui::Button(label)};
	ImGui::PopStyleColor(4);
	return clicked;
}

bool QuietButton(char const *label) {
	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.f, 0.f, 0.f, 0.f});
	ImGui::PushStyleColor(ImGuiCol_Text, QuietColour());
	auto const clicked{ImGui::Button(label)};
	ImGui::PopStyleColor(2);
	return clicked;
}

std::size_t Segments(std::span<char const *const> const labels, std::size_t chosen) {
	auto const gap{Scaled(4.f)};
	auto const width{(ImGui::GetContentRegionAvail().x - gap * static_cast<float>(labels.size() - 1)) / static_cast<float>(labels.size())};
	auto const before{chosen};
	for (std::size_t index = 0; index < labels.size(); ++index) {
		if (index > 0)
			ImGui::SameLine(0.f, gap);
		if (index == before)
			ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_HeaderActive));
		if (ImGui::Button(labels[index], ImVec2{width, 0.f}))
			chosen = index;
		if (index == before)
			ImGui::PopStyleColor();
	}
	return chosen;
}

bool RemoveButton(char const *id) {
	auto const side{ImGui::GetFrameHeight()};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(id, ImVec2{side, side})};
	auto const hovered{ImGui::IsItemHovered()};
	auto &list{*ImGui::GetWindowDrawList()};
	if (hovered)
		list.AddRectFilled(position, {position.x + side, position.y + side}, ImGui::GetColorU32(ImGuiCol_FrameBgHovered), ImGui::GetStyle().FrameRounding);
	ImVec2 const centre{position.x + side * .5f, position.y + side * .5f};
	auto const reach{side * .16f};
	auto const colour{ImGui::GetColorU32(hovered ? ImGuiCol_Text : ImGuiCol_TextDisabled)};
	list.AddLine({centre.x - reach, centre.y - reach}, {centre.x + reach, centre.y + reach}, colour, Scaled(1.4f));
	list.AddLine({centre.x - reach, centre.y + reach}, {centre.x + reach, centre.y - reach}, colour, Scaled(1.4f));
	return clicked;
}

void PushMono() {
	ImGui::PushFont(CurrentLook().mono);
}

} // namespace package_tool
