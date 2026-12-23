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
#include <format>
#include <span>

#include "imgui/imgui.h"

namespace package_tool {

namespace {

constexpr ImU32 railColour{IM_COL32(230, 230, 230, 255)};
constexpr ImU32 bladeColour{IM_COL32(240, 170, 60, 255)};
constexpr ImU32 normalColour{IM_COL32(90, 160, 240, 200)};
constexpr ImU32 axisColour{IM_COL32(110, 110, 110, 255)};
// the length of a normal drawn, in pixels
constexpr float normalLength{10.f};

// where the points of the profile go in the area: the scale and the corner of the area its smallest x and largest y go to
struct Mapping {
	float scale{1.f};
	float left{0.f};
	float top{0.f};
	ImVec2 origin{};

	ImVec2 Place(float const x, float const y) const { return {origin.x + (x - left) * scale, origin.y + (top - y) * scale}; }
};

void drawOutline(ImDrawList &draw, Mapping const &mapping, std::span<rail_profile::Point const> const points, ImU32 const colour) {
	for (std::size_t point = 0; point < points.size(); ++point) {
		auto const at{mapping.Place(points[point].x, points[point].y)};
		if (point + 1 < points.size())
			draw.AddLine(at, mapping.Place(points[point + 1].x, points[point + 1].y), colour, 2.f);
		draw.AddLine(at, {at.x + points[point].normalX * normalLength, at.y - points[point].normalY * normalLength}, normalColour);
		draw.AddCircleFilled(at, 2.5f, colour);
	}
}

} // namespace

void DrawRailProfile(std::vector<rail_profile::Point> const &points, float const height) {
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const corner{ImGui::GetCursorScreenPos()};
	ImGui::InvisibleButton("##profile", ImVec2{std::max(width, 1.f), std::max(height, 1.f)});
	auto &draw{*ImGui::GetWindowDrawList()};
	draw.AddRect(corner, {corner.x + width, corner.y + height}, axisColour);
	if (points.size() < 2) {
		draw.AddText({corner.x + 8.f, corner.y + 8.f}, axisColour, "the text doesn't read to a profile");
		return;
	}
	auto const [left, right]{std::ranges::minmax(points, {}, &rail_profile::Point::x)};
	auto const [bottom, top]{std::ranges::minmax(points, {}, &rail_profile::Point::y)};
	constexpr float margin{16.f};
	auto const spanX{std::max(right.x - left.x, 1e-4f)};
	auto const spanY{std::max(top.y - bottom.y, 1e-4f)};
	Mapping mapping;
	mapping.scale = std::min((width - 2.f * margin) / spanX, (height - 2.f * margin) / spanY);
	mapping.left = left.x;
	mapping.top = top.y;
	mapping.origin = {corner.x + (width - spanX * mapping.scale) * .5f, corner.y + (height - spanY * mapping.scale) * .5f};
	// the axes of the profile: x = 0 and y = 0, the top of the head, where they cross the area
	if (left.x <= 0.f && right.x >= 0.f)
		draw.AddLine(mapping.Place(0.f, top.y), mapping.Place(0.f, bottom.y), axisColour);
	if (bottom.y <= 0.f && top.y >= 0.f)
		draw.AddLine(mapping.Place(left.x, 0.f), mapping.Place(right.x, 0.f), axisColour);
	std::span<rail_profile::Point const> const all{points};
	auto const half{points.size() / 2};
	drawOutline(draw, mapping, all.first(half), railColour);
	drawOutline(draw, mapping, all.subspan(half), bladeColour);
	draw.AddText({corner.x + 8.f, corner.y + 6.f}, railColour, "rail");
	draw.AddText({corner.x + 48.f, corner.y + 6.f}, bladeColour, "blade");
	auto const size{std::format("{:.1f} x {:.1f} mm", spanX * 1000.f, spanY * 1000.f)};
	draw.AddText({corner.x + 8.f, corner.y + height - ImGui::GetTextLineHeight() - 6.f}, axisColour, size.c_str());
	if (ImGui::IsItemHovered()) {
		auto const mouse{ImGui::GetIO().MousePos};
		ImGui::SetTooltip("x %.4f m, y %.4f m", static_cast<double>(left.x + (mouse.x - mapping.origin.x) / mapping.scale),
		                  static_cast<double>(top.y - (mouse.y - mapping.origin.y) / mapping.scale));
	}
}

} // namespace package_tool
