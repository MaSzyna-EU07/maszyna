/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/timetablecardview.h"

#include "application/uilayer.h"
#include "utilities/Globals.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

// the two tones of the card: what is white and what is black on paper
struct Tones {
	glm::vec3 paper;
	glm::vec3 ink;
};

Tones cardTones() {
	return Global.ui_timetable_dark ? Tones{{0.086f, 0.094f, 0.110f}, {0.922f, 0.922f, 0.902f}} : Tones{{1.f, 1.f, 1.f}, {0.f, 0.f, 0.f}};
}

ImU32 imguiColor(glm::vec3 const &color, float const alpha = 1.f) {
	return ImGui::ColorConvertFloat4ToU32(ImVec4(color.r, color.g, color.b, alpha));
}

// draws the elements of a page with its top left corner at the origin, those within the clip rectangle of the window
class PagePainter {
  public:
	PagePainter(ImVec2 const &pageOrigin, float const pageScale, Tones const &pageTones) : origin{pageOrigin}, scale{pageScale}, tones{pageTones} {}

	void Draw(timetable::CardPage const &page) const {
		for (auto const &element : page.elements) {
			using enum timetable::CardShape;
			switch (element.shape) {
			case line:
				drawLine(element);
				break;
			case rectangle:
				fill(position(element.x1, element.y1), position(element.x2, element.y2), tone(element));
				break;
			case polygon:
				drawPolygon(element);
				break;
			case text:
				drawText(element);
				break;
			}
		}
	}

	// a band across the page
	void Band(timetable::CardPage const &page, float const top, float const bottom, ImU32 const color) const {
		fill(position(0.f, top), position(page.width, bottom), color);
	}

  private:
	ImVec2 position(float const x, float const y) const { return {origin.x + x * scale, origin.y + y * scale}; }

	// a color of the paper card, between the black of the print and the white of the paper
	ImU32 tone(timetable::CardElement const &element) const {
		auto mix{glm::vec3{element.color[0], element.color[1], element.color[2]} / 255.f};
		if (Global.ui_timetable_dark) {
			// the greys stay as readable on dark paper as they are on white
			mix = glm::pow(mix, glm::vec3{2.f});
		}
		return imguiColor(glm::mix(tones.ink, tones.paper, mix));
	}

	bool visible(float const top, float const bottom) const { return bottom >= list->GetClipRectMin().y && top <= list->GetClipRectMax().y; }

	// along the pixels, so that the thin lines of the table are sharp
	void fill(ImVec2 const &from, ImVec2 const &to, ImU32 const color) const {
		if (visible(from.y, to.y)) {
			list->AddRectFilled({std::round(from.x), std::round(from.y)}, {std::round(to.x), std::round(to.y)}, color);
		}
	}

	void drawLine(timetable::CardElement const &element) const {
		auto const from{position(std::min(element.x1, element.x2), std::min(element.y1, element.y2))};
		auto const to{position(std::max(element.x1, element.x2), std::max(element.y1, element.y2))};
		auto const thickness{std::max(1.f, std::round(element.width * scale))};
		if (element.y1 == element.y2) {
			auto const y{std::round(from.y - thickness * 0.5f)};
			fill({from.x, y}, {to.x, y + thickness}, tone(element));
		}
		else if (element.x1 == element.x2) {
			auto const x{std::round(from.x - thickness * 0.5f)};
			fill({x, from.y}, {x + thickness, to.y}, tone(element));
		}
		else if (visible(from.y, to.y)) {
			list->AddLine(position(element.x1, element.y1), position(element.x2, element.y2), tone(element), thickness);
		}
	}

	void drawPolygon(timetable::CardElement const &element) const {
		std::vector<ImVec2> points;
		for (std::size_t i = 1; i < element.points.size(); i += 2) {
			points.push_back(position(element.points[i - 1], element.points[i]));
		}
		list->AddConvexPolyFilled(points.data(), static_cast<int>(points.size()), tone(element));
	}

	void drawText(timetable::CardElement const &element) const {
		// most of a long card is scrolled out of view: its texts aren't worth measuring
		auto const baseline{position(element.x1, element.y1)};
		if (false == visible(baseline.y - textReach * scale, baseline.y + textReach * scale)) {
			return;
		}
		auto *bold{ui_layer::font_card_bold != nullptr ? ui_layer::font_card_bold : ui_layer::font_card};
		auto *font{element.bold ? bold : ui_layer::font_card};
		if (font == nullptr) {
			font = ImGui::GetFont();
		}
		// the size at which the text is as wide as the card has it, whatever font the generator measured it with
		auto const *begin{element.text.data()};
		auto const *end{begin + element.text.size()};
		auto const width{font->CalcTextSizeA(font->FontSize, FLT_MAX, 0.f, begin, end).x};
		if (width <= 0.f || element.width <= 0.f) {
			return;
		}
		auto const size{font->FontSize * element.width * scale / width};
		auto const top{baseline.y - font->Ascent * size / font->FontSize};
		if (visible(top, top + size)) {
			list->AddText(font, size, {baseline.x, top}, tone(element), begin, end);
		}
	}

	// further from its base line than any text of a card reaches, in points
	static float constexpr textReach{40.f};

	ImVec2 origin;
	float scale;
	Tones tones;
	ImDrawList *list{ImGui::GetWindowDrawList()};
};

// the row of the station the train makes for or stands at, and the color it is marked with
struct Mark {
	timetable::CardRow row;
	glm::vec3 color;
};

// draws a page at the cursor, from under its header on, and moves the cursor past it
void drawPage(timetable::CardPage const &page, float const header, float const scale, Tones const &tones, Mark const *mark) {
	auto const origin{ImGui::GetCursorScreenPos()};
	PagePainter const painter{{origin.x, origin.y - header * scale}, scale, tones};
	if (mark != nullptr) {
		painter.Band(page, mark->row.top, mark->row.bottom, imguiColor(mark->color));
	}
	painter.Draw(page);
	if (mark != nullptr) {
		// the stations the train has behind it
		painter.Band(page, header, mark->row.top, imguiColor(tones.paper, 0.6f));
	}
	ImGui::Dummy({page.width * scale, (page.height - header) * scale});
}

// how far down the window the row of the station is put as the train makes for the next one
float constexpr stationPlace{0.15f};

} // namespace

void TimetableCardView::Render(timetable::Card const &Card, int const Station, std::optional<glm::vec3> const &Statecolor) {
	auto const &first{Card.pages.front()};
	auto const tones{cardTones()};

	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {0.f, 0.f});
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {0.f, 0.f});
	ImGui::PushStyleColor(ImGuiCol_ChildBg, imguiColor(tones.paper));

	// the scrollbar is always there, under the header too, for both parts to be of the same width
	auto const scale{std::max(1.f, ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ScrollbarSize) / first.width};
	// a child of no height would take all the window
	if (auto const height{std::round(first.header * scale)}; height > 0.f) {
		if (ImGui::BeginChild("card header", {0.f, height}, ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
			PagePainter{ImGui::GetCursorScreenPos(), scale, tones}.Draw(first);
		}
		ImGui::EndChild();
	}

	if (ImGui::BeginChild("card", {0.f, 0.f}, ImGuiChildFlags_None, ImGuiWindowFlags_AlwaysVerticalScrollbar)) {
		auto const known{Station >= 1 && Station < static_cast<int>(Card.rows.size())};
		// mixed here rather than by blending, which the renderers do each in their own color space
		Mark const mark{known ? Card.rows[Station] : timetable::CardRow{}, Statecolor ? glm::mix(tones.paper, *Statecolor, 0.55f) : glm::mix(tones.paper, tones.ink, 0.14f)};
		if (known && (&Card != shownCard || Station != shownStation)) {
			ImGui::SetScrollY(std::max(0.f, (mark.row.top - first.header) * scale - ImGui::GetWindowHeight() * stationPlace));
			shownCard = &Card;
			shownStation = Station;
		}
		for (auto const &page : Card.pages) {
			// the header of the first page has its own place above
			auto const isFirst{&page == &first};
			drawPage(page, isFirst ? page.header : 0.f, scale, tones, isFirst && known ? &mark : nullptr);
		}
	}
	ImGui::EndChild();

	ImGui::PopStyleColor();
	ImGui::PopStyleVar(2);
}
