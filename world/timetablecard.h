/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// the card of a timetable (karta rozkladu jazdy) as the SKSRJ generator draws it: what a timetable in a json file
// (world/timetablejson.h) brings to be shown as it is (application/timetablecardview.h)
namespace timetable {

enum class CardShape : std::uint8_t {
	line,
	rectangle,
	polygon,
	text
};

// one thing drawn on a page. the measures are in points, from the top left corner of the page down
struct CardElement {
	CardShape shape{CardShape::line};
	// line: its ends. rectangle: two opposite corners. text: the left end of its base line
	float x1{0.f};
	float y1{0.f};
	float x2{0.f};
	float y2{0.f};
	float width{0.f}; // of the line, or of the text as the generator measured it
	std::vector<float> points; // of the polygon, a convex one: x, y, x, y...
	std::string text; // utf-8
	bool bold{false};
	bool clock{false}; // the text is a time of the timetable, HH:MM
	std::array<std::uint8_t, 3> color{0, 0, 0}; // as on paper, black on white
};

struct CardPage {
	float width{0.f};
	float height{0.f};
	float header{0.f}; // the part at the top which stays in place as the page scrolls
	std::vector<CardElement> elements;
};

// the row of a station on the first page. of no height for a station the card leaves out
struct CardRow {
	float top{0.f};
	float bottom{0.f};
};

struct Card {
	std::vector<CardPage> pages; // drawn one under another
	std::vector<CardRow> rows; // of the stations of the timetable, from 1: entry 0 is empty
};

// the card with its times moved by the minutes the timetable is moved by
std::shared_ptr<Card const> MovedInTime(Card const &Source, int Minutes);

} // namespace timetable
