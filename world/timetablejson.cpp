/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/timetablejson.h"

#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/stationnames.h"
#include "world/timetablecard.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <optional>
#include <string_view>

#include <nlohmann/json.hpp>

namespace Mtable {

namespace {

using nlohmann::json;

int constexpr formatVersion{1};

// the readers of the values take a missing one, and one of another type, for the default

double toNumber(json const &value, double const fallback = 0.0) {
	// what is drawn and looked up stays within a float, whatever the file says
	return value.is_number() ? std::clamp(value.get<double>(), -1e6, 1e6) : fallback;
}

double number(json const &block, char const *name, double const fallback = 0.0) {
	auto const found{block.find(name)};
	return found != block.end() ? toNumber(*found, fallback) : fallback;
}

float element(json const &block, std::size_t const index) {
	return index < block.size() ? static_cast<float>(toNumber(block[index])) : 0.f;
}

std::string text(json const &block, char const *name) {
	auto const found{block.find(name)};
	return found != block.end() && found->is_string() ? found->get<std::string>() : std::string{};
}

std::string elementText(json const &block, std::size_t const index) {
	return index < block.size() && block[index].is_string() ? block[index].get<std::string>() : std::string{};
}

// an array of the block, or an empty one
json const &list(json const &block, char const *name) {
	static json const empty = json::array();
	auto const found{block.find(name)};
	return found != block.end() && found->is_array() ? *found : empty;
}

// a name the way the text timetables write it: in windows-1250, with underscores for spaces
std::string stationLabel(std::string const &name) {
	auto label{utf8_to_win1250(name)};
	std::ranges::replace(label, ' ', '_');
	return label;
}

struct ClockTime {
	int hour;
	float minute;
};

// a time given in minutes since midnight, if there is one
std::optional<ClockTime> clockTime(json const &block, char const *name) {
	auto const minutes{number(block, name, -1.0)};
	if (minutes < 0.0) {
		return std::nullopt;
	}
	auto const time{std::fmod(minutes, 24.0 * 60.0)};
	auto const hour{static_cast<int>(time / 60.0)};
	return ClockTime{hour, static_cast<float>(time - hour * 60.0)};
}

void readTimes(json const &block, TMTableEntry &record) {
	auto arrival{clockTime(block, "arrival")};
	auto departure{clockTime(block, "departure")};
	if (auto const stop{block.find("stop")}; stop != block.end() && stop->is_boolean() && stop->get<bool>()) {
		// the first station has no arrival and the last one no departure, but the train stands at both
		arrival = arrival ? arrival : departure;
		departure = departure ? departure : arrival;
	}
	else {
		departure = departure ? departure : arrival;
		arrival.reset();
	}
	if (arrival) {
		record.Ah = arrival->hour;
		record.Am = arrival->minute;
	}
	if (departure) {
		record.Dh = departure->hour;
		record.Dm = departure->minute;
	}
}

// the station ware, the list the second row of a station has in the text timetables, and what it holds
void readWare(json const &block, TMTableEntry &record, TMTableEntry const &previous, int &activeRadioChannel) {
	for (auto const &entry : list(block, "ware")) {
		if (false == entry.is_string()) {
			continue;
		}
		auto const ware{utf8_to_win1250(entry.get<std::string>())};
		record.is_maintenance = record.is_maintenance || ware == "pt";
		if (false == record.StationWare.empty()) {
			record.StationWare += ',';
		}
		record.StationWare += ware;
	}
	record.flags = previous.flags;
	record.StationWare = timetable::extract_flags(record.StationWare, record.flags);
	read_radio_channel(record, activeRadioChannel);
}

int readStations(json const &stations, timetable_data &data, timetable::Card &card) {
	if (stations.size() > MaxTTableSize) {
		return timetable_too_long;
	}
	auto activeRadioChannel{-1};
	card.rows.emplace_back();
	for (auto const &station : stations) {
		auto const name{text(station, "name")};
		auto const stopPoint{text(station, "stopPoint")};
		if (name.empty() && stopPoint.empty()) {
			return timetable_malformed;
		}
		auto const &previous{data.TimeTable[data.StationCount]};
		++data.StationCount;
		auto &record{data.TimeTable[data.StationCount]};
		record.StationLabel = stationLabel(name.empty() ? stopPoint : name);
		record.StationName = timetable::station_ascii(stationLabel(stopPoint.empty() ? name : stopPoint));
		record.km = static_cast<float>(number(station, "km"));
		record.vmax = static_cast<float>(number(station, "vmax", previous.vmax));
		record.TrackNo = number(station, "tracks", 1.0) >= 2.0 ? 2 : 1;
		readTimes(station, record);
		readWare(station, record, previous, activeRadioChannel);
		card.rows.push_back({static_cast<float>(number(station, "top")), static_cast<float>(number(station, "bottom"))});
	}
	return data.StationCount > 0 ? 0 : timetable_malformed;
}

// #RRGGBB, or black
std::array<std::uint8_t, 3> color(std::string_view const code) {
	std::array<std::uint8_t, 3> channels{0, 0, 0};
	auto value{0u};
	if (code.size() != 7 || code.front() != '#' || std::from_chars(code.data() + 1, code.data() + code.size(), value, 16).ptr != code.data() + code.size()) {
		return channels;
	}
	channels = {static_cast<std::uint8_t>(value >> 16), static_cast<std::uint8_t>(value >> 8 & 0xff), static_cast<std::uint8_t>(value & 0xff)};
	return channels;
}

// one element of the drawing, if it's of a kind known here: a later version of the generator can bring others
std::optional<timetable::CardElement> cardElement(json const &operation) {
	using enum timetable::CardShape;
	if (false == operation.is_array()) {
		return std::nullopt;
	}
	auto const kind{elementText(operation, 0)};
	timetable::CardElement result;
	if (kind == "line") {
		result.shape = line;
		result.x1 = element(operation, 1);
		result.y1 = element(operation, 2);
		result.x2 = element(operation, 3);
		result.y2 = element(operation, 4);
		result.width = element(operation, 5);
		result.color = color(elementText(operation, 6));
		return result;
	}
	if (kind == "rect") {
		result.shape = rectangle;
		result.x1 = element(operation, 1);
		result.y1 = element(operation, 2);
		result.x2 = result.x1 + element(operation, 3);
		result.y2 = result.y1 + element(operation, 4);
		result.color = color(elementText(operation, 5));
		return result;
	}
	if (kind == "polygon" && operation.size() > 1 && operation[1].is_array()) {
		result.shape = polygon;
		for (auto const &coordinate : operation[1]) {
			result.points.push_back(static_cast<float>(toNumber(coordinate)));
		}
		result.color = color(elementText(operation, 2));
		return result;
	}
	if (kind == "text") {
		// the size of the font (4) follows from the width, see application/timetablecardview.cpp
		auto const style{elementText(operation, 5)};
		result.shape = timetable::CardShape::text;
		result.x1 = element(operation, 1);
		result.y1 = element(operation, 2);
		result.width = element(operation, 3);
		result.bold = contains(style, 'b');
		result.clock = contains(style, 't');
		result.text = elementText(operation, 6);
		result.color = color(elementText(operation, 7));
		return result;
	}
	return std::nullopt;
}

void readPages(json const &pages, timetable::Card &card) {
	for (auto const &source : pages) {
		timetable::CardPage page;
		page.width = static_cast<float>(number(source, "width"));
		page.height = static_cast<float>(number(source, "height"));
		page.header = static_cast<float>(std::clamp(number(source, "header"), 0.0, static_cast<double>(std::max(page.height, 0.f))));
		if (page.width <= 0.f || page.height <= 0.f) {
			continue;
		}
		for (auto const &operation : list(source, "ops")) {
			if (auto drawn{cardElement(operation)}; drawn) {
				page.elements.emplace_back(std::move(*drawn));
			}
		}
		card.pages.emplace_back(std::move(page));
	}
}

void readTrain(json const &train, timetable_data &data) {
	if (auto const name{text(train, "name")}; false == name.empty()) {
		data.TrainName = utf8_to_win1250(name);
	}
	data.TrainCategory = utf8_to_win1250(text(train, "category"));
	data.RelationLabel1 = stationLabel(text(train, "from"));
	data.RelationLabel2 = stationLabel(text(train, "to"));
	data.Relation1 = timetable::station_ascii(data.RelationLabel1);
	data.Relation2 = timetable::station_ascii(data.RelationLabel2);
	data.BrakeRatio = number(train, "brakePercent");
	data.LocSeries = utf8_to_win1250(text(train, "engine"));
	data.LocLoad = number(train, "load");
}

} // namespace

int read_timetable_json(std::string const &Text, timetable_data &Data) {
	auto const root = json::parse(Text, nullptr, false);
	if (root.is_discarded()) {
		return timetable_malformed;
	}
	if (text(root, "format") != "sksrj-timetable") {
		return timetable_foreign;
	}
	if (static_cast<int>(number(root, "version")) != formatVersion) {
		ErrorLog("Bad timetable: " + Data.TrainName + ".json is of a version this simulator doesn't read");
		return timetable_malformed;
	}
	Data.StationCount = 0;
	Data.TimeTable.fill(TMTableEntry{});
	if (auto const train{root.find("train")}; train != root.end() && train->is_object()) {
		readTrain(*train, Data);
	}
	auto card{std::make_shared<timetable::Card>()};
	if (auto const error{readStations(list(root, "stations"), Data, *card)}; error != 0) {
		return error;
	}
	readPages(list(root, "card"), *card);
	if (false == card->pages.empty()) {
		Data.card = std::move(card);
	}
	return 0;
}

} // namespace Mtable
