#include "stdafx.h"
#include "doctest.h"

#include "utilities/utilities.h"
#include "world/stationnames.h"
#include "world/timetablecard.h"
#include "world/timetablejson.h"

#include <nlohmann/json.hpp>

#include <string>

// the timetables the SKSRJ generator exports (world/timetablejson.cpp): the stations as the text timetables give them, and
// the card

using nlohmann::json;

namespace {

// a train which stops at the first, the third and the last station, the second one is a halt the card leaves out
json exported() {
	return json::parse(R"json({
	"format": "sksrj-timetable", "version": 1, "generator": "SKSRJ Timetable generator 1.0.0",
	"train": {"name": "ROJ1", "category": "ROJ", "from": "Żabia Góra", "to": "Dolna", "brakePercent": 64, "engine": "EN57", "load": 126},
	"stations": [
		{"name": "Żabia Góra", "stopPoint": "Żabia Góra", "km": 1.5, "tracks": 2, "stop": true, "ware": ["ph", "R1", "H"], "vmax": 60, "departure": 372, "top": 71.5, "bottom": 116.95},
		{"name": "Las", "stopPoint": "Las_po", "km": 3, "tracks": 2, "stop": false, "ware": ["po"], "vmax": 110, "departure": 374.6, "top": 116.95, "bottom": 116.95},
		{"name": "Środkowa", "stopPoint": "Srodkowa_T", "km": 7.25, "tracks": 1, "stop": true, "ware": ["pt", "R1", "R4", "@", "stopien=nie"], "arrival": 1439.5, "departure": 1441, "top": 116.95, "bottom": 162.4},
		{"name": "Dolna", "km": 9, "tracks": 1, "stop": true, "ware": [], "vmax": 40, "arrival": 10, "top": 162.4, "bottom": 200}
	],
	"card": [
		{"width": 419.53, "height": 250, "header": 71.5, "ops": [
			["line", 1, 2, 3, 4, 0.5, "#000000"],
			["rect", 10, 20, 30, 40, "#D9D9D9"],
			["polygon", [0, 0, 5, 0, 5, 5], "#000000"],
			["text", 11, 12, 13.5, 10, "bt", "23:50", "#A8A8A8"],
			["text", 11, 12, 13.5, 10, "", "23:50", "#000000"],
			["spiral", 1, 2, 3]
		]},
		{"width": 419.53, "height": 100, "header": 0, "ops": []}
	]})json");
}

int readJson(json const &source, Mtable::timetable_data &data) {
	data.TrainName = "roj1";
	return Mtable::read_timetable_json(source.dump(), data);
}

} // namespace

TEST_CASE("timetable json: the train and its stations") {
	Mtable::timetable_data data;
	REQUIRE(readJson(exported(), data) == 0);

	CHECK(data.TrainName == "ROJ1");
	CHECK(data.TrainCategory == "ROJ");
	CHECK(data.Relation1 == "Zabia_Gora");
	CHECK(timetable::station_caption(data.RelationLabel1) == "Żabia Góra");
	CHECK(data.BrakeRatio == 64.0);
	CHECK(data.LocSeries == "EN57");
	CHECK(data.LocLoad == 126.0);
	REQUIRE(data.StationCount == 4);

	auto const &first{data.TimeTable[1]};
	CHECK(first.StationName == "Zabia_Gora");
	CHECK(timetable::station_caption(first.StationLabel) == "Żabia Góra");
	CHECK(first.km == doctest::Approx(1.5));
	CHECK(first.TrackNo == 2);
	// the train stands at the first station from its arrival on, though the timetable gives only the departure
	CHECK(first.Ah == 6);
	CHECK(first.Am == doctest::Approx(12.0));
	CHECK(first.Dh == 6);

	auto const &passed{data.TimeTable[2]};
	CHECK(passed.Ah == -1);
	CHECK(passed.Dh == 6);
	CHECK(passed.Dm == doctest::Approx(14.6));

	auto const &third{data.TimeTable[3]};
	CHECK(third.Ah == 23);
	CHECK(third.Am == doctest::Approx(59.5));
	CHECK(third.Dh == 0); // past midnight
	CHECK(third.Dm == doctest::Approx(1.0));
	CHECK(third.TrackNo == 1);
	CHECK(third.vmax == 110.f); // as before, when not given

	auto const &last{data.TimeTable[4]};
	CHECK(last.StationName == "Dolna");
	CHECK(last.Dh == 0);
	CHECK(last.Dm == doctest::Approx(10.0));
}

TEST_CASE("timetable json: a station is counted by the name of its W4, not by the one shown") {
	Mtable::timetable_data data;
	REQUIRE(readJson(exported(), data) == 0);
	CHECK(timetable::stop_point_is_for("PassengerStopPoint:las_PO", data.TimeTable[2].StationName));
	CHECK(timetable::station_caption(data.TimeTable[2].StationLabel) == "Las");
	CHECK(timetable::stop_point_is_for("PassengerStopPoint:Srodkowa_T", data.TimeTable[3].StationName));
}

TEST_CASE("timetable json: the station ware holds what it does in the text timetables") {
	Mtable::timetable_data data;
	REQUIRE(readJson(exported(), data) == 0);
	CHECK(data.TimeTable[1].radio_channel == 1);
	CHECK_FALSE(data.TimeTable[1].is_maintenance);
	CHECK(data.TimeTable[2].radio_channel == -1);
	auto const &third{data.TimeTable[3]};
	CHECK(third.radio_channel == 4); // the channel not used so far
	CHECK(third.is_maintenance);
	CHECK(third.StationWare == "pt,R1,R4,@"); // the flag taken out
	CHECK(third.flags.doorstep == timetable::tristate::no);
	CHECK(data.TimeTable[4].flags.doorstep == timetable::tristate::no); // holds from there on
	CHECK(data.TimeTable[2].flags.empty());
}

TEST_CASE("timetable json: the card") {
	using enum timetable::CardShape;
	Mtable::timetable_data data;
	REQUIRE(readJson(exported(), data) == 0);
	REQUIRE(data.card);
	auto const &card{*data.card};
	REQUIRE(card.pages.size() == 2);
	CHECK(card.pages[0].header == doctest::Approx(71.5));
	// an element of a kind not known here is left out
	auto const &elements{card.pages[0].elements};
	REQUIRE(elements.size() == 5);
	CHECK(elements[0].shape == line);
	CHECK(elements[0].y2 == 4.f);
	CHECK(elements[1].shape == rectangle);
	CHECK(elements[1].x2 == 40.f);
	CHECK(elements[1].y2 == 60.f);
	CHECK(elements[1].color == std::array<std::uint8_t, 3>{217, 217, 217});
	CHECK(elements[2].points.size() == 6);
	CHECK(elements[3].bold);
	CHECK(elements[3].clock);
	CHECK(elements[3].width == 13.5f);
	CHECK_FALSE(elements[4].clock);
	// the rows go by the numbers of the stations
	REQUIRE(card.rows.size() == 5);
	CHECK(card.rows[1].top == 71.5f);
	CHECK(card.rows[2].top == card.rows[2].bottom);
	CHECK(card.rows[4].bottom == 200.f);
}

TEST_CASE("timetable json: the times of the card move with the timetable") {
	Mtable::timetable_data data;
	REQUIRE(readJson(exported(), data) == 0);
	REQUIRE(data.card);
	auto const later{timetable::MovedInTime(*data.card, 25)};
	CHECK(later->pages[0].elements[3].text == "00:15");
	CHECK(later->pages[0].elements[4].text == "23:50"); // not a time of the timetable
	CHECK(timetable::MovedInTime(*data.card, -24 * 60 - 60)->pages[0].elements[3].text == "22:50");
	CHECK(data.card->pages[0].elements[3].text == "23:50");
}

TEST_CASE("timetable json: files which can't be read") {
	Mtable::timetable_data data;
	CHECK(Mtable::read_timetable_json("", data) == Mtable::timetable_malformed);
	CHECK(Mtable::read_timetable_json("{\"format\": ", data) == Mtable::timetable_malformed);
	CHECK(Mtable::read_timetable_json("[1, 2]", data) == Mtable::timetable_foreign);
	CHECK(Mtable::read_timetable_json("{\"format\": \"another\"}", data) == Mtable::timetable_foreign);

	auto source = exported();
	source["version"] = 2;
	CHECK(readJson(source, data) == Mtable::timetable_malformed);

	source = exported();
	source["stations"] = json::array();
	CHECK(readJson(source, data) == Mtable::timetable_malformed);
	source["stations"] = json::array({"a station", 5});
	CHECK(readJson(source, data) == Mtable::timetable_malformed);
}

TEST_CASE("timetable json: as many stations as the table has, no more") {
	Mtable::timetable_data data;
	auto source = exported();
	auto const station = source["stations"][1];
	source["stations"] = json::array();
	for (auto i = 0; i < Mtable::MaxTTableSize; ++i) {
		source["stations"].push_back(station);
	}
	CHECK(readJson(source, data) == 0);
	CHECK(data.StationCount == Mtable::MaxTTableSize);
	source["stations"].push_back(station);
	CHECK(readJson(source, data) == Mtable::timetable_too_long);
}

TEST_CASE("timetable json: values of a wrong type are taken as not given") {
	Mtable::timetable_data data;
	auto source = exported();
	source["train"] = 7;
	source["stations"][0]["km"] = "far";
	source["stations"][0]["ware"] = {1, nullptr, "R2"};
	source["stations"][0]["departure"] = json::object();
	source["card"][0]["ops"] = {{"text"}, {"line", "x"}, 5, {"polygon", 3}, {"rect", 1e300, 1, 1, 1, "red"}};
	REQUIRE(readJson(source, data) == 0);
	CHECK(data.TrainName == "roj1"); // the name the file was looked up by
	CHECK(data.TimeTable[1].km == 0.f);
	CHECK(data.TimeTable[1].StationWare == "R2");
	CHECK(data.TimeTable[1].Dh == -1);
	REQUIRE(data.card);
	CHECK(data.card->pages[0].elements.size() == 3);

	// with no card the timetable is still one, shown as the text ones are
	source["card"] = "none";
	Mtable::timetable_data plain;
	REQUIRE(readJson(source, plain) == 0);
	CHECK_FALSE(plain.card);
}
