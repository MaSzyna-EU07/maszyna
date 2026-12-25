/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcescenario.h"

#include <algorithm>
#include <array>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace world_source_scenario {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Group;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

using world_source_record::Grouping;
using world_source_record::Listed;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;

// a text which is what is ahead of a word as written (its line end, the white space, the comments), not a value: no slot
constexpr Field leading(std::string_view const name, std::string_view const help) {
	auto made{Optional(MakeField(name, FieldKind::text, help))};
	made.slots = false;
	made.verbatim = true;
	return made;
}

Value text(std::string_view const word) {
	return world_source_record::TextValue(std::string{word});
}
Value real(std::string_view const word) {
	return world_source_record::RealValue(world_source_record::ReadReal(word));
}
Value integer(std::string_view const word) {
	return world_source_record::WholeValue(world_source_record::ReadInteger(word));
}
Value flag(bool const set) {
	return world_source_record::WholeValue(set ? 1 : 0);
}
Value texts(std::vector<std::string> const &words, std::size_t const from, std::size_t const to) {
	Value value{true, {}, {}};
	for (auto place = from; place < to; ++place)
		value.items.emplace_back(words[place]);
	return value;
}

std::string wordOf(Value const &value) {
	return world_source_record::Word(value.items.front());
}
void pushAll(Value const &value, std::vector<std::string> &words) {
	for (auto const &item : value.items)
		words.push_back(world_source_record::Word(item));
}
bool isWord(std::string_view const word, std::string_view const lower) {
	return world_source_record::Lowered(word) == lower;
}

std::string const missing{"a value is missing"};

// a statement of a keyword and its end word: the words between them, which have to be there
std::string framed(std::vector<std::string> const &words, std::string_view const end, std::size_t const least) {
	if (words.size() < least + 2 || false == isWord(words.back(), end))
		return missing;
	return {};
}

// config ... endconfig (state_serializer::deserialize_config(), global_settings::ConfigParse()): the settings in their order, each its key
// and the values after it. the game reads each key's values by the key; the record splits them at the words starting with a letter, which
// gives back the same words in their order whichever way a value is taken
constexpr std::array setting_members{MakeField("key", FieldKind::text, "the setting, as eu07.ini names it"),
                                     Listed(MakeField("values", FieldKind::text, "its values, as written"))};
constexpr std::array config_fields{Listed(Grouping("settings", setting_members, "the settings, in their order"))};
constexpr std::array config_forms{Form{"config", config_fields}};

bool keyWord(std::string_view const word) {
	auto const lower{world_source_record::Lowered(word)};
	return false == lower.empty() && lower.front() >= 'a' && lower.front() <= 'z' && lower != "true" && lower != "false" && lower != "yes" && lower != "no";
}

std::string readConfig(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (auto failure{framed(words, "endconfig", 0)}; false == failure.empty())
		return failure;
	Value settings{true, {}, {}};
	for (std::size_t place = 1; place + 1 < words.size(); ++place) {
		if (keyWord(words[place])) {
			settings.groups.push_back({text(words[place]), Value{true, {}, {}}});
			continue;
		}
		if (settings.groups.empty())
			return "a value ahead of the first key";
		settings.groups.back()[1].items.emplace_back(words[place]);
	}
	record.form = 0;
	record.values = {std::move(settings)};
	return {};
}

std::vector<std::string> configWords(Record const &record) {
	std::vector<std::string> words{"config"};
	for (auto const &setting : record.values[0].groups) {
		words.push_back(wordOf(setting[0]));
		pushAll(setting[1], words);
	}
	words.emplace_back("endconfig");
	return words;
}

// atmo ... endatmo (state_serializer::deserialize_atmo()): the colour of old, the range of the fog, its colour of old and the overcast;
// what follows the overcast the game reads past
constexpr std::array atmo_fields{MakeField("red", FieldKind::real, "the colour of the atmosphere, no longer used: red, 0 to 1"),
                                 MakeField("green", FieldKind::real, "the colour of the atmosphere, no longer used: green, 0 to 1"),
                                 MakeField("blue", FieldKind::real, "the colour of the atmosphere, no longer used: blue, 0 to 1"),
                                 Measured(MakeField("fog start", FieldKind::real, "the range of the fog, drawn between this and the end"), "m"),
                                 Measured(MakeField("fog end", FieldKind::real, "the range of the fog, drawn between the start and this"), "m"),
                                 MakeField("fog red", FieldKind::real, "the colour of the fog, no longer used: red, 0 to 1"),
                                 MakeField("fog green", FieldKind::real, "the colour of the fog, no longer used: green, 0 to 1"),
                                 MakeField("fog blue", FieldKind::real, "the colour of the fog, no longer used: blue, 0 to 1"),
                                 Optional(MakeField("overcast", FieldKind::real, "the clouds, 0 to 2; a negative value draws one up to its size"))};
constexpr std::array atmo_forms{Form{"atmo", atmo_fields}};

std::string readAtmo(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{framed(words, "endatmo", 8)}; false == failure.empty())
		return failure;
	record.form = 0;
	record.values.clear();
	for (std::size_t place = 1; place <= 8; ++place)
		record.values.push_back(real(words[place]));
	record.values.push_back(words.size() > 10 ? real(words[9]) : world_source_record::AbsentValue());
	for (std::size_t place = 10; place + 1 < words.size(); ++place)
		dropped.push_back(place);
	return {};
}

std::vector<std::string> atmoWords(Record const &record) {
	std::vector<std::string> words{"atmo"};
	for (auto const &value : record.values) {
		if (value.present)
			words.push_back(wordOf(value));
	}
	words.emplace_back("endatmo");
	return words;
}

// time ... endtime (state_serializer::deserialize_time()): the hour and the minute of the start, written h:mm, and the sunrise and the
// sunset of old, which the game reads past and the starters show
constexpr std::array time_fields{Measured(MakeField("hour", FieldKind::integer, "the hour of the start, 0 to 23"), "h"),
                                 Measured(MakeField("minute", FieldKind::integer, "the minute of the start, 0 to 59"), "min"),
                                 Listed(MakeField("old", FieldKind::text, "the sunrise and the sunset of old, no longer used"))};
constexpr std::array time_forms{Form{"time", time_fields}};

// the hour and the minute of a word h:mm, as the game reads it (by the digits around the colon); false for another word
bool clockOf(std::string_view const word, std::int64_t &hour, std::int64_t &minute) {
	auto const colon{word.find(':')};
	if (auto const digits{[](std::string_view const part) { return false == part.empty() && part.size() < 9 && std::ranges::all_of(part, [](char const letter) { return letter >= '0' && letter <= '9'; }); }};
	    colon == std::string_view::npos || false == digits(word.substr(0, colon)) || false == digits(word.substr(colon + 1)))
		return false;
	hour = world_source_record::ReadInteger(word.substr(0, colon));
	minute = world_source_record::ReadInteger(word.substr(colon + 1));
	return true;
}

std::string clockWord(std::int64_t const hour, std::int64_t const minute) {
	return std::format("{}:{:02}", hour, minute);
}

std::string readTime(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (auto failure{framed(words, "endtime", 1)}; false == failure.empty())
		return failure;
	std::int64_t hour{0};
	std::int64_t minute{0};
	if (false == clockOf(words[1], hour, minute))
		return "a time which isn't h:mm";
	record.form = 0;
	record.values = {world_source_record::WholeValue(hour), world_source_record::WholeValue(minute), texts(words, 2, words.size() - 1)};
	return {};
}

std::vector<std::string> timeWords(Record const &record) {
	std::vector<std::string> words{"time"};
	auto const *hour{std::get_if<std::int64_t>(&record.values[0].items.front())};
	auto const *minute{std::get_if<std::int64_t>(&record.values[1].items.front())};
	words.push_back(hour != nullptr && minute != nullptr ? clockWord(*hour, *minute)
	                                                     : std::format("{}:{}", wordOf(record.values[0]), wordOf(record.values[1])));
	pushAll(record.values[2], words);
	words.emplace_back("endtime");
	return words;
}

// the time as the game reads it, 8:05 the same as 08:05
std::string timeCanonical(Record const &, std::size_t const place, std::string_view const word) {
	std::int64_t hour{0};
	if (std::int64_t minute{0}; place == 1 && clockOf(word, hour, minute))
		return clockWord(hour, minute);
	return std::string{word};
}

// sky ... endsky (state_serializer::deserialize_sky()): the model of the sky; what follows it the game reads past
constexpr std::array sky_fields{Naming("model", "model", "the model of the sky, in the folder of the models")};
constexpr std::array sky_forms{Form{"sky", sky_fields}};

std::string readSky(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{framed(words, "endsky", 1)}; false == failure.empty())
		return failure;
	record.form = 0;
	record.values = {text(words[1])};
	for (std::size_t place = 2; place + 1 < words.size(); ++place)
		dropped.push_back(place);
	return {};
}

std::vector<std::string> skyWords(Record const &record) {
	return {"sky", wordOf(record.values[0]), "endsky"};
}

// FirstInit: where the scenery is set up, after what it has to have first
constexpr std::array<Field, 0> first_init_fields{};
constexpr std::array first_init_forms{Form{"FirstInit", first_init_fields}};

std::string readFirstInit(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 1)
		return "not the word FirstInit alone";
	record.form = 0;
	record.values.clear();
	return {};
}

std::vector<std::string> firstInitWords(Record const &) {
	return {"FirstInit"};
}

// endtrainset alone: the loader ends a trainset open, or logs that none is (calkowo_v2/v2_dekoracje.scm has one after its trainsets)
constexpr std::array<Field, 0> trainset_end_fields{};
constexpr std::array trainset_end_forms{Form{"endtrainset", trainset_end_fields}};

std::string readTrainsetEnd(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 1)
		return "not the word endtrainset alone";
	record.form = 0;
	record.values.clear();
	return {};
}

std::vector<std::string> trainsetEndWords(Record const &) {
	return {"endtrainset"};
}

// lua <file> (state_serializer::deserialize_lua()): a script run at the load
constexpr std::array lua_fields{Naming("file", "file", "the script, relative to the folder of the sceneries")};
constexpr std::array lua_forms{Form{"lua", lua_fields}};

std::string readLua(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 2)
		return "not lua and its file";
	record.form = 0;
	record.values = {text(words[1])};
	return {};
}

std::vector<std::string> luaWords(Record const &record) {
	return {"lua", wordOf(record.values[0])};
}

// camera ... endcamera (state_serializer::deserialize_camera()): a place of the free camera and its turn, and the number of the camera;
// what follows the number the game reads past
constexpr std::array camera_fields{Measured(MakeField("x", FieldKind::real, "where the camera is"), "m"),
                                   Measured(MakeField("y", FieldKind::real, "where the camera is"), "m"),
                                   Measured(MakeField("z", FieldKind::real, "where the camera is"), "m"),
                                   Measured(MakeField("pitch", FieldKind::real, "the turn of the camera about the axis x"), "deg"),
                                   Measured(MakeField("heading", FieldKind::real, "the turn of the camera about the axis y"), "deg"),
                                   Measured(MakeField("roll", FieldKind::real, "the turn of the camera about the axis z"), "deg"),
                                   Optional(MakeField("number", FieldKind::integer, "the number of the camera, 0 to 9; -1 or none for the next one"))};
constexpr std::array camera_forms{Form{"camera", camera_fields}};

std::string readCamera(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{framed(words, "endcamera", 6)}; false == failure.empty())
		return failure;
	if (std::ranges::any_of(words.begin() + 1, words.end() - 1, [](std::string const &word) { return isWord(word, "endcamera"); }))
		return "a camera of fewer values, which the game reads up to its end word";
	record.form = 0;
	record.values.clear();
	for (std::size_t place = 1; place <= 6; ++place)
		record.values.push_back(real(words[place]));
	record.values.push_back(words.size() > 8 ? integer(words[7]) : world_source_record::AbsentValue());
	for (std::size_t place = 8; place + 1 < words.size(); ++place)
		dropped.push_back(place);
	return {};
}

std::vector<std::string> cameraWords(Record const &record) {
	std::vector<std::string> words{"camera"};
	for (auto const &value : record.values) {
		if (value.present)
			words.push_back(wordOf(value));
	}
	words.emplace_back("endcamera");
	return words;
}

// light, description and test: sections of old the game reads past to their end word; their words are kept as they were
constexpr std::array old_fields{Listed(MakeField("words", FieldKind::text, "the words of the section of old, which the game reads past"))};
constexpr std::array light_forms{Form{"light", old_fields}};
constexpr std::array description_forms{Form{"description", old_fields}};
constexpr std::array test_forms{Form{"test", old_fields}};

// whether a part of the word between its ';' is the end word
bool endsInParts(std::string_view const word, std::string_view const end) {
	auto rest{word};
	auto split{rest.find(';')};
	while (split != std::string_view::npos) {
		if (isWord(rest.substr(0, split), end))
			return true;
		rest.remove_prefix(split + 1);
		split = rest.find(';');
	}
	return isWord(rest, end);
}

template <std::string_view const &End> std::string readOld(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (auto failure{framed(words, End, 0)}; false == failure.empty())
		return failure;
	if (std::ranges::any_of(words.begin() + 1, words.end() - 1, [](std::string const &word) { return isWord(word, End); }))
		return "its end word twice";
	// the words are split at the white space alone (Type::wholeWords); the game splits them at ';' too, and so ends the section at a
	// part of a word
	if (std::ranges::any_of(words.begin() + 1, words.end() - 1, [](std::string const &word) { return endsInParts(word, End); }))
		return "its end word in a word with ';'";
	record.form = 0;
	record.values = {texts(words, 1, words.size() - 1)};
	return {};
}

template <std::string_view const &Keyword, std::string_view const &End> std::vector<std::string> oldWords(Record const &record) {
	std::vector words{std::string{Keyword}};
	pushAll(record.values[0], words);
	words.emplace_back(End);
	return words;
}

constexpr std::string_view light_word{"light"};
constexpr std::string_view light_end{"endlight"};
constexpr std::string_view description_word{"description"};
constexpr std::string_view description_end{"enddescription"};
constexpr std::string_view test_word{"test"};
constexpr std::string_view test_end{"endtest"};

// include <file> <parameters> end (cParser::handleIncludeIfPresent(), readParameters()): the file included and the parameters a
// template takes, as written
constexpr std::array include_fields{Naming("file", "file", "the file included, relative to the folder of the sceneries"),
                                    Listed(MakeField("parameters", FieldKind::text, "the parameters of a template, (p1) on, in their order"))};
constexpr std::array include_forms{Form{"include", include_fields}};

std::string readInclude(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() < 3 || false == isWord(words.front(), "include"))
		return missing;
	// the parameters are read up to the word end as written, in its case
	if (words.back() != "end")
		return "its end isn't the word end";
	if (words[1].starts_with('['))
		return "a set of files drawn from";
	record.form = 0;
	record.values = {text(words[1]), texts(words, 2, words.size() - 1)};
	return {};
}

std::vector<std::string> includeWords(Record const &record) {
	std::vector<std::string> words{"include", wordOf(record.values[0])};
	pushAll(record.values[1], words);
	words.emplace_back("end");
	return words;
}

// a vehicle (state_serializer::deserialize_dynamic()): node <range max> <range min> <name> dynamic, the folder, the skin and the .mmd,
// then alone its track, the offset, the driver and the speed, in a trainset the offset, the driver and the couplings; the load, and a
// destination after a word ahead of it; what follows the destination the game reads past
constexpr std::array destination_members{MakeField("word", FieldKind::text, "the word ahead of the destination, which the game reads past"),
                                         MakeField("destination", FieldKind::text, "where the vehicle goes")};
constexpr Field destination_field{Optional(Grouping("destination", destination_members, "a destination, after a word ahead of it"))};
constexpr Field range_max{Measured(MakeField("range max", FieldKind::real, "the range it is seen from at most; -1 for any"), "m")};
constexpr Field range_min{Measured(MakeField("range min", FieldKind::real, "the range it is seen from at least"), "m")};
constexpr Field vehicle_name{MakeField("name", FieldKind::text, "the name of the vehicle; none for none")};
constexpr Field folder{MakeField("folder", FieldKind::text, "its folder in dynamic/")};
constexpr Field skin{MakeField("skin", FieldKind::text, "its skin")};
constexpr Field mmd{MakeField("mmd", FieldKind::text, "its .mmd and .fiz, without the extension")};
constexpr Field vehicle_offset{Measured(MakeField("offset", FieldKind::real, "alone: its place from the start of the track; in a trainset the gap to the one ahead, -1 turned"), "m")};
constexpr Field driver{MakeField("driver", FieldKind::text, "who drives it: nobody, headdriver, reardriver, passenger, ...")};
constexpr Field load_count{MakeField("load count", FieldKind::integer, "how much it carries, 0 for nothing")};
constexpr Field load_type{Optional(MakeField("load type", FieldKind::text, "what it carries; none with a count of 0"))};
constexpr std::array vehicle_fields{range_max,
                                    range_min,
                                    vehicle_name,
                                    folder,
                                    skin,
                                    mmd,
                                    Naming("track", "track", "the track it stands on"),
                                    vehicle_offset,
                                    driver,
                                    Measured(MakeField("velocity", FieldKind::real, "its speed at the start"), "km/h"),
                                    load_count,
                                    load_type,
                                    destination_field};
constexpr std::array vehicle_forms{Form{"dynamic", vehicle_fields}};

constexpr std::array member_fields{leading("lead", "what is ahead of the vehicle as written: its line end and the comments, the marks //$o of the trainset among them"),
                                   range_max,
                                   range_min,
                                   vehicle_name,
                                   folder,
                                   skin,
                                   mmd,
                                   vehicle_offset,
                                   driver,
                                   MakeField("coupling", FieldKind::integer, "the couplings to the vehicle ahead, by their bits; negative ones can't be uncoupled"),
                                   Optional(MakeField("parameters", FieldKind::text, "the parameters after the couplings (3.<parameters>)")),
                                   load_count,
                                   load_type,
                                   destination_field};

// a vehicle without its enddynamic, a statement after it on its line (... headdriver 3 0 node -1 0 v2 dynamic ... enddynamic): the game
// reads the words of that statement as the destination or passes over them, the record would keep it only in a comment. it stays text
constexpr std::string_view statement_in_load{"a word after its load which begins a statement: its enddynamic is missing"};

// the load and the destination from the word of the load count on, as the game reads them: the place of enddynamic, 0 where it isn't
// there. Swallows: a word of the destination or after it begins a statement (statement_in_load), 0 then too
std::size_t readLoad(std::vector<std::string> const &words, std::size_t at, std::vector<Value> &values, std::vector<std::size_t> &dropped, bool &swallows) {
	swallows = false;
	if (at >= words.size())
		return 0;
	values.push_back(integer(words[at]));
	values.push_back(world_source_record::AbsentValue());
	values.push_back(world_source_record::AbsentValue());
	auto const loaded{world_source_record::ReadInteger(words[at]) != 0};
	++at;
	if (loaded) {
		// a count without the type of the load ends the vehicle at once
		if (at >= words.size())
			return 0;
		if (isWord(words[at], "enddynamic"))
			return at;
		values[values.size() - 2] = text(words[at]);
		++at;
	}
	if (at >= words.size())
		return 0;
	if (isWord(words[at], "enddynamic"))
		return at;
	if (at + 1 >= words.size())
		return 0;
	values.back() = Value{true, {}, {Group{text(words[at]), text(words[at + 1])}}};
	auto const destination{at};
	at += 2;
	while (at < words.size() && false == isWord(words[at], "enddynamic"))
		dropped.push_back(at++);
	auto const end{std::min(at, words.size())};
	swallows = std::ranges::any_of(std::span{words}.subspan(destination, end - destination), [](std::string const &word) { return world_source_record::LoaderReads(word); });
	return at < words.size() && false == swallows ? at : 0;
}

void loadWords(std::vector<Value> const &values, std::size_t const count, std::vector<std::string> &words) {
	words.push_back(wordOf(values[count]));
	if (values[count + 1].present)
		words.push_back(wordOf(values[count + 1]));
	if (auto const &destination{values[count + 2]}; destination.present && false == destination.groups.empty()) {
		words.push_back(wordOf(destination.groups.front()[0]));
		words.push_back(wordOf(destination.groups.front()[1]));
	}
	words.emplace_back("enddynamic");
}

// the load and the destination from the value of the load count on, as the game would read their words: a type of the load only with
// a count, and with a count, the destination only after a type, or the game takes the word ahead of the destination for the type
std::string loadConsistent(std::vector<Value> const &values, std::size_t const count) {
	auto const &counted{values[count]};
	if (false == counted.present || counted.items.empty() || false == std::holds_alternative<std::int64_t>(counted.items.front()))
		return {};
	auto const loaded{std::get<std::int64_t>(counted.items.front()) != 0};
	auto const typed{values[count + 1].present};
	auto const destined{values[count + 2].present && false == values[count + 2].groups.empty()};
	if (false == loaded && typed)
		return "a type of the load without a count, which the game would read as the word ahead of a destination";
	if (loaded && false == typed && destined)
		return "a destination after a count of the load without its type, which the game would read as the type";
	return {};
}

// the header of a node of a vehicle at the place: node, the ranges, the name and dynamic
bool vehicleHeader(std::vector<std::string> const &words, std::size_t const at) {
	return at + 4 < words.size() && isWord(words[at], "node") && isWord(words[at + 4], "dynamic");
}

std::string readVehicle(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (false == vehicleHeader(words, 0) || words.size() < 14)
		return missing;
	record.form = 0;
	record.values.clear();
	for (std::size_t place : {1, 2, 3, 5, 6, 7, 8, 9, 10, 11}) {
		auto const kind{vehicle_fields[record.values.size()].kind};
		record.values.push_back(kind == FieldKind::real ? real(words[place]) : text(words[place]));
	}
	if (auto swallows{false}; readLoad(words, 12, record.values, dropped, swallows) + 1 != words.size())
		return swallows ? std::string{statement_in_load} : std::string{"it doesn't end where the game ends it"};
	return {};
}

std::string vehicleConsistent(Record const &record) {
	return loadConsistent(record.values, 10);
}

std::vector<std::string> vehicleWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "dynamic"};
	for (std::size_t index = 3; index < 10; ++index)
		words.push_back(wordOf(values[index]));
	loadWords(values, 10, words);
	return words;
}

// trainset ... endtrainset (state_serializer::deserialize_trainset() and the statements it holds): its name, the track, the offset and the
// speed, reversed, its vehicles each with what is ahead of it as written, the assignment and what is ahead of its end. a record lays it
// out as it was written, so the marks among its lines (//$o) stay there and its lines are where they were
constexpr std::array assignment_members{MakeField("language", FieldKind::text, "the language of the assignment (pl, en, ...)"),
                                        MakeField("assignment", FieldKind::text, "the assignment shown to the player, written in quotes")};
constexpr std::array trainset_fields{MakeField("name", FieldKind::text, "the name of the trainset, its timetable; none for none"),
                                     Naming("track", "track", "the track its first vehicle stands on"),
                                     Measured(MakeField("offset", FieldKind::real, "the place of its first vehicle from the start of the track"), "m"),
                                     Measured(MakeField("velocity", FieldKind::real, "its speed at the start"), "km/h"),
                                     MakeField("reversed", FieldKind::flag, "its vehicles placed from the end of the track on"),
                                     leading("reversed lead", "what is ahead of the word reversed as written"),
                                     Listed(Grouping("vehicles", member_fields, "its vehicles, from the first on")),
                                     leading("assignment lead", "what is ahead of the assignment as written"),
                                     Optional(Listed(Grouping("assignment", assignment_members, "the assignments of the driver, by their languages"))),
                                     leading("end lead", "what is ahead of endtrainset as written: its line end and the comments")};
constexpr std::array trainset_forms{Form{"trainset", trainset_fields}};

// a text between two words a record of a trainset gives back as one space
bool plainGap(std::string_view const gap) {
	return false == gap.empty() && std::ranges::all_of(gap, [](char const letter) { return letter == ' ' || letter == '\t' || letter == ';'; });
}
Value leadOf(std::string_view const gap) {
	return gap == " " ? world_source_record::AbsentValue() : text(gap);
}
std::string leadText(Value const &lead) {
	return lead.present ? wordOf(lead) : std::string{" "};
}

// the reading of a trainset laid out: the words of its statement, the texts ahead of them, and the record made of them
struct TrainsetReading {
	world_source_record::Spelling spelling;
	std::vector<Value> &values;
	std::vector<std::size_t> &dropped;
	std::size_t at{5};

	std::vector<std::string> const &words() const { return spelling.words; }
	// the gaps of the words from the place (after it) to the end place are plain
	bool plain(std::size_t const from, std::size_t const to) const {
		return std::ranges::all_of(spelling.gaps.begin() + static_cast<std::ptrdiff_t>(from + 1), spelling.gaps.begin() + static_cast<std::ptrdiff_t>(to + 1), plainGap);
	}
	std::string vehicle();
	std::string assignment();
	std::string next();
};

std::string TrainsetReading::vehicle() {
	auto const &all{words()};
	if (false == vehicleHeader(all, at) || at + 11 >= all.size())
		return "a node in it which isn't a vehicle";
	Group vehicle{leadOf(spelling.gaps[at])};
	for (auto const place : {1, 2, 3, 5, 6, 7, 8, 9}) {
		auto const kind{member_fields[vehicle.size()].kind};
		vehicle.push_back(kind == FieldKind::real ? real(all[at + place]) : text(all[at + place]));
	}
	std::string_view const coupling{all[at + 10]};
	auto const dot{coupling.find('.')};
	vehicle.push_back(integer(std::string_view{coupling}.substr(0, dot)));
	// "3." the game reads as 3 with no parameters
	vehicle.push_back(dot == std::string_view::npos || dot + 1 == coupling.size() ? world_source_record::AbsentValue() : text(coupling.substr(dot + 1)));
	auto swallows{false};
	auto const end{readLoad(all, at + 11, vehicle, dropped, swallows)};
	if (swallows)
		return std::format("a vehicle in it with {}", statement_in_load);
	if (end == 0)
		return "a vehicle in it which doesn't end where the game ends it";
	if (false == plain(at, end))
		return "a line end or a comment inside a vehicle";
	values[static_cast<std::size_t>(TrainsetField::vehicles)].groups.push_back(std::move(vehicle));
	at = end + 1;
	return {};
}

std::string TrainsetReading::assignment() {
	auto const &all{words()};
	auto &assignments{values[static_cast<std::size_t>(TrainsetField::assignment)]};
	if (assignments.present)
		return "two assignments in it";
	values[static_cast<std::size_t>(TrainsetField::assignmentLead)] = leadOf(spelling.gaps[at]);
	assignments = Value{true, {}, {}};
	auto const from{at};
	++at;
	while (at + 1 < all.size() && false == isWord(all[at], "endassignment")) {
		assignments.groups.push_back({text(all[at]), text(all[at + 1])});
		at += 2;
	}
	if (at >= all.size() || false == isWord(all[at], "endassignment"))
		return "an assignment without its end";
	if (false == plain(from, at))
		return "a line end or a comment inside the assignment";
	++at;
	return {};
}

std::string TrainsetReading::next() {
	auto const word{world_source_record::Lowered(words()[at])};
	if (word == "node")
		return vehicle();
	if (word == "assignment")
		return assignment();
	if (word == "reversed" && std::get<std::int64_t>(values[static_cast<std::size_t>(TrainsetField::reversed)].items.front()) == 0 &&
	    values[static_cast<std::size_t>(TrainsetField::vehicles)].groups.empty()) {
		values[static_cast<std::size_t>(TrainsetField::reversed)] = flag(true);
		values[static_cast<std::size_t>(TrainsetField::reversedLead)] = leadOf(spelling.gaps[at]);
		++at;
		return {};
	}
	return std::format(R"(a statement in it which the record doesn't hold ("{}"))", word);
}

std::string readTrainset(std::string_view const statement, Record &record, std::vector<std::size_t> &dropped) {
	record.form = 0;
	record.values.assign(trainset_fields.size(), world_source_record::AbsentValue());
	TrainsetReading reading{{}, record.values, dropped};
	if (false == world_source_record::Spell(statement, reading.spelling))
		return "its words aren't where the parser puts them";
	auto const &words{reading.words()};
	if (words.size() < 6 || false == isWord(words.front(), "trainset"))
		return missing;
	if (false == reading.plain(0, 4))
		return "a line end or a comment inside its header";
	record.values[0] = text(words[1]);
	record.values[1] = text(words[2]);
	record.values[2] = real(words[3]);
	record.values[3] = real(words[4]);
	record.values[static_cast<std::size_t>(TrainsetField::reversed)] = flag(false);
	record.values[static_cast<std::size_t>(TrainsetField::vehicles)] = Value{true, {}, {}};
	while (reading.at < words.size() && false == isWord(words[reading.at], "endtrainset")) {
		if (auto failure{reading.next()}; false == failure.empty())
			return failure;
	}
	if (reading.at + 1 != words.size())
		return "its words don't end at endtrainset";
	record.values[static_cast<std::size_t>(TrainsetField::endLead)] = leadOf(reading.spelling.gaps[reading.at]);
	return {};
}

std::string vehicleText(Group const &vehicle) {
	std::vector<std::string> words{"node", wordOf(vehicle[1]), wordOf(vehicle[2]), wordOf(vehicle[3]), "dynamic"};
	for (std::size_t index = 4; index < 9; ++index)
		words.push_back(wordOf(vehicle[index]));
	words.push_back(vehicle[10].present ? std::format("{}.{}", wordOf(vehicle[9]), wordOf(vehicle[10])) : wordOf(vehicle[9]));
	loadWords(vehicle, 11, words);
	auto text{leadText(vehicle[0])};
	for (std::size_t place = 0; place < words.size(); ++place)
		text += (place == 0 ? "" : " ") + world_source_record::Quoted(words[place]);
	return text;
}

std::string trainsetConsistent(Record const &record) {
	for (auto const &vehicle : record.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups) {
		if (auto failure{loadConsistent(vehicle, static_cast<std::size_t>(VehicleField::loadCount))}; false == failure.empty())
			return failure;
	}
	return {};
}

std::string trainsetText(Record const &record) {
	auto const &values{record.values};
	auto const value{[&values](TrainsetField const which) -> Value const & { return values[static_cast<std::size_t>(which)]; }};
	auto text{std::format("trainset {} {} {} {}", world_source_record::Quoted(wordOf(values[0])), world_source_record::Quoted(wordOf(values[1])), wordOf(values[2]),
	                      wordOf(values[3]))};
	if (auto const &reversed{value(TrainsetField::reversed)}; reversed.present && std::get<std::int64_t>(reversed.items.front()) != 0)
		text += leadText(value(TrainsetField::reversedLead)) + "reversed";
	for (auto const &vehicle : value(TrainsetField::vehicles).groups)
		text += vehicleText(vehicle);
	if (auto const &assignment{value(TrainsetField::assignment)}; assignment.present) {
		text += leadText(value(TrainsetField::assignmentLead)) + "assignment";
		for (auto const &pair : assignment.groups)
			text += std::format(R"( {} "{}")", world_source_record::Quoted(wordOf(pair[0])), wordOf(pair[1]));
		text += " endassignment";
	}
	return text + leadText(value(TrainsetField::endLead)) + "endtrainset";
}

} // namespace

world_source_record::Type const &ConfigType() {
	static world_source_record::Type const type{config_tag, 1, "config", "config", {}, config_forms, &readConfig, &configWords, nullptr};
	return type;
}

world_source_record::Type const &AtmoType() {
	static world_source_record::Type const type{atmo_tag, 1, "atmo", "atmo", {}, atmo_forms, &readAtmo, &atmoWords, nullptr};
	return type;
}

world_source_record::Type const &TimeType() {
	static world_source_record::Type const type{time_tag, 1, "time", "time", {}, time_forms, &readTime, &timeWords, &timeCanonical};
	return type;
}

world_source_record::Type const &SkyType() {
	static world_source_record::Type const type{sky_tag, 1, "sky", "sky", {}, sky_forms, &readSky, &skyWords, nullptr};
	return type;
}

world_source_record::Type const &FirstInitType() {
	static world_source_record::Type const type{first_init_tag, 1, "FirstInit", "firstinit", {}, first_init_forms, &readFirstInit, &firstInitWords, nullptr};
	return type;
}

world_source_record::Type const &TrainsetEndType() {
	static world_source_record::Type const type{trainset_end_tag, 1, "endtrainset", "endtrainset", {}, trainset_end_forms, &readTrainsetEnd, &trainsetEndWords, nullptr};
	return type;
}

world_source_record::Type const &LuaType() {
	static world_source_record::Type const type{lua_tag, 1, "lua", "lua", {}, lua_forms, &readLua, &luaWords, nullptr};
	return type;
}

world_source_record::Type const &CameraType() {
	static world_source_record::Type const type{camera_tag, 1, "camera", "camera", {}, camera_forms, &readCamera, &cameraWords, nullptr};
	return type;
}

world_source_record::Type const &LightType() {
	static world_source_record::Type const type{light_tag, 1, "light", "light", {}, light_forms, &readOld<light_end>, &oldWords<light_word, light_end>, nullptr,
	                                            nullptr, nullptr, nullptr, true, true};
	return type;
}

world_source_record::Type const &DescriptionType() {
	static world_source_record::Type const type{description_tag,      1, "description", "description", {}, description_forms, &readOld<description_end>,
	                                            &oldWords<description_word, description_end>, nullptr, nullptr, nullptr, nullptr, true, true};
	return type;
}

world_source_record::Type const &TestType() {
	static world_source_record::Type const type{test_tag, 1, "test", "test", {}, test_forms, &readOld<test_end>, &oldWords<test_word, test_end>, nullptr,
	                                            nullptr, nullptr, nullptr, true, true};
	return type;
}

world_source_record::Type const &TrainsetType() {
	static world_source_record::Type const type{trainset_tag, 1, "trainset", "trainset", {}, trainset_forms, nullptr, nullptr, nullptr, &trainsetConsistent, &readTrainset, &trainsetText, true};
	return type;
}

world_source_record::Type const &VehicleType() {
	static world_source_record::Type const type{vehicle_tag, 1, "vehicle", "node", "dynamic", vehicle_forms, &readVehicle, &vehicleWords, nullptr, &vehicleConsistent};
	return type;
}

world_source_record::Type const &IncludeType() {
	static world_source_record::Type const type{include_tag, 1, "include", "include", {}, include_forms, &readInclude, &includeWords, nullptr,
	                                            nullptr, nullptr, nullptr, true};
	return type;
}

bool IncludeRecords(std::string_view const text, std::vector<world_source_record::Record> &records) {
	records.clear();
	for (auto &piece : world_source_record::RecordPieces(text)) {
		if (false == piece.record.has_value()) {
			if (piece.text.empty())
				continue;
			return false;
		}
		if (piece.record->type != include_tag)
			return false;
		records.push_back(std::move(*piece.record));
	}
	return false == records.empty() && IncludesText(records) == text;
}

std::string IncludesText(std::vector<world_source_record::Record> const &records) {
	std::string text;
	for (auto const &record : records)
		text += world_source_record::Statement(record);
	return text;
}

} // namespace world_source_scenario
