/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourceevents.h"

#include <algorithm>
#include <bit>
#include <array>
#include <format>
#include <limits>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "utilities/utilities.h"

namespace world_source_events {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Group;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

using world_source_record::Choosing;
using world_source_record::Grouping;
using world_source_record::Listed;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;

// the words the loop of the events stops at (basic_event::is_keyword())
bool keyword(std::string_view const word) {
	auto const lower{world_source_record::Lowered(word)};
	return lower == "endevent" || lower == "randomdelay" || lower == "departuredelay";
}

// what goes after the fields of an event: randomdelay and departuredelay, each with its value, in the order written
constexpr std::array<std::string_view, 2> option_words{"randomdelay", "departuredelay"};
constexpr std::array option_members{Choosing("option", option_words, "randomdelay: a delay drawn up to the value; departuredelay: a delay to the departure"),
                                    Measured(MakeField("value", FieldKind::real, "the value of the option"), "s")};
constexpr auto options{Listed(Grouping("options", option_members, "the delays after the fields, in their order"))};

// the conditions of updatevalues, addvalues and multiple (basic_event::event_conditions::deserialize()), each test in its order
constexpr std::array<std::string_view, 6> test_words{"trackoccupied", "trackfree", "probability", "propability", "memcompare", "memcompareex"};
enum class Test : std::int64_t { trackOccupied, trackFree, probability, propability, memCompare, memCompareEx };
using enum Test;
constexpr std::array condition_members{
    Choosing("test", test_words, "what is tested"),
    Optional(MakeField("probability", FieldKind::real, "of probability: the chance the event runs")),
    Optional(MakeField("pass", FieldKind::text, "of memcompareex: how the three comparisons go together")),
    Optional(MakeField("text", FieldKind::text, "of memcompare(ex): the text the cell's is compared to; none for *")),
    Optional(MakeField("text operator", FieldKind::text, "of memcompareex: the operator of the text")),
    Optional(MakeField("value 1", FieldKind::real, "of memcompare(ex): the first value the cell's is compared to; none for *")),
    Optional(MakeField("value 1 operator", FieldKind::text, "of memcompareex: the operator of the first value")),
    Optional(MakeField("value 2", FieldKind::real, "of memcompare(ex): the second value; none for *")),
    Optional(MakeField("value 2 operator", FieldKind::text, "of memcompareex: the operator of the second value"))};
constexpr auto conditions{Optional(Listed(Grouping("conditions", condition_members, "the tests after the word condition; none without the word")))};

constexpr auto event_name{MakeField("name", FieldKind::text, "the name of the event")};
constexpr auto event_delay{Measured(MakeField("delay", FieldKind::real, "the delay from the event's launch to its run"), "s")};
constexpr Field targets(std::string_view const refers) {
	return Listed(Naming("targets", refers, "what the event acts on; none for an empty list"));
}

constexpr std::array cell_events{event_name, event_delay, targets("memory cell"), options};
constexpr std::array update_values{event_name,
                                   event_delay,
                                   targets("memory cell"),
                                   Optional(MakeField("text", FieldKind::text, "the text written into the cells; none for *")),
                                   Optional(MakeField("value 1", FieldKind::real, "the first value; none for *")),
                                   Optional(MakeField("value 2", FieldKind::real, "the second value; none for *")),
                                   conditions,
                                   options};
constexpr std::array copy_values{event_name,
                                 event_delay,
                                 targets("memory cell"),
                                 Optional(Naming("source", "memory cell", "the cell the values are copied from")),
                                 Optional(MakeField("mask", FieldKind::integer, "which of the text and the values are copied: 1 the text, 2 the first, 4 the second")),
                                 options};
constexpr std::array put_values{event_name,
                                event_delay,
                                targets(""),
                                Measured(MakeField("x", FieldKind::real, "where the command is sent from"), "m"),
                                Measured(MakeField("y", FieldKind::real, "where the command is sent from"), "m"),
                                Measured(MakeField("z", FieldKind::real, "where the command is sent from"), "m"),
                                MakeField("command", FieldKind::text, "the command, as written"),
                                Optional(MakeField("value 1", FieldKind::real, "the first value; none for none")),
                                Optional(MakeField("value 2", FieldKind::real, "the second value; none for none")),
                                options};
constexpr std::array whois_fields{event_name, event_delay, targets("memory cell"),
                                  Optional(MakeField("mask", FieldKind::integer, "which of the text and the values are written")), options};
constexpr std::array child_members{Naming("event", "event", "an event set off"),
                                   MakeField("otherwise", FieldKind::flag, "set off when the conditions fail (after else)")};
constexpr std::array multiple_fields{
    event_name,
    event_delay,
    targets("track or memory cell"),
    Listed(Grouping("events", child_members, "the events set off, in their order")),
    Optional(MakeField("otherwise at the end", FieldKind::flag,
                       "whether the event runs when its conditions fail, where an else after the last event changes it; none where it doesn't")),
    conditions,
    options};
constexpr std::array switch_fields{event_name,
                                   event_delay,
                                   targets("track"),
                                   MakeField("state", FieldKind::integer, "the position the switch is set to"),
                                   Optional(MakeField("rate", FieldKind::real, "how fast the blades move")),
                                   Optional(Measured(MakeField("move delay", FieldKind::real, "the delay ahead of the move; only with a rate"), "s")),
                                   options};
constexpr std::array track_velocity{event_name, event_delay, targets("track"), Measured(MakeField("velocity", FieldKind::real, "the speed limit set"), "km/h"), options};
constexpr std::array track_buckle{event_name,
                                  event_delay,
                                  targets("track"),
                                  Measured(MakeField("amplitude", FieldKind::real, "how far the track buckles"), "mm"),
                                  Optional(Measured(MakeField("length", FieldKind::real, "the length of the buckle"), "m")),
                                  Optional(Measured(MakeField("centre", FieldKind::real, "where its middle is; only with a length"), "m")),
                                  Optional(MakeField("side", FieldKind::real, "the side it buckles to, by its sign; only with a centre")),
                                  options};
constexpr std::array<std::string_view, 3> disconnector_states{"closed", "open", "earthed"};
constexpr std::array disconnector_fields{event_name, event_delay, targets("disconnector"), Choosing("state", disconnector_states, "the state the disconnector is set to"),
                                         options};
constexpr std::array sound_fields{event_name,
                                  event_delay,
                                  targets("sound"),
                                  MakeField("mode", FieldKind::integer, "0 stops the sound, 1 plays it, -1 plays it in a loop"),
                                  Optional(MakeField("channel", FieldKind::integer, "the radio channel")),
                                  options};
constexpr std::array texture_fields{event_name,
                                    event_delay,
                                    targets("model"),
                                    MakeField("skin index", FieldKind::integer, "the replaceable skin changed, 1 to 4"),
                                    MakeField("skin", FieldKind::text, "the texture put on"),
                                    Optional(Naming("cell", "memory cell", "the cell the texture is read from; none for none")),
                                    options};
constexpr auto submodel{MakeField("submodel", FieldKind::text, "the submodel animated")};
constexpr std::array animation_fields{event_name,
                                      event_delay,
                                      targets("model"),
                                      submodel,
                                      MakeField("parameter 1", FieldKind::real, "the first of the four values of the animation"),
                                      MakeField("parameter 2", FieldKind::real, "the second value"),
                                      MakeField("parameter 3", FieldKind::real, "the third value"),
                                      MakeField("parameter 4", FieldKind::real, "the fourth value"),
                                      options};
constexpr std::array animation_play{event_name, event_delay, targets("model"), MakeField("submodel", FieldKind::text, "the clip or the channel, as written"),
                                    Optional(MakeField("value", FieldKind::real, "the pace of the clip, or the value of the channel")), options};
constexpr std::array animation_file{event_name,
                                    event_delay,
                                    targets("model"),
                                    MakeField("file", FieldKind::text, "the animation file (.vmd), in the folder of the models"),
                                    submodel,
                                    MakeField("parameter 1", FieldKind::real, "the first of the four values of the animation"),
                                    MakeField("parameter 2", FieldKind::real, "the second value"),
                                    MakeField("parameter 3", FieldKind::real, "the third value"),
                                    MakeField("parameter 4", FieldKind::real, "the fourth value"),
                                    options};
constexpr std::array lights_fields{event_name, event_delay, targets("model"), Listed(MakeField("states", FieldKind::real, "the state of each light, up to 8")), options};
constexpr std::array voltage_fields{event_name, event_delay, targets("power source"), Measured(MakeField("voltage", FieldKind::real, "the voltage set"), "V"), options};
constexpr std::array visible_fields{event_name, event_delay, targets("node"), MakeField("visible", FieldKind::flag, "whether the targets are shown"), options};
constexpr std::array friction_fields{event_name, event_delay, targets(""), MakeField("friction", FieldKind::real, "the friction set"), options};
constexpr std::array message_fields{event_name, event_delay, targets(""), Listed(MakeField("words", FieldKind::text, "the words of the message")), options};

constexpr std::array event_forms{Form{"updatevalues", update_values},        Form{"addvalues", update_values},
                                 Form{"copyvalues", copy_values},            Form{"getvalues", cell_events},
                                 Form{"putvalues", put_values},              Form{"whois", whois_fields},
                                 Form{"logvalues", cell_events},             Form{"multiple", multiple_fields},
                                 Form{"switch", switch_fields},              Form{"trackvel", track_velocity},
                                 Form{"trackbuckle", track_buckle},          Form{"disconnector", disconnector_fields},
                                 Form{"sound", sound_fields},                Form{"texture", texture_fields},
                                 Form{"animation rotate", animation_fields}, Form{"animation translate", animation_fields},
                                 Form{"animation digital", animation_fields}, Form{"animation clip", animation_play},
                                 Form{"animation channel", animation_play},  Form{"animation", animation_file},
                                 Form{"lights", lights_fields},              Form{"voltage", voltage_fields},
                                 Form{"visible", visible_fields},            Form{"friction", friction_fields},
                                 Form{"message", message_fields}};

// the words of a statement as a reader takes them, up to its end word, which isn't one of them
class Words {
public:
	Words(std::vector<std::string> const &words, std::size_t const first, std::vector<std::size_t> &dropped) : m_words{words}, m_at{first}, m_dropped{dropped} {}
	bool More() const { return m_at + 1 < m_words.size(); }
	bool AtKeyword() const { return false == More() || keyword(m_words[m_at]); }
	std::string const &Peek() const { return m_words[m_at]; }
	std::string Lower() const { return world_source_record::Lowered(Peek()); }
	// the next word, which the game reads whatever it is: false past the end (a value missing)
	bool Take(std::string &word) {
		if (false == More())
			return false;
		word = m_words[m_at++];
		return true;
	}
	void Drop() { m_dropped.push_back(m_at++); }
	// the place of the next word
	std::size_t Place() const { return m_at; }
	// a word taken before, at Place, which the game reads to no effect
	void Dropped(std::size_t const place) { m_dropped.push_back(place); }

private:
	std::vector<std::string> const &m_words;
	std::size_t m_at;
	std::vector<std::size_t> &m_dropped;
};

using world_source_record::AbsentValue;
using world_source_record::TextValue;
using world_source_record::WholeValue;

Value real(std::string_view const word) {
	return world_source_record::RealValue(world_source_record::ReadReal(word));
}
Value integer(std::string_view const word) {
	return WholeValue(world_source_record::ReadInteger(word));
}
// a value which is absent where the word is the one given (* or none), in the case the game compares it in
Value unlessWord(std::string const &word, std::string_view const none, bool const lowerCompared, bool const isReal) {
	if (auto const compared{lowerCompared ? world_source_record::Lowered(word) : word}; compared == none)
		return AbsentValue();
	return isReal ? real(word) : TextValue(word);
}

std::string const missing{"a value is missing"};

// the next word as a value of a condition, absent where it is the word none (*). false past the end (a value missing)
bool conditionValue(Words &words, Value &into, bool const isReal, std::string_view const none) {
	std::string word;
	if (false == words.Take(word))
		return false;
	into = unlessWord(word, none, false, isReal);
	return true;
}

// an operator of memcompareex and the value after it, or * for neither. false past the end (a value missing)
bool conditionPair(Words &words, Value &operation, Value &into, bool const isReal) {
	std::string word;
	if (false == words.Take(word))
		return false;
	if (word == "*")
		return true;
	operation = TextValue(word);
	return conditionValue(words, into, isReal, {});
}

// the conditions after the word condition, up to a keyword
void readConditions(Words &words, Value &result) {
	result = Value{true, {}, {}, {}};
	std::string word;
	while (false == words.AtKeyword()) {
		auto const test{words.Lower()};
		auto const found{std::ranges::find(test_words, test)};
		if (found == test_words.end()) {
			// the game passes over it with an error in the log
			words.Drop();
			continue;
		}
		words.Take(word);
		Group group(condition_members.size(), AbsentValue());
		group[0] = WholeValue(found - test_words.begin());
		auto read{true};
		switch (static_cast<Test>(found - test_words.begin())) {
		case probability:
		case propability:
			read = conditionValue(words, group[1], true, {});
			break;
		case memCompare:
			read = conditionValue(words, group[3], false, "*") && conditionValue(words, group[5], true, "*") && conditionValue(words, group[7], true, "*");
			break;
		case memCompareEx:
			read = words.Take(word);
			group[2] = TextValue(word);
			read = read && conditionPair(words, group[4], group[3], false) && conditionPair(words, group[6], group[5], true) && conditionPair(words, group[8], group[7], true);
			break;
		default:
			break;
		}
		if (false == read)
			return;
		result.groups.push_back(std::move(group));
	}
}

// the fault of a condition whose values don't go with its test: probability needs its chance, memcompareex its pass and an operator with
// each value it compares
std::string conditionFault(Group const &group) {
	auto const test{static_cast<Test>(std::get<std::int64_t>(group[0].items.front()))};
	if ((test == probability || test == propability) && false == group[1].present)
		return "a condition of probability without its chance";
	if (test != memCompareEx)
		return {};
	if (false == group[2].present)
		return "a condition of memcompareex without its pass";
	for (std::size_t value = 3; value < 9; value += 2) {
		if (group[value].present != group[value + 1].present)
			return "a condition of memcompareex with a value and an operator apart";
	}
	return {};
}

// the fields of an event which depend on each other: those of its conditions
std::string eventConsistent(Record const &record) {
	auto const *form{world_source_record::FormOf(record)};
	for (std::size_t index = 0; form != nullptr && index < form->fields.size(); ++index) {
		if (form->fields[index].name != "conditions" || false == record.values[index].present)
			continue;
		for (auto const &group : record.values[index].groups) {
			if (auto failure{conditionFault(group)}; false == failure.empty())
				return failure;
		}
	}
	return {};
}

void conditionWords(Value const &tested, std::vector<std::string> &words) {
	if (false == tested.present)
		return;
	words.emplace_back("condition");
	for (auto const &group : tested.groups) {
		auto const test{static_cast<Test>(std::get<std::int64_t>(group[0].items.front()))};
		words.emplace_back(test_words[static_cast<std::size_t>(test)]);
		auto const either{[&words](Value const &value) { words.push_back(value.present ? world_source_record::Word(value.items.front()) : std::string{"*"}); }};
		auto const pair{[&words](Value const &operation, Value const &value) {
			if (false == value.present) {
				words.emplace_back("*");
				return;
			}
			words.push_back(world_source_record::Word(operation.items.front()));
			words.push_back(world_source_record::Word(value.items.front()));
		}};
		if (test == probability || test == propability)
			words.push_back(world_source_record::Word(group[1].items.front()));
		else if (test == memCompare) {
			either(group[3]);
			either(group[5]);
			either(group[7]);
		}
		else if (test == memCompareEx) {
			words.push_back(world_source_record::Word(group[2].items.front()));
			pair(group[4], group[3]);
			pair(group[6], group[5]);
			pair(group[8], group[7]);
		}
	}
}

// the words of the targets: the names split by | and , as the game splits them, none left out
Value targetValue(std::string_view const word) {
	Value value{true, {}, {}, {}};
	std::size_t position{0};
	while (position <= word.size()) {
		auto const end{std::min(word.find_first_of("|,", position), word.size())};
		if (auto const name{word.substr(position, end - position)}; false == name.empty() && world_source_record::Lowered(name) != "none")
			value.items.emplace_back(std::string{name});
		position = end + 1;
	}
	return value;
}

std::string targetWord(Value const &value) {
	std::string word;
	for (auto const &item : value.items) {
		if (false == word.empty())
			word += '|';
		word += world_source_record::Word(item);
	}
	return word.empty() ? std::string{"none"} : word;
}

// a value of the word as a field of the kind holds it: r a number, i a whole number, t a word
Value valueOf(char const kind, std::string const &word) {
	if (kind == 'r')
		return real(word);
	if (kind == 'i')
		return integer(word);
	return TextValue(word);
}

// the fields of the form, after the name, the delay and the targets; false where a value is missing. the order of the values is that
// of the arrays of the fields
bool readFixed(Words &words, std::vector<Value> &values, std::string_view const kinds) {
	std::string word;
	for (auto const kind : kinds) {
		if (false == words.Take(word))
			return false;
		values.push_back(valueOf(kind, word));
	}
	return true;
}

// the values after the targets, as the deserialize_() of the form reads them. the empty string on success, the reason otherwise
std::string readUpdate(Words &words, std::vector<Value> &values) {
	std::string word;
	if (false == words.Take(word))
		return missing;
	values.push_back(unlessWord(word, "*", false, false));
	for (auto number = 0; number < 2; ++number) {
		if (false == words.Take(word))
			return missing;
		values.push_back(unlessWord(word, "*", false, true));
	}
	Value found{AbsentValue()};
	while (false == words.AtKeyword()) {
		if (words.Lower() != "condition" || found.present) {
			words.Drop();
			continue;
		}
		words.Take(word);
		readConditions(words, found);
	}
	values.push_back(std::move(found));
	return {};
}

// the parameters of copyvalues and whois: the words up to a keyword, the first ones taken, the others passed over
void readParameters(Words &words, std::vector<Value> &values, std::size_t const count, bool const sourceFirst) {
	std::vector<Value> read;
	std::string word;
	while (false == words.AtKeyword()) {
		if (read.size() == count) {
			words.Drop();
			continue;
		}
		words.Take(word);
		auto const mask{sourceFirst == false || false == read.empty()};
		read.push_back(mask ? WholeValue(stol_def(word, 7)) : TextValue(word));
	}
	read.resize(count, AbsentValue());
	std::ranges::move(read, std::back_inserter(values));
}

std::string readPut(Words &words, std::vector<Value> &values) {
	if (false == readFixed(words, values, "rrrt"))
		return missing;
	std::string word;
	for (auto number = 0; number < 2; ++number) {
		if (false == words.Take(word))
			return missing;
		values.push_back(unlessWord(word, "none", true, true));
	}
	return {};
}

// the places of the words else in a row: the record writes one where they are odd in number, none where even, so the pairs of them,
// which the game reads to no effect, are dropped
void dropElsePairs(Words &words, std::vector<std::size_t> &elses) {
	for (std::size_t index = elses.size() % 2; index < elses.size(); ++index)
		words.Dropped(elses[index]);
	elses.clear();
}

std::string readMultiple(Words &words, std::vector<Value> &values) {
	Value children{true, {}, {}, {}};
	auto otherwise{false};
	Value found{AbsentValue()};
	std::string word;
	std::vector<std::size_t> elses;
	while (false == words.AtKeyword()) {
		auto const place{words.Place()};
		words.Take(word);
		auto const lower{world_source_record::Lowered(word)};
		if (lower == "else") {
			otherwise = !otherwise;
			elses.push_back(place);
			continue;
		}
		dropElsePairs(words, elses);
		if (lower == "condition") {
			readConditions(words, found);
			break;
		}
		children.groups.push_back(Group{TextValue(word), WholeValue(otherwise ? 1 : 0)});
	}
	dropElsePairs(words, elses);
	// the game runs the event when its conditions fail where the words else it read are odd in number, which an else after the last
	// event changes (written where it does)
	auto const last{children.groups.empty() ? false : std::get<std::int64_t>(children.groups.back()[1].items.front()) != 0};
	values.push_back(std::move(children));
	if (otherwise != last)
		values.push_back(WholeValue(otherwise ? 1 : 0));
	else
		values.push_back(AbsentValue());
	values.push_back(std::move(found));
	return {};
}

// the optional values read while the next word isn't a keyword, each only after the one before it
void readWhileValues(Words &words, std::vector<Value> &values, std::size_t const count, bool const isReal) {
	std::string word;
	for (std::size_t number = 0; number < count; ++number) {
		if (words.AtKeyword()) {
			values.push_back(AbsentValue());
			continue;
		}
		words.Take(word);
		values.push_back(isReal ? real(word) : integer(word));
	}
}

std::string readAnimation(Words &words, std::vector<Value> &values, EventForm &form) {
	using enum EventForm;
	std::string mode;
	if (false == words.Take(mode))
		return missing;
	auto const lower{world_source_record::Lowered(mode)};
	if (lower == "clip" || lower == "channel") {
		form = lower == "clip" ? animationClip : animationChannel;
		std::string word;
		if (false == words.Take(word))
			return missing;
		values.push_back(TextValue(word));
		if (words.AtKeyword()) {
			values.push_back(AbsentValue());
			return {};
		}
		words.Take(word);
		values.push_back(real(word));
		return {};
	}
	if (lower == "rotate")
		form = animationRotate;
	else if (lower == "translate")
		form = animationTranslate;
	else if (lower == "digital")
		form = animationDigital;
	else if (lower.ends_with(".vmd")) {
		form = animationFile;
		values.push_back(TextValue(mode));
	}
	else
		return std::format("an animation of the kind \"{}\", which the game doesn't know", mode);
	return readFixed(words, values, "trrrr") ? std::string{} : missing;
}

std::string readLights(Words &words, std::vector<Value> &values) {
	Value states{true, {}, {}, {}};
	std::string word;
	while (false == words.AtKeyword()) {
		if (states.items.size() == 8)
			return "more than 8 lights";
		words.Take(word);
		states.items.emplace_back(world_source_record::ReadReal(word));
	}
	values.push_back(std::move(states));
	return {};
}

std::string readMessage(Words &words, std::vector<Value> &values) {
	Value message{true, {}, {}, {}};
	std::string word;
	while (false == words.AtKeyword()) {
		words.Take(word);
		message.items.emplace_back(std::move(word));
	}
	values.push_back(std::move(message));
	return {};
}

std::string readDisconnector(Words &words, std::vector<Value> &values) {
	std::string word;
	if (false == words.Take(word))
		return missing;
	auto const found{std::ranges::find(disconnector_states, world_source_record::Lowered(word))};
	if (found == disconnector_states.end())
		return std::format("a disconnector state \"{}\" the game doesn't know", word);
	values.push_back(WholeValue(found - disconnector_states.begin()));
	return {};
}

// the values of the form after the targets
std::string readForm(EventForm &form, Words &words, std::vector<Value> &values) {
	using enum EventForm;
	switch (form) {
	case updateValues:
	case addValues:
		return readUpdate(words, values);
	case copyValues:
		readParameters(words, values, 2, true);
		return {};
	case whois:
		readParameters(words, values, 1, false);
		return {};
	case putValues:
		return readPut(words, values);
	case multiple:
		return readMultiple(words, values);
	case switchTrack:
		if (false == readFixed(words, values, "i"))
			return missing;
		readWhileValues(words, values, 2, true);
		return {};
	case trackBuckle:
		if (false == readFixed(words, values, "r"))
			return missing;
		readWhileValues(words, values, 3, true);
		return {};
	case sound:
		if (false == readFixed(words, values, "i"))
			return missing;
		readWhileValues(words, values, 1, false);
		return {};
	case texture: {
		if (false == readFixed(words, values, "it"))
			return missing;
		std::string cell;
		if (false == words.Take(cell))
			return missing;
		values.push_back(unlessWord(cell, "none", true, false));
		return {};
	}
	case animationRotate:
		return readAnimation(words, values, form);
	case lights:
		return readLights(words, values);
	case disconnector:
		return readDisconnector(words, values);
	case message:
		return readMessage(words, values);
	case trackVelocity:
	case voltage:
	case friction:
		return readFixed(words, values, "r") ? std::string{} : missing;
	case visible: {
		std::string word;
		if (false == words.Take(word))
			return missing;
		auto const lower{world_source_record::Lowered(word)};
		values.push_back(WholeValue(lower == "true" || lower == "yes" || lower == "1" ? 1 : 0));
		return {};
	}
	default:
		return {};
	}
}

// the form of the type word; animation is read further by its kind
bool formOf(std::string_view const type, EventForm &form) {
	auto const lower{world_source_record::Lowered(type)};
	if (lower == "animation") {
		form = EventForm::animationRotate;
		return true;
	}
	for (std::size_t index = 0; index < event_forms.size(); ++index) {
		if (event_forms[index].name == lower && false == lower.starts_with("animation")) {
			form = static_cast<EventForm>(index);
			return true;
		}
	}
	return false;
}

std::string readEvent(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 6 || world_source_record::Lowered(words.front()) != "event" || world_source_record::Lowered(words.back()) != "endevent")
		return "not an event statement of its words";
	EventForm form{};
	if (false == formOf(words[2], form))
		return std::format("an event of the type \"{}\", which the game doesn't know", words[2]);
	record.values = {TextValue(words[1]), real(words[3]), targetValue(words[4])};
	Words rest{words, 5, dropped};
	if (auto failure{readForm(form, rest, record.values)}; false == failure.empty())
		return failure;
	record.form = static_cast<std::uint32_t>(form);
	// the options after the fields, and the words the game passes over between them
	Value found{true, {}, {}, {}};
	std::string word;
	while (rest.More()) {
		auto const option{std::ranges::find(option_words, rest.Lower())};
		if (option == option_words.end()) {
			rest.Drop();
			continue;
		}
		rest.Take(word);
		if (false == rest.Take(word))
			return missing;
		found.groups.push_back(Group{WholeValue(option - option_words.begin()), real(word)});
	}
	record.values.push_back(std::move(found));
	return {};
}

void pushPresent(Value const &value, std::vector<std::string> &words, std::string_view const none) {
	words.push_back(value.present ? world_source_record::Word(value.items.front()) : std::string{none});
}

// the words of the values of the form after the targets
void formWords(EventForm const form, std::vector<Value> const &values, std::vector<std::string> &words) {
	using enum EventForm;
	auto const word{[&values](std::size_t const index) { return world_source_record::Word(values[index].items.front()); }};
	auto const optionals{[&values, &words](std::size_t const first, std::size_t const count) {
		for (auto index{first}; index < first + count && values[index].present; ++index)
			words.push_back(world_source_record::Word(values[index].items.front()));
	}};
	switch (form) {
	case updateValues:
	case addValues:
		pushPresent(values[3], words, "*");
		pushPresent(values[4], words, "*");
		pushPresent(values[5], words, "*");
		conditionWords(values[6], words);
		break;
	case copyValues:
		optionals(3, 2);
		break;
	case whois:
		optionals(3, 1);
		break;
	case putValues:
		for (std::size_t index = 3; index < 7; ++index)
			words.push_back(word(index));
		pushPresent(values[7], words, "none");
		pushPresent(values[8], words, "none");
		break;
	case multiple: {
		auto otherwise{false};
		for (auto const &child : values[3].groups) {
			auto const childOtherwise{std::get<std::int64_t>(child[1].items.front()) != 0};
			if (childOtherwise != otherwise)
				words.emplace_back("else");
			otherwise = childOtherwise;
			words.push_back(world_source_record::Word(child[0].items.front()));
		}
		if (values[4].present)
			words.emplace_back("else");
		conditionWords(values[5], words);
		break;
	}
	case switchTrack:
		words.push_back(word(3));
		optionals(4, 2);
		break;
	case trackBuckle:
		words.push_back(word(3));
		optionals(4, 3);
		break;
	case sound:
		words.push_back(word(3));
		optionals(4, 1);
		break;
	case texture:
		words.push_back(word(3));
		words.push_back(word(4));
		pushPresent(values[5], words, "none");
		break;
	case animationRotate:
	case animationTranslate:
	case animationDigital:
		words.emplace_back(event_forms[static_cast<std::size_t>(form)].name.substr(std::string_view{"animation "}.size()));
		for (std::size_t index = 3; index < 8; ++index)
			words.push_back(word(index));
		break;
	case animationClip:
	case animationChannel:
		words.emplace_back(form == animationClip ? "clip" : "channel");
		words.push_back(word(3));
		optionals(4, 1);
		break;
	case animationFile:
		for (std::size_t index = 3; index < 9; ++index)
			words.push_back(word(index));
		break;
	case disconnector:
		words.emplace_back(disconnector_states[static_cast<std::size_t>(std::get<std::int64_t>(values[3].items.front()))]);
		break;
	case lights:
	case message:
		for (auto const &item : values[3].items)
			words.push_back(world_source_record::Word(item));
		break;
	case visible:
		words.emplace_back(std::get<std::int64_t>(values[3].items.front()) != 0 ? "1" : "0");
		break;
	case getValues:
	case logValues:
		// nothing after the targets
		break;
	default:
		words.push_back(word(3));
		break;
	}
}

std::string typeWord(EventForm const form) {
	auto const name{event_forms[static_cast<std::size_t>(form)].name};
	return std::string{name.substr(0, name.find(' '))};
}

std::vector<std::string> eventWords(Record const &record) {
	auto const form{static_cast<EventForm>(record.form)};
	auto const &values{record.values};
	std::vector<std::string> words{"event", world_source_record::Word(values[0].items.front()), typeWord(form), world_source_record::Word(values[1].items.front()),
	                               targetWord(values[2])};
	formWords(form, values, words);
	for (auto const &option : values.back().groups) {
		words.emplace_back(option_words[static_cast<std::size_t>(std::get<std::int64_t>(option[0].items.front()))]);
		words.push_back(world_source_record::Word(option[1].items.front()));
	}
	words.emplace_back("endevent");
	return words;
}

// the targets as the game splits them, and the flag of visible as the game reads it
std::string eventCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	// the delay, read into a double only: a word which isn't a number (none) reads as 0, as the 0 its record writes
	if (place == 3)
		return std::format("#{:016x}", std::bit_cast<std::uint64_t>(world_source_record::ReadReal(word)));
	if (place == 4)
		return targetWord(targetValue(word));
	// the mode and the channel of a sound, read into an int only: a word which isn't a number (a name) reads as 0, as the 0 its record
	// writes
	if ((place == 5 || place == 6) && record.form == static_cast<std::uint32_t>(EventForm::sound)) {
		if (auto const number{world_source_record::ReadInteger(word)}; number >= std::numeric_limits<int>::min() && number <= std::numeric_limits<int>::max())
			return std::format("#{}", number);
		return std::string{word};
	}
	if (place == 5 && record.form == static_cast<std::uint32_t>(EventForm::visible))
		return word == "true" || word == "yes" || word == "1" ? "1" : "0";
	return std::string{word};
}

constexpr std::array cell_fields{Measured(MakeField("range max", FieldKind::real, "the range the cell is seen from at most"), "m"),
                                 Measured(MakeField("range min", FieldKind::real, "the range the cell is seen from at least"), "m"),
                                 MakeField("name", FieldKind::text, "the name of the cell"),
                                 Measured(MakeField("x", FieldKind::real, "where the cell is"), "m"),
                                 Measured(MakeField("y", FieldKind::real, "where the cell is"), "m"),
                                 Measured(MakeField("z", FieldKind::real, "where the cell is"), "m"),
                                 MakeField("text", FieldKind::text, "the text it holds at the start"),
                                 MakeField("value 1", FieldKind::real, "the first value it holds at the start"),
                                 MakeField("value 2", FieldKind::real, "the second value it holds at the start"),
                                 Optional(Naming("track", "track", "the track whose vehicles get its command; none for none"))};
constexpr std::array cell_forms{Form{"memcell", cell_fields}};

std::string readCell(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 13 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "memcell"
	    || world_source_record::Lowered(words[12]) != "endmemcell")
		return "not a memory cell of thirteen words";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]),  TextValue(words[3]),  real(words[5]),  real(words[6]),
	                 real(words[7]), TextValue(words[8]), real(words[9]), real(words[10]), unlessWord(words[11], "none", true, false)};
	return {};
}

// a number of a cell as the game reads it, into a double only (the ranges, the place and the values): a word which isn't one (* for a
// value) reads as 0, as the stream gives it, and so does the 0 its record writes
std::string cellCanonical(Record const &, std::size_t const place, std::string_view const word) {
	if (constexpr std::array numbers{std::size_t{1}, std::size_t{2}, std::size_t{5}, std::size_t{6}, std::size_t{7}, std::size_t{9}, std::size_t{10}}; std::ranges::find(numbers, place) == numbers.end())
		return std::string{word};
	return std::format("#{:016x}", std::bit_cast<std::uint64_t>(world_source_record::ReadReal(word)));
}

std::vector<std::string> cellWords(Record const &record) {
	auto const &values{record.values};
	auto const word{[&values](std::size_t const index) { return world_source_record::Word(values[index].items.front()); }};
	std::vector<std::string> words{"node", word(0), word(1), word(2), "memcell"};
	for (std::size_t index = 3; index < 9; ++index)
		words.push_back(word(index));
	pushPresent(values[9], words, "none");
	words.emplace_back("endmemcell");
	return words;
}

} // namespace

std::optional<world_source_record::MemberUse> MemberUse(Field const &group, Group const &values, std::size_t const member) {
	using enum world_source_record::MemberUse;
	if (group.members != condition_members.data() || values.empty() || values.front().items.empty())
		return std::nullopt;
	auto const *const chosen{std::get_if<std::int64_t>(&values.front().items.front())};
	if (chosen == nullptr || member == 0)
		return std::nullopt;
	// as conditionWords() writes them
	switch (static_cast<Test>(*chosen)) {
	case probability:
	case propability:
		return member == 1 ? needed : unused;
	case memCompare:
		return member == 3 || member == 5 || member == 7 ? optional : unused;
	case memCompareEx:
		if (member == 1)
			return unused;
		if (member == 2)
			return needed;
		// a value, or the operator after it, which goes with it alone
		if (member % 2 == 1)
			return optional;
		return member - 1 < values.size() && values[member - 1].present ? needed : unused;
	default:
		return unused;
	}
}

world_source_record::Type const &EventType() {
	static world_source_record::Type const type{event_tag, 1, "event", "event", {}, event_forms, &readEvent, &eventWords, &eventCanonical, &eventConsistent};
	return type;
}

world_source_record::Type const &MemoryCellType() {
	static world_source_record::Type const type{memory_cell_tag, 1, "memory cell", "node", "memcell", cell_forms, &readCell, &cellWords, &cellCanonical};
	return type;
}

} // namespace world_source_events
