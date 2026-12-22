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
#include <array>
#include <format>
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

// the fields, made the way their arrays below list them: every field of an event and a cell may be a parameter of a prefab, as a
// template writes them
constexpr Field field(std::string_view const name, FieldKind const kind, std::string_view const help) {
	Field made{};
	made.name = name;
	made.kind = kind;
	made.slots = true;
	made.help = help;
	return made;
}
constexpr Field optional(Field made) {
	made.optional = true;
	return made;
}
constexpr Field listed(Field made) {
	made.list = true;
	return made;
}
constexpr Field measured(Field made, std::string_view const unit) {
	made.unit = unit;
	return made;
}
constexpr Field naming(std::string_view const name, std::string_view const refers, std::string_view const help) {
	auto made{field(name, FieldKind::name, help)};
	made.refers = refers;
	return made;
}
template <std::size_t Count> constexpr Field choosing(std::string_view const name, std::array<std::string_view, Count> const &choices, std::string_view const help) {
	auto made{field(name, FieldKind::choice, help)};
	made.choices = choices;
	return made;
}
template <std::size_t Count> constexpr Field grouping(std::string_view const name, std::array<Field, Count> const &members, std::string_view const help) {
	auto made{field(name, FieldKind::group, help)};
	made.slots = false;
	made.members = members.data();
	made.memberCount = Count;
	return made;
}

// the words the loop of the events stops at (basic_event::is_keyword())
bool keyword(std::string_view const word) {
	auto const lower{world_source_record::Lowered(word)};
	return lower == "endevent" || lower == "randomdelay" || lower == "departuredelay";
}

// what goes after the fields of an event: randomdelay and departuredelay, each with its value, in the order written
constexpr std::array<std::string_view, 2> option_words{"randomdelay", "departuredelay"};
constexpr std::array option_members{choosing("option", option_words, "randomdelay: a delay drawn up to the value; departuredelay: a delay to the departure"),
                                    measured(field("value", FieldKind::real, "the value of the option"), "s")};
constexpr auto options{listed(grouping("options", option_members, "the delays after the fields, in their order"))};

// the conditions of updatevalues, addvalues and multiple (basic_event::event_conditions::deserialize()), each test in its order
constexpr std::array<std::string_view, 6> test_words{"trackoccupied", "trackfree", "probability", "propability", "memcompare", "memcompareex"};
enum test : std::int64_t { trackOccupied, trackFree, probability, propability, memCompare, memCompareEx };
constexpr std::array condition_members{
    choosing("test", test_words, "what is tested"),
    optional(field("probability", FieldKind::real, "of probability: the chance the event runs")),
    optional(field("pass", FieldKind::text, "of memcompareex: how the three comparisons go together")),
    optional(field("text", FieldKind::text, "of memcompare(ex): the text the cell's is compared to; none for *")),
    optional(field("text operator", FieldKind::text, "of memcompareex: the operator of the text")),
    optional(field("value 1", FieldKind::real, "of memcompare(ex): the first value the cell's is compared to; none for *")),
    optional(field("value 1 operator", FieldKind::text, "of memcompareex: the operator of the first value")),
    optional(field("value 2", FieldKind::real, "of memcompare(ex): the second value; none for *")),
    optional(field("value 2 operator", FieldKind::text, "of memcompareex: the operator of the second value"))};
constexpr auto conditions{optional(listed(grouping("conditions", condition_members, "the tests after the word condition; none without the word")))};

constexpr auto event_name{field("name", FieldKind::text, "the name of the event")};
constexpr auto event_delay{measured(field("delay", FieldKind::real, "the delay from the event's launch to its run"), "s")};
constexpr Field targets(std::string_view const refers) {
	return listed(naming("targets", refers, "what the event acts on; none for an empty list"));
}

constexpr std::array cell_events{event_name, event_delay, targets("memory cell"), options};
constexpr std::array update_values{event_name,
                                   event_delay,
                                   targets("memory cell"),
                                   optional(field("text", FieldKind::text, "the text written into the cells; none for *")),
                                   optional(field("value 1", FieldKind::real, "the first value; none for *")),
                                   optional(field("value 2", FieldKind::real, "the second value; none for *")),
                                   conditions,
                                   options};
constexpr std::array copy_values{event_name,
                                 event_delay,
                                 targets("memory cell"),
                                 optional(naming("source", "memory cell", "the cell the values are copied from")),
                                 optional(field("mask", FieldKind::integer, "which of the text and the values are copied: 1 the text, 2 the first, 4 the second")),
                                 options};
constexpr std::array put_values{event_name,
                                event_delay,
                                targets(""),
                                measured(field("x", FieldKind::real, "where the command is sent from"), "m"),
                                measured(field("y", FieldKind::real, "where the command is sent from"), "m"),
                                measured(field("z", FieldKind::real, "where the command is sent from"), "m"),
                                field("command", FieldKind::text, "the command, as written"),
                                optional(field("value 1", FieldKind::real, "the first value; none for none")),
                                optional(field("value 2", FieldKind::real, "the second value; none for none")),
                                options};
constexpr std::array whois_fields{event_name, event_delay, targets("memory cell"),
                                  optional(field("mask", FieldKind::integer, "which of the text and the values are written")), options};
constexpr std::array child_members{naming("event", "event", "an event set off"),
                                   field("otherwise", FieldKind::flag, "set off when the conditions fail (after else)")};
constexpr std::array multiple_fields{event_name, event_delay, targets("memory cell"), listed(grouping("events", child_members, "the events set off, in their order")),
                                     conditions, options};
constexpr std::array switch_fields{event_name,
                                   event_delay,
                                   targets("track"),
                                   field("state", FieldKind::integer, "the position the switch is set to"),
                                   optional(field("rate", FieldKind::real, "how fast the blades move")),
                                   optional(measured(field("move delay", FieldKind::real, "the delay ahead of the move; only with a rate"), "s")),
                                   options};
constexpr std::array track_velocity{event_name, event_delay, targets("track"), measured(field("velocity", FieldKind::real, "the speed limit set"), "km/h"), options};
constexpr std::array track_buckle{event_name,
                                  event_delay,
                                  targets("track"),
                                  measured(field("amplitude", FieldKind::real, "how far the track buckles"), "mm"),
                                  optional(measured(field("length", FieldKind::real, "the length of the buckle"), "m")),
                                  optional(measured(field("centre", FieldKind::real, "where its middle is; only with a length"), "m")),
                                  optional(field("side", FieldKind::real, "the side it buckles to, by its sign; only with a centre")),
                                  options};
constexpr std::array<std::string_view, 3> disconnector_states{"closed", "open", "earthed"};
constexpr std::array disconnector_fields{event_name, event_delay, targets("disconnector"), choosing("state", disconnector_states, "the state the disconnector is set to"),
                                         options};
constexpr std::array sound_fields{event_name,
                                  event_delay,
                                  targets("sound"),
                                  field("mode", FieldKind::integer, "0 stops the sound, 1 plays it, -1 plays it in a loop"),
                                  optional(field("channel", FieldKind::integer, "the radio channel")),
                                  options};
constexpr std::array texture_fields{event_name,
                                    event_delay,
                                    targets("model"),
                                    field("skin index", FieldKind::integer, "the replaceable skin changed, 1 to 4"),
                                    field("skin", FieldKind::text, "the texture put on"),
                                    optional(naming("cell", "memory cell", "the cell the texture is read from; none for none")),
                                    options};
constexpr auto submodel{field("submodel", FieldKind::text, "the submodel animated")};
constexpr std::array animation_fields{event_name,
                                      event_delay,
                                      targets("model"),
                                      submodel,
                                      field("parameter 1", FieldKind::real, "the first of the four values of the animation"),
                                      field("parameter 2", FieldKind::real, "the second value"),
                                      field("parameter 3", FieldKind::real, "the third value"),
                                      field("parameter 4", FieldKind::real, "the fourth value"),
                                      options};
constexpr std::array animation_play{event_name, event_delay, targets("model"), field("submodel", FieldKind::text, "the clip or the channel, as written"),
                                    optional(field("value", FieldKind::real, "the pace of the clip, or the value of the channel")), options};
constexpr std::array animation_file{event_name,
                                    event_delay,
                                    targets("model"),
                                    field("file", FieldKind::text, "the animation file (.vmd), in the folder of the models"),
                                    submodel,
                                    field("parameter 1", FieldKind::real, "the first of the four values of the animation"),
                                    field("parameter 2", FieldKind::real, "the second value"),
                                    field("parameter 3", FieldKind::real, "the third value"),
                                    field("parameter 4", FieldKind::real, "the fourth value"),
                                    options};
constexpr std::array lights_fields{event_name, event_delay, targets("model"), listed(field("states", FieldKind::real, "the state of each light, up to 8")), options};
constexpr std::array voltage_fields{event_name, event_delay, targets("power source"), measured(field("voltage", FieldKind::real, "the voltage set"), "V"), options};
constexpr std::array visible_fields{event_name, event_delay, targets("node"), field("visible", FieldKind::flag, "whether the targets are shown"), options};
constexpr std::array friction_fields{event_name, event_delay, targets(""), field("friction", FieldKind::real, "the friction set"), options};
constexpr std::array message_fields{event_name, event_delay, targets(""), listed(field("words", FieldKind::text, "the words of the message")), options};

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

private:
	std::vector<std::string> const &m_words;
	std::size_t m_at;
	std::vector<std::size_t> &m_dropped;
};

Value text(std::string word) {
	return Value{true, {Scalar{std::move(word)}}, {}};
}
Value real(std::string_view const word) {
	return Value{true, {Scalar{world_source_record::ReadReal(word)}}, {}};
}
Value integer(std::string_view const word) {
	return Value{true, {Scalar{world_source_record::ReadInteger(word)}}, {}};
}
Value whole(std::int64_t const number) {
	return Value{true, {Scalar{number}}, {}};
}
Value absent() {
	return Value{false, {}, {}};
}
// a value which is absent where the word is the one given (* or none), in the case the game compares it in
Value unlessWord(std::string const &word, std::string_view const none, bool const lowerCompared, bool const isReal) {
	auto const compared{lowerCompared ? world_source_record::Lowered(word) : word};
	if (compared == none)
		return absent();
	return isReal ? real(word) : text(word);
}

std::string const missing{"a value is missing"};

// the conditions after the word condition, up to a keyword
void readConditions(Words &words, Value &result) {
	result = Value{true, {}, {}};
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
		Group group(condition_members.size(), absent());
		group[0] = whole(found - test_words.begin());
		auto const value{[&words, &word](Value &into, bool const isReal, std::string_view const none, bool const lowerCompared) {
			if (false == words.Take(word))
				return false;
			into = unlessWord(word, none, lowerCompared, isReal);
			return true;
		}};
		auto const pair{[&words, &word, &value](Value &operation, Value &into, bool const isReal) {
			if (false == words.More())
				return false;
			if (words.Peek() == "*") {
				words.Take(word);
				return true;
			}
			words.Take(word);
			operation = text(word);
			return value(into, isReal, {}, false);
		}};
		auto read{true};
		switch (found - test_words.begin()) {
		case probability:
		case propability:
			read = value(group[1], true, {}, false);
			break;
		case memCompare:
			read = value(group[3], false, "*", false) && value(group[5], true, "*", false) && value(group[7], true, "*", false);
			break;
		case memCompareEx:
			read = words.Take(word);
			group[2] = text(word);
			read = read && pair(group[4], group[3], false) && pair(group[6], group[5], true) && pair(group[8], group[7], true);
			break;
		default:
			break;
		}
		if (false == read)
			return;
		result.groups.push_back(std::move(group));
	}
}

void conditionWords(Value const &conditions, std::vector<std::string> &words) {
	if (false == conditions.present)
		return;
	words.emplace_back("condition");
	for (auto const &group : conditions.groups) {
		auto const test{std::get<std::int64_t>(group[0].items.front())};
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
	Value value{true, {}, {}};
	std::size_t position{0};
	while (position <= word.size()) {
		auto const end{std::min(word.find_first_of("|,", position), word.size())};
		auto const name{word.substr(position, end - position)};
		if (false == name.empty() && world_source_record::Lowered(name) != "none")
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
	return text(word);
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
	Value found{absent()};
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
		read.push_back(mask ? whole(stol_def(word, 7)) : text(word));
	}
	read.resize(count, absent());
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

std::string readMultiple(Words &words, std::vector<Value> &values) {
	Value children{true, {}, {}};
	auto otherwise{false};
	Value found{absent()};
	std::string word;
	while (false == words.AtKeyword()) {
		words.Take(word);
		auto const lower{world_source_record::Lowered(word)};
		if (lower == "condition") {
			readConditions(words, found);
			break;
		}
		if (lower == "else") {
			otherwise = !otherwise;
			continue;
		}
		children.groups.push_back(Group{text(word), whole(otherwise ? 1 : 0)});
	}
	values.push_back(std::move(children));
	values.push_back(std::move(found));
	return {};
}

// the optional values read while the next word isn't a keyword, each only after the one before it
void readWhileValues(Words &words, std::vector<Value> &values, std::size_t const count, bool const isReal) {
	std::string word;
	for (std::size_t number = 0; number < count; ++number) {
		if (words.AtKeyword()) {
			values.push_back(absent());
			continue;
		}
		words.Take(word);
		values.push_back(isReal ? real(word) : integer(word));
	}
}

std::string readAnimation(Words &words, std::vector<Value> &values, EventForm &form) {
	std::string mode;
	if (false == words.Take(mode))
		return missing;
	auto const lower{world_source_record::Lowered(mode)};
	if (lower == "clip" || lower == "channel") {
		form = lower == "clip" ? EventForm::animationClip : EventForm::animationChannel;
		std::string word;
		if (false == words.Take(word))
			return missing;
		values.push_back(text(word));
		if (words.AtKeyword()) {
			values.push_back(absent());
			return {};
		}
		words.Take(word);
		values.push_back(real(word));
		return {};
	}
	if (lower == "rotate")
		form = EventForm::animationRotate;
	else if (lower == "translate")
		form = EventForm::animationTranslate;
	else if (lower == "digital")
		form = EventForm::animationDigital;
	else if (lower.ends_with(".vmd")) {
		form = EventForm::animationFile;
		values.push_back(text(mode));
	}
	else
		return std::format("an animation of the kind \"{}\", which the game doesn't know", mode);
	return readFixed(words, values, "trrrr") ? std::string{} : missing;
}

std::string readLights(Words &words, std::vector<Value> &values) {
	Value states{true, {}, {}};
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
	Value message{true, {}, {}};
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
	values.push_back(whole(found - disconnector_states.begin()));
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
		values.push_back(whole(lower == "true" || lower == "yes" || lower == "1" ? 1 : 0));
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
	record.values = {text(words[1]), real(words[3]), targetValue(words[4])};
	Words rest{words, 5, dropped};
	if (auto failure{readForm(form, rest, record.values)}; false == failure.empty())
		return failure;
	record.form = static_cast<std::uint32_t>(form);
	// the options after the fields, and the words the game passes over between them
	Value found{true, {}, {}};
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
		found.groups.push_back(Group{whole(option - option_words.begin()), real(word)});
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
		conditionWords(values[4], words);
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
	if (place == 4)
		return targetWord(targetValue(word));
	if (place == 5 && record.form == static_cast<std::uint32_t>(EventForm::visible))
		return word == "true" || word == "yes" || word == "1" ? "1" : "0";
	return std::string{word};
}

constexpr std::array cell_fields{measured(field("range max", FieldKind::real, "the range the cell is seen from at most"), "m"),
                                 measured(field("range min", FieldKind::real, "the range the cell is seen from at least"), "m"),
                                 field("name", FieldKind::text, "the name of the cell"),
                                 measured(field("x", FieldKind::real, "where the cell is"), "m"),
                                 measured(field("y", FieldKind::real, "where the cell is"), "m"),
                                 measured(field("z", FieldKind::real, "where the cell is"), "m"),
                                 field("text", FieldKind::text, "the text it holds at the start"),
                                 field("value 1", FieldKind::real, "the first value it holds at the start"),
                                 field("value 2", FieldKind::real, "the second value it holds at the start"),
                                 optional(naming("track", "track", "the track whose vehicles get its command; none for none"))};
constexpr std::array cell_forms{Form{"memcell", cell_fields}};

std::string readCell(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 13 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "memcell"
	    || world_source_record::Lowered(words[12]) != "endmemcell")
		return "not a memory cell of thirteen words";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]),  text(words[3]),  real(words[5]),  real(words[6]),
	                 real(words[7]), text(words[8]), real(words[9]), real(words[10]), unlessWord(words[11], "none", true, false)};
	return {};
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

world_source_record::Type const &EventType() {
	static world_source_record::Type const type{event_tag, 1, "event", "event", {}, event_forms, &readEvent, &eventWords, &eventCanonical};
	return type;
}

world_source_record::Type const &MemoryCellType() {
	static world_source_record::Type const type{memory_cell_tag, 1, "memory cell", "node", "memcell", cell_forms, &readCell, &cellWords, nullptr};
	return type;
}

} // namespace world_source_events
