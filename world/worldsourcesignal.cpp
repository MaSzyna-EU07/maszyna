/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcesignal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <variant>
#include <vector>

#include "signalling/signallingsystem.h"
#include "utilities/parser.h"

namespace world_source_signal {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Group;
using world_source_record::Record;
using world_source_record::Value;

using world_source_record::AbsentValue;
using world_source_record::Choosing;
using world_source_record::Grouping;
using world_source_record::Listed;
using world_source_record::Lowered;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;
using world_source_record::RealValue;
using world_source_record::TextValue;
using world_source_record::WholeValue;

// in the order of signalling::SignalKind
constexpr std::array<std::string_view, 8> kind_words{"main", "block", "distant", "repeater", "shunting", "crossing", "blocking", "hump"};

// the properties of a head which are there or not, by their words
struct Trait {
	std::string_view word;
	bool signalling::Head::*member;
	bool value;
};
constexpr std::array traits{Trait{"lastautomatic", &signalling::Head::lastAutomatic, true},
                            Trait{"fouraspects", &signalling::Head::fourAspectBlock, true},
                            Trait{"shunting", &signalling::Head::shunting, true},
                            Trait{"freightmaypass", &signalling::Head::freightMayPassAtStop, true},
                            Trait{"lefttrack", &signalling::Head::leftTrackIndicator, true},
                            Trait{"independent", &signalling::Head::dependentOnNext, false},
                            Trait{"cancelled", &signalling::Head::cancelled, true},
                            Trait{"shortblock", &signalling::Head::shortBlock, true},
                            Trait{"shortblockafternext", &signalling::Head::shortBlockAfterNext, true}};
constexpr auto trait_words{[]() {
	std::array<std::string_view, traits.size()> words{};
	std::ranges::transform(traits, words.begin(), &Trait::word);
	return words;
}()};

// in the order of SignalPart
constexpr std::array<std::string_view, 3> part_words{"lamps", "stripes", "lefttrack"};
constexpr std::array model_fields{Choosing("part", part_words, "what of the signal the model shows"),
                                 Naming("model", "model", "the model instance the signal lights")};

// the name of the dark signal among the aspects, whose own name is empty
constexpr std::string_view dark_word{"dark"};

constexpr std::array override_fields{
    MakeField("aspect", FieldKind::text, "the aspect by its name, dark for the lamps out"),
    Optional(MakeField("command", FieldKind::text, "the command its memory cell holds then")),
    Optional(MakeField("value 1", FieldKind::real, "the first value of the cell")),
    Optional(MakeField("value 2", FieldKind::real, "the second value of the cell")),
    Listed(MakeField("lights", FieldKind::integer, "the lamps as the event lights writes them: 0 off, 1 on, 2 blinking; none: those of the aspect"))};

// the places of the fields of the form
enum place : std::size_t {
	maxRangeAt,
	minRangeAt,
	nameAt,
	xAt,
	yAt,
	zAt,
	headingAt,
	kindAt,
	systemAt,
	placeAt,
	lampsAt,
	stripesAt,
	armsAt,
	traitListAt,
	speedsAt,
	speedPlateAt,
	distanceAt,
	refersToAt,
	tellsAt,
	modelsAt,
	overridesAt,
	fieldCount
};
// no field has a hard range: in the text of a template a number stands in place of a parameter while its statement is read, and a
// range would keep the signals of the templates as text
constexpr std::array signal_fields{
    Measured(MakeField("max range", FieldKind::real, "of the header of the node, which a signal doesn't use"), "m"),
    Measured(MakeField("min range", FieldKind::real, "of the header of the node, which a signal doesn't use"), "m"),
    MakeField("name", FieldKind::text, "the name of the signal"),
    Measured(MakeField("x", FieldKind::real, "where the signal stands"), "m"),
    Measured(MakeField("y", FieldKind::real, "where the signal stands"), "m"),
    Measured(MakeField("z", FieldKind::real, "where the signal stands"), "m"),
    Measured(MakeField("heading", FieldKind::real, "the way the signal faces"), "degrees"),
    Choosing("kind", kind_words, "what the signal is"),
    Optional(MakeField("system", FieldKind::text, "the signalling system; none for pl.ie1")),
    Optional(MakeField("place", FieldKind::text, "where a main signal stands: entry (a route signal too), exit, or none where it isn't told")),
    Optional(MakeField("lamps", FieldKind::text, "the lamps from the top, by the letters of the system")),
    Optional(MakeField("stripes", FieldKind::text, "the light stripes under the lamps, by the letters of the system")),
    Optional(MakeField("arms", FieldKind::integer, "the arms of a semaphore, or of a disc one less than its positions: 0 to 2")),
    Listed(Choosing("traits", trait_words, "what the head has besides its lamps")),
    Listed(Measured(MakeField("speeds", FieldKind::integer, "the speeds the speed indicator can show"), "km/h")),
    Optional(Measured(MakeField("speed plate", FieldKind::integer, "the speed of the indicator which is a plate"), "km/h")),
    Optional(Measured(MakeField("distance", FieldKind::real, "from a warning disc to what it warns of; none for 500"), "m")),
    Optional(Naming("refers to", "signal", "the signal the template of this one names: the next one, or the one a disc tells of")),
    Listed(Naming("tells", "signal", "the warning discs and the repeaters the signal tells what it shows")),
    Listed(Grouping("models", model_fields, "the model instances the signal lights")),
    Listed(Grouping("overrides", override_fields, "what the signal writes and lights in its own way for an aspect"))};
static_assert(signal_fields.size() == fieldCount);
constexpr std::array signal_forms{Form{"signal", signal_fields}};

Value emptyList() {
	return Value{true, {}, {}, {}};
}

// the words of a statement after its header, taken one by one up to its end word
class Properties {
public:
	Properties(std::vector<std::string> const &words, std::size_t const first) : m_words{words}, m_at{first} {}
	bool More() const { return m_at + 1 < m_words.size(); }
	std::string Lower() const { return More() ? Lowered(m_words[m_at]) : std::string{}; }
	void Skip() { ++m_at; }
	bool Text(Value &into) {
		if (false == More())
			return false;
		into = TextValue(m_words[m_at++]);
		return true;
	}
	bool Real(Value &into) {
		double number{0.0};
		if (false == More() || false == world_source_record::PlainNumber(m_words[m_at], number))
			return false;
		// a number the libraries of C++ read apart is none, as for the other records
		number = world_source_record::ReadReal(m_words[m_at]);
		if (false == std::isfinite(number))
			return false;
		into = RealValue(number);
		++m_at;
		return true;
	}
	bool Whole(Value &into) {
		auto const number{whole()};
		if (false == number.has_value())
			return false;
		into = WholeValue(*number);
		++m_at;
		return true;
	}
	bool Choice(Value &into, std::span<std::string_view const> const choices) {
		auto const chosen{choice(choices)};
		if (false == chosen.has_value())
			return false;
		into = WholeValue(*chosen);
		++m_at;
		return true;
	}
	// the whole numbers from here on, one at least
	bool Wholes(Value &into) {
		into = emptyList();
		for (auto number{whole()}; number.has_value(); number = whole()) {
			into.items.emplace_back(*number);
			++m_at;
		}
		return false == into.items.empty();
	}
	// the words of the choices from here on, one at least
	bool Choices(Value &into, std::span<std::string_view const> const choices) {
		into = emptyList();
		for (auto chosen{choice(choices)}; chosen.has_value(); chosen = choice(choices)) {
			into.items.emplace_back(*chosen);
			++m_at;
		}
		return false == into.items.empty();
	}

private:
	std::optional<std::int64_t> whole() const {
		// what an int holds
		double constexpr most{std::numeric_limits<int>::max()};
		double number{0.0};
		if (false == More() || false == world_source_record::PlainNumber(m_words[m_at], number) || std::abs(number) > most || number != std::trunc(number))
			return std::nullopt;
		return static_cast<std::int64_t>(number);
	}
	std::optional<std::int64_t> choice(std::span<std::string_view const> const choices) const {
		auto const found{std::ranges::find(choices, std::string_view{Lower()})};
		if (false == More() || found == choices.end())
			return std::nullopt;
		return found - choices.begin();
	}

	std::vector<std::string> const &m_words;
	std::size_t m_at;
};

// a model the signal lights: model <part> <model instance>
bool readModel(Properties &words, Value &list) {
	Group group(model_fields.size(), AbsentValue());
	if (false == (words.Choice(group[0], part_words) && words.Text(group[1])))
		return false;
	list.groups.push_back(std::move(group));
	return true;
}

// what a signal writes and lights in its own way for an aspect: aspect <name> [cell <command> <value> <value>] [lights <value>...]
bool readOverride(Properties &words, Value &list) {
	Group group(override_fields.size(), AbsentValue());
	group[4] = emptyList();
	if (false == words.Text(group[0]))
		return false;
	if (words.Lower() == "cell") {
		words.Skip();
		if (false == (words.Text(group[1]) && words.Real(group[2]) && words.Real(group[3])))
			return false;
	}
	if (words.Lower() == "lights") {
		words.Skip();
		if (false == words.Wholes(group[4]))
			return false;
	}
	list.groups.push_back(std::move(group));
	return true;
}

// a signal told what this one shows: tells <signal>
bool readTold(Properties &words, Value &list) {
	Value told;
	if (false == words.Text(told))
		return false;
	list.items.push_back(std::move(told.items.front()));
	return true;
}

// the properties a signal may have more than one of
constexpr bool repeated(place const field) {
	return field == tellsAt || field == modelsAt || field == overridesAt;
}

// the keyword of the property of each field, by its place
struct Property {
	std::string_view word;
	place field;
};
constexpr std::array properties{Property{"kind", kindAt},           Property{"system", systemAt},         Property{"place", placeAt},       Property{"lamps", lampsAt},       Property{"stripes", stripesAt},
                                Property{"arms", armsAt},           Property{"traits", traitListAt},      Property{"speeds", speedsAt},     Property{"speedplate", speedPlateAt},
                                Property{"distance", distanceAt},   Property{"refersto", refersToAt},     Property{"tells", tellsAt},       Property{"model", modelsAt},
                                Property{"aspect", overridesAt}};

bool readProperty(Properties &words, place const field, Value &into) {
	switch (field) {
	case kindAt:
		return words.Choice(into, kind_words);
	case traitListAt:
		return words.Choices(into, trait_words);
	case speedsAt:
		return words.Wholes(into);
	case armsAt:
	case speedPlateAt:
		return words.Whole(into);
	case distanceAt:
		return words.Real(into);
	case tellsAt:
		return readTold(words, into);
	case modelsAt:
		return readModel(words, into);
	case overridesAt:
		return readOverride(words, into);
	default:
		return words.Text(into);
	}
}

std::string readSignal(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	constexpr std::size_t header{9};
	if (words.size() <= header || Lowered(words[0]) != "node" || Lowered(words[4]) != "signal" || Lowered(words.back()) != "endsignal")
		return "not a signal with its place and heading";
	record.form = 0;
	record.values.assign(fieldCount, AbsentValue());
	for (auto const list : {traitListAt, speedsAt, tellsAt, modelsAt, overridesAt})
		record.values[list] = emptyList();
	record.values[nameAt] = TextValue(words[3]);
	constexpr std::array numbers{std::pair{1, maxRangeAt}, std::pair{2, minRangeAt}, std::pair{5, xAt}, std::pair{6, yAt}, std::pair{7, zAt}, std::pair{8, headingAt}};
	for (auto const &[word, field] : numbers) {
		if (Properties number{words, static_cast<std::size_t>(word)}; false == number.Real(record.values[field]))
			return std::format("the {} is \"{}\", not a number", signal_fields[field].name, words[static_cast<std::size_t>(word)]);
	}
	std::array<bool, fieldCount> given{};
	Properties rest{words, header};
	while (rest.More()) {
		auto const word{rest.Lower()};
		auto const property{std::ranges::find(properties, std::string_view{word}, &Property::word)};
		if (property == properties.end())
			return std::format("an unknown property \"{}\"", word);
		if (given[property->field] && false == repeated(property->field))
			return std::format("the property {} twice", word);
		given[property->field] = true;
		rest.Skip();
		if (false == readProperty(rest, property->field, record.values[property->field]))
			return std::format("the property {} without its value", word);
	}
	return {};
}

void push(std::vector<std::string> &words, Value const &value) {
	for (auto const &item : value.items)
		words.push_back(world_source_record::Word(item));
}

void pushChoices(std::vector<std::string> &words, Value const &value, std::span<std::string_view const> const choices) {
	for (auto const &item : value.items)
		words.emplace_back(choices[static_cast<std::size_t>(std::get<std::int64_t>(item))]);
}

void pushModel(std::vector<std::string> &words, Group const &group) {
	words.emplace_back("model");
	pushChoices(words, group[0], part_words);
	push(words, group[1]);
}

void pushOverride(std::vector<std::string> &words, Group const &group) {
	words.emplace_back("aspect");
	push(words, group[0]);
	if (group[1].present) {
		words.emplace_back("cell");
		for (std::size_t member = 1; member < 4; ++member)
			push(words, group[member]);
	}
	if (false == group[4].items.empty()) {
		words.emplace_back("lights");
		push(words, group[4]);
	}
}

void pushTold(std::vector<std::string> &words, Value const &value) {
	for (auto const &item : value.items) {
		words.emplace_back("tells");
		words.push_back(world_source_record::Word(item));
	}
}

std::vector<std::string> signalWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node"};
	for (auto const field : {maxRangeAt, minRangeAt, nameAt})
		push(words, values[field]);
	words.emplace_back("signal");
	for (auto const field : {xAt, yAt, zAt, headingAt})
		push(words, values[field]);
	for (auto const &property : properties) {
		auto const &value{values[property.field]};
		for (auto const &group : value.groups) {
			if (property.field == modelsAt)
				pushModel(words, group);
			else
				pushOverride(words, group);
		}
		if (property.field == tellsAt)
			pushTold(words, value);
		if (false == value.present || value.items.empty() || property.field == tellsAt)
			continue;
		words.emplace_back(property.word);
		if (property.field == kindAt)
			pushChoices(words, value, kind_words);
		else if (property.field == traitListAt)
			pushChoices(words, value, trait_words);
		else
			push(words, value);
	}
	words.emplace_back("endsignal");
	return words;
}

// the fields which depend on each other: the values of a cell go with its command, and an aspect is told of once
std::string signalConsistent(Record const &record) {
	std::vector<std::string> told;
	for (auto const &group : record.values[overridesAt].groups) {
		if (group[1].present != group[2].present || group[1].present != group[3].present)
			return "an aspect with a part of its cell";
		if (false == group[1].present && group[4].items.empty())
			return "an aspect with neither its cell nor its lights";
		auto aspect{world_source_record::Word(group[0].items.front())};
		if (std::ranges::find(told, aspect) != told.end())
			return std::format("the aspect {} twice", aspect);
		told.push_back(std::move(aspect));
	}
	return {};
}

// the values of a record without parameters
std::string const &textOf(Value const &value) {
	return std::get<std::string>(value.items.front());
}
double realOf(Value const &value) {
	return std::get<double>(value.items.front());
}
int wholeOf(Value const &value) {
	return static_cast<int>(std::get<std::int64_t>(value.items.front()));
}
std::vector<int> wholesOf(Value const &value) {
	std::vector<int> numbers;
	std::ranges::transform(value.items, std::back_inserter(numbers), [](auto const &item) { return static_cast<int>(std::get<std::int64_t>(item)); });
	return numbers;
}

signalling::Head headOf(std::vector<Value> const &values) {
	signalling::Head head;
	head.kind = static_cast<signalling::SignalKind>(wholeOf(values[kindAt]));
	auto const place{values[placeAt].present ? Lowered(textOf(values[placeAt])) : std::string{}};
	head.entry = place == "entry";
	head.exit = place == "exit";
	if (values[lampsAt].present)
		head.lamps = Lowered(textOf(values[lampsAt]));
	if (values[stripesAt].present)
		head.stripes = Lowered(textOf(values[stripesAt]));
	if (values[armsAt].present)
		head.arms = wholeOf(values[armsAt]);
	for (auto const index : wholesOf(values[traitListAt])) {
		auto const &trait{traits[static_cast<std::size_t>(index)]};
		head.*trait.member = trait.value;
	}
	head.speedIndicators = wholesOf(values[speedsAt]);
	if (values[speedPlateAt].present)
		head.speedPlate = wholeOf(values[speedPlateAt]);
	return head;
}

signalling::AspectOverrides overridesOf(Value const &value) {
	signalling::AspectOverrides result;
	for (auto const &group : value.groups) {
		auto const &aspect{textOf(group[0])};
		auto &own{result[Lowered(aspect) == dark_word ? std::string{} : aspect]};
		if (group[1].present)
			own.cell = signalling::SignalCell{textOf(group[1]), realOf(group[2]), realOf(group[3])};
		own.lights = wholesOf(group[4]);
	}
	return result;
}

PlacedSignal signalOf(Record const &record) {
	auto const &values{record.values};
	PlacedSignal signal;
	signal.position = {realOf(values[xAt]), realOf(values[yAt]), realOf(values[zAt])};
	signal.heading = realOf(values[headingAt]);
	if (values[systemAt].present)
		signal.system = Lowered(textOf(values[systemAt]));
	auto &definition{signal.definition};
	definition.name = Lowered(textOf(values[nameAt]));
	definition.head = headOf(values);
	if (values[distanceAt].present)
		definition.distance = realOf(values[distanceAt]);
	if (values[refersToAt].present)
		definition.refersTo = Lowered(textOf(values[refersToAt]));
	for (auto const &told : values[tellsAt].items)
		signal.tells.push_back(Lowered(std::get<std::string>(told)));
	for (auto const &group : values[modelsAt].groups)
		signal.models.emplace_back(static_cast<SignalPart>(wholeOf(group[0])), Lowered(textOf(group[1])));
	definition.overrides = overridesOf(values[overridesAt]);
	signal.record = record;
	return signal;
}

} // namespace

world_source_record::Type const &SignalType() {
	// the layout 2 has place and tells, and place in place of the traits entry, exit and exittoblock, so the numbers of the others moved.
	// no release has the layout 1
	static auto const type{[] {
		world_source_record::Type made{signal_tag, 2, "signal", "node", "signal", signal_forms, &readSignal, &signalWords, nullptr, &signalConsistent};
		made.oldest = 2;
		return made;
	}()};
	return type;
}

std::string ReadSignal(cParser &parser, std::string_view const name, PlacedSignal &signal) {
	// the ranges of its header are the node's, not the signal's
	std::vector<std::string> words{"node", "-1", "0", std::string{name}, "signal"};
	auto ended{false};
	while (false == ended) {
		auto word{parser.getToken<std::string>(false)};
		if (word.empty())
			return "it isn't closed with \"endsignal\"";
		ended = Lowered(word) == "endsignal";
		words.push_back(std::move(word));
	}
	Record record;
	record.type = signal_tag;
	std::vector<std::size_t> dropped;
	if (auto fault{readSignal(words, record, dropped)}; false == fault.empty())
		return fault;
	if (auto fault{world_source_record::CheckFields(record)}; false == fault.empty())
		return fault;
	auto read{signalOf(record)};
	if (signalling::Find(read.system) == nullptr)
		return std::format("an unknown signalling system \"{}\"", read.system);
	if (auto const &place{read.record.values[placeAt]}; place.present) {
		// a parameter left out where a template is placed reads as none. in the definition of a prefab a number stands for the parameter
		if (auto const word{Lowered(textOf(place))};
		    word != "none" && word != "entry" && word != "exit" && false == world_source_record::SlotOfWord(word).has_value())
			return std::format("an unknown place \"{}\", neither entry nor exit", textOf(place));
	}
	signal = std::move(read);
	return {};
}

std::string SignalStatement(PlacedSignal const &signal) {
	auto record{signal.record};
	record.values[xAt] = RealValue(signal.position.x);
	record.values[yAt] = RealValue(signal.position.y);
	record.values[zAt] = RealValue(signal.position.z);
	record.values[headingAt] = RealValue(signal.heading);
	return world_source_record::Statement(record);
}

} // namespace world_source_signal
