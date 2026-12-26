/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcetracks.h"

#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace world_source_tracks {

namespace {

using world_source_record::AbsentValue;
using world_source_record::Choosing;
using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Grouping;
using world_source_record::Group;
using world_source_record::Listed;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::TextValue;
using world_source_record::Value;
using world_source_record::WholeValue;

// a number of a template put together of a parameter and words (-(p6), read into a record as - and its sentinel): its text of
// parameters, read from its text once it is put in; none for any other word (a sentinel alone is the number it is, made a slot of a
// definition as the other numbers are)
std::optional<Scalar> numberText(std::string_view const word) {
	if (auto slot{world_source_record::SlotOfWord(word)}; slot.has_value() && std::holds_alternative<world_source_record::TextTemplate>(*slot))
		return slot;
	return std::nullopt;
}

Value real(std::string_view const word) {
	if (auto slot{numberText(word)}; slot.has_value())
		return Value{true, {std::move(*slot)}, {}, {}};
	return world_source_record::RealValue(world_source_record::ReadReal(word));
}
Value integer(std::string_view const word) {
	if (auto slot{numberText(word)}; slot.has_value())
		return Value{true, {std::move(*slot)}, {}, {}};
	return world_source_record::WholeValue(world_source_record::ReadInteger(word));
}
Value groupOf(Group group) {
	return Value{true, {}, {std::move(group)}, {}};
}
// a value of the word as the field holds it
Value valueOf(Field const &field, std::string const &word) {
	if (field.kind == FieldKind::real)
		return real(word);
	if (field.kind == FieldKind::integer)
		return integer(word);
	return TextValue(word);
}

std::string const missing{"a value is missing"};

// whether the word has a parameter of a prefab in it, (pN), which the include of a template puts a word in place of, or its sentinel,
// as the definitions of the prefabs are read into records (world_source_record::SentinelWord())
bool holdsParameter(std::string_view const word) {
	for (auto at{word.find("(p")}; at != std::string_view::npos; at = word.find("(p", at + 1)) {
		auto end{at + 2};
		while (end < word.size() && word[end] >= '0' && word[end] <= '9')
			++end;
		if (end > at + 2 && end < word.size() && word[end] == ')')
			return true;
	}
	return world_source_record::SlotOfWord(word).has_value();
}

// the reason a statement of a template stays text where a parameter stands for whether it is visible (vis), which its record holds as a
// flag: the parameter would be lost
std::string const visibleParameter{"a parameter of a prefab where the game reads whether it is visible, which its record holds as a flag"};

// a statement of a template whose word with a parameter the game would pass over as it stands: its record would leave the parameter out,
// though the word put in its place may be one the game reads
std::string droppedParameter(std::vector<std::string> const &words, std::vector<std::size_t> const &dropped) {
	if (std::ranges::any_of(dropped, [&words](std::size_t const place) { return holdsParameter(words[place]); }))
		return "a parameter of a prefab where the game reads no value as it stands";
	return {};
}

// the words of a statement as a reader takes them, up to its end word, which isn't one of them
class Words {
public:
	Words(std::vector<std::string> const &words, std::size_t const first, std::vector<std::size_t> &dropped) : m_words{words}, m_at{first}, m_dropped{dropped} {}
	bool More() const { return m_at + 1 < m_words.size(); }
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

// the values of the fields of a group, a word each, in their order; false where a word is missing
bool readGroup(Words &words, std::span<Field const> const fields, Group &group) {
	std::string word;
	for (auto const &member : fields) {
		if (false == words.Take(word))
			return false;
		group.push_back(valueOf(member, word));
	}
	return true;
}

std::string wordOf(Value const &value) {
	return world_source_record::Word(value.items.front());
}

void groupWords(Group const &group, std::vector<std::string> &words) {
	for (auto const &value : group)
		words.push_back(wordOf(value));
}

// the index of the word among the choices (as the game compares it, in lower case), or none
std::optional<std::int64_t> choiceOf(std::span<std::string_view const> const choices, std::string const &word) {
	auto const lower{world_source_record::Lowered(word)};
	auto const found{std::ranges::find(choices, lower)};
	if (found == choices.end())
		return std::nullopt;
	return static_cast<std::int64_t>(found - choices.begin());
}

std::string_view choiceWord(std::span<std::string_view const> const choices, Value const &value) {
	return choices[static_cast<std::size_t>(std::get<std::int64_t>(value.items.front()))];
}

// the header of a node: the ranges and the name
constexpr auto range_max{Measured(MakeField("range max", FieldKind::real, "the distance it is seen from at most; -1 for any"), "m")};
constexpr auto range_min{Measured(MakeField("range min", FieldKind::real, "the distance it is seen from at least"), "m")};

// ------------------------------------------------------------------------------------------------------------------------------------
// the tracks

constexpr std::array<std::string_view, 8> kind_words{"normal", "switch", "turn", "table", "road", "cross", "river", "tributary"};
constexpr std::array<std::string_view, 7> environment_words{"flat", "mountains", "mountain", "canyon", "tunnel", "bridge", "bank"};

constexpr std::array path_members{
    Measured(MakeField("start x", FieldKind::real, "the start of the path"), "m"),
    Measured(MakeField("start y", FieldKind::real, "the start of the path, its height"), "m"),
    Measured(MakeField("start z", FieldKind::real, "the start of the path"), "m"),
    Measured(MakeField("roll at start", FieldKind::real, "the cant at the start"), "deg"),
    Measured(MakeField("control 1 x", FieldKind::real, "the control vector at the start, from the start; both vectors zero for a straight"), "m"),
    Measured(MakeField("control 1 y", FieldKind::real, "the control vector at the start"), "m"),
    Measured(MakeField("control 1 z", FieldKind::real, "the control vector at the start"), "m"),
    Measured(MakeField("control 2 x", FieldKind::real, "the control vector at the end, from the end"), "m"),
    Measured(MakeField("control 2 y", FieldKind::real, "the control vector at the end"), "m"),
    Measured(MakeField("control 2 z", FieldKind::real, "the control vector at the end"), "m"),
    Measured(MakeField("end x", FieldKind::real, "the end of the path"), "m"),
    Measured(MakeField("end y", FieldKind::real, "the end of the path, its height"), "m"),
    Measured(MakeField("end z", FieldKind::real, "the end of the path"), "m"),
    Measured(MakeField("roll at end", FieldKind::real, "the cant at the end"), "deg"),
    Measured(MakeField("radius", FieldKind::real, "the radius of a curve, which sets how finely it is divided; 0 for a straight"), "m")};
constexpr auto first_path{Grouping("path", path_members, "the path vehicles run along: of a switch the straight one, of a crossing the first road")};
constexpr auto second_path{Grouping("path 2", path_members, "of a switch the diverging path, of a crossing the second road, of a tributary the path kept to be written back")};

constexpr std::array visual_members{
    MakeField("rail material", FieldKind::text, "the material of the rails, of a road its surface; none for none"),
    Measured(MakeField("texture length", FieldKind::real, "how long a stretch the texture covers"), "m"),
    MakeField("bed material", FieldKind::text, "the material of the bed (the ballast, the sides of a road); none for none"),
    Measured(MakeField("bed height", FieldKind::real, "the height of the bed below the path"), "m"),
    Measured(MakeField("bed width", FieldKind::real, "the width of the side of the bed"), "m"),
    Measured(MakeField("bed slope", FieldKind::real, "the width of the slope of the bed"), "m")};
constexpr auto visual{Optional(Grouping("visible", visual_members, "the look of a visible track (vis); none for an invisible one (unvis)"))};

// the attributes after the paths, in their order, and the members of the group of an attribute each takes, by their indices (as
// hexadecimal digits) in attribute_members. frogs is obsolete, but stays: the packages made so far have it, and the records keep an
// attribute as its place in this list
constexpr std::array<std::string_view, 33> attribute_words{
    "event0",      "event1",      "event2",    "eventall0", "eventall1",    "eventall2",    "velocity",    "velocitystraight", "isolated",
    "angle1",      "angle2",      "fouling1",  "fouling2",  "overhead",     "vradius",      "trackbed",    "railprofile",      "frogs",
    "movablenose", "blades",      "timbermodel", "blendrails", "blendballast", "blend",       "uneven",      "buckle",           "cwr",
    "bufferstop1", "bufferstop2", "friction",  "sleepermodel", "pieces1",    "pieces2"};
constexpr std::array<std::string_view, 33> attribute_takes{
    "1", "1", "1", "1", "1", "1", "9", "9", "2",  "9",  "9",  "5",  "5",  "9", "9", "5", "4",       "",  "",
    "9a", "67", "89", "89", "89", "5", "5", "5", "5", "5", "3", "967bcde", "f", "f"};
constexpr std::array attribute_members{
    Choosing("attribute", attribute_words, "what the attribute is"),
    Optional(Naming("event", "event", "of event0, event1, event2 (run by a vehicle passing the track: any, going towards its end 1, its end 2) and eventall0, 1, 2 (by every vehicle)")),
    Optional(Naming("circuit", "isolated circuit", "of isolated: the isolated circuit the track is part of")),
    Optional(Naming("cell", "memory cell", "of friction: the memory cell holding the changes of the friction")),
    Optional(Naming("profile", "rail profile", "of railprofile: the profile of the rails (models/tory/railprofile_<name>)")),
    Optional(MakeField("word", FieldKind::text, "of fouling1, fouling2: the model; trackbed: the texture of the bed of a switch; uneven, buckle, cwr, bufferstop1, bufferstop2: their values")),
    Optional(MakeField("model", FieldKind::text, "of timbermodel and sleepermodel: the model")),
    Optional(MakeField("skin", FieldKind::text, "of timbermodel and sleepermodel: the skin; none for the textures of the model")),
    Optional(MakeField("end", FieldKind::integer, "of blendrails, blendballast, blend: the end of the track, 1, 2 or 3 (the end 4 of a switch); the game passes over another with an error in the log")),
    Optional(MakeField("value", FieldKind::real, "of velocity, velocitystraight (km/h), angle1, angle2, overhead, vradius: the value; blades: the heel; blend: the length; sleepermodel: the frequency")),
    Optional(MakeField("value 2", FieldKind::real, "of blades: the throw")),
    Optional(Measured(MakeField("offset x", FieldKind::real, "of sleepermodel: the offset of the sleepers across the track"), "m")),
    Optional(Measured(MakeField("offset y", FieldKind::real, "of sleepermodel: the offset along the track"), "m")),
    Optional(Measured(MakeField("offset z", FieldKind::real, "of sleepermodel: the offset up"), "m")),
    Optional(Measured(MakeField("ballast z", FieldKind::real, "of sleepermodel: the shift of the ballast up"), "m")),
    Optional(Listed(Grouping("pieces", path_members, "of pieces1, pieces2: the consecutive parts of the path 1 or 2")))};
constexpr auto attributes{Listed(Grouping("attributes", attribute_members, "the attributes after the paths, in their order"))};

constexpr auto track_name{MakeField("name", FieldKind::text, "the name of the track; none for none")};
constexpr auto track_length{Measured(MakeField("length", FieldKind::real, "the length as written; the game takes the one of the path"), "m")};
constexpr auto track_width{Measured(MakeField("width", FieldKind::real, "the gauge of a track, the width of a road"), "m")};
constexpr auto track_friction{MakeField("friction", FieldKind::real, "the friction of the wheels on it")};
constexpr auto track_sound{Measured(MakeField("sound distance", FieldKind::real, "the distance between the joints of the rails; -1 for none"), "m")};
constexpr auto track_quality{MakeField("quality", FieldKind::integer, "the quality of the track")};
constexpr auto track_damage{MakeField("damage", FieldKind::integer, "the damage flags: 128 derails")};
constexpr auto track_environment{Choosing("environment", environment_words, "what is around the track, for its sounds")};

constexpr std::array one_path{range_max,     range_min,     track_name,  track_length, track_width, track_friction, track_sound,
                              track_quality, track_damage,  track_environment, visual, first_path, attributes};
constexpr std::array two_paths{range_max,     range_min,    track_name,        track_length, track_width, track_friction, track_sound,
                               track_quality, track_damage, track_environment, visual,       first_path,  second_path, attributes};
constexpr std::array track_forms{Form{"normal", one_path}, Form{"switch", two_paths}, Form{"turn", one_path},  Form{"table", one_path},
                                 Form{"road", one_path},   Form{"cross", two_paths},  Form{"river", one_path}, Form{"tributary", two_paths}};

// the index of the visible field, of the first path and the place of the word vis among the words of the statement
constexpr std::size_t visual_field{10};
constexpr std::size_t path_field{11};
constexpr std::size_t visible_place{13};

int hexDigit(char const digit) {
	return digit <= '9' ? digit - '0' : digit - 'a' + 10;
}

// the values of an attribute, as the game reads them
std::string readAttribute(Words &words, std::size_t const attribute, Group &group) {
	std::string word;
	for (auto const digit : attribute_takes[attribute]) {
		auto const member{static_cast<std::size_t>(hexDigit(digit))};
		if (auto const &field{attribute_members[member]}; field.kind != FieldKind::group) {
			if (false == words.Take(word))
				return missing;
			group[member] = valueOf(field, word);
			continue;
		}
		// the pieces: their count, then the paths
		if (false == words.Take(word))
			return missing;
		auto const count{world_source_record::ReadInteger(word)};
		if (count < 0 || world_source_record::Word(count) != word)
			return "a count of pieces which isn't a plain whole number";
		Value pieces{true, {}, {}};
		for (std::int64_t piece = 0; piece < count; ++piece) {
			if (false == readGroup(words, path_members, pieces.groups.emplace_back()))
				return missing;
		}
		group[member] = std::move(pieces);
	}
	return {};
}

std::string readTrack(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 15 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "track"
	    || world_source_record::Lowered(words.back()) != "endtrack")
		return "not a track";
	auto const kind{choiceOf(kind_words, words[5])};
	if (false == kind.has_value())
		return "a track of a kind the game doesn't know";
	record.form = static_cast<std::uint32_t>(*kind);
	auto const &fields{track_forms[record.form].fields};
	auto &values{record.values};
	values = {real(words[1]), real(words[2]), TextValue(words[3])};
	Words reader{words, 6, dropped};
	std::string word;
	for (auto const index : {3, 4, 5, 6, 7, 8}) {
		if (false == reader.Take(word))
			return missing;
		values.push_back(valueOf(fields[static_cast<std::size_t>(index)], word));
	}
	if (false == reader.Take(word))
		return missing;
	auto const environment{choiceOf(environment_words, word)};
	if (false == environment.has_value())
		return "an environment the game doesn't know";
	values.push_back(WholeValue(*environment));
	if (false == reader.Take(word))
		return missing;
	if (holdsParameter(word))
		return visibleParameter;
	if (world_source_record::Lowered(word) == "vis") {
		Group look;
		if (false == readGroup(reader, visual_members, look))
			return missing;
		values.push_back(groupOf(std::move(look)));
	}
	else
		values.push_back(AbsentValue());
	for (auto path = path_field; path + 1 < fields.size(); ++path) {
		Group points;
		if (false == readGroup(reader, path_members, points))
			return missing;
		values.push_back(groupOf(std::move(points)));
	}
	Value found{true, {}, {}};
	while (reader.More()) {
		auto const attribute{choiceOf(attribute_words, reader.Peek())};
		if (false == attribute.has_value()) {
			// the game passes over it with an error in the log
			reader.Drop();
			continue;
		}
		reader.Take(word);
		Group group(attribute_members.size(), AbsentValue());
		group[0] = WholeValue(*attribute);
		if (auto failure{readAttribute(reader, static_cast<std::size_t>(*attribute), group)}; false == failure.empty())
			return failure;
		found.groups.push_back(std::move(group));
	}
	values.push_back(std::move(found));
	return droppedParameter(words, dropped);
}

// the words of a list of pieces, their number first
void pieceWords(std::vector<Group> const &pieces, std::vector<std::string> &words) {
	words.push_back(world_source_record::Word(static_cast<std::int64_t>(pieces.size())));
	for (auto const &piece : pieces)
		groupWords(piece, words);
}

std::vector<std::string> trackWords(Record const &record) {
	auto const &values{record.values};
	auto const &fields{track_forms[record.form].fields};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "track", std::string{kind_words[record.form]}};
	for (std::size_t index = 3; index < 9; ++index)
		words.push_back(wordOf(values[index]));
	words.emplace_back(choiceWord(environment_words, values[9]));
	if (values[visual_field].present) {
		words.emplace_back("vis");
		groupWords(values[visual_field].groups.front(), words);
	}
	else
		words.emplace_back("unvis");
	for (auto path = path_field; path + 1 < fields.size(); ++path)
		groupWords(values[path].groups.front(), words);
	for (auto const &group : values.back().groups) {
		auto const attribute{static_cast<std::size_t>(std::get<std::int64_t>(group[0].items.front()))};
		words.emplace_back(attribute_words[attribute]);
		for (auto const digit : attribute_takes[attribute]) {
			auto const member{static_cast<std::size_t>(hexDigit(digit))};
			auto const &value{group[member]};
			if (attribute_members[member].kind == FieldKind::group) {
				pieceWords(value.groups, words);
				continue;
			}
			words.push_back(value.present ? wordOf(value) : std::string{"none"});
		}
	}
	words.emplace_back("endtrack");
	return words;
}

// the values the entries of a list take (the attributes of a track, the entries of a span), each present: the statement written of an
// entry without one would have its reader read the next word (endtrack as a number, none as a name). Takes: the members each entry
// takes, as hexadecimal digits, by the index of its choice; Optional: an entry which may go without its members (noy), or none
std::string entriesConsistent(Value const &entries, std::span<std::string_view const> const takes, std::span<std::string_view const> const names,
                              std::optional<std::size_t> const optional) {
	for (auto const &group : entries.groups) {
		auto const entry{static_cast<std::size_t>(std::get<std::int64_t>(group[0].items.front()))};
		if (entry == optional)
			continue;
		auto const lacking{[&group](char const digit) { return false == group[static_cast<std::size_t>(hexDigit(digit))].present; }};
		if (std::ranges::any_of(takes[entry], lacking))
			return std::format("{} without a value it takes", names[entry]);
	}
	return {};
}

// a track is visible where its word is vis, invisible whatever else it is but a parameter of a prefab, which may be put vis in its place
std::string visibleCanonical(std::size_t const place, std::size_t const visible, std::string_view const word) {
	if (place == visible && false == holdsParameter(word))
		return word == "vis" ? "vis" : "unvis";
	return std::string{word};
}

// a word the game reads as a number in a way of its own (a stream, which reads "undefined" as 0), or a number with an exponent
// (-7.62939e-005, which the record writes in its fixed form, read as a whole number otherwise), at a place where the record holds the
// number the game reads of it: that number, as the record writes it
std::string numberCanonical(std::vector<std::string> (*const words)(Record const &), Record const &record, std::size_t const place, std::string_view const word) {
	// a number of a template put together of a parameter and words, as its record writes it: (pN) in place of the sentinel
	if (auto const slot{numberText(word)}; slot.has_value())
		return world_source_record::Word(*slot);
	double value{0.};
	// a parameter of a prefab stands for the number put in its place, not for the 0 the game reads of it as it stands
	if ((world_source_record::PlainNumber(word, value) && word.find_first_of("eE") == std::string_view::npos) || holdsParameter(word))
		return std::string{word};
	auto const made{words(record)};
	if (place >= made.size() || false == world_source_record::PlainNumber(made[place], value) || world_source_record::ReadReal(word) != value)
		return std::string{word};
	return made[place];
}

std::string trackConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), attribute_takes, attribute_words, std::nullopt);
}

std::string trackCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&trackWords, record, place, visibleCanonical(place, visible_place, word));
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the spans of the catenary

constexpr std::array point_members{Measured(MakeField("x", FieldKind::real, "across"), "m"), Measured(MakeField("y", FieldKind::real, "up"), "m"),
                                   Measured(MakeField("z", FieldKind::real, "along"), "m")};

constexpr std::array<std::string_view, 8> tail_words{"parallel", "type", "rope2", "tension", "spread", "pull", "noy", "gap"};
constexpr std::array<std::string_view, 2> end_words{"start", "end"};
constexpr std::array<std::string_view, 2> wire_words{"contact", "messenger"};
// the entry noy, which takes its end only where it is written
constexpr std::int64_t no_y{6};
constexpr std::array tail_members{
    Choosing("entry", tail_words, "what the entry is"),
    Optional(Naming("span", "traction", "of parallel: the span a pantograph may pass onto")),
    Optional(MakeField("symbol", FieldKind::text, "of type: the symbol of the type of the catenary, as YwsC120-2C")),
    Optional(Choosing("end", end_words, "of rope2, spread, noy: the end of the span; noy without it where it isn't written")),
    Optional(Choosing("wire", wire_words, "of gap: the contact wires or the messenger")),
    Optional(MakeField("value 1", FieldKind::real, "of tension: of the messenger (daN); spread: the spread (m); pull: from; gap: from (m)")),
    Optional(MakeField("value 2", FieldKind::real, "of tension: of the contact wires (daN); pull: the whole; gap: to (m)")),
    Optional(Measured(MakeField("x", FieldKind::real, "of rope2: the end of the second messenger"), "m")),
    Optional(Measured(MakeField("y", FieldKind::real, "of rope2: the end of the second messenger"), "m")),
    Optional(Measured(MakeField("z", FieldKind::real, "of rope2: the end of the second messenger"), "m"))};
constexpr std::array<std::string_view, 8> tail_takes{"1", "2", "3789", "56", "35", "56", "3", "456"};

constexpr std::array traction_fields{
    range_max,
    range_min,
    MakeField("name", FieldKind::text, "the name of the span; none for none"),
    Naming("power supply", "power source", "the power source feeding the span"),
    Measured(MakeField("voltage", FieldKind::real, "the nominal voltage"), "V"),
    Measured(MakeField("current", FieldKind::real, "the largest current"), "A"),
    Measured(MakeField("resistivity", FieldKind::real, "the resistance of the wires; 0.01 for the usual 0.075"), "ohm/km"),
    MakeField("material", FieldKind::text, "the material of the wires: none, al (aluminium), any other copper"),
    MakeField("wire thickness", FieldKind::real, "the thickness of the wires as drawn"),
    MakeField("damage", FieldKind::integer, "the damage flags: 1 tarnished, 2 passing, 4 black, 128 broken"),
    Grouping("contact start", point_members, "the start of the contact wire"),
    Grouping("contact end", point_members, "the end of the contact wire"),
    Grouping("messenger start", point_members, "the start of the messenger"),
    Grouping("messenger end", point_members, "the end of the messenger"),
    Measured(MakeField("min height", FieldKind::real, "how far the messenger hangs down in the middle, less the difference of the heights"), "m"),
    Measured(MakeField("segment length", FieldKind::real, "the length of the parts the wires are drawn in, by the droppers; 0 for none"), "m"),
    MakeField("wires", FieldKind::integer, "the number of the wires: 1 to 4"),
    Measured(MakeField("wire offset", FieldKind::real, "the offset of the second contact wire"), "m"),
    MakeField("visible", FieldKind::flag, "whether the span is drawn (vis)"),
    Listed(Grouping("entries", tail_members, "the entries after vis, in their order"))};
constexpr std::array traction_forms{Form{"traction", traction_fields}};
constexpr std::size_t traction_visible_place{28};

std::string readTailEntry(Words &words, std::int64_t const entry, Group &group) {
	std::string word;
	if (entry == no_y) {
		// without start or end the word after it is read as the next entry
		if (false == words.More())
			return {};
		if (auto const end{choiceOf(end_words, words.Peek())}; end.has_value()) {
			static_cast<void>(words.Take(word));
			group[3] = WholeValue(*end);
		}
		return {};
	}
	for (auto const digit : tail_takes[static_cast<std::size_t>(entry)]) {
		auto const member{static_cast<std::size_t>(hexDigit(digit))};
		auto const &field{tail_members[member]};
		if (false == words.Take(word))
			return missing;
		if (field.kind != FieldKind::choice) {
			group[member] = valueOf(field, word);
			continue;
		}
		auto const choice{choiceOf(field.choices, word)};
		if (false == choice.has_value())
			return std::format("an entry {} of a word the game reads as another one", tail_words[static_cast<std::size_t>(entry)]);
		group[member] = WholeValue(*choice);
	}
	return {};
}

std::string readTraction(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 30 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "traction"
	    || world_source_record::Lowered(words.back()) != "endtraction")
		return "not a span of the catenary";
	record.form = 0;
	auto &values{record.values};
	values = {real(words[1]), real(words[2]), TextValue(words[3])};
	std::size_t at{5};
	for (std::size_t index = 3; index < 10; ++index)
		values.push_back(valueOf(traction_fields[index], words[at++]));
	for (std::size_t point = 0; point < 4; ++point) {
		values.push_back(groupOf(Group{real(words[at]), real(words[at + 1]), real(words[at + 2])}));
		at += 3;
	}
	for (std::size_t index = 14; index < 18; ++index)
		values.push_back(valueOf(traction_fields[index], words[at++]));
	if (holdsParameter(words[at]))
		return visibleParameter;
	values.push_back(WholeValue(world_source_record::Lowered(words[at++]) == "vis" ? 1 : 0));
	Words reader{words, at, dropped};
	Value entries{true, {}, {}};
	std::string word;
	while (reader.More()) {
		auto const entry{choiceOf(tail_words, reader.Peek())};
		if (false == entry.has_value()) {
			// the game passes over it
			reader.Drop();
			continue;
		}
		reader.Take(word);
		Group group(tail_members.size(), AbsentValue());
		group[0] = WholeValue(*entry);
		if (auto failure{readTailEntry(reader, *entry, group)}; false == failure.empty())
			return failure;
		entries.groups.push_back(std::move(group));
	}
	values.push_back(std::move(entries));
	return droppedParameter(words, dropped);
}

std::vector<std::string> tractionWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "traction"};
	for (std::size_t index = 3; index < 10; ++index)
		words.push_back(wordOf(values[index]));
	for (std::size_t point = 10; point < 14; ++point)
		groupWords(values[point].groups.front(), words);
	for (std::size_t index = 14; index < 18; ++index)
		words.push_back(wordOf(values[index]));
	words.emplace_back(std::get<std::int64_t>(values[18].items.front()) != 0 ? "vis" : "unvis");
	for (auto const &group : values.back().groups) {
		auto const entry{std::get<std::int64_t>(group[0].items.front())};
		words.emplace_back(tail_words[static_cast<std::size_t>(entry)]);
		for (auto const digit : tail_takes[static_cast<std::size_t>(entry)]) {
			auto const member{static_cast<std::size_t>(hexDigit(digit))};
			auto const &value{group[member]};
			if (false == value.present)
				continue;
			auto const &field{tail_members[member]};
			words.push_back(field.kind == FieldKind::choice ? std::string{choiceWord(field.choices, value)} : wordOf(value));
		}
	}
	words.emplace_back("endtraction");
	return words;
}

std::string tractionConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), tail_takes, tail_words, static_cast<std::size_t>(no_y));
}

std::string tractionCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&tractionWords, record, place, visibleCanonical(place, traction_visible_place, word));
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the power sources of the catenary

constexpr std::array<std::string_view, 2> mode_words{"recuperation", "section"};
constexpr std::array power_fields{
    range_max,
    range_min,
    MakeField("name", FieldKind::text, "the name of the power source, which the spans name"),
    Measured(MakeField("x", FieldKind::real, "where the source is"), "m"),
    Measured(MakeField("y", FieldKind::real, "where the source is"), "m"),
    Measured(MakeField("z", FieldKind::real, "where the source is"), "m"),
    Measured(MakeField("voltage", FieldKind::real, "the nominal voltage"), "V"),
    Measured(MakeField("frequency", FieldKind::real, "the frequency of the voltage; 0 for direct current"), "Hz"),
    Measured(MakeField("internal resistance", FieldKind::real, "the internal resistance; under 0.1 taken as 0.2"), "ohm"),
    Measured(MakeField("max current", FieldKind::real, "the current which sets off the fuse"), "A"),
    Measured(MakeField("fast fuse time", FieldKind::real, "how long the fast fuse stays off"), "s"),
    MakeField("fast fuse repetitions", FieldKind::integer, "how many times the fast fuse goes off before the slow one does"),
    Measured(MakeField("slow fuse time", FieldKind::real, "how long the slow fuse stays off"), "s"),
    Optional(Choosing("mode", mode_words, "recuperation: it takes the energy of braking back; section: a section insulator, not a source; none for a plain source"))};
constexpr std::array power_forms{Form{"tractionpowersource", power_fields}};

std::string readPower(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 16 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "tractionpowersource"
	    || world_source_record::Lowered(words.back()) != "end")
		return "not a power source";
	record.form = 0;
	auto &values{record.values};
	values = {real(words[1]), real(words[2]), TextValue(words[3])};
	for (std::size_t index = 3; index < 13; ++index)
		values.push_back(valueOf(power_fields[index], words[index + 2]));
	values.push_back(AbsentValue());
	// the word after the numbers, which the game reads as the mode, and those it passes over up to the end
	for (std::size_t place = 15; place + 1 < words.size(); ++place) {
		if (auto const mode{choiceOf(mode_words, words[place])}; place == 15 && mode.has_value())
			values.back() = WholeValue(*mode);
		else
			dropped.push_back(place);
	}
	return droppedParameter(words, dropped);
}

std::vector<std::string> powerWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "tractionpowersource"};
	for (std::size_t index = 3; index < 13; ++index)
		words.push_back(wordOf(values[index]));
	if (values[13].present)
		words.emplace_back(choiceWord(mode_words, values[13]));
	words.emplace_back("end");
	return words;
}

std::string powerCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&powerWords, record, place, word);
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the profiles of the rails

constexpr std::array profile_point{Measured(MakeField("x", FieldKind::real, "across the rail, from its inner edge outwards"), "m"),
                                   Measured(MakeField("y", FieldKind::real, "up, from the top of the head; the foot is below it"), "m"),
                                   MakeField("normal x", FieldKind::real, "the normal of the outline there, across"),
                                   MakeField("normal y", FieldKind::real, "the normal of the outline there, up"),
                                   MakeField("u", FieldKind::real, "the coordinate of the texture along the outline, 0 to 1")};
constexpr std::array profile_fields{
    Grouping("points", profile_point, "the outline of the rail, then the one of the blade of a switch, as many points as the rail has", FieldKind::vertices)};
constexpr std::array profile_forms{Form{"railprofile", profile_fields}};

std::string readProfile(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() % profile_point.size() != 0)
		return "not five numbers a point";
	record.form = 0;
	Value points{true, {}, {}, {}};
	for (auto const &word : words)
		points.numbers.push_back(world_source_record::ReadReal(word));
	record.values = {std::move(points)};
	return {};
}

std::vector<std::string> profileWords(Record const &record) {
	std::vector<std::string> words;
	for (auto const number : record.values.front().numbers)
		words.push_back(world_source_record::Word(number));
	return words;
}

} // namespace

std::optional<world_source_record::MemberUse> MemberUse(Field const &group, Group const &values, std::size_t const member) {
	using enum world_source_record::MemberUse;
	auto const attribute{group.members == attribute_members.data()};
	if ((false == attribute && group.members != tail_members.data()) || member == 0 || values.empty() || values.front().items.empty())
		return std::nullopt;
	auto const *const chosen{std::get_if<std::int64_t>(&values.front().items.front())};
	if (auto const count{attribute ? attribute_takes.size() : tail_takes.size()};
	    chosen == nullptr || *chosen < 0 || static_cast<std::size_t>(*chosen) >= count)
		return std::nullopt;
	if (auto const takes{attribute ? attribute_takes[static_cast<std::size_t>(*chosen)] : tail_takes[static_cast<std::size_t>(*chosen)]};
	    std::ranges::none_of(takes, [member](char const digit) { return static_cast<std::size_t>(hexDigit(digit)) == member; }))
		return unused;
	// the end of an entry noy may be left out
	return false == attribute && *chosen == no_y ? optional : needed;
}

world_source_record::Type const &TrackType() {
	static world_source_record::Type const type{track_tag, 1, "track", "node", "track", track_forms, &readTrack, &trackWords, &trackCanonical, &trackConsistent};
	return type;
}

world_source_record::Type const &TractionType() {
	static world_source_record::Type const type{traction_tag, 1, "traction", "node", "traction", traction_forms, &readTraction, &tractionWords, &tractionCanonical, &tractionConsistent};
	return type;
}

world_source_record::Type const &PowerSourceType() {
	static world_source_record::Type const type{power_source_tag, 1, "power source", "node", "tractionpowersource", power_forms, &readPower, &powerWords, &powerCanonical};
	return type;
}

world_source_record::Type const &RailProfileType() {
	static world_source_record::Type const type{rail_profile_tag, 1, "rail profile", {}, {}, profile_forms, &readProfile, &profileWords, nullptr};
	return type;
}

} // namespace world_source_tracks
