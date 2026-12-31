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
#include "utilities/functionref.h"

#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "world/NodeEntries.h"
#include "world/SweepReading.h"
#include "world/powerline_line.h"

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

// how deep the track has sunk into the ground (sunken), its values one word of the statement, the last one before its end
constexpr std::array sunken_members{
    MakeField("between", FieldKind::real, "between the rails: 0 not at all, 1 up to the top of the rails, up to 1.3 over them"),
    Optional(MakeField("left", FieldKind::real, "outside the left rail; as between the rails where it's left out")),
    Optional(MakeField("right", FieldKind::real, "outside the right rail; as between the rails where it's left out")),
    Optional(MakeField("patches", FieldKind::real, "how much the depth changes along the track, 0 to 1")),
    Optional(MakeField("rough", FieldKind::real, "how uneven the ground is, 0 to 1; 1 where it's left out"))};
// the words of the look, and after them what came in later, which isn't among them in the statement
constexpr std::size_t visual_words{6};
constexpr std::array visual_members{
    MakeField("rail material", FieldKind::text, "the material of the rails, of a road its surface; none for none"),
    Measured(MakeField("texture length", FieldKind::real, "how long a stretch the texture covers"), "m"),
    MakeField("bed material", FieldKind::text, "the material of the bed (the ballast, the sides of a road); none for none"),
    Measured(MakeField("bed height", FieldKind::real, "the height of the bed below the path"), "m"),
    Measured(MakeField("bed width", FieldKind::real, "the width of the side of the bed"), "m"),
    Measured(MakeField("bed slope", FieldKind::real, "the width of the slope of the bed"), "m"),
    Since(Grouping("sunken", sunken_members, "how deep the track has sunk into the ground; none for not at all"), 2)};
constexpr auto visual{Optional(Grouping("visible", visual_members, "the look of a visible track (vis); none for an invisible one (unvis)"))};

// the attributes after the paths, in their order, and the members of the group of an attribute each takes, by their indices (as
// hexadecimal digits) in attribute_members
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

// the values of sunken: numbers with ';' between them, one, three, four or five
std::string readSunken(std::string const &word, Value &sunken) {
	if (holdsParameter(word) && word.find(';') != std::string::npos)
		return "a parameter of a prefab among the values of sunken";
	Group group;
	for (auto const part : word | std::views::split(';')) {
		std::string const number{part.begin(), part.end()};
		if (double value{0.}; false == holdsParameter(number) && false == world_source_record::PlainNumber(number, value))
			return "a value of sunken which isn't a plain number";
		group.push_back(real(number));
	}
	if (group.size() != 1 && (group.size() < 3 || group.size() > 5))
		return "sunken with a number of values the game doesn't know";
	group.resize(sunken_members.size(), AbsentValue());
	sunken = groupOf(std::move(group));
	return {};
}

std::string sunkenWord(Group const &group) {
	std::string word;
	for (auto const &value : group)
		if (value.present)
			word += (word.empty() ? "" : ";") + wordOf(value);
	return word;
}

// the attributes after the paths of a track, up to its end; the values of sunken go to those of its look
std::string readAttributes(Words &reader, Value &look, std::vector<Group> &found) {
	std::string word;
	while (reader.More()) {
		if (world_source_record::Lowered(reader.Peek()) == "sunken") {
			reader.Take(word);
			if (false == reader.Take(word))
				return missing;
			if (reader.More())
				return "sunken before another attribute, its record gives it back after them";
			if (false == look.present)
				return "sunken of an invisible track, which its record has no place for";
			if (auto failure{readSunken(word, look.groups.front().back())}; false == failure.empty())
				return failure;
			break;
		}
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
		found.push_back(std::move(group));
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
		if (false == readGroup(reader, std::span{visual_members}.first(visual_words), look))
			return missing;
		look.push_back(AbsentValue());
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
	if (auto failure{readAttributes(reader, values[visual_field], found.groups)}; false == failure.empty())
		return failure;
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
		groupWords(Group(values[visual_field].groups.front().begin(), values[visual_field].groups.front().begin() + visual_words), words);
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
	if (values[visual_field].present) {
		if (auto const &look{values[visual_field].groups.front()}; look.size() > visual_words && look[visual_words].present) {
			words.emplace_back("sunken");
			words.push_back(sunkenWord(look[visual_words].groups.front()));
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
std::string numberCanonical(function_ref<std::vector<std::string>(Record const &)> const words, Record const &record, std::size_t const place, std::string_view const word) {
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
// the entries of a list read by their word (a property of a sweep, of a track point): the members each takes, as hexadecimal digits

// the words of a list after the one with their count
std::string readList(Words &words, Field const &field, std::string &word, Value &list) {
	auto const count{world_source_record::ReadInteger(word)};
	if (count < 0 || world_source_record::Word(count) != word)
		return std::format("a count of the {} which isn't a plain whole number", field.name);
	list = Value{true, {}, {}, {}};
	for (std::int64_t item = 0; item < count; ++item) {
		if (false == words.Take(word))
			return missing;
		list.items.emplace_back(word);
	}
	return {};
}

// the values of the members the entry takes: a word each, a group its fields, a list of words their count and the words
std::string readEntry(Words &words, std::string_view const takes, std::span<Field const> const members, Group &group) {
	std::string word;
	for (auto const digit : takes) {
		auto const member{static_cast<std::size_t>(hexDigit(digit))};
		auto const &field{members[member]};
		if (field.kind == FieldKind::group) {
			Group fields;
			if (false == readGroup(words, field.Group(), fields))
				return missing;
			group[member] = groupOf(std::move(fields));
			continue;
		}
		if (false == words.Take(word))
			return missing;
		if (field.kind == FieldKind::choice) {
			auto const choice{choiceOf(field.choices, word)};
			if (false == choice.has_value())
				return std::format("a word of the {} which the game reads as another", field.name);
			group[member] = WholeValue(*choice);
		}
		else if (field.list) {
			Value list;
			if (auto failure{readList(words, field, word, list)}; false == failure.empty())
				return failure;
			group[member] = std::move(list);
		}
		else
			group[member] = valueOf(field, word);
	}
	return {};
}

// the words of the members of a group, a choice as its word
void memberWords(Group const &group, std::span<Field const> const fields, std::vector<std::string> &words) {
	for (std::size_t member = 0; member < group.size(); ++member) {
		auto const &field{fields[member]};
		words.push_back(field.kind == FieldKind::choice ? std::string{choiceWord(field.choices, group[member])} : wordOf(group[member]));
	}
}

// the words of the members the entry takes, as readEntry() reads them
void entryWords(Group const &group, std::string_view const takes, std::span<Field const> const members, std::vector<std::string> &words) {
	for (auto const digit : takes) {
		auto const member{static_cast<std::size_t>(hexDigit(digit))};
		auto const &field{members[member]};
		auto const &value{group[member]};
		if (field.kind == FieldKind::group) {
			for (auto const &fields : value.groups)
				memberWords(fields, field.Group(), words);
		}
		else if (field.kind == FieldKind::choice)
			words.emplace_back(choiceWord(field.choices, value));
		else if (field.list) {
			words.push_back(world_source_record::Word(static_cast<std::int64_t>(value.items.size())));
			for (auto const &item : value.items)
				words.push_back(world_source_record::Word(item));
		}
		else
			words.push_back(wordOf(value));
	}
}

// the index of the entry of a list
std::size_t entryOf(Group const &group) {
	return static_cast<std::size_t>(std::get<std::int64_t>(group[0].items.front()));
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the sweeps

constexpr std::array<std::string_view, 16> sweep_property_words{"mode",  "axis", "parameters", "anchor", "point", "scale", "step",  "range",
                                                                 "offset", "piece", "flip",     "mirror", "tilt",  "noface", "widen", "platform"};
constexpr std::array<std::string_view, 16> sweep_property_takes{"1", "2", "3", "45", "678", "678", "9", "9a", "9a", "b", "", "", "", "", "", ""};
constexpr std::array<std::string_view, 2> sweep_mode_words{"bend", "repeat"};
constexpr std::array<std::string_view, 2> sweep_axis_words{"z", "x"};
constexpr std::array sweep_property_members{
    Choosing("property", sweep_property_words, "what the property is; flip, mirror, tilt, noface, widen and platform are given by their names alone"),
    Optional(Choosing("mode", sweep_mode_words, "of mode: the copies bent to follow the curve end to end (bend), or set along it at even steps (repeat)")),
    Optional(Choosing("axis", sweep_axis_words, "of axis: the axis of the model laid along the curve")),
    Optional(Listed(MakeField("parameters", FieldKind::text, "of parameters: the parameters of the template (*.inc) laid along the curve"))),
    Optional(Choosing("side anchor", sweep_reading::SideAnchors,
                      "of anchor: what of the model the offset puts by the curve: its origin, its side facing the curve, the far side, its middle, the point")),
    Optional(Choosing("height anchor", sweep_reading::HeightAnchors,
                      "of anchor: what of the model the offset puts at its height: its origin, its bottom, its top, the top of the side facing the curve, the point")),
    Optional(MakeField("x", FieldKind::real, "of point: the point of the model taken by the anchor, in its own space; of scale: along its x axis")),
    Optional(MakeField("y", FieldKind::real, "of point: the point of the model taken by the anchor, in its own space; of scale: along its y axis")),
    Optional(MakeField("z", FieldKind::real, "of point: the point of the model taken by the anchor, in its own space; of scale: along its z axis")),
    Optional(Measured(MakeField("value 1", FieldKind::real, "of step: the length of a copy along the curve, 0 for that of the model; range: from; offset: sideways, + to the right"), "m")),
    Optional(Measured(MakeField("value 2", FieldKind::real, "of range: to, below 0 up to the end of the curve; offset: up"), "m")),
    Optional(Grouping("piece", path_members, "of piece: a piece of the curve, laid out as a path of a track"))};

constexpr std::array sweep_fields{range_max,
                                  range_min,
                                  MakeField("name", FieldKind::text, "the name of the sweep; none for none"),
                                  MakeField("model", FieldKind::text, "the model laid along the curve, or a template (*.inc)"),
                                  MakeField("skin", FieldKind::text, "the skin of the model; none for its own textures"),
                                  Listed(Grouping("properties", sweep_property_members, "the properties and the pieces of the curve, in their order"))};
constexpr std::array sweep_forms{Form{"sweep", sweep_fields}};

std::string readSweep(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 8 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "sweep"
	    || world_source_record::Lowered(words.back()) != "endsweep")
		return "not a sweep";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]), TextValue(words[3]), TextValue(words[5]), TextValue(words[6])};
	Words reader{words, 7, dropped};
	Value properties{true, {}, {}, {}};
	std::string word;
	while (reader.More()) {
		auto const property{choiceOf(sweep_property_words, reader.Peek())};
		if (false == property.has_value()) {
			// the game passes over it with an error in the log
			reader.Drop();
			continue;
		}
		reader.Take(word);
		Group group(sweep_property_members.size(), AbsentValue());
		group[0] = WholeValue(*property);
		if (auto failure{readEntry(reader, sweep_property_takes[static_cast<std::size_t>(*property)], sweep_property_members, group)}; false == failure.empty())
			return failure;
		properties.groups.push_back(std::move(group));
	}
	record.values.push_back(std::move(properties));
	return droppedParameter(words, dropped);
}

std::vector<std::string> sweepWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "sweep", wordOf(values[3]), wordOf(values[4])};
	for (auto const &group : values.back().groups) {
		auto const property{entryOf(group)};
		words.emplace_back(sweep_property_words[property]);
		entryWords(group, sweep_property_takes[property], sweep_property_members, words);
	}
	words.emplace_back("endsweep");
	return words;
}

std::string sweepConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), sweep_property_takes, sweep_property_words, std::nullopt);
}

std::string sweepCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&sweepWords, record, place, word);
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the points of the train protection on the tracks

constexpr std::array<std::string_view, 12> point_property_words{"track", "facing", "system",       "kind",    "memcell", "signal",
                                                                "event", "eventalong", "eventagainst", "eventif", "data",    "model"};
constexpr std::array<std::string_view, 12> point_property_takes{"1", "2", "3", "4", "5", "6", "7", "7", "7", "8", "9a", "bcd"};
constexpr std::size_t point_model{11};
constexpr std::array<std::string_view, 3> facing_words{"both", "along", "against"};
constexpr std::array<std::string_view, 2> events_if_words{"any", "read"};
constexpr std::array<std::string_view, 3> point_model_words{"offset", "rotation", "scale"};
constexpr std::array point_model_members{
    Choosing("property", point_model_words, "the offset (m), the rotation (degrees) or the scale of the model, in the frame of the trains the point faces"),
    MakeField("x", FieldKind::real, "to the right of the trains"), MakeField("y", FieldKind::real, "up"),
    MakeField("z", FieldKind::real, "towards the trains")};
constexpr std::array point_property_members{
    Choosing("property", point_property_words, "what the property is"),
    Optional(Naming("track", "track", "of track: the track the point lies on; none for the nearest one passing within 1 m")),
    Optional(Choosing("facing", facing_words, "of facing: the trains which read it: those running towards the end of the path of the track (along), towards its start (against), or both")),
    Optional(MakeField("system", FieldKind::text, "of system: the system of the train protection the point belongs to, as shp or etcs")),
    Optional(MakeField("kind", FieldKind::text, "of kind: what the point is within its system")),
    Optional(Naming("memory cell", "memory cell", "of memcell: the cell the scenery switches the point by (off, hide); none for none")),
    Optional(MakeField("signal", FieldKind::text, "of signal: the signal the point stands before, which the editor moves it with; none for none")),
    Optional(Naming("event", "event", "of event, eventalong, eventagainst: run as a train runs over the point either way, towards the end of the path, towards its start")),
    Optional(Choosing("events if", events_if_words, "of eventif: the events run for the driven train whatever its train protection (any), or where it read the point (read)")),
    Optional(MakeField("key", FieldKind::text, "of data: the key of the data the point tells the trains")),
    Optional(MakeField("value", FieldKind::text, "of data: its value")),
    Optional(MakeField("model file", FieldKind::text, "of model: the model put at the point, turned as a signal facing the trains")),
    Optional(MakeField("model skin", FieldKind::text, "of model: its skin; none for its own textures")),
    Optional(Listed(Grouping("model properties", point_model_members, "of model: its offset, rotation and scale, in their order")))};
constexpr std::array point_position_members{Measured(MakeField("x", FieldKind::real, "where the point is; it lies on the axis of the track there"), "m"),
                                            Measured(MakeField("y", FieldKind::real, "where the point is, its height"), "m"),
                                            Measured(MakeField("z", FieldKind::real, "where the point is"), "m")};

constexpr std::array point_fields{range_max,
                                  range_min,
                                  MakeField("name", FieldKind::text, "the name of the point; none for none"),
                                  Grouping("position", point_position_members, "where the point is"),
                                  Listed(Grouping("properties", point_property_members, "the properties of the point, in their order"))};
constexpr std::array point_forms{Form{"trackpoint", point_fields}};

// the model of a point after its word: the file, the skin, then the offset, the rotation and the scale up to endmodel, the words the
// game passes over left out. a model without its endmodel, which the game reads to the end of the point, stays text
std::string readPointModel(Words &words, Group &group) {
	std::string word;
	for (auto const member : {11, 12}) {
		if (false == words.Take(word))
			return missing;
		group[static_cast<std::size_t>(member)] = TextValue(word);
	}
	Value properties{true, {}, {}, {}};
	while (words.More() && words.Lower() != "endmodel") {
		auto const property{choiceOf(point_model_words, words.Peek())};
		if (false == property.has_value()) {
			words.Drop();
			continue;
		}
		words.Take(word);
		Group value{WholeValue(*property)};
		if (false == readGroup(words, std::span<Field const>{point_model_members}.subspan(1), value))
			return missing;
		properties.groups.push_back(std::move(value));
	}
	if (false == words.Take(word))
		return "a model without its endmodel";
	group[13] = std::move(properties);
	return {};
}

std::string readPoint(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 9 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "trackpoint"
	    || world_source_record::Lowered(words.back()) != "endtrackpoint")
		return "not a track point";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]), TextValue(words[3])};
	Words reader{words, 5, dropped};
	Group position;
	if (false == readGroup(reader, point_position_members, position))
		return missing;
	record.values.push_back(groupOf(std::move(position)));
	Value properties{true, {}, {}, {}};
	std::string word;
	while (reader.More()) {
		auto const property{choiceOf(point_property_words, reader.Peek())};
		if (false == property.has_value()) {
			// the game passes over it with an error in the log
			reader.Drop();
			continue;
		}
		reader.Take(word);
		auto const entry{static_cast<std::size_t>(*property)};
		Group group(point_property_members.size(), AbsentValue());
		group[0] = WholeValue(*property);
		if (auto failure{entry == point_model ? readPointModel(reader, group) : readEntry(reader, point_property_takes[entry], point_property_members, group)}; false == failure.empty())
			return failure;
		properties.groups.push_back(std::move(group));
	}
	record.values.push_back(std::move(properties));
	return droppedParameter(words, dropped);
}

std::vector<std::string> pointWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "trackpoint"};
	groupWords(values[3].groups.front(), words);
	for (auto const &group : values.back().groups) {
		auto const property{entryOf(group)};
		words.emplace_back(point_property_words[property]);
		entryWords(group, point_property_takes[property], point_property_members, words);
		if (property == point_model)
			words.emplace_back("endmodel");
	}
	words.emplace_back("endtrackpoint");
	return words;
}

std::string pointConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), point_property_takes, point_property_words, std::nullopt);
}

std::string pointCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&pointWords, record, place, word);
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the power lines and their poles (world/powerline_line.h, world/powerline_poleentry.h): their entries read a word at a time, a number as
// strtod() takes it whole, the end word never taken for a value (powerline::EntryReader)

// the members of an entry the part takes, in the order of takes: a word, a choice of its words, a number the reader of the power lines
// takes (a word it reads as no number fails the entry, where the game's parser would read it as 0, so it stays text)
std::string readPowerPart(Words &words, std::string_view const takes, std::span<Field const> const members, Group &group) {
	std::string word;
	for (auto const digit : takes) {
		auto const member{static_cast<std::size_t>(hexDigit(digit))};
		auto const &field{members[member]};
		if (false == words.Take(word))
			return missing;
		if (field.kind == FieldKind::choice) {
			auto const choice{choiceOf(field.choices, word)};
			if (false == choice.has_value())
				return std::format("a word of the {} which the game doesn't read", field.name);
			group[member] = WholeValue(*choice);
			continue;
		}
		if (double number{0.}; field.kind == FieldKind::real && false == holdsParameter(word) && false == world_source_record::PlainNumber(word, number))
			return std::format("a {} which the game reads as no number", field.name);
		group[member] = valueOf(field, word);
	}
	return {};
}

// the values after a part given by their keys (the settings of a lamp, the values of a conductor), up to the first word which is no key
std::string readKeyed(Words &words, std::span<std::string_view const> const keys, std::span<Field const> const members, Value &list) {
	list = Value{true, {}, {}, {}};
	std::string word;
	while (words.More()) {
		auto const key{choiceOf(keys, words.Peek())};
		if (false == key.has_value())
			break;
		words.Take(word);
		Group value(members.size(), AbsentValue());
		value[0] = WholeValue(*key);
		if (auto failure{readPowerPart(words, "1", members, value)}; false == failure.empty())
			return failure;
		list.groups.push_back(std::move(value));
	}
	return {};
}

// the entries of a list of a part each, as their words and the members they take say; Optional: the members of a part read by its own
// reader in place of readPowerPart() (the settings of a lamp, the pole and the anchor of a point), which gives its failure
using PowerOptional = function_ref<std::string(Words &words, std::size_t part, Group &group)>;
std::string readPowerParts(Words &words, std::span<std::string_view const> const parts, std::span<std::string_view const> const takes,
                           std::span<Field const> const members, PowerOptional const optional, Value &list) {
	std::string word;
	while (words.More()) {
		// a word the game doesn't know fails the entry
		auto const part{choiceOf(parts, words.Peek())};
		if (false == part.has_value())
			return "a part of the entry the game doesn't know";
		words.Take(word);
		auto const index{static_cast<std::size_t>(*part)};
		Group group(members.size(), AbsentValue());
		group[0] = WholeValue(*part);
		if (auto failure{readPowerPart(words, takes[index], members, group)}; false == failure.empty())
			return failure;
		if (auto failure{optional(words, index, group)}; false == failure.empty())
			return failure;
		list.groups.push_back(std::move(group));
	}
	return {};
}

constexpr std::array<std::string_view, 9> pole_part_words{"family", "code", "depth", "fitting", "lamp", "material", "lights", "lean", "model"};
constexpr std::array<std::string_view, 9> pole_part_takes{"1", "2", "3", "56", "789a", "2", "3", "34", "2"};
// as read by readPowerPart(): the settings of a lamp (a) after its heading by readLampSettings(), as many as there are
constexpr std::array<std::string_view, 9> pole_part_reads{"1", "2", "3", "56", "789", "2", "3", "34", "2"};
constexpr std::size_t pole_lamp{4};
constexpr std::size_t lamp_settings{10};
constexpr std::array<std::string_view, 5> pole_family_words{"spun", "zn", "lighting", "steel", "lattice"};
constexpr std::array<std::string_view, 2> pole_fitting_words{"clamp", "crossarm"};
constexpr std::array<std::string_view, 3> lamp_setting_words{"tilt", "roll", "turn"};
constexpr std::array lamp_setting_members{
    Choosing("setting", lamp_setting_words, "how the luminaire sits on its arm: tilted up, rolled about the arm, turned aside round the upright"),
    Measured(MakeField("angle", FieldKind::real, "of the setting"), "deg")};
constexpr std::array pole_part_members{
    Choosing("part", pole_part_words, "what the part of the entry is; model is the file an earlier build of the editor named, which the game passes over"),
    Optional(Choosing("family", pole_family_words, "of family: what the pole is made of: spun concrete, ZN concrete, a lighting column, steel, a lattice tower")),
    Optional(MakeField("word", FieldKind::text, "of code: the pole of the catalogue; material: the texture of the concrete; model: the file passed over")),
    Optional(MakeField("value 1", FieldKind::real, "of depth: m in the ground; lights: the state of the lights of the model, as a lights event sets it; lean: degrees round the x axis of the pole")),
    Optional(Measured(MakeField("value 2", FieldKind::real, "of lean: round the z axis of the pole"), "deg")),
    Optional(Choosing("fitting", pole_fitting_words, "of fitting: a bracket with the clamp of a bundle, or a crossarm with pin insulators")),
    Optional(MakeField("fitting code", FieldKind::text, "of fitting: the fitting of the catalogue")),
    Optional(MakeField("arm", FieldKind::text, "of lamp: the arm of the catalogue")),
    Optional(MakeField("luminaire", FieldKind::text, "of lamp: the luminaire of the catalogue")),
    Optional(Measured(MakeField("heading", FieldKind::real, "of lamp: round the pole the arm reaches out to, from +z towards +x"), "deg")),
    Optional(Listed(Grouping("settings", lamp_setting_members, "of lamp: where the luminaire doesn't sit as its sheet and its arm have it, in their order")))};
constexpr std::array pole_position_members{Measured(MakeField("x", FieldKind::real, "the foot of the pole, on the ground"), "m"),
                                           Measured(MakeField("y", FieldKind::real, "the foot of the pole, its height"), "m"),
                                           Measured(MakeField("z", FieldKind::real, "the foot of the pole"), "m")};
constexpr auto pole_yaw{Measured(MakeField("yaw", FieldKind::real, "the turn of the pole, as the model entries turn their models"), "deg")};
// the numbers after the keyword, as read
constexpr std::array pole_head_members{pole_position_members[0], pole_position_members[1], pole_position_members[2], pole_yaw};
constexpr std::array pole_fields{range_max,
                                 range_min,
                                 MakeField("name", FieldKind::text, "the name of the pole; a lights event naming it switches its lamps"),
                                 Grouping("position", pole_position_members, "where the pole stands"),
                                 pole_yaw,
                                 Listed(Grouping("parts", pole_part_members, "what the pole is made of, in the order written"))};
constexpr std::array pole_forms{Form{"powerpole", pole_fields}};

// the settings of a lamp after its heading: tilt, roll and turn, each with its angle, up to the first other word
std::string readLampSettings(Words &words, std::size_t const part, Group &group) {
	if (part != pole_lamp)
		return {};
	return readKeyed(words, lamp_setting_words, lamp_setting_members, group[lamp_settings]);
}

std::string readPole(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 10 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "powerpole"
	    || world_source_record::Lowered(words.back()) != "endpowerpole")
		return "not a power pole";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]), TextValue(words[3])};
	Words reader{words, 5, dropped};
	Group head(pole_head_members.size(), AbsentValue());
	if (auto failure{readPowerPart(reader, "0123", pole_head_members, head)}; false == failure.empty())
		return failure;
	record.values.push_back(groupOf(Group{head[0], head[1], head[2]}));
	record.values.push_back(head[3]);
	Value parts{true, {}, {}, {}};
	if (auto failure{readPowerParts(reader, pole_part_words, pole_part_reads, pole_part_members, &readLampSettings, parts)}; false == failure.empty())
		return failure;
	record.values.push_back(std::move(parts));
	return droppedParameter(words, dropped);
}

std::vector<std::string> poleWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "powerpole"};
	groupWords(values[3].groups.front(), words);
	words.push_back(wordOf(values[4]));
	for (auto const &group : values.back().groups) {
		auto const part{entryOf(group)};
		words.emplace_back(pole_part_words[part]);
		entryWords(group, pole_part_takes[part], pole_part_members, words);
	}
	words.emplace_back("endpowerpole");
	return words;
}

std::string poleConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), pole_part_takes, pole_part_words, std::nullopt);
}

std::string poleCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&poleWords, record, place, word);
}

constexpr std::array<std::string_view, 3> line_part_words{"conductor", "point", "colour"};
constexpr std::array<std::string_view, 3> line_part_takes{"12", "345", "345"};
// as read by readPowerPart(): the values of a conductor (2) after its code, the pole (6) and the anchor (7) of a point after its place by
// readLineOptional()
constexpr std::array<std::string_view, 3> line_part_reads{"1", "345", "345"};
constexpr std::size_t line_conductor{0};
constexpr std::size_t line_point{1};
constexpr std::size_t line_values{2};
constexpr std::size_t line_pole{6};
constexpr std::size_t line_anchor{7};
constexpr std::array<std::string_view, 1> anchor_words{"anchor"};
constexpr std::array conductor_value_members{
    Choosing("key", powerline::ConductorKeys,
             "diameter (mm), mass (kg/km), cores, section (mm2, of a core), modulus (MPa), expansion (1/K), stress (MPa, the reference one), temperature "
             "(C, of the reference stress), load (the weight of the reference state over that of the bare conductor)"),
    MakeField("value", FieldKind::real, "of the key")};
constexpr std::array line_part_members{
    Choosing("part", line_part_words, "what the part of the entry is"),
    Optional(MakeField("code", FieldKind::text, "of conductor: the conductor of the catalogue")),
    Optional(Listed(Grouping("values", conductor_value_members, "of conductor: its values, given in full as the editor took them from the catalogue"))),
    Optional(MakeField("x", FieldKind::real, "of point: where the conductor is fixed (m); of colour: red, 0 to 255")),
    Optional(MakeField("y", FieldKind::real, "of point: its height (m); of colour: green")),
    Optional(MakeField("z", FieldKind::real, "of point: (m); of colour: blue")),
    Optional(MakeField("pole", FieldKind::text, "of point: the pole of the scenery it is fixed to")),
    Optional(Choosing("anchor", anchor_words, "of point: the conductor is tied off here, a tension section ends"))};
constexpr std::array line_fields{range_max, range_min, MakeField("name", FieldKind::text, "the name of the line"),
                                 Listed(Grouping("parts", line_part_members, "the conductor, the colour and the points, in the order written"))};
constexpr std::array line_forms{Form{"powerline", line_fields}};

// the values of a conductor after its code, the pole and the anchor of a point after its place
std::string readLineOptional(Words &words, std::size_t const part, Group &group) {
	if (part == line_conductor)
		return readKeyed(words, powerline::ConductorKeys, conductor_value_members, group[line_values]);
	if (part != line_point)
		return {};
	std::string word;
	if (words.More() && words.Lower() == "pole") {
		words.Take(word);
		if (false == words.Take(word))
			return missing;
		group[line_pole] = TextValue(word);
	}
	if (words.More() && words.Lower() == "anchor") {
		words.Take(word);
		group[line_anchor] = WholeValue(0);
	}
	return {};
}

std::string readLine(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 6 || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != "powerline"
	    || world_source_record::Lowered(words.back()) != "endpowerline")
		return "not a power line";
	record.form = 0;
	record.values = {real(words[1]), real(words[2]), TextValue(words[3])};
	Words reader{words, 5, dropped};
	Value parts{true, {}, {}, {}};
	if (auto failure{readPowerParts(reader, line_part_words, line_part_reads, line_part_members, &readLineOptional, parts)}; false == failure.empty())
		return failure;
	record.values.push_back(std::move(parts));
	return droppedParameter(words, dropped);
}

std::vector<std::string> lineWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "powerline"};
	for (auto const &group : values.back().groups) {
		auto const part{entryOf(group)};
		words.emplace_back(line_part_words[part]);
		entryWords(group, line_part_takes[part], line_part_members, words);
		if (group[line_pole].present) {
			words.emplace_back("pole");
			words.push_back(wordOf(group[line_pole]));
		}
		if (group[line_anchor].present)
			words.emplace_back("anchor");
	}
	words.emplace_back("endpowerline");
	return words;
}

std::string lineConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), line_part_takes, line_part_words, std::nullopt);
}

std::string lineCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&lineWords, record, place, word);
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the points of the roads (world/RoadPoint.h, world/RoadPointReading.h): a crossing, a spawn point, a despawn point, a crosswalk

constexpr std::array<std::string_view, 4> road_point_kinds{"crossing", "spawn", "despawn", "crosswalk"};
constexpr std::array<std::string_view, 12> road_point_entry_words{"clearance", "warning", "stoplines", "memcell", "interval", "variation",
                                                                  "velocity",  "count",   "copies",    "length",  "radius",   "node"};
constexpr std::array<std::string_view, 12> road_point_entry_takes{"1", "1", "3", "3", "1", "1", "1", "2", "2", "1", "1", "456789a"};
constexpr std::size_t road_point_vehicle{11};
constexpr std::size_t vehicle_rest{10};
constexpr std::array road_point_entry_members{
    Choosing("entry", road_point_entry_words, "a property of the point, or node: a vehicle of a spawn point, given the way vehicles are put in a scenery"),
    Optional(MakeField("number", FieldKind::real,
                       "of clearance: m along the road to the stops; warning: m along the rails a train closes the crossing from; interval: s from a "
                       "vehicle to the next; variation: the part of it drawn at random; velocity: km/h; length: m of the stripes; radius: m")),
    Optional(MakeField("whole", FieldKind::integer, "of count: the vehicles of the point on the roads at a time; copies: of each vehicle, as the first sceneries gave the count")),
    Optional(MakeField("word", FieldKind::text, "of stoplines: no for none painted; memcell: the cell the scenery tells the crossing by, none for the one named after it")),
    Optional(MakeField("vehicle range max", FieldKind::text, "of node: as written, which the point passes over")),
    Optional(MakeField("vehicle range min", FieldKind::text, "of node: as written, which the point passes over")),
    Optional(MakeField("vehicle name", FieldKind::text, "of node: as written, which the point passes over")),
    Optional(MakeField("folder", FieldKind::text, "of node: where the vehicle is defined, in the folder of the vehicles")),
    Optional(MakeField("skin", FieldKind::text, "of node: the skin of the vehicle")),
    Optional(MakeField("type", FieldKind::text, "of node: the name of its definition files")),
    Optional(Listed(MakeField("rest", FieldKind::text, "of node: the words after the type up to enddynamic: the path, the offset, the driver and the velocity, "
                                                       "which the point passes over, then the load and its type")))};
constexpr std::array road_point_position_members{Measured(MakeField("x", FieldKind::real, "where the point is"), "m"),
                                                 Measured(MakeField("y", FieldKind::real, "where the point is, its height"), "m"),
                                                 Measured(MakeField("z", FieldKind::real, "where the point is"), "m")};
constexpr std::array road_point_fields{range_max,
                                       range_min,
                                       MakeField("name", FieldKind::text, "the name of the point"),
                                       Grouping("position", road_point_position_members, "where the point is"),
                                       Listed(Grouping("entries", road_point_entry_members, "its properties and its vehicles, in their order"))};
constexpr std::array road_point_forms{Form{"crossing", road_point_fields}, Form{"spawn", road_point_fields}, Form{"despawn", road_point_fields},
                                      Form{"crosswalk", road_point_fields}};

// a vehicle after its node: its head as written, dynamic, its folder, skin and type, and the words up to its enddynamic
std::string readRoadVehicle(Words &words, Group &group) {
	std::string word;
	for (std::size_t member = 4; member <= 6; ++member) {
		if (false == words.Take(word))
			return missing;
		group[member] = TextValue(word);
	}
	if (false == words.Take(word))
		return missing;
	if (world_source_record::Lowered(word) != "dynamic")
		return "a node of a spawn point which isn't a vehicle";
	for (std::size_t member = 7; member <= 9; ++member) {
		if (false == words.Take(word))
			return missing;
		group[member] = TextValue(word);
	}
	Value rest{true, {}, {}, {}};
	while (words.More() && words.Lower() != "enddynamic") {
		words.Take(word);
		rest.items.emplace_back(word);
	}
	if (false == words.Take(word))
		return "a vehicle without its enddynamic";
	group[vehicle_rest] = std::move(rest);
	return {};
}

std::string readRoadPoint(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 9 || world_source_record::Lowered(words[0]) != "node")
		return "not a point of the roads";
	auto const kind{choiceOf(road_point_kinds, words[4])};
	if (false == kind.has_value() || world_source_record::Lowered(words.back()) != std::format("end{}", road_point_kinds[static_cast<std::size_t>(*kind)]))
		return "not a point of the roads";
	record.form = static_cast<std::uint32_t>(*kind);
	record.values = {real(words[1]), real(words[2]), TextValue(words[3])};
	Words reader{words, 5, dropped};
	Group position;
	if (false == readGroup(reader, road_point_position_members, position))
		return missing;
	record.values.push_back(groupOf(std::move(position)));
	Value entries{true, {}, {}, {}};
	std::string word;
	while (reader.More()) {
		auto const entry{choiceOf(road_point_entry_words, reader.Peek())};
		if (false == entry.has_value()) {
			// the game passes over it with an error in the log
			reader.Drop();
			continue;
		}
		reader.Take(word);
		auto const index{static_cast<std::size_t>(*entry)};
		Group group(road_point_entry_members.size(), AbsentValue());
		group[0] = WholeValue(*entry);
		if (auto failure{index == road_point_vehicle ? readRoadVehicle(reader, group) : readEntry(reader, road_point_entry_takes[index], road_point_entry_members, group)}; false == failure.empty())
			return failure;
		entries.groups.push_back(std::move(group));
	}
	record.values.push_back(std::move(entries));
	return droppedParameter(words, dropped);
}

std::vector<std::string> roadPointWords(Record const &record) {
	auto const &values{record.values};
	auto const kind{road_point_kinds[record.form]};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), std::string{kind}};
	groupWords(values[3].groups.front(), words);
	for (auto const &group : values.back().groups) {
		auto const entry{entryOf(group)};
		words.emplace_back(road_point_entry_words[entry]);
		if (entry != road_point_vehicle) {
			entryWords(group, road_point_entry_takes[entry], road_point_entry_members, words);
			continue;
		}
		for (std::size_t member = 4; member <= 6; ++member)
			words.push_back(wordOf(group[member]));
		words.emplace_back("dynamic");
		for (std::size_t member = 7; member <= 9; ++member)
			words.push_back(wordOf(group[member]));
		for (auto const &item : group[vehicle_rest].items)
			words.push_back(world_source_record::Word(item));
		words.emplace_back("enddynamic");
	}
	words.push_back(std::format("end{}", kind));
	return words;
}

std::string roadPointConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), road_point_entry_takes, road_point_entry_words, std::nullopt);
}

std::string roadPointCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&roadPointWords, record, place, word);
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the roads and their junctions (world/Road.h): their entries a property at a time, the values of each in the members of their kinds
// (node_entries::Pools), as node_entries::Read() reads them

template <std::size_t Count> constexpr std::array<std::string_view, Count> propertyWords(std::array<node_entries::Property, Count> const &properties) {
	std::array<std::string_view, Count> words{};
	for (std::size_t property = 0; property < Count; ++property)
		words[property] = properties[property].key;
	return words;
}

// the members the values of each property take (node_entries::Takes()); kept where it's made, as the views point into it
template <std::size_t Count> class entry_takes {
public:
	entry_takes(std::array<node_entries::Property, Count> const &properties, node_entries::Pools const &pools) {
		for (std::size_t property = 0; property < Count; ++property) {
			made[property] = node_entries::Takes(pools, properties[property].kinds);
			views[property] = made[property];
		}
	}
	entry_takes(entry_takes const &) = delete;
	entry_takes &operator=(entry_takes const &) = delete;
	std::span<std::string_view const> Views() const {
		return views;
	}

private:
	std::array<std::string, Count> made;
	std::array<std::string_view, Count> views;
};

// a node of entries: the words of its properties, the members they take and the members of an entry
struct entries_node {
	std::span<std::string_view const> words;
	std::span<std::string_view const> takes;
	std::span<Field const> members;
};

// the entries up to the end word, into a list; a word which is no property the game passes over with an error in the log
std::string readEntries(Words &reader, entries_node const &node, Value &entries) {
	entries = Value{true, {}, {}, {}};
	std::string word;
	while (reader.More()) {
		auto const property{choiceOf(node.words, reader.Peek())};
		if (false == property.has_value()) {
			reader.Drop();
			continue;
		}
		reader.Take(word);
		Group group(node.members.size(), AbsentValue());
		group[0] = WholeValue(*property);
		if (auto failure{readEntry(reader, node.takes[static_cast<std::size_t>(*property)], node.members, group)}; false == failure.empty())
			return failure;
		entries.groups.push_back(std::move(group));
	}
	return {};
}

void entriesWords(Value const &entries, entries_node const &node, std::vector<std::string> &words) {
	for (auto const &group : entries.groups) {
		auto const property{entryOf(group)};
		words.emplace_back(node.words[property]);
		entryWords(group, node.takes[property], node.members, words);
	}
}

// the members of an entry: the property, then the values of the kinds of the pools, each optional
constexpr auto entry_real{Optional(MakeField("real", FieldKind::real, "a number the game reads as a double"))};
constexpr auto entry_single{Optional(MakeField("number", FieldKind::real, "a number the game reads as a float"))};
constexpr auto entry_whole{Optional(MakeField("whole", FieldKind::integer, "a whole number"))};
constexpr auto entry_word{Optional(MakeField("word", FieldKind::text, "a word"))};

// the junctions

constexpr auto junction_words{propertyWords(node_entries::JunctionProperties)};
constexpr std::array junction_members{
    Choosing("property", junction_words,
             "what the property is: arm <x> <y> <z> <direction x> <direction z> <lanes in> <lanes out> <lane width>, and the others as the "
             "text has them; its values in the members of their kinds in their order"),
    entry_real, entry_real, entry_real, entry_real, entry_real, entry_single, entry_single, entry_single, entry_single, entry_whole, entry_whole,
    entry_word, entry_word};
static_assert(junction_members.size() == 1 + node_entries::JunctionPools.reals + node_entries::JunctionPools.singles + node_entries::JunctionPools.wholes
                                             + node_entries::JunctionPools.words);
constexpr std::array junction_centre_members{Measured(MakeField("x", FieldKind::real, "the centre of the junction"), "m"),
                                             Measured(MakeField("y", FieldKind::real, "the centre of the junction, its height"), "m"),
                                             Measured(MakeField("z", FieldKind::real, "the centre of the junction"), "m")};
constexpr std::array junction_fields{range_max,
                                     range_min,
                                     MakeField("name", FieldKind::text, "the name of the junction"),
                                     Grouping("centre", junction_centre_members, "the centre of the junction"),
                                     Listed(Grouping("entries", junction_members, "its arms and its properties, in their order"))};
constexpr std::array junction_forms{Form{"junction", junction_fields}};

entries_node junctionNode() {
	return {junction_words, JunctionTakes(), junction_members};
}

// the head of a node of entries (node <range max> <range min> <name> <Kind> ...), up to its end word; the reader past the head
std::string readEntriesHead(std::vector<std::string> const &words, std::string_view const kind, std::size_t const least, Record &record) {
	if (words.size() < least || world_source_record::Lowered(words[0]) != "node" || world_source_record::Lowered(words[4]) != kind
	    || world_source_record::Lowered(words.back()) != std::format("end{}", kind))
		return std::format("not a {}", kind);
	record.form = 0;
	record.values = {real(words[1]), real(words[2]), TextValue(words[3])};
	return {};
}

std::string readJunction(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{readEntriesHead(words, "junction", 9, record)}; false == failure.empty())
		return failure;
	Words reader{words, 5, dropped};
	Group centre;
	if (false == readGroup(reader, junction_centre_members, centre))
		return missing;
	record.values.push_back(groupOf(std::move(centre)));
	if (auto failure{readEntries(reader, junctionNode(), record.values.emplace_back())}; false == failure.empty())
		return failure;
	return droppedParameter(words, dropped);
}

std::vector<std::string> junctionWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "junction"};
	groupWords(values[3].groups.front(), words);
	entriesWords(values.back(), junctionNode(), words);
	words.emplace_back("endjunction");
	return words;
}

std::string junctionConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), JunctionTakes(), junction_words, std::nullopt);
}

std::string junctionCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&junctionWords, record, place, word);
}

// the roads

constexpr auto road_words{propertyWords(node_entries::RoadProperties)};
constexpr std::array road_members{
    Choosing("property", road_words, "what the property is; its values in the members of their kinds in their order, as the text has them"),
    entry_single, entry_single, entry_single, entry_single, entry_whole, entry_whole, entry_word, entry_word, entry_word};
static_assert(road_members.size() == 1 + node_entries::RoadPools.reals + node_entries::RoadPools.singles + node_entries::RoadPools.wholes
                                         + node_entries::RoadPools.words);
constexpr std::array road_fields{range_max,
                                 range_min,
                                 MakeField("name", FieldKind::text, "the name of the road"),
                                 Grouping("axis", path_members, "the axis of the road, laid out as a path of a track"),
                                 Listed(Grouping("entries", road_members, "its properties, in their order"))};
constexpr std::array road_forms{Form{"road", road_fields}};

entries_node roadNode() {
	return {road_words, RoadTakes(), road_members};
}

std::string readRoad(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{readEntriesHead(words, "road", 21, record)}; false == failure.empty())
		return failure;
	Words reader{words, 5, dropped};
	Group axis;
	if (false == readGroup(reader, path_members, axis))
		return missing;
	record.values.push_back(groupOf(std::move(axis)));
	if (auto failure{readEntries(reader, roadNode(), record.values.emplace_back())}; false == failure.empty())
		return failure;
	return droppedParameter(words, dropped);
}

std::vector<std::string> roadWords(Record const &record) {
	auto const &values{record.values};
	std::vector<std::string> words{"node", wordOf(values[0]), wordOf(values[1]), wordOf(values[2]), "road"};
	groupWords(values[3].groups.front(), words);
	entriesWords(values.back(), roadNode(), words);
	words.emplace_back("endroad");
	return words;
}

std::string roadConsistent(Record const &record) {
	return entriesConsistent(record.values.back(), RoadTakes(), road_words, std::nullopt);
}

std::string roadCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	return numberCanonical(&roadWords, record, place, word);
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
	static world_source_record::Type const type{track_tag, 2, "track", "node", "track", track_forms, &readTrack, &trackWords, &trackCanonical, &trackConsistent};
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

world_source_record::Type const &SweepType() {
	static world_source_record::Type const type{sweep_tag, 1, "sweep", "node", "sweep", sweep_forms, &readSweep, &sweepWords, &sweepCanonical, &sweepConsistent};
	return type;
}

world_source_record::Type const &TrackPointType() {
	// its property event is a word which elsewhere begins a statement: Make() takes it inside the point, and any other such word (the
	// node of the next statement, where the point lacks its endtrackpoint) still keeps the statement text
	static constexpr std::array<std::string_view, 1> inner{"event"};
	static auto const type{[] {
		world_source_record::Type made{track_point_tag, 1, "track point", "node", "trackpoint", point_forms, &readPoint, &pointWords, &pointCanonical, &pointConsistent};
		made.innerWords = inner;
		return made;
	}()};
	return type;
}

std::span<std::string_view const> JunctionTakes() {
	static entry_takes const takes{node_entries::JunctionProperties, node_entries::JunctionPools};
	return takes.Views();
}

std::span<std::string_view const> RoadTakes() {
	static entry_takes const takes{node_entries::RoadProperties, node_entries::RoadPools};
	return takes.Views();
}

world_source_record::Type const &JunctionType() {
	static world_source_record::Type const type{junction_tag, 1, "junction", "node", "junction", junction_forms, &readJunction, &junctionWords, &junctionCanonical, &junctionConsistent};
	return type;
}

world_source_record::Type const &RoadType() {
	static world_source_record::Type const type{road_tag, 1, "road", "node", "road", road_forms, &readRoad, &roadWords, &roadCanonical, &roadConsistent};
	return type;
}

world_source_record::Type const &RoadPointType() {
	// the vehicles of a spawn point are nodes inside it; any other word which begins a statement (an event, a trainset, where the point
	// lacks its end word) keeps the statement text
	static constexpr std::array<std::string_view, 1> inner{"node"};
	static auto const type{[] {
		world_source_record::Type made{road_point_tag, 1, "road point", "node", "crossing spawn despawn crosswalk", road_point_forms, &readRoadPoint, &roadPointWords,
		                               &roadPointCanonical, &roadPointConsistent};
		made.innerWords = inner;
		return made;
	}()};
	return type;
}

world_source_record::Type const &PowerLineType() {
	static world_source_record::Type const type{power_line_tag, 1, "power line", "node", "powerline", line_forms, &readLine, &lineWords, &lineCanonical, &lineConsistent};
	return type;
}

world_source_record::Type const &PowerPoleType() {
	static world_source_record::Type const type{power_pole_tag, 1, "power pole", "node", "powerpole", pole_forms, &readPole, &poleWords, &poleCanonical, &poleConsistent};
	return type;
}

} // namespace world_source_tracks
