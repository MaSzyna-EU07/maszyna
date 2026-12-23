/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "utilities/parser.h"
#include "world/worldload.h"

namespace world_source_scenery {

namespace {

using world_source_record::AbsentValue;
using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Grouping;
using world_source_record::Listed;
using world_source_record::Lowered;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;
using world_source_record::RealValue;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::TextValue;
using world_source_record::Value;
using world_source_record::WholeValue;

std::string const missing{"a value is missing"};
std::string const odd_number{"a number the game reads in a way of its own"};

// a word as the game's parser reads it into a Number_ (cParser::operator>>()): the word where it is a number, else as the stream reads
// it, the number at its start ("0.97998<" as 0.97998, "3.7.75" as 3.7) and, where WordsAsZero, a word of letters or a lone minus as 0.
// false where the libraries could read it apart (an exponent or a hexadecimal number cut short, inf, nan, a number past the range of
// the type or denormal), and for a word which may stand for a parameter of a template, (pN)
template <typename Number_> bool streamRead(std::string_view const word, Number_ &value, bool const wordsAsZero = true) {
	if (word.empty())
		return false;
	if (cParser::parseNumber(word, value))
		return std::isfinite(value) && false == std::isnan(world_source_record::ReadReal(word));
	Number_ start{};
	auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), start)};
	if (error == std::errc{}) {
		// the number at the start, where what follows can't go on with it in any library
		if (end == word.data() + word.size() || false == std::isfinite(start) || std::string_view{"0123456789eEpPxX"}.find(*end) != std::string_view::npos)
			return false;
		value = start;
		return true;
	}
	auto const lower{Lowered(word)};
	auto const letters{(word.front() >= 'a' && word.front() <= 'z') || (word.front() >= 'A' && word.front() <= 'Z')};
	if (error != std::errc::invalid_argument || false == wordsAsZero || lower.starts_with("inf") || lower.starts_with("nan") || (word != "-" && false == letters))
		return false;
	value = Number_{};
	return true;
}

// a number word as the game reads it into a Number_, in the shortest form of that value: the words the game reads to the same value come
// out the same, a number written with an exponent (1.7914e-006) and written out (0.0000017914) among them, which a whole number would read
// otherwise, and a word the stream reads as a number (streamRead()). any other word as it is
template <typename Number_> std::string readAs(std::string_view const word) {
	// a text of parameters of a template as it is read into a record (-(p6)), its sentinels as (pN)
	if (auto const slot{world_source_record::SlotOfWord(word)}; slot.has_value() && std::holds_alternative<world_source_record::TextTemplate>(*slot))
		return world_source_record::Word(*slot);
	Number_ value{};
	if (false == streamRead(word, value))
		return std::string{word};
	return std::format("{}", value);
}

// whether a word the game passes over may stand for a parameter of a template, (pN) or the number a template made into records has in
// its place: its record can't leave it out
bool mayBeParameter(std::string_view const word) {
	double number{0.};
	return word.find("(p") != std::string_view::npos || streamRead(word, number, false);
}

// the place of a node as state_serializer reads it, its three numbers after the header (doubles)
std::string placeCanonical(std::size_t const place, std::string_view const word) {
	return place >= 5 && place < 8 ? readAs<double>(word) : std::string{word};
}

// the words of a statement as a reader takes them
class Cursor {
public:
	Cursor(std::vector<std::string> const &words, std::size_t const first, std::vector<std::size_t> *dropped = nullptr) : m_words{words}, m_at{first}, m_dropped{dropped} {}
	bool More() const { return m_at < m_words.size(); }
	// the words left
	std::size_t Left() const { return m_words.size() - std::min(m_at, m_words.size()); }
	std::string Lower() const { return More() ? Lowered(m_words[m_at]) : std::string{}; }
	// the next word: false past the end (a value missing)
	bool Take(std::string &word) {
		if (false == More())
			return false;
		word = m_words[m_at++];
		return true;
	}
	// the next word as a number the parser reads it as (streamRead()), or a text of parameters of a template (-(p6) as the definitions of
	// the prefabs are read into records), which is read from its text once it is put together
	std::string Number(Scalar &value) {
		if (false == More())
			return missing;
		std::string_view const word{m_words[m_at++]};
		if (auto slot{world_source_record::SlotOfWord(word)}; slot.has_value() && std::holds_alternative<world_source_record::TextTemplate>(*slot)) {
			value = std::move(*slot);
			return {};
		}
		double number{0.};
		if (false == streamRead(word, number))
			return odd_number;
		value = number;
		return {};
	}
	// the next word, which the game passes over
	void Drop() {
		if (m_dropped != nullptr)
			m_dropped->push_back(m_at);
		++m_at;
	}
	// the word taken last, which the game passes over
	void DropTaken() const {
		if (m_dropped != nullptr && m_at > 0)
			m_dropped->push_back(m_at - 1);
	}

private:
	std::vector<std::string> const &m_words;
	std::size_t m_at;
	std::vector<std::size_t> *m_dropped;
};

// the next numbers of the cursor, the values of a field each
std::string numbers(Cursor &cursor, std::vector<Value> &values, std::size_t const count) {
	for (std::size_t number = 0; number < count; ++number) {
		Scalar value;
		if (auto failure{cursor.Number(value)}; false == failure.empty())
			return failure;
		values.push_back(Value{true, {std::move(value)}, {}, {}});
	}
	return {};
}

// the next numbers of the cursor, onto a list of vertices: a text of parameters as a slot, 0 in its place
std::string vertexNumbers(Cursor &cursor, Value &into, std::size_t const count) {
	for (std::size_t number = 0; number < count; ++number) {
		Scalar value;
		if (auto failure{cursor.Number(value)}; false == failure.empty())
			return failure;
		if (auto *made{std::get_if<world_source_record::TextTemplate>(&value)}; made != nullptr)
			into.numberSlots.push_back({into.numbers.size(), std::move(*made)});
		into.numbers.push_back(std::holds_alternative<double>(value) ? std::get<double>(value) : 0.);
	}
	return {};
}

std::string wordOf(Value const &value) {
	return world_source_record::Word(value.items.front());
}

// the form of the word among the forms, false if none
template <std::size_t Count> bool formOf(std::array<Form, Count> const &forms, std::string_view const name, std::uint32_t &form) {
	auto const lower{Lowered(name)};
	auto const found{std::ranges::find_if(forms, [&lower](Form const &each) { return each.name == lower; })};
	form = static_cast<std::uint32_t>(found - forms.begin());
	return found != forms.end();
}

// the header of a node: node, its ranges, its name and its type, which the reader checks; the empty string on success
template <std::size_t Count>
std::string readHeader(std::vector<std::string> const &words, std::size_t const least, std::array<Form, Count> const &forms, Record &record) {
	if (words.size() < least || Lowered(words.front()) != "node" || false == formOf(forms, words[4], record.form))
		return "not a node of its type of its words";
	Cursor cursor{words, 1};
	record.values.clear();
	if (auto failure{numbers(cursor, record.values, 2)}; false == failure.empty())
		return failure;
	record.values.push_back(TextValue(words[3]));
	return {};
}

// the words of the header of the node
template <std::size_t Count> std::vector<std::string> headerWords(Record const &record, std::array<Form, Count> const &forms) {
	return {"node", wordOf(record.values[0]), wordOf(record.values[1]), wordOf(record.values[2]), std::string{forms[record.form].name}};
}

constexpr auto range_max{Measured(MakeField("range max", FieldKind::real, "how far from the camera it is seen at most; -1 for any distance"), "m")};
constexpr auto range_min{Measured(MakeField("range min", FieldKind::real, "how far from the camera it is seen at least"), "m")};
constexpr auto node_name{MakeField("name", FieldKind::text, "the name of the node; none for none")};
constexpr Field coordinate(std::string_view const name, std::string_view const help) {
	return Measured(MakeField(name, FieldKind::real, help), "m");
}
constexpr Field angle(std::string_view const name, std::string_view const help) {
	return Measured(MakeField(name, FieldKind::real, help), "deg");
}
constexpr Field colour(std::string_view const name) {
	return MakeField(name, FieldKind::real, "a part of the colour, usually 0 to 255");
}

// the triangles (scene::shape_node::import_from())
constexpr std::array<std::string_view, 3> colour_words{"ambient:", "diffuse:", "specular:"};
constexpr std::array colour_members{world_source_record::Choosing("colour", colour_words, "which colour of the material"), colour("red"), colour("green"),
                                    colour("blue")};
constexpr std::array shape_vertex{coordinate("x", "where the vertex is"),
                                  coordinate("y", "where the vertex is"),
                                  coordinate("z", "where the vertex is"),
                                  MakeField("normal x", FieldKind::real, "the normal of the vertex; 0 0 0 for one made of the triangle"),
                                  MakeField("normal y", FieldKind::real, "the normal of the vertex"),
                                  MakeField("normal z", FieldKind::real, "the normal of the vertex"),
                                  MakeField("u", FieldKind::real, "the texture coordinate across"),
                                  MakeField("v", FieldKind::real, "the texture coordinate along")};
constexpr std::array shape_fields{range_max,
                                  range_min,
                                  node_name,
                                  Optional(Listed(Grouping("material", colour_members, "the colours of the material, after the word material; none without the word"))),
                                  MakeField("texture", FieldKind::text, "the material (.mat) or the texture of the triangles, in the folder of the textures"),
                                  Grouping("vertices", shape_vertex, "the vertices: three of each triangle, or a strip or a fan of them by the form", FieldKind::vertices)};
constexpr std::array shape_forms{Form{"triangles", shape_fields}, Form{"triangle_strip", shape_fields}, Form{"triangle_fan", shape_fields}};

std::string readMaterial(Cursor &cursor, Value &material) {
	std::string word;
	cursor.Take(word);
	material = Value{true, {}, {}, {}};
	while (cursor.Lower() != "endmaterial") {
		if (false == cursor.More())
			return missing;
		auto const found{std::ranges::find(colour_words, cursor.Lower())};
		if (found == colour_words.end()) {
			// importLighting() passes over it
			cursor.Drop();
			continue;
		}
		cursor.Take(word);
		auto &group{material.groups.emplace_back(1, WholeValue(found - colour_words.begin()))};
		if (auto failure{numbers(cursor, group, 3)}; false == failure.empty())
			return failure;
	}
	cursor.Take(word);
	return {};
}

std::string readShape(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{readHeader(words, 7, shape_forms, record)}; false == failure.empty())
		return failure;
	Cursor cursor{words, 5, &dropped};
	Value material{AbsentValue()};
	if (cursor.Lower() == "material") {
		if (auto failure{readMaterial(cursor, material)}; false == failure.empty())
			return failure;
	}
	std::string texture;
	if (false == cursor.Take(texture))
		return missing;
	Value vertices{true, {}, {}, {}};
	std::string separator;
	do {
		if (auto failure{vertexNumbers(cursor, vertices, shape_vertex.size())}; false == failure.empty())
			return failure;
		// the word after a vertex: endtri, or any other the game passes over. a number there puts the vertices out of step
		if (false == cursor.Take(separator))
			return missing;
		if (Lowered(separator) != "endtri" && mayBeParameter(separator))
			return "a number between two vertices: they are out of step";
	} while (Lowered(separator) != "endtri");
	if (cursor.More())
		return "words after its endtri";
	record.values.push_back(std::move(material));
	record.values.push_back(TextValue(texture));
	record.values.push_back(std::move(vertices));
	return {};
}

std::vector<std::string> shapeWords(Record const &record) {
	auto words{headerWords(record, shape_forms)};
	if (auto const &material{record.values[3]}; material.present) {
		words.emplace_back("material");
		for (auto const &group : material.groups) {
			words.emplace_back(colour_words[static_cast<std::size_t>(std::get<std::int64_t>(group[0].items.front()))]);
			for (std::size_t part = 1; part < 4; ++part)
				words.push_back(wordOf(group[part]));
		}
		words.emplace_back("endmaterial");
	}
	words.push_back(wordOf(record.values[4]));
	auto const &vertices{record.values[5]};
	auto const &numbers{vertices.numbers};
	std::size_t slot{0};
	for (std::size_t index = 0; index < numbers.size(); ++index) {
		words.push_back(world_source_record::NumberWord(vertices, index, slot));
		if (index % shape_vertex.size() == shape_vertex.size() - 1)
			words.emplace_back(index + 1 == numbers.size() ? "endtri" : "end");
	}
	return words;
}

// the word after a vertex as the game reads it: any but endtri the same
std::string shapeCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	auto const &material{record.values[3]};
	auto const groups{material.present ? material.groups.size() : 0};
	auto const first{5 + (material.present ? 2 + 4 * groups : 0) + 1};
	if (place < first) {
		// the colours of the material, three numbers (floats) after each of its words
		auto const colour{material.present && place > 6 && place < 6 + 4 * groups && (place - 6) % 4 != 0};
		return colour ? readAs<float>(word) : std::string{word};
	}
	auto const component{(place - first) % (shape_vertex.size() + 1)};
	if (component == shape_vertex.size())
		return Lowered(word) == "endtri" ? std::string{word} : "end";
	// the position is read as doubles, the normal and the texture coordinates as floats
	return component < 3 ? readAs<double>(word) : readAs<float>(word);
}

// the lines (scene::lines_node::import_from())
constexpr std::array line_vertex{coordinate("x", "where the point is"), coordinate("y", "where the point is"), coordinate("z", "where the point is")};
constexpr std::array lines_fields{range_max,
                                  range_min,
                                  node_name,
                                  colour("red"),
                                  colour("green"),
                                  colour("blue"),
                                  Measured(MakeField("width", FieldKind::real, "the width of the lines, usually up to 30; the driver draws a wider one at the widest it can"), "px"),
                                  Grouping("points", line_vertex, "the points: two of each line, or a strip or a loop of them by the form", FieldKind::vertices)};
constexpr std::array lines_forms{Form{"lines", lines_fields}, Form{"line_strip", lines_fields}, Form{"line_loop", lines_fields}};

std::string readLines(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (auto failure{readHeader(words, 13, lines_forms, record)}; false == failure.empty())
		return failure;
	if (Lowered(words.back()) != "endline" || (words.size() - 10) % line_vertex.size() != 0)
		return "not a whole number of points";
	Cursor cursor{words, 5};
	if (auto failure{numbers(cursor, record.values, 4)}; false == failure.empty())
		return failure;
	Value points{true, {}, {}, {}};
	if (auto failure{vertexNumbers(cursor, points, words.size() - 10)}; false == failure.empty())
		return failure;
	record.values.push_back(std::move(points));
	return {};
}

std::vector<std::string> linesWords(Record const &record) {
	auto words{headerWords(record, lines_forms)};
	for (std::size_t index = 3; index < 7; ++index)
		words.push_back(wordOf(record.values[index]));
	auto const &points{record.values[7]};
	std::size_t slot{0};
	for (std::size_t index = 0; index < points.numbers.size(); ++index)
		words.push_back(world_source_record::NumberWord(points, index, slot));
	words.emplace_back("endline");
	return words;
}

// the model instances (TAnimModel::Load())
constexpr std::array angles_members{angle("x", "about the x axis"), angle("y", "about the y axis"), angle("z", "about the z axis")};
constexpr std::array scale_members{MakeField("x", FieldKind::real, "the scale along x, 1 as it is; a negative one mirrors it"),
                                   MakeField("y", FieldKind::real, "the scale along y"), MakeField("z", FieldKind::real, "the scale along z")};
constexpr std::array model_fields{range_max,
                                  range_min,
                                  node_name,
                                  coordinate("x", "where the model is"),
                                  coordinate("y", "where the model is"),
                                  coordinate("z", "where the model is"),
                                  angle("angle", "the turn about the vertical"),
                                  MakeField("model", FieldKind::text, "the model file (.t3d, .e3d), in the folder of the models"),
                                  MakeField("skin", FieldKind::text, "the replaceable skin; none for the model's own"),
                                  Optional(Listed(MakeField("lights", FieldKind::real, "the state of each light, after the word lights: 0 off, 1 on, a fraction blinks"))),
                                  Optional(Listed(MakeField("light colours", FieldKind::text, "the colour of each light, after the word lightcolors: RGB in hexadecimal, -1 the model's own"))),
                                  Optional(Grouping("angles", angles_members, "the turn about each axis, after the word angles; none without it")),
                                  Optional(Grouping("scale", scale_members, "the scale along each axis, after the word scale; none without it")),
                                  MakeField("no transition", FieldKind::flag, "notransition: the lights of the model switch at once, not fading from one state to the other")};
constexpr std::array model_forms{Form{"model", model_fields}};

bool modelKeyword(std::string_view const word) {
	return word == "endmodel" || word == "lights" || word == "lightcolors" || word == "angles" || word == "scale" || word == "notransition";
}

// the options of a model after its skin, read as the loop of TAnimModel::Load() reads them
struct ModelOptions {
	Value lights{AbsentValue()};
	Value colours{AbsentValue()};
	Value angles{AbsentValue()};
	Value scale{AbsentValue()};
	bool notransition{false};

	// the values of lights or lightcolors up to the keyword which ends them, which becomes the token
	static std::string List(Cursor &cursor, Value &into, std::string &token, bool const isNumber) {
		if (into.present)
			return std::format("{} twice", token);
		into = Value{true, {}, {}, {}};
		while (cursor.More() && false == modelKeyword(cursor.Lower())) {
			std::string value;
			cursor.Take(value);
			double state{0.};
			// read as std::stof() reads it, the number at its start; a word without one keeps the state the light had
			if (isNumber && false == streamRead(std::string_view{value}, state, false))
				return odd_number;
			into.items.push_back(isNumber ? Scalar{state} : Scalar{value});
		}
		if (false == cursor.Take(token))
			return missing;
		token = Lowered(token);
		return {};
	}

	static std::string Group(Cursor &cursor, Value &into, std::string_view const token) {
		if (into.present)
			return std::format("{} twice", token);
		into = Value{true, {}, {{}}, {}};
		return numbers(cursor, into.groups.front(), 3);
	}

	// one turn of the loop; done when the token is endmodel
	std::string Step(Cursor &cursor, bool &done) {
		std::string token;
		if (false == cursor.Take(token))
			return missing;
		token = Lowered(token);
		std::string failure;
		if (token == "lights")
			failure = List(cursor, lights, token, true);
		if (failure.empty() && token == "lightcolors")
			failure = List(cursor, colours, token, false);
		if (false == failure.empty())
			return failure;
		if (token == "angles")
			return Group(cursor, angles, token);
		if (token == "scale")
			return Group(cursor, scale, token);
		if (token == "notransition") {
			if (std::exchange(notransition, true))
				return "notransition twice";
			return {};
		}
		done = token == "endmodel";
		if (done)
			return {};
		// lights after lightcolors, or another word, which the game passes over; one which may be a parameter stays
		if (mayBeParameter(token))
			return std::format("the word \"{}\", which the game passes over and which may stand for a parameter", token);
		cursor.DropTaken();
		return {};
	}
};

std::string readModel(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{readHeader(words, 12, model_forms, record)}; false == failure.empty())
		return failure;
	Cursor cursor{words, 5};
	if (auto failure{numbers(cursor, record.values, 4)}; false == failure.empty())
		return failure;
	record.values.push_back(TextValue(words[9]));
	record.values.push_back(TextValue(words[10]));
	Cursor options{words, 11, &dropped};
	ModelOptions read;
	for (auto done{false}; false == done;) {
		if (auto failure{read.Step(options, done)}; false == failure.empty())
			return failure;
	}
	if (options.More())
		return "words after its endmodel";
	record.values.push_back(std::move(read.lights));
	record.values.push_back(std::move(read.colours));
	record.values.push_back(std::move(read.angles));
	record.values.push_back(std::move(read.scale));
	record.values.push_back(WholeValue(read.notransition ? 1 : 0));
	return {};
}

std::vector<std::string> modelWords(Record const &record) {
	auto words{headerWords(record, model_forms)};
	auto const &values{record.values};
	for (std::size_t index = 3; index < 9; ++index)
		words.push_back(wordOf(values[index]));
	std::array<std::string_view, 4> const keywords{"lights", "lightcolors", "angles", "scale"};
	for (std::size_t option = 0; option < keywords.size(); ++option) {
		auto const &value{values[9 + option]};
		if (false == value.present)
			continue;
		words.emplace_back(keywords[option]);
		for (auto const &item : value.items)
			words.push_back(world_source_record::Word(item));
		for (auto const &group : value.groups) {
			for (auto const &part : group)
				words.push_back(wordOf(part));
		}
	}
	if (std::get<std::int64_t>(values[13].items.front()) != 0)
		words.emplace_back("notransition");
	words.emplace_back("endmodel");
	return words;
}

// the sounds (state_serializer::deserialize_sound(), sound_source::deserialize())
constexpr std::array sound_fields{range_max,
                                  range_min,
                                  node_name,
                                  coordinate("x", "where the sound is"),
                                  coordinate("y", "where the sound is"),
                                  coordinate("z", "where the sound is"),
                                  MakeField("file", FieldKind::text, "the sound file, in the folder of the sounds")};
constexpr std::array sound_forms{Form{"sound", sound_fields}};

std::string readSound(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (auto failure{readHeader(words, 10, sound_forms, record)}; false == failure.empty())
		return failure;
	Cursor cursor{words, 5};
	if (auto failure{numbers(cursor, record.values, 3)}; false == failure.empty())
		return failure;
	auto const file{Lowered(words[8])};
	if (file == "[" || file == "{" || file == "endsound")
		return "a random set of sound files, a block of a sound or no file";
	record.values.push_back(TextValue(words[8]));
	// what is between the file and endsound the game passes over (skip_until()); a word which may stand for a parameter stays
	for (std::size_t place = 9; place + 1 < words.size(); ++place) {
		if (mayBeParameter(words[place]))
			return std::format("the word \"{}\", which the game passes over and which may stand for a parameter", words[place]);
		dropped.push_back(place);
	}
	return Lowered(words.back()) == "endsound" ? std::string{} : missing;
}

std::vector<std::string> soundWords(Record const &record) {
	auto words{headerWords(record, sound_forms)};
	for (std::size_t index = 3; index < 7; ++index)
		words.push_back(wordOf(record.values[index]));
	words.emplace_back("endsound");
	return words;
}

// the event launchers (TEventLauncher::Load())
constexpr std::array condition_members{Naming("cell", "memory cell", "the memory cell compared"),
                                       Optional(MakeField("text", FieldKind::text, "the text it is compared to; none for *")),
                                       Optional(MakeField("value 1", FieldKind::real, "the first value it is compared to; none for *")),
                                       Optional(MakeField("value 2", FieldKind::real, "the second value it is compared to; none for *"))};
constexpr std::array launcher_fields{
    range_max,
    range_min,
    node_name,
    coordinate("x", "where the launcher is"),
    coordinate("y", "where the launcher is"),
    coordinate("z", "where the launcher is"),
    Measured(MakeField("radius", FieldKind::real, "how near a vehicle launches it; a negative one launches it anywhere"), "m"),
    MakeField("key", FieldKind::text, "the key which launches it, a letter or a key code, radio_call1 or radio_call3; none for none"),
    MakeField("time", FieldKind::real, "positive: the hour and minute it launches at (hhmm); negative: launched again after so many seconds; 0 never by time"),
    Naming("event 1", "event", "the event launched"),
    Optional(Naming("event 2", "event", "the event launched with the condition failing; none without one")),
    Optional(Grouping("condition", condition_members, "launched only with the cell holding these, after the word condition; none without it")),
    MakeField("train triggered", FieldKind::flag, "traintriggered: launched by a train only")};
constexpr std::array launcher_forms{Form{"eventlauncher", launcher_fields}};

bool launcherWord(std::string_view const word) {
	return word == "end" || word == "condition" || word == "traintriggered";
}

// a word of the condition: * none, else a text or a number
std::string conditionValue(Cursor &cursor, Value &into, bool const isNumber) {
	std::string value;
	if (false == cursor.Take(value))
		return missing;
	if (value == "*") {
		into = AbsentValue();
		return {};
	}
	double number{0.};
	if (isNumber && false == world_source_record::PlainNumber(value, number))
		return odd_number;
	into = isNumber ? RealValue(number) : TextValue(value);
	return {};
}

std::string readCondition(Cursor &cursor, Value &condition) {
	condition = Value{true, {}, {{}}, {}};
	auto &group{condition.groups.front()};
	group.resize(condition_members.size());
	std::string cell;
	if (false == cursor.Take(cell))
		return missing;
	group[0] = TextValue(cell);
	for (std::size_t part = 1; part < 4; ++part) {
		if (auto failure{conditionValue(cursor, group[part], part > 1)}; false == failure.empty())
			return failure;
	}
	return {};
}

std::string readLauncher(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (auto failure{readHeader(words, 13, launcher_forms, record)}; false == failure.empty())
		return failure;
	Cursor cursor{words, 5};
	if (auto failure{numbers(cursor, record.values, 4)}; false == failure.empty())
		return failure;
	record.values.push_back(TextValue(words[9]));
	Cursor rest{words, 10};
	if (auto failure{numbers(rest, record.values, 1)}; false == failure.empty())
		return failure;
	std::string token;
	rest.Take(token);
	record.values.push_back(TextValue(token));
	if (false == rest.Take(token))
		return missing;
	if (launcherWord(Lowered(token)))
		record.values.push_back(AbsentValue());
	else {
		record.values.push_back(TextValue(token));
		if (false == rest.Take(token))
			return missing;
	}
	Value condition{AbsentValue()};
	if (Lowered(token) == "condition") {
		if (auto failure{readCondition(rest, condition)}; false == failure.empty())
			return failure;
		if (false == rest.Take(token))
			return missing;
	}
	record.values.push_back(std::move(condition));
	// traintriggered ends what Load() reads, the end after it is the loader's
	auto const triggered{Lowered(token) == "traintriggered"};
	if (triggered && false == rest.Take(token))
		return missing;
	// the word which ends it, end, or another the game takes for it (endevent); one which may be a parameter stays
	if (rest.More() || (Lowered(token) != "end" && (triggered || mayBeParameter(token))))
		return "a word the game passes over, or reads after the launcher";
	// any other word the game takes for the end too, but that's a statement's first word lost: the record would write end there
	if (false == Lowered(token).starts_with("end"))
		return "its end missing: the game takes the next word for it";
	record.values.push_back(WholeValue(triggered ? 1 : 0));
	return {};
}

std::vector<std::string> launcherWords(Record const &record) {
	auto words{headerWords(record, launcher_forms)};
	auto const &values{record.values};
	for (std::size_t index = 3; index < 10; ++index)
		words.push_back(wordOf(values[index]));
	if (values[10].present)
		words.push_back(wordOf(values[10]));
	if (values[11].present) {
		auto const &group{values[11].groups.front()};
		words.emplace_back("condition");
		words.push_back(wordOf(group[0]));
		for (std::size_t part = 1; part < 4; ++part)
			words.push_back(group[part].present ? wordOf(group[part]) : std::string{"*"});
	}
	if (std::get<std::int64_t>(values[12].items.front()) != 0)
		words.emplace_back("traintriggered");
	words.emplace_back("end");
	return words;
}

// the isolated circuits (state_serializer::deserialize_isolated()) and the terrain directive (deserialize_terrain()): a name or a list
// of words up to the end word
constexpr std::array isolated_fields{MakeField("name", FieldKind::text, "the name of the circuit"), Listed(Naming("tracks", "track", "the tracks of the circuit"))};
constexpr std::array isolated_forms{Form{"isolated", isolated_fields}};
constexpr std::array terrain_fields{Listed(MakeField("files", FieldKind::text, "the terrain files (.txtf, .btf, .sbt), in the folder of the sceneries"))};
constexpr std::array terrain_forms{Form{"terrain", terrain_fields}};
// an area (state_serializer::deserialize_area()): the circuit which the circuits after it belong to; the heightmap terrain
// (deserialize_heightmapterrain()): its name, the first word, or none for the name of the scenery file
constexpr std::array area_fields{Naming("parent", "isolated circuit", "the circuit the others belong to"),
                                 Listed(Naming("children", "isolated circuit", "the circuits which belong to it"))};
constexpr std::array area_forms{Form{"area", area_fields}};
constexpr std::array heightmap_fields{Listed(MakeField("words", FieldKind::text, "the name of the terrain in terrain/ of the simulator, the first word; none for the name of the scenery file"))};
constexpr std::array heightmap_forms{Form{"heightmap_terrain", heightmap_fields}};
// a condition of the old builds (cond !renamedevents endcond, linia61/ruch2011.ctr): this one has no cond, so the loader reads each of
// its words as an unknown one ("unexpected token"); the record keeps them so that it reads as before
constexpr std::array condition_fields{Listed(MakeField("words", FieldKind::text, "the condition, which the old builds read; this one passes over it"))};
constexpr std::array condition_forms{Form{"cond", condition_fields}};

// the words between the keyword and the end word, the first one a field of its own where named
std::string readList(std::vector<std::string> const &words, Record &record, std::string_view const keyword, std::string_view const end, bool const named) {
	auto const least{named ? std::size_t{3} : std::size_t{2}};
	if (words.size() < least || Lowered(words.front()) != keyword || Lowered(words.back()) != end)
		return "not a statement of its words";
	record.form = 0;
	record.values.clear();
	if (named)
		record.values.push_back(TextValue(words[1]));
	Value list{true, {}, {}, {}};
	for (auto place{least - 1}; place + 1 < words.size(); ++place)
		list.items.emplace_back(words[place]);
	record.values.push_back(std::move(list));
	return {};
}

std::vector<std::string> listWords(Record const &record, std::string_view const keyword, std::string_view const end) {
	std::vector<std::string> words{std::string{keyword}};
	for (auto const &value : record.values) {
		for (auto const &item : value.items)
			words.push_back(world_source_record::Word(item));
	}
	words.emplace_back(end);
	return words;
}

std::string readIsolated(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	return readList(words, record, "isolated", "endisolated", true);
}
std::vector<std::string> isolatedWords(Record const &record) {
	return listWords(record, "isolated", "endisolated");
}
std::string readTerrain(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	return readList(words, record, "terrain", "endterrain", false);
}
std::vector<std::string> terrainWords(Record const &record) {
	return listWords(record, "terrain", "endterrain");
}
std::string readArea(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	return readList(words, record, "area", "endarea", true);
}
std::vector<std::string> areaWords(Record const &record) {
	return listWords(record, "area", "endarea");
}
std::string readHeightmap(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	return readList(words, record, "heightmap_terrain", "endheightmap_terrain", false);
}
std::vector<std::string> heightmapWords(Record const &record) {
	return listWords(record, "heightmap_terrain", "endheightmap_terrain");
}
std::string readCondition(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	// the loader reads each word alone: one which begins a statement would be read as that statement
	if (words.size() > 2 && std::ranges::any_of(words | std::views::drop(1) | std::views::take(words.size() - 2), world_source_record::LoaderReads))
		return "a word the loader begins a statement with";
	return readList(words, record, "cond", "endcond", false);
}
std::vector<std::string> conditionWords(Record const &record) {
	return listWords(record, "cond", "endcond");
}

// the placement of what follows (state_serializer::deserialize_origin(), _rotate(), _scale(), their ends and the groups)
constexpr std::array origin_fields{coordinate("x", "the shift along x, added to the one in force"), coordinate("y", "the shift along y"), coordinate("z", "the shift along z")};
constexpr std::array rotate_fields{angle("x", "the turn about x of what follows"), angle("y", "the turn about the vertical"), angle("z", "the turn about z")};
constexpr std::array scale_fields{MakeField("x", FieldKind::real, "the scale along x, times the one in force; 1 as it is, a negative one mirrors"),
                                  MakeField("y", FieldKind::real, "the scale along y"), MakeField("z", FieldKind::real, "the scale along z")};
constexpr std::array<Field, 0> no_fields{};
constexpr std::array placement_forms{Form{"origin", origin_fields}, Form{"endorigin", no_fields}, Form{"rotate", rotate_fields}, Form{"scale", scale_fields},
                                     Form{"endscale", no_fields},   Form{"group", no_fields},     Form{"endgroup", no_fields}};

std::string readPlacement(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.empty() || false == formOf(placement_forms, words.front(), record.form))
		return "not a placement of its words";
	auto const count{placement_forms[record.form].fields.size()};
	if (words.size() != count + 1)
		return missing;
	record.values.clear();
	Cursor cursor{words, 1};
	return numbers(cursor, record.values, count);
}

std::vector<std::string> placementWords(Record const &record) {
	std::vector<std::string> words{std::string{placement_forms[record.form].name}};
	for (auto const &value : record.values)
		words.push_back(wordOf(value));
	return words;
}

// the colour and the width of lines are read as floats, the points as doubles
std::string linesCanonical(Record const &, std::size_t const place, std::string_view const word) {
	if (place >= 5 && place < 9)
		return readAs<float>(word);
	if (place >= 9 && Lowered(word) != "endline")
		return readAs<double>(word);
	return std::string{word};
}

// whether the place of the statement of a model holds one of the numbers after angles or scale, which the game reads as floats
bool modelOptionNumber(Record const &record, std::size_t const place) {
	auto const &values{record.values};
	auto at{std::size_t{11}};
	for (std::size_t index = 9; index < 11; ++index) {
		if (values[index].present)
			at += 1 + values[index].items.size();
	}
	for (std::size_t index = 11; index < 13; ++index) {
		if (false == values[index].present)
			continue;
		if (place > at && place <= at + 3)
			return true;
		at += 4;
	}
	return false;
}

// whether the place of the statement of a model holds one of the states after lights, which the game reads as floats (std::stof())
bool modelLight(Record const &record, std::size_t const place) {
	auto const &lights{record.values[9]};
	return lights.present && place > 11 && place <= 11 + lights.items.size();
}

// the place of a model is read as doubles, its angle, its lights and the numbers of its angles and scale as floats
std::string modelCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	if (place == 8 || modelLight(record, place) || modelOptionNumber(record, place))
		return readAs<float>(word);
	return placeCanonical(place, word);
}

std::string soundCanonical(Record const &, std::size_t const place, std::string_view const word) {
	return placeCanonical(place, word);
}

// the place, the radius and the time of a launcher are read as doubles; the word which ends it, where no traintriggered is ahead, the
// game takes for end whatever it is
std::string launcherCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	auto const &values{record.values};
	auto const closing{12 + (values[10].present ? 1 : 0) + (values[11].present ? 5 : 0)};
	if (place == closing && std::get<std::int64_t>(values[12].items.front()) == 0)
		return "end";
	return place == 8 || place == 10 ? readAs<double>(word) : placeCanonical(place, word);
}

// origin is read as doubles, rotate and scale as floats
std::string placementCanonical(Record const &record, std::size_t const place, std::string_view const word) {
	if (place == 0)
		return std::string{word};
	return record.form == 0 ? readAs<double>(word) : readAs<float>(word);
}

// a shape or lines without a vertex: their statement would end with no endtri, or endline would be read for a number, and the game
// would read on into the statements after them
std::string verticesConsistent(Record const &record) {
	auto const &vertices{record.values.back()};
	return vertices.numbers.empty() ? "no vertices" : std::string{};
}

} // namespace

world_source_record::Type const &ModelType() {
	static world_source_record::Type const type{model_tag, 1, "model", "node", "model", model_forms, &readModel, &modelWords, &modelCanonical};
	return type;
}

world_source_record::Type const &ShapeType() {
	static world_source_record::Type const type{shape_tag, 1, "triangles", "node", "triangles triangle_strip triangle_fan", shape_forms, &readShape, &shapeWords, &shapeCanonical, &verticesConsistent};
	return type;
}

world_source_record::Type const &LinesType() {
	static world_source_record::Type const type{lines_tag, 1, "lines", "node", "lines line_strip line_loop", lines_forms, &readLines, &linesWords, &linesCanonical, &verticesConsistent};
	return type;
}

world_source_record::Type const &SoundType() {
	static world_source_record::Type const type{sound_tag, 1, "sound", "node", "sound", sound_forms, &readSound, &soundWords, &soundCanonical};
	return type;
}

world_source_record::Type const &LauncherType() {
	static world_source_record::Type const type{launcher_tag, 1, "event launcher", "node", "eventlauncher", launcher_forms, &readLauncher, &launcherWords, &launcherCanonical};
	return type;
}

world_source_record::Type const &IsolatedType() {
	static world_source_record::Type const type{isolated_tag, 1, "isolated circuit", "isolated", {}, isolated_forms, &readIsolated, &isolatedWords, nullptr};
	return type;
}

world_source_record::Type const &TerrainType() {
	static world_source_record::Type const type{terrain_tag, 1, "terrain", "terrain", {}, terrain_forms, &readTerrain, &terrainWords, nullptr};
	return type;
}

world_source_record::Type const &AreaType() {
	static world_source_record::Type const type{area_tag, 1, "area", "area", {}, area_forms, &readArea, &areaWords, nullptr};
	return type;
}

world_source_record::Type const &HeightmapTerrainType() {
	static world_source_record::Type const type{heightmap_tag, 1, "heightmap terrain", "heightmap_terrain", {}, heightmap_forms, &readHeightmap, &heightmapWords, nullptr};
	return type;
}

world_source_record::Type const &ConditionType() {
	static world_source_record::Type const type{condition_tag, 1, "condition of the old builds", "cond", {}, condition_forms, &readCondition, &conditionWords, nullptr};
	return type;
}

world_source_record::Type const &PlacementType() {
	static world_source_record::Type const type{
	    placement_tag, 1, "placement", "origin endorigin rotate scale endscale group endgroup", {}, placement_forms, &readPlacement, &placementWords, &placementCanonical};
	return type;
}

bool ReadShapeSource(world_load::Fields &values, scene::node_words::ShapeSource &shape) {
	if (values.Present()) {
		for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
			auto const colour{values.Integer()};
			// read one after another: the order of the arguments of a constructor isn't that of their evaluation
			auto const red{values.Float()};
			auto const green{values.Float()};
			auto const blue{values.Float()};
			if (colour < 0 || static_cast<std::size_t>(colour) >= colour_words.size())
				return false;
			shape.colours.emplace_back(std::string{colour_words[static_cast<std::size_t>(colour)]}, glm::vec3{red, green, blue});
		}
	}
	shape.texture = values.Lowered();
	// the count of broken bytes reserves nothing: the values run out first
	for (auto count{values.Vertices(shape_vertex.size())}; count > 0 && false == values.Failed(); --count) {
		auto &vertex{shape.vertices.emplace_back()};
		vertex.position.x = values.Real();
		vertex.position.y = values.Real();
		vertex.position.z = values.Real();
		vertex.normal.x = values.Float();
		vertex.normal.y = values.Float();
		vertex.normal.z = values.Float();
		vertex.texture.s = values.Float();
		vertex.texture.t = values.Float();
	}
	return true;
}

void ReadLinesSource(world_load::Fields &values, scene::node_words::LinesSource &lines) {
	lines.colour.r = values.Float();
	lines.colour.g = values.Float();
	lines.colour.b = values.Float();
	lines.width = values.Float();
	for (auto count{values.Vertices(line_vertex.size())}; count > 0 && false == values.Failed(); --count) {
		auto &point{lines.points.emplace_back()};
		point.position.x = values.Real();
		point.position.y = values.Real();
		point.position.z = values.Real();
	}
}

std::vector<std::string> ReadTerrainFiles(world_load::Fields &values) {
	std::vector<std::string> files;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		files.emplace_back(values.Lowered());
	return files;
}

std::vector<std::string> ReadHeightmapWords(world_load::Fields &values) {
	std::vector<std::string> words;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		words.emplace_back(values.Text());
	return words;
}

} // namespace world_source_scenery
