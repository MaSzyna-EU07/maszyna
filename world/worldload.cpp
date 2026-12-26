/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldload.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "utilities/workerpool.h"
#include "world/worldsource.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>

namespace world_load {

namespace {

// a part of a token as the parser reads it (cParser::readQuotes()): the quotes left out and what is between them kept as it is, the
// rest in lower case where Lowering is (its ASCII letters, as Lower()). Inside: whether the part begins inside quotes, as it is left
void appendAsRead(std::string &word, std::string_view const part, bool const lowering, bool &inside) {
	for (auto const letter : part) {
		if (letter == '"')
			inside = !inside;
		else if (lowering && false == inside && letter >= 'A' && letter <= 'Z')
			word.push_back(static_cast<char>(letter - 'A' + 'a'));
		else
			word.push_back(letter);
	}
}

// a whole number in groups of 7 bits, the lowest first (world_source_record::writeVarint())
std::uint64_t readVarint(world_source_binary::FieldReader &reader) {
	std::uint64_t value{0};
	for (auto shift = 0; shift < 64 && false == reader.Failed(); shift += 7) {
		auto const byte{reader.U8()};
		value |= static_cast<std::uint64_t>(byte & 0x7f) << shift;
		if ((byte & 0x80) == 0)
			return value;
	}
	return value;
}

// a number as world_source_record::writeNumber() writes it: the digits of its shortest form, twice that and its sign, then its exponent,
// zigzag. read as world_source_record::readNumber() reads it, with no text made on the heap
double readNumber(world_source_binary::FieldReader &reader) {
	auto const digits{readVarint(reader)};
	auto const zigzag{readVarint(reader)};
	auto const exponent{(zigzag & 1) != 0 ? -static_cast<std::int64_t>((zigzag + 1) / 2) : static_cast<std::int64_t>(zigzag / 2)};
	std::array<char, 48> text{};
	auto *at{text.data()};
	if ((digits & 1) != 0)
		*at++ = '-';
	at = std::to_chars(at, text.data() + text.size(), digits / 2).ptr;
	*at++ = 'e';
	at = std::to_chars(at, text.data() + text.size(), exponent).ptr;
	double value{0.};
	if (auto const [end, error]{std::from_chars(text.data(), at, value)}; error != std::errc{} || end != at)
		return std::numeric_limits<double>::quiet_NaN();
	return value;
}

template <typename Number_> void readWord(std::string_view const word, Number_ &into) {
	if (false == cParser::parseNumber(word, into)) {
		std::stringstream converter{std::string{word}};
		converter >> into;
	}
}

struct census_store {
	std::mutex lock;
	Census done;
};

census_store &census() {
	static census_store store;
	return store;
}

// a statement the text way makes: the text of a run, the statement made of a record no reader took, the directive of an instance of a
// prefab with its definition noted for the parser. the text is read by the parser as a scenery file holds it
class text_statement final : public Statement {
public:
	text_statement(Origin const &Where, std::string Words, std::uint32_t const Type) : Statement{Where}, text{std::move(Words)} { Statement::Tag(Type); }
	text_statement(Origin const &Where, world_source_prefab::Instance Instance)
	    : Statement{Where}, text{world_source_prefab::Directive(Instance)}, instance{std::move(Instance)} {}

	void Make(Context &Load) override {
		if (instance.has_value())
			world_source_prefab::Note(instance->file, instance->definition);
		MakeText(Load, text, Where());
	}
	bool Text() const override { return true; }

private:
	std::string text;
	std::optional<world_source_prefab::Instance> instance;
};

// the lines the text holds
std::size_t linesOf(std::string_view const text) {
	return static_cast<std::size_t>(std::ranges::count(text, '\n'));
}

// a record of the body of a definition of a prefab as a region file holds a record: its type, form and the bytes of its values; and the
// lines of the template ahead of it (from the end of the record before it) and inside its statement
struct body_record {
	std::uint32_t tag{0};
	std::uint32_t version{0};
	std::uint32_t form{0};
	std::string values;
	std::size_t linesAhead{0};
	std::size_t linesInside{0};
};

// the body of a definition of version 8 whose statements are records alone, and the hash of the text of its template
struct template_body {
	std::vector<body_record> records;
	std::uint64_t source{0};
	// the parameters of the definition as declared, with the values an instance without them takes (world_source_prefab::Declaration)
	std::vector<world_source_prefab::Declaration> declared;
};

// what the load read of the templates: the bodies of the definitions, by their files in the store (none where a definition has no
// body of records alone), and the hashes of the files of the templates on the disk, by their names (none where a file isn't there)
struct template_store {
	std::mutex lock;
	std::map<std::string, std::shared_ptr<template_body const>, std::less<>> bodies;
	std::map<std::string, std::optional<std::uint64_t>, std::less<>> files;
};

template_store &templates() {
	static template_store store;
	return store;
}

// the value kept for the key, made by Make (outside the lock: a value made twice at once is the same) where there is none yet
template <typename Value_, typename Make_> Value_ kept(std::map<std::string, Value_, std::less<>> &values, std::string const &key, Make_ const &make) {
	auto &store{templates()};
	{
		std::scoped_lock const lock{store.lock};
		if (auto const found{values.find(key)}; found != values.end())
			return found->second;
	}
	auto made{make()};
	std::scoped_lock const lock{store.lock};
	return values.try_emplace(key, std::move(made)).first->second;
}

// whether the text holds no word: white space and comments, as the parser reads it
bool passedOver(std::string const &text) {
	cParser parser{text, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	return parser.getToken<std::string>(false).empty();
}

// the record of the piece of a body as its type, form and values, the lines ahead of it given
body_record recordOf(world_source_record::Piece const &piece, std::size_t const ahead) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, *piece.record);
	auto const bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	body_record record;
	record.tag = reader.U32();
	record.version = reader.U32();
	record.form = reader.U32();
	record.linesAhead = ahead + linesOf(reader.Text());
	record.values = reader.Text();
	record.linesInside = piece.lineEnds.size();
	return record;
}

// the body of the definition in its file of the store: none where it can't be read, isn't of records, or includes other templates
std::shared_ptr<template_body const> readBody(std::string const &file, std::uint64_t const definition) {
	std::string packed;
	world_source_prefab::Definition read;
	if (false == world_source::ReadBytes(file, packed) || false == world_source_prefab::Unpack(packed, definition, read).empty() || read.body.empty()
	    || false == read.nested.empty())
		return nullptr;
	std::vector<world_source_record::Piece> pieces;
	if (false == world_source_prefab_records::UnpackBody(read.body, pieces).empty())
		return nullptr;
	auto body{std::make_shared<template_body>()};
	body->source = read.source;
	body->declared = read.declared;
	std::size_t ahead{0};
	for (auto const &piece : pieces) {
		if (piece.record.has_value()) {
			body->records.push_back(recordOf(piece, ahead));
			ahead = 0;
			continue;
		}
		if (piece.instance.has_value() || false == passedOver(piece.text))
			return nullptr;
		ahead += linesOf(piece.text);
	}
	return body;
}

// the hash of the file on the disk, none where it isn't there
std::optional<std::uint64_t> hashOnDisk(std::string const &name) {
	std::string bytes;
	if (false == world_source::ReadBytes(FileOnDiskQuiet(name), bytes))
		return std::nullopt;
	return world_source_prefab::Hash(bytes);
}

// an instance of a prefab made of the records of the body of its definition, read by the readers of their types with the values of its
// parameters in their slots: what the parser makes of the directive, the template read from the disk or from the definition
class instance_statement final : public Statement {
public:
	instance_statement(Origin const &Where, world_source_prefab::Instance Instance, std::string Name, bool const OnDisk)
	    : Statement{Where}, instance{std::move(Instance)}, name{std::move(Name)}, onDisk{OnDisk} {}

	void Make(Context &Load) override {
		world_source_prefab::Note(instance.file, instance.definition);
		if (false == readByParser()) {
			MakeText(Load, world_source_prefab::Directive(instance), Where());
			return;
		}
		TemplateGroup(true);
		for (auto const &statement : statements) {
			Count(statement->Tag(), true);
			statement->Make(Load);
		}
		TemplateGroup(false);
	}

	world_source_prefab::Instance const &Instance() const { return instance; }
	// the file of the template as the parser names it, which the origins of the statements view
	std::string const &Name() const { return name; }
	std::vector<std::unique_ptr<Statement>> statements;

private:
	// whether the parser reads the template of this definition: the file on the disk, which is its text; or, where the file isn't
	// there, the definition noted first for it (cParser::StoredThere(), which logs what the text way logs of it and makes no text)
	bool readByParser() const {
		if (onDisk)
			return true;
		return world_source_prefab::Noted(instance.file) == instance.definition && cParser::StoredThere(name);
	}

	world_source_prefab::Instance instance;
	std::string name;
	bool onDisk{false};
};

// the words of the parameters of the instance, as world_source_prefab_records::Instantiate() puts them in: those it gives, then up to
// the last one declared, the value declared for none, else none as the parser puts it, or (pN) as written where it gives none at all
std::vector<std::string> wordsOf(template_body const &body, std::vector<std::string> const &given) {
	std::uint32_t highest{0};
	for (auto const &declaration : body.declared)
		highest = std::max(highest, declaration.number);
	auto words{given};
	for (auto number{static_cast<std::uint32_t>(words.size()) + 1}; number <= highest; ++number)
		words.push_back(given.empty() ? std::format("(p{})", number) : std::string{"none"});
	for (auto const &declaration : body.declared) {
		if (declaration.number > given.size() && declaration.fallback.has_value())
			words[declaration.number - 1] = *declaration.fallback;
	}
	return words;
}

// the statements of the records of the body, read with the values of the parameters of the instance in their slots: false where a
// record has no reader, or its reader doesn't take it, or its fields are broken
bool readBodyRecords(template_body const &body, instance_statement &instance, Origin const &where) {
	auto const parameters{wordsOf(body, instance.Instance().parameters)};
	// a parameter the instance doesn't give: none, as the parser puts it; (pN) as written where the instance gives none at all
	auto *const missing{instance.Instance().parameters.empty() ? nullptr : +[](std::uint32_t) { return std::string{"none"}; }};
	Origin inside{where};
	inside.templateFile = instance.Name();
	inside.templateLine = 1;
	for (auto const &record : body.records) {
		inside.templateLine += record.linesAhead;
		auto const reader{ReaderOf(record.tag)};
		auto const *type{world_source_record::FindType(record.tag)};
		if (reader == nullptr || type == nullptr || record.version > type->version)
			return false;
		Fields values{record.values, parameters, missing};
		auto statement{reader(record.form, record.version, values, inside)};
		if (statement == nullptr || values.Failed())
			return false;
		statement->Tag(record.tag);
		instance.statements.push_back(std::move(statement));
		inside.templateLine += record.linesInside;
	}
	return true;
}

// whether treegenx.classic rewrites the template of the file (the lowered name, as the directive gives it) into a tree of TreeGenX: one
// of the files trees::classic_tree_node() takes. the text way then asks the rewriting, which takes or leaves the instance by its values
bool rewrittenTree(std::string_view const lowered) {
	if (false == Global.treegenx_classic)
		return false;
	auto const name{lowered.substr(lowered.find_last_of('/') + 1)};
	return name == "tree.inc" || name == "treesmall.inc" || name == "treebig.inc";
}

// the instance made of the records of its definition, where the parser would read the template of that definition and the loader
// reads all of them; none otherwise, so that it goes the text way: the traction left out with loadtraction off, a file other than a
// template (.inc) or a template of the trackbeds of the switches, a classic tree which treegenx.classic rewrites (the files of
// trees::classic_tree_node()), a definition which isn't of records alone, a file on the disk which isn't its text
std::unique_ptr<Statement> instanceOfRecords(world_source_prefab::Instance &instance, Origin const &where) {
	auto file{instance.file};
	replace_slashes(file);
	auto const lowered{Lower(file)};
	if (instance.traction || false == lowered.ends_with(".inc") || (Global.CreateSwitchTrackbeds && lowered.starts_with("zwr")) || rewrittenTree(lowered))
		return nullptr;
	auto &store{templates()};
	auto const stored{world_source_prefab::StoreName(Global.asCurrentSceneryPath, instance.definition)};
	auto const body{kept(store.bodies, stored, [&stored, &instance]() { return readBody(FileOnDiskQuiet(stored), instance.definition); })};
	if (body == nullptr)
		return nullptr;
	auto name{Global.asCurrentSceneryPath + file};
	auto const onDisk{kept(store.files, name, [&name]() { return hashOnDisk(name); })};
	if (onDisk.has_value() && *onDisk != body->source)
		return nullptr;
	auto made{std::make_unique<instance_statement>(where, instance, std::move(name), onDisk.has_value())};
	if (false == readBodyRecords(*body, *made, where))
		return nullptr;
	return made;
}

// the record which begins at the reader as its statement: by the reader of its type, else made into text
std::unique_ptr<Statement> readRecord(world_source_binary::FieldReader &fields, Origin const &where, std::string &failure) {
	auto const start{fields};
	auto const tag{fields.U32()};
	auto const version{fields.U32()};
	auto const form{fields.U32()};
	static_cast<void>(fields.Text());
	auto const values{fields.Text()};
	if (fields.Failed()) {
		failure = "its fields are broken";
		return nullptr;
	}
	if (auto const reader{ReaderOf(tag)}; reader != nullptr) {
		if (auto const *type{world_source_record::FindType(tag)}; type != nullptr && version <= type->version) {
			Fields read{values};
			if (auto statement{reader(form, version, read, where)}; statement != nullptr) {
				if (read.Failed()) {
					failure = std::format("the fields of a record of the type {} are broken", type->name);
					return nullptr;
				}
				statement->Tag(tag);
				return statement;
			}
		}
	}
	auto again{start};
	world_source_record::Record record;
	failure = world_source_record::Read(again, record);
	if (false == failure.empty())
		return nullptr;
	// the lines of its lead are counted already: the text starts with the statement, on the line of the place
	record.lead.clear();
	return std::make_unique<text_statement>(where, world_source_record::Statement(record), tag);
}

// a piece of a run of a region file of version 6 to 8 into the run: its statement, the line of the next one counted on. the empty string, or
// why the piece can't be read
std::string readPiece(world_source_binary::FieldReader &fields, ReadRegion::Run &run, Origin &where) {
	auto const kind{fields.U8()};
	if (kind == 0) {
		auto const text{fields.Text()};
		// white space and comments make nothing: no statement
		if (text.find_first_not_of(" \t\r\n") != std::string_view::npos && false == passedOver(std::string{text}))
			run.statements.push_back(std::make_unique<text_statement>(where, std::string{text}, 0));
		where.line += linesOf(text);
		return {};
	}
	if (kind == world_source_record::record_piece) {
		// its lead (the comments and the white space ahead of it) is the text of the region file ahead of its statement
		auto const start{fields};
		auto lead{fields};
		auto const tag{lead.U32()};
		static_cast<void>(lead.U32());
		static_cast<void>(lead.U32());
		where.line += linesOf(lead.Text());
		std::string failure;
		auto statement{readRecord(fields, where, failure)};
		if (statement == nullptr)
			return failure;
		run.statements.push_back(std::move(statement));
		// a record laid out on lines of its own (the vehicles of a trainset): the next statement after its lines, as the text of the
		// region file has them
		if (auto const *type{world_source_record::FindType(tag)}; type != nullptr && type->LaidOut != nullptr) {
			auto again{start};
			if (world_source_record::Record record; world_source_record::Read(again, record).empty())
				where.line += linesOf(type->LaidOut(record));
		}
		return {};
	}
	world_source_prefab::Instance instance;
	if ((kind != 1 && kind != world_source_prefab::typed_instance_piece) || false == world_source_prefab::Read(fields, instance, kind == world_source_prefab::typed_instance_piece))
		return "its fields are broken";
	// the parser of the directive counts the lines of the marks ahead of it
	auto const lines{linesOf(world_source_prefab::Directive(instance))};
	if (auto made{instanceOfRecords(instance, where)}; made != nullptr)
		run.statements.push_back(std::move(made));
	else
		run.statements.push_back(std::make_unique<text_statement>(where, std::move(instance)));
	where.line += lines;
	return {};
}

// the runs of the fields of a region file into the region: of version 6 to 8 their pieces, of version 5 their texts. the lines as the
// text of the region file has them (world_source::RegionFileText()), each run after the line of its mark
std::string readRuns(world_source_binary::FieldReader &fields, ReadRegion &region, bool const pieces) {
	region.surroundings = fields.U8() != 0;
	region.region = fields.U64();
	std::size_t line{1};
	for (auto count{fields.U64()}; count > 0 && false == fields.Failed(); --count) {
		auto &run{region.runs.emplace_back()};
		run.index = static_cast<std::size_t>(fields.U64());
		Origin where{region.package, region.file, fields.Text(), line + 1, {}, 0};
		if (false == pieces) {
			auto const text{fields.Text()};
			run.statements.push_back(std::make_unique<text_statement>(where, std::string{text}, 0));
			where.line += linesOf(text);
		}
		for (auto left{pieces ? fields.U64() : 0}; left > 0 && false == fields.Failed(); --left) {
			if (auto failure{readPiece(fields, run, where)}; false == failure.empty())
				return failure;
		}
		line = where.line;
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

// whether the statement belongs to the part
bool inPart(Statement const &statement, Part const what) {
	switch (what) {
	case Part::logic:
		return false == statement.Shows();
	case Part::shows:
		return statement.Shows() || statement.Places();
	default:
		return true;
	}
}

// makes the statement if it belongs to the part, counted in the census
void makeStatement(Statement &statement, Context &load, Part const what) {
	if (false == inPart(statement, what))
		return;
	if (statement.Tag() != 0)
		Count(statement.Tag(), false == statement.Text());
	statement.Make(load);
}

} // namespace

bool Enabled() {
	return Global.world_load_records;
}

Fields::Fields(std::string_view const Values, std::span<std::string const> const Parameters, std::string (*const Missing)(std::uint32_t))
    : reader{Values}, parameters{Parameters}, missing{Missing} {}

bool Fields::Present() {
	return reader.U8() != 0;
}

std::size_t Fields::Count() {
	return reader.U32();
}

std::uint8_t Fields::ScalarTag() {
	return reader.U8();
}

std::string Fields::ParameterWord(std::uint32_t const Number) const {
	if (Number >= 1 && Number <= parameters.size())
		return parameters[Number - 1];
	return missing != nullptr ? missing(Number) : std::format("(p{})", Number);
}

std::string_view Fields::SlotWord(std::uint8_t const Tag, bool const Lowering) {
	// a parameter, or a text of words and parameters (world_source_record::writeScalar()): the text as the parser reads the token of the
	// template, then the words of the parameters put in as cParser::substituteParameters() puts them, lowered where the token is
	if (Tag == 1) {
		scratch = ParameterWord(reader.U32());
		if (Lowering)
			scratch = Lower(scratch);
		return scratch;
	}
	scratch.clear();
	auto inside{false};
	for (auto parts{reader.U32()}; parts > 0 && false == reader.Failed(); --parts) {
		if (reader.U8() == 1)
			scratch += Lowering ? Lower(ParameterWord(reader.U32())) : ParameterWord(reader.U32());
		else
			appendAsRead(scratch, reader.Text(), Lowering, inside);
	}
	return scratch;
}

double Fields::Real() {
	if (vertexCount > 0) {
		auto const index{vertexRead++};
		auto value{readNumber(reader)};
		if (nextSlot < vertexSlots.size() && vertexSlots[nextSlot].first == index) {
			readWord(vertexSlots[nextSlot].second, value);
			++nextSlot;
		}
		if (vertexRead == vertexCount) {
			// the list read whole: on past its slots
			reader = past;
			vertexCount = 0;
		}
		return value;
	}
	auto const tag{ScalarTag()};
	if (tag == 0)
		return readNumber(reader);
	double value{0.};
	readWord(SlotWord(tag, false), value);
	return value;
}

float Fields::Float() {
	if (vertexCount > 0) {
		auto const index{vertexRead};
		auto const slot{nextSlot < vertexSlots.size() && vertexSlots[nextSlot].first == index};
		if (false == slot)
			return FloatOf(Real());
		float value{0.f};
		std::string const word{vertexSlots[nextSlot].second};
		static_cast<void>(Real());
		readWord(word, value);
		return value;
	}
	auto const tag{ScalarTag()};
	if (tag == 0)
		return FloatOf(readNumber(reader));
	float value{0.f};
	readWord(SlotWord(tag, false), value);
	return value;
}

std::int64_t Fields::Integer() {
	auto const tag{ScalarTag()};
	if (tag == 0)
		return static_cast<std::int64_t>(reader.U64());
	std::int64_t value{0};
	readWord(SlotWord(tag, false), value);
	return value;
}

bool Fields::Flag() {
	if (auto const tag{ScalarTag()}; tag != 0) {
		std::int64_t value{0};
		readWord(SlotWord(tag, false), value);
		return value != 0;
	}
	return reader.U8() != 0;
}

std::string_view Fields::Text() {
	return Word(false);
}

std::string_view Fields::Word(bool const Lowering) {
	if (auto const tag{ScalarTag()}; tag != 0)
		return SlotWord(tag, Lowering);
	auto const word{reader.Text()};
	if (false == Lowering && word.find('"') == std::string_view::npos)
		return word;
	// a word with quotes inside it, which the record keeps as written (world_source_record::QuotedInside())
	scratch.clear();
	auto inside{false};
	appendAsRead(scratch, word, Lowering, inside);
	return scratch;
}

std::optional<std::string> Fields::SlotAhead() {
	if (vertexCount > 0)
		return std::nullopt;
	auto const start{reader};
	std::optional<std::string> word;
	if (auto const tag{ScalarTag()}; tag != 0 && false == reader.Failed())
		word = std::string{SlotWord(tag, false)};
	reader = start;
	return word;
}

std::string_view Fields::Lowered() {
	return Word(true);
}

std::size_t Fields::Vertices(std::size_t const Components) {
	auto const points{static_cast<std::size_t>(reader.U32())};
	auto const numbers{points * std::max<std::size_t>(Components, 1)};
	// the slots follow the numbers: read ahead of them on a copy of the reader, which then goes on from past them
	past = reader;
	for (std::size_t index = 0; index < numbers && false == past.Failed(); ++index) {
		readVarint(past);
		readVarint(past);
	}
	vertexSlots.clear();
	nextSlot = 0;
	for (auto slots{readVarint(past)}; slots > 0 && false == past.Failed(); --slots) {
		auto const index{readVarint(past)};
		std::string word;
		if (past.U8() == 1) {
			word = ParameterWord(static_cast<std::uint32_t>(readVarint(past)));
		}
		else {
			for (auto parts{readVarint(past)}; parts > 0 && false == past.Failed(); --parts) {
				if (past.U8() == 1)
					word += ParameterWord(static_cast<std::uint32_t>(readVarint(past)));
				else
					word += past.Text();
			}
		}
		vertexSlots.emplace_back(index, std::move(word));
	}
	vertexRead = 0;
	vertexCount = numbers;
	if (numbers == 0)
		reader = past;
	return points;
}

bool Fields::Failed() const {
	return reader.Failed() || past.Failed();
}

float FloatOf(double const Value) {
	auto const nearest{static_cast<float>(Value)};
	if (static_cast<double>(nearest) == Value || false == std::isfinite(Value))
		return nearest;
	// the double is right between two floats only where the float of the other side of it and the nearest one are equally far
	auto const other{std::nextafter(nearest, Value > static_cast<double>(nearest) ? std::numeric_limits<float>::infinity() : -std::numeric_limits<float>::infinity())};
	if ((static_cast<double>(nearest) + static_cast<double>(other)) / 2. != Value)
		return nearest;
	// the word the double is written as (world_source_record::Word()), read as the parser reads a float
	auto const word{world_source_record::Word(Value)};
	float read{nearest};
	readWord(word, read);
	return read;
}

std::string Lower(std::string_view const Word) {
	std::string lowered{Word};
	for (auto &letter : lowered) {
		if (letter >= 'A' && letter <= 'Z')
			letter = static_cast<char>(letter - 'A' + 'a');
	}
	return lowered;
}

void ReadNumber(std::string_view const Word, double &Into) {
	readWord(Word, Into);
}

void ReadNumber(std::string_view const Word, float &Into) {
	readWord(Word, Into);
}

void ReadNumber(std::string_view const Word, std::int64_t &Into) {
	readWord(Word, Into);
}

std::string Origin::Text() const {
	auto const place{file.empty() ? std::format(R"(file "{}/{}" (line {}))", package, region, line) : std::format(R"(file "{}" in "{}/{}" (line {}))", file, package, region, line)};
	if (templateFile.empty())
		return place;
	return std::format(R"(file "{}" (line {}), included from {})", templateFile, templateLine, place);
}

std::unique_ptr<ReadRegion> ReadRegionFile(std::string const &Package, std::string const &Region) {
	auto region{std::make_unique<ReadRegion>()};
	region->package = Package;
	region->file = Region;
	std::string packed;
	if (false == world_source::ReadBytes(std::format("{}/{}", Package, Region), packed)) {
		region->failure = "it can't be read";
		return region;
	}
	std::uint32_t version{0};
	if (auto failure{world_source_binary::Unpack(packed, world_source_binary::region_type, region->bytes, &version)}; false == failure.empty()) {
		region->failure = std::move(failure);
		return region;
	}
	world_source_binary::FieldReader fields{region->bytes};
	region->failure = readRuns(fields, *region, version >= world_source_binary::prefab_version);
	return region;
}

bool MakeRegion(ReadRegion const &Region, Context &Load, Part const What, Cursor &From, std::chrono::steady_clock::duration const Budget) {
	auto const until{std::chrono::steady_clock::now() + Budget};
	for (; From.run < Region.runs.size(); ++From.run, From.statement = 0) {
		auto const &statements{Region.runs[From.run].statements};
		for (; From.statement < statements.size(); ++From.statement) {
			if (std::chrono::steady_clock::now() >= until)
				return false;
			makeStatement(*statements[From.statement], Load, What);
		}
	}
	return true;
}

bool PackageLoad::Takes(std::string const &Folder) {
	std::string bytes;
	return world_source::ReadBytes(std::format("{}/package.eu07", Folder), bytes) && world_source_binary::IsBinary(bytes);
}

PackageLoad::PackageLoad(std::string Folder, bool const Surroundings) {
	std::string bytes;
	world_source::PackageFile package;
	if (false == world_source::ReadBytes(std::format("{}/package.eu07", Folder), bytes)) {
		failure = "no package file";
		return;
	}
	failure = world_source::ReadPackageFile(bytes, package);
	if (false == failure.empty())
		return;
	if (false == Surroundings) {
		// the runs of the tiles left unread leave gaps in the order of the package: the runs of the logic need none of them
		std::erase_if(package.regions, [this](std::string const &name) {
			if (false == name.starts_with("surroundings/"))
				return false;
			surroundings.push_back(name);
			return true;
		});
	}
	regions.resize(package.regions.size());
	worker_pool pool{std::chrono::microseconds{0}};
	pool.run(regions.size(), worker_pool::capacity(), [this, &Folder, &package](std::size_t const index) { regions[index] = ReadRegionFile(Folder, package.regions[index]); });
	std::map<std::size_t, std::pair<ReadRegion const *, std::size_t>> runs;
	for (auto const &region : regions) {
		if (false == region->failure.empty()) {
			failure = std::format(R"(the region file "{}": {})", region->file, region->failure);
			return;
		}
		for (std::size_t run = 0; run < region->runs.size(); ++run) {
			if (false == runs.try_emplace(region->runs[run].index, region.get(), run).second) {
				failure = std::format("the run {} is in the package twice", region->runs[run].index);
				return;
			}
		}
	}
	order.reserve(runs.size());
	for (auto const &[index, run] : runs) {
		if (Surroundings && index != order.size()) {
			failure = std::format("the run {} is missing", order.size());
			order.clear();
			return;
		}
		order.push_back(run);
	}
}

bool PackageLoad::Make(Context &Load, Part const What, std::chrono::steady_clock::duration const Budget) {
	auto const until{std::chrono::steady_clock::now() + Budget};
	for (; next < order.size(); ++next, statement = 0) {
		auto const &statements{order[next].first->runs[order[next].second].statements};
		for (; statement < statements.size(); ++statement) {
			if (std::chrono::steady_clock::now() >= until)
				return false;
			makeStatement(*statements[statement], Load, What);
		}
	}
	return true;
}

void Count(std::uint32_t const Tag, bool const Loaded) {
	auto const *type{world_source_record::FindType(Tag)};
	auto const name{type != nullptr ? type->name : std::string_view{"unknown"}};
	auto &store{census()};
	std::scoped_lock const lock{store.lock};
	auto &counts{Loaded ? store.done.loaded : store.done.text};
	if (auto const found{counts.find(name)}; found != counts.end())
		++found->second;
	else
		counts.emplace(name, 1);
}

void ForgetTemplates() {
	auto &store{templates()};
	std::scoped_lock const lock{store.lock};
	store.bodies.clear();
	store.files.clear();
}

Census TakeCensus() {
	auto &store{census()};
	std::scoped_lock const lock{store.lock};
	return std::exchange(store.done, Census{});
}

namespace {

std::vector<std::string> &streamedNames() {
	static std::vector<std::string> names;
	return names;
}

} // namespace

void StreamNames(std::vector<std::string> Names) {
	std::ranges::sort(Names);
	streamedNames() = std::move(Names);
}

bool Streamed(std::string_view const Name) {
	return std::ranges::binary_search(streamedNames(), Name, std::less<>{});
}

void Log(Census const &Done) {
	std::size_t text{0};
	for (auto const &[name, count] : Done.text)
		text += count;
	WriteLog(std::format("World load: {} statements made into text, by type", text));
	for (auto const &[name, count] : Done.text)
		WriteLog(std::format("World load: {} of the type {} made into text", count, name));
	for (auto const &[name, count] : Done.loaded)
		WriteLog(std::format("World load: {} of the type {} loaded from their records", count, name));
}

} // namespace world_load
