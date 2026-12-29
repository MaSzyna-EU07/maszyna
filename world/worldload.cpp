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
#include "world/unreferrednames.h"
#include "world/worldsource.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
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
// Reason: why it is made into text, for the census; empty for a text of a run which holds no statement
class text_statement final : public Statement {
public:
	text_statement(Origin const &Where, std::string Words, std::uint32_t const Type, std::string Reason)
	    : Statement{Where}, text{std::move(Words)}, reason{std::move(Reason)} {
		Statement::Tag(Type);
	}
	text_statement(Origin const &Where, world_source_prefab::Instance Instance, std::string Reason)
	    : Statement{Where}, text{world_source_prefab::Directive(Instance)}, instance{std::move(Instance)}, reason{std::move(Reason)} {}

	void Make(Context &Load) override {
		if (instance.has_value())
			world_source_prefab::Note(instance->file, instance->definition);
		MakeText(Load, text, Where());
	}
	bool Text() const override { return true; }
	std::string_view Reason() const override { return reason; }
	std::string_view Words() const override { return text; }
	std::string_view Kind() const override {
		if (instance.has_value())
			return "instance of a prefab";
		return Tag() != 0 ? Statement::Kind() : std::string_view{"text of a run"};
	}

private:
	std::string text;
	std::optional<world_source_prefab::Instance> instance;
	std::string reason;
};

// the lines the text holds
std::size_t linesOf(std::string_view const text) {
	return static_cast<std::size_t>(std::ranges::count(text, '\n'));
}

// a piece of an included file (the body of a definition of a prefab, a stored file) as the load reads it: a record as a region file holds
// one (its type, form and the bytes of its values), or an instance record; the lines of the file ahead of it (from the end of the piece
// before it) and inside it
struct body_piece {
	std::uint32_t tag{0};
	std::uint32_t version{0};
	std::uint32_t form{0};
	std::string values;
	std::optional<world_source_prefab::Instance> instance;
	std::size_t linesAhead{0};
	std::size_t linesInside{0};
};

// the pieces of an included file held as records alone (white space and comments between them); whether its records hold the parameters
// of a template as slots (a definition, a stored file of version 8), and the hash of the text of the template of a definition. or why the
// file isn't of records alone, its instances or includes then going the text way
struct included_body {
	std::vector<body_piece> pieces;
	// of a definition, the definitions of the templates it includes, by their files as its include directives name them
	std::vector<world_source_prefab::Nested> nested;
	bool slots{false};
	std::uint64_t source{0};
	std::string refusal;
	// of a definition, its parameters as declared, with the values an include without them takes (world_source_prefab::Declaration)
	std::vector<world_source_prefab::Declaration> declared;
	// of a definition, whether an instance of it may make a model of a name of its own, rather than one with no name or one made of the
	// parameters, which the compile leaves in the logic; so where it includes another file too
	bool ownNames{true};
};

// what the load read of the included files: their bodies, by the files they are read from (the definitions in the store, the stored
// files), and the hashes of the files on the disk, by their names (none where a file isn't there)
struct template_store {
	std::mutex lock;
	std::map<std::string, std::shared_ptr<included_body const>, std::less<>> bodies;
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

// the record of the piece as its type, form and values, the lines ahead of it given
body_piece recordOf(world_source_record::Piece const &piece, std::size_t const ahead) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, *piece.record);
	auto const &bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	body_piece record;
	record.tag = reader.U32();
	record.version = reader.U32();
	record.form = reader.U32();
	record.linesAhead = ahead + linesOf(reader.Text());
	record.values = reader.Text();
	record.linesInside = piece.lineEnds.size();
	return record;
}

// the pieces into the body: the empty string, or why they aren't records alone
std::string piecesOf(std::vector<world_source_record::Piece> const &pieces, included_body &body) {
	std::size_t ahead{0};
	for (auto const &piece : pieces) {
		if (piece.record.has_value()) {
			body.pieces.push_back(recordOf(piece, ahead));
			ahead = 0;
		}
		else if (piece.instance.has_value()) {
			auto &instance{body.pieces.emplace_back()};
			instance.instance = piece.instance;
			instance.linesAhead = ahead;
			instance.linesInside = linesOf(world_source_prefab::Directive(*piece.instance));
			ahead = 0;
		}
		else if (passedOver(piece.text))
			ahead += linesOf(piece.text);
		else
			return "a statement of it is kept as text";
	}
	return {};
}

// whether the piece of a definition may make a model of a name of its own (included_body::ownNames)
bool ownName(body_piece const &piece) {
	if (piece.instance.has_value() || piece.tag == world_source_scenario::include_tag)
		return true;
	if (piece.tag != world_source_scenery::model_tag)
		return false;
	Fields values{piece.values};
	static_cast<void>(values.Real());
	static_cast<void>(values.Real());
	std::string const name{values.Lowered()};
	return name != "none" && name.find("(p") == std::string::npos;
}

// the body of the definition in its file of the store
std::shared_ptr<included_body const> readDefinition(std::string const &file, std::uint64_t const definition) {
	auto body{std::make_shared<included_body>()};
	body->slots = true;
	std::string packed;
	world_source_prefab::Definition read;
	std::vector<world_source_record::Piece> pieces;
	if (false == world_source::ReadBytes(file, packed) || false == world_source_prefab::Unpack(packed, definition, read).empty())
		body->refusal = "its definition can't be read";
	else if (read.body.empty())
		body->refusal = "its definition holds the text of its template";
	else if (false == world_source_prefab_records::UnpackBody(read.body, pieces).empty())
		body->refusal = "the body of its definition can't be read";
	else
		body->refusal = piecesOf(pieces, *body);
	body->ownNames = false == body->refusal.empty() || std::ranges::any_of(body->pieces, ownName);
	body->source = read.source;
	body->nested = std::move(read.nested);
	body->declared = std::move(read.declared);
	return body;
}

// the body of the stored file
std::shared_ptr<included_body const> readStored(std::string const &file) {
	auto body{std::make_shared<included_body>()};
	std::string packed;
	std::uint32_t version{0};
	std::vector<world_source_record::Piece> pieces;
	if (false == world_source::ReadBytes(file, packed))
		body->refusal = "its stored file isn't there";
	else if (auto const failure{world_source::StoredFilePieces(packed, version, pieces)}; false == failure.empty())
		body->refusal = std::format("its stored file can't be read: {}", failure);
	else if (version < world_source_binary::record_version)
		body->refusal = std::format("its stored file is of text (version {})", version);
	else
		body->refusal = piecesOf(pieces, *body);
	body->slots = version >= world_source_binary::prefab_record_version;
	return body;
}

// the hash of the file on the disk, none where it isn't there
std::optional<std::uint64_t> hashOnDisk(std::string const &name) {
	std::string bytes;
	if (false == world_source::ReadBytes(FileOnDiskQuiet(name), bytes))
		return std::nullopt;
	return world_source_prefab::Hash(bytes);
}

// a statement the parser leaves out: the include of the traction with loadtraction off, the triangles of a template of the trackbeds of
// the switches which the loader makes anew
class left_out_statement final : public Statement {
public:
	using Statement::Statement;
	void Make(Context &) override { /* the text way reads past it */ }
	std::string_view Kind() const override { return "left out"; }
};

// an included file made of its records, read by the readers of their types with the values of the parameters of its include in their
// slots: what the parser makes of the include directive, of a template (Instance) from the disk or its definition, of another file from
// its stored file. made into text where the parser reads another file than the one read
class included_statement final : public Statement {
public:
	included_statement(Origin const &Where, std::string Directive, std::string Name, std::optional<world_source_prefab::Instance> Instance, bool const OnDisk)
	    : Statement{Where}, directive{std::move(Directive)}, name{std::move(Name)}, instance{std::move(Instance)}, onDisk{OnDisk} {}

	void Make(Context &Load) override {
		if (instance.has_value())
			world_source_prefab::Note(instance->file, instance->definition);
		textReason = readByParser();
		if (false == textReason.empty()) {
			MakeText(Load, directive, Where());
			return;
		}
		// the nodes of a template are grouped, as the parser groups those of the file of an include of a .inc
		auto const grouped{Lower(name).ends_with(".inc")};
		if (grouped)
			TemplateGroup(true);
		for (auto const &statement : statements) {
			statement->Make(Load);
			Count(*statement);
		}
		if (grouped)
			TemplateGroup(false);
	}
	bool Text() const override { return false == textReason.empty(); }
	std::string_view Reason() const override { return textReason; }
	std::span<std::unique_ptr<Statement> const> Inner() const override { return statements; }
	std::string_view Kind() const override { return instance.has_value() ? "instance of a prefab" : "include"; }

	// the file as the parser names it, which the origins of the statements view
	std::string const &Name() const { return name; }
	void Add(std::unique_ptr<Statement> One) { statements.push_back(std::move(One)); }

private:
	// why the parser reads another file than the one read, empty where it reads the same: of a template, the file on the disk, which is
	// its text, or where the file isn't there, the definition noted first for it; of another file its stored file, unless a template
	// the packages name a definition of stands in for it. cParser::StoredThere() logs what the text way logs of the file it reads
	std::string readByParser() const {
		if (onDisk)
			return {};
		if (instance.has_value() && world_source_prefab::Noted(instance->file) != instance->definition)
			return "the parser reads another definition of its template";
		if (false == instance.has_value() && world_source_prefab::Noted(name.substr(Global.asCurrentSceneryPath.size())).has_value())
			return "the parser reads the definition of a template in place of its stored file";
		return cParser::StoredThere(name) ? std::string{} : std::string{"the parser can't read its file"};
	}

	std::string directive;
	std::string name;
	std::optional<world_source_prefab::Instance> instance;
	bool onDisk{false};
	std::string textReason;
	std::vector<std::unique_ptr<Statement>> statements;
};

// how deep the includes being read on the thread go: an include in a file included goes a level deeper
int &includeDepth() {
	thread_local int depth{0};
	return depth;
}

std::unique_ptr<Statement> instanceOfRecords(world_source_prefab::Instance const &instance, std::string directive, Origin const &where, std::string &reason);

// the word the parser puts for a parameter the include doesn't give: none; (pN) as written where it gives none at all
using missing_word = std::string (*)(std::uint32_t);
missing_word missingOf(std::span<std::string const> const parameters) {
	if (parameters.empty())
		return nullptr;
	return [](std::uint32_t) { return std::string{"none"}; };
}

// an include record of the body of a definition which names a template the definition includes: its instance of the definition of that
// template, the parameters of the include put into the slots of its own
std::optional<world_source_prefab::Instance> nestedInstance(body_piece const &piece, included_body const &body, std::span<std::string const> const parameters,
                                                           missing_word const missing) {
	if (piece.tag != world_source_scenario::include_tag || piece.form != 0 || body.nested.empty())
		return std::nullopt;
	Fields values{piece.values, parameters, missing};
	world_source_prefab::Instance instance;
	instance.file = values.Text();
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		instance.parameters.emplace_back(values.Text());
	auto const name{world_source_prefab::TextUseName(instance.file)};
	auto const found{std::ranges::find_if(body.nested, [&name](world_source_prefab::Nested const &nested) { return world_source_prefab::TextUseName(nested.file) == name; })};
	if (values.Failed() || found == body.nested.end())
		return std::nullopt;
	instance.definition = found->definition;
	return instance;
}

// the statement of a record of an included file, read with the values of the parameters of the include in its slots; none where its type
// has no reader, or the reader doesn't take it (Reason: why)
std::unique_ptr<Statement> readIncludedRecord(body_piece const &piece, std::span<std::string const> const parameters, missing_word const missing, Origin const &inside,
                                              std::string &reason) {
	auto const reader{ReaderOf(piece.tag)};
	auto const *type{world_source_record::FindType(piece.tag)};
	if (type == nullptr || piece.version > type->version) {
		reason = "a record of a type or a layout this build doesn't know";
		return nullptr;
	}
	if (reader == nullptr) {
		reason = std::format("a statement of the type {}, which has no reader", type->name);
		return nullptr;
	}
	Fields values{piece.values, parameters, missing};
	auto statement{reader(piece.form, piece.version, values, inside)};
	if (statement == nullptr || values.Failed()) {
		reason = values.Refusal().empty() ? std::format("a statement of the type {} its reader doesn't take", type->name) : values.Refusal();
		return nullptr;
	}
	statement->Tag(piece.tag);
	return statement;
}

// the words of the parameters of the include, as world_source_prefab_records::Instantiate() puts them in: those it gives, then up to the
// last one the definition declares, the value declared for none, else none as the parser puts it, or (pN) as written where it gives none
std::vector<std::string> wordsOf(included_body const &body, std::span<std::string const> const given) {
	std::uint32_t highest{0};
	for (auto const &declaration : body.declared)
		highest = std::max(highest, declaration.number);
	std::vector<std::string> words{given.begin(), given.end()};
	for (auto number{static_cast<std::uint32_t>(words.size()) + 1}; number <= highest; ++number)
		words.push_back(given.empty() ? std::format("(p{})", number) : std::string{"none"});
	for (auto const &declaration : body.declared) {
		if (declaration.number > given.size() && declaration.fallback.has_value())
			words[declaration.number - 1] = *declaration.fallback;
	}
	return words;
}

// the statements of the pieces of the body into the included file, the parameters of the include in the slots of the records: the empty
// string, or why one can't be read
std::string readIncluded(included_body const &body, std::span<std::string const> const parameters, included_statement &included, Origin const &where) {
	if (false == body.refusal.empty())
		return body.refusal;
	if (false == parameters.empty() && false == body.slots)
		return "its stored file is of version 7, its parameters not in slots";
	if (includeDepth() >= 16)
		return "the includes go deeper than 16";
	Origin inside{where};
	inside.templateFile = included.Name();
	inside.templateLine = 1;
	// the triangles of a template of the trackbeds of the switches the loader leaves out, and makes the trackbeds anew (as the
	// serializer has it for a file it reads, deserialize_node())
	auto const &name{included.Name()};
	auto const trackbeds{Global.CreateSwitchTrackbeds && name.size() >= 15 && name.starts_with("scenery/zwr") && name.ends_with(".inc")};
	auto const words{wordsOf(body, parameters)};
	auto const missing{missingOf(parameters)};
	++includeDepth();
	std::string reason;
	for (auto const &piece : body.pieces) {
		inside.templateLine += piece.linesAhead;
		std::unique_ptr<Statement> statement;
		if (piece.instance.has_value())
			statement = instanceOfRecords(*piece.instance, world_source_prefab::Directive(*piece.instance), inside, reason);
		else if (auto const nested{nestedInstance(piece, body, words, missing)}; nested.has_value())
			statement = instanceOfRecords(*nested, IncludeDirective(nested->file, nested->parameters), inside, reason);
		else if (trackbeds && piece.tag == world_source_scenery::ShapeType().tag)
			statement = std::make_unique<left_out_statement>(inside);
		else
			statement = readIncludedRecord(piece, words, missing, inside, reason);
		if (statement == nullptr || statement->Text())
			break;
		included.Add(std::move(statement));
		inside.templateLine += piece.linesInside;
	}
	--includeDepth();
	if (included.Inner().size() == body.pieces.size())
		return {};
	return reason.empty() ? std::string{"a file it includes goes the text way"} : reason;
}

// whether the parser leaves the include of the file out: the traction (tr/, tra/) with loadtraction off
bool leftOut(std::string_view const file) {
	return false == Global.bLoadTraction && (file.find("tr/") != std::string_view::npos || file.find("tra/") != std::string_view::npos);
}

// whether treegenx.classic rewrites the file into a tree of TreeGenX: one of the files trees::classic_tree_node() takes. the text way
// then asks the rewriting, which takes or leaves the include by its values
bool rewrittenTree(std::string_view const file) {
	if (false == Global.treegenx_classic)
		return false;
	auto const name{Lower(file.substr(file.find_last_of('/') + 1))};
	return name == "tree.inc" || name == "treesmall.inc" || name == "treebig.inc";
}

// the instance made of the records of its definition, where the parser would read the template of that definition and the loader reads
// all of them; none otherwise (Reason: why), so that it goes the text way, with the directive. the file is compared lowered, as the
// parser lowers the file of an include
std::unique_ptr<Statement> instanceOfRecords(world_source_prefab::Instance const &instance, std::string directive, Origin const &where, std::string &reason) {
	auto file{Lower(instance.file)};
	replace_slashes(file);
	if (leftOut(file))
		return std::make_unique<left_out_statement>(where);
	if (rewrittenTree(file)) {
		reason = "a classic tree, which treegenx.classic rewrites";
		return nullptr;
	}
	auto &store{templates()};
	auto const stored{world_source_prefab::StoreName(Global.asCurrentSceneryPath, instance.definition)};
	auto const body{kept(store.bodies, stored, [&stored, &instance]() { return readDefinition(FileOnDiskQuiet(stored), instance.definition); })};
	if (OnlySearching() && false == body->ownNames)
		return std::make_unique<left_out_statement>(where);
	auto name{Global.asCurrentSceneryPath + file};
	auto const onDisk{kept(store.files, name, [&name]() { return hashOnDisk(name); })};
	if (onDisk.has_value() && *onDisk != body->source) {
		reason = "its template on the disk isn't the text of its definition";
		return nullptr;
	}
	auto made{std::make_unique<included_statement>(where, std::move(directive), std::move(name), instance, onDisk.has_value())};
	reason = readIncluded(*body, instance.parameters, *made, where);
	if (false == reason.empty())
		return nullptr;
	return made;
}

// the file of an include directive which isn't a template's instance record made of the records of its stored file, where the parser
// reads that (the file isn't on the disk) and the loader reads all of them; none otherwise (Reason: why), so that it goes the text way
std::unique_ptr<Statement> includeOfRecords(std::string file, std::vector<std::string> const &parameters, Origin const &where, std::string &reason) {
	replace_slashes(file);
	if (leftOut(file))
		return std::make_unique<left_out_statement>(where);
	if (file.find("_ter.scm") != std::string::npos) {
		reason = "a terrain file, which the loader may take from the binary terrain in its place";
		return nullptr;
	}
	if (rewrittenTree(file)) {
		reason = "a classic tree, which treegenx.classic rewrites";
		return nullptr;
	}
	auto &store{templates()};
	auto name{Global.asCurrentSceneryPath + file};
	if (FileExists(FileOnDiskQuiet(name))) {
		reason = "its file is on the disk, as text";
		return nullptr;
	}
	auto const stored{world_source::StoredFileName(Global.asCurrentSceneryPath, name)};
	if (stored.empty()) {
		reason = "it has no stored file";
		return nullptr;
	}
	auto const body{kept(store.bodies, stored, [&stored]() { return readStored(FileOnDiskQuiet(stored)); })};
	auto made{std::make_unique<included_statement>(where, IncludeDirective(file, parameters), std::move(name), std::nullopt, false)};
	reason = readIncluded(*body, parameters, *made, where);
	if (false == reason.empty())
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
	auto const *type{world_source_record::FindType(tag)};
	std::string reason{"a record of a type or a layout this build doesn't know"};
	if (auto const reader{ReaderOf(tag)}; reader != nullptr && type != nullptr && version <= type->version) {
		Fields read{values};
		if (auto statement{reader(form, version, read, where)}; statement != nullptr) {
			if (read.Failed()) {
				failure = std::format("the fields of a record of the type {} are broken", type->name);
				return nullptr;
			}
			statement->Tag(tag);
			return statement;
		}
		reason = read.Refusal().empty() ? std::string{"its reader doesn't take it"} : read.Refusal();
	}
	else if (type != nullptr && version <= type->version)
		reason = "its type has no reader";
	auto again{start};
	world_source_record::Record record;
	failure = world_source_record::Read(again, record);
	if (false == failure.empty())
		return nullptr;
	// the lines of its lead are counted already: the text starts with the statement, on the line of the place
	record.lead.clear();
	return std::make_unique<text_statement>(where, world_source_record::Statement(record), tag, std::move(reason));
}

// a piece of a run of a region file of version 6 to 8 into the run: its statement, the line of the next one counted on. the empty string, or
// why the piece can't be read
std::string readPiece(world_source_binary::FieldReader &fields, ReadRegion::Run &run, Origin &where) {
	auto const kind{fields.U8()};
	if (kind == 0) {
		auto const text{fields.Text()};
		// white space and comments make nothing: no statement
		if (text.find_first_not_of(" \t\r\n") != std::string_view::npos && false == passedOver(std::string{text}))
			run.statements.push_back(std::make_unique<text_statement>(where, std::string{text}, 0, "a statement of no type of records"));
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
	auto directive{world_source_prefab::Directive(instance)};
	auto const lines{linesOf(directive)};
	std::string reason;
	if (auto made{instanceOfRecords(instance, std::move(directive), where, reason)}; made != nullptr)
		run.statements.push_back(std::move(made));
	else
		run.statements.push_back(std::make_unique<text_statement>(where, std::move(instance), std::move(reason)));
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
			std::string text{fields.Text()};
			auto const lines{linesOf(text)};
			run.statements.push_back(std::make_unique<text_statement>(where, std::move(text), 0, "a region file of version 5, of text"));
			where.line += lines;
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
	statement.Make(load);
	Count(statement);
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

// a word put together of parameters and texts, past the numbers of the vertices
std::string Fields::partsPast() {
	std::string word;
	for (auto parts{readVarint(past)}; parts > 0 && false == past.Failed(); --parts) {
		if (past.U8() == 1)
			word += ParameterWord(static_cast<std::uint32_t>(readVarint(past)));
		else
			word += past.Text();
	}
	return word;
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
		vertexSlots.emplace_back(index, past.U8() == 1 ? ParameterWord(static_cast<std::uint32_t>(readVarint(past))) : partsPast());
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

std::string_view Statement::Kind() const {
	auto const *type{world_source_record::FindType(tag)};
	return type != nullptr ? type->name : std::string_view{"unknown"};
}

void Count(Statement const &Made) {
	if (Made.Text() && Made.Reason().empty())
		return;
	auto &store{census()};
	std::scoped_lock const lock{store.lock};
	if (Made.Text()) {
		++store.done.text[{std::string{Made.Kind()}, std::string{Made.Reason()}}];
		return;
	}
	if (auto const found{store.done.loaded.find(Made.Kind())}; found != store.done.loaded.end())
		++found->second;
	else
		store.done.loaded.try_emplace(std::string{Made.Kind()}, 1);
}

std::unique_ptr<Statement> IncludeOfRecords(std::string File, Origin const &Where, std::string &Reason) {
	return includeOfRecords(std::move(File), {}, Where, Reason);
}

std::string IncludeDirective(std::string_view const File, std::span<std::string const> const Parameters) {
	auto directive{std::format("include {}", world_source_record::Quoted(File))};
	for (auto const &parameter : Parameters)
		directive += std::format(" {}", world_source_record::Quoted(parameter));
	directive += " end";
	return directive;
}

std::unique_ptr<Statement> TextStatement(Origin const &Where, std::string Text, std::uint32_t const Tag, std::string Reason) {
	return std::make_unique<text_statement>(Where, std::move(Text), Tag, std::move(Reason));
}

std::unique_ptr<Statement> ReadIncludeRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Form != 0 || Version != 1) {
		Values.Refuse("a form or a layout of the include its reader doesn't know");
		return nullptr;
	}
	// the file as the parser reads it, in lower case; the parameters in their case
	std::string file{Values.Lowered()};
	std::vector<std::string> parameters;
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count)
		parameters.emplace_back(Values.Text());
	std::string reason;
	auto made{includeOfRecords(std::move(file), parameters, Where, reason)};
	if (made == nullptr)
		Values.Refuse(std::move(reason));
	return made;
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
	MakeAtStart({});
}

bool Streamed(std::string_view const Name) {
	return std::ranges::binary_search(streamedNames(), Name, std::less<>{});
}

void KeepFromStreaming(std::span<std::string const> const Names) {
	std::erase_if(streamedNames(), [Names](std::string const &name) { return std::ranges::binary_search(Names, name); });
}

namespace {

// calls Visit with each statement of the region
void eachStatement(ReadRegion const &region, function_ref<void(Statement &)> const visit) {
	for (auto const &run : region.runs) {
		for (auto const &statement : run.statements)
			visit(*statement);
	}
}

} // namespace

LeftModels ModelsLeft(std::span<std::unique_ptr<ReadRegion> const> const Regions) {
	LeftModels left;
	auto const note{[&left](Statement const &statement) {
		if (auto const name{statement.ModelName()}; false == name.empty() && Streamed(name) && false == left.names.emplace(name).second)
			left.repeated.emplace(name);
	}};
	for (auto const &region : Regions)
		eachStatement(*region, note);
	return left;
}

void VisitStatements(ReadRegion const &Region, function_ref<bool(Statement const &)> const Wanted, function_ref<void()> const Begin,
                     function_ref<void(Statement &)> const Make) {
	for (auto const &run : Region.runs) {
		if (std::ranges::none_of(run.statements, [&Wanted](std::unique_ptr<Statement> const &statement) { return Wanted(*statement); }))
			continue;
		Begin();
		for (auto const &statement : run.statements) {
			auto const wanted{Wanted(*statement)};
			if (false == wanted && false == statement->Places())
				continue;
			Make(*statement);
			if (wanted)
				Count(*statement);
		}
	}
}

bool MakesModel(Statement const &Made, NameTest const &Wanted) {
	if (auto const name{Made.ModelName()}; false == name.empty() && Wanted(name))
		return true;
	return std::ranges::any_of(Made.Inner(), [&Wanted](std::unique_ptr<Statement> const &inner) { return MakesModel(*inner, Wanted); });
}

namespace {

bool &onlySearching() {
	thread_local bool searching{false};
	return searching;
}

// the file of the tile read, where it makes a model looked for
FoundTile searchTile(std::size_t const file, std::string const &package, std::string const &name, NameTest const &wanted) {
	FoundTile found{file, nullptr, false};
	onlySearching() = true;
	auto region{ReadRegionFile(package, name)};
	onlySearching() = false;
	auto models{false};
	eachStatement(*region, [&found, &models, &wanted](Statement const &statement) {
		models = models || MakesModel(statement, wanted);
		found.text = found.text || unreferred_names::AnyModel(statement.Words(), wanted);
	});
	// one which can't be read is told of as it's streamed. a tile to be made whole is read again, with the instances of the prefabs the
	// search passes over
	if (region->failure.empty() && (models || found.text))
		found.region = found.text ? ReadRegionFile(package, name) : std::move(region);
	return found;
}

std::set<std::string, std::less<>> &madeAtStart() {
	static std::set<std::string, std::less<>> names;
	return names;
}

} // namespace

bool OnlySearching() {
	return onlySearching();
}

std::vector<FoundTile> FindModels(std::span<std::pair<std::string, std::string> const> const Files, NameTest const &Wanted) {
	std::vector<FoundTile> found(Files.size());
	worker_pool pool{std::chrono::microseconds{0}};
	pool.run(Files.size(), worker_pool::capacity(), [&found, Files, &Wanted](std::size_t const index) { found[index] = searchTile(index, Files[index].first, Files[index].second, Wanted); });
	std::erase_if(found, [](FoundTile const &tile) { return tile.region == nullptr; });
	return found;
}

void MakeAtStart(std::set<std::string, std::less<>> Names) {
	madeAtStart() = std::move(Names);
}

bool MadeAtStart(Statement const &Made) {
	auto const &names{madeAtStart()};
	return false == names.empty() && MakesModel(Made, [&names](std::string_view const name) { return names.contains(name); });
}

void Log(Census const &Done) {
	std::size_t text{0};
	for (auto const &[name, count] : Done.text)
		text += count;
	WriteLog(std::format("World load: {} statements made into text, by type and reason", text));
	for (auto const &[kind, count] : Done.text)
		WriteLog(std::format("World load: {} of the type {} made into text: {}", count, kind.first, kind.second));
	for (auto const &[name, count] : Done.loaded)
		WriteLog(std::format("World load: {} of the type {} loaded from their records", count, name));
}

} // namespace world_load
