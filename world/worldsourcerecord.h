/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "world/worldsourcebinary.h"
#include "world/worldsourceprefab.h"

class cParser;

// the records of the source packages of the world format (docs/world-format-eu07.md, section 13, "Records"): a statement of a run is
// kept in a region file of version 7 as a record of fields, typed by the schema of its type, rather than as its text. each type of
// records (an event, a memory cell, and those to come: tracks, traction, models, the statements of a scenario) describes its fields
// once, in its forms, and the writer, the reader, the check and the editors of the fields all go by that description. a record is
// made only where the game's own parser reads its statement, made again from the fields, as it reads the statement written: the same
// words, so the same object; the comments and the editor's marks ahead of the statement go with it, as its lead
namespace world_source_record {

// the version of the region file which holds records, and the kind of their piece in it (0 is a text, 1 an instance record of a
// prefab, world/worldsourceprefab.h)
inline constexpr std::uint32_t record_version{world_source_binary::record_version};
inline constexpr std::uint8_t record_piece{2};

// what a field holds
enum class FieldKind : std::uint8_t {
	// a word as written, the case kept
	text,
	// a word naming another object of the scenery (Field::refers says what it names), the case kept
	name,
	// a number, kept as a double, written in its shortest fixed form
	real,
	// a whole number
	integer,
	// yes or no
	flag,
	// one of the words of Field::choices, kept as its index
	choice,
	// the fields of Field::group, together
	group,
	// a list of points (the vertices of a shape or a line), each the numbers of the fields of Field::group, in Value::numbers one point
	// after another; written as the digits of the shortest form of each number and its exponent, which read back to the same bits
	vertices
};

// a field of a form: what it holds and how it is checked. a list is any number of its values, an optional one may be absent (a word
// left out, or written as the type's word for none)
struct Field {
	std::string_view name;
	FieldKind kind{FieldKind::text};
	bool list{false};
	bool optional{false};
	// a value may be a parameter of a prefab, or a text put together of parameters and words (in a definition of a prefab)
	bool slots{false};
	// of a text: what is ahead of a word as written (its line end, the white space, the comments), given back as it is rather than as
	// a word, so it may hold a quote
	bool verbatim{false};
	std::string_view unit{};
	// of a name: what it names (event, memory cell, track, model, sound, ...), for the references the editors list
	std::string_view refers{};
	std::span<std::string_view const> choices{};
	// of a number: the range the editors keep it in; the game reads whatever is written
	double least{-std::numeric_limits<double>::infinity()};
	double most{std::numeric_limits<double>::infinity()};
	// of a group: its fields (a pointer and a count rather than a span: the type is incomplete here)
	Field const *members{nullptr};
	std::size_t memberCount{0};
	std::string_view help{};
	// the layout of its type (Type::version) the field came in with: a record of an older layout doesn't hold it and is read without it
	// (ReadValues()). a field added later is optional, so that such a record makes the statement it made before
	std::uint32_t since{1};

	std::span<Field const> Group() const { return {members, memberCount}; }
};

// a form of a type: a kind of its statements with fields of their own (an event updatevalues, an animation rotate)
struct Form {
	std::string_view name;
	std::span<Field const> fields;
};

// a parameter of a prefab in place of a value: (pN) in the text of a template
struct Parameter {
	std::uint32_t number{0};
	friend bool operator==(Parameter const &, Parameter const &) = default;
};
// a text put together of words and parameters, as a template writes a name with a parameter in it (track_(p1)_a)
struct TextTemplate {
	std::vector<std::variant<std::string, Parameter>> parts;
	friend bool operator==(TextTemplate const &, TextTemplate const &) = default;
};
// a value of a field: a text (text, name), a number (real), a whole number (integer, flag, choice), or a slot of a prefab
using Scalar = std::variant<std::string, double, std::int64_t, Parameter, TextTemplate>;

struct Value;
using Group = std::vector<Value>;
// a parameter of a prefab in place of a number of a list of vertices, or a text put together of parameters and words (-(p6)): the index
// of the number among Value::numbers, which holds 0 there
struct NumberSlot {
	std::uint64_t number{0};
	std::variant<Parameter, TextTemplate> value;
	friend bool operator==(NumberSlot const &, NumberSlot const &) = default;
};
// the value of a field: whether it is there (an optional one), and its values, one unless the field is a list; of a group its groups,
// each the values of the fields of the group; of a list of vertices their numbers, and the parameters in place of some of them (in the
// order of their numbers, each at a component whose field takes a slot)
struct Value {
	bool present{true};
	std::vector<Scalar> items;
	std::vector<Group> groups;
	std::vector<double> numbers;
	std::vector<NumberSlot> numberSlots;
	friend bool operator==(Value const &, Value const &) = default;
};

// a record: its type and form, the text ahead of its statement (comments, the editor's marks, line ends) and the value of each field of
// its form
struct Record {
	std::uint32_t type{0};
	std::uint32_t form{0};
	std::string lead;
	std::vector<Value> values;
	friend bool operator==(Record const &, Record const &) = default;
};

// a type of records. Read makes the fields of a statement of its words, as written (the case and the quotes as the parser gives them, no
// comments): the empty string, or the reason why the statement stays text; the words it leaves out because the game passes over them
// (an unknown word) go into Dropped by their places. Words gives the words of the statement of a record. Canonical, where given, gives a
// word as the game reads it where two spellings read the same (the targets of an event split by | or ,), for the check
struct Type {
	std::uint32_t tag{0};
	// the newest layout, raised with a field added (Since()). a record is written in the oldest one still read (oldest) which holds the fields it has, so one
	// without the fields added later has the bytes it had before them, and the builds before them read it
	std::uint32_t version{1};
	std::string_view name;
	// the statements it takes: the keyword of the statement (event), or of a node its type (memcell); several words apart by spaces where
	// it takes more than one (triangles triangle_strip triangle_fan)
	std::string_view keyword;
	std::string_view node;
	std::span<Form const> forms;
	std::string (*Read)(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped){nullptr};
	std::vector<std::string> (*Words)(Record const &record){nullptr};
	std::string (*Canonical)(Record const &record, std::size_t place, std::string_view word){nullptr};
	// where given, the check of the fields which depend on each other (a value an option needs), after those of each field: the empty
	// string, or the fault. Words is called only on a record which passes it
	std::string (*Consistent)(Record const &record){nullptr};
	// where given, the type reads a statement whole, the comments and the line ends between its words included, and keeps them in its
	// fields where they belong (ahead of each vehicle of a trainset, so that the marks //$o stay among its lines): ReadLaidOut in place of
	// Read, with the statement from its first word to past its last, its words dropped by their places as Read has them; LaidOut gives
	// the statement of a record (without its lead) as the type lays it out, in place of its words with one space between them. Make()
	// then moves no comment into the lead
	std::string (*ReadLaidOut)(std::string_view statement, Record &record, std::vector<std::size_t> &dropped){nullptr};
	std::string (*LaidOut)(Record const &record){nullptr};
	// the statements nest others or take any word past their head (the vehicles of a trainset, the parameters of an include, the text of
	// a description): a word which begins a statement inside one doesn't mean its end word is missing (Make())
	bool nestsStatements{false};
	// its words are split at the white space alone, not at ';' too: a section the game reads past, whose ';' belong to the author's prose
	// (its checker reads the words so too)
	bool wholeWords{false};
	// the oldest layout this build reads: the values of an older one don't mean the same any more
	std::uint32_t oldest{1};
	// the words which begin a statement elsewhere and are a property of this type's statements (event of a point of the train
	// protection): Make() takes them inside it; any other such word still means its end word is missing
	std::span<std::string_view const> innerWords{};
};

// the making of the schemas of the types (world/worldsource<type>.cpp): a field of the kind, which may hold a parameter of a prefab
// unless it is a group, a list of vertices, a choice or a flag (whose words Words can't write as a slot yet), and its variants
constexpr Field MakeField(std::string_view const name, FieldKind const kind, std::string_view const help) {
	Field made{};
	made.name = name;
	made.kind = kind;
	made.slots = kind != FieldKind::group && kind != FieldKind::vertices && kind != FieldKind::choice && kind != FieldKind::flag;
	made.help = help;
	return made;
}
constexpr Field Optional(Field made) {
	made.optional = true;
	return made;
}
// a field added in the layout of its type (Type::version) given (Field::since), optional
constexpr Field Since(Field made, std::uint32_t const layout) {
	made.since = layout;
	made.optional = true;
	return made;
}
constexpr Field Listed(Field made) {
	made.list = true;
	return made;
}
constexpr Field Measured(Field made, std::string_view const unit) {
	made.unit = unit;
	return made;
}
constexpr Field Ranged(Field made, double const least, double const most) {
	made.least = least;
	made.most = most;
	return made;
}
constexpr Field Naming(std::string_view const name, std::string_view const refers, std::string_view const help) {
	auto made{MakeField(name, FieldKind::name, help)};
	made.refers = refers;
	return made;
}
template <std::size_t Count> constexpr Field Choosing(std::string_view const name, std::array<std::string_view, Count> const &choices, std::string_view const help) {
	auto made{MakeField(name, FieldKind::choice, help)};
	made.choices = choices;
	return made;
}
// a group of the fields given, or with the kind vertices a list of vertices of them (numbers each)
template <std::size_t Count>
constexpr Field Grouping(std::string_view const name, std::array<Field, Count> const &members, std::string_view const help, FieldKind const kind = FieldKind::group) {
	auto made{MakeField(name, kind, help)};
	made.members = members.data();
	made.memberCount = Count;
	return made;
}

// the values of the fields as the readers of the types make them
Value TextValue(std::string word);
Value RealValue(double number);
Value WholeValue(std::int64_t number);
Value AbsentValue();
// a number word as the game reads it into a double (Whole: into an integer), or a text of parameters of a template put together with
// words (-(p6), its sentinels as a definition of a prefab is read into records) as that text, which is read once it is put together
Value NumberValue(std::string_view word, bool whole = false);
// a word the parser converts as a number from its start to its end (cParser::parseNumber()), as a double: false for any other word,
// which the game reads in a way of its own (a stream, atof()) and the types leave as text, and for a number past the range of the doubles
// or a denormal one (ReadReal())
bool PlainNumber(std::string_view word, double &value);

// the types of records this build knows, and the one of the tag (nullptr for none)
std::span<Type const *const> Types();
Type const *FindType(std::uint32_t tag);
// the form of the record, nullptr if its type or form isn't known
Form const *FormOf(Record const &record);
// the values of the fields of a record of the layout given from their bytes (what Write() puts after the lead): a field of a later layout
// (Field::since) isn't in the bytes and is left absent. false if the bytes don't hold the fields, or hold more
bool ReadValues(std::string_view bytes, std::span<Field const> fields, std::uint32_t layout, std::vector<Value> &values);

// the game's own reading of a statement of a type: reads one statement from the parser as the loader does, from its first word on;
// false if it doesn't end where the statement ends (a value missing, the end word taken for it). set by the game and by the tools which
// link the objects of the scenery (world/worldsourcechecks.h); a type without one makes no records
using Checker = bool (*)(cParser &parser);
void SetChecker(std::uint32_t tag, Checker checker);

// whether the writes make records (where the packages are written in the binary form, world.binary.standalone), as the definitions of
// the prefabs are made (world_source_prefab::MakeDefinitions())
void MakeRecords(bool make);
bool Making();

// the words of a value as a statement has them: a number in its shortest fixed form that reads back to the same bits, a parameter as
// (pN). a word which the parser would split or take for a comment is quoted by Statement()
std::string Word(Scalar const &value);
// the word of a number of a list of vertices: (pN), or the text of parameters, where one is in its place, else the number. Slot is the
// place in the slots to look from, moved on past those it passes: the numbers are asked for in their order, as the slots are kept
std::string NumberWord(Value const &value, std::size_t index, std::size_t &slot);
// a parameter of a template as the definitions of the prefabs are read into records: in place of (pN) a number no template has, which
// the game reads as a number and as a word alike, -9876 and N in five digits (N up to 99999)
std::string SentinelWord(std::uint32_t parameter);
// a word the loader begins a statement with, or which the parser reads itself (cond, include)
bool LoaderReads(std::string_view keyword);
// the word with its sentinels as slots: a parameter for a word which is one, a text of parameters for a word holding them among other
// letters (-(p6) as -(p6) put in); none for a word without one
std::optional<Scalar> SlotOfWord(std::string_view word);
std::string Word(double value);
std::string Word(std::int64_t value);
// a word read as a number as the game reads one (cParser::operator>>()): for the readers of the types. a real number past the range
// of the doubles or denormal, which the libraries of C++ read apart, is NaN, which no record holds
double ReadReal(std::string_view word);
std::int64_t ReadInteger(std::string_view word);
// whether the word holds quotes inside it as written (do="Wejherowo"&x): pairs of them, not at its start, no separator and no start of a
// comment outside them, and no escape. the parser glues such a word into one token and keeps the quoted parts in their case; a record keeps and writes it as it is
bool QuotedInside(std::string_view word);
// the word in lower case, as the parser gives the words it reads by default (the letters of ASCII only)
std::string Lowered(std::string_view word);
// the statement of the record, its lead ahead of it: the words of its type, quoted where they need it, one space between them
std::string Statement(Record const &record);
// the same with the line ends of the statement as it was written (Make()): each the place of the word it follows, from 0, once for
// each line end; where the lines matter (a stored scenario, whose trainsets and marks the starters find by their lines)
std::string Statement(Record const &record, std::span<std::uint32_t const> lineEnds);
// whether the line ends of a statement (Statement()) are in their order, as Make() gives them; a stored file or a stored scenario with
// them otherwise is broken
bool LineEndsFit(std::span<std::uint32_t const> lineEnds);
// the word as a statement has it: quoted where the parser would split it or take a part of it for a comment
std::string Quoted(std::string_view word);

// the words of a statement as the parser gives them, the case kept, each with the text ahead of it (white space and comments), and the
// text after the last one: false where the parser puts its words elsewhere than the scan finds them
struct Spelling {
	std::vector<std::string> words;
	std::vector<std::string> gaps;
	std::string tail;
};
// Breaks: those of the words, as writtenWords() and the game's reader of the statement split them
bool Spell(std::string_view statement, Spelling &result, char const *breaks = "\n\r\t ;");

// the record of a statement (its text from its first word to past its last, the lead given apart): the empty string on success, the
// reason why it stays text otherwise. the statement made again of the fields is read by the game's own parser (the checker of its
// type) to the same words: the same text, or a number of the same value in every type the game reads one into, or a word Canonical
// makes the same; the words Read dropped aside. Moved: the comments between the words of the statement, which a record doesn't hold;
// they go into its lead, ahead of the statement, each on a line of its own. The words the game reads to no effect (an unknown word it
// passes over, a pair of else) are left out of the fields
// and written into the lead as a comment, so that the author still sees them; Dropped, where given, gets them. A word the game reads
// as another (a word in the place of a number as 0, a word between two vertices as end) is written as the game reads it, and the
// word as written goes into the lead as a comment too; Replaced, where given, gets each as written, with what the record writes. Such
// a word is one Canonical of the type makes the same as the record's, a number or end, for any type; never *, none or an empty word,
// nor a number
// LineEnds: given, the line ends inside the statement, which Statement() puts back, so that the lead and the statement have the lines
// they had (a comment moved into the lead brings its own); a comment on a line of the words, whose line end isn't there to take, then
// keeps the statement text
std::string Make(Type const &type, std::string_view statement, std::string_view lead, Record &record, std::size_t *moved = nullptr,
                 std::vector<std::string> *dropped = nullptr, std::vector<std::pair<std::string, std::string>> *replaced = nullptr,
                 std::vector<std::uint32_t> *lineEnds = nullptr);
// the check of a record made or edited: its fields as its form has them (the kinds, the ranges, the choices, a value where it isn't
// optional), and its statement read by the game's parser to the end. the empty string when it is fine, the first fault otherwise
std::string Check(Record const &record);
// the check of one field of a record or of a group, as Check() makes it: for an editor which shows the fault at its field
std::string CheckField(Field const &field, Value const &value);
// whether a group takes a member of it: some go with a choice of the group alone (the chance with a condition of probability, the values
// of an attribute of a track), and are left out of the statement with another one. for an editor of the fields: it shows those taken,
// and gives the needed ones a value
enum class MemberUse : std::uint8_t { unused, optional, needed };
MemberUse UseOf(Field const &group, Group const &values, std::size_t member);
// the first part of it: the fields alone, for a loader which makes its object of them
std::string CheckFields(Record const &record);
// the names a record refers to, each with what it names (Field::refers)
std::vector<std::pair<std::string_view, std::string>> References(Record const &record);

// the fields of a record in a region file of version 7, and back. Write: its tag, the layout it is written in (Type::version), its form, its
// lead and the size of its values ahead of them. Read: the empty string on success, the reason otherwise (a type this build doesn't
// know, a newer layout, broken fields)
void Write(world_source_binary::FieldWriter &fields, Record const &record);
std::string Read(world_source_binary::FieldReader &fields, Record &record);

// a piece of the text of a run: text, an instance record of a prefab, or a record
struct Piece {
	std::string text;
	std::optional<world_source_prefab::Instance> instance;
	std::optional<Record> record;
	// of a record: the line ends inside its statement as written (Make()), which Text() puts back; the region files don't keep them
	std::vector<std::uint32_t> lineEnds{};
	friend bool operator==(Piece const &, Piece const &) = default;
};
// the pieces of the text of a run: the include directives of the templates as instance records (where the definitions are made,
// world_source_prefab::Maker()), the statements of the types of records as records (Making()), the rest as text. counted into the census
// File: the file of the map the text is from, for the notes of the census
std::vector<Piece> Pieces(std::string_view text, std::string_view file = {});
// how far a text given to RecordPieces() reaches: a part of its file, which more of it follows (a text between the packages of a stored
// scenario), or to the end of its file, where an include directive may end without its end word, which the parser reads to the end of
// the file (cParser::readParameters()): it is made a record with its end word
enum class TextEnd : std::uint8_t { part, file };
// where a text given to RecordPieces() begins: in its file after more of it (a package, a directive of a template), maybe in the middle
// of a line, or at the start of its file
enum class TextStart : std::uint8_t { part, file };
// the pieces of a text with the statements of the types of records as records and the rest as text, no instance records among them: of
// a stored file (world_source::StoreFile()), which isn't read with the definitions of a package. the words no statement begins with,
// which the loader passes over (state_serializer::deserialize_statement()), alone on their line go into a comment ahead of the record
// after them, "// " put ahead of the first: only where the text holds the whole line (its start, and its line end or the end of the
// file), no word of them holds a line end and no block comment follows on the line; otherwise they stay text. counted into the census
std::vector<Piece> RecordPieces(std::string_view text, std::string_view file = {}, TextEnd end = TextEnd::part, TextStart start = TextStart::part);
// the same of a text read as it is (the words passed over left as text), with where each piece is in the text (Places, one a piece, in
// their order): of a record from the start of its lead to past
// the last word of its statement, so that an editor of the text finds its statements as the scan found them
std::vector<Piece> RecordPieces(std::string_view text, std::vector<std::pair<std::size_t, std::size_t>> &places, std::string_view file = {});
// the text of the pieces, one after another: what the parser reads
std::string Text(std::vector<Piece> const &pieces);

// what the records of the writes were made of since the census was taken last: the records of each type, the statements of a type of
// records which stay text by the reason, the statements of no type of records by their keyword, and the comments moved into a lead
struct Census {
	std::map<std::string, std::size_t, std::less<>> records;
	std::map<std::string, std::size_t, std::less<>> kept;
	std::map<std::string, std::size_t, std::less<>> untyped;
	std::size_t moved{0};
	// a line for each statement kept as text with its reason, and for each word the game passes over which a record leaves out (so
	// that the author learns of it: the game's own message about the word goes away with the text), and for each word it replaces,
	// naming the statement and its file
	std::vector<std::string> notes;
	// the words the game reads to no effect, left out of their records and written in a comment ahead of them
	std::size_t dropped{0};
	// the words the game reads as another, which their records write as the game reads them, with the word in a comment ahead
	std::size_t replaced{0};
};
Census TakeCensus();
// a census taken counted again, to that since: what is made apart (the templates, world_source_prefab_records::ToRecords()) is counted
// apart without losing what was counted before
void AddToCensus(Census const &taken);

} // namespace world_source_record
