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
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "utilities/functionref.h"
#include "world/worldsourcebinary.h"

namespace scene {
struct scratch_data;
struct node_data;
} // namespace scene

class TAnimModel;

namespace simulation {
class state_serializer;
}

// the load of a scenario of version 8 straight from its records (docs/world-format-eu07.md, section 13, "Loading the records"): the
// fields of each record go into the object of its statement with no text made of them and no parser on the way, a region file at a time,
// at the start or at any time after it, as the streaming asks for it (section 9).
//
// a region file is loaded in two steps:
//  - ReadRegionFile() reads it on any thread, with no state shared with the simulation: its runs are unpacked, each record read by the
//    reader of its type into a Statement, the values of its object (an instance of a prefab: the records of its definition, read with
//    the values of the instance in their slots); a record of a type without a reader, and a text, become a Statement of text;
//  - MakeRegion() makes the statements of a region read into the objects of the scene, on the main thread, in their order, a portion
//    at a time (the budget of a frame); each run begins with no origin, rotation or scale of another run or region.
// a type whose objects only show (a model nothing can name, triangles, lines) says so (Statement::Shows()): the start makes the rest of
// a region of the logic at once and leaves these to the streaming of the tiles around the camera.
//
// the rules of a type (its defaults, its limits, what it logs) are written once: the reading of its statement is split into the reading
// of its words, which stays with the parser, and one function which takes the values read and makes the object. the text way calls it
// after it has read the words, Statement::Make() with the values read from the fields; neither has a copy of the other's rules. the
// state both share (the stacks of origin, rotate and scale, the group) is the serializer's scratchpad, as for the text.
//
// a type's reader (world/worldloadreaders.cpp lists them, one line each):
//  - decides by the form and the version of the record whether it takes it: nullptr leaves the record to the text way, counted;
//  - reads the fields of its form in the order of the form, through Fields, straight from the bytes of the record, with no
//    world_source_record::Record made (the Record stays the form of the editor and the tools), into the values of its Statement;
//  - touches nothing shared: what it reads goes into the Statement alone (the census is counted when the statement is made).
// where the order of what a type does matters (the names, the random draws, the order the events are registered in), it is the order of
// the text: the statements of a region are made one by one in the order of its runs, and the regions in the order of the package where
// they're made at the start
namespace world_load {

// whether a scenario of version 8 loads its records straight into the objects (world.load.records in eu07.ini, on by default); off,
// each record is made into its statement and read by the parser: the reference of the gate, and the way back
bool Enabled();

// the fields of a record, read in the order of its form straight from the bytes of its values (world_source_record::Write()): each read
// takes the next value. the loader knows its form, so it says what it reads: Present() for an optional field, Count() for a list, then
// each value by its kind. a slot of a prefab (a parameter, or a text of words and parameters, in the body of a definition) reads the
// word the instance being made gives it, as the parser reads that word in its place; a number is then read of the word as the parser's
// operator>> reads it
class Fields {
public:
	// Values: the bytes of the values of a record (the text after its lead in its fields). Parameters: the words of the parameters of
	// the instance whose definition holds the record, (p1) first; none for a record of a run. Missing: the word of a parameter the
	// instance doesn't give (the value declared for none, else (pN) as the template has it), by its number
	explicit Fields(std::string_view Values, std::span<std::string const> Parameters = {}, std::string (*Missing)(std::uint32_t Number) = nullptr);

	// an optional field: whether it is there
	bool Present();
	// a list field: the count of its values
	std::size_t Count();
	// a number of a real field, as the parser reads the word written for it: as a double, or as a float (the float the parser reads of
	// the word, which isn't always the float nearest to the double)
	double Real();
	float Float();
	// a whole number of an integer or a choice field, and a flag
	std::int64_t Integer();
	bool Flag();
	// a word of a text or a name field, the case and the quotes as the parser gives it with ToLower false; and as it gives it by
	// default, in lower case. valid to the next read
	std::string_view Text();
	std::string_view Lowered();
	// the word the instance gives in the slot of the next scalar field, which isn't read: for a reader which takes the word as the text
	// way does where the template can't settle it (*, a list of names); none where the record holds the value itself
	std::optional<std::string> SlotAhead();
	// a list of vertices of Components numbers each: the count of its points; then Real() or Float() of each of their numbers
	std::size_t Vertices(std::size_t Components);
	// the bytes ran out, or held what the form doesn't
	bool Failed() const;
	// a reader which doesn't take the record (returns nullptr) may say why, for the census of what is made into text
	void Refuse(std::string Reason) { refusal = std::move(Reason); }
	std::string const &Refusal() const { return refusal; }

private:
	// the kind of the scalar read next: 0 a value, 1 a parameter, 2 a text of words and parameters (world_source_record::writeScalar())
	std::uint8_t ScalarTag();
	// the word of the slot whose tag (1 or 2) was just read, lowered where Lowering is, and the word of a parameter
	std::string_view SlotWord(std::uint8_t Tag, bool Lowering);
	// the word of the next text or name field as the parser gives it, lowered where Lowering is (Text(), Lowered())
	std::string_view Word(bool Lowering);
	std::string ParameterWord(std::uint32_t Number) const;
	std::string partsPast();

	world_source_binary::FieldReader reader;
	std::span<std::string const> parameters;
	std::string (*missing)(std::uint32_t){nullptr};
	// the list of vertices being read: how many of its numbers are read and how many it has, and the slots among them (their indices
	// and their words), which follow the numbers in the bytes; past: the reader after the slots, where the next field begins
	std::size_t vertexRead{0};
	std::size_t vertexCount{0};
	std::vector<std::pair<std::uint64_t, std::string>> vertexSlots;
	std::size_t nextSlot{0};
	world_source_binary::FieldReader past{std::string_view{}};
	std::string scratch;
	std::string refusal;
};

// where a statement read comes from, for the log and for what the text way tells of it: its file of the map, the region file of the
// package and its line in the text of that file as eu07-package shows it; in the body of a definition of a prefab also the template and
// the line in it, the include of the instance being the place above. the views are into ReadRegion::bytes and the names it keeps
struct Origin {
	std::string_view package;
	std::string_view region;
	std::string_view file;
	std::size_t line{0};
	std::string_view templateFile;
	std::size_t templateLine{0};

	// as cParser::Place() names a place: file "<file>" in "<package>/<region>" (line <line>), the template ahead of it where there is one
	std::string Text() const;
};

// what Statement::Make() works with: the serializer, whose functions of the types make the objects as the text way does, and its
// scratchpad, whose placement (the stacks of origin, rotation and scale) is that of the run being made
struct Context {
	simulation::state_serializer &serializer;
	scene::scratch_data &scratchpad;
	// the layer and the instance of a template of the node, as the text way sets them (null_handle and 0 outside the editor)
	scene::node_data const &node;
	// the tile of the surroundings being made by the streaming, which the shapes and the lines made are tagged with so that it can let
	// go of them; 0 at the start and in the text way
	std::uint32_t tile{0};
	// where the models made are noted, for the streaming to let go of them; none at the start
	std::vector<TAnimModel *> *made{nullptr};
};

// a statement read from its record on any thread, made into its object on the main thread
class Statement {
public:
	explicit Statement(Origin const &Where) : where{Where} {}
	virtual ~Statement() = default;
	Statement(Statement const &) = delete;
	Statement &operator=(Statement const &) = delete;
	// makes the object as the text way makes it of the same values: inserts it, names it, logs what the text way logs
	virtual void Make(Context &Load) = 0;
	// the object only shows: the streaming of the tiles may make it later, and let go of it (a model nothing can name, triangles, lines)
	virtual bool Shows() const { return false; }
	// the statement places the ones after it (origin, rotate, scale and their ends): made with the logic and with what only shows alike, as
	// each needs the place it gives
	virtual bool Places() const { return false; }
	// the name of the model instance it makes; empty for one with none, and for the statements of the other types
	virtual std::string_view ModelName() const { return {}; }
	// the statements of the file it includes; and the text it is made into, empty for one made of its values
	virtual std::span<std::unique_ptr<Statement> const> Inner() const { return {}; }
	virtual std::string_view Words() const { return {}; }
	// where the statement is, for the log
	Origin const &Where() const { return where; }
	// the tag of the type of its record (world_source_record::Type::tag), for the census; 0 for a text of a run
	std::uint32_t Tag() const { return tag; }
	// made into text: the text way (a record no reader took, a text of a run, an instance of a prefab not yet read from its definition)
	virtual bool Text() const { return false; }
	// of a statement made into text, why, for the census; empty for one which holds no statement (white space and comments)
	virtual std::string_view Reason() const { return {}; }
	// what the census counts it as: the name of the type of its record, or what the text is
	virtual std::string_view Kind() const;

	// the tag, set by ReadRegionFile() as the reader of the type gave the statement
	void Tag(std::uint32_t const Tag) { tag = Tag; }

private:
	Origin where;
	std::uint32_t tag{0};
};

// a reader of the records of a type: the statement of the values of the record, or nullptr for a record it doesn't take (its form, its
// version), which then goes the text way. Form and Version as the record has them
using Reader = std::unique_ptr<Statement> (*)(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);

// the reader of the include directives which aren't instance records of templates (world_source_scenario::IncludeType()): the file
// made of the records of its stored file, where the parser reads that one; the text way otherwise, with the reason
std::unique_ptr<Statement> ReadIncludeRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
// the file (from the scenery folder) as an include of no parameters makes it of the records of its stored file; none where it goes the
// text way (Reason: why)
std::unique_ptr<Statement> IncludeOfRecords(std::string File, Origin const &Where, std::string &Reason);
// the include directive of the file and the parameters, as the text way gives it to the parser for an include made into text: each word
// quoted where the parser would split it (world_source_record::Quoted()), so that a parameter with a space stays one
std::string IncludeDirective(std::string_view File, std::span<std::string const> Parameters);
// the text made as the text way makes it, of the type of the tag (none: the text of a run), counted in the census with the reason
// unless that is empty
std::unique_ptr<Statement> TextStatement(Origin const &Where, std::string Text, std::uint32_t Tag, std::string Reason);

// the reader of the records of the type, by its tag (world_source_record::Type::tag); nullptr for a type without one, whose records go
// the text way (world/worldloadreaders.cpp lists them, with the game)
Reader ReaderOf(std::uint32_t Tag);

// a region file read (ReadRegionFile()): its statements in the order of its runs, each run opening with no placement of another; and why
// it couldn't be read, empty when it could. it stays where it was made (the origins of its statements view its bytes and names), held by
// the unique_ptr ReadRegionFile() gives, and can be made in parts and again (MakeRegion())
struct ReadRegion {
	std::string failure;
	// the region (or the tile of the surroundings) and whether it is of the surroundings
	std::uint64_t region{0};
	bool surroundings{false};
	// the bytes and the names the statements and their origins view
	std::string bytes;
	std::string package;
	std::string file;
	struct Run {
		std::size_t index{0};
		std::vector<std::unique_ptr<Statement>> statements;
	};
	std::vector<Run> runs;

	ReadRegion() = default;
	ReadRegion(ReadRegion const &) = delete;
	ReadRegion &operator=(ReadRegion const &) = delete;
};
// reads the region file of the package (Package: its folder, Region: the file's name in it, logic/<region>.eu07 or
// surroundings/<tile>.eu07), on any thread: it touches nothing shared, the census too is counted as the region is made
std::unique_ptr<ReadRegion> ReadRegionFile(std::string const &Package, std::string const &Region);
// what MakeRegion() makes of a region: all of it, the logic alone (leaving what only shows), or what only shows
enum class Part : std::uint8_t { all, logic, shows };
// where the making of a part of a region goes on from: one for each part being made, which the caller keeps, and resets to make a part
// again (after the streaming let go of it)
struct Cursor {
	std::size_t run{0};
	std::size_t statement{0};
};
// makes the statements of the part of the region, from the cursor on, until Budget runs out, on the main thread: true once all of the
// part are made. each run begins with no placement, the scratchpad's placement left as it was found
bool MakeRegion(ReadRegion const &Region, Context &Load, Part What, Cursor &From, std::chrono::steady_clock::duration Budget);

// the text way: the statements of the text read by the parser as a scenery file holds them, with the placement of the scratchpad, their
// place in the log as the parser of the text of the package names it. defined with the serializer (simulationstateserializer.cpp)
void MakeText(Context &Load, std::string const &Text, Origin const &Where);
// the group of the nodes of an included template (.inc) opened, and closed, as the parser opens and closes it around the file of the
// include. defined with the serializer
void TemplateGroup(bool Open);
// an instance of a prefab whose definition holds its body as records is made of them (ReadRegionFile()): the bodies read and the
// templates looked at on the disk are kept for the load. Forget: as a new load starts
void ForgetTemplates();

// a package of a map made from its records at the start of a load: its region files read on threads, then made in the order of the
// runs of the package (the order of the text), a slice of time at a time
class PackageLoad {
public:
	// whether the package in the folder is of the binary form, which a load from records takes
	static bool Takes(std::string const &Folder);
	// reads the package file and all its region files, these on threads; Failure() tells why they couldn't be. Surroundings false: the
	// files of the tiles of the surroundings aren't read, their names are kept (Surroundings()) for the streaming to read them
	explicit PackageLoad(std::string Folder, bool Surroundings = true);
	std::string const &Failure() const { return failure; }
	// makes the part of the statements of the runs, from where it stopped, until Budget runs out: true once all are made
	bool Make(Context &Load, Part What, std::chrono::steady_clock::duration Budget);
	// the regions read, for the streaming to keep
	std::vector<std::unique_ptr<ReadRegion>> &Regions() { return regions; }
	// the names of the files of the tiles of the surroundings left unread, in the folder of the package
	std::vector<std::string> const &Surroundings() const { return surroundings; }

private:
	std::string failure;
	std::vector<std::unique_ptr<ReadRegion>> regions;
	std::vector<std::string> surroundings;
	// the runs in the order of the package: the region and the run in it
	std::vector<std::pair<ReadRegion const *, std::size_t>> order;
	std::size_t next{0};
	std::size_t statement{0};
};

// how the records of a load were loaded, by the names of their types: straight into the objects, or made into text (a type without a
// loader, or a record its loader didn't take). Log() writes it, "World load: N statements made into text, by type" first
struct Census {
	std::map<std::string, std::size_t, std::less<>> loaded;
	// by the type and the reason
	std::map<std::pair<std::string, std::string>, std::size_t> text;
};
// counts the statement as it is made: loaded, or made into text with its reason (one with none, white space and comments, isn't counted)
void Count(Statement const &Made);
Census TakeCensus();
void Log(Census const &Done);

// the names of the model instances of the logic the streaming makes only around the camera (scenario_index::Name::streamed): their
// statements only show (Statement::Shows()), like those of the models nothing can name. the load of a scenario sets them, none when it
// doesn't stream; on the main thread
void StreamNames(std::vector<std::string> Names);
bool Streamed(std::string_view Name);
// the models of the names, in their order, are made at the start after all
void KeepFromStreaming(std::span<std::string const> Names);

// the models whose statements the regions hold and leave to the streaming by their names, and those of them more than one statement makes
struct LeftModels {
	std::set<std::string, std::less<>> names;
	std::set<std::string, std::less<>> repeated;
};
LeftModels ModelsLeft(std::span<std::unique_ptr<ReadRegion> const> Regions);
// gives Make the statements of the region which are Wanted, counted in the census, and those which place them, in the order of its runs;
// Begin is called as each run begins. of a run with none wanted, nothing
void VisitStatements(ReadRegion const &Region, function_ref<bool(Statement const &)> Wanted, function_ref<void()> Begin,
                     function_ref<void(Statement &)> Make);

// whether a model of the name is looked for
using NameTest = std::function<bool(std::string_view)>;
// whether the statement, or one of the file it includes, makes a model the test takes the name of
bool MakesModel(Statement const &Made, NameTest const &Wanted);
// a tile of the surroundings which makes a model looked for: its place among the files searched, what was read of it, and whether the
// name is in a text of it, whose statements are only known as it is made
struct FoundTile {
	std::size_t file{0};
	std::unique_ptr<ReadRegion> region;
	bool text{false};
};
// reads the files (each the folder of its package and its name in it) on threads and gives back those which make a model the test
// takes the name of, in their order. Wanted is called on the threads. the files of the models of the rest aren't read ahead
std::vector<FoundTile> FindModels(std::span<std::pair<std::string, std::string> const> Files, NameTest const &Wanted);
// whether the thread reads files only to look for a model, whose records don't tell of the models to read ahead (FindModels())
bool OnlySearching();
// the models of the names were made at the start of their tiles, which leave them out as they are streamed (MadeAtStart()); a new load
// forgets them (StreamNames())
void MakeAtStart(std::set<std::string, std::less<>> Names);
bool MadeAtStart(Statement const &Made);

// the float the parser reads of the word written for the double (world_source_record::Word()): the float nearest to the double, but
// where the double is right between two floats, the one the word reads as
float FloatOf(double Value);
// a word as the parser gives it by default: its ascii letters in lower case (cParser's ToLower)
std::string Lower(std::string_view Word);
// a number of the word as the parser's operator>> reads it into a number holding Into (cParser::parseNumber(), else a stream, which may
// leave it as it was)
void ReadNumber(std::string_view Word, double &Into);
void ReadNumber(std::string_view Word, float &Into);
void ReadNumber(std::string_view Word, std::int64_t &Into);

} // namespace world_load
