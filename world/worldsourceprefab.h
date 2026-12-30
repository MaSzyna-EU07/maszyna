/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "utilities/functionref.h"
#include "world/budgetcategory.h"
#include "world/worldcache.h"
#include "world/worldsourcebinary.h"

// the prefabs of the source packages of the world format (docs/world-format-eu07.md, section 13, "Prefabs in the packages"): the
// include directive of a template in the text of a run is kept in a region file of version 6 as an instance record (the template, the
// values of its parameters, the editor's marks ahead of it), and the template once, as a definition named by the hash of its bytes and
// of the definitions of the templates it includes, in the store of the prefabs beside the packages. read, a record gives back its
// directive, byte for byte, and the parser reads the template from its definition where its file isn't there, so the scenery is the
// one of the text
namespace world_source_prefab {

// a definition of a prefab, a file of the binary form of its own kind
inline constexpr std::uint32_t definition_type{world_cache::four_cc('E', 'S', 'P', 'F')};

// an instance record: the include directive of a template, as a run holds it
struct Instance {
	// the name of the definition of its template in the store (Name())
	std::uint64_t definition{0};
	// the template as the directive names it, and the values of its parameters, as written
	std::string file;
	std::vector<std::string> parameters;
	// the lines of the editor's marks (//$) right ahead of the directive, with their line ends
	std::string marks;
	// what separates the words of the directive (include, the file, the parameters, end: white space, ;), when it isn't one space each
	std::vector<std::string> separators;
	// of the traction (tr/, tra/): the parser leaves it out with loadtraction off, as it does the directive
	bool traction{false};
	// never left out by the budget of its category (budget_category). not in its directive, so a run made anew of its text has it from
	// world_source::run::kept
	bool keep{false};

	friend bool operator==(Instance const &, Instance const &) = default;
};

// a piece of the text of a run: text as it is, or an instance record
struct Piece {
	std::string text;
	std::optional<Instance> instance;

	friend bool operator==(Piece const &, Piece const &) = default;
};

// the fields of an instance record in a region file of version 6, and back; false if they run past the end of the fields. Typed (version
// 8): each value of a parameter by its kind, a whole number or a real where its shortest form (world_source_record::Word()) gives its
// spelling back, which the value then is in every place the template has the parameter, a text otherwise
void Write(world_source_binary::FieldWriter &fields, Instance const &instance, bool typed = false);
bool Read(world_source_binary::FieldReader &fields, Instance &instance, bool typed = false);
// the piece of a region file of version 8 holding an instance record with typed values
inline constexpr std::uint8_t typed_instance_piece{3};
// the text of the record: its marks and its directive, byte for byte as they were
std::string Directive(Instance const &instance);
// the text of the pieces, one after another
std::string Text(std::vector<Piece> const &pieces);

// what a statement of a template is, for the census and for what is to come of the prefabs (the geometry as EU07M blocks, the logic
// once with places for the parameters)
enum class StatementKind : std::uint8_t { geometry, logic, transformation, include };
struct Statement {
	StatementKind kind{StatementKind::logic};
	// the keyword, or the type of a node, and its name, with the places of the parameters as the template has them
	std::string keyword;
	std::string name;

	friend bool operator==(Statement const &, Statement const &) = default;
};
// a place of a parameter in the bytes: (pN) at the offset
struct Place {
	std::uint64_t offset{0};
	std::uint32_t parameter{0};

	friend bool operator==(Place const &, Place const &) = default;
};
// the highest number of a parameter a definition has: a (pN) of a higher one, or a broken one ((p-1), in a comment too), stays in the
// text for the parser, and isn't counted among its parameters
inline constexpr std::uint32_t parameter_limit{999};
// a template the template includes, by the name its directive gives, and its definition
struct Nested {
	std::string file;
	std::uint64_t definition{0};

	friend bool operator==(Nested const &, Nested const &) = default;
};

// what a parameter of a prefab names or holds, for the editors: any word, a number, a text, or the name of an object of a kind
enum class ParameterType : std::uint8_t { any, number, text, track, model, texture, event, memoryCell, sound, name };
inline constexpr std::uint8_t last_parameter_type{static_cast<std::uint8_t>(ParameterType::name)};
// a parameter of a definition as declared: its number (pN), a name, what it holds, and the value an instance without one takes
struct Declaration {
	std::uint32_t number{0};
	std::string name;
	ParameterType type{ParameterType::any};
	std::optional<std::string> fallback;

	friend bool operator==(Declaration const &, Declaration const &) = default;
};

// the definition of a prefab: the template as its file holds it, and what it is made of. not the name of the file: the same bytes
// under two names are one definition
struct Definition {
	// the text of the template; empty in a definition whose body is records (version 8), whose text is made of them
	// (world_source_prefab_records::TextOf())
	std::string bytes;
	// the places of its parameters, and the highest number among them, up to parameter_limit
	std::vector<Place> places;
	std::uint32_t parameters{0};
	std::vector<Statement> statements;
	std::vector<Nested> nested;
	// its last rotate isn't 0 0 0: the rotation carries over to what follows its instances, as the loader has it
	bool leavesRotation{false};
	// its parameters as an editor declared them (world/worldsourceprefabrecords.h): none for a definition made of a template, whose
	// parameters are (p1) to (pN) with no name nor type. a definition with them is of version 7 of the binary form, and they go into
	// its name
	std::vector<Declaration> declared;
	// the hash of the text of the template (Hash()), which its name is made of: kept by a definition whose body is records, so that its
	// name is the one of its text, and a template changed on the disk is another definition
	std::uint64_t source{0};
	// the body as records with slots, packed (world_source_prefab_records::PackBody()): a definition with it holds no text of its
	// template, its places none, and is of version 8 of the binary form
	std::string body;
	// what it is, for the settings of the picture (budget_category): none held where its name tells nothing. held, the definition is of
	// version 9 of the binary form, and it goes into its name, as two templates of the same bytes may be of two categories
	std::optional<budget_category::Category> category;

	friend bool operator==(Definition const &, Definition const &) = default;
};

// the word which ends a node of the type, and a statement of the keyword, as the loader reads them (both in lower case); empty for
// one the scan of the statements doesn't know
std::string_view NodeEnd(std::string_view type);
std::string_view StatementEnd(std::string_view keyword);

// FNV-1a of 64 bits of the bytes
std::uint64_t Hash(std::string_view bytes);
// the name of a definition: the hash of the bytes of its template (its source, where it has no bytes) and of the names of the
// definitions of the templates it includes, so that a template whose nested one changed is another definition; then of its declared
// parameters and of its category, where it has them
std::uint64_t Name(Definition const &definition);

// gives the definition of the template its directive names (the name relative to the folder of the sceneries), made and stored, none
// if it can't be read or made (MakeDefinition()). set by the load where the packages are written in the binary form
// (world.binary.standalone), none otherwise: the directives then stay text. setting it forgets what Made() gave
using DefinitionMaker = std::optional<std::uint64_t> (*)(std::string const &file);
void MakeDefinitions(DefinitionMaker maker);
DefinitionMaker Maker();
// what the maker gives for the file, asked once for each name until the maker is set again: one definition of a template in all the
// packages a load or a compile writes. a template the records read name (Noted()) keeps that definition, whether it is there or not,
// with or without a maker: a package the editor saves names one definition of it. none for another template without a maker
std::optional<std::uint64_t> Made(std::string const &file);

// the definition of the template of the bytes, its nested templates given by the maker (when there is one). returns the empty string on
// success, the reason why its instances stay directives otherwise (a template included by a name with a parameter in it, a nested
// template which can't be made, nested too deep)
std::string MakeDefinition(std::string bytes, DefinitionMaker nested, Definition &result);

// the file of the definition in the store of the prefabs: source/prefabs/<hash, 16 hexadecimal digits>.eu07 in the folder of the
// sceneries
std::string StoreName(std::string const &sceneryFolder, std::uint64_t definition);
// the definition packed, as its file holds it, and back. Unpack checks its name (Name()) against the one it is read by
std::string Pack(Definition const &definition);
std::string Unpack(std::string_view packed, std::uint64_t definition, Definition &result);

// what the records of the writes were made of since the census was taken last (TakeCensus())
struct Census {
	std::size_t instances{0};
	// the directives which stay text, by the reason
	std::map<std::string, std::size_t, std::less<>> kept;
	// the definitions and their instances; the sets of the values of the parameters, by their hash, of each
	std::map<std::uint64_t, std::size_t> uses;
	std::map<std::uint64_t, std::set<std::uint64_t>> parameterSets;
	// the values of the parameters of the typed instance records written: numbers and texts
	std::size_t numbers{0};
	std::size_t texts{0};
	// the templates an include directive which stays text names (TextUseName()), and whether one names none (a random set, a file
	// named by a parameter, a directive without its end): the parser reads their files
	std::set<std::string, std::less<>> textUses;
	bool unnamedTextUse{false};
};
Census TakeCensus();
// the templates the include directives of a text which stays text name (TextUseName()), into the text uses of the census (Counted, or
// that of the writes), whatever the statements around them: of the rest of a run the scan of the statements gives up on, of a template
// whose definition is refused, of a stored file. dropRecordTemplates() keeps the files of these templates
void CountTextUses(std::string_view text, Census &counted);
void CountTextUses(std::string_view text);
// the name of a template as a directive names it, compared whatever the slashes and the case
std::string TextUseName(std::string_view file);

// the pieces of the text of a run: its include directives of templates at the level of the statements as records, each whose
// template has a definition (Made()) and whose bytes the record gives back; the rest as text. counted into the census
std::vector<Piece> Pieces(std::string_view text);

// the instances of the packages read, which the parser reads the templates of from their definitions where their files aren't there
// (ReadNoted()). Note: a record read; Forget: all of them, as a new load starts
void Note(std::string const &file, std::uint64_t definition);
void Forget();
// takes back a definition noted for the file (an edit undone)
void Unnote(std::string const &file, std::uint64_t definition);
// the definition the records read name for the template (as a directive names it): the first one read. none if no record named it
std::optional<std::uint64_t> Noted(std::string const &file);
// while it stands, Noted() gives these definitions alone on this thread (by the NotedName() of their templates), whatever is noted by the
// others: a tool with a package open reads others meanwhile
class OnlyDefinitions {
public:
	explicit OnlyDefinitions(std::map<std::string, std::uint64_t, std::less<>> definitions);
	OnlyDefinitions(OnlyDefinitions const &) = delete;
	OnlyDefinitions &operator=(OnlyDefinitions const &) = delete;
	~OnlyDefinitions();

private:
	std::map<std::string, std::uint64_t, std::less<>> m_definitions;
	std::map<std::string, std::uint64_t, std::less<>> const *m_before;
};
// whether the word (in lower case) is the end word of a statement the scan of the statements knows (endmodel, endevent, endcatenary,
// ...), "end" left out
bool IsEndWord(std::string_view word);
// the name a template is noted by: its file as a directive names it, in lower case, with / between its folders
std::string NotedName(std::string_view file);
// the bytes of the template of the file (as the parser names it: in the folder of the sceneries) from its definition, when a record
// read named it (of a definition of records, the text of its records; false where they can't be read); the definitions of the templates it includes are noted then. the records read naming other definitions of the same
// template are an error in the log, once for the template, and the first one read is used. Path: the file of a definition as it is on
// the disk. Read: the definition read, where the caller wants it. Text: false where the caller only asks whether it's there, so that
// the text of a definition of records isn't made
bool ReadNoted(std::string const &sceneryFolder, std::string const &name, function_ref<std::string(std::string const &)> path, std::string &bytes, Definition *read = nullptr, bool text = true);

} // namespace world_source_prefab
