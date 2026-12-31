/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"

// the definitions of the prefabs as records (docs/world-format-eu07.md, section 13, "Prefabs as records"): the template of a definition
// made into its body, the statements of the types of records as records whose values may be its parameters (slots: a parameter, a text
// of words and parameters) and the rest as text with its (pN) in it, with its parameters declared (a number, a name, a type, a value for
// an instance without one). an instance is made of the body with its values put into the slots, not into the text: the records give
// their statements with the values (world_source_record::Statement()), and the parser reads them as it reads the template expanded. an
// edited body is written back as the bytes of a template, which old builds read, and is a definition of a name of its own
namespace world_source_prefab_records {

// the body of a definition
struct Body {
	std::vector<world_source_prefab::Declaration> parameters;
	std::vector<world_source_record::Piece> pieces;
	// that of the definition (world_source_prefab::Definition::category), which an edited body keeps
	std::optional<budget_category::Category> category{};

	friend bool operator==(Body const &, Body const &) = default;
};

// the body of the definition: its statements of the types of records as records with their (pN) as slots, where the game reads the
// statement of the record with any value as it reads the template (a parameter in a number reads as one); the rest text. its
// parameters: those declared, or else (p1) to (pN) with no name, their types from the fields their slots are in
Body MakeBody(world_source_prefab::Definition const &definition);
// the body packed as the definition of version 8 holds it (world_source_prefab::Definition::body): its pieces, each a text or a record
// with its line ends, and back (the reason why it can't be read, empty on success)
std::string PackBody(Body const &body);
std::string UnpackBody(std::string_view packed, std::vector<world_source_record::Piece> &pieces);
// whether no statement of the body is text: its text is white space and comments, as the parser reads it
bool Complete(Body const &body);
// the definition of a text made one of records (version 8), without the text, where its body is complete: true where it is. its name
// stays the one of its text
bool ToRecords(world_source_prefab::Definition &definition);
// what ToRecords() made since the census was taken last: the records of the templates, the statements which stay text, and how many
// definitions are of records and how many keep their text
struct TemplateCensus {
	struct Definitions {
		std::size_t records{0};
		std::size_t text{0};
	};
	world_source_record::Census records;
	Definitions definitions;
};
TemplateCensus TakeTemplateCensus();
// the body of a definition: read from its records, or made of its text (MakeBody())
Body BodyOf(world_source_prefab::Definition const &definition);
// the text of the template of a definition: its bytes, or the text of its records
std::string TextOf(world_source_prefab::Definition const &definition);
// the type of a parameter by the fields of the records it is a slot of: a number, a text, the kind of object a name names; any where
// the fields don't agree, or it is in the text only
world_source_prefab::ParameterType InferredType(Body const &body, std::uint32_t number);
// the text an instance of the values reads: the records with the values in their slots (a value missing: the one declared for none,
// else (pN) as the template has it), the text as it is, (pN) of a value missing put in where one is declared, the rest of the (pN)
// left to the parser, which puts in the values of the directive
std::string Instantiate(Body const &body, std::vector<std::string> const &values);
// the bytes of the template of the body: the records with their slots as (pN), the text as it is
std::string TemplateBytes(Body const &body);
// the record of a statement of a template, made with its parameters as sentinels (world_source_record::SentinelWord()), with the
// sentinels made slots as MakeBody() makes them; false where a parameter stands where its field holds none
bool SlotsOfRecord(world_source_record::Record &record);
// the definition of an edited body: of its bytes, its nested templates given by the maker, with its declared parameters; the reason
// why it can't be made otherwise
std::string MakeEdited(Body const &body, world_source_prefab::DefinitionMaker nested, world_source_prefab::Definition &result);

// the templates the parser read from their definitions (world_source_prefab::ReadNoted()), by the names the directives give them:
// NoteRead a definition read for the file (in the folder of the sceneries), Forget all as a new load starts. InstanceText: the text an
// include of the template with the parameters reads, of the body of its definition (Instantiate()), a value of more than one word left
// to the parser as (pN); none for a template read from its file, as a file that is there wins
// NoteRead makes the body of a definition once for a file: it returns the number of its records when it made it, none when the file
// had one already
std::optional<std::size_t> NoteRead(std::string_view file, world_source_prefab::Definition const &definition);
void ForgetRead();
std::optional<std::string> InstanceText(std::string_view file, std::vector<std::string> const &parameters);

// the word of a type of parameter, and back
std::string_view TypeName(world_source_prefab::ParameterType type);
std::optional<world_source_prefab::ParameterType> TypeOf(std::string_view name);

} // namespace world_source_prefab_records
