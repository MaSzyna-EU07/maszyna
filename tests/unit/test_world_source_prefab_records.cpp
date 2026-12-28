#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include <algorithm>
#include <string>
#include <variant>
#include <vector>

#include "utilities/parser.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

// the definitions of the prefabs as records (world/worldsourceprefabrecords.h): a template made into records with its parameters as
// slots, an instance made of them with its values read by the parser as the template expanded by the parser, the parameters declared
// with names, types and values for none, and an edited body a definition of its own name

namespace {

using world_source_prefab::ParameterType;
using world_source_record::Parameter;

std::string const cellTemplate{"// a cell and its log\n"
                               "node -1 0 (p1) memcell (p4) 0 0 (p2) 1 2 none endmemcell\n"
                               "event (p1)_log logvalues 0 (p1) endevent\n"
                               "node 1 0 (p1)_box model 0 0 0 0 (p3).t3d none\n"};

world_source_prefab::Definition definitionOf(std::string const &bytes) {
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(bytes, nullptr, definition).empty());
	return definition;
}

// the tokens the parser reads of the text with the parameters, as the loader reads a template
std::vector<std::string> tokensOf(std::string const &text, std::vector<std::string> const &parameters) {
	cParser parser{text, cParser::buffer_TEXT, "", true, parameters};
	parser.expandIncludes = false;
	std::vector<std::string> tokens;
	for (auto token{parser.getToken<std::string>(true)}; false == token.empty(); token = parser.getToken<std::string>(true))
		tokens.push_back(token);
	return tokens;
}

std::size_t recordsOf(world_source_prefab_records::Body const &body) {
	return static_cast<std::size_t>(std::ranges::count_if(body.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }));
}

} // namespace

TEST_CASE("a template is made into records with its parameters as slots, the rest of it text") {
	world_source_checks::Register();
	auto const body{world_source_prefab_records::MakeBody(definitionOf(cellTemplate))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(recordsOf(body) == 2);
	REQUIRE(body.pieces.front().record.has_value());
	auto const &cell{*body.pieces.front().record};
	CHECK(cell.lead == "// a cell and its log\n");
	CHECK(cell.values[2].items.front() == world_source_record::Scalar{Parameter{1}});
	CHECK(cell.values[3].items.front() == world_source_record::Scalar{Parameter{4}});
	CHECK(world_source_record::Check(cell).empty());
	// the model isn't a type of records: text, its (pN) in it
	CHECK(body.pieces.back().text.find("(p1)_box model 0 0 0 0 (p3).t3d") != std::string::npos);
	REQUIRE(body.parameters.size() == 4);
	CHECK(body.parameters[0].type == ParameterType::any);
	CHECK(body.parameters[1].type == ParameterType::text);
	CHECK(body.parameters[2].type == ParameterType::any);
	CHECK(body.parameters[3].type == ParameterType::number);
	CHECK(body.parameters[3].name.empty());
	// written back, the template reads as it did
	CHECK(tokensOf(world_source_prefab_records::TemplateBytes(body), {"a", "b", "c", "1"}) == tokensOf(cellTemplate, {"a", "b", "c", "1"}));
}

TEST_CASE("a statement with a word the game passes over is a record of its template, the word noted in its lead as the scan notes it") {
	world_source_checks::Register();
	auto const body{world_source_prefab_records::MakeBody(
	    definitionOf("node 1000 0 none model 0 0 0 0 tpl/a.t3d (p1) none endmodel\nnode 800 0 none model 1 0 2 -90 tpl/b.t3d none endmodel\n"))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(recordsOf(body) == 2);
	CHECK(world_source_prefab_records::Complete(body));
	REQUIRE(body.pieces.front().record.has_value());
	CHECK(body.pieces.front().record->lead.find("left out of its record: none") != std::string::npos);
}

TEST_CASE("a parameter with a sign in a number of a cell or an event, and one in a comment on the line of a statement, are records of its template") {
	world_source_checks::Register();
	std::string const signedNumbers{"node -1 0 (p1)_mem memcell -(p6) 0 (p7) SetVelocity -1 -1 none endmemcell\nevent (p1)_go updatevalues -(p2) (p1)_mem text 1 2 endevent\n"};
	auto const body{world_source_prefab_records::MakeBody(definitionOf(signedNumbers))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(recordsOf(body) == 2);
	CHECK(world_source_prefab_records::Complete(body));
	REQUIRE(body.pieces.front().record.has_value());
	CHECK(world_source_record::Word(body.pieces.front().record->values[3].items.front()) == "-(p6)");
	CHECK(tokensOf(world_source_prefab_records::TemplateBytes(body), {"a", "1.5", "4", "", "", "-2", "3"})
	      == tokensOf(signedNumbers, {"a", "1.5", "4", "", "", "-2", "3"}));
	// the parameter in the comment isn't one of the words: the comment goes ahead of the statement on its line
	std::string const commented{"event (p1)+ multiple 0 none /* (p1)_wz1 */ (p1)_0 (p1)_v endevent\nevent (p1)_0 switch 0 (p1) 0 endevent\n"};
	auto const other{world_source_prefab_records::MakeBody(definitionOf(commented))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(recordsOf(other) == 2);
	REQUIRE(other.pieces.front().record.has_value());
	CHECK(other.pieces.front().record->lead == "/* (p1)_wz1 */ ");
	CHECK(tokensOf(world_source_prefab_records::TemplateBytes(other), {"z1"}) == tokensOf(commented, {"z1"}));
}

TEST_CASE("an instance made of the records reads as the template expanded by the parser") {
	world_source_checks::Register();
	auto const body{world_source_prefab_records::MakeBody(definitionOf(cellTemplate))};
	static_cast<void>(world_source_record::TakeCensus());
	for (std::vector<std::string> const &values : {std::vector<std::string>{"Cell_A", "Hello", "box", "12.50"}, std::vector<std::string>{"cell_b", "x"}, std::vector<std::string>{}}) {
		auto const text{world_source_prefab_records::Instantiate(body, values)};
		CHECK(tokensOf(text, values) == tokensOf(cellTemplate, values));
	}
	// the slots hold the values, not the parser
	CHECK(world_source_prefab_records::Instantiate(body, {"cell_c", "t", "b", "7"}).find("node -1 0 cell_c memcell 7 0 0 t 1 2 none endmemcell") != std::string::npos);
}

TEST_CASE("a statement with words the game reads as others is a record in a template too, the note of them in its lead") {
	world_source_checks::Register();
	std::string const lamp{"origin (p2) (p3) (p4)\nrotate 0 (p5) 0\nnode -1 0 none model 0 0 0 0 lamp.t3d none lights 3.7.75 endmodel\nrotate 0 0 0\nendorigin\n"};
	auto const body{world_source_prefab_records::MakeBody(definitionOf(lamp))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(recordsOf(body) == 5);
	// the lights as the game reads them, the words as written in a closed comment ahead of the statement, as the scan puts it
	auto const model{std::ranges::find_if(body.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value() && piece.record->lead.find("/* ") != std::string::npos; })};
	REQUIRE(model != body.pieces.end());
	CHECK(model->record->lead.find("3.7.75") != std::string::npos);
}

TEST_CASE("a statement whose record would lose a parameter, in a flag or a choice, is kept as text as written") {
	world_source_checks::Register();
	// the flag of visible reads any word but true, yes and 1 as 0, the state of a disconnector only its words: no slot holds (p1) there
	std::string const flagged{"event (p2)_show visible 0 (p2) (p1) endevent\n"
	                          "event (p2)_set disconnector 0.5 (p2) (p1) endevent\n"
	                          "event (p2)_log logvalues 0 (p2) endevent\n"};
	auto const body{world_source_prefab_records::MakeBody(definitionOf(flagged))};
	static_cast<void>(world_source_record::TakeCensus());
	// the first two as their text, the third a record; however the white space between them falls into pieces
	std::string kept;
	std::vector<std::string> records;
	for (auto const &piece : body.pieces) {
		if (piece.record.has_value())
			records.push_back(world_source_record::Statement(*piece.record));
		else if (records.empty())
			kept += piece.text;
		else
			CHECK(piece.text.find_first_not_of(" \t\r\n") == std::string::npos);
	}
	CHECK(kept.substr(0, kept.find_last_not_of(" \t\r\n") + 1) == "event (p2)_show visible 0 (p2) (p1) endevent\nevent (p2)_set disconnector 0.5 (p2) (p1) endevent");
	REQUIRE(records.size() == 1);
	CHECK(records.front().find("logvalues") != std::string::npos);
	for (std::vector<std::string> const &values : {std::vector<std::string>{"1", "sw"}, std::vector<std::string>{"0", "sw"}, std::vector<std::string>{"open", "d"}})
		CHECK(tokensOf(world_source_prefab_records::Instantiate(body, values), values) == tokensOf(flagged, values));
	// the parameter in the type's word of a record of its own: the type is only known with the value
	auto const chosen{world_source_prefab_records::MakeBody(definitionOf("event e (p1) 0 none endevent\n"))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(std::ranges::none_of(chosen.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }));
	CHECK(world_source_prefab_records::TemplateBytes(chosen) == "event e (p1) 0 none endevent\n");
}

TEST_CASE("the declared parameters have names, types and values for an instance without one, and go into the name of the definition") {
	world_source_checks::Register();
	auto const definition{definitionOf(cellTemplate)};
	auto body{world_source_prefab_records::MakeBody(definition)};
	static_cast<void>(world_source_record::TakeCensus());
	// as made: the definition of the template alone, of its name
	world_source_prefab::Definition same;
	REQUIRE(world_source_prefab_records::MakeEdited(body, nullptr, same).empty());
	CHECK(same.declared.empty());
	CHECK(world_source_prefab::Name(same) == world_source_prefab::Name(definitionOf(world_source_prefab_records::TemplateBytes(body))));

	body.parameters[0].name = "cell";
	body.parameters[0].type = ParameterType::memoryCell;
	body.parameters[3].fallback = "5";
	CHECK(world_source_prefab_records::Instantiate(body, {"cell_d", "t", "b"}).find("node -1 0 cell_d memcell 5 0 0 t") != std::string::npos);
	world_source_prefab::Definition edited;
	REQUIRE(world_source_prefab_records::MakeEdited(body, nullptr, edited).empty());
	CHECK(edited.declared == body.parameters);
	CHECK(world_source_prefab::Name(edited) != world_source_prefab::Name(same));
	// packed in a file of version 7, read back by its name with what was declared
	auto const packed{world_source_prefab::Pack(edited)};
	CHECK(static_cast<std::uint8_t>(packed[8]) == world_source_binary::record_version);
	world_source_prefab::Definition read;
	REQUIRE(world_source_prefab::Unpack(packed, world_source_prefab::Name(edited), read).empty());
	CHECK(read == edited);
	CHECK(world_source_prefab_records::MakeBody(read).parameters == body.parameters);
	CHECK(static_cast<std::uint8_t>(world_source_prefab::Pack(same)[8]) == world_source_binary::prefab_version);
	CHECK(world_source_prefab_records::TypeOf(world_source_prefab_records::TypeName(ParameterType::memoryCell)) == ParameterType::memoryCell);
	CHECK_FALSE(world_source_prefab_records::TypeOf("nothing").has_value());
}

TEST_CASE("an include of a template read from its definition reads the instance of its records") {
	world_source_checks::Register();
	world_source_prefab_records::ForgetRead();
	CHECK_FALSE(world_source_prefab_records::InstanceText("tpl/cell.inc", {"a"}).has_value());
	world_source_prefab_records::NoteRead("tpl\\Cell.inc", definitionOf(cellTemplate));
	static_cast<void>(world_source_record::TakeCensus());
	auto const text{world_source_prefab_records::InstanceText("tpl/cell.inc", {"cell_e", "t", "b", "1"})};
	REQUIRE(text.has_value());
	CHECK(tokensOf(*text, {"cell_e", "t", "b", "1"}) == tokensOf(cellTemplate, {"cell_e", "t", "b", "1"}));
	world_source_prefab_records::ForgetRead();
	CHECK_FALSE(world_source_prefab_records::InstanceText("tpl/cell.inc", {"a"}).has_value());
}

TEST_CASE("the census of the templates names the words their records leave out, and the census of the writes keeps its own") {
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	static_cast<void>(world_source_prefab_records::TakeTemplateCensus());
	auto definition{definitionOf("event (p1)_go multiple 0.0 none (p1) condition porpbaility 0.9 randomdelay 15 endevent\n")};
	REQUIRE(world_source_prefab_records::ToRecords(definition));
	auto const census{world_source_prefab_records::TakeTemplateCensus()};
	CHECK(census.records.dropped == 2);
	CHECK(census.records.notes.size() == 2);
	CHECK(world_source_record::TakeCensus().notes.empty());
}

TEST_CASE("a definition whose statements are all records is stored as them, without the text of its template, and read back") {
	world_source_checks::Register();
	std::string const cells{"// a cell and its log\n"
	                        "node -1 0 (p1) memcell (p4) 0 0 (p2) 1 2 none endmemcell\n"
	                        "event (p1)_log logvalues 0 (p1) endevent\n"
	                        "event (p1)_set updatevalues (p3) (p1) (p2) 1 2 endevent // the last\n"};
	auto definition{definitionOf(cells)};
	auto const name{world_source_prefab::Name(definition)};
	auto const made{world_source_prefab_records::MakeBody(definition)};
	REQUIRE(world_source_prefab_records::ToRecords(definition));
	auto const census{world_source_prefab_records::TakeTemplateCensus()};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(census.definitions.records == 1);
	CHECK(census.definitions.text == 0);
	CHECK(definition.bytes.empty());
	CHECK(world_source_prefab::Name(definition) == name);
	auto const packed{world_source_prefab::Pack(definition)};
	CHECK(static_cast<std::uint8_t>(packed[8]) == world_source_binary::prefab_record_version);
	// no statement as text in the file: its keywords and end words aren't there
	for (auto const *word : {"node", "memcell", "endmemcell", "event", "endevent", "(p1)"})
		CHECK(packed.find(word) == std::string::npos);
	world_source_prefab::Definition read;
	REQUIRE(world_source_prefab::Unpack(packed, name, read).empty());
	CHECK(world_source_prefab::Unpack(packed, name + 1, read) == "its bytes aren't those of its name");
	REQUIRE(world_source_prefab::Unpack(packed, name, read).empty());
	auto const body{world_source_prefab_records::BodyOf(read)};
	CHECK(body == made);
	// its instances and its text read as those of the template
	for (std::vector<std::string> const &values : {std::vector<std::string>{"Cell_A", "Hello", "box", "12.50"}, std::vector<std::string>{"cell_b", "x"}}) {
		CHECK(tokensOf(world_source_prefab_records::Instantiate(body, values), values) == tokensOf(cells, values));
		CHECK(tokensOf(world_source_prefab_records::TextOf(read), values) == tokensOf(cells, values));
	}
	// a broken body is refused
	std::vector<world_source_record::Piece> broken;
	CHECK_FALSE(world_source_prefab_records::UnpackBody(std::string_view{read.body}.substr(0, read.body.size() - 1), broken).empty());
}

TEST_CASE("a template read from the definition of records a record names gives the text of its records, to the parser and to Export to .scn alike") {
	world_source_checks::Register();
	test::scratch_folder const folder{"world_source_prefab_records_noted"};
	auto definition{definitionOf("node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n")};
	REQUIRE(world_source_prefab_records::ToRecords(definition));
	static_cast<void>(world_source_prefab_records::TakeTemplateCensus());
	static_cast<void>(world_source_record::TakeCensus());
	auto const name{world_source_prefab::Name(definition)};
	auto const store{world_source_prefab::StoreName(folder.path(), name)};
	static_cast<void>(folder.write(store.substr(folder.path().size()), world_source_prefab::Pack(definition)));
	world_source_prefab::Forget();
	world_source_prefab::Note("tpl/cell.inc", name);
	std::string bytes;
	REQUIRE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/cell.inc", [](std::string const &Path) { return Path; }, bytes));
	CHECK_FALSE(bytes.empty());
	CHECK(bytes == world_source_prefab_records::TextOf(definition));
	// asked only whether it's there (cParser::StoredThere()): the same answer and the definition, without the text of its records
	std::string none;
	world_source_prefab::Definition read;
	REQUIRE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/cell.inc", [](std::string const &Path) { return Path; }, none, &read, false));
	CHECK(none.empty());
	CHECK_FALSE(read.body.empty());
	// a definition whose records can't be read is refused either way
	auto packed{world_source_prefab::Pack(definition)};
	packed.resize(packed.size() - 1);
	static_cast<void>(folder.write(store.substr(folder.path().size()), packed));
	CHECK_FALSE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/cell.inc", [](std::string const &Path) { return Path; }, bytes));
	CHECK_FALSE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/cell.inc", [](std::string const &Path) { return Path; }, none, nullptr, false));
	world_source_prefab::Forget();
}

TEST_CASE("a definition with a statement which stays text keeps the text of its template, of version 6") {
	world_source_checks::Register();
	auto definition{definitionOf("event (p2)_show visible 0 (p2) (p1) endevent\nevent (p2)_log logvalues 0 (p2) endevent\n")};
	auto const bytes{definition.bytes};
	CHECK_FALSE(world_source_prefab_records::ToRecords(definition));
	auto const census{world_source_prefab_records::TakeTemplateCensus()};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(census.definitions.text == 1);
	CHECK(definition.bytes == bytes);
	CHECK(definition.body.empty());
	CHECK(static_cast<std::uint8_t>(world_source_prefab::Pack(definition)[8]) == world_source_binary::prefab_version);
}

TEST_CASE("a broken number of a parameter in a template, or one past the limit, isn't counted among its parameters") {
	world_source_checks::Register();
	std::string const odd{"// see (p-1), (p), (p99999999) and (p1000)\nevent (p2)_log logvalues 0 (p2) endevent\n"};
	auto const definition{definitionOf(odd)};
	CHECK(definition.parameters == 2);
	auto const body{world_source_prefab_records::MakeBody(definition)};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(body.parameters.size() == 2);
	CHECK(world_source_prefab_records::TemplateBytes(body) == odd);
	// a number past the limit in a word is left to the parser, as it is
	std::string const past{"event (p1)_log logvalues 0 (p1000) endevent\n"};
	auto const pastBody{world_source_prefab_records::MakeBody(definitionOf(past))};
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(pastBody.parameters.size() == 1);
	CHECK(tokensOf(world_source_prefab_records::Instantiate(pastBody, {"a"}), {"a"}) == tokensOf(past, {"a"}));
	// a definition stored with such a number before the limit
	auto stored{definition};
	stored.parameters = 0xffffffff;
	world_source_prefab::Definition read;
	REQUIRE(world_source_prefab::Unpack(world_source_prefab::Pack(stored), world_source_prefab::Name(stored), read).empty());
	CHECK(read.parameters == world_source_prefab::parameter_limit);
	// a declared one can only be broken
	stored.declared.emplace_back(0xffffffff, "x", ParameterType::any, std::nullopt);
	CHECK_FALSE(world_source_prefab::Unpack(world_source_prefab::Pack(stored), world_source_prefab::Name(stored), read).empty());
}

TEST_CASE("a value of more than one word has the case the parser gives it, in an instance of the records too") {
	world_source_checks::Register();
	world_source_prefab_records::ForgetRead();
	world_source_prefab_records::NoteRead("tpl/cell.inc", definitionOf(cellTemplate));
	static_cast<void>(world_source_record::TakeCensus());
	for (std::vector<std::string> const &values : {std::vector<std::string>{"Main Hall", "Big Text", "Box", "1"}, std::vector<std::string>{"Cell;A", "say \"Hi You\"", "b//c", "2"}, std::vector<std::string>{"Cell_A", "Text"}}) {
		CAPTURE(values.front());
		auto const text{world_source_prefab_records::InstanceText("tpl/cell.inc", values)};
		REQUIRE(text.has_value());
		CHECK(tokensOf(*text, values) == tokensOf(cellTemplate, values));
	}
	world_source_prefab_records::ForgetRead();
}
