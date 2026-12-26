#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

// the records of what a scenery is built of (world/worldsourcescenery.h): the models, the triangles, the lines, the sounds, the event
// launchers, the isolated circuits, the terrain directive and the placement, each made only where the game reads the statement made
// again of its fields as the one written (docs/world-format-eu07.md, section 13, "Records")

namespace {

using world_source_record::Record;
using world_source_record::Type;

// the words of the text as the parser gives them, in lower case
std::vector<std::string> tokens_of(std::string const &Text) {
	cParser parser{Text, cParser::buffer_TEXT, "", false};
	std::vector<std::string> result;
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>())
		result.push_back(token);
	return result;
}

// the fields of the record written and read back
Record written_and_read(Record const &Made) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, Made);
	world_source_binary::FieldReader reader{fields.Bytes()};
	Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(reader.Done());
	return read;
}

// the record of the statement: made, fine by the check, its statement made into the same record again, its fields read back the same
Record record_of(Type const &Kind, std::string const &Statement) {
	world_source_checks::Register();
	Record record;
	auto const failure{world_source_record::Make(Kind, Statement, "", record)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	auto const fault{world_source_record::Check(record)};
	INFO(fault);
	CHECK(fault.empty());
	auto const again{world_source_record::Statement(record)};
	INFO(again);
	Record remade;
	REQUIRE(world_source_record::Make(Kind, again, "", remade).empty());
	CHECK(remade == record);
	CHECK(written_and_read(record) == record);
	return record;
}

std::string reason_of(Type const &Kind, std::string const &Statement) {
	world_source_checks::Register();
	Record record;
	return world_source_record::Make(Kind, Statement, "", record);
}

} // namespace

TEST_CASE("the triangles become records of their material and vertices, any word between the vertices read as end") {
	using world_source_scenery::ShapeType;
	auto const record{record_of(ShapeType(), "node 1000 0 none triangles material ambient: 255.0 255.0 255.0 diffuse: 255 255 255 specular: 229.5 229.5 229.5 endmaterial "
	                                         "forest02-top\n-9073.36 13.0 -25855.5 0.0322852 0.998593 -0.0420741 -11.7894 -9.19598 end\n"
	                                         "-9139.81 13.0 -25925.1 0.0 1.0 0.0 -10.4604 -10.588 end\n-9225.25 13.0 -25884.0 -0.0187294 0.999 -0.0405868 -8.7516 -9.76599\nendtri")};
	CHECK(record.values[5].numbers.size() == 24);
	CHECK(world_source_record::Statement(record).starts_with("node 1000 0 none triangles material ambient: 255 255 255 diffuse: 255 255 255 specular: 229.5 229.5 229.5 endmaterial forest02-top -9073.36 13 "));
	// the words read as end stay visible, in a comment ahead of the record
	auto const strip{record_of(ShapeType(), "node -1 0 s1 triangle_strip grass 0 0 0 0 1 0 0 0 x 1 0 0 0 1 0 1 0 vertex 0 0 1 0 1 0 0 1 a 1 0 1 0 1 0 1 1 endtri")};
	CHECK(strip.lead == "// words of the statement which the game reads as others, written in its record as it reads them: x (read as end), vertex (read as end), a (read as end)\n");
	static_cast<void>(record_of(ShapeType(), "node -1 0 s2 triangle_fan material unknown endmaterial grass -0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri"));
	// a word inside the material which the game passes over is left out
	world_source_checks::Register();
	Record dropped;
	REQUIRE(world_source_record::Make(ShapeType(), "node -1 0 s triangles material shiny diffuse: 1 2 3 endmaterial t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri", "", dropped).empty());
	CHECK(world_source_record::Statement(dropped).find("\nnode -1 0 s triangles material diffuse: 1 2 3 endmaterial t ") != std::string::npos);
	CHECK(dropped.lead == "// words of the statement which the game reads to no effect, left out of its record: shiny\n");

	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 endtri").empty());
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 (p1) endtri").empty());
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles material diffuse: 1 2 3 t 0 0 0 0 0 0 0 0 endtri").empty());
	// but a number between two vertices puts them out of step (pole2.inc): text
	CHECK(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 5 0 0 1 0 0 0 0 0 endtri") == "a number between two vertices: they are out of step");

	// a shape without a vertex would be written without its endtri, and the game would read on into what follows: not a record
	auto empty{record};
	empty.values[5].numbers.clear();
	CHECK(world_source_record::Check(empty) == "no vertices");
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, empty);
	world_source_binary::FieldReader reader{fields.Bytes()};
	Record read;
	CHECK_FALSE(world_source_record::Read(reader, read).empty());
}

TEST_CASE("the numbers of the vertices are kept by the digits of their shortest form, bit for bit") {
	using world_source_scenery::ShapeType;
	auto record{record_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri")};
	auto &numbers{record.values[5].numbers};
	std::vector const values{-0.0, 0.1 + 0.2, 1e-300, -123456.789, 9073.36, std::numeric_limits<double>::max(), std::numeric_limits<double>::denorm_min(), 1.0 / 3.0};
	for (std::size_t index = 0; index < values.size(); ++index)
		numbers[index] = values[index];
	auto const read{written_and_read(record)};
	for (std::size_t index = 0; index < numbers.size(); ++index)
		CHECK(std::bit_cast<std::uint64_t>(read.values[5].numbers[index]) == std::bit_cast<std::uint64_t>(numbers[index]));
	CHECK(world_source_record::Check(record).empty());

	// a number of a vertex of the terrain takes two to four bytes, against eight of a double
	auto const terrain{record_of(ShapeType(), "node 1000 0 none triangles t -9073.36 13.0 -25855.5 0.0322852 0.998593 -0.0420741 -11.7894 -9.19598 end "
	                                          "-9139.81 13.0 -25925.1 0.0 1.0 0.0 -10.4604 -10.588 end -9225.25 13.0 -25884.0 -0.0187294 0.999 -0.0405868 -8.7516 -9.76599 endtri")};
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, terrain);
	CHECK(fields.Bytes().size() < 24 * 9);

	numbers.resize(numbers.size() - 1);
	CHECK_FALSE(world_source_record::Check(record).empty());
	numbers.push_back(std::numeric_limits<double>::infinity());
	CHECK_FALSE(world_source_record::Check(record).empty());
}

TEST_CASE("the lines become records of their colour, width and points") {
	{
		// without a point, endline would be read for the first x: not a record
		auto empty{record_of(world_source_scenery::LinesType(), "node 800 200 none lines 110 100 50 3 0 0 0 1 1 1 endline")};
		empty.values[7].numbers.clear();
		CHECK(world_source_record::Check(empty) == "no vertices");
	}
	using world_source_scenery::LinesType;
	auto const record{record_of(LinesType(), "node 500 0 l1 lines 255 0 0 2 0 0 0 10 0 0.5 endline")};
	CHECK(record.values[7].numbers.size() == 6);
	static_cast<void>(record_of(LinesType(), "node 500 0 l2 line_strip 0 0 0 1 1 2 3 4 5 6 7 8 9 endline"));
	static_cast<void>(record_of(LinesType(), "node 500 0 l3 line_loop 0 0 0 1 1 2 3 endline"));
	CHECK_FALSE(reason_of(LinesType(), "node 500 0 l4 lines 0 0 0 1 1 2 endline").empty());
}

TEST_CASE("the models become records, their options in the order the game reads them") {
	using world_source_scenery::ModelType;
	auto const record{record_of(ModelType(), "node;2000;0;cal_domek18;model;93.201;-0.005;-520.070;-55.25;mieszkalne/dom13.t3d;none;lights;0;0;endmodel")};
	CHECK(world_source_record::Statement(record) == "node 2000 0 cal_domek18 model 93.201 -0.005 -520.07 -55.25 mieszkalne/dom13.t3d none lights 0 0 endmodel");
	static_cast<void>(record_of(ModelType(), "node 500 10 M1 model 1 2 3 0 a/b.t3d Skin_A endmodel"));
	static_cast<void>(record_of(ModelType(), "node 500 0 m2 model 1 2 3 4 a.t3d none lights 1 0.5 lightcolors ff0000 -1 angles 1 2 3 scale 2 2 2 notransition endmodel"));
	static_cast<void>(record_of(ModelType(), "node 500 0 m3 model 1 2 3 4 a.t3d none lights endmodel"));
	static_cast<void>(record_of(ModelType(), "node 500 -1 terrain model 0 0 0 0 teren.t3d none endmodel"));
	// the options in another order or given twice stay text
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none angles 1 2 3 lights 1 endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none notransition notransition endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 a.t3d none endmodel").empty());
}

TEST_CASE("the sounds, the event launchers, the isolated circuits and the terrain directive become records") {
	using namespace world_source_scenery;
	auto const sound{record_of(SoundType(), "node 300 0 snd1 sound 1 2 3 sounds/ptak.wav endsound")};
	CHECK(world_source_record::Statement(sound) == "node 300 0 snd1 sound 1 2 3 sounds/ptak.wav endsound");
	world_source_checks::Register();
	Record extra;
	REQUIRE(world_source_record::Make(SoundType(), "node 300 0 snd2 sound 1 2 3 a.wav volume high endsound", "", extra).empty());
	CHECK(world_source_record::Statement(extra).ends_with("\nnode 300 0 snd2 sound 1 2 3 a.wav endsound"));
	CHECK(extra.lead == "// words of the statement which the game reads to no effect, left out of its record: volume high\n");
	// but not a word which may stand for a parameter of a template, nor a number
	CHECK(reason_of(SoundType(), "node 300 0 snd2 sound 1 2 3 a.wav (p3) endsound") == "the word \"(p3)\", which the game passes over and which may stand for a parameter");
	CHECK_FALSE(reason_of(SoundType(), "node 300 0 snd2 sound 1 2 3 a.wav 10 20 endsound").empty());
	CHECK_FALSE(reason_of(SoundType(), "node 300 0 snd3 sound 1 2 3 [ a.wav b.wav ] endsound").empty());

	auto const launcher{record_of(LauncherType(), "node 100 0 l1 eventlauncher 10 0 20 15 none 0 ev_a end")};
	CHECK(std::ranges::any_of(world_source_record::References(launcher), [](auto const &Reference) { return Reference.second == "ev_a"; }));
	static_cast<void>(record_of(LauncherType(), "node 100 0 l2 eventlauncher 10 0 20 -1 a -60 ev_a ev_b end"));
	static_cast<void>(record_of(LauncherType(), "node 100 0 l3 eventlauncher 10 0 20 15 none 1230 ev_a none condition cell1 * 1 * end"));
	static_cast<void>(record_of(LauncherType(), "node 100 0 l4 eventlauncher 10 0 20 15 none 0 ev_a condition cell1 text * 2.5 end"));
	static_cast<void>(record_of(LauncherType(), "node 100 0 l5 eventlauncher 10 0 20 15 none 0 ev_a ev_b traintriggered end"));
	static_cast<void>(record_of(LauncherType(), "node 100 0 l6 eventlauncher 10 0 20 15 radio_call3 0 ev_a condition c t 1 2 traintriggered end"));
	CHECK_FALSE(reason_of(LauncherType(), "node 100 0 l7 eventlauncher 10 0 20 15 none 0 ev_a ev_b ev_c end").empty());

	auto const isolated{record_of(IsolatedType(), "isolated Iso_1 track_a track_b endisolated")};
	CHECK(world_source_record::References(isolated).size() == 2);
	static_cast<void>(record_of(IsolatedType(), "isolated iso_2 endisolated"));
	static_cast<void>(record_of(TerrainType(), "terrain calkowo_v2/v2_woda.txtf endterrain"));
	static_cast<void>(record_of(TerrainType(), "terrain a.txtf b.btf endterrain"));
	// an area names its circuits; the heightmap terrain its name, or none
	auto const area{record_of(world_source_scenery::AreaType(), "area Iso_Main iso_a iso_b endarea")};
	CHECK(world_source_record::References(area).size() == 3);
	static_cast<void>(record_of(world_source_scenery::AreaType(), "area iso_main endarea"));
	CHECK_FALSE(reason_of(world_source_scenery::AreaType(), "area endarea").empty());
	static_cast<void>(record_of(world_source_scenery::HeightmapTerrainType(), "heightmap_terrain Calkowo endheightmap_terrain"));
	static_cast<void>(record_of(world_source_scenery::HeightmapTerrainType(), "heightmap_terrain endheightmap_terrain"));
	// the game ends it only at the end word as written, in its case
	CHECK_FALSE(reason_of(world_source_scenery::HeightmapTerrainType(), "heightmap_terrain a ENDHEIGHTMAP_TERRAIN").empty());
	// a condition of the old builds keeps its words, which this one reads as unknown ones
	auto const condition{record_of(world_source_scenery::ConditionType(), "cond !renamedevents endcond")};
	CHECK(world_source_record::Statement(condition) == "cond !renamedevents endcond");
	static_cast<void>(record_of(world_source_scenery::ConditionType(), "cond 1 endcond"));
	// a word the loader begins a statement with, inside it, would be read as that statement
	CHECK_FALSE(reason_of(world_source_scenery::ConditionType(), "cond node endcond").empty());
}

TEST_CASE("the placement of what follows becomes records of its every form") {
	using world_source_scenery::PlacementType;
	for (auto const *statement : {"origin 100.5 0 -20", "endorigin", "rotate 0 90 0", "scale 2 2 2", "endscale", "group", "endgroup"})
		static_cast<void>(record_of(PlacementType(), statement));
	CHECK_FALSE(reason_of(PlacementType(), "origin 1 2").empty());
}

TEST_CASE("a run of a scenery becomes the records of its statements, its comments ahead of them") {
	std::string const text{"// the houses\n"
	                       "origin 10 0 10\n"
	                       "node 900 0 m model 1 2 3 0 a.t3d none endmodel\n"
	                       "//$o a mark\n"
	                       "node -1 0 none triangles t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri\n"
	                       "endorigin\n"
	                       "node 1 0 t1 track normal 1 1 1 0 0 0 endtrack\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text)};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	CHECK(census.records.at("placement") == 2);
	CHECK(census.records.at("model") == 1);
	CHECK(census.records.at("triangles") == 1);
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 4);
	auto const back{world_source_record::Text(pieces)};
	CHECK(tokens_of(back) == tokens_of(text));
	CHECK(back.find("//$o a mark\n") != std::string::npos);
}

TEST_CASE("a terrain file stored where the writes make records holds them, and reads back to the same words") {
	test::scratch_folder const folder{"world_source_scenery_stored"};
	std::string const terrain{"// Object1\nnode 1000 0 none triangles grass\n-9073.36 13.25 -25855.5 0 1 0 0 0 end\n1 0 0 0 1 0 1 0 end\n0 0 1 0 1 0 0 1\nendtri\n"};
	world_source::write_counts counts;
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	auto const stored{folder.path("stored/a.txtf.eu07")};
	REQUIRE(world_source::StoreFile(stored, "a.txtf", terrain, counts, world_source::StoredRecords::made).empty());
	auto const plain{folder.path("stored/a.inc.eu07")};
	REQUIRE(world_source::StoreFile(plain, "a.inc", "// no statement of a type of records\r\nreversed\r\n", counts).empty());
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	std::string text;
	REQUIRE(world_source::ReadStoredFile(stored, text));
	CHECK(tokens_of(text) == tokens_of(terrain));
	CHECK(text.starts_with("// Object1\n"));
	std::string name;
	std::string bytes;
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes).empty());
	CHECK(name == "a.txtf");
	CHECK(bytes == text);
	// a file stored without records, as the writes store one of another kind, keeps its bytes as they are
	REQUIRE(world_source::ReadBytes(plain, packed));
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::first_version);
	REQUIRE(world_source::ReadStoredFile(plain, text));
	CHECK(text == "// no statement of a type of records\r\nreversed\r\n");
}

TEST_CASE("any file of statements is stored as records with the line ends inside its statements, and the editor's saves keep them") {
	test::scratch_folder const folder{"world_source_scenery_stored_files"};
	// a map of the catenary as the checkout has it: its line ends "\r\n", a model over two lines, an include its file ends
	std::string const map{"// poles\r\nnode 500 0 P1 model 1 2 3 0\r\n  pole.t3d none endmodel\r\nnode 900 0 none lines 0 0 0 1\r\n1 2 3\r\n4 5 6\r\nendline\r\ninclude tpl/pole.inc 7 8"};
	world_source::write_counts counts;
	world_source_checks::Register();
	auto const stored{folder.path("stored/map.ctr.eu07")};
	// the writes make no records, the save of the editor does
	REQUIRE(world_source::StoreFile(stored, "map.ctr", map, counts).empty());
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	std::string name;
	std::string bytes;
	auto records{world_source::StoredRecords::made};
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes, &records).empty());
	CHECK(records == world_source::StoredRecords::none);
	CHECK(bytes == map);
	REQUIRE(world_source::StoreFile(stored, "map.ctr", map, counts, world_source::StoredRecords::made).empty());
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(world_source::ReadBytes(stored, packed));
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes, &records).empty());
	CHECK(records == world_source::StoredRecords::made);
	// the same words on the same lines, the line ends "\n", and the include with its end word
	CHECK(bytes == "// poles\nnode 500 0 P1 model 1 2 3 0\npole.t3d none endmodel\nnode 900 0 none lines 0 0 0 1\n1 2 3\n4 5 6\nendline\ninclude tpl/pole.inc 7 8 end");
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	// the text the stored file gives stores again as it is
	std::string again;
	REQUIRE(world_source::StoreFile(folder.path("stored/again.ctr.eu07"), "map.ctr", bytes, counts, world_source::StoredRecords::made).empty());
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(world_source::ReadBytes(folder.path("stored/again.ctr.eu07"), again));
	CHECK(again == packed);
}

TEST_CASE("a stored file saved by the scenery editor is in the newest version whatever it holds, its bytes kept where it holds no records") {
	test::scratch_folder const folder{"world_source_scenery_stored_newest"};
	world_source_checks::Register();
	world_source::write_counts counts;
	// of the catenary, no statement in it: its bytes as they are, its line ends "\r\n" included
	std::string const catenary{"[pole]\r\nheight 7.5\r\n"};
	auto const stored{folder.path("stored/a.ctn.eu07")};
	REQUIRE(world_source::StoreFile(stored, "a.ctn", catenary, counts).empty());
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	CHECK(world_source_binary::HeaderVersion(packed, world_source_binary::file_type) == std::optional{world_source_binary::first_version});
	REQUIRE(world_source::StoreFile(stored, "a.ctn", catenary, counts, world_source::StoredRecords::newest).empty());
	REQUIRE(world_source::ReadBytes(stored, packed));
	CHECK(world_source_binary::HeaderVersion(packed, world_source_binary::file_type) == std::optional{world_source_binary::NewestVersion(world_source_binary::file_type)});
	CHECK(world_source_binary::FileHeaderVersion(std::filesystem::path{stored}, world_source_binary::file_type) == world_source_binary::HeaderVersion(packed, world_source_binary::file_type));
	std::string back;
	REQUIRE(world_source::ReadStoredFile(stored, back));
	CHECK(back == catenary);
	// of statements: its records
	REQUIRE(world_source::StoreFile(stored, "a.scm", "FirstInit\n", counts, world_source::StoredRecords::newest).empty());
	REQUIRE(world_source::ReadBytes(stored, packed));
	CHECK(world_source_binary::HeaderVersion(packed, world_source_binary::file_type) == std::optional{world_source_binary::NewestVersion(world_source_binary::file_type)});
	REQUIRE(world_source::ReadStoredFile(stored, back));
	CHECK(back == "FirstInit\n");
	// a file of another kind has no version of this one
	CHECK_FALSE(world_source_binary::HeaderVersion(packed, world_source_binary::region_type).has_value());
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("a statement of a template whose parameter the game would read as another word is no record of its words, and its stored file keeps the parameters") {
	test::scratch_folder const folder{"world_source_scenery_stored_template"};
	world_source_checks::Register();
	// as ss5zpcpby.inc: the place of the memory cell is the parameters, which the include puts in; a name holding one is a record
	std::string const memcell{"node -1 0 (p1)_sem_mem memcell (p2) (p3) (p4) SetVelocity 0.0 0.0 none endmemcell\n"};
	std::string const named{"node -1 0 (p1)_mem memcell 1 2 3 SetVelocity 0 0 none endmemcell\n"};
	auto const pieces{world_source_record::RecordPieces(memcell + named)};
	REQUIRE(false == pieces.empty());
	CHECK_FALSE(pieces.front().record.has_value());
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == 1);
	world_source::write_counts counts;
	auto const stored{folder.path("stored/ss5.inc.eu07")};
	REQUIRE(world_source::StoreFile(stored, "ss5.inc", memcell + named, counts, world_source::StoredRecords::made).empty());
	std::string back;
	REQUIRE(world_source::ReadStoredFile(stored, back));
	// of version 8, the parameters slots of its record (test_world_source.cpp)
	CHECK(back.find("memcell (p2) (p3) (p4) SetVelocity") != std::string::npos);
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("numbers written with an exponent become records where the game reads them as reals") {
	using namespace world_source_scenery;
	// as v2_drzewa_plane.scm of calkowo_v2 writes them: an exponent of three digits, colours with a fraction
	auto const shape{record_of(ShapeType(),
	                           "node 1500 0 none triangles material ambient: 255.0 255.0 255.0 diffuse: 255.0 255.0 255.0 specular: 255.0 "
	                           "255.0 255.0 endmaterial forest02\n-1634.69 1.7914e-006 528.967 0.195431 0.0 0.980718 0.0029971 0.000501901 end\n"
	                           "-1536.61 0.0 509.424 0.19543 5.08626e-006 0.980718 5.997 0.000499517 end\n"
	                           "-1536.61 10.0 509.424 0.19543 0.0 0.980718 5.997 0.999498\nendtri")};
	CHECK(shape.values[5].numbers[1] == 1.7914e-6);
	auto const model{record_of(ModelType(), "node -1 0 none model 1.5e+003 2.5e-005 -3 1e-002 a.t3d none angles 1e-005 0 0 scale 1 1 2.5e+000 endmodel")};
	CHECK(model.values[3] == world_source_record::RealValue(1500.));
	static_cast<void>(record_of(LinesType(), "node -1 0 none line_strip 255 1.0e+002 0 1.5 1e-003 2 3 4e+001 5 6 endline"));
	static_cast<void>(record_of(SoundType(), "node 100 0 none sound 1e+001 2 3 a.wav endsound"));
	static_cast<void>(record_of(LauncherType(), "node 50 0 none eventlauncher 1e+001 2 3 1.5e+001 none 1e+001 ev1 end"));
	static_cast<void>(record_of(PlacementType(), "origin 1e+003 0 -2.5e-001"));
	static_cast<void>(record_of(PlacementType(), "rotate 0 9e+001 0"));
	// a denormal number or one past the range of the doubles, which the libraries read apart, stays text
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 1e-320 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri").empty());
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 1e999 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri").empty());
}

TEST_CASE("what pctga writes oddly makes records: wide lines, numbers the stream reads, words the game passes over, a launcher ended otherwise") {
	using namespace world_source_scenery;
	// lines wider than the usual 30 px (tr/l-stb1-2d.inc): the game draws them, so the width has no hard range
	auto const lines{record_of(LinesType(), "node 800 200 none lines 110 100 50 300.0 -2.5 -6.0 0.0 -2.5 1.8 0.0 endline")};
	CHECK(lines.values[6] == world_source_record::RealValue(300.));
	// a number written otherwise than its record writes it is the same number, not a word read as another
	auto const exponent{record_of(ShapeType(), "node 1000 0 none triangles t 5.08626e-006 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 1 0 1 0 1 0 1 1 endtri")};
	CHECK(exponent.lead.empty());
	// a number word the parser leaves to the stream, which reads the number at its start or 0 for a word of letters
	auto const launcher{record_of(LauncherType(), "node -1 0 p1ev eventlauncher 2017.6 5.0 6785.5 10 none przeszkadzajka1 przeszkadzajka1 end")};
	CHECK(launcher.values[8] == world_source_record::RealValue(0.));
	CHECK(launcher.lead.find("przeszkadzajka1 (read as 0)") != std::string::npos);
	auto const lights{record_of(ModelType(), "node -1 0 none model 0 0 0 0 elektryczne/lampa.t3d none lights 3.7.75 endmodel")};
	CHECK(lights.values[9].items.front() == world_source_record::Scalar{3.7});
	CHECK(lights.lead.find("3.7.75 (read as 3.7)") != std::string::npos);
	auto const minus{record_of(ModelType(), "node 300 0 none model - 12338.5 -1.50267 30608.8 plants/krzak.t3d plants/krzak1 scale 1 0.75 1 endmodel")};
	CHECK(minus.values[3] == world_source_record::RealValue(0.));
	static_cast<void>(record_of(ShapeType(), "node 1000 0 none triangles t 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 1 0 1 -0.19 0.97998< 0 1 1 endtri"));
	// the libraries read these apart, or the light keeps its state: text
	CHECK_FALSE(reason_of(ModelType(), "node -1 0 none model 0 0 0 0 a.t3d none lights on endmodel").empty());
	CHECK_FALSE(reason_of(PlacementType(), "origin 1e 0 0").empty());
	CHECK_FALSE(reason_of(PlacementType(), "origin 0x10 0 0").empty());
	CHECK_FALSE(reason_of(PlacementType(), "origin inf 0 0").empty());
	CHECK_FALSE(reason_of(PlacementType(), "origin (p2) 0 0").empty());

	// the words a model passes over are left out of its record, written in a comment ahead of it (sbl3ynw18.inc, pm/jelcz315.inc)
	world_source_checks::Register();
	for (std::string const statement : {"node 400 0 none model 0 2.5 0.0025 180 pkp/w18.t3d none sem/slupy endmodel", "node -1 0 none model 0 0 0 0 pm/jelcz315.t3d pm/j1 none endmodel"}) {
		Record passed;
		std::vector<std::string> dropped;
		REQUIRE(world_source_record::Make(ModelType(), statement, "", passed, nullptr, &dropped).empty());
		CHECK(dropped.size() == 1);
		CHECK(passed.lead.find(dropped.front()) != std::string::npos);
		CHECK(world_source_record::Statement(passed).find(dropped.front() + " endmodel") == std::string::npos);
		CHECK(world_source_record::Check(passed).empty());
	}
	// but not a word which may stand for a parameter of a template (notransition given as one), nor a number: a model after an
	// endmodel' (scm_wrzosy/10-posers.scm), which the game reads as words passed over, stays text too
	CHECK_FALSE(reason_of(ModelType(), "node -1 0 none model 0 0 0 0 a.t3d none (p3) endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node -1 0 none model 0 0 0 0 a.t3d none -987600003 endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 none model 1 2 3 4 a.t3d none endmodel' node 500 0 none model 5 6 7 8 b.t3d none endmodel").empty());

	// a launcher ends at the word after its events, whatever it is, as the game reads it (skp_retro_events.ctr); the event after it is
	// a statement of its own
	std::string const text{"node -1 0 l1 eventlauncher 1.0 1.0 1.0 -1 none 742 ev_a ev_a endevent   event ev_a multiple 0 none ev_b endevent\n"};
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::RecordPieces(text)};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	CHECK(census.records.contains("event launcher"));
	CHECK(census.kept.empty());
	CHECK(census.records.contains("event"));
	// where the line ends are kept, as RecordPieces() keeps them, the note is on the line of the statement
	CHECK(world_source_record::Text(pieces).starts_with("/* words of the statement which the game reads as others, written in its record as it reads them: endevent (read as end) */ node -1 0 l1 eventlauncher 1 1 1 -1 none 742 ev_a ev_a end   event ev_a "));
	// one in place of traintriggered, or which may be a parameter, stays text
	CHECK_FALSE(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 -1 none 0 ev_a ev_b (p3)").empty());
	CHECK_FALSE(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 -1 none 0 ev_a ev_b traintriggered endevent").empty());

	// a launcher without its end takes the first word of the next statement for it, as the game does; a record would write end in
	// its place, and the author's word would be lost: text, with the reason in the census and the log
	std::string const unended{"node -1 0 l eventlauncher 1 1 1 5 none 0 ev_a ev_b\nnode -1 0 m model 1 2 3 0 a.t3d none endmodel\n"};
	world_source_record::MakeRecords(true);
	auto const kept{world_source_record::RecordPieces(unended, "a.scm")};
	world_source_record::MakeRecords(false);
	auto const notes{world_source_record::TakeCensus()};
	CHECK(world_source_record::Text(kept) == unended);
	CHECK(notes.kept.contains("event launcher: a word which begins or ends another statement inside it: its end word is missing"));
	CHECK(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 5 none 0 ev_a ev_b ev_c") == "its end missing: the game takes the next word for it");
	CHECK(std::ranges::any_of(notes.notes, [](std::string const &note) { return note.find("in \"a.scm\" stays text") != std::string::npos; }));

	// a word left out or read as another which holds a line end (a quoted word over two lines, or a carriage return alone) would end
	// its comment, and what follows it would be read as statements: text
	std::string const breaksOut{"a word left out of its record, or read as another, holds a line end, which would end the comment that names it"};
	CHECK(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 5 none \"a\nnode -1 0 x\" ev_a end") == breaksOut);
	CHECK(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 5 none \"a\rnode\" ev_a end") == breaksOut);
	CHECK(reason_of(ModelType(), "node -1 0 none model 0 0 0 0 a.t3d none \"sem\nnode\" endmodel") == breaksOut);

	// a statement whose end word is missing reads on through the statements after it, as the game does: a sound to the next endsound,
	// triangles and lines taking their words for numbers, a launcher to the end of a placement. text, so that those statements stay
	// as they are written
	std::string const noEnd{"a word which begins or ends another statement inside it: its end word is missing"};
	CHECK(reason_of(SoundType(), "node 300 0 s1 sound 1 2 3 a.wav\nnode -1 0 m model 1 2 3 0 a.t3d none endmodel\nnode 300 0 s2 sound 4 5 6 b.wav endsound") == noEnd);
	CHECK(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end\nnode -1 0 m model 1 2 3 endtri") == noEnd);
	CHECK(reason_of(LinesType(), "node 800 200 l lines 1 1 1 3 0 0 0 1 1 1\nnode -1 0 m endline") == noEnd);
	CHECK(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 5 none 0 ev_a ev_b endorigin") == noEnd);
	CHECK(reason_of(LauncherType(), "node -1 0 l eventlauncher 1 1 1 5 none 0 ev_a ev_b endtrainset") == noEnd);
	// a node may be named as a keyword
	static_cast<void>(record_of(ModelType(), "node 500 -1 group model 0 0 0 0 teren.t3d none endmodel"));

	// the words read as others are counted and named in the census, as the dropped ones
	world_source_record::MakeRecords(true);
	static_cast<void>(world_source_record::RecordPieces("node -1 0 p1ev eventlauncher 1 1 1 10 none ev_x ev_x end\n", "b.scm"));
	world_source_record::MakeRecords(false);
	auto const replaced{world_source_record::TakeCensus()};
	CHECK(replaced.replaced == 1);
	CHECK(replaced.dropped == 0);
	CHECK(std::ranges::any_of(replaced.notes, [](std::string const &note) { return note.find("has the word \"ev_x\", which the game reads as \"0\"") != std::string::npos; }));
}

TEST_CASE("a list of vertices holds parameters of a template in place of some of its numbers, where its schema allows them") {
	using namespace world_source_scenery;
	// as eng/most1-2.inc has them: (p6) at z and at v
	auto record{record_of(ShapeType(), "node 1000 0 none triangles eng/most 1.9 0 0 0 1 0 1 0 end -1.9 0 0 0 1 0 0 0 end -1.9 0 0 0 1 0 0 0 endtri")};
	auto &vertices{record.values[5]};
	using world_source_record::Parameter;
	vertices.numberSlots = {{18, Parameter{6}}, {23, Parameter{6}}};
	CHECK(world_source_record::Check(record).empty());
	CHECK(world_source_record::Statement(record) == "node 1000 0 none triangles eng/most 1.9 0 0 0 1 0 1 0 end -1.9 0 0 0 1 0 0 0 end -1.9 0 (p6) 0 1 0 0 (p6) endtri");
	CHECK(written_and_read(record) == record);
	// the slots take room of their own; an ordinary list has only their count, 0
	auto plain{record};
	plain.values[5].numberSlots.clear();
	world_source_binary::FieldWriter with;
	world_source_record::Write(with, record);
	world_source_binary::FieldWriter without;
	world_source_record::Write(without, plain);
	CHECK(without.Bytes().size() < with.Bytes().size());
	// out of the numbers, out of their order, parameter 0
	for (std::vector<world_source_record::NumberSlot> const slots : {std::vector<world_source_record::NumberSlot>{{24, Parameter{1}}},
	                                                                std::vector<world_source_record::NumberSlot>{{5, Parameter{1}}, {2, Parameter{1}}},
	                                                                std::vector<world_source_record::NumberSlot>{{2, Parameter{0}}}}) {
		auto broken{plain};
		broken.values[5].numberSlots = slots;
		CHECK_FALSE(world_source_record::Check(broken).empty());
	}
	auto points{record_of(LinesType(), "node 800 100 none lines 110 100 50 1 2.5 -6 0 2.5 1.8 0 endline")};
	points.values[7].numberSlots = {{1, Parameter{2}}};
	CHECK(world_source_record::Check(points).empty());
	CHECK(world_source_record::Statement(points) == "node 800 100 none lines 110 100 50 1 2.5 (p2) 0 2.5 1.8 0 endline");
}

TEST_CASE("a number of a template put together of a parameter and words (-(p6)) is a text of parameters, read as the text path reads it") {
	using namespace world_source_scenery;
	using world_source_record::SentinelWord;
	using world_source_record::TextTemplate;
	world_source_checks::Register();
	// the template's statements as the definitions of the prefabs are read into records: its parameters as sentinels
	auto const sentinels{[](std::string text) {
		for (std::uint32_t number = 1; number < 10; ++number) {
			auto const name{std::format("(p{})", number)};
			auto place{text.find(name)};
			while (place != std::string::npos) {
				text.replace(place, name.size(), SentinelWord(number));
				place = text.find(name, place);
			}
		}
		return text;
	}};
	// the parameters put in as the parser puts them in, as text
	auto const filled{[](std::string text, std::string_view const value) {
		auto place{text.find("(p6)")};
		while (place != std::string::npos) {
			text.replace(place, 4, value);
			place = text.find("(p6)", place);
		}
		return text;
	}};
	std::string const model{"node -1 0 none model -(p6) 0 0 90 linia61/barierki_13m_s.t3d none endmodel"};
	Record record;
	REQUIRE(world_source_record::Make(ModelType(), sentinels(model), "", record).empty());
	CHECK(record.values[3].items.front() == world_source_record::Scalar{TextTemplate{{std::string{"-"}, world_source_record::Parameter{6}}}});
	CHECK(world_source_record::Check(record).empty());
	CHECK(world_source_record::Statement(record) == model);
	CHECK(written_and_read(record) == record);
	// the record's statement and the template's text read the same with a positive value and a negative one: -0.5, and --0.5, which
	// the stream reads as 0
	for (std::string_view const value : {"0.5", "-0.5"}) {
		auto const viaRecord{filled(world_source_record::Statement(record), value)};
		CHECK(viaRecord == filled(model, value));
		cParser parser{tokens_of(viaRecord)[5], cParser::buffer_TEXT, "", false};
		double x{1.};
		parser.getTokens();
		parser >> x;
		CHECK(x == (value == "0.5" ? -0.5 : 0.));
	}
	// in a list of vertices (tree.inc): a slot of a text of parameters, 0 in its place
	std::string const tree{"node -1 0 none triangles (p1) (p7) (p6) 0 0 0 -1 0 0.99 end -(p7) 0 0 0 0 -1 1 0 end -(p7) (p6) 0 0 0 -1 1 0.99 endtri"};
	Record shape;
	REQUIRE(world_source_record::Make(ShapeType(), sentinels(tree), "", shape).empty());
	auto const &slots{shape.values[5].numberSlots};
	REQUIRE(slots.size() == 2);
	CHECK(slots[0].number == 8);
	CHECK(slots[0].value == std::variant<world_source_record::Parameter, TextTemplate>{TextTemplate{{std::string{"-"}, world_source_record::Parameter{7}}}});
	CHECK(shape.values[5].numbers[8] == 0.);
	CHECK(world_source_record::Check(shape).empty());
	CHECK(written_and_read(shape) == shape);
	// the pure sentinels stay numbers, which the definition turns into slots of its own (#1083)
	CHECK(shape.values[5].numbers[0] == -987600007.);
	// a text of parameters isn't a value of a choice or a flag
	auto launcher{record_of(LauncherType(), "node -1 0 l eventlauncher 1 2 3 4 none 0 ev_a end")};
	launcher.values[12].items.front() = TextTemplate{{std::string{"x"}, world_source_record::Parameter{1}}};
	CHECK_FALSE(world_source_record::Check(launcher).empty());
}
