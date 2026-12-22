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
#include <limits>
#include <string>
#include <string_view>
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
	static_cast<void>(record_of(ShapeType(), "node -1 0 s1 triangle_strip grass 0 0 0 0 1 0 0 0 x 1 0 0 0 1 0 1 0 vertex 0 0 1 0 1 0 0 1 a 1 0 1 0 1 0 1 1 endtri"));
	static_cast<void>(record_of(ShapeType(), "node -1 0 s2 triangle_fan material unknown endmaterial grass -0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri"));
	// a word inside the material which the game passes over is left out
	world_source_checks::Register();
	Record dropped;
	REQUIRE(world_source_record::Make(ShapeType(), "node -1 0 s triangles material shiny diffuse: 1 2 3 endmaterial t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri", "", dropped).empty());
	CHECK(world_source_record::Statement(dropped).starts_with("node -1 0 s triangles material diffuse: 1 2 3 endmaterial t "));

	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 endtri").empty());
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 (p1) endtri").empty());
	CHECK_FALSE(reason_of(ShapeType(), "node -1 0 s triangles material diffuse: 1 2 3 t 0 0 0 0 0 0 0 0 endtri").empty());
}

TEST_CASE("the numbers of the vertices are kept by the digits of their shortest form, bit for bit") {
	using world_source_scenery::ShapeType;
	auto record{record_of(ShapeType(), "node -1 0 s triangles t 0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri")};
	auto &numbers{record.values[5].numbers};
	std::vector<double> const values{-0.0, 0.1 + 0.2, 1e-300, -123456.789, 9073.36, std::numeric_limits<double>::max(), std::numeric_limits<double>::denorm_min(), 1.0 / 3.0};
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
	// the options in another order, given twice, or a word the game passes over stay text
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none angles 1 2 3 lights 1 endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none lightcolors ff0000 lights 1 endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none notransition notransition endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 4 a.t3d none shiny endmodel").empty());
	CHECK_FALSE(reason_of(ModelType(), "node 500 0 m model 1 2 3 a.t3d none endmodel").empty());
}

TEST_CASE("the sounds, the event launchers, the isolated circuits and the terrain directive become records") {
	using namespace world_source_scenery;
	auto const sound{record_of(SoundType(), "node 300 0 snd1 sound 1 2 3 sounds/ptak.wav endsound")};
	CHECK(world_source_record::Statement(sound) == "node 300 0 snd1 sound 1 2 3 sounds/ptak.wav endsound");
	world_source_checks::Register();
	Record extra;
	REQUIRE(world_source_record::Make(SoundType(), "node 300 0 snd2 sound 1 2 3 a.wav 10 20 endsound", "", extra).empty());
	CHECK(world_source_record::Statement(extra) == "node 300 0 snd2 sound 1 2 3 a.wav endsound");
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
	REQUIRE(world_source::StoreFile(stored, "a.txtf", terrain, counts).empty());
	auto const plain{folder.path("stored/a.inc.eu07")};
	REQUIRE(world_source::StoreFile(plain, "a.inc", terrain, counts).empty());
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
	// a file of another kind keeps its bytes as they are
	REQUIRE(world_source::ReadBytes(plain, packed));
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::first_version);
	REQUIRE(world_source::ReadStoredFile(plain, text));
	CHECK(text == terrain);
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
