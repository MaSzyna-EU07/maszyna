#include "stdafx.h"
#include "doctest.h"
#include "scene/nodewords.h"
#include "utilities/parser.h"
#include "world/worldload.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

#include <bit>
#include <cstdint>
#include <string>
#include <vector>

// the triangles, the lines and the terrain are made of the same values (scene::shape_node::make(), scene::lines_node::make(),
// state_serializer::LoadTerrain()) whether they come from the text through its reader or from a record of the world source read by the
// loader (world_load::Fields): the values are the same bit for bit
namespace {

// the bytes of the values of the record of the statement, as a region file holds them after its type, form and lead
std::string stored(world_source_record::Type const &Kind, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record made;
	auto const failure{world_source_record::Make(Kind, Statement, "", made)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, made);
	auto const &bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.Text());
	return std::string{reader.Text()};
}

// the head of a node: its ranges and its name, as state_serializer::deserialize_node() reads them past the word node, and its type
struct head {
	double rangeMax{0.0};
	double rangeMin{0.0};
	std::string name;
};

head textHead(cParser &Input) {
	std::string word;
	Input.getTokens(1);
	Input >> word;
	head read;
	Input.getTokens(4);
	Input >> read.rangeMax >> read.rangeMin >> read.name >> word;
	return read;
}

head recordHead(world_load::Fields &Values) {
	head read;
	read.rangeMax = Values.Real();
	read.rangeMin = Values.Real();
	read.name = Values.Lowered();
	return read;
}

void checkHead(head const &Record, head const &Text) {
	CHECK(std::bit_cast<std::uint64_t>(Record.rangeMax) == std::bit_cast<std::uint64_t>(Text.rangeMax));
	CHECK(std::bit_cast<std::uint64_t>(Record.rangeMin) == std::bit_cast<std::uint64_t>(Text.rangeMin));
	CHECK(Record.name == Text.name);
}

bool same(glm::dvec3 const &Left, glm::dvec3 const &Right) {
	return std::bit_cast<std::uint64_t>(Left.x) == std::bit_cast<std::uint64_t>(Right.x) && std::bit_cast<std::uint64_t>(Left.y) == std::bit_cast<std::uint64_t>(Right.y) &&
	       std::bit_cast<std::uint64_t>(Left.z) == std::bit_cast<std::uint64_t>(Right.z);
}

template <glm::length_t Length_> bool same(glm::vec<Length_, float> const &Left, glm::vec<Length_, float> const &Right) {
	for (glm::length_t index = 0; index < Length_; ++index) {
		if (std::bit_cast<std::uint32_t>(Left[index]) != std::bit_cast<std::uint32_t>(Right[index]))
			return false;
	}
	return true;
}

void checkShape(std::string const &Statement) {
	INFO(Statement);
	cParser input{Statement, cParser::buffer_TEXT};
	auto const textHeadRead{textHead(input)};
	scene::node_words::ShapeSource text;
	REQUIRE(scene::node_words::ReadShape(input, text));
	auto const bytes{stored(world_source_scenery::ShapeType(), Statement)};
	world_load::Fields values{bytes};
	checkHead(recordHead(values), textHeadRead);
	scene::node_words::ShapeSource record;
	REQUIRE(world_source_scenery::ReadShapeSource(values, record));
	CHECK_FALSE(values.Failed());
	CHECK(record.texture == text.texture);
	REQUIRE(record.colours.size() == text.colours.size());
	for (std::size_t index = 0; index < text.colours.size(); ++index) {
		CHECK(record.colours[index].first == text.colours[index].first);
		CHECK(same(record.colours[index].second, text.colours[index].second));
	}
	REQUIRE(record.vertices.size() == text.vertices.size());
	for (std::size_t index = 0; index < text.vertices.size(); ++index) {
		CAPTURE(index);
		CHECK(same(record.vertices[index].position, text.vertices[index].position));
		CHECK(same(record.vertices[index].normal, text.vertices[index].normal));
		CHECK(same(record.vertices[index].texture, text.vertices[index].texture));
	}
}

void checkLines(std::string const &Statement) {
	INFO(Statement);
	cParser input{Statement, cParser::buffer_TEXT};
	auto const textHeadRead{textHead(input)};
	scene::node_words::LinesSource text;
	REQUIRE(scene::node_words::ReadLines(input, text));
	auto const bytes{stored(world_source_scenery::LinesType(), Statement)};
	world_load::Fields values{bytes};
	checkHead(recordHead(values), textHeadRead);
	scene::node_words::LinesSource record;
	world_source_scenery::ReadLinesSource(values, record);
	CHECK_FALSE(values.Failed());
	CHECK(same(record.colour, text.colour));
	CHECK(std::bit_cast<std::uint32_t>(record.width) == std::bit_cast<std::uint32_t>(text.width));
	REQUIRE(record.points.size() == text.points.size());
	for (std::size_t index = 0; index < text.points.size(); ++index) {
		CAPTURE(index);
		CHECK(same(record.points[index].position, text.points[index].position));
	}
}

} // namespace

TEST_CASE("the triangles of a record give the same material, texture and vertices, bit for bit, as their text") {
	checkShape("node 1000 0 none triangles material ambient: 255.0 255.0 255.0 diffuse: 200 150.5 0.1 specular: 229.5 229.5 229.5 endmaterial "
	           "rails/sand 0.1 0.2 0.3 0 1 0 0.7 0.9 end 1.000000059604644775 -0 1e-5 0.3333333333 0.6666667 0 12.5 -3.25 end "
	           "-1234567.891 2.0000001 1e300 0 0 1 0 0 endtri");
	checkShape("node -1 0 s1 triangle_strip grass 0 0 0 0 1 0 0 0 x 1 0 0 0 1 0 1 0 vertex 0 0 1 0 1 0 0 1 a 1 0 1 0 1 0 1 1 endtri");
	checkShape("node -1 0 s2 triangle_fan material unknown endmaterial grass -0 0 0 0 0 0 0 0 end 1 0 0 0 0 0 0 0 end 0 0 1 0 0 0 0 0 endtri");
	// a number of the float of a normal or a texture coordinate halfway between two floats, written as the double it is
	checkShape("node -1 0 s3 triangles grass 0 0 0 1.0000000596046448 0 0 1.0000000596046448 0 end 1 0 0 0 1 0 0 0 end 0 0 1 0 0 1 0 0 endtri");
}

TEST_CASE("the lines of a record give the same colour, width and points, bit for bit, as their text") {
	checkLines("node 800 200 l1 lines 255 128.5 0.1 2.5 0.1 0.2 0.3 1e-5 -1234567.891 2.0000001 endline");
	checkLines("node -1 0 l2 line_strip 1 2 3 45 0 0 0 1 1 1 2 0 2 endline");
	checkLines("node -1 0 l3 line_loop 1 2 3 1 0 0 0 1 0 0 1 1 0 endline");
}

// the words of the directive read by the reader of the record
template <typename Read_> std::vector<std::string> recordWords(world_source_record::Type const &Kind, std::string const &Statement, Read_ Read) {
	auto const bytes{stored(Kind, Statement)};
	world_load::Fields values{bytes};
	auto words{Read(values)};
	CHECK_FALSE(values.Failed());
	return words;
}

TEST_CASE("the words of a terrain directive and of a heightmap terrain from their records are those of their text") {
	// the text way reads the files of the terrain in lower case, the words of the heightmap terrain as written
	CHECK(recordWords(world_source_scenery::TerrainType(), "terrain A.sbt b/c.txtf endterrain", world_source_scenery::ReadTerrainFiles) ==
	      std::vector<std::string>{"a.sbt", "b/c.txtf"});
	CHECK(recordWords(world_source_scenery::HeightmapTerrainType(), "heightmap_terrain Tomaszew extra endheightmap_terrain", world_source_scenery::ReadHeightmapWords) ==
	      std::vector<std::string>{"Tomaszew", "extra"});
	CHECK(recordWords(world_source_scenery::HeightmapTerrainType(), "heightmap_terrain endheightmap_terrain", world_source_scenery::ReadHeightmapWords).empty());
}
