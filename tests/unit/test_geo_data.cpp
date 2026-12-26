// The objects of the topographic database the tools of the editor lay sceneries from (editor/editorGeoData): the GML of a
// layer read, an object cut to a rectangle, the file of a layer written and asked for one kind within one rectangle, and a
// package of a county turned into its files.

#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "editor/editorGeoData.hpp"
#include "scratch.h"

namespace
{

// a member of a layer file as the packages write it
std::string member(std::string_view const Code, std::string_view const Attributes, std::string_view const Geometry)
{
	return std::format("\t<gml:featureMember>\n\t\t<ot:OT_{0} gml:id=\"id_1\">\n\t\t\t<ot:lokalnyId>1</ot:lokalnyId>\n{1}\t\t\t<ot:geometria>\n{2}\t\t\t</ot:geometria>\n"
	                   "\t\t</ot:OT_{0}>\n\t</gml:featureMember>\n",
	                   Code, Attributes, Geometry);
}

std::string curve(std::string_view const Points)
{
	return std::format("<gml:Curve gml:id=\"c\" srsName=\"EPSG:2180\" srsDimension=\"2\"><gml:segments><gml:LineStringSegment><gml:posList>{}</gml:posList>"
	                   "</gml:LineStringSegment></gml:segments></gml:Curve>\n",
	                   Points);
}

std::string collection(std::string_view const Members)
{
	return std::format("\xEF\xBB\xBF<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gml:FeatureCollection xmlns:gml=\"http://www.opengis.net/gml/3.2\">\n{}</gml:FeatureCollection>\n", Members);
}

// two medium voltage lines and a high voltage one
std::string powerLines()
{
	return collection(member("SULN_L", "\t\t\t<ot:kategoriaIstnienia>eksploatowany</ot:kategoriaIstnienia>\n\t\t\t<ot:rodzaj>SN</ot:rodzaj>\n", curve("100.5 200.25 1900 200.25")) +
	                  member("SULN_L", "\t\t\t<ot:rodzaj>SN</ot:rodzaj>\n", curve("100 900 200 950")) + member("SULN_L", "\t\t\t<ot:rodzaj>WN</ot:rodzaj>\n", curve("0 0 3000 3000")));
}

geo_data::Feature lineOf(std::vector<glm::dvec2> Points)
{
	geo_data::Feature feature;
	feature.kind = "line";
	feature.parts.push_back(std::move(Points));
	return feature;
}

void put16(std::string &To, std::uint16_t const Value)
{
	To += static_cast<char>(Value & 0xff);
	To += static_cast<char>(Value >> 8);
}

void put32(std::string &To, std::uint32_t const Value)
{
	put16(To, static_cast<std::uint16_t>(Value & 0xffff));
	put16(To, static_cast<std::uint16_t>(Value >> 16));
}

struct ZipFile
{
	std::string name;
	std::string text;
	bool deflated{false};
};

// a zip of the files, stored or deflated the simplest way (one block of deflate which isn't packed)
std::string zipOf(std::vector<ZipFile> const &Files)
{
	std::string zip;
	std::string directory;
	for (auto const &file : Files)
	{
		std::string data{file.text};
		if (file.deflated)
		{
			data = "\x01";
			put16(data, static_cast<std::uint16_t>(file.text.size()));
			put16(data, static_cast<std::uint16_t>(~file.text.size()));
			data += file.text;
		}
		auto const offset{static_cast<std::uint32_t>(zip.size())};
		std::string sizes;
		put32(sizes, 0); // crc, not checked
		put32(sizes, static_cast<std::uint32_t>(data.size()));
		put32(sizes, static_cast<std::uint32_t>(file.text.size()));
		put16(sizes, static_cast<std::uint16_t>(file.name.size()));
		put16(sizes, 0); // extra
		std::string method;
		put16(method, 0); // flags
		put16(method, file.deflated ? 8 : 0);
		put32(method, 0); // time and date

		put32(zip, 0x04034b50);
		put16(zip, 20);
		zip += method + sizes + file.name + data;

		put32(directory, 0x02014b50);
		put16(directory, 20);
		put16(directory, 20);
		directory += method + sizes;
		put16(directory, 0); // comment
		put16(directory, 0); // disk
		put16(directory, 0); // internal attributes
		put32(directory, 0); // external attributes
		put32(directory, offset);
		directory += file.name;
	}
	auto const at{static_cast<std::uint32_t>(zip.size())};
	zip += directory;
	put32(zip, 0x06054b50);
	put16(zip, 0);
	put16(zip, 0);
	put16(zip, static_cast<std::uint16_t>(Files.size()));
	put16(zip, static_cast<std::uint16_t>(Files.size()));
	put32(zip, static_cast<std::uint32_t>(directory.size()));
	put32(zip, at);
	put16(zip, 0);
	return zip;
}

std::span<std::uint8_t const> bytesOf(std::string_view const Text)
{
	return {reinterpret_cast<std::uint8_t const *>(Text.data()), Text.size()};
}

} // namespace

TEST_CASE("geo data: the lines of a layer are read with their kind and details, east before north")
{
	auto const *layer{geo_data::LayerOf("SULN_L")};
	REQUIRE(layer != nullptr);
	std::vector<geo_data::Feature> features;
	std::string error;
	REQUIRE(geo_data::ReadLayer(powerLines(), *layer, features, error));
	REQUIRE(features.size() == 3);
	CHECK(features[0].kind == "SN");
	CHECK(features[2].kind == "WN");
	REQUIRE(features[0].details.size() == 1);
	CHECK(features[0].details.front().first == "kategoriaIstnienia");
	CHECK(features[0].details.front().second == "eksploatowany");
	CHECK(features[1].details.empty());
	REQUIRE(features[0].parts.size() == 1);
	REQUIRE(features[0].parts.front().size() == 2);
	CHECK(features[0].parts.front().front().x == 100.5);
	CHECK(features[0].parts.front().front().y == 200.25);
	CHECK(features[0].parts.front().back().x == 1900.0);
}

TEST_CASE("geo data: an attribute is read by its whole name, with the unit of its element and the entities of its text")
{
	auto const *tracks{geo_data::LayerOf("SKTR_L")};
	auto const *roads{geo_data::LayerOf("SKJZ_L")};
	REQUIRE(tracks != nullptr);
	REQUIRE(roads != nullptr);
	std::vector<geo_data::Feature> features;
	std::string error;
	// rodzajTrakcji stands before rodzajTorow, and funkcjaToru is the kind: none is taken for another
	auto const track{collection(member("SKTR_L", "\t\t\t<ot:rodzajTrakcji>zelektryfikowana</ot:rodzajTrakcji>\n\t\t\t<ot:rodzajTorow>tor normalny</ot:rodzajTorow>\n"
	                                             "\t\t\t<ot:funkcjaToru>tor szlakowy</ot:funkcjaToru>\n\t\t\t<ot:numerLinii xsi:nil=\"true\"/>\n",
	                                   curve("0 0 10 0")))};
	REQUIRE(geo_data::ReadLayer(track, *tracks, features, error));
	REQUIRE(features.size() == 1);
	CHECK(features.front().kind == "tor szlakowy");
	REQUIRE(features.front().details.size() == 2);
	CHECK(features.front().details[0] == std::pair<std::string, std::string>{"rodzajTrakcji", "zelektryfikowana"});
	CHECK(features.front().details[1] == std::pair<std::string, std::string>{"rodzajTorow", "tor normalny"});

	features.clear();
	auto const road{collection(member("SKJZ_L", "\t\t\t<ot:klasaDrogi>droga lokalna</ot:klasaDrogi>\n\t\t\t<ot:szerokoscNawierzchni uom=\"m\">5.5</ot:szerokoscNawierzchni>\n"
	                                            "\t\t\t<ot:numerDrogi>A &amp; B</ot:numerDrogi>\n",
	                                  curve("0 0 10 0")))};
	REQUIRE(geo_data::ReadLayer(road, *roads, features, error));
	REQUIRE(features.size() == 1);
	CHECK(features.front().kind == "droga lokalna");
	REQUIRE(features.front().details.size() == 2);
	CHECK(features.front().details[0] == std::pair<std::string, std::string>{"szerokoscNawierzchni", "5.5"});
	CHECK(features.front().details[1] == std::pair<std::string, std::string>{"numerDrogi", "A & B"});
}

TEST_CASE("geo data: a point and an area with a hole are read, an object of another shape is passed")
{
	auto const *towers{geo_data::LayerOf("BUWT_P")};
	auto const *forests{geo_data::LayerOf("PTLZ_A")};
	REQUIRE(towers != nullptr);
	REQUIRE(forests != nullptr);
	std::vector<geo_data::Feature> features;
	std::string error;
	auto const tower{collection(member("BUWT_P", "\t\t\t<ot:rodzaj>komin</ot:rodzaj>\n\t\t\t<ot:wysokosc>64</ot:wysokosc>\n", "<gml:Point gml:id=\"p\"><gml:pos>320220.05 350148.07</gml:pos></gml:Point>\n") +
	                            member("BUWT_P", "\t\t\t<ot:rodzaj>maszt</ot:rodzaj>\n", curve("0 0 1 1")))};
	REQUIRE(geo_data::ReadLayer(tower, *towers, features, error));
	REQUIRE(features.size() == 1);
	CHECK(features.front().kind == "komin");
	CHECK(features.front().parts.front().front() == glm::dvec2{320220.05, 350148.07});

	features.clear();
	auto const forest{collection(member("PTLZ_A", "\t\t\t<ot:rodzaj>las</ot:rodzaj>\n\t\t\t<ot:kategoria>iglasty</ot:kategoria>\n",
	                                    "<gml:Polygon gml:id=\"a\"><gml:exterior><gml:LinearRing><gml:posList>0 0 100 0 100 100 0 100 0 0</gml:posList></gml:LinearRing></gml:exterior>"
	                                    "<gml:interior><gml:LinearRing><gml:posList>40 40 60 40 60 60 40 40</gml:posList></gml:LinearRing></gml:interior></gml:Polygon>\n"))};
	REQUIRE(geo_data::ReadLayer(forest, *forests, features, error));
	REQUIRE(features.size() == 1);
	REQUIRE(features.front().parts.size() == 2);
	CHECK(features.front().parts[0].size() == 5);
	CHECK(features.front().parts[1].size() == 4);
}

TEST_CASE("geo data: a file of another layer, a text cut short and one which isn't GML are refused")
{
	auto const *roads{geo_data::LayerOf("SKJZ_L")};
	REQUIRE(roads != nullptr);
	std::vector<geo_data::Feature> features;
	std::string error;
	CHECK_FALSE(geo_data::ReadLayer(powerLines(), *roads, features, error));
	CHECK_FALSE(error.empty());
	auto const whole{powerLines()};
	auto const *power{geo_data::LayerOf("SULN_L")};
	CHECK_FALSE(geo_data::ReadLayer(std::string_view{whole}.substr(0, whole.size() - 60), *power, features, error));
	CHECK_FALSE(geo_data::ReadLayer("<html>503</html>", *power, features, error));
	// a layer with nothing in it is one all the same
	features.clear();
	CHECK(geo_data::ReadLayer(collection(""), *power, features, error));
	CHECK(features.empty());
	CHECK(geo_data::LayerOf("XXXX_L") == nullptr);
}

TEST_CASE("geo data: a point on the edge of two rectangles belongs to the one it's the low edge of")
{
	geo_data::Feature point;
	point.parts.push_back({glm::dvec2{250.0, 100.0}});
	geo_data::Box const west{{0.0, 0.0}, {250.0, 250.0}};
	geo_data::Box const east{{250.0, 0.0}, {500.0, 250.0}};
	CHECK(geo_data::Cut(point, geo_data::Shape::point, west).empty());
	CHECK(geo_data::Cut(point, geo_data::Shape::point, east).size() == 1);
}

TEST_CASE("geo data: the pieces of a line in two rectangles side by side meet at the very same point")
{
	// a line of awkward numbers, walked one way for one rectangle and the other way for the other
	std::vector<glm::dvec2> const points{{13.37, 41.1}, {612.9, 377.77}};
	geo_data::Box const west{{0.0, 0.0}, {250.0, 500.0}};
	geo_data::Box const east{{250.0, 0.0}, {750.0, 500.0}};
	auto const there{geo_data::Cut(lineOf(points), geo_data::Shape::line, west)};
	auto const back{geo_data::Cut(lineOf({points[1], points[0]}), geo_data::Shape::line, east)};
	REQUIRE(there.size() == 1);
	REQUIRE(back.size() == 1);
	auto const &end{there.front().parts.front().back()};
	auto const &start{back.front().parts.front().back()};
	CHECK(end.x == 250.0);
	CHECK(end == start);
	CHECK(there.front().kind == "line");
	CHECK(there.front().parts.front().front() == points[0]);
	CHECK(back.front().parts.front().front() == points[1]);
}

TEST_CASE("geo data: a segment running through two rectangles is cut at the very same point of the edge they share")
{
	// one segment longer than both rectangles together: it crosses three edges, and the one in the middle is worked out
	// for each rectangle apart
	std::vector<glm::dvec2> const points{{-100.37, 13.713}, {600.91, 233.319}};
	geo_data::Box const west{{0.0, 0.0}, {250.0, 250.0}};
	geo_data::Box const east{{250.0, 0.0}, {500.0, 250.0}};
	auto const left{geo_data::Cut(lineOf(points), geo_data::Shape::line, west)};
	auto const right{geo_data::Cut(lineOf(points), geo_data::Shape::line, east)};
	auto const back{geo_data::Cut(lineOf({points[1], points[0]}), geo_data::Shape::line, east)};
	REQUIRE(left.size() == 1);
	REQUIRE(right.size() == 1);
	REQUIRE(back.size() == 1);
	REQUIRE(left.front().parts.front().size() == 2);
	REQUIRE(right.front().parts.front().size() == 2);
	CHECK(left.front().parts.front().front().x == 0.0);
	CHECK(left.front().parts.front().back().x == 250.0);
	CHECK(left.front().parts.front().back() == right.front().parts.front().front());
	CHECK(left.front().parts.front().back() == back.front().parts.front().back());
	CHECK(right.front().parts.front().back().x == 500.0);
	// a segment passing the rectangle by gives nothing
	CHECK(geo_data::Cut(lineOf({{-100.0, 300.0}, {600.0, 260.0}}), geo_data::Shape::line, west).empty());
}

TEST_CASE("geo data: a line which leaves a rectangle and comes back is two pieces, one wholly inside comes as it is")
{
	geo_data::Box const box{{0.0, 0.0}, {100.0, 100.0}};
	auto const pieces{geo_data::Cut(lineOf({{10.0, 50.0}, {50.0, 150.0}, {90.0, 50.0}}), geo_data::Shape::line, box)};
	REQUIRE(pieces.size() == 2);
	CHECK(pieces[0].parts.front().back() == glm::dvec2{30.0, 100.0});
	CHECK(pieces[1].parts.front().front() == glm::dvec2{70.0, 100.0});

	std::vector<glm::dvec2> const inside{{10.0, 10.0}, {20.0, 30.0}, {90.0, 90.0}};
	auto const whole{geo_data::Cut(lineOf(inside), geo_data::Shape::line, box)};
	REQUIRE(whole.size() == 1);
	CHECK(whole.front().parts.front() == inside);
	CHECK(geo_data::Cut(lineOf({{200.0, 0.0}, {300.0, 50.0}}), geo_data::Shape::line, box).empty());
	// across a corner of the extent but not of the rectangle
	CHECK(geo_data::Cut(lineOf({{90.0, 150.0}, {150.0, 90.0}}), geo_data::Shape::line, box).empty());
}

TEST_CASE("geo data: an area is cut to the rectangle, its hole with it; one beside the rectangle is dropped")
{
	geo_data::Feature area;
	area.parts.push_back({{50.0, 50.0}, {150.0, 50.0}, {150.0, 150.0}, {50.0, 150.0}, {50.0, 50.0}});
	area.parts.push_back({{120.0, 60.0}, {140.0, 60.0}, {140.0, 80.0}, {120.0, 60.0}}); // outside the rectangle
	area.parts.push_back({{60.0, 60.0}, {80.0, 60.0}, {80.0, 80.0}, {60.0, 60.0}}); // inside
	geo_data::Box const box{{0.0, 0.0}, {100.0, 100.0}};
	auto const cut{geo_data::Cut(area, geo_data::Shape::area, box)};
	REQUIRE(cut.size() == 1);
	REQUIRE(cut.front().parts.size() == 2);
	auto const &outer{cut.front().parts.front()};
	CHECK(outer.front() == outer.back());
	CHECK(outer.size() == 5);
	CHECK(std::ranges::all_of(outer, [](glm::dvec2 const &Point) { return Point.x >= 50.0 && Point.x <= 100.0 && Point.y >= 50.0 && Point.y <= 100.0; }));
	CHECK(cut.front().parts[1].size() == 4);

	// a rectangle lying in a hole of the area has nothing of it, one the hole only reaches into has what's left
	geo_data::Feature forest;
	forest.parts.push_back({{0.0, 0.0}, {1000.0, 0.0}, {1000.0, 1000.0}, {0.0, 1000.0}, {0.0, 0.0}});
	forest.parts.push_back({{200.0, 200.0}, {800.0, 200.0}, {800.0, 800.0}, {200.0, 800.0}, {200.0, 200.0}}); // a lake
	CHECK(geo_data::Cut(forest, geo_data::Shape::area, geo_data::Box{{300.0, 300.0}, {550.0, 550.0}}).empty());
	auto const shore{geo_data::Cut(forest, geo_data::Shape::area, geo_data::Box{{100.0, 300.0}, {350.0, 550.0}})};
	REQUIRE(shore.size() == 1);
	CHECK(shore.front().parts.size() == 2);

	geo_data::Box const beside{{0.0, 0.0}, {40.0, 40.0}};
	CHECK(geo_data::Cut(area, geo_data::Shape::area, beside).empty());
}

TEST_CASE("geo data: the file of a layer tells its kinds, and gives one kind within one rectangle, each object once")
{
	test::scratch_folder const scratch{"geo_data_file"};
	auto const *layer{geo_data::LayerOf("SULN_L")};
	REQUIRE(layer != nullptr);
	std::vector<geo_data::Feature> features;
	std::string error;
	REQUIRE(geo_data::ReadLayer(powerLines(), *layer, features, error));
	auto const path{scratch.path("SULN_L.geo")};
	REQUIRE(geo_data::WriteLayerFile(path, layer->shape, features, error));

	geo_data::Contents contents;
	REQUIRE(geo_data::ReadContents(path, contents, error));
	CHECK(contents.shape == geo_data::Shape::line);
	CHECK(contents.features == 3);
	REQUIRE(contents.kinds.size() == 2);
	CHECK(contents.kinds[0] == std::pair<std::string, std::size_t>{"SN", 2});
	CHECK(contents.kinds[1] == std::pair<std::string, std::size_t>{"WN", 1});

	// the first line runs through two tiles, the rectangle lies over both: it comes once, cut
	std::vector<geo_data::Feature> found;
	geo_data::Box const box{{900.0, 100.0}, {1150.0, 350.0}};
	REQUIRE(geo_data::Query(path, "SN", box, found, error));
	REQUIRE(found.size() == 1);
	CHECK(found.front().kind == "SN");
	CHECK(found.front().details.size() == 1);
	CHECK(found.front().parts.front().front() == glm::dvec2{900.0, 200.25});
	CHECK(found.front().parts.front().back() == glm::dvec2{1150.0, 200.25});

	// the high voltage line crosses the rectangle too, and comes only when asked for
	found.clear();
	REQUIRE(geo_data::Query(path, "WN", geo_data::Box{{0.0, 0.0}, {250.0, 250.0}}, found, error));
	REQUIRE(found.size() == 1);
	CHECK(found.front().parts.front().back().x == 250.0);
	CHECK(found.front().parts.front().back().y == doctest::Approx(250.0));

	// a kind the county has none of, and a place it has nothing at, are no error
	found.clear();
	CHECK(geo_data::Query(path, "NN", box, found, error));
	CHECK(geo_data::Query(path, "SN", geo_data::Box{{50000.0, 50000.0}, {50250.0, 50250.0}}, found, error));
	CHECK(found.empty());
}

TEST_CASE("geo data: a file which isn't one of a layer, or is cut short, is refused")
{
	test::scratch_folder const scratch{"geo_data_bad"};
	geo_data::Contents contents;
	std::vector<geo_data::Feature> found;
	std::string error;
	geo_data::Box const box{{0.0, 0.0}, {250.0, 250.0}};
	CHECK_FALSE(geo_data::ReadContents(scratch.path("none.geo"), contents, error));
	CHECK_FALSE(geo_data::Query(scratch.path("none.geo"), "SN", box, found, error));
	CHECK_FALSE(geo_data::ReadContents(scratch.write("text.geo", "not a file of a layer at all"), contents, error));

	auto const *layer{geo_data::LayerOf("SULN_L")};
	std::vector<geo_data::Feature> features;
	REQUIRE(geo_data::ReadLayer(powerLines(), *layer, features, error));
	auto const path{scratch.path("whole.geo")};
	REQUIRE(geo_data::WriteLayerFile(path, layer->shape, features, error));
	std::ifstream file{path, std::ios::binary};
	std::string const bytes{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
	auto const cut{scratch.write("cut.geo", std::string_view{bytes}.substr(0, bytes.size() - 20))};
	CHECK_FALSE(geo_data::Query(cut, "WN", geo_data::Box{{2000.0, 2000.0}, {3000.0, 3000.0}}, found, error));
	CHECK_FALSE(geo_data::ReadContents(scratch.write("head.geo", std::string_view{bytes}.substr(0, 20)), contents, error));
}

TEST_CASE("geo data: the names of a package: the layer of a file, the code of a county, where its package is")
{
	CHECK(geo_data::LayerCodeOf("PL.PZGiK.337.0219/BDOT10k/PL.PZGiK.337.0219__OT_SKJZ_L.xml") == "SKJZ_L");
	CHECK(geo_data::LayerCodeOf("PL.PZGiK.337.0219/BDOT10k/readme.txt").empty());
	CHECK(geo_data::LayerCodeOf("PL.PZGiK.337.0219__OT_SKJZ_L.gml").empty());
	CHECK(geo_data::TerytValid("0219"));
	CHECK_FALSE(geo_data::TerytValid("219"));
	CHECK_FALSE(geo_data::TerytValid("02190"));
	CHECK_FALSE(geo_data::TerytValid("02a9"));
	CHECK_FALSE(geo_data::TerytValid("../."));
	CHECK(geo_data::PackageUrl("0219") == "https://opendata.geoportal.gov.pl/bdot10k/schemat2021/02/0219_GML.zip");
	CHECK(geo_data::PackageUrl("..").empty());
	CHECK(geo_data::LayerPath("terrain/x/geodane/", "0219", "SKJZ_L") == "terrain/x/geodane/0219/SKJZ_L.geo");
	CHECK(geo_data::LayerPath("terrain/x/geodane", "0219", "SKJZ_L") == "terrain/x/geodane/0219/SKJZ_L.geo");
}

TEST_CASE("geo data: a package is turned into the files of its layers, stored or deflated, the layers not read left out")
{
	test::scratch_folder const scratch{"geo_data_package"};
	auto const tower{collection(member("BUWT_P", "\t\t\t<ot:rodzaj>komin</ot:rodzaj>\n", "<gml:Point gml:id=\"p\"><gml:pos>120 130</gml:pos></gml:Point>\n"))};
	auto const zip{zipOf({{"PL.PZGiK.337.0219/BDOT10k/PL.PZGiK.337.0219__OT_SULN_L.xml", powerLines(), true},
	                      {"PL.PZGiK.337.0219/BDOT10k/PL.PZGiK.337.0219__OT_BUWT_P.xml", tower, false},
	                      {"PL.PZGiK.337.0219/BDOT10k/PL.PZGiK.337.0219__OT_ADJA_A.xml", "not read at all", false}})};
	geo_data::Summary made;
	std::string error;
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
	REQUIRE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "0219", made, error));
	CHECK(made.layers == 2);
	CHECK(made.features == 4);
	CHECK(made.failed.empty());
	CHECK(geo_data::Converted(scratch.path(), "0219"));
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0220"));

	std::vector<geo_data::Feature> found;
	REQUIRE(geo_data::Query(geo_data::LayerPath(scratch.path(), "0219", "BUWT_P"), "komin", geo_data::Box{{0.0, 0.0}, {250.0, 250.0}}, found, error));
	CHECK(found.size() == 1);
	geo_data::Contents contents;
	REQUIRE(geo_data::ReadContents(geo_data::LayerPath(scratch.path(), "0219", "SULN_L"), contents, error));
	CHECK(contents.features == 3);
	CHECK_FALSE(std::filesystem::exists(geo_data::LayerPath(scratch.path(), "0219", "ADJA_A")));
}

TEST_CASE("geo data: a package which can't be read is refused, a layer of it which can't is told of and the rest kept")
{
	test::scratch_folder const scratch{"geo_data_package_bad"};
	geo_data::Summary made;
	std::string error;
	std::string const html{"<html>404</html>"};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(html), scratch.path(), "0219", made, error));
	CHECK_FALSE(error.empty());

	auto const zip{zipOf({{"x__OT_SULN_L.xml", powerLines(), false}, {"x__OT_BUWT_P.xml", "<html>503</html>", false}})};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "../x", made, error));
	// the end of the zip gone: its directory can't be found
	auto const cut{zip.substr(0, zip.size() - 30)};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(cut), scratch.path(), "0219", made, error));
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));

	// a layer which can't be read: the others are written, but the county isn't marked, so it's fetched again
	made = geo_data::Summary{};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "0219", made, error));
	CHECK(error.find("BUWT_P") != std::string::npos);
	CHECK(made.layers == 1);
	REQUIRE(made.failed.size() == 1);
	CHECK(made.failed.front().starts_with("BUWT_P"));
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
	CHECK(std::filesystem::exists(geo_data::LayerPath(scratch.path(), "0219", "SULN_L")));

	// a package of layers the editor reads none of
	made = geo_data::Summary{};
	auto const other{zipOf({{"x__OT_ADJA_A.xml", "anything", false}})};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(other), scratch.path(), "0221", made, error));
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0221"));
}

TEST_CASE("geo data: a county is marked only by a mark of the version read, written whole")
{
	test::scratch_folder const scratch{"geo_data_mark"};
	auto const zip{zipOf({{"x__OT_SULN_L.xml", powerLines(), false}})};
	geo_data::Summary made;
	std::string error;
	REQUIRE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "0219", made, error));
	REQUIRE(geo_data::Converted(scratch.path(), "0219"));
	auto const mark{scratch.path() + "/0219/package.txt"};
	// an empty mark, as a full disk leaves it, and one of files of another version
	std::ofstream{mark, std::ios::trunc}.close();
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
	std::ofstream{mark, std::ios::trunc} << "geo 0\n";
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
}

TEST_CASE("geo data: told to stop, the turning of a package ends without the mark and without a failed layer")
{
	test::scratch_folder const scratch{"geo_data_stop"};
	auto const zip{zipOf({{"x__OT_SULN_L.xml", powerLines(), false}, {"x__OT_BUWT_P.xml", powerLines(), false}})};
	geo_data::Summary made;
	std::string error;
	// stopped from the start: nothing is written
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "0219", made, error, [] { return true; }));
	CHECK(made.layers == 0);
	CHECK(made.failed.empty());
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
	// stopped after the first layer: that one is written, the county not marked
	int asked{0};
	made = geo_data::Summary{};
	CHECK_FALSE(geo_data::ConvertPackage(bytesOf(zip), scratch.path(), "0219", made, error, [&asked] { return ++asked > 1; }));
	CHECK(made.layers == 1);
	CHECK(made.failed.empty());
	CHECK_FALSE(geo_data::Converted(scratch.path(), "0219"));
	// a long layer is left in the middle
	std::string members;
	for (int i = 0; i < 3000; ++i)
		members += member("SULN_L", "\t\t\t<ot:rodzaj>SN</ot:rodzaj>\n", curve("100 900 200 950"));
	std::vector<geo_data::Feature> read;
	geo_data::ReadWatch watch;
	watch.stopped = [&read] { return read.size() >= 2000; };
	CHECK_FALSE(geo_data::ReadLayer(collection(members), *geo_data::LayerOf("SULN_L"), read, error, watch));
	CHECK(read.size() < 3000);
}

TEST_CASE("geo data: objects without a shape are counted, numbers which aren't coordinates and another layout refused")
{
	auto const *layer{geo_data::LayerOf("SULN_L")};
	REQUIRE(layer != nullptr);
	std::vector<geo_data::Feature> read;
	std::string error;
	std::size_t skipped{0};
	geo_data::ReadWatch watch;
	watch.skipped = &skipped;
	// one good line, one with no geometry, one with a coordinate no map of Poland has
	auto const text{collection(member("SULN_L", "", curve("100 900 200 950")) + member("SULN_L", "", "") + member("SULN_L", "", curve("100 900 2e9 950")))};
	REQUIRE(geo_data::ReadLayer(text, *layer, read, error, watch));
	CHECK(read.size() == 1);
	CHECK(skipped == 2);
	// the members written another way: not an empty layer
	read.clear();
	auto const other{collection("<gml:featureMembers><ot:OT_SULN_L gml:id=\"a\"></ot:OT_SULN_L></gml:featureMembers>")};
	CHECK_FALSE(geo_data::ReadLayer(other, *layer, read, error));
	// a layer the county has nothing of is an empty one
	CHECK(geo_data::ReadLayer(collection(""), *layer, read, error));
	CHECK(read.empty());
}

TEST_CASE("geo data: an object reaching farther than a county isn't written")
{
	test::scratch_folder const scratch{"geo_data_far"};
	std::string error;
	CHECK_FALSE(geo_data::WriteLayerFile(scratch.path() + "/far.geo", geo_data::Shape::line, {lineOf({{0.0, 0.0}, {900000.0, 900000.0}})}, error));
	CHECK(geo_data::WriteLayerFile(scratch.path() + "/near.geo", geo_data::Shape::line, {lineOf({{0.0, 0.0}, {60000.0, 60000.0}})}, error));
}
