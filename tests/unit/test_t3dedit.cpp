#include "stdafx.h"

#include "doctest.h"

#include "model/t3dedit.h"

#include <glm/gtc/matrix_transform.hpp>

#include <string>
#include <vector>

namespace {

// a lamp as the models of the game have it: a mesh, a light under it written with degrees and a power, an include between them,
// comments and the line ends of Windows
std::string const lamp{
    "// a street lamp\r\n"
    "Parent: none\r\nType: Mesh\r\nName: slup\r\nAnim: false\r\n"
    "Ambient: 255 255 255\r\nDiffuse: 200 200 200\r\nSpecular: 0 0 0\r\nSelfIllum: false\r\n"
    "Wire: false\r\nWireSize: 1\r\nOpacity: 100\r\nMap: slup.dds\r\n"
    "MaxDistance: 500\r\nMinDistance: 0\r\nTransform:\r\n"
    "  1 0 0 0\r\n  0 1 0 0\r\n  0 0 1 0\r\n  0 0 0 1\r\n"
    "NumVerts: 3\r\n0 0 0 0 0 0 0\r\n0 1 0 0 0 1 0\r\n0 0 1 0 0 0 1\r\n"
    "include oprawa.inc 1 end\r\n"
    "Parent: slup\r\nType: FreeSpotLight\r\nName: Fspot01\r\nAnim: false\r\n"
    "Diffuse: 255 191 128\r\nSelfIllum: true\r\n"
    "NearAttenStart: 0.0\r\nNearAttenEnd: 40.0\r\nUseNearAtten: false\r\nFarAttenDecayType: 1\r\nFarDecayRadius: 40.0\r\n"
    "FalloffAngle: 120 // the whole cone\r\nHotspotAngle: 90\r\nHotspotPower: 80\r\n"
    "MaxDistance: 300\r\nMinDistance: 0\r\nTransform:\r\n"
    "  1.0 0.0 0.0 0.0\r\n  0.0 1.0 0.0 0.0\r\n  0.0 0.0 -1.0 0.0\r\n  0.0 0.0 4.5 1.0\r\n"};

t3d_edit::Document parsed(std::string const &Text) {
	t3d_edit::Document document;
	std::string error;
	REQUIRE(t3d_edit::Parse(Text, document, error));
	return document;
}

std::string applied(std::string const &Text, std::vector<t3d_edit::Edit> const &Edits) {
	std::string result;
	REQUIRE(t3d_edit::Apply(Text, Edits, result));
	return result;
}

} // namespace

TEST_CASE("t3d edit: the submodels of the file itself are found, the include is left out") {
	auto const document{parsed(lamp)};
	CHECK(document.includes);
	CHECK(document.newline == "\r\n");
	REQUIRE(document.submodels.size() == 2);
	auto const &mesh{document.submodels[0]};
	CHECK(mesh.name == "slup");
	CHECK(mesh.parent == "none");
	CHECK(mesh.type == "mesh");
	CHECK(mesh.complete);
	CHECK(mesh.identity);
	CHECK(mesh.maxValue == doctest::Approx(500.f));
	// the mesh ends where the include starts
	CHECK(lamp.substr(mesh.whole.end, 7) == "include");
	auto const &light{document.submodels[1]};
	CHECK(light.light);
	CHECK(light.complete);
	CHECK(light.degrees);
	CHECK(light.parent == "slup");
	CHECK_FALSE(light.identity);
	CHECK(light.matrix[3][2] == doctest::Approx(4.5f));
	CHECK(light.settings.colour.g == doctest::Approx(191.f / 255.f));
	CHECK(light.settings.cosFalloff == doctest::Approx(0.5f));
	CHECK(light.settings.power == doctest::Approx(0.8f));
	CHECK(light.present[static_cast<std::size_t>(t3d_edit::LightOption::power)]);
	CHECK_FALSE(light.present[static_cast<std::size_t>(t3d_edit::LightOption::radius)]);
	CHECK(light.whole.end == lamp.find_last_not_of("\r\n") + 1);
}

TEST_CASE("t3d edit: a light changed writes only what changed") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[1]};
	auto settings{record.settings};
	// the same light: nothing to write
	CHECK(t3d_edit::LightEdits(record, settings, document.newline).empty());
	settings.colour = {1.f, 0.f, 0.f};
	auto const text{applied(lamp, t3d_edit::LightEdits(record, settings, document.newline))};
	CHECK(text.find("Diffuse: 255 0 0\r\n") != std::string::npos);
	// the rest stays byte for byte: the cones with their comment, the power
	CHECK(text.find("FalloffAngle: 120 // the whole cone\r\nHotspotAngle: 90\r\nHotspotPower: 80\r\n") != std::string::npos);
	CHECK(text.size() == lamp.size() - std::string{"191 128"}.size() + std::string{"0 0"}.size());
}

TEST_CASE("t3d edit: the cone stays in degrees, the options are written again when they change") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[1]};
	auto settings{record.settings};
	settings.cosFalloff = std::cos(glm::radians(30.f));
	settings.radius = 0.05f;
	settings.castShadows = false;
	auto const text{applied(lamp, t3d_edit::LightEdits(record, settings, document.newline))};
	CHECK(text.find("FalloffAngle: 60 // the whole cone") != std::string::npos);
	CHECK(text.find("HotspotAngle: 90\r\nHotspotPower: 80\r\nRadius: 0.05\r\nCastShadows: false\r\nMaxDistance: 300") != std::string::npos);
	// read back as the game reads it
	auto const again{parsed(text)};
	auto const &light{again.submodels[1].settings};
	CHECK(again.submodels[1].complete);
	CHECK(light.cosFalloff == doctest::Approx(settings.cosFalloff));
	CHECK(light.radius == doctest::Approx(0.05f));
	CHECK_FALSE(light.castShadows);
	CHECK(light.power == doctest::Approx(0.8f));
}

TEST_CASE("t3d edit: a transform is written number by number, in the layout of the file") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[1]};
	auto const moved{glm::translate(glm::mat4{1.f}, glm::vec3{0.25f, 0.f, 0.f}) * record.matrix};
	std::vector<t3d_edit::Edit> edits;
	for (std::size_t idx = 0; idx < 16; ++idx) {
		edits.emplace_back(record.transform[idx], t3d_edit::Number(moved[static_cast<glm::length_t>(idx / 4)][static_cast<glm::length_t>(idx % 4)]));
	}
	auto const text{applied(lamp, edits)};
	CHECK(text.find("  1 0 0 0\r\n  0 1 0 0\r\n  0 0 -1 0\r\n  0.25 0 4.5 1\r\n") != std::string::npos);
	auto const again{parsed(text)};
	CHECK(again.submodels[1].matrix[3][0] == doctest::Approx(0.25f));
}

TEST_CASE("t3d edit: the distances are written back from their squares") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[1]};
	CHECK(t3d_edit::RangeEdits(record, 0.f, 300.f * 300.f).empty());
	auto const text{applied(lamp, t3d_edit::RangeEdits(record, 10.f * 10.f, 120.f * 120.f))};
	CHECK(text.find("MaxDistance: 120\r\nMinDistance: 10\r\nTransform") != std::string::npos);
}

TEST_CASE("t3d edit: a light added reads back as written, one taken out leaves the rest") {
	auto const document{parsed(lamp)};
	t3d_edit::Light light;
	light.colour = {1.f, 0.8f, 0.6f};
	light.cosFalloff = std::cos(glm::radians(30.f));
	light.cosHotspot = std::cos(glm::radians(20.f));
	light.power = 1.5f;
	auto const matrix{glm::translate(glm::mat4{1.f}, glm::vec3{0.f, 0.f, 3.f})};
	auto added{t3d_edit::LightText("slup", "light_1", matrix, light, document.newline)};
	auto const end{document.text.size()};
	auto const text{applied(lamp, {{{end, end}, document.newline + added}})};
	auto const again{parsed(text)};
	REQUIRE(again.submodels.size() == 3);
	auto const &record{again.submodels[2]};
	CHECK(record.complete);
	CHECK(record.name == "light_1");
	CHECK(record.parent == "slup");
	CHECK(record.settings.cosFalloff == doctest::Approx(light.cosFalloff).epsilon(1e-4));
	CHECK(record.settings.power == doctest::Approx(1.5f));
	CHECK(record.matrix[3][2] == doctest::Approx(3.f));
	// the light added taken out again: the file as it was, but for the line ends around it
	auto const removed{applied(text, {{record.whole, ""}})};
	CHECK(removed == lamp + document.newline + document.newline);
	// the numbers of the light are written as a person would write them
	CHECK(text.find("Diffuse: 255 204 153") != std::string::npos);
	CHECK(text.find("FalloffAngle: 60") != std::string::npos);
	CHECK(text.find("HotspotPower: 150") != std::string::npos);
}

TEST_CASE("t3d edit: overlapping edits and numbers") {
	std::string result{"kept"};
	CHECK_FALSE(t3d_edit::Apply("abcdef", {{{1, 4}, "x"}, {{3, 5}, "y"}}, result));
	CHECK(result == "kept");
	CHECK_FALSE(t3d_edit::Apply("abc", {{{2, 9}, "x"}}, result));
	CHECK(t3d_edit::Number(1.5) == "1.5");
	CHECK(t3d_edit::Number(-0.0000001) == "0");
	CHECK(t3d_edit::Number(255.0) == "255");
	CHECK(t3d_edit::Number(-4.875) == "-4.875");
	auto const turn{t3d_edit::AxesTurn()};
	CHECK(turn * turn == glm::mat4{1.f});
}

TEST_CASE("t3d edit: the includes of a text") {
	auto const document{parsed(lamp)};
	REQUIRE(document.included.size() == 1);
	CHECK(document.included[0].file == "oprawa.inc");
	REQUIRE(document.included[0].parameters.size() == 1);
	CHECK(document.included[0].parameters[0] == "1");
	// found fast in a text: not in comments, not as a part of another word, in any case
	std::string const text{
	    "Include Dynamic\\PKP\\a.t3d end\r\n"
	    "// include commented.t3d end\r\n"
	    "/* include blocked.t3d end */\r\n"
	    "Name: preinclude\r\n"
	    "include\tb.t3d 1 2 end\r\n"
	    "INCLUDE c.t3d end"};
	auto const files{t3d_edit::IncludedFiles(text)};
	REQUIRE(files.size() == 3);
	CHECK(files[0] == "Dynamic\\PKP\\a.t3d");
	CHECK(files[1] == "b.t3d");
	CHECK(files[2] == "c.t3d");
	CHECK(t3d_edit::IncludedFiles("include").empty());
	CHECK(t3d_edit::FileKey("./Dynamic\\PKP\\A.t3d") == "dynamic/pkp/a.t3d");
	CHECK(t3d_edit::FileKey("/models/x.T3D") == "models/x.t3d");
}
namespace {

// a door of two triangles as a legacy mesh, the second written with its normals (the mask -1), then a part under it
std::string const door{
    "Parent: none\nType: Mesh\nName: drzwi\nAnim: rotate\n"
    "Ambient: 255 255 255\nDiffuse: 200 200 200\nSpecular: 0 0 0\nSelfIllum: false\n"
    "Wire: false\nWireSize: 1\nOpacity: 100\nMap: drzwi.dds\n"
    "MaxDistance: -1\nMinDistance: 0\nTransform:\n"
    "  1 0 0 0\n  0 1 0 0\n  0 0 1 0\n  0.5 0 0 1\n"
    "NumVerts: 6\n"
    "1 0 0 0 0.0 0.0\n1.0 0 0 1 0\n0 2 0 0 1\n"
    "-1 1 0 0 0 0 1 1 0\n1 2 0 0 0 1 1 1\n0 2 0 0 0 1 0 1\n"
    "Parent: drzwi\nType: Mesh\nName: klamka\nAnim: false\n"
    "Ambient: 255 255 255\nDiffuse: 200 200 200\nSpecular: 0 0 0\nSelfIllum: false\n"
    "Wire: false\nWireSize: 1\nOpacity: 100\nMap: drzwi.dds\n"
    "MaxDistance: -1\nMinDistance: 0\nTransform:\n"
    "  1 0 0 0\n  0 1 0 0\n  0 0 1 0\n  0.9 1 0 1\n"
    "NumIndices: 3\n0 1 2\nNumVerts: 3\n"
    "0 0 0 0 0 1 0 0 1 0 0 1\n0.1 0 0 0 0 1 1 0 1 0 0 1\n0 0.1 0 0 0 1 0 1 1 0 0 1\n"};

} // namespace

TEST_CASE("t3d edit: the positions of the vertices of a mesh are found, legacy and indexed") {
	auto const document{parsed(door)};
	REQUIRE(document.submodels.size() == 2);
	auto const &legacy{document.submodels[0]};
	REQUIRE(legacy.geometry);
	REQUIRE(legacy.points.size() == 6);
	CHECK(legacy.points[1] == glm::vec3{1.f, 0.f, 0.f});
	CHECK(legacy.points[3] == glm::vec3{1.f, 0.f, 0.f});
	CHECK(legacy.points[5] == glm::vec3{0.f, 2.f, 0.f});
	auto const &indexed{document.submodels[1]};
	REQUIRE(indexed.geometry);
	REQUIRE(indexed.points.size() == 3);
	CHECK(indexed.points[2] == glm::vec3{0.f, 0.1f, 0.f});
}

TEST_CASE("t3d edit: the vertices moved write only the positions, and only the axes moved") {
	auto const document{parsed(door)};
	auto const moved{applied(door, t3d_edit::PositionEdits(document.submodels[0], glm::vec3{-0.5f, 0.f, 0.f}))};
	auto const again{parsed(moved)};
	REQUIRE(again.submodels[0].points.size() == 6);
	for (std::size_t idx = 0; idx < 6; ++idx) {
		CHECK(again.submodels[0].points[idx].x == doctest::Approx(document.submodels[0].points[idx].x - 0.5f));
		CHECK(again.submodels[0].points[idx].y == doctest::Approx(document.submodels[0].points[idx].y));
	}
	// the mapping, the normals, the masks and the second part stay byte for byte
	CHECK(moved.find("-1 0.5 0 0 0 0 1 1 0\n") != std::string::npos);
	CHECK(moved.find("1 -0.5 0 0 0.0 0.0\n") != std::string::npos);
	CHECK(moved.substr(moved.find("Parent: drzwi")) == door.substr(door.find("Parent: drzwi")));
	// nothing moved, nothing written
	CHECK(t3d_edit::PositionEdits(document.submodels[0], glm::vec3{0.f}).empty());
}

TEST_CASE("t3d edit: a mesh whose vertices run short has no positions to move") {
	auto text{door};
	text.erase(text.find("0 2 0 0 0 1 0 1\n"), 16);
	text.erase(text.find("Parent: drzwi"));
	auto const document{parsed(text)};
	REQUIRE(document.submodels.size() == 1);
	CHECK(document.submodels[0].complete);
	CHECK_FALSE(document.submodels[0].geometry);
	CHECK(t3d_edit::PositionEdits(document.submodels[0], glm::vec3{1.f, 0.f, 0.f}).empty());
}

TEST_CASE("t3d edit: a count over what the file holds gives no geometry, and no memory is taken for it") {
	for (std::string const count : {"1e12", "1e30", "nan"}) {
		CAPTURE(count);
		auto text{door};
		text.replace(text.find("NumVerts: 6"), 11, "NumVerts: " + count);
		auto const document{parsed(text)};
		REQUIRE(false == document.submodels.empty());
		CHECK_FALSE(document.submodels[0].geometry);
		CHECK(document.submodels[0].points.empty());
	}
}

TEST_CASE("t3d edit: the look of a mesh and of a light is found") {
	auto const document{parsed(lamp)};
	auto const &mesh{document.submodels[0]};
	REQUIRE(mesh.looked);
	CHECK(mesh.look.diffuse.r == doctest::Approx(200.f / 255.f));
	CHECK(mesh.look.specular.r == doctest::Approx(0.f));
	CHECK(mesh.look.selfIllum == "false");
	CHECK(mesh.look.opacity == doctest::Approx(100.f));
	CHECK(mesh.look.map == "slup.dds");
	CHECK(mesh.look.anim == "false");
	auto const &light{document.submodels[1]};
	REQUIRE(light.looked);
	CHECK(light.look.selfIllum == "true");
	CHECK(light.look.map == "none");
}

TEST_CASE("t3d edit: a look changed writes only the values changed") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[0]};
	auto look{record.look};
	CHECK(t3d_edit::LookEdits(record, look).empty());
	look.diffuse.g = 100.f / 255.f;
	look.selfIllum = "0.4";
	look.opacity = 0.f;
	look.map = "szyba.mat";
	look.anim = "wind";
	auto const text{applied(lamp, t3d_edit::LookEdits(record, look))};
	CHECK(text.find("Diffuse: 200 100 200\r\n") != std::string::npos);
	CHECK(text.find("Name: slup\r\nAnim: wind\r\n") != std::string::npos);
	CHECK(text.find("Specular: 0 0 0\r\nSelfIllum: 0.4\r\nWire: false\r\nWireSize: 1\r\nOpacity: 0\r\nMap: szyba.mat\r\n") != std::string::npos);
	// the rest of the file, the light with it, as it was
	CHECK(text.substr(text.find("include")) == lamp.substr(lamp.find("include")));
	auto const again{parsed(text)};
	CHECK(again.submodels[0].look == look);
	// what the file can't hold isn't written
	look = record.look;
	look.map = "a texture with spaces";
	CHECK(t3d_edit::LookEdits(record, look).empty());
}

TEST_CASE("t3d edit: a part renamed renames the parent of those under it") {
	auto const document{parsed(lamp)};
	auto const text{applied(lamp, t3d_edit::RenameEdits(document.submodels, 0, "maszt"))};
	auto const again{parsed(text)};
	CHECK(again.submodels[0].name == "maszt");
	CHECK(again.submodels[1].parent == "maszt");
	CHECK(t3d_edit::RenameEdits(document.submodels, 0, "slup").empty());
	CHECK(t3d_edit::RenameEdits(document.submodels, 0, "two words").empty());
}

TEST_CASE("t3d edit: a part renamed renames the parent written in letters of another case") {
	auto written{std::string{lamp}};
	auto const at{written.find("Parent: slup")};
	REQUIRE(at != std::string::npos);
	written.replace(at, 12, "Parent: SLUP");
	auto const document{parsed(written)};
	auto const again{parsed(applied(written, t3d_edit::RenameEdits(document.submodels, 0, "maszt")))};
	CHECK(again.submodels[1].parent == "maszt");
}

TEST_CASE("t3d edit: a cone too narrow to be told in degrees is written as its cosine") {
	auto const document{parsed(lamp)};
	auto const &record{document.submodels[1]};
	auto settings{record.settings};
	for (auto const half : {0.f, 0.25f, 0.5f, 0.6f, 5.f})
	{
		settings.cosHotspot = std::cos(glm::radians(half));
		auto const again{parsed(applied(lamp, t3d_edit::LightEdits(record, settings, document.newline)))};
		CHECK(again.submodels[1].settings.cosHotspot == doctest::Approx(settings.cosHotspot).epsilon(1e-4));
	}
}

TEST_CASE("t3d edit: the light level of selfillum as the game takes it") {
	CHECK(t3d_edit::LightLevel("true") == doctest::Approx(2.f));
	CHECK(t3d_edit::LightLevel("false") == doctest::Approx(-1.f));
	CHECK(t3d_edit::LightLevel("0.35") == doctest::Approx(0.35f));
}

TEST_CASE("t3d edit: an empty point added reads back as a mesh without vertices, under its parent") {
	auto const document{parsed(lamp)};
	auto const matrix{glm::translate(glm::mat4{1.f}, glm::vec3{1.f, 2.f, 0.f})};
	auto const added{t3d_edit::EmptyText("slup", "empty", matrix, document.newline)};
	auto const end{document.text.size()};
	auto const again{parsed(applied(lamp, {{{end, end}, document.newline + added}}))};
	REQUIRE(again.submodels.size() == 3);
	auto const &record{again.submodels[2]};
	CHECK(record.complete);
	CHECK(record.type == "mesh");
	CHECK(record.name == "empty");
	CHECK(record.parent == "slup");
	CHECK(record.look.map == "none");
	CHECK(record.matrix[3][1] == doctest::Approx(2.f));
	CHECK(added.ends_with("NumVerts: 0\r\n"));
}

TEST_CASE("t3d edit: the text of a record copied, with its name and parent changed") {
	auto const document{parsed(lamp)};
	auto const &mesh{document.submodels[0]};
	std::string text;
	REQUIRE(t3d_edit::RecordText(document.text, mesh, {{mesh.nameSpan, "slup_copy"}, {mesh.parentSpan, "none"}}, document.newline, text));
	auto const end{document.text.size()};
	auto const again{parsed(applied(lamp, {{{end, end}, document.newline + text}}))};
	REQUIRE(again.submodels.size() == 3);
	CHECK(again.submodels[2].name == "slup_copy");
	CHECK(again.submodels[2].complete);
	CHECK(again.submodels[2].points.size() == mesh.points.size());
	// an edit outside the record isn't put in
	CHECK_FALSE(t3d_edit::RecordText(document.text, mesh, {{document.submodels[1].nameSpan, "x"}}, document.newline, text));
}

TEST_CASE("t3d edit: a part written more than once has a transform when all of them write the same one") {
	// the top part of a model made of includes, which each of its files writes anew
	auto const first{parsed(lamp)};
	auto const second{parsed(lamp)};
	std::vector<t3d_edit::Submodel const *> records{&first.submodels[0], &second.submodels[0]};
	auto const common{t3d_edit::CommonMatrix(records)};
	REQUIRE(common.has_value());
	CHECK(*common == glm::mat4{1.f});
	// one of another transform, or not whole, and nobody can tell
	records.push_back(&second.submodels[1]);
	CHECK_FALSE(t3d_edit::CommonMatrix(records).has_value());
	auto broken{first.submodels[0]};
	broken.complete = false;
	records.back() = &broken;
	CHECK_FALSE(t3d_edit::CommonMatrix(records).has_value());
	CHECK_FALSE(t3d_edit::CommonMatrix({}).has_value());
}

TEST_CASE("t3d edit: the parts of one name in the files of a model are told apart by their children, as the game hangs them") {
	auto const part{[](std::string const &Parent, std::string const &Name) {
		return "Parent: " + Parent + "\nType: Mesh\nName: " + Name + "\nAnim: false\n"
		       "Ambient: 0 0 0\nDiffuse: 0 0 0\nSpecular: 0 0 0\nSelfIllum: false\nWire: false\nWireSize: 1\nOpacity: 100\nMap: none\n"
		       "MaxDistance: -1\nMinDistance: 0\nTransform:\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\nNumVerts: 0\n";
	}};
	// the lamp written after the include hangs on the top part of the file included
	auto const body{parsed(part("none", "banan") + part("banan", "pudlo") + "include dynamic\\x\\wiper.t3d end\n" + part("Banan", "Lampa"))};
	auto const wiper{parsed(part("none", "banan") + part("banan", "wiper_1"))};
	std::vector<t3d_edit::File> const files{{"dynamic/x/body.t3d", &body}, {"dynamic/x/wiper.t3d", &wiper}};
	auto const loaded{t3d_edit::LoadOrder(files)};
	REQUIRE(loaded.size() == 5);
	CHECK(loaded[0].children == std::vector<std::string>{"pudlo"});
	CHECK(loaded[2].file == 1);
	CHECK(loaded[2].record == 0);
	CHECK(loaded[2].children == std::vector<std::string>{"lampa", "wiper_1"});
	CHECK(loaded[4].file == 0);
	CHECK(loaded[4].record == 2);
	// a file which includes itself ends
	auto const endless{parsed("include a.t3d end\n" + part("none", "banan"))};
	std::vector<t3d_edit::File> const itself{{"a.t3d", &endless}};
	CHECK(t3d_edit::LoadOrder(itself).size() == 16);
}
