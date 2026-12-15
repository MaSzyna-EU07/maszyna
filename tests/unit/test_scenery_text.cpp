#include "stdafx.h"
#include "doctest.h"

#include "scene/scenerytext.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// the text of the scenery files as the editor saves them (scene/scenerytext.h, scene/scenelayerssave.cpp): the files
// are patched, not written anew. a file whose nodes weren't changed comes out byte for byte as it went in, and a node
// changed has only the values of its placement written anew, the comments, the spacing, the line ends and the case of
// the keywords around them kept. the fixture is data/scenery/patch.scm
// the save also gives the edits it made (save_result::edits), worked out from the pieces it put the new text together
// from (EditTrail): made to the old text, they give the new text byte for byte

using namespace scene::scenery_text;

namespace {

std::string fixture() {
	auto const path{std::filesystem::path{EU07_UNIT_TESTS_DATA} / "scenery" / "patch.scm"};
	std::ifstream input{path, std::ios::binary};
	REQUIRE(input.is_open());
	return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// the fixture with the line ends given, whichever the checkout gave it
std::string with_line_ends(std::string_view const Text, std::string_view const Eol) {
	std::string result;
	for (auto const character : Text) {
		if (character == '\r')
			continue;
		if (character == '\n')
			result += Eol;
		else
			result += character;
	}
	return result;
}

std::string text_of(std::string_view const Text, scene::source_span const &Span) {
	return std::string{Text.substr(static_cast<std::size_t>(Span.begin), static_cast<std::size_t>(Span.end - Span.begin))};
}

// the definition in the text which holds the piece given
std::string definition(std::string const &Text, std::string_view const Piece) {
	for (auto const &span : node_definitions(Text, {"model", "memcell", "eventlauncher"})) {
		auto const node{text_of(Text, span)};
		if (node.find(Piece) != std::string::npos)
			return node;
	}
	// the launcher ends with "end", which node_definitions() doesn't look for: taken up to its end by hand
	auto const begin{Text.find(Piece)};
	REQUIRE(begin != std::string::npos);
	auto const start{Text.rfind("node", begin)};
	auto const end{Text.find(" end", begin) + 4};
	return Text.substr(start, end - start);
}

// a new text put together as the save does it, from the old text and the text it writes
struct Composed {
	std::string text;
	EditTrail trail;

	void copy(std::string_view const Old, std::size_t const Begin, std::size_t const End) {
		text += Old.substr(Begin, End - Begin);
		trail.Copy(static_cast<std::streamoff>(Begin), End - Begin);
	}
	void write(std::string_view const Text, scene::SaveEditKind const Kind, std::size_t const Begin, std::size_t const End, scene::instance_handle const Instance = 0) {
		text += Text;
		trail.Write(Text.size(), Kind, {static_cast<std::streamoff>(Begin), static_cast<std::streamoff>(End)}, nullptr, Instance);
	}
	void add(std::string_view const Text, scene::SaveEditKind const Kind) {
		text += Text;
		trail.Write(Text.size(), Kind);
	}
	void newline(std::string_view const Eol) {
		auto const size{text.size()};
		ensure_newline(text, Eol);
		trail.Pad(text.size() - size);
	}
	void insert(std::size_t const Location, Composed const &Other) {
		text.insert(Location, Other.text);
		trail.Insert(Location, Other.trail);
	}
	std::vector<scene::SaveEdit> edits() const {
		return trail.Edits("a.scm", text);
	}
};

// the old text with the edits of the new one made to it: the new text, byte for byte
void checkEdits(std::string_view const Old, Composed const &New) {
	auto const edits{New.edits()};
	CHECK(scene::ApplyEdits(Old, edits) == New.text);
	for (auto const &edit : edits)
		CHECK(edit.file == "a.scm");
}

// the file saved with every node definition of the kinds given put through the patch of its kind with nothing to
// change, as the save does it with the nodes which weren't changed
std::string saved_unchanged(std::string const &Text) {
	std::vector<text_change> changes;
	Composed composed;
	std::size_t cursor{0};
	for (auto const &span : node_definitions(Text, {"model", "memcell"})) {
		auto node{text_of(Text, span)};
		std::string error;
		auto const patched{node.find("memcell") != std::string::npos ? patch_memcell(node, std::nullopt, "", error) : patch_model(node, model_placement{}, error)};
		CHECK(patched);
		CHECK(error.empty());
		changes.emplace_back(static_cast<std::size_t>(span.begin), static_cast<std::size_t>(span.end), node);
		composed.copy(Text, cursor, static_cast<std::size_t>(span.begin));
		composed.write(node, scene::SaveEditKind::node, static_cast<std::size_t>(span.begin), static_cast<std::size_t>(span.end));
		cursor = static_cast<std::size_t>(span.end);
	}
	composed.copy(Text, cursor, Text.size());
	auto result{Text};
	apply(result, changes);
	CHECK(composed.text == result);
	checkEdits(Text, composed);
	return result;
}

} // namespace

TEST_CASE("scenery text: a file with no node changed is saved byte for byte, with either line end") {
	for (auto const *eol : {"\n", "\r\n"}) {
		CAPTURE(eol);
		auto const text{with_line_ends(fixture(), eol)};
		CHECK(saved_unchanged(text) == text);
		std::string same{text};
		apply(same, {});
		CHECK(same == text);
	}
}

TEST_CASE("scenery text: the node definitions are found from node to their closing keyword, the commented ones left out") {
	auto const text{fixture()};
	auto const spans{node_definitions(text, {"model", "memcell"})};
	REQUIRE(spans.size() == 4);
	CHECK(text_of(text, spans[0]).starts_with("node\t-1 0 lamp_1 model"));
	CHECK(text_of(text, spans[0]).ends_with("endmodel"));
	// the keywords in any case
	CHECK(text_of(text, spans[1]).starts_with("NODE -1 0 Lamp_2"));
	CHECK(text_of(text, spans[1]).ends_with("Endmodel"));
	CHECK(text_of(text, spans[2]).find("drzewo.t3d") != std::string::npos);
	CHECK(text_of(text, spans[3]).ends_with("track_a endmemcell"));
	for (auto const &span : spans) {
		CHECK(text_of(text, span).find("commented") == std::string::npos);
	}
	// only the kinds asked for
	auto const tracks{node_definitions(text, {"track"})};
	REQUIRE(tracks.size() == 1);
	CHECK(text_of(text, tracks[0]).ends_with("endtrack"));
	// a definition over several lines keeps its line ends
	CHECK(text_of(text, tracks[0]).find('\n') != std::string::npos);
}

TEST_CASE("scenery text: a model moved has only its location written anew, with three decimals") {
	auto const original{definition(fixture(), "lamp_1")};
	std::string error;
	auto moved{original};
	model_placement placement;
	placement.location = glm::dvec3{121.0, 4.25, -310.125};
	REQUIRE(patch_model(moved, placement, error));
	auto expected{original};
	expected.replace(expected.find("120.500"), 7, "121.000");
	CHECK(moved == expected);
	// the tab after node kept
	CHECK(moved.starts_with("node\t-1"));
	// moved back where it was: the file as it was, its values having three decimals
	placement.location = glm::dvec3{120.5, 4.25, -310.125};
	REQUIRE(patch_model(moved, placement, error));
	CHECK(moved == original);
}

TEST_CASE("scenery text: the values of a moved model are written with three decimals, the spacing between them kept") {
	auto const original{definition(fixture(), "Lamp_2")};
	std::string error;
	auto moved{original};
	model_placement placement;
	placement.location = glm::dvec3{1.5, 2.0, 3.0};
	REQUIRE(patch_model(moved, placement, error));
	// the same place, written as the editor writes numbers: a node not moved is left as it is, see the first case
	CHECK(moved == "NODE -1 0 Lamp_2 Model  1.500 2.000 3.000  45 \"lampa wysoka.t3d\" #lampa.tga lights 1 0 Endmodel");
}

TEST_CASE("scenery text: a turn about the vertical axis goes into the angle, less the rotation of the file") {
	auto const original{definition(fixture(), "lamp_1")};
	std::string error;
	auto turned{original};
	model_placement placement;
	placement.angles = glm::vec3{0.f, 120.f, 0.f};
	REQUIRE(patch_model(turned, placement, error));
	CHECK(turned == "node\t-1 0 lamp_1 model 120.500 4.250 -310.125 120.000 lampa.t3d none endmodel");
	// within a file rotated by 30 degrees the 120 of the model is the 90 written: nothing changes
	auto inrotated{original};
	placement.rotation = glm::vec3{0.f, 30.f, 0.f};
	REQUIRE(patch_model(inrotated, placement, error));
	CHECK(inrotated == original);
}

TEST_CASE("scenery text: a rotation about the other axes adds the angles block, or is written into the one there") {
	std::string error;
	auto lamp{definition(fixture(), "lamp_1")};
	model_placement placement;
	placement.angles = glm::vec3{10.f, 90.f, 0.f};
	REQUIRE(patch_model(lamp, placement, error));
	CHECK(lamp == "node\t-1 0 lamp_1 model 120.500 4.250 -310.125 90.000 lampa.t3d none angles 10.000 90.000 0.000 endmodel");
	auto tree{definition(fixture(), "drzewo")};
	placement.angles = glm::vec3{1.f, 2.f, 3.f};
	REQUIRE(patch_model(tree, placement, error));
	CHECK(tree == "node -1 0 tree model 10.000 0.000 20.000 0.000 drzewo.t3d none angles 1.000 2.000 3.000 scale 2.000 2.000 2.000 endmodel");
}

TEST_CASE("scenery text: a scale of one drops the scale block, another one is written into it or added") {
	std::string error;
	model_placement unit;
	unit.scale = glm::vec3{1.f};
	auto tree{definition(fixture(), "drzewo")};
	REQUIRE(patch_model(tree, unit, error));
	CHECK(tree == "node -1 0 tree model 10.000 0.000 20.000 0.000 drzewo.t3d none angles 5.000 30.000 0.000 endmodel");
	// a model without one keeps none
	auto const original{definition(fixture(), "lamp_1")};
	auto lamp{original};
	REQUIRE(patch_model(lamp, unit, error));
	CHECK(lamp == original);
	model_placement twice;
	twice.scale = glm::vec3{2.f};
	REQUIRE(patch_model(lamp, twice, error));
	CHECK(lamp == "node\t-1 0 lamp_1 model 120.500 4.250 -310.125 90.000 lampa.t3d none scale 2.000 2.000 2.000 endmodel");
	// the same scale again: the block there is written with the same values
	REQUIRE(patch_model(lamp, twice, error));
	CHECK(lamp == "node\t-1 0 lamp_1 model 120.500 4.250 -310.125 90.000 lampa.t3d none scale 2.000 2.000 2.000 endmodel");
}

TEST_CASE("scenery text: a model renamed has only its name replaced") {
	std::string error;
	auto lamp{definition(fixture(), "Lamp_2")};
	model_placement placement;
	placement.name = "lamp_3";
	REQUIRE(patch_model(lamp, placement, error));
	CHECK(lamp == "NODE -1 0 lamp_3 Model  1.5 2 3  45 \"lampa wysoka.t3d\" #lampa.tga lights 1 0 Endmodel");
}

TEST_CASE("scenery text: a definition of another kind isn't patched as a model") {
	auto cell{definition(fixture(), "cell_1")};
	auto const original{cell};
	std::string error;
	model_placement placement;
	placement.location = glm::dvec3{0.0};
	CHECK_FALSE(patch_model(cell, placement, error));
	CHECK_FALSE(error.empty());
	CHECK(cell == original);
}

TEST_CASE("scenery text: a memory cell has its location and its track written anew, the quoted text kept") {
	auto const original{definition(fixture(), "cell_1")};
	std::string error;
	// the same track: nothing changes
	auto same{original};
	REQUIRE(patch_memcell(same, std::nullopt, "track_a", error));
	CHECK(same == original);
	auto changed{original};
	REQUIRE(patch_memcell(changed, glm::dvec3{16.0, 1.0, -2.0}, "track_c", error));
	CHECK(changed == "node -1 0 cell_1 memcell 16.000 1.000 -2.000 \"text with spaces\" 1 0 track_c endmemcell");
}

TEST_CASE("scenery text: an event launcher has its location written anew, the rest kept") {
	auto const original{definition(fixture(), "eventlauncher")};
	REQUIRE(original == "node -1 0 l1 eventlauncher 7.000 0.500 8.000 50 none 0 event_1 end");
	std::string error;
	auto same{original};
	REQUIRE(patch_launcher(same, glm::dvec3{7.0, 0.5, 8.0}, error));
	CHECK(same == original);
	auto moved{original};
	REQUIRE(patch_launcher(moved, glm::dvec3{7.25, 0.5, -8.0}, error));
	CHECK(moved == "node -1 0 l1 eventlauncher 7.250 0.500 -8.000 50 none 0 event_1 end");
}

TEST_CASE("scenery text: a node changed in a file with CRLF line ends leaves them CRLF") {
	auto const text{with_line_ends(fixture(), "\r\n")};
	auto const spans{node_definitions(text, {"model"})};
	REQUIRE(false == spans.empty());
	auto node{text_of(text, spans[0])};
	std::string error;
	model_placement placement;
	placement.location = glm::dvec3{121.0, 4.25, -310.125};
	REQUIRE(patch_model(node, placement, error));
	auto saved{text};
	apply(saved, {{static_cast<std::size_t>(spans[0].begin), static_cast<std::size_t>(spans[0].end), node}});
	auto expected{text};
	expected.replace(expected.find("120.500"), 7, "121.000");
	CHECK(saved == expected);
	CHECK(detect_eol(saved, "\n") == "\r\n");
	Composed composed;
	composed.copy(text, 0, static_cast<std::size_t>(spans[0].begin));
	composed.write(node, scene::SaveEditKind::node, static_cast<std::size_t>(spans[0].begin), static_cast<std::size_t>(spans[0].end));
	composed.copy(text, static_cast<std::size_t>(spans[0].end), text.size());
	CHECK(composed.text == expected);
	checkEdits(text, composed);
}

TEST_CASE("scenery text: the line end of a file is taken from its first line, a line end added only where one is missing") {
	CHECK(detect_eol("a\r\nb\n", "\n") == "\r\n");
	CHECK(detect_eol("a\nb\r\n", "\r\n") == "\n");
	CHECK(detect_eol("one line", "\r\n") == "\r\n");
	CHECK(detect_eol("\nb", "\r\n") == "\n");
	std::string text{"node"};
	ensure_newline(text, "\r\n");
	CHECK(text == "node\r\n");
	ensure_newline(text, "\n");
	CHECK(text == "node\r\n");
	std::string empty;
	ensure_newline(empty, "\n");
	CHECK(empty.empty());
}

TEST_CASE("scenery text: tokens split as the parser splits them, comments skipped, quoted text together") {
	std::string const text{"Node \"a b\" // c d\nE;f /* g h */ i"};
	auto const tokens{tokenize(text)};
	REQUIRE(tokens.size() == 5);
	CHECK(tokens[0].text == "node");
	// the place of a token is in the text as it is, the token itself lower case
	CHECK(text.substr(tokens[0].begin, tokens[0].end - tokens[0].begin) == "Node");
	CHECK(tokens[1].text == "\"a b\"");
	CHECK(tokens[2].text == "e");
	CHECK(tokens[3].text == "f");
	CHECK(tokens[4].text == "i");
	CHECK(tokens[4].end == text.size());
}

TEST_CASE("scenery text: numbers with three decimals, no negative zero, whatever the locale") {
	CHECK(number(1.5) == "1.500");
	CHECK(number(-1.5) == "-1.500");
	CHECK(number(-0.0001) == "0.000");
	CHECK(number(-0.0) == "0.000");
	CHECK(number(1234567.125) == "1234567.125");
	CHECK(numbers(glm::dvec3{1.0, -2.0, 0.25}) == "1.000 -2.000 0.250");
}

TEST_CASE("scenery text: changes made from the end of the text, given in any order") {
	std::string text{"abc def ghi"};
	apply(text, {{0, 3, "x"}, {8, 11, "zzzz"}, {4, 7, "yy"}});
	CHECK(text == "x yy zzzz");
}

TEST_CASE("scenery text: the edits of a moved model are its definition written in place of the old one") {
	auto const text{with_line_ends(fixture(), "\r\n")};
	auto const spans{node_definitions(text, {"model"})};
	REQUIRE(spans.size() == 3);
	auto node{text_of(text, spans[1])};
	std::string error;
	model_placement placement;
	placement.location = glm::dvec3{1.5, 2.0, 3.25};
	REQUIRE(patch_model(node, placement, error));
	Composed composed;
	composed.copy(text, 0, static_cast<std::size_t>(spans[1].begin));
	composed.write(node, scene::SaveEditKind::node, static_cast<std::size_t>(spans[1].begin), static_cast<std::size_t>(spans[1].end));
	composed.copy(text, static_cast<std::size_t>(spans[1].end), text.size());
	checkEdits(text, composed);
	auto const edits{composed.edits()};
	REQUIRE(edits.size() == 1);
	CHECK(edits[0].begin == spans[1].begin);
	CHECK(edits[0].end == spans[1].end);
	CHECK(edits[0].text == node);
	CHECK(edits[0].kind == scene::SaveEditKind::node);
}

TEST_CASE("scenery text: the edits of a //$c mark are its old line taken out and the new one put ahead of the initialization") {
	std::string const old{"// scenario\r\n//$c 1.000 2.000 3.000 0.10000 0.20000\r\nnode -1 0 a model 0 0 0 0 a.t3d none endmodel\r\nFirstInit\r\ntrainset none a 0 0\r\n"};
	// the line goes whole, its line end too
	auto const line{old.find("//$c")};
	auto const lineend{old.find('\n', line) + 1};
	Composed composed;
	composed.copy(old, 0, line);
	composed.write("", scene::SaveEditKind::mark, line, lineend);
	composed.copy(old, lineend, old.size());
	Composed added;
	added.newline("\r\n");
	added.add("//$c 4.000 5.000 6.000 0.30000 0.40000\r\n", scene::SaveEditKind::mark);
	composed.insert(composed.text.find("FirstInit"), added);
	CHECK(composed.text == "// scenario\r\nnode -1 0 a model 0 0 0 0 a.t3d none endmodel\r\n//$c 4.000 5.000 6.000 0.30000 0.40000\r\nFirstInit\r\ntrainset none a 0 0\r\n");
	checkEdits(old, composed);
	auto const edits{composed.edits()};
	REQUIRE(edits.size() == 2);
	CHECK(edits[0].begin == static_cast<std::streamoff>(line));
	CHECK(edits[0].end == static_cast<std::streamoff>(lineend));
	CHECK(edits[0].text.empty());
	CHECK(edits[0].kind == scene::SaveEditKind::mark);
	// the new line goes in where the initialization was in the old text
	CHECK(edits[1].begin == static_cast<std::streamoff>(old.find("FirstInit")));
	CHECK(edits[1].end == edits[1].begin);
	CHECK(edits[1].text == "//$c 4.000 5.000 6.000 0.30000 0.40000\r\n");
	CHECK(edits[1].kind == scene::SaveEditKind::mark);
}

TEST_CASE("scenery text: the edit of a node added is its definition at the end, with the line end the file lacked") {
	for (std::string const old : {"node -1 0 a model 0 0 0 0 a.t3d none endmodel", "node -1 0 a model 0 0 0 0 a.t3d none endmodel\n"}) {
		CAPTURE(old);
		Composed composed;
		composed.copy(old, 0, old.size());
		Composed added;
		added.newline("\n");
		added.add("node -1 0 b model 1 0 1 0 b.t3d none endmodel\n", scene::SaveEditKind::node);
		composed.newline("\n");
		composed.insert(composed.text.size(), added);
		CHECK(composed.text == "node -1 0 a model 0 0 0 0 a.t3d none endmodel\nnode -1 0 b model 1 0 1 0 b.t3d none endmodel\n");
		checkEdits(old, composed);
		auto const edits{composed.edits()};
		// the line end added goes with the definition
		REQUIRE(edits.size() == 1);
		CHECK(edits[0].begin == static_cast<std::streamoff>(old.size()));
		CHECK(edits[0].end == edits[0].begin);
		CHECK(edits[0].kind == scene::SaveEditKind::node);
		CHECK(edits[0].text.ends_with("endmodel\n"));
	}
}

TEST_CASE("scenery text: the edits of include changes are the directives and the text of a merged layer in place of its own") {
	std::string const old{"x\r\ninclude b.scm end\r\ninclude szablon.inc 1 2 3 end\r\ny\r\n"};
	auto const site{old.find("include b.scm")};
	auto const siteend{old.find(" end", site) + 4};
	auto const instance{old.find("include szablon")};
	auto const instanceend{old.find(" end", instance) + 4};
	Composed composed;
	composed.copy(old, 0, site);
	// the merged layer holds the initialization: what the save adds goes ahead of it, inside the text of that layer
	Composed merged;
	merged.text = "m\r\nFirstInit";
	merged.trail.Write(merged.text.size(), scene::SaveEditKind::include, {static_cast<std::streamoff>(site), static_cast<std::streamoff>(siteend)});
	composed.insert(composed.text.size(), merged);
	composed.copy(old, siteend, instance);
	// a template included with other parameters
	composed.write("include szablon.inc 4 5 6 end", scene::SaveEditKind::include, instance, instanceend, 3);
	composed.copy(old, instanceend, old.size());
	Composed added;
	added.add("node -1 0 b model 1 0 1 0 b.t3d none endmodel\r\n", scene::SaveEditKind::node);
	composed.insert(composed.text.find("FirstInit"), added);
	CHECK(composed.text == "x\r\nm\r\nnode -1 0 b model 1 0 1 0 b.t3d none endmodel\r\nFirstInit\r\ninclude szablon.inc 4 5 6 end\r\ny\r\n");
	checkEdits(old, composed);
	auto const edits{composed.edits()};
	REQUIRE(edits.size() == 4);
	CHECK(edits[0].begin == static_cast<std::streamoff>(site));
	CHECK(edits[0].end == static_cast<std::streamoff>(siteend));
	CHECK(edits[0].text == "m\r\n");
	CHECK(edits[0].kind == scene::SaveEditKind::include);
	CHECK(edits[1].kind == scene::SaveEditKind::node);
	CHECK(edits[2].text == "FirstInit");
	CHECK(edits[2].kind == scene::SaveEditKind::include);
	CHECK(edits[3].begin == static_cast<std::streamoff>(instance));
	CHECK(edits[3].instance == scene::instance_handle{3});
}

TEST_CASE("scenery text: the edits of the shapes taken out and of a new file") {
	std::string const old{"node -1 0 a triangles grass.mat\n0 0 0 0 0 0 0 0\nendtri\nnode -1 0 b model 0 0 0 0 a.t3d none endmodel\n"};
	auto const shapeend{old.find("endtri") + 7};
	Composed composed;
	composed.write("", scene::SaveEditKind::shape, 0, shapeend);
	composed.copy(old, shapeend, old.size());
	checkEdits(old, composed);
	auto const edits{composed.edits()};
	REQUIRE(edits.size() == 1);
	CHECK(edits[0].kind == scene::SaveEditKind::shape);
	CHECK(edits[0].end == static_cast<std::streamoff>(shapeend));
	// a file made by the save: everything is written in addition to the empty text
	Composed created;
	created.add("// scenery layer created in the editor\n", scene::SaveEditKind::addition);
	created.add("node -1 0 c model 0 0 0 0 a.t3d none endmodel\n", scene::SaveEditKind::node);
	checkEdits("", created);
	CHECK(created.edits().size() == 2);
}

TEST_CASE("scenery text: edits out of order or past the text aren't made") {
	std::string const old{"abcdef"};
	std::vector<scene::SaveEdit> edits{{"a.scm", 3, 4, "x"}, {"a.scm", 1, 2, "y"}};
	CHECK_FALSE(scene::ApplyEdits(old, edits).has_value());
	std::vector<scene::SaveEdit> past{{"a.scm", 5, 7, "x"}};
	CHECK_FALSE(scene::ApplyEdits(old, past).has_value());
	std::vector<scene::SaveEdit> inserts{{"a.scm", 1, 1, "x"}, {"a.scm", 1, 1, "y"}, {"a.scm", 1, 3, "z"}};
	CHECK(scene::ApplyEdits(old, inserts) == "axyzdef");
}
