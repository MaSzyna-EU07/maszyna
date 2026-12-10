#include "stdafx.h"
#include "doctest.h"

#include "scene/scenerytext.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

// the text of the scenery files as the editor saves them (scene/scenerytext.h, scene/scenelayerssave.cpp): the files
// are patched, not written anew. a file whose nodes weren't changed comes out byte for byte as it went in, and a node
// changed has only the values of its placement written anew, the comments, the spacing, the line ends and the case of
// the keywords around them kept. the fixture is data/scenery/patch.scm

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

// the file saved with every node definition of the kinds given put through the patch of its kind with nothing to
// change, as the save does it with the nodes which weren't changed
std::string saved_unchanged(std::string const &Text) {
	std::vector<text_change> changes;
	for (auto const &span : node_definitions(Text, {"model", "memcell"})) {
		auto node{text_of(Text, span)};
		std::string error;
		auto const patched{node.find("memcell") != std::string::npos ? patch_memcell(node, std::nullopt, "", error) : patch_model(node, model_placement{}, error)};
		CHECK(patched);
		CHECK(error.empty());
		changes.emplace_back(static_cast<std::size_t>(span.begin), static_cast<std::size_t>(span.end), node);
	}
	auto result{Text};
	apply(result, changes);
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
