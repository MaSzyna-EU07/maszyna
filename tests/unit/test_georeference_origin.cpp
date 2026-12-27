// characterisation of where a scenery lies on the map (georeference::scenery_origin()): the //$g line of its files, by which the
// editor lays the orthophoto and the live weather finds its place. every scenery has a name of its own, as its answer is kept

#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"

#include "environment/georeference.h"
#include "utilities/Globals.h"

#include <optional>
#include <string>
#include <string_view>

namespace {

// the scenery folder of a test in place of the one of the game
class SceneryFolder {
  public:
	SceneryFolder() { Global.asCurrentSceneryPath = m_folder.path(); }
	~SceneryFolder() {
		Global.asCurrentSceneryPath = m_path;
		Global.SceneryFile = m_file;
	}
	SceneryFolder(SceneryFolder const &) = delete;
	SceneryFolder &operator=(SceneryFolder const &) = delete;

	void write(std::string const &Name, std::string const &Text) const { m_folder.write(Name, Text); }
	std::optional<glm::dvec2> origin(std::string_view const Name) const {
		Global.SceneryFile = Name;
		return georeference::scenery_origin();
	}

  private:
	std::string m_path{Global.asCurrentSceneryPath};
	std::string m_file{Global.SceneryFile};
	test::scratch_folder m_folder{"scenery_origin"};
};

std::string lines(int const Count) {
	std::string text;
	for (int line = 0; line < Count; ++line)
		text += "// a line\n";
	return text;
}

} // namespace

TEST_CASE("scenery origin: the line of the scenery file, north then east, in metres or kilometres") {
	SceneryFolder const folder;
	folder.write("eu07test_metres.scn", "//$n A title\n//$g PUWG1992 488123.5 320456.25\n");
	CHECK(folder.origin("eu07test_metres.scn") == glm::dvec2{320'456.25, 488'123.5});
	folder.write("eu07test_kilometres.scn", "//$g PUWG1992 488 320\n//$g PUWG1992 500 500\n");
	CHECK(folder.origin("eu07test_kilometres.scn") == glm::dvec2{320'000.0, 488'000.0}); // the first of two
}

TEST_CASE("scenery origin: none for a scenery without the line, of another system, or out of Poland") {
	SceneryFolder const folder;
	folder.write("eu07test_none.scn", "node -1 0 none model\n");
	CHECK_FALSE(folder.origin("eu07test_none.scn").has_value());
	folder.write("eu07test_grid.scn", "//$g EU07-424 514 441\n");
	CHECK_FALSE(folder.origin("eu07test_grid.scn").has_value());
	folder.write("eu07test_far.scn", "//$g PUWG1992 1900000 500000\n");
	CHECK_FALSE(folder.origin("eu07test_far.scn").has_value());
	CHECK_FALSE(folder.origin("eu07test_not_there.scn").has_value());
}

TEST_CASE("scenery origin: the files the scenery includes are looked into in their order, not those they include") {
	SceneryFolder const folder;
	folder.write("eu07test_includes.scn", "include eu07test\\Plain.scm end\n\tINCLUDE eu07test/MARKED.scm end\ninclude eu07test/other.scm end\n");
	folder.write("eu07test/plain.scm", "include eu07test/deep.scm end\n");
	folder.write("eu07test/deep.scm", "//$g PUWG1992 600 600\n");
	folder.write("eu07test/marked.scm", "//$g PUWG1992 488 320\n");
	folder.write("eu07test/other.scm", "//$g PUWG1992 500 500\n");
	CHECK(folder.origin("eu07test_includes.scn") == glm::dvec2{320'000.0, 488'000.0});

	folder.write("eu07test_deep.scn", "include eu07test/plain.scm end\n");
	CHECK_FALSE(folder.origin("eu07test_deep.scn").has_value());
}

TEST_CASE("scenery origin: looked for in the first 200 lines of a file") {
	SceneryFolder const folder;
	folder.write("eu07test_line200.scn", lines(199) + "//$g PUWG1992 488 320\n");
	CHECK(folder.origin("eu07test_line200.scn").has_value());
	folder.write("eu07test_line201.scn", lines(200) + "//$g PUWG1992 488 320\n");
	CHECK_FALSE(folder.origin("eu07test_line201.scn").has_value());
}

TEST_CASE("scenery origin: the files are read once for a scenery") {
	SceneryFolder const folder;
	folder.write("eu07test_once.scn", "//$g PUWG1992 488 320\n");
	auto const first{folder.origin("eu07test_once.scn")};
	REQUIRE(first.has_value());
	folder.write("eu07test_once.scn", "//$g PUWG1992 500 500\n");
	CHECK(folder.origin("eu07test_once.scn") == first);
	// another scenery in between has them read again
	CHECK_FALSE(folder.origin("eu07test_missing.scn").has_value());
	CHECK(folder.origin("eu07test_once.scn") == glm::dvec2{500'000.0, 500'000.0});
}
