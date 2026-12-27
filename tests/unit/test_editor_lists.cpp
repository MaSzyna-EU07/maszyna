// characterisation of the lists the user makes in the editor and the files they're kept in: the presets of the properties of tracks
// (editor/editorTrackPresets.hpp) and the sets of models (editor/editorModelSets.hpp)

#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"

#include "editor/editorModelSets.hpp"
#include "editor/editorTrackPresets.hpp"

#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

void set_variable(char const *Name, std::optional<std::string> const &Value) {
#ifdef _WIN32
	_putenv_s(Name, Value.value_or("").c_str());
#else
	if (Value)
		setenv(Name, Value->c_str(), 1);
	else
		unsetenv(Name);
#endif
}

// the folder of the settings of the user moved into a folder of the test, so the lists of the user stay as they are
class ConfigFolder {
  public:
	ConfigFolder() {
		for (std::size_t idx = 0; idx < names.size(); ++idx) {
			if (auto const *value{std::getenv(names[idx])}; value != nullptr)
				m_before[idx] = value;
			set_variable(names[idx], m_folder.root().string());
		}
	}
	~ConfigFolder() {
		for (std::size_t idx = 0; idx < names.size(); ++idx)
			set_variable(names[idx], m_before[idx]);
	}
	ConfigFolder(ConfigFolder const &) = delete;
	ConfigFolder &operator=(ConfigFolder const &) = delete;

	void write(std::string const &Name, std::string const &Text) const { m_folder.write(path(Name), Text); }
	std::string read(std::string const &Name) const {
		std::ifstream file{path(Name), std::ios::binary};
		return {std::istreambuf_iterator<char>{file}, {}};
	}

  private:
#if defined(_WIN32)
	static constexpr std::array names{"APPDATA"};
	std::filesystem::path path(std::string const &Name) const { return m_folder.root() / "MaSzyna" / Name; }
#elif defined(__APPLE__)
	static constexpr std::array names{"HOME"};
	std::filesystem::path path(std::string const &Name) const { return m_folder.root() / "Library" / "Application Support" / "MaSzyna" / Name; }
#else
	static constexpr std::array names{"XDG_CONFIG_HOME", "HOME"};
	std::filesystem::path path(std::string const &Name) const { return m_folder.root() / "MaSzyna" / Name; }
#endif
	test::scratch_folder m_folder{"editor_lists"};
	std::array<std::optional<std::string>, names.size()> m_before;
};

std::string const presets_file{"eu07_editor_track_presets.txt"};
std::string const sets_file{"eu07_editor_sets.txt"};

using texts = std::vector<std::string>;
using values = std::vector<std::pair<std::string, std::string>>;

template <typename List_> texts names_of(List_ const &List) {
	texts names;
	for (auto const &entry : List)
		names.push_back(entry.name);
	return names;
}

} // namespace

TEST_CASE("track presets: every change is saved, in a file which reads back the same") {
	ConfigFolder const config;
	editorTrackPresets presets;
	CHECK_FALSE(presets.load()); // no file yet
	auto const main{presets.create("Main line", "track 1", {{"rail", "rail_60e1"}, {"ballast", "a  b"}, {"empty", ""}}, {"rails", "bed"})};
	CHECK(config.read(presets_file) == "// MaSzyna editor: user-defined presets of the track properties\n"
	                                   "\npreset Main line\nfrom track 1\ngroups rails bed\nvalue rail rail_60e1\nvalue ballast a  b\nvalue empty \nendpreset\n");
	auto const side{presets.create("Siding", "", {}, {})};
	CHECK(main != side);

	editorTrackPresets read;
	REQUIRE(read.load());
	REQUIRE(names_of(read.presets()) == texts{"Main line", "Siding"});
	CHECK(read.presets()[0].from == "track 1");
	CHECK(read.presets()[0].groups == texts{"rails", "bed"});
	CHECK(read.presets()[0].values == values{{"rail", "rail_60e1"}, {"ballast", "a  b"}, {"empty", ""}});
	CHECK(read.presets()[1].from.empty());
	CHECK(read.presets()[1].groups.empty());
	CHECK(read.presets()[1].values.empty());

	presets.update(side, "track\n2", {{"rail", "49e1"}});
	presets.set_groups(side, {"rails"});
	presets.rename(side, "Old siding");
	presets.remove(main);
	REQUIRE(read.load());
	REQUIRE(names_of(read.presets()) == texts{"Old siding"});
	CHECK(read.presets()[0].from == "track 2"); // one line for each value of the file
	CHECK(read.presets()[0].groups == texts{"rails"});
	CHECK(read.presets()[0].values == values{{"rail", "49e1"}});
}

TEST_CASE("track presets: found by their number, which stays with a new name; one which isn't there changes nothing") {
	ConfigFolder const config;
	editorTrackPresets presets;
	auto const first{presets.create("A", "", {}, {})};
	auto const second{presets.create("B", "", {}, {})};
	presets.rename(first, "C");
	REQUIRE(presets.find(first) != nullptr);
	CHECK(presets.find(first)->name == "C");
	presets.remove(first);
	CHECK(presets.find(first) == nullptr);
	auto const third{presets.create("D", "", {}, {})};
	CHECK(third != first); // no number is given again
	CHECK(third != second);

	config.write(presets_file, "untouched");
	presets.remove(first);
	presets.rename(first, "X");
	presets.update(first, "x", {});
	presets.set_groups(first, {"x"});
	presets.rename(second, " B "); // the name it has
	presets.set_groups(second, {});
	CHECK(config.read(presets_file) == "untouched");
	CHECK(names_of(presets.presets()) == texts{"B", "D"});
}

TEST_CASE("track presets: no two of one name, the spaces around a name are left out") {
	ConfigFolder const config;
	editorTrackPresets presets;
	for (auto const *name : {"Main", " Main\t", "Main", "", "\r\n"})
		presets.create(name, "", {}, {});
	CHECK(names_of(presets.presets()) == texts{"Main", "Main 2", "Main 3", "New preset", "New preset 2"});
	auto const id{presets.presets()[1].id};
	CHECK(presets.unique_name("Main 2", id) == "Main 2");
	CHECK(presets.unique_name("Main 2") == "Main 2 2");
	presets.rename(id, "Main 3");
	CHECK(presets.presets()[1].name == "Main 3 2");
}

TEST_CASE("track presets: a file written by hand") {
	ConfigFolder const config;
	config.write(presets_file, "value lost before_any\n"
	                           "// a comment\r\n"
	                           "\tpreset  First one \r\n"
	                           "groups a b\r\n"
	                           "groups c\r\n"
	                           "value  rail   a b  c \r\n"
	                           "value alone\r\n"
	                           "value\r\n"
	                           "presets isn't a word of the file\r\n"
	                           "preset First one\r\n" // the end of the one before it left out
	                           "from track 5\r\n"
	                           "endpreset\r\n"
	                           "from lost\r\n"
	                           "preset\r\n");
	editorTrackPresets presets;
	REQUIRE(presets.load());
	REQUIRE(names_of(presets.presets()) == texts{"First one", "First one 2", "New preset"});
	auto const &first{presets.presets()[0]};
	CHECK(first.groups == texts{"c"}); // the last line of them
	CHECK(first.values == values{{"rail", "a b  c"}, {"alone", ""}});
	CHECK(presets.presets()[1].from == "track 5");

	auto const id{first.id};
	REQUIRE(presets.load());
	CHECK(presets.presets().size() == 3); // read anew, not added
	CHECK(presets.find(id) == nullptr);
}

TEST_CASE("model sets: every change is saved, a template in one line of the file") {
	ConfigFolder const config;
	editorModelSets sets;
	CHECK_FALSE(sets.load());
	std::string const oak{"node 500 0 none model 0 0 0 0 trees/oak.t3d trees/oak_a endmodel"};
	std::string const bush{"node 200 0 none model 0 0 0 0 trees\\bush.t3d none endmodel"};
	auto const trees{sets.create("Trees", {oak, " \n", "node 500 0 none model\n0 0 0 0\ttrees/ash.t3d none endmodel\n"})};
	CHECK(config.read(sets_file) == "// MaSzyna editor: user-defined model sets\n"
	                                "\nset Trees\n"
	                                    + oak + "\nnode 500 0 none model 0 0 0 0 trees/ash.t3d none endmodel\nendset\n");
	auto const bushes{sets.create("Bushes")};
	sets.add(bushes, {bush, ""});
	sets.erase(trees, 0);

	editorModelSets read;
	REQUIRE(read.load());
	REQUIRE(names_of(read.sets()) == texts{"Trees", "Bushes"});
	CHECK(read.sets()[0].labels == texts{"trees/ash"});
	CHECK(read.sets()[1].templates == texts{bush});
	CHECK(read.sets()[1].labels == texts{"trees/bush"});

	sets.clear(bushes);
	sets.rename(bushes, "Shrubs");
	sets.remove(trees);
	REQUIRE(read.load());
	REQUIRE(names_of(read.sets()) == texts{"Shrubs"});
	CHECK(read.sets()[0].templates.empty());
}

TEST_CASE("model sets: what changes nothing isn't saved") {
	ConfigFolder const config;
	editorModelSets sets;
	auto const kept{sets.create("Kept", {"node 1 0 none model 0 0 0 0 a.t3d none endmodel"})};
	auto const empty{sets.create("Empty")};
	auto const gone{sets.create("Gone")};
	sets.remove(gone);
	CHECK(sets.find(gone) == nullptr);

	config.write(sets_file, "untouched");
	sets.remove(gone);
	sets.rename(gone, "X");
	sets.add(gone, {"node"});
	sets.erase(gone, 0);
	sets.clear(gone);
	sets.rename(kept, "Kept");
	sets.erase(kept, 1); // past the last one
	sets.add(kept, {"", " \r\n"});
	sets.clear(empty);
	CHECK(config.read(sets_file) == "untouched");
	REQUIRE(sets.find(kept) != nullptr);
	CHECK(sets.find(kept)->templates.size() == 1);
}

TEST_CASE("model sets: a file written by hand, names made different") {
	ConfigFolder const config;
	config.write(sets_file, "node lost before any\n"
	                        "set Trees\r\n"
	                        "// a comment\r\n"
	                        "  node 1 0 none model 0 0 0 0 a.t3d b endmodel\r\n"
	                        "settle isn't a header, so it's taken for a template\r\n"
	                        "set Trees\r\n" // the end of the one before it left out
	                        "endset\r\n"
	                        "node lost between\r\n"
	                        "set\r\n");
	editorModelSets sets;
	REQUIRE(sets.load());
	REQUIRE(names_of(sets.sets()) == texts{"Trees", "Trees 2", "New set"});
	CHECK(sets.sets()[0].templates == texts{"node 1 0 none model 0 0 0 0 a.t3d b endmodel", "settle isn't a header, so it's taken for a template"});
	CHECK(sets.sets()[0].labels[0] == "a (b)");
	CHECK(sets.sets()[1].templates.empty());
}

TEST_CASE("model sets: a template is shown by its model and texture") {
	CHECK(editorModelSets::label("node -1 0 none model 1 2 3 90 trees\\oak.t3d trees\\oak_a endmodel") == "trees/oak (trees/oak_a)");
	CHECK(editorModelSets::label("node -1 0 none model 1 2 3 90 oak.e3d none endmodel") == "oak");
	CHECK(editorModelSets::label("node -1 0 none model 1 2 3 90 oak") == "oak");
	CHECK(editorModelSets::label("").empty());
}
