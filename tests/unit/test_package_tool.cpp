#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <cstdint>
#include <sstream>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "imgui/imgui.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packagedocument.h"
#include "tools/package/packagegui.h"
#include "world/RailProfileFile.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcepatch.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"

// eu07-package (tools/package): the files of the source of the world format shown, unpacked to the text form and packed back to the
// same bytes, their runs edited and saved through the game's writer with the untouched files left as they were, and the edits that
// would break a package refused; the window drawn over each kind of file without a screen

namespace {

namespace fs = std::filesystem;

constexpr std::uint64_t logicRegion{0x0123456789abcdefULL};
constexpr std::uint64_t tile{0x0fedcba987654321ULL};

// a folder of the case in the scratch folder of the tests, removed when the case ends
struct Scratch {
	fs::path path;
	explicit Scratch(std::string const &name) : path(test::scratch_path("package_tool_" + name)) {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	Scratch(Scratch const &) = delete;
	Scratch &operator=(Scratch const &) = delete;
	~Scratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
};

// a package with runs in the logic of the whole package, of a region and of a tile of the surroundings, one of them in Windows-1250
world_source::package samplePackage(bool const moved) {
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\r\n";
	package.runs.emplace_back(0, "// the map\nnode -1 0 a dynamic none\n", false, "scenery/sample/map.scm");
	package.runs.emplace_back(logicRegion, "node 1000 0 track1 track normal 100 1.435 0.2 20 10 0 1.5 vis\nendtrack\n", false, "scenery/sample/map.scm");
	package.runs.emplace_back(tile, "node 900 0 tree model 10 0 20 0 tree.t3d none\n", true, "scenery/sample/map.scm");
	package.runs.emplace_back(logicRegion, "// \xb3\xf3\x64\x9f (Windows-1250)\nnode 1000 0 track2 track normal 100\nendtrack\n", false, "scenery/sample/other.scm");
	package.runs.emplace_back(0, "rotate 0 0 0\n", false, "");
	package.files = {"scenery/sample/map.scm", "scenery/sample/other.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}, {200, 0x1d000001, 0x2222}};
	package.source = 0x0102030405060708ULL;
	package.rotation = {0.f, 90.f, 0.f};
	if (moved) {
		package.origin = std::array{1.5, -2.25, 3.0};
		package.scale = std::array{1.f, 2.f, 0.5f};
	}
	package.key = 0xabcdefULL;
	package.binary = true;
	return package;
}

fs::path writePackage(fs::path const &folder, bool const moved) {
	auto const path{folder / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), samplePackage(moved)).empty());
	return path;
}

std::string bytesOf(fs::path const &file) {
	std::ifstream stream{file, std::ios_base::binary};
	return {std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
}

// the files of the folder, by their paths in it, with their bytes
std::map<std::string, std::string, std::less<>> filesOf(fs::path const &folder) {
	std::map<std::string, std::string, std::less<>> files;
	for (auto const &entry : fs::recursive_directory_iterator{folder}) {
		if (entry.is_regular_file())
			files.try_emplace(entry.path().lexically_relative(folder).generic_string(), bytesOf(entry.path()));
	}
	return files;
}

std::size_t nodeOf(package_tool::Document const &document, package_tool::NodeType const type, std::size_t const index) {
	auto const &nodes{document.Nodes()};
	auto const found{std::ranges::find_if(nodes, [type, index](package_tool::Node const &node) { return node.type == type && node.index == index; })};
	REQUIRE(found != nodes.end());
	return static_cast<std::size_t>(found - nodes.begin());
}

fs::path storedFile(fs::path const &folder) {
	auto const path{folder / "files" / "tr" / "siec_3kv.inc.eu07"};
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(path.string(), "tr/sie\xe6_3kv.inc", "// a template\r\nnode -1 0 (p1) traction none\r\n", counts).empty());
	return path;
}

fs::path indexFile(fs::path const &folder) {
	scenario_index::Index index;
	index.scenario = "sample.scn";
	index.held = {"sample/map.scm"};
	index.marks.emplace_back(1, "n Sample");
	auto const path{folder / "sample.scenario.eu07"};
	REQUIRE(scenario_index::Write(path, index).empty());
	return path;
}

} // namespace

TEST_CASE("a package unpacked to the text form and packed again has the same bytes") {
	for (auto const moved : {false, true}) {
		CAPTURE(moved);
		Scratch scratch{std::format("roundtrip{}", moved)};
		auto const binary{writePackage(scratch.path, moved)};
		auto const text{scratch.path / "text"};
		auto const back{scratch.path / "back"};
		REQUIRE(package_tool::UnpackPackage(binary, text) == "");
		// the text form, readable: the package file as lines, the runs with their marks
		CHECK(bytesOf(text / "package.eu07").starts_with("// the source of a map"));
		CHECK(bytesOf(text / "package.eu07").find(moved ? "version 4" : "version 3") != std::string::npos);
		// with "\n" (the writer's since 22.12.2026), whatever the scenario had
		CHECK(bytesOf(text / "stands_for.scm") == "include sample/map.scm end\n");
		CHECK(bytesOf(text / world_source::region_file_name(logicRegion)).starts_with("//$x 1 scenery/sample/map.scm\n"));
		CHECK(fs::exists(text / world_source::surroundings_file_name(tile)));
		REQUIRE(package_tool::PackPackage(text, back) == "");
		CHECK(filesOf(back) == filesOf(binary));
		// the same form twice is refused, not copied
		CHECK(package_tool::PackPackage(binary, scratch.path / "again").find("binary form already") != std::string::npos);
		// a folder which isn't empty only by force, copied first
		CHECK(package_tool::UnpackPackage(binary, back).find("isn't empty") != std::string::npos);
		CHECK(filesOf(back) == filesOf(binary));
		REQUIRE(package_tool::UnpackPackage(binary, back, true) == "");
		auto saved{back};
		saved += ".previous";
		auto expected{filesOf(binary)};
		auto packageFile{expected.extract("package.eu07")};
		packageFile.key() = "package.eu07.bak";
		expected.insert(std::move(packageFile));
		CHECK(filesOf(saved) == expected);
		CHECK(filesOf(back) == filesOf(text));
	}
}

TEST_CASE("a package written before 22.12.2026, with a key and the line ends of its scenario, is packed and edited") {
	Scratch scratch{"older"};
	auto const binary{writePackage(scratch.path, false)};
	auto const text{scratch.path / "text"};
	REQUIRE(package_tool::UnpackPackage(binary, text) == "");
	// as the writer wrote it then: the key of the run in the package file, the text it stands for with the scenario's "\r\n"
	auto lines{bytesOf(text / "package.eu07")};
	lines.insert(lines.find("file "), "key 0000000000abcdef\n");
	std::ofstream{text / "package.eu07", std::ios_base::binary | std::ios_base::trunc} << lines;
	std::ofstream{text / "stands_for.scm", std::ios_base::binary | std::ios_base::trunc} << "include sample/map.scm end\r\n";
	package_tool::Document document;
	REQUIRE(document.Open(text / "package.eu07") == "");
	CHECK(document.Describe().find("key: 0000000000abcdef") != std::string::npos);
	CHECK(document.ReadOnly() == "");
	REQUIRE(package_tool::PackPackage(text, scratch.path / "packed") == "");
	REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event b multiple 0 none a endevent\n") == "");
	REQUIRE(document.Save() == "");
	CHECK(bytesOf(text / "package.eu07").find("key ") == std::string::npos);
}

TEST_CASE("a package whose run holds the mark of the runs isn't unpacked into a text form that would read otherwise") {
	Scratch scratch{"marked"};
	auto package{samplePackage(false)};
	package.runs[1].text = "node 1 0 a\n//$x 7\nendtrack\n";
	auto const folder{scratch.path / "marked.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(folder.string(), package).empty());
	CHECK(package_tool::UnpackPackage(folder, scratch.path / "text").find("//$x") != std::string::npos);
}

TEST_CASE("each kind of file of the source opens with what it holds") {
	Scratch scratch{"kinds"};
	auto const folder{writePackage(scratch.path, false)};
	package_tool::Document document;

	REQUIRE(document.Open(folder / "package.eu07") == "");
	CHECK(document.Kind() == package_tool::FileKind::package);
	CHECK(document.ReadOnly() == "");
	CHECK(document.Describe().find("binary header: magic EU07, kind ESPK, version 5") != std::string::npos);
	CHECK(document.Describe().find("runs: 5") != std::string::npos);
	// the writer keeps no key in the package file, and writes the text it stands for with "\n"
	CHECK(document.Describe().find("key: none") != std::string::npos);
	CHECK(document.Cat().ends_with("// the text the package stands for:\ninclude sample/map.scm end\n"));
	CHECK(document.Regions().size() == 3);
	// the run of Windows-1250 shown in UTF-8
	auto const windows{nodeOf(document, package_tool::NodeType::run, 3)};
	CHECK(document.NodeIsCp1250(document.Nodes()[windows]));
	CHECK(document.NodeText(document.Nodes()[windows]).starts_with("// \xc5\x82\xc3\xb3\x64\xc5\xba"));

	// a region file opens its package, with itself selected
	fs::path const regionName{world_source::region_file_name(logicRegion, true)};
	REQUIRE(document.Open(folder / regionName) == "");
	CHECK(document.Kind() == package_tool::FileKind::package);
	CHECK(document.Nodes()[document.FirstNode()].type == package_tool::NodeType::regionFile);
	CHECK(document.NodeBytes(document.Nodes()[document.FirstNode()]).starts_with("//$x 1 scenery/sample/map.scm\nnode 1000 0 track1"));
	// and the command line shows that file, not the package file
	CHECK(document.Cat().starts_with("//$x 1 scenery/sample/map.scm\nnode 1000 0 track1"));
	CHECK(document.Describe().find("kind: region file of the package") != std::string::npos);
	CHECK(document.Describe().find("kind: package file") == std::string::npos);

	// and away from its package it opens alone, read only
	fs::copy_file(folder / regionName, scratch.path / "alone.eu07");
	REQUIRE(document.Open(scratch.path / "alone.eu07") == "");
	CHECK(document.Kind() == package_tool::FileKind::region);
	CHECK(document.ReadOnly() != "");
	CHECK(document.Cat().starts_with("//$x 1 scenery/sample/map.scm\nnode 1000 0 track1"));
	CHECK(document.Cat().find("//$x 3 scenery/sample/other.scm\n") != std::string::npos);

	REQUIRE(document.Open(storedFile(scratch.path)) == "");
	CHECK(document.Kind() == package_tool::FileKind::stored);
	CHECK(document.ReadOnly() == "");
	CHECK(document.Cat() == "// a template\r\nnode -1 0 (p1) traction none\r\n");
	CHECK(document.Describe().find("name: tr/sie\xc4\x87_3kv.inc") != std::string::npos);

	REQUIRE(document.Open(indexFile(scratch.path)) == "");
	CHECK(document.Kind() == package_tool::FileKind::scenarioIndex);
	CHECK(document.ReadOnly() == "");
	CHECK(document.Cat().find("held\tsample/map.scm\n") != std::string::npos);
	// an index of the old text form, with the statements and the texts a starter reads, can be edited: a save leaves them out
	{
		scenario_index::Index index;
		index.scenario = "sample.scn";
		index.held = {"sample/map.scm"};
		auto const text{scenario_index::Text(index)};
		auto const held{text.find("held\t")};
		auto const old{text.substr(0, held) + "statement\t3\ttime 8:05 0:00 0:00 endtime\n" + text.substr(held) + "text\tv.scm\t9\nab\ncd\nef\n"};
		std::ofstream{scratch.path / "old.scenario.eu07", std::ios_base::binary | std::ios_base::trunc} << old;
		REQUIRE(document.Open(scratch.path / "old.scenario.eu07") == "");
		CHECK(document.Kind() == package_tool::FileKind::scenarioIndex);
		CHECK(document.ReadOnly() == "");
	}

	REQUIRE(package_tool::UnpackPackage(folder, scratch.path / "text") == "");
	REQUIRE(document.Open(scratch.path / "text" / "package.eu07") == "");
	CHECK(document.Kind() == package_tool::FileKind::package);
	CHECK(document.Describe().find("form: text (version 3)") != std::string::npos);
	CHECK(document.ReadOnly() == "");

	// a file of the binary form of another kind
	world_source_binary::FieldWriter fields;
	fields.U32(7);
	auto const other{world_source_binary::Pack(world_cache::four_cc('E', 'S', 'X', 'X'), {fields.Bytes()})};
	std::ofstream{scratch.path / "other.eu07", std::ios_base::binary} << other;
	REQUIRE(document.Open(scratch.path / "other.eu07") == "");
	CHECK(document.Kind() == package_tool::FileKind::otherBinary);
	CHECK(document.Describe().find("kind ESXX") != std::string::npos);
}

TEST_CASE("a package of a newer version is shown read only") {
	Scratch scratch{"newer"};
	auto const folder{writePackage(scratch.path, false)};
	auto bytes{bytesOf(folder / "package.eu07")};
	bytes[8] = static_cast<char>(world_source_binary::model_version + 1);
	std::ofstream{folder / "package.eu07", std::ios_base::binary | std::ios_base::trunc} << bytes;
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	CHECK(document.ReadOnly().find(std::format("of the version {}, newer than this build reads ({})", world_source_binary::model_version + 1, world_source_binary::version)) != std::string::npos);
	CHECK(document.Describe().find(std::format("binary header: magic EU07, kind ESPK, version {}", world_source_binary::model_version + 1)) != std::string::npos);
	CHECK(document.Edit(document.Nodes()[0], "x") != "");
}

TEST_CASE("a package with instance records of prefabs shows the records as their directives, saves them as records, and a definition is shown") {
	Scratch scratch{"prefabs"};
	std::string const pole{"node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n"};
	auto const maker{[](std::string const &file) -> std::optional<std::uint64_t> {
		world_source_prefab::Definition definition;
		if (file != "tpl/pole.inc" || false == world_source_prefab::MakeDefinition("node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n", nullptr, definition).empty())
			return std::nullopt;
		return world_source_prefab::Name(definition);
	}};
	auto package{samplePackage(false)};
	std::string const directive{"//$o a pole\ninclude tpl/pole.inc Pole_1 12.5 endmodel end\n"};
	package.runs[1].text += directive;
	auto const folder{scratch.path / "map.0a0b0c0d.eu07"};
	world_source_prefab::MakeDefinitions(maker);
	auto const written{world_source::write(folder.string(), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(written.empty());
	auto const regionFile{folder / world_source::region_file_name(logicRegion, true)};
	REQUIRE(bytesOf(regionFile)[8] == static_cast<char>(world_source_binary::prefab_record_version));

	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	// edited: the definitions the records read named make them again, so the edited region keeps its instance records in the newest version
	CHECK(document.ReadOnly() == "");
	CHECK(document.Describe().find("form: binary (version 8)") != std::string::npos);
	CHECK(std::ranges::any_of(document.Nodes(), [&document, &directive](package_tool::Node const &node) {
		return node.type == package_tool::NodeType::run && document.NodeBytes(node).ends_with(directive);
	}));
	auto const run{std::ranges::find_if(document.Nodes(), [&document, &directive](package_tool::Node const &node) {
		return node.type == package_tool::NodeType::run && document.NodeBytes(node).ends_with(directive);
	})};
	REQUIRE(run != document.Nodes().end());
	// the bytes of the typed instance record, the kind of its piece ahead
	auto const instanceBytes{[&regionFile]() {
		world_source::StoredRegion region;
		REQUIRE(world_source::ReadStoredRegion(bytesOf(regionFile), region) == "");
		std::string bytes;
		for (auto const &stored : region.runs) {
			for (auto const &piece : stored.pieces) {
				if (piece.piece.instance.has_value())
					bytes += region.fields.substr(piece.begin, piece.end - piece.begin);
			}
		}
		return bytes;
	}};
	auto const instanceBefore{instanceBytes()};
	REQUIRE(false == instanceBefore.empty());
	CHECK(instanceBefore.front() == static_cast<char>(world_source_prefab::typed_instance_piece));
	REQUIRE(document.Edit(*run, "// edited\n" + document.NodeText(*run)) == "");
	REQUIRE(document.Save() == "");
	CHECK(instanceBytes() == instanceBefore);
	CHECK(bytesOf(regionFile)[8] == static_cast<char>(world_source_binary::NewestVersion(world_source_binary::region_type)));
	CHECK(document.Count().instances == 1);
	CHECK(world_source_prefab::Maker() == nullptr);
	// the edits and the saves of the open package name its own definitions, whatever was read since: a stored file which can't be
	// read, and one naming another definition of the same template
	auto const definitionNamed{[&regionFile]() -> std::optional<std::uint64_t> {
		world_source::StoredRegion region;
		if (false == world_source::ReadStoredRegion(bytesOf(regionFile), region).empty())
			return std::nullopt;
		for (auto const &stored : region.runs) {
			for (auto const &piece : stored.pieces) {
				if (piece.piece.instance.has_value())
					return piece.piece.instance->definition;
			}
		}
		return std::nullopt;
	}};
	auto const editAndSave{[&document, &directive](std::string const &comment) {
		auto const edited{std::ranges::find_if(document.Nodes(), [&document, &directive](package_tool::Node const &node) {
			return node.type == package_tool::NodeType::run && document.NodeBytes(node).ends_with(directive);
		})};
		REQUIRE(edited != document.Nodes().end());
		REQUIRE(document.Edit(*edited, comment + document.NodeText(*edited)) == "");
		REQUIRE(document.Save() == "");
	}};
	REQUIRE(definitionNamed() == maker("tpl/pole.inc"));
	auto const broken{scratch.path / "broken.scm.eu07"};
	std::ofstream{broken, std::ios_base::binary} << world_source_binary::Pack(world_source_binary::file_type, {"not a stored file"});
	package_tool::Document failed;
	REQUIRE(failed.Open(broken) == "");
	REQUIRE(failed.Problem().find("the stored file can't be read") != std::string::npos);
	editAndSave("// after a file which can't be read\n");
	CHECK(definitionNamed() == maker("tpl/pole.inc"));
	CHECK(document.Count().instances == 1);
	auto const otherMaker{[](std::string const &) -> std::optional<std::uint64_t> { return 0x1234; }};
	auto const foreign{scratch.path / "foreign.scm.eu07"};
	world_source::write_counts counts;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(otherMaker);
	auto const foreignWritten{world_source::StoreFile(foreign.string(), "foreign.scm", "include tpl/pole.inc P1 5 7 end\n", counts, world_source::StoredRecords::made)};
	world_source_prefab::MakeDefinitions(nullptr);
	REQUIRE(foreignWritten.empty());
	package_tool::Document read;
	REQUIRE(read.Open(foreign) == "");
	REQUIRE(world_source_prefab::Noted("tpl/pole.inc") == 0x1234);
	editAndSave("// after a file naming another definition\n");
	CHECK(definitionNamed() == maker("tpl/pole.inc"));
	CHECK(document.Count().instances == 1);
	// noted beside its own, as by a thread reading other packages: an include of a template this package doesn't name takes none of them
	world_source_prefab::Note("tpl/other.inc", 0x1234);
	editAndSave("include tpl/other.inc o end\n");
	CHECK(definitionNamed() == maker("tpl/pole.inc"));
	CHECK(document.Count().instances == 1);
	package_tool::Document alone;
	REQUIRE(alone.Open(regionFile) == "");
	CHECK(alone.Cat().find(directive) != std::string::npos);
	// unpacked, the directive is text; packed again, the package is of version 5, as a load without the definitions writes it
	REQUIRE(package_tool::UnpackPackage(folder, scratch.path / "text") == "");
	CHECK(bytesOf(scratch.path / "text" / world_source::region_file_name(logicRegion, false)).find(directive) != std::string::npos);
	REQUIRE(package_tool::PackPackage(scratch.path / "text", scratch.path / "packed") == "");
	CHECK(bytesOf(scratch.path / "packed" / "package.eu07")[8] == static_cast<char>(world_source_binary::first_version));

	// a definition in the store of the prefabs: its template and what it is made of, read only; under another name it isn't read
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(pole, nullptr, definition).empty());
	auto const name{world_source_prefab::Name(definition)};
	fs::create_directories(scratch.path / "prefabs");
	auto const stored{scratch.path / "prefabs" / std::format("{:016x}.eu07", name)};
	std::ofstream{stored, std::ios_base::binary} << world_source_prefab::Pack(definition);
	package_tool::Document prefab;
	REQUIRE(prefab.Open(stored) == "");
	CHECK(prefab.Kind() == package_tool::FileKind::prefab);
	CHECK(prefab.Cat() == pole);
	CHECK(prefab.Describe().find("parameters: 3, in 3 places") != std::string::npos);
	CHECK(prefab.Edit(prefab.Nodes().back(), "x") != "");
	auto const renamed{scratch.path / "prefabs" / std::format("{:016x}.eu07", name + 1)};
	fs::copy_file(stored, renamed);
	package_tool::Document misnamed;
	REQUIRE(misnamed.Open(renamed) == "");
	CHECK(misnamed.Describe().find("its bytes aren't those of its name") != std::string::npos);
}

TEST_CASE("a run edited and saved in a package of the newest version changes its region file and the package file only") {
	Scratch scratch{"edit"};
	auto const folder{writePackage(scratch.path, true)};
	{
		package_tool::Document older;
		REQUIRE(older.Open(folder / "package.eu07") == "");
		REQUIRE(older.SaveNewest() == "");
	}
	auto backups{folder};
	backups += ".backup";
	fs::remove_all(backups);
	auto const before{filesOf(folder)};
	auto const regionName{world_source::region_file_name(logicRegion, true)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	auto const run{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)]};
	CHECK(document.NodeReadOnly(run) == "");
	REQUIRE(document.Edit(run, "node 1000 0 track1 track normal 100 1.435 0.2 20 10 0 1.5 vis\nendtrack\n") == "");
	CHECK_FALSE(document.Dirty());
	REQUIRE(document.Edit(run, "event b multiple 0 none a endevent\n") == "");
	CHECK(document.Dirty());
	REQUIRE(document.Save() == "");
	CHECK_FALSE(document.Dirty());

	// the region file of the run only: the package file holds the same (no key, the same stamps and source)
	auto const after{filesOf(folder)};
	CHECK(after.size() == before.size());
	for (auto const &[name, bytes] : before) {
		CAPTURE(name);
		CHECK((after.at(name) != bytes) == (name == regionName));
	}
	// the files replaced are kept beside the folder, outside of it
	auto const kept{filesOf(backups)};
	CHECK(kept.size() == 2);
	CHECK(kept.at("package.eu07.bak") == before.at("package.eu07"));
	CHECK(kept.at(regionName + ".bak") == before.at(regionName));
	// read back by the game: the run edited, the others as they were, the key cleared
	world_source::package back;
	REQUIRE(world_source::ReadPackage(folder.string(), back) == "");
	auto expected{samplePackage(true)};
	expected.runs[1].text = "event b multiple 0 none a endevent\n";
	CHECK(back.runs == expected.runs);
	CHECK(back.key == 0);
	CHECK(back.stamps == expected.stamps);
	CHECK(back.source == expected.source);
	CHECK(back.origin == expected.origin);

	// a second save of the session keeps the first copy: the files before the session
	REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event c multiple 0 none a endevent\n") == "");
	REQUIRE(document.Save() == "");
	CHECK(filesOf(backups).at(regionName + ".bak") == before.at(regionName));
}

TEST_CASE("the backups of a save and of pack --force aren't taken by the editor for packages") {
	Scratch scratch{"backups"};
	auto const scenery{scratch.path / "scenery"};
	fs::create_directories(scenery / "source" / "sample");
	auto const folder{writePackage(scenery / "source" / "sample", false)};
	std::string const scenarioText{"include sample/map.scm end\r\n"};
	auto const found{[&scenery, &scenarioText] {
		std::string error;
		auto folders{world_source_patch::ScenarioPackages(scenery.generic_string() + "/", scenarioText, error)};
		CHECK(error == "");
		return folders;
	}};
	REQUIRE(found() == std::vector{folder.generic_string()});

	// a save of each region of the package: the backup holds every file of it
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	for (std::size_t run = 1; run <= 2; ++run) {
		auto text{document.NodeText(document.Nodes()[nodeOf(document, package_tool::NodeType::run, run)])};
		REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, run)], "// saved\n" + text) == "");
	}
	REQUIRE(document.Save() == "");
	CHECK(found() == std::vector{folder.generic_string()});

	// packed over it by force, the key of its run kept apart going too
	auto const text{scratch.path / "text"};
	REQUIRE(package_tool::UnpackPackage(folder, text) == "");
	auto const key{package_tool::KeyFileOf(folder)};
	REQUIRE_FALSE(key.empty());
	fs::create_directories(key.parent_path());
	std::ofstream{key, std::ios_base::binary} << "key";
	REQUIRE(package_tool::PackPackage(text, folder, true) == "");
	auto previous{folder};
	previous += ".previous";
	CHECK(fs::exists(previous / "package.eu07.bak"));
	CHECK_FALSE(fs::exists(key));
	CHECK(found() == std::vector{folder.generic_string()});
}

TEST_CASE("the edits that would break a package are refused, and nothing is written") {
	Scratch scratch{"refused"};
	auto const folder{writePackage(scratch.path, false)};
	auto const before{filesOf(folder)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	auto const run{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)]};

	REQUIRE(document.Edit(run, "event a multiple 0 none b endevent\n//$x 9\n") == "");
	CHECK(document.Save().find("//$x") != std::string::npos);
	REQUIRE(document.Edit(run, "event a multiple 0 none b endevent") == "");
	CHECK(document.Save().find("line end") != std::string::npos);
	CHECK(filesOf(folder) == before);

	// a character Windows-1250 hasn't, in a run of Windows-1250: not taken, and nothing saved until it is changed or dropped
	document.Revert();
	auto const windows{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 3)]};
	CHECK(document.Edit(windows, "// \xe2\x86\x92\n") != "");
	CHECK(document.Dirty());
	CHECK(document.Save().find("isn't taken") != std::string::npos);
	CHECK(filesOf(folder) == before);
	// an edit of another run taken meanwhile doesn't make it forgotten
	REQUIRE(document.Edit(run, "event b multiple 0 none a endevent\n") == "");
	CHECK(document.Save().find("the run 3 isn't taken") != std::string::npos);
	CHECK(filesOf(folder) == before);
	document.Revert();
	CHECK_FALSE(document.Dirty());
	// what the package file says and the text it stands for aren't edited
	CHECK(document.Edit(document.Nodes()[0], "x") != "");
	CHECK(document.Edit(document.Nodes()[1], "x") != "");
}

TEST_CASE("a run of Windows-1250 edited is saved in Windows-1250") {
	Scratch scratch{"cp1250"};
	auto const folder{writePackage(scratch.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	auto const run{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 3)]};
	auto text{document.NodeText(run)};
	text.replace(text.find("Windows"), 7, "tor\xc5\x84");
	REQUIRE(document.Edit(run, text) == "");
	REQUIRE(document.Save() == "");
	world_source::package back;
	REQUIRE(world_source::ReadPackage(folder.string(), back) == "");
	CHECK(back.runs[3].text == "// \xb3\xf3\x64\x9f (tor\xf1-1250)\nnode 1000 0 track2 track normal 100\nendtrack\n");
}

TEST_CASE("Polish letters typed into a run of ASCII take the encoding of the package") {
	Scratch scratch{"ascii"};
	// a package with a run of Windows-1250: the run of ASCII takes it
	auto const folder{writePackage(scratch.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	auto const run{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)]};
	CHECK(document.NodeIsCp1250(run));
	REQUIRE(document.Edit(run, "event tor\xc5\x84 multiple 0 none a endevent\n") == "");
	REQUIRE(document.Save() == "");
	world_source::package back;
	REQUIRE(world_source::ReadPackage(folder.string(), back) == "");
	CHECK(back.runs[1].text == "event tor\xf1 multiple 0 none a endevent\n");

	// a package of ASCII only: Windows-1250 too, the encoding of the sceneries; one of UTF-8: UTF-8
	for (auto const utf8 : {false, true}) {
		CAPTURE(utf8);
		auto package{samplePackage(false)};
		package.runs[3].text = utf8 ? "// \xc5\x82\xc3\xb3" "d\xc5\xba\nnode 1 0 a\n" : "// lodz\nnode 1 0 a\n";
		auto const other{scratch.path / std::format("other{}.0a0b0c0d.eu07", utf8)};
		REQUIRE(world_source::write(other.string(), package).empty());
		REQUIRE(document.Open(other / "package.eu07") == "");
		REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event \xc5\x84 multiple 0 none a endevent\n") == "");
		REQUIRE(document.Save() == "");
		REQUIRE(world_source::ReadPackage(other.string(), back) == "");
		CHECK(back.runs[1].text == (utf8 ? "event \xc5\x84 multiple 0 none a endevent\n" : "event \xf1 multiple 0 none a endevent\n"));
	}
}

TEST_CASE("Windows-1250 that happens to be valid UTF-8 is taken for Windows-1250, by the game's rule") {
	Scratch scratch{"rozana"};
	// a package of ASCII only: Polish letters typed into it go in Windows-1250
	auto package{samplePackage(false)};
	package.runs[3].text = "node 1000 0 track2 track normal 100\nendtrack\n";
	auto const folder{scratch.path / "ascii.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(folder.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	// "RÓŻANA": in Windows-1250 the bytes D3 AF of "ÓŻ" are a valid sequence of UTF-8 as well (U+06EF)
	REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event R\xc3\x93\xc5\xbb" "ANA multiple 0 none a endevent\n") == "");
	REQUIRE(document.Save() == "");
	world_source::package back;
	REQUIRE(world_source::ReadPackage(folder.string(), back) == "");
	CHECK(back.runs[1].text == "event R\xd3\xaf" "ANA multiple 0 none a endevent\n");
	CHECK_FALSE(package_tool::IsDataUtf8(back.runs[1].text));
	CHECK(package_tool::IsUtf8(back.runs[1].text));

	// opened again (a save reopens it): shown as Windows-1250, and the package stays of Windows-1250
	auto const run{document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)]};
	CHECK(document.NodeIsCp1250(run));
	CHECK(document.NodeText(run) == "event R\xc3\x93\xc5\xbb" "ANA multiple 0 none a endevent\n");
	CHECK(document.NodeIsCp1250(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 3)]));
	REQUIRE(document.Edit(run, "event R\xc3\x93\xc5\xbb" "ANA\xc5\x84 multiple 0 none a endevent\n") == "");
	REQUIRE(document.Save() == "");
	REQUIRE(world_source::ReadPackage(folder.string(), back) == "");
	CHECK(back.runs[1].text == "event R\xd3\xaf" "ANA\xf1 multiple 0 none a endevent\n");
}

TEST_CASE("a stored scenario is shown read only, as the game puts its text together") {
	Scratch scratch{"scenario"};
	auto const path{scratch.path / "scenery" / "source" / "files" / "sample.scn.eu07"};
	world_source::write_counts counts;
	REQUIRE(world_source::StoreScenario(path.string(), "sample.scn", "// the scenario\nFirstInit\n", {}, counts) == "");
	package_tool::Document document;
	REQUIRE(document.Open(path) == "");
	CHECK(document.Kind() == package_tool::FileKind::stored);
	CHECK(document.ReadOnly().find("stored scenario") != std::string::npos);
	CHECK(document.Cat() == "// the scenario\nFirstInit\n");
	CHECK(document.Edit(document.Nodes()[document.FirstNode()], "x") != "");
}

TEST_CASE("a save refuses a file that changed on the disk since it was opened") {
	Scratch scratch{"changed"};
	auto const folder{writePackage(scratch.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event b multiple 0 none a endevent\n") == "");
	// another program (the scenery editor) writes another run of the region meanwhile
	auto changed{samplePackage(false)};
	changed.runs[3].text = "// the editor's\nnode 1000 0 track2 track normal 100\nendtrack\n";
	REQUIRE(world_source::write(folder.string(), changed).empty());
	auto const before{filesOf(folder)};
	CHECK(document.Save().find("changed on the disk") != std::string::npos);
	CHECK(filesOf(folder) == before);

	auto const stored{storedFile(scratch.path)};
	REQUIRE(document.Open(stored) == "");
	REQUIRE(document.Edit(document.Nodes()[1], "// mine\r\n") == "");
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(stored.string(), "tr/sie\xe6_3kv.inc", "// theirs\r\n", counts).empty());
	CHECK(document.Save().find("changed on the disk") != std::string::npos);
	std::string name;
	std::string bytes;
	REQUIRE(world_source::UnpackStoredFile(bytesOf(stored), name, bytes) == "");
	CHECK(bytes == "// theirs\r\n");
}

TEST_CASE("a save which fails puts the files back as they were") {
	Scratch scratch{"failed"};
	auto const folder{writePackage(scratch.path, false)};
	auto const before{filesOf(folder)};
	fs::path const regionName{world_source::region_file_name(logicRegion, true)};
	package_tool::Document document;
	REQUIRE(document.Open(folder / "package.eu07") == "");
	REQUIRE(document.Edit(document.Nodes()[nodeOf(document, package_tool::NodeType::run, 1)], "event b multiple 0 none a endevent\n") == "");
	// the file the writer writes the region file through can't be made: a folder of its name is in the way
	auto blocker{folder / regionName};
	blocker += ".tmp";
	fs::create_directories(blocker / "in the way");
	auto const failure{document.Save()};
	CHECK(failure.find("couldn't be written") != std::string::npos);
	CHECK(failure.find("as they were before the save") != std::string::npos);
	fs::remove_all(blocker);
	CHECK(filesOf(folder) == before);
}

TEST_CASE("a terrain file stored with records is edited and saved as records again") {
	Scratch scratch{"terrain"};
	auto const stored{scratch.path / "files" / "a.txtf.eu07"};
	std::string const terrain{"// Object1\nnode 1000 0 none triangles grass\n0 0 0 0 1 0 0 0 end\n1 0 0 0 1 0 1 0 end\n0 0 1 0 1 0 0 1\nendtri\n"};
	world_source::write_counts counts;
	world_source_checks::Register();
	REQUIRE(world_source::StoreFile(stored.string(), "a.txtf", terrain, counts, world_source::StoredRecords::made).empty());
	package_tool::Document document;
	REQUIRE(document.Open(stored) == "");
	CHECK(document.ReadOnly().empty());
	auto edited{document.NodeText(document.Nodes()[1])};
	edited.replace(edited.find("grass"), 5, "sand");
	REQUIRE(document.Edit(document.Nodes()[1], edited) == "");
	REQUIRE(document.Save() == "");
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(bytesOf(stored), world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	std::string name;
	std::string bytes;
	auto records{world_source::StoredRecords::none};
	REQUIRE(world_source::UnpackStoredFile(bytesOf(stored), name, bytes, &records) == "");
	CHECK(records == world_source::StoredRecords::made);
	CHECK(bytes.find("triangles sand") != std::string::npos);
	static_cast<void>(world_source_record::TakeCensus());
}

namespace {

// the definitions of the templates the stored files of version 8 of the tests below include: a pole, and a template including it
std::optional<std::uint64_t> makeTemplate(std::string const &file) {
	std::string bytes;
	if (file == "tpl/pole.inc")
		bytes = "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 endmodel\n";
	else if (file == "tpl/poles.inc")
		bytes = "include tpl/pole.inc (p1)_a 1 end\nnode -1 0 (p1) memcell 0 0 0 t 1 2 none endmemcell\n";
	else
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(bytes, &makeTemplate, definition).empty())
		return std::nullopt;
	return world_source_prefab::Name(definition);
}

} // namespace

TEST_CASE("a stored file of version 8 is edited and saved with its instance records") {
	Scratch scratch{"stored_instances"};
	auto const stored{scratch.path / "files" / "a.scm.eu07"};
	std::string const text{"include tpl/pole.inc P1 5 end\nnode -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n"};
	world_source::write_counts counts;
	world_source_checks::Register();
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&makeTemplate);
	REQUIRE(world_source::StoreFile(stored.string(), "a.scm", text, counts, world_source::StoredRecords::made).empty());
	world_source_prefab::MakeDefinitions(nullptr);
	world_source_prefab::Forget();
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(bytesOf(stored), world_source_binary::file_type, fields, &version).empty());
	REQUIRE(version == world_source_binary::prefab_record_version);
	package_tool::Document document;
	REQUIRE(document.Open(stored) == "");
	CHECK(document.ReadOnly().empty());
	auto edited{document.NodeText(document.Nodes()[1])};
	edited.replace(edited.find(" t 1 2"), 6, " u 1 2");
	REQUIRE(document.Edit(document.Nodes()[1], edited) == "");
	// another package read meanwhile forgets the definitions
	world_source_prefab::Forget();
	REQUIRE(document.Save() == "");
	REQUIRE(world_source_binary::Unpack(bytesOf(stored), world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::prefab_record_version);
	// the directive is still an instance record, not its words
	CHECK(fields.find("P1") != std::string::npos);
	CHECK(fields.find("include") == std::string::npos);
	std::string name;
	std::string bytes;
	REQUIRE(world_source::UnpackStoredFile(bytesOf(stored), name, bytes) == "");
	CHECK(bytes == "include tpl/pole.inc P1 5 end\nnode -1 0 c1 memcell 0 0 0 u 1 2 none endmemcell\n");

	// a directive which stayed text, its template having no definition then, doesn't take the one a package read before had
	auto const plain{scratch.path / "files" / "b.scm.eu07"};
	REQUIRE(world_source::StoreFile(plain.string(), "b.scm", text, counts, world_source::StoredRecords::newest).empty());
	auto const pole{makeTemplate("tpl/pole.inc")};
	REQUIRE(pole.has_value());
	world_source_prefab::Note("tpl/pole.inc", pole.value_or(0));
	package_tool::Document unnoted;
	REQUIRE(unnoted.Open(plain) == "");
	CHECK(unnoted.ReadOnly().empty());

	// a template of version 8 has records of its statements with parameters: one typed which can't be a record is told
	auto const slotted{scratch.path / "files" / "tpl" / "cell.inc.eu07"};
	std::string const cell{"node -1 0 (p1) memcell 0 0 0 t 1 2 none endmemcell\nevent (p1)_go multiple 0 none (p1)_b endevent\n"};
	REQUIRE(world_source::StoreFile(slotted.string(), "tpl/cell.inc", cell, counts, world_source::StoredRecords::made).empty());
	package_tool::Document cells;
	REQUIRE(cells.Open(slotted) == "");
	REQUIRE(cells.ReadOnly().empty());
	CHECK(cells.FormatVersion() == static_cast<int>(world_source_binary::prefab_record_version));
	REQUIRE(cells.Edit(cells.Nodes()[1], cell + "event (p1)_x nosuch 0 none endevent\n") == "");
	CHECK(cells.NewTexts() == std::vector<std::string>{"event (p1)_x nosuch 0 none endevent"});
	CHECK(cells.Save() != "");
	REQUIRE(cells.Edit(cells.Nodes()[1], cell + "event (p1)_x multiple 0 none (p1)_go endevent\n") == "");
	CHECK(cells.NewTexts().empty());
	REQUIRE(cells.Save() == "");
	CHECK(cells.FormatVersion() == static_cast<int>(world_source_binary::prefab_record_version));
	CHECK(cells.NodeText(cells.Nodes()[1]) == cell + "event (p1)_x multiple 0 none (p1)_go endevent\n");

	// a template of version 8 including another one, which no record read names: read only, saying why
	auto const nested{scratch.path / "files" / "tpl" / "poles.inc.eu07"};
	world_source_prefab::MakeDefinitions(&makeTemplate);
	REQUIRE(world_source::StoreFile(nested.string(), "tpl/poles.inc", "include tpl/pole.inc (p1)_a 1 end\nnode -1 0 (p1) memcell 0 0 0 t 1 2 none endmemcell\n", counts,
	                                world_source::StoredRecords::made)
	            .empty());
	world_source_prefab::MakeDefinitions(nullptr);
	world_source_prefab::Forget();
	package_tool::Document poles;
	REQUIRE(poles.Open(nested) == "");
	CHECK(poles.ReadOnly().find("the templates it includes") != std::string::npos);
	world_source_prefab::Forget();
	static_cast<void>(world_source_prefab::TakeCensus());
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("a stored file and the index of a scenario are edited and saved through the game's writers") {
	Scratch scratch{"files"};
	package_tool::Document document;
	auto const stored{storedFile(scratch.path)};
	REQUIRE(document.Open(stored) == "");
	REQUIRE(document.Edit(document.Nodes()[1], "// a template\r\nnode -1 0 (p2) traction none endtraction\r\n") == "");
	REQUIRE(document.Save() == "");
	std::string name;
	std::string bytes;
	REQUIRE(world_source::UnpackStoredFile(bytesOf(stored), name, bytes) == "");
	CHECK(name == "tr/sie\xe6_3kv.inc");
	CHECK(bytes == "// a template\r\nnode -1 0 (p2) traction none endtraction\r\n");
	CHECK(fs::exists(fs::path{stored.native() + fs::path{".bak"}.native()}));

	auto const index{indexFile(scratch.path)};
	REQUIRE(document.Open(index) == "");
	auto text{document.NodeText(document.Nodes()[0])};
	text.replace(text.find("held\tsample/map.scm"), 19, "held\tsample/other.scm");
	REQUIRE(document.Edit(document.Nodes()[0], text) == "");
	REQUIRE(document.Save() == "");
	scenario_index::Index read;
	REQUIRE(scenario_index::Read(index, read) == "");
	CHECK(read.held == std::vector<std::string>{"sample/other.scm"});
	// a line the index doesn't read would be gone: not taken
	CHECK(document.Edit(document.Nodes()[0], text + "// a note\n") != "");
	// an index of a newer version doesn't read back, and isn't written
	text.replace(text.find("version\t1"), 9, "version\t9");
	CHECK(document.Edit(document.Nodes()[0], text).find("newer") != std::string::npos);
	CHECK(document.Save().find("isn't taken") != std::string::npos);
	REQUIRE(scenario_index::Read(index, read) == "");
	CHECK(read.held == std::vector<std::string>{"sample/other.scm"});
}

// a profile of the rails in its file of the binary form, as the compile of the world source stores it
fs::path profileFile(fs::path const &folder) {
	auto const file{folder / "railprofile_s49.eu07"};
	std::vector<rail_profile::Point> const points{{0.0975f, -0.149f, 1.f, 0.f, 0.f}, {-0.0275f, -0.149f, -1.f, 0.f, 1.f}};
	std::ofstream{file, std::ios_base::binary} << rail_profile::Pack(points);
	return file;
}

TEST_CASE("a profile of the rails is shown as its points, edited and saved through the game's writer") {
	Scratch scratch{"profile"};
	auto const file{profileFile(scratch.path)};
	package_tool::Document document;
	REQUIRE(document.Open(file) == "");
	CHECK(document.Kind() == package_tool::FileKind::railProfile);
	CHECK(document.ReadOnly().empty());
	REQUIRE(document.Nodes().size() == 2);
	CHECK(document.NodeText(document.Nodes()[1]) == "0.0975 -0.149 1 0 0\n-0.0275 -0.149 -1 0 1\n");
	CHECK(document.ProfilePoints().size() == 2);
	// a point of fewer than five numbers, a word that isn't a number, a single point: not taken
	CHECK_FALSE(document.Edit(document.Nodes()[1], "0.0975 -0.149 1 0\n").empty());
	CHECK_FALSE(document.Edit(document.Nodes()[1], "0.0975 -0.149 1 0 x\n0 0 0 0 0\n").empty());
	CHECK_FALSE(document.Edit(document.Nodes()[1], "0.0975 -0.149 1 0 0\n").empty());
	// two points in one line, of which the table reads the first
	CHECK_FALSE(document.Edit(document.Nodes()[1], "0.0975 -0.149 1 0 0 -0.0275 -0.149 -1 0 1\n0 0 0 1 0.5\n").empty());
	REQUIRE(document.Edit(document.Nodes()[1], "{{0.1, -0.15}, {1, 0}, {0}},\n{{-0.03, -0.15}, {-1, 0}, {1}},\n{{-0.03, -0.1}, {0, 1}, {0.5}},\n").empty());
	CHECK(document.ProfilePoints().size() == 3);
	REQUIRE(document.Save() == "");
	std::vector<rail_profile::Point> saved;
	REQUIRE(rail_profile::Unpack(bytesOf(file), saved).empty());
	REQUIRE(saved.size() == 3);
	CHECK(saved[2].u == doctest::Approx(0.5));
	CHECK(fs::exists(fs::path{file.native() + fs::path{".bak"}.native()}));
}

TEST_CASE("the window is drawn over each kind of file") {
	Scratch scratch{"window"};
	auto const folder{writePackage(scratch.path, false)};
	REQUIRE(package_tool::UnpackPackage(folder, scratch.path / "text") == "");
	fs::copy_file(folder / world_source::region_file_name(logicRegion, true), scratch.path / "alone.eu07");
	std::vector const files{folder / "package.eu07", folder / world_source::region_file_name(logicRegion, true), scratch.path / "alone.eu07", storedFile(scratch.path),
	                                  indexFile(scratch.path), scratch.path / "text" / "package.eu07", profileFile(scratch.path)};
	ImGui::CreateContext();
	auto &io{ImGui::GetIO()};
	io.IniFilename = nullptr;
	io.DisplaySize = ImVec2{1280.f, 800.f};
	io.DeltaTime = 1.f / 60.f;
	unsigned char *pixels{nullptr};
	auto width{0};
	auto height{0};
	io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	auto const frame{[](package_tool::Window &window) {
		ImGui::NewFrame();
		window.Draw();
		ImGui::Render();
		return ImGui::GetDrawData()->TotalVtxCount;
	}};
	for (auto const &file : files) {
		CAPTURE(file.generic_string());
		package_tool::Window window;
		window.Open(file);
		REQUIRE(window.HasDocument());
		CHECK(frame(window) > 0);
		window.ShowContents();
		for (std::size_t node = 0; node < window.CurrentDocument().Nodes().size(); ++node) {
			window.Select(node);
			CHECK(frame(window) > 0);
		}
		window.Search("node");
		window.BeginEdit();
		CHECK(frame(window) > 0);
		CHECK(window.RequestClose());
		// a file that can't be opened leaves the one open
		auto const open{window.CurrentDocument().Path()};
		window.RequestOpen(scratch.path / "missing.eu07");
		CHECK(window.HasDocument());
		CHECK(window.CurrentDocument().Path() == open);
		CHECK(window.StatusIsError());
	}
	ImGui::DestroyContext();
}

TEST_CASE("the command line runs its commands and leaves the window to the rest") {
	Scratch scratch{"commands"};
	auto const folder{writePackage(scratch.path, false)};
	std::ostringstream out;
	std::ostringstream errors;
	auto const run{[&out, &errors](std::vector<std::string> const &arguments) { return package_tool::RunCommand(arguments, "eu07-package", out, errors); }};
	auto const name{(folder / "package.eu07").generic_u8string()};
	std::string const file{name.begin(), name.end()};
	CHECK(run({}) == std::nullopt);
	CHECK(run({file}) == std::nullopt);
	CHECK(run({"info", file}) == 0);
	CHECK(out.str().find("kind: package file") != std::string::npos);
	CHECK(run({"cat", file}) == 0);
	CHECK(run({"info"}) == 2);
	CHECK(run({"info", file + ".missing"}) == 1);
	CHECK(run({"--help"}) == 0);
	CHECK(run({"--frobnicate"}) == 2);
}

TEST_CASE("the census counts by the kind of the file what the records leave as text, and says none is left only where none is") {
	Scratch scratch{"census"};
	auto const write{[&scratch](std::string const &name, std::string_view const text) {
		fs::create_directories((scratch.path / name).parent_path());
		std::ofstream{scratch.path / name, std::ios_base::binary} << text;
	}};
	write("a.scn", "//$n A\r\n/$n Odd\r\ntime 8:05 0:00 0:00 endtime\r\nFirstInit\r\ninclude maps/b.scm //the end word missing");
	write("maps/c.CTR", "trainset t Tor 0 0\nnode -1 0 A dynamic f s m 0 headdriver 3 0 enddynamic\nendtrainset\n");
	write("maps/notes.txt", "node -1 0 x model 0 0 0 0 m.t3d none endmodel\n");
	std::ostringstream out;
	std::ostringstream errors;
	auto const run{[&out, &errors](std::vector<std::string> const &arguments) { return package_tool::RunCommand(arguments, "eu07-package", out, errors); }};
	auto const folder{scratch.path.generic_u8string()};
	std::string const path{folder.begin(), folder.end()};
	// every statement a record: none left
	CHECK(run({"census", path}) == 0);
	auto census{package_tool::CountText(scratch.path)};
	REQUIRE(census.size() == 2);
	CHECK(census[".scn"].files == 1);
	CHECK(census[".scn"].records == 3);
	CHECK(census[".scn"].words == 0);
	CHECK(census[".ctr"].records == 1);
	CHECK(census.find(".txt") == census.end());

	// words the loader passes over on the line of a statement, which no type of records will take: they are left, and the exit code
	// says so
	write("maps/d.scm", "FirstInit /$n Odd\n");
	census = package_tool::CountText(scratch.path);
	CHECK(census[".scm"].words == 2);
	CHECK(census[".scm"].left["a word no statement begins with"] == 2);
	CHECK(package_tool::CensusText(census).ends_with("words left as text: 2\n"));
	CHECK(run({"census", path}) == 1);
	CHECK(run({"census", path + "/missing"}) == 1);
	CHECK(run({"census"}) == 2);
}

TEST_CASE("the scan finds the files of the binary form holding the text of a statement, not in a comment, and counts the files by kind") {
	Scratch scratch{"scan"};
	world_source_checks::Register();
	auto const store{[&scratch](std::string const &name, std::string_view const text, world_source::StoredRecords const records) {
		auto const path{scratch.path / "files" / (name + ".eu07")};
		fs::create_directories(path.parent_path());
		world_source::write_counts counts;
		REQUIRE(world_source::StoreFile(path.generic_string(), name, text, counts, records).empty());
	}};
	std::ostringstream out;
	std::ostringstream errors;
	auto const run{[&out, &errors](std::vector<std::string> const &arguments) { return package_tool::RunCommand(arguments, "eu07-package", out, errors); }};
	auto const folder{scratch.path.generic_u8string()};
	std::string const path{folder.begin(), folder.end()};
	// the end words only in comments and inside other words, and in the records of a stored file: none
	store("a.inc", "// node -1 0 x model 0 0 0 0 m.t3d none endmodel\n/* endevent */ notendmodel x_endtrack\n", world_source::StoredRecords::none);
	store("maps/b.scm", "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n", world_source::StoredRecords::made);
	CHECK(run({"scan", path}) == 0);
	auto scan{package_tool::FindStatementText(scratch.path)};
	CHECK(scan.found.empty());
	CHECK(scan.unreadable.empty());
	CHECK(scan.kinds.size() == 2);

	// a statement after a comment holding // (blanked in one pass with the block ones), one of an end word the scan of the statements knows,
	// and one with // inside a quoted word, which is no comment
	store("maps/c.ctr", "/* see http://x */ event a multiple 0 none b EndEvent\n", world_source::StoredRecords::none);
	store("maps/d.scm", "catenary 1 2 endcatenary\n", world_source::StoredRecords::none);
	store("maps/e.scm", "node -1 0 x model 0 0 0 0 \"http://x\" none endmodel\n", world_source::StoredRecords::none);
	scan = package_tool::FindStatementText(scratch.path);
	REQUIRE(scan.found.size() == 3);
	CHECK(scan.found[0].word == "endevent");
	CHECK(scan.found[1].word == "endcatenary");
	CHECK(scan.found[2].word == "endmodel");
	CHECK(package_tool::BinaryTextReport(scan).ends_with("files holding the text of statements: 3\n"));
	CHECK(run({"scan", path}) == 1);
	CHECK(scan.includes.empty());
	// an include directive left as text, which ends with end: listed apart, not failing the scan
	std::filesystem::remove(scratch.path / "files/maps/c.ctr.eu07");
	std::filesystem::remove(scratch.path / "files/maps/d.scm.eu07");
	std::filesystem::remove(scratch.path / "files/maps/e.scm.eu07");
	store("maps/d.ctr", "// include x.inc end\nInclude tpl/a.inc 1 end\n", world_source::StoredRecords::none);
	scan = package_tool::FindStatementText(scratch.path);
	CHECK(scan.found.empty());
	REQUIRE(scan.includes.size() == 1);
	CHECK(scan.includes.front().file.filename() == "d.ctr.eu07");
	CHECK(package_tool::BinaryTextReport(scan).find("files holding an include directive as text: 1\n") != std::string::npos);
	CHECK(run({"scan", path}) == 0);
	CHECK(run({"scan", path + "/missing"}) == 1);
	CHECK(run({"scan"}) == 2);
	// fields which aren't those of a stored file can't be read
	std::ofstream{scratch.path / "broken.eu07", std::ios_base::binary} << world_source_binary::Pack(world_source_binary::file_type, {std::string_view{"\x01"}}, 5);
	scan = package_tool::FindStatementText(scratch.path);
	CHECK(scan.unreadable.size() == 1);
	static_cast<void>(world_source_record::TakeCensus());
}
