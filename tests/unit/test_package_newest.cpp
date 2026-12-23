#include "stdafx.h"

#include "doctest.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packagestructureview.h"
#include "utilities/parser.h"
#include "world/worldsource.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"

// a save of eu07-package writes the newest version of the format, whatever the version before, and the whole package
// (world_source::package::newest); a package which keeps records is read, edited and written as its records, not as a text made of them

namespace {

namespace fs = std::filesystem;

constexpr int newestVersion{static_cast<int>(world_source_binary::NewestVersion(world_source_binary::package_type))};
constexpr std::uint64_t firstRegion{0x0123456789abcdefULL};
constexpr std::uint64_t secondRegion{0x0123456789abcdf0ULL};

struct NewestScratch {
	fs::path path;
	explicit NewestScratch(std::string const &name) : path(fs::path{EU07_UNIT_TESTS_SCRATCH} / "package_newest" / name) {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	NewestScratch(NewestScratch const &) = delete;
	NewestScratch &operator=(NewestScratch const &) = delete;
	~NewestScratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
};

std::string const logicText{"// the events of the station\n"
                            "event Ev_Open multiple 0 none Ev_Set // the first of them\n Ev_Log endevent\n"
                            "event Ev_Set updatevalues 1.50 Cell_A \"two words\" 1 2 endevent\n"
                            "event Ev_None nosuchtype 0 none endevent // nothing the game knows\n"
                            "event Ev_Log logvalues 0 Cell_A endevent\n"};
std::string const firstText{"rotate 0 90.0 0\n// the cell\nnode -1 0 Cell_A memcell 10 0 20 text 1 2 none endmemcell\n"
                            "node 1000 0 Track_A track normal 100 1.435 0.2 20 10 0 flat unvis\n0.0 0.0 0.0 0.0\n0 0 0\n0 0 0\n0.0 0.0 100.0 0.0\n0\nevent1 Ev_Open\nendtrack\nrotate 0 0 0\n"};
std::string const secondText{"node -1 0 Cell_B memcell 1 0 2 other 3 4 none endmemcell // the last\n"};

fs::path writeOld(fs::path const &folder, bool const binary) {
	world_source_checks::Register();
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, logicText, false, "scenery/sample/map.scm");
	package.runs.emplace_back(firstRegion, firstText, false, "scenery/sample/map.scm");
	package.runs.emplace_back(secondRegion, secondText, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = binary;
	auto path{folder / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	return path;
}

std::string bytesOf(fs::path const &path) {
	std::ifstream file{path, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

fs::path regionOf(fs::path const &package, std::uint64_t const region, bool const binary = true) {
	return package / world_source::region_file_name(region, binary);
}

int versionOf(fs::path const &file) {
	auto const bytes{bytesOf(file)};
	return bytes.size() < 9 ? 0 : bytes[8];
}

// the words the game's parser reads of the text
std::vector<std::string> wordsOf(std::string const &text) {
	cParser parser{text, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	std::vector<std::string> words;
	for (auto word{parser.getToken<std::string>(false)}; false == word.empty(); word = parser.getToken<std::string>(false))
		words.push_back(std::move(word));
	return words;
}

// as the check of a record compares them: the same text, or a number of the same value
bool sameWord(std::string const &one, std::string const &other) {
	double left{0.};
	double right{0.};
	return one == other || (cParser::parseNumber(one, left) && cParser::parseNumber(other, right) && left == right);
}

void checkSameWords(std::string const &before, std::string const &after) {
	auto const left{wordsOf(before)};
	auto const right{wordsOf(after)};
	REQUIRE(left.size() == right.size());
	for (std::size_t word = 0; word < left.size(); ++word) {
		CAPTURE(word);
		CAPTURE(left[word]);
		CAPTURE(right[word]);
		CHECK(sameWord(left[word], right[word]));
	}
}

std::size_t recordOf(package_tool::Document const &document, std::string const &name) {
	auto const found{document.Records().Find(name)};
	REQUIRE(found.has_value());
	return *found;
}

} // namespace

TEST_CASE("a package of an older version saved is of the newest one whole, and the game reads the same words with the comments kept") {
	for (auto const binary : {false, true}) {
		CAPTURE(binary);
		NewestScratch const folder{binary ? "binary" : "text"};
		auto const path{writeOld(folder.path, binary)};
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07").empty());
		CHECK(document.Outdated());
		CHECK(document.FormatVersion() < newestVersion);
		CHECK(document.NewestVersion() == newestVersion);
		REQUIRE(document.ReadOnly().empty());
		CHECK(document.SaveNewest() == "");
		CHECK(document.FormatVersion() == newestVersion);
		CHECK_FALSE(document.Outdated());
		// no file of the version before is left, and each is of the newest one
		CHECK(versionOf(path / "package.eu07") == newestVersion);
		for (auto const region : {std::uint64_t{0}, firstRegion, secondRegion}) {
			CHECK(versionOf(regionOf(path, region)) == newestVersion);
			CHECK_FALSE(fs::exists(regionOf(path, region, false)));
		}
		// the files replaced are kept beside the folder
		auto backup{path};
		backup += binary ? ".format5.backup" : ".format3.backup";
		CHECK(fs::exists(backup / "package.eu07.bak"));
		// the game's own reader gives the same statements
		world_source::package read;
		REQUIRE(world_source::ReadPackage(path.string(), read).empty());
		REQUIRE(read.runs.size() == 3);
		checkSameWords(logicText, read.runs[0].text);
		checkSameWords(firstText, read.runs[1].text);
		checkSameWords(secondText, read.runs[2].text);
		for (auto const *const comment : {"// the events of the station", "// the first of them", "// nothing the game knows"})
			CHECK(read.runs[0].text.find(comment) != std::string::npos);
		CHECK(read.runs[1].text.find("// the cell") != std::string::npos);
		CHECK(read.runs[2].text.find("// the last") != std::string::npos);
		// what can't be a record stays as text, counted
		auto const count{document.Count()};
		CHECK(count.records >= 6);
		CHECK(count.texts == 1);
		CHECK(document.SaveNewest() == "");
	}
}

TEST_CASE("a package of records is edited in its records: the other pieces and the other files keep their bytes") {
	NewestScratch const folder{"records"};
	auto const path{writeOld(folder.path, true)};
	{
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07").empty());
		REQUIRE(document.SaveNewest() == "");
	}
	auto const logicBefore{bytesOf(regionOf(path, 0))};
	auto const secondBefore{bytesOf(regionOf(path, secondRegion))};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	CHECK(document.HoldsRecords());
	CHECK(document.Records().Unplaced().empty());
	auto const records{document.Records().Records().size()};
	// one changed
	auto const cell{recordOf(document, "Cell_A")};
	auto changed{document.ShownRecord(cell)};
	auto const fields{world_source_record::FormOf(changed)->fields};
	auto const value{static_cast<std::size_t>(std::ranges::find(fields, "value 1", &world_source_record::Field::name) - fields.begin())};
	changed.values[value] = world_source_record::RealValue(7.5);
	std::vector<std::string> warnings;
	REQUIRE(document.EditRecord(cell, changed, warnings) == "");
	CHECK(document.Records().Records().size() == records);
	CHECK(document.Save() == "");
	CHECK(bytesOf(regionOf(path, 0)) == logicBefore);
	CHECK(bytesOf(regionOf(path, secondRegion)) == secondBefore);
	CHECK(document.Records().Records()[recordOf(document, "Cell_A")].record.values[value] == world_source_record::RealValue(7.5));
	// one added, and taken away again: the package is as it was
	auto added{document.ShownRecord(recordOf(document, "Ev_Log"))};
	added.values.front() = world_source_record::TextValue("Ev_New");
	added.lead.clear();
	std::size_t place{0};
	REQUIRE(document.AddRecord(added, warnings, place) == "");
	CHECK(document.Records().Records()[place].name == "Ev_New");
	CHECK(document.Records().Records().size() == records + 1);
	CHECK(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	// it goes to the last of the runs of the logic
	auto expected{wordsOf(secondText)};
	for (auto const *const word : {"event", "Ev_New", "logvalues", "0", "Cell_A", "endevent"})
		expected.emplace_back(word);
	auto const words{wordsOf(read.runs[2].text)};
	REQUIRE(words.size() == expected.size());
	CHECK(std::ranges::equal(words, expected, sameWord));
	REQUIRE(document.DeleteRecord(recordOf(document, "Ev_New")) == "");
	CHECK(document.Save() == "");
	CHECK(document.Records().Records().size() == records);
	CHECK(document.Count().texts == 1);
}

TEST_CASE("a region an older version left in a package of the newest one is written anew with the next save") {
	NewestScratch const folder{"mixture"};
	auto const path{writeOld(folder.path, true)};
	auto const older{bytesOf(regionOf(path, secondRegion))};
	{
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07").empty());
		REQUIRE(document.SaveNewest() == "");
	}
	std::ofstream{regionOf(path, secondRegion), std::ios::binary} << older;
	REQUIRE(versionOf(regionOf(path, secondRegion)) < newestVersion);
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	REQUIRE(document.DeleteRecord(recordOf(document, "Ev_Log")) == "");
	CHECK(document.Save() == "");
	CHECK(versionOf(regionOf(path, secondRegion)) == newestVersion);
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	checkSameWords(secondText, read.runs[2].text);
}

TEST_CASE("the stored pieces of a region tell where their bytes are") {
	NewestScratch const folder{"stored"};
	auto const path{writeOld(folder.path, true)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	REQUIRE(document.SaveNewest() == "");
	world_source::StoredRegion stored;
	REQUIRE(world_source::ReadStoredRegion(bytesOf(regionOf(path, firstRegion)), stored).empty());
	CHECK(stored.version == newestVersion);
	REQUIRE(stored.runs.size() == 1);
	for (auto const &piece : stored.runs.front().pieces) {
		if (false == piece.piece.record.has_value()) {
			CHECK(piece.piece.text.find("endmemcell") == std::string::npos);
			continue;
		}
		// the bytes are the record as the writer writes it, after the kind of the piece
		world_source_binary::FieldWriter written;
		written.U8(world_source_record::record_piece);
		world_source_record::Write(written, *piece.piece.record);
		CHECK(std::string_view{stored.fields}.substr(piece.begin, piece.end - piece.begin) == written.Bytes());
		CHECK_FALSE(package_tool::StoredValues(*piece.piece.record).empty());
	}
	// and no word of the statements is among them
	for (auto const *const word : {"endmemcell", "endtrack", "node"})
		CHECK(stored.fields.find(word) == std::string::npos);
	CHECK(package_tool::HexLine("EVNT\x01\xff", 0).starts_with("000000  45 56 4e 54 01 ff "));
	CHECK(package_tool::HexLine("EVNT\x01\xff", 0).ends_with("EVNT.."));
	// words the game reads, and what it passes over
	CHECK(package_tool::GameReads("area 1 endarea"));
	CHECK_FALSE(package_tool::GameReads("// a comment\n \t\n"));
}

TEST_CASE("a save tells the author of the words the game reads to no effect, kept in a comment, and of what stays text") {
	NewestScratch const folder{"notes"};
	world_source_checks::Register();
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, "event Ev_Twice multiple 0 none Ev_Set condition porpbaility 0.9 randomdelay 15 endevent\n", false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder.path / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	CHECK(document.Notes().Empty());
	REQUIRE(document.SaveNewest() == "");
	auto const &[passed, readOtherwise, texts]{document.Notes()};
	CHECK(texts.empty());
	CHECK(readOtherwise.empty());
	REQUIRE(passed.size() == 2);
	CHECK(passed.front().find("Ev_Twice") != std::string::npos);
	CHECK(passed.front().find("porpbaility") != std::string::npos);
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs.front().text.find("porpbaility 0.9") < read.runs.front().text.find("event "));
	// a save after it, with nothing made anew, has none to tell
	REQUIRE(document.DeleteRecord(recordOf(document, "Ev_Twice")) == "");
	CHECK(document.Save() == "");
	CHECK(document.Notes().Empty());
}

TEST_CASE("the comment box takes comments alone, and a line end is put where a comment or a statement would run into the next") {
	std::string comments{"\n// a note"};
	CHECK(package_tool::MendComments(comments).empty());
	CHECK(comments == "\n// a note\n");
	for (std::string fine : {"", "\r\n", "/* a */ // b\n", "\t/* two\nlines */"}) {
		auto const before{fine};
		CHECK(package_tool::MendComments(fine).empty());
		CHECK(fine == before);
	}
	for (std::string wrong : {"a note", "// a\nb\n", "/* open", "/*/"})
		CHECK_FALSE(package_tool::MendComments(wrong).empty());

	for (auto const newest : {false, true}) {
		CAPTURE(newest);
		NewestScratch const folder{newest ? "comment_records" : "comment_text"};
		auto const path{writeOld(folder.path, true)};
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07").empty());
		if (newest)
			REQUIRE(document.SaveNewest() == "");
		auto const count{document.Records().Records().size()};
		std::vector<std::string> warnings;
		// a comment without its line end, and the box emptied: the statement stays one of its own
		for (auto const *const lead : {"// my note", ""}) {
			CAPTURE(lead);
			auto record{document.ShownRecord(recordOf(document, "Ev_Set"))};
			record.lead = lead;
			REQUIRE(document.EditRecord(recordOf(document, "Ev_Set"), record, warnings) == "");
			CHECK(document.Records().Records().size() == count);
			CHECK(document.Records().Find("Ev_Log").has_value());
			CHECK(document.Records().Find("Ev_Open").has_value());
		}
		// a text in the box and an end word as a value are refused, and change nothing
		auto record{document.ShownRecord(recordOf(document, "Ev_Set"))};
		record.lead = "my note\n";
		CHECK(document.EditRecord(recordOf(document, "Ev_Set"), record, warnings) != "");
		record = document.ShownRecord(recordOf(document, "Ev_Log"));
		record.values.front() = world_source_record::TextValue("endevent");
		CHECK(document.EditRecord(recordOf(document, "Ev_Log"), record, warnings) != "");
		CHECK(document.Records().Records().size() == count);
	}
}

TEST_CASE("a record deleted leaves the comment on the line of the statement before it") {
	NewestScratch const folder{"delete_comment"};
	auto const path{writeOld(folder.path, true)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	REQUIRE(document.SaveNewest() == "");
	std::vector<std::string> warnings;
	auto log{document.ShownRecord(recordOf(document, "Ev_Log"))};
	log.lead = " // about the area\n// its own\n";
	REQUIRE(document.EditRecord(recordOf(document, "Ev_Log"), log, warnings) == "");
	REQUIRE(document.DeleteRecord(recordOf(document, "Ev_Log")) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text.find("// about the area\n") != std::string::npos);
	CHECK(read.runs[0].text.find("// its own") == std::string::npos);
	CHECK(read.runs[0].text.find("Ev_Log logvalues") == std::string::npos);
}

TEST_CASE("a comment glued to an end word stays glued to it when the record after it is edited, among the records too") {
	NewestScratch const folder{"glued"};
	auto const path{writeOld(folder.path, true)};
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "event Ev_One logvalues 0 Cell_A endevent// about one\nevent Ev_Two logvalues 0 Cell_A endevent/* two */event Ev_Three logvalues 0 Cell_A endevent\n";
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	REQUIRE(document.SaveNewest() == "");
	REQUIRE(document.HoldsRecords());
	std::vector<std::string> warnings;
	for (auto const *const name : {"Ev_Two", "Ev_Three"}) {
		auto record{document.ShownRecord(recordOf(document, name))};
		record.values[1] = world_source_record::RealValue(2.0);
		REQUIRE(document.EditRecord(recordOf(document, name), record, warnings) == "");
	}
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == "event Ev_One logvalues 0 Cell_A endevent// about one\nevent Ev_Two logvalues 2 Cell_A endevent/* two */event Ev_Three logvalues 2 Cell_A endevent\n");
}

TEST_CASE("a statement without an end word ends after its last word, though an earlier one is the same") {
	world_source_checks::Register();
	std::string const text{"rotate 0 0 0\nnode -1 0 Cell_A memcell 0 0 0 t 1 2 none endmemcell\nrotate 0 0 0\n"};
	std::vector<package_tool::EventSource> const sources{{0, text}};
	package_tool::RecordIndex const index{sources};
	CHECK(index.Unplaced().empty());
	REQUIRE(index.Records().size() == 3);
	auto const written{[&text](package_tool::RecordEntry const &entry) { return text.substr(entry.begin, entry.end - entry.begin); }};
	CHECK(written(index.Records()[0]) == "rotate 0 0 0");
	CHECK(written(index.Records()[1]).ends_with("node -1 0 Cell_A memcell 0 0 0 t 1 2 none endmemcell"));
	CHECK(written(index.Records()[1]).find("0 0\nnode") == std::string::npos);
	CHECK(written(index.Records()[2]).ends_with("rotate 0 0 0"));
}

TEST_CASE("the files of a package before its version changed stay whole beside it, whatever is saved later") {
	NewestScratch const folder{"kept"};
	auto const path{writeOld(folder.path, true)};
	std::vector<fs::path> const files{path / "package.eu07", regionOf(path, 0), regionOf(path, firstRegion), regionOf(path, secondRegion)};
	std::vector<std::string> before;
	for (auto const &file : files)
		before.push_back(bytesOf(file));
	{
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07").empty());
		REQUIRE(document.SaveNewest() == "");
	}
	// opened again, one object changed
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07").empty());
	REQUIRE(document.DeleteRecord(recordOf(document, "Ev_Log")) == "");
	REQUIRE(document.Save() == "");
	// one folder has all of them as they were
	auto whole{0};
	for (auto const &beside : fs::directory_iterator{folder.path}) {
		if (beside.path() == path)
			continue;
		auto same{true};
		for (std::size_t file = 0; file < files.size(); ++file) {
			auto kept{beside.path() / files[file].lexically_relative(path)};
			kept += ".bak";
			same = same && bytesOf(kept) == before[file];
		}
		whole += same ? 1 : 0;
	}
	CHECK(whole == 1);
}

TEST_CASE("the name of a new file is one that isn't taken") {
	NewestScratch const folder{"free"};
	auto const base{folder.path / "map.eu07"};
	CHECK(package_tool::FreePath(base, ".bak") == folder.path / "map.eu07.bak");
	std::ofstream{folder.path / "map.eu07.bak"} << "1";
	CHECK(package_tool::FreePath(base, ".bak") == folder.path / "map.eu07-2.bak");
	std::ofstream{folder.path / "map.eu07-2.bak"} << "2";
	CHECK(package_tool::FreePath(base, ".bak") == folder.path / "map.eu07-3.bak");
}
