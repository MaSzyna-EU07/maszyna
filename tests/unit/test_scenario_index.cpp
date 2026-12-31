#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "launcher/scenery_scanner.h"
#include "utilities/parser.h"
#include "world/scenarioindex.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

// the index of a scenario for the starters (world/scenarioindex.h): the trainsets of the scenario and of the files it includes with
// trainsets, as the built-in launcher reads them, and the files the packages of its maps hold; the text of those files put back from
// them for a starter

namespace {

// a scenario with a trainset of its own, the maps it includes, and two files of consists, one included twice
std::string const testScenario{"//$n Test scenario\n"
                           "//$d The first line\n"
                           "//$d The second line\n"
                           "//$i test.jpg\n"
                           "//$l Tests\n"
                           "//$f pl inne/test/opis.txt The description\n"
                           "//$a\n"
                           "time 10:30 06:00 16:30 endtime\n"
                           "atmo 0.6 0.7 0.7 1000 3000 0.7 0.7 0.6 -1.2 endatmo\n"
                           "config movelight 172\n"
                           "scenario.weather.temperature 26 endconfig\n"
                           "include maps/track.scm end\n"
                           "include maps/template.inc 1 2 end\n"
                           "FirstInit\n"
                           "trainset Own_Train Track_A 12.5 30\n"
                           "//$o The train of the player\n"
                           "node -1 0 Loco1 dynamic pkp/EP07 ep07-1.dds EP07 0.0 headdriver 3.ab 0 enddynamic\n"
                           "endtrainset\n"
                           "include maps/consists.scm end\n"
                           "include maps/nothing.scm end\n"
                           "include maps\\Consists.scm end\n"
                           "include maps/gone.scm end\n"};

// line ends of both kinds, a loose vehicle, and vehicles with a load, parameters and a folder with a backslash
std::string const consists{"// the consists\r\n"
                           "trainset Decor1 Track_B 0 0 reversed\r\n"
                           "//$o A decoration\r\n"
                           "node -1 0 Wagon1 dynamic pkp/wagon skin.dds wagon 1.5 nobody 3 10 coal enddynamic\r\n"
                           "node -1 0 Wagon2 dynamic pkp\\wagon none wagon 0 nobody 0.x 0 enddynamic\r\n"
                           "endtrainset\n"
                           "node -1 0 Car dynamic cars/car none car 0 nobody 0 0 enddynamic\n"
                           "trainset Decor2 Track_C -3 0\n"
                           "endtrainset\n"};

std::string const gone{"trainset Gone1 Track_D 1 0\nnode -1 0 Gone dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};

std::map<std::string, std::string, std::less<>> const files{
    {"test.scn", testScenario}, {"maps/track.scm", "node -1 0 rail track normal 100 1.435 0.2 10 20 0 1 flat vis none\n"}, {"maps/consists.scm", consists}, {"maps/nothing.scm", "// nothing\n"}};

auto const readFile{[](std::string const &name, std::string &bytes) {
	if (auto const found{files.find(name == "maps/Consists.scm" ? std::string{"maps/consists.scm"} : name)}; found != files.end()) {
		bytes = found->second;
		return true;
	}
	return false;
}};

// the working folder of the test, and back to the one before
class WorkingFolder {
  public:
	explicit WorkingFolder(std::filesystem::path const &folder) { std::filesystem::current_path(folder); }
	~WorkingFolder() {
		std::error_code error;
		std::filesystem::current_path(before, error);
	}
	WorkingFolder(WorkingFolder const &) = delete;
	WorkingFolder &operator=(WorkingFolder const &) = delete;

  private:
	std::filesystem::path before{std::filesystem::current_path()};
};

// the trainsets of the index of the file, as the launcher keeps them
void checkScanned(std::vector<trainset_desc> const &scanned, std::vector<scenario_index::Trainset> const &indexed) {
	REQUIRE(scanned.size() == indexed.size());
	for (std::size_t i = 0; i < indexed.size(); ++i) {
		auto const &expected{indexed[i]};
		auto const &trainset{scanned[i]};
		CHECK(trainset.file_bounds.first == expected.firstLine);
		CHECK(trainset.file_bounds.second == expected.lastLine);
		CHECK(trainset.name == expected.name);
		CHECK(trainset.track == expected.track);
		CHECK(trainset.offset == expected.offset);
		CHECK(trainset.velocity == expected.velocity);
		CHECK(trainset.reversed == expected.reversed);
		CHECK(trainset.description == expected.description);
		REQUIRE(trainset.vehicles.size() == expected.vehicles.size());
		for (std::size_t j = 0; j < expected.vehicles.size(); ++j) {
			auto const &vehicle{trainset.vehicles[j]};
			CHECK(vehicle.name == expected.vehicles[j].name);
			CHECK(vehicle.drivertype == expected.vehicles[j].driver);
			CHECK(vehicle.offset == expected.vehicles[j].offset);
			CHECK(vehicle.loadtype == expected.vehicles[j].loadType);
			CHECK(vehicle.loadcount == expected.vehicles[j].loadCount);
			CHECK(vehicle.coupling == expected.vehicles[j].coupling);
			CHECK(vehicle.params == expected.vehicles[j].parameters);
		}
	}
}

} // namespace

TEST_CASE("the index of a scenario lists its trainsets and those of the files it includes, as the launcher reads them") {
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", readFile, {"maps/track.scm", "maps/consists.scm", "maps/track.scm"}, nullptr, index).empty());

	CHECK(index.scenario == "test.scn");
	// the files the packages hold, once each, in order
	CHECK(index.held == std::vector<std::string>{"maps/consists.scm", "maps/track.scm"});
	// the scenario's own trainset first, then those of the file of consists
	REQUIRE(index.trainsets.size() == 3);
	auto const &own{index.trainsets[0]};
	CHECK(own.file == "test.scn");
	CHECK(own.firstLine == 15);
	CHECK(own.name == "own_train");
	CHECK(own.track == "track_a");
	CHECK(own.offset == 12.5f);
	CHECK(own.velocity == 30.f);
	CHECK(own.description == "The train of the player");
	REQUIRE(own.vehicles.size() == 1);
	CHECK(own.vehicles[0] == scenario_index::Vehicle{"Loco1", "pkp/EP07", "ep07-1.dds", "EP07", 0.f, "headdriver", 3, "ab", 0, "none"});

	auto const &decoration{index.trainsets[1]};
	CHECK(decoration.file == "maps/consists.scm");
	CHECK(decoration.firstLine == 2);
	CHECK(decoration.name == "decor1");
	CHECK(decoration.reversed);
	CHECK(decoration.description == "A decoration");
	REQUIRE(decoration.vehicles.size() == 2);
	CHECK(decoration.vehicles[0] == scenario_index::Vehicle{"Wagon1", "pkp/wagon", "skin.dds", "wagon", 1.5f, "nobody", 3, "", 10, "coal"});
	CHECK(decoration.vehicles[1] == scenario_index::Vehicle{"Wagon2", "pkp\\wagon", "none", "wagon", 0.f, "nobody", 0, "x", 0, "none"});
	CHECK(index.trainsets[2].name == "decor2");
	CHECK(index.trainsets[2].offset == -3.f);
	CHECK(index.trainsets[2].vehicles.empty());

	// the marks of the scenario file, as written
	REQUIRE(index.marks.size() == 8);
	CHECK(index.marks[0] == scenario_index::Mark{1, "n Test scenario"});
	CHECK(index.marks[6] == scenario_index::Mark{7, "a"});
	CHECK(index.marks[7] == scenario_index::Mark{16, "o The train of the player"});

	// read back from its text, the same
	scenario_index::Index read;
	REQUIRE(scenario_index::Parse(scenario_index::Text(index), read).empty());
	CHECK(read == index);
	CHECK(scenario_index::Text(index).find("statement\t") == std::string::npos);
	CHECK(scenario_index::Text(index).find("text\t") == std::string::npos);

	// a starter's text: the statements of the scenario file as written, and the files of consists whole, each once, as the scenario
	// names them, put back from the files; not those with no trainset. read back, the same index
	auto const starter{scenario_index::StarterText(index, readFile)};
	CHECK(starter.find("statement\t8\ttime 10:30 06:00 16:30 endtime\n"
	                   "statement\t9\tatmo 0.6 0.7 0.7 1000 3000 0.7 0.7 0.6 -1.2 endatmo\n"
	                   "statement\t10\tconfig movelight 172 scenario.weather.temperature 26 endconfig\n") != std::string::npos);
	CHECK(starter.ends_with(std::format("text\tmaps/consists.scm\t{}\n{}\n", consists.size(), consists)));
	CHECK(starter.find("text\t") == starter.rfind("text\t"));
	REQUIRE(scenario_index::Parse(starter, read).empty());
	CHECK(read == index);
}

TEST_CASE("the launcher reads of a file what the index holds of it") {
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", readFile, {}, nullptr, index).empty());

	// the scenario file, and the file of consists as a scenario of its own, for the launcher to read
	test::scratch_folder const folder{"scenario_index_launcher"};
	folder.write("scenery/test.scn", testScenario);
	folder.write("scenery/consists.scn", consists);
	ui::vehicles_bank bank;
	scenery_scanner scanner{bank};
	{
		WorkingFolder const working{folder.root()};
		scanner.scan();
	}
	REQUIRE(scanner.Scenarios().size() == 2);
	auto const &scanned{scanner.Scenarios()[1]};
	CHECK(scanned.path == std::filesystem::path{"test.scn"});
	CHECK(scanned.name == "Test scenario");
	CHECK(scanned.description == "The first line\nThe second line\n");
	CHECK(scanned.image_path == "scenery/images/test.jpg");
	CHECK(scanned.category == "Tests");
	REQUIRE(scanned.links.size() == 1);
	CHECK(scanned.links[0] == std::pair<std::string, std::string>{"inne/test/opis.txt", " The description"});
	checkScanned(scanned.trainsets, std::vector<scenario_index::Trainset>(index.trainsets.begin(), index.trainsets.begin() + 1));
	checkScanned(scanner.Scenarios()[0].trainsets, std::vector<scenario_index::Trainset>(index.trainsets.begin() + 1, index.trainsets.end()));
}

TEST_CASE("the launcher lists the scenarios of one group together, whatever the line ends of their files") {
	std::string crlf;
	for (auto const character : testScenario)
		crlf += character == '\n' ? std::string{"\r\n"} : std::string{character};
	test::scratch_folder const folder{"scenario_index_line_ends"};
	folder.write("scenery/crlf.scn", crlf);
	folder.write("scenery/lf.scn", testScenario);
	ui::vehicles_bank bank;
	scenery_scanner scanner{bank};
	{
		WorkingFolder const working{folder.root()};
		scanner.scan();
	}
	REQUIRE(scanner.Scenarios().size() == 2);
	REQUIRE(scanner.Categories().size() == 1);
	CHECK(scanner.Categories().begin()->first == "Tests");
	CHECK(scanner.Categories().begin()->second.size() == 2);

	// the rest of what the lines say is the same too
	auto const &first{scanner.Scenarios()[0]};
	auto const &second{scanner.Scenarios()[1]};
	CHECK(first.name == second.name);
	CHECK(first.description == second.description);
	CHECK(first.image_path == second.image_path);
	CHECK(first.links == second.links);
	REQUIRE(first.trainsets.size() == 1);
	REQUIRE(second.trainsets.size() == 1);
	CHECK(first.trainsets[0].description == "The train of the player");
	CHECK(second.trainsets[0].description == "The train of the player");
}

TEST_CASE("the launcher keeps the empty lines of a description, whatever the line ends of the file") {
	test::scratch_folder const folder{"scenario_index_empty_lines"};
	folder.write("scenery/crlf.scn", "//$d The first paragraph\r\n//$d \r\n//$d The second one\r\n//$n \r\n");
	folder.write("scenery/lf.scn", "//$d The first paragraph\n//$d \n//$d The second one\n//$n \n");
	ui::vehicles_bank bank;
	scenery_scanner scanner{bank};
	{
		WorkingFolder const working{folder.root()};
		scanner.scan();
	}
	REQUIRE(scanner.Scenarios().size() == 2);
	CHECK(scanner.Scenarios()[0].description == "The first paragraph\n\nThe second one\n");
	CHECK(scanner.Scenarios()[1].description == "The first paragraph\n\nThe second one\n");
	CHECK(scanner.Scenarios()[0].name.empty());
}

TEST_CASE("a file of consists that isn't there keeps its trainsets from the index written before") {
	// the index written while the file was there, which the scenario named otherwise then
	auto const withGone{[](std::string const &name, std::string &bytes) {
		if (name != "MAPS/Gone.scm")
			return readFile(name, bytes);
		bytes = gone;
		return true;
	}};
	std::string renamed{testScenario};
	renamed.replace(renamed.find("maps/gone.scm"), 13, "MAPS\\Gone.scm");
	auto const before{[&withGone, &renamed](std::string const &name, std::string &bytes) {
		if (name != "test.scn")
			return withGone(name, bytes);
		bytes = renamed;
		return true;
	}};
	scenario_index::Index earlier;
	REQUIRE(scenario_index::Make("test.scn", before, {}, nullptr, earlier).empty());
	REQUIRE(earlier.trainsets.size() == 4);
	CHECK(earlier.trainsets[3].file == "MAPS\\Gone.scm");

	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", readFile, {}, &earlier, index).empty());
	REQUIRE(index.trainsets.size() == 4);
	CHECK(index.trainsets[3].file == "maps/gone.scm");
	CHECK(index.trainsets[3].name == "gone1");
	CHECK(index.trainsets[3].vehicles == earlier.trainsets[3].vehicles);
	// a starter gets no text of it, which can't be read
	CHECK(scenario_index::StarterText(index, readFile).find("text\tmaps/gone.scm") == std::string::npos);

	// with no scenario file, no index
	scenario_index::Index none;
	CHECK_FALSE(scenario_index::Make("other.scn", readFile, {}, nullptr, none).empty());
}

TEST_CASE("the file of the index is read back, a later key passed over and a newer version refused") {
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", readFile, {"maps/track.scm"}, nullptr, index).empty());
	CHECK(scenario_index::FileName("scenery/", "l61+l144_tlk.scn") == "scenery/source/l61+l144_tlk.scenario.eu07");

	test::scratch_folder const folder{"scenario_index_file"};
	std::filesystem::path const file{scenario_index::FileName(folder.path(), "test.scn")};
	REQUIRE(scenario_index::Write(file, index).empty());
	scenario_index::Index read;
	REQUIRE(scenario_index::Read(file, read).empty());
	CHECK(read == index);

	scenario_index::Index later;
	CHECK(scenario_index::Parse("version\t1\nscenario\ttest.scn\nfuture\tsomething\nheld\tmaps/track.scm\n", later).empty());
	CHECK(later.held == std::vector<std::string>{"maps/track.scm"});
	CHECK(scenario_index::Parse("version\t2\nscenario\ttest.scn\n", later) == "the index is of version 2, newer than this build reads (1)");
	CHECK_FALSE(scenario_index::Parse("version\t1\ntext\tmaps/a.scm\t100\nshort\n", later).empty());
	CHECK_FALSE(scenario_index::Read(folder.path("none.scenario.eu07"), later).empty());
}

TEST_CASE("the names of the logic go through both forms of the index, and not into the text a starter reads") {
	using enum scenario_index::NameKind;
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", readFile, {"maps/track.scm"}, nullptr, index).empty());
	index.names = {{track, "t1", 0x80001234ULL}, {memoryCell, "cell_a", 0}, {model, "sem1", 7, true},
	               {sound, "horn", 8}, {event, "ev:1", 9}, {launcher, "l1", 10}, {traction, "p1", 11}};

	scenario_index::Index decoded;
	REQUIRE(scenario_index::Decode(scenario_index::Bytes(index), decoded).empty());
	CHECK(decoded == index);

	auto const text{scenario_index::Text(index)};
	CHECK(text.find("name\ttrack\t2147488308\t0\tt1\n") != std::string::npos);
	CHECK(text.find("name\tmodel\t7\t1\tsem1\n") != std::string::npos);
	scenario_index::Index parsed;
	REQUIRE(scenario_index::Parse(text, parsed).empty());
	CHECK(parsed == index);
	CHECK(scenario_index::StarterText(index, readFile).find("name\t") == std::string::npos);
	CHECK_FALSE(scenario_index::Parse("version\t1\nscenario\ttest.scn\nname\tbridge\t0\t0\tb1\n", parsed).empty());
}

namespace {

// the task of the driver in two languages, with a quote mark, two lines and what would be a keyword outside of the quotes in it, and the
// letters of the code page of the data (0xB3, a Polish l with a stroke)
std::string const assignment{"assignment\n"
                             "pl \"Zg\xB3o\x9C \\\"gotowy\\\" do endtrainset\n\n1. [D] Kierunek\" // by the player\n"
                             "en \"Report \\\"ready\\\"\"\n"
                             "endassignment"};

std::string trainsetWith(std::string const &beforeVehicles, std::string const &amongVehicles, std::string const &afterVehicles) {
	return "trainset none Start 1 0\n" + beforeVehicles + "node -1 0 Loco dynamic pkp/303e loco.dds 303e 0.0 headdriver 3 0 enddynamic\n" + amongVehicles +
	       "node -1 0 Car dynamic pkp/wagon car wagon 0.0 nobody 0 0 enddynamic\n" + afterVehicles + "endtrainset\n";
}

// the texts of the assignment of the trainset by their languages, read as the loader of the scenery reads them
// (state_serializer::deserialize_assignment())
std::map<std::string, std::string, std::less<>> assignmentTexts(std::string const &trainset) {
	std::map<std::string, std::string, std::less<>> texts;
	cParser parser{trainset, cParser::buffer_TEXT};
	for (auto token{parser.getToken<std::string>()}; false == token.empty() && token != "endtrainset"; token = parser.getToken<std::string>()) {
		if (token != "assignment")
			continue;
		for (auto language{parser.getToken<std::string>()}; false == language.empty() && language != "endassignment"; language = parser.getToken<std::string>())
			texts.try_emplace(language, parser.getToken<std::string>());
	}
	return texts;
}

std::shared_ptr<ui::vehicle_desc> vehicleWithSkin(ui::vehicles_bank &bank, std::string const &path, std::string_view const name) {
	auto vehicle{std::make_shared<ui::vehicle_desc>()};
	vehicle->path = std::filesystem::path{path};
	auto skin{std::make_shared<ui::skin_set>()};
	skin->vehicle = vehicle;
	skin->skin = name;
	vehicle->matching_skinsets.push_back(skin);
	bank.vehicles.try_emplace(vehicle->path, vehicle);
	return vehicle;
}

// the scenario the launcher reads of the text
scenery_desc scannedScenario(ui::vehicles_bank &bank, std::string const &text) {
	test::scratch_folder const folder{"scenario_index_assignment"};
	folder.write("scenery/test.scn", text);
	scenery_scanner scanner{bank};
	WorkingFolder const working{folder.root()};
	scanner.scan();
	REQUIRE(scanner.Scenarios().size() == 1);
	return scanner.Scenarios().front();
}

} // namespace

TEST_CASE("the launcher gives the game the assignment of a trainset in every language, wherever it stands in it") {
	ui::vehicles_bank bank;
	vehicleWithSkin(bank, "pkp/303e/303e", "loco");
	vehicleWithSkin(bank, "pkp/wagon/wagon", "car");

	auto const section{assignment + "\n"};
	for (auto const &trainset : {trainsetWith(section, "", ""), trainsetWith("", section, ""), trainsetWith("", "", section)}) {
		CAPTURE(trainset);
		auto const written{assignmentTexts(trainset)};
		REQUIRE(written.size() == 2);
		CHECK(written.at("en") == "Report \"ready\"");

		// the one after it is read as well, and has no assignment
		auto const scenario{scannedScenario(bank, trainset + trainsetWith("", "", ""))};
		REQUIRE(scenario.trainsets.size() == 2);
		auto const &scanned{scenario.trainsets[0]};
		REQUIRE(scanned.vehicles.size() == 2);
		CHECK(scanned.vehicles[1].name == "Car");
		CHECK(scenario.trainsets[1].vehicles.size() == 2);
		CHECK(scenario.trainsets[1].assignment.empty());
		CHECK(trainset_statement(scenario.trainsets[1]).find("assignment") == std::string::npos);

		auto const statement{trainset_statement(scanned)};
		CHECK(assignmentTexts(statement) == written);
		CHECK(statement.ends_with("endassignment\nendtrainset\n"));
		// the rest of the trainset is what it was, and what the launcher gives reads back the same
		auto const again{scenario_index::ReadText(statement, "test.scn")};
		REQUIRE(again.trainsets.size() == 1);
		CHECK(again.trainsets[0].track == "start");
		CHECK(again.trainsets[0].vehicles.size() == 2);
		CHECK(again.trainsets[0].assignment == section);
	}
}

TEST_CASE("the assignment stays with a trainset whose vehicles the player changed in the launcher") {
	ui::vehicles_bank bank;
	vehicleWithSkin(bank, "pkp/303e/303e", "loco");
	vehicleWithSkin(bank, "pkp/wagon/wagon", "car");
	auto const text{trainsetWith("", "", assignment + "\n")};
	auto scenario{scannedScenario(bank, text)};
	REQUIRE(scenario.trainsets.size() == 1);
	auto &trainset{scenario.trainsets[0]};
	REQUIRE(trainset.vehicles.size() == 2);

	trainset.vehicles.pop_back();
	trainset.vehicles[0].name = "Other";
	trainset.reversed = true;
	auto const statement{trainset_statement(trainset)};
	CHECK(statement.find("node -1 0 Other dynamic") != std::string::npos);
	CHECK(statement.find("Car") == std::string::npos);
	CHECK(assignmentTexts(statement) == assignmentTexts(text));
}

TEST_CASE("the index of a scenario leaves the assignments to its files") {
	auto const text{trainsetWith("", "", assignment + "\n")};
	auto const read{[&text](std::string const &, std::string &bytes) {
		bytes = text;
		return true;
	}};
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("test.scn", read, {}, nullptr, index).empty());
	REQUIRE(index.trainsets.size() == 1);
	CHECK(index.trainsets[0].assignment.empty());
	// the trainset goes on past the assignment: it's longer than one without it by the lines of the section
	auto const without{scenario_index::ReadText(trainsetWith("", "", ""), "test.scn")};
	REQUIRE(without.trainsets.size() == 1);
	CHECK(index.trainsets[0].lastLine == without.trainsets[0].lastLine + std::ranges::count(assignment + "\n", '\n'));
	scenario_index::Index back;
	REQUIRE(scenario_index::Decode(scenario_index::Bytes(index), back).empty());
	CHECK(back == index);

	// a section the file ends in isn't kept
	auto const broken{scenario_index::ReadText("trainset none Start 1 0\nassignment\npl \"Text\"\n", "test.scn")};
	REQUIRE(broken.trainsets.size() == 1);
	CHECK(broken.trainsets[0].assignment.empty());
}

TEST_CASE("the launcher gives the game a vehicle whose skin it doesn't know as the scenario has it") {
	ui::vehicles_bank bank;
	vehicleWithSkin(bank, "pkp/wagon/wagon", "car");
	vehicleWithSkin(bank, "pkp/su46/303d2", "303d-011");
	auto const scenario{scannedScenario(bank, "trainset none Start 1 0\n"
	                                          // a skin of another type of the vehicle, no skin, and a vehicle which isn't in the bank
	                                          "node -1 0 Loco dynamic pkp\\SU46 303d-041 303D2 0.0 headdriver 99.BR 0 enddynamic\n"
	                                          "node -1 0 Second dynamic pkp/su46 none 303d2 0.0 nobody 3 0 enddynamic\n"
	                                          "node -1 0 Boat dynamic river/boat none boat 0.0 passenger 3 0 enddynamic\n"
	                                          "node -1 0 Car dynamic pkp/wagon Car.dds wagon -1 nobody 0 20 Passengers enddynamic\n"
	                                          "endtrainset\n")};
	REQUIRE(scenario.trainsets.size() == 1);
	auto trainset{scenario.trainsets[0]};
	auto const again{scenario_index::ReadText(trainset_statement(trainset), "test.scn")};
	REQUIRE(again.trainsets.size() == 1);
	auto const &vehicles{again.trainsets[0].vehicles};
	REQUIRE(vehicles.size() == 4);

	CHECK(vehicles[0].name == "Loco");
	CHECK(vehicles[0].folder == "pkp\\SU46");
	CHECK(vehicles[0].skin == "303d-041");
	CHECK(vehicles[0].mmd == "303D2");
	CHECK(vehicles[0].driver == "headdriver");
	CHECK(vehicles[0].coupling == 99);
	CHECK(vehicles[0].parameters == "BR");
	CHECK(vehicles[1].skin == "none");
	CHECK(vehicles[2].folder == "river/boat");
	CHECK(vehicles[2].driver == "passenger");
	// one of the bank goes by its names there, with its load and the way it's turned
	CHECK(vehicles[3].skin == "car");
	CHECK(vehicles[3].offset == -1.f);
	CHECK(vehicles[3].loadCount == 20);
	CHECK(vehicles[3].loadType == "passengers");

	// a skin chosen by the player takes the place of the one of the file
	trainset.vehicles[0].skin = trainset.vehicles[0].vehicle->matching_skinsets.front();
	auto const changed{scenario_index::ReadText(trainset_statement(trainset), "test.scn")};
	REQUIRE(changed.trainsets.size() == 1);
	REQUIRE(changed.trainsets[0].vehicles.size() == 4);
	CHECK(changed.trainsets[0].vehicles[0].skin == "303d-011");
	CHECK(changed.trainsets[0].vehicles[0].folder == "pkp/su46");
}

TEST_CASE("the launcher keeps the whole name of a vehicle with a dot in it") {
	ui::vehicles_bank bank;
	vehicleWithSkin(bank, "cd/9-107_v1/9-107.4", "wagon");
	auto const scenario{scannedScenario(bank, "trainset none Start 1 0\nnode -1 0 Car dynamic cd/9-107_v1 wagon 9-107.4 0.0 nobody 0 0 enddynamic\nendtrainset\n")};
	REQUIRE(scenario.trainsets.size() == 1);
	REQUIRE(scenario.trainsets[0].vehicles.size() == 1);
	CHECK(scenario.trainsets[0].vehicles[0].skin != nullptr);
	CHECK(trainset_statement(scenario.trainsets[0]).find(" dynamic cd/9-107_v1 wagon 9-107.4 ") != std::string::npos);
}

TEST_CASE("the couplings which aren't parted when shunting stay so in what the launcher gives the game") {
	ui::vehicles_bank bank;
	vehicleWithSkin(bank, "pkp/303e/303e", "loco");
	auto const scenario{scannedScenario(bank, "trainset none Start 1 0\nnode -1 0 Loco dynamic pkp/303e loco 303e 0.0 headdriver -63.bg 0 enddynamic\nendtrainset\n")};
	REQUIRE(scenario.trainsets.size() == 1);
	REQUIRE(scenario.trainsets[0].vehicles.size() == 1);
	// 63 and the one of not being parted, as the loader makes of -63
	CHECK(scenario.trainsets[0].vehicles[0].coupling == 191);
	CHECK(trainset_statement(scenario.trainsets[0]).find(" 191.bg ") != std::string::npos);
}
