#include "doctest.h"
#include "scratch.h"
#include "scene/heightmapterrain.h"
#include "world/budgetcategory.h"
#include "world/scenerymerge.h"
#include "world/scenerymergeground.h"
#include "world/worldsource.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

// two sceneries of the binary format joined into a new one (world/scenerymerge.h)

namespace {

using scenery_merge::Options;
using scenery_merge::Report;
using scenery_merge::Scenery;

std::string track(std::string const &name, glm::dvec3 const &from, glm::dvec3 const &to, std::string const &attributes = {}) {
	return std::format("node -1 0 {} track normal {} 1.435 0.25 25 20 0 flat vis rail 4 bed 0.2 0.5 1.1 {} {} {} 0 0 0 0 0 0 0 {} {} {} 0 0 {} endtrack\n", name, glm::distance(from, to), from.x, from.y, from.z, to.x,
	                   to.y, to.z, attributes);
}

// a scenery of the binary format alone: its one map in a package, its scenario stored
void makeScenery(test::scratch_folder const &folder, std::string const &name, std::string const &marks, std::string const &map, std::string const &scenario, std::map<std::string, budget_category::Category, std::less<>> const &categories = {}, std::string_view const model = {}) {
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	world_source::package package;
	package.file = folder.path() + name + "/map.scm";
	package.stands_for = std::format("include {}/map.scm end", name);
	package.files = {package.file};
	package.stamps.emplace_back();
	package.runs.emplace_back(0, "rotate 0 0 0\n" + map, false, package.file);
	package.categories = categories;
	package.model = model;
	package.binary = true;
	package.newest = true;
	auto const stored{world_source::PackageFolder(folder.path(), package)};
	REQUIRE(world_source::write(stored, package).empty());
	world_source::write_counts counts;
	auto const text{marks + package.stands_for + "\n" + scenario};
	auto const file{world_source::StoredFileName(folder.path(), folder.path() + name + ".scn")};
	REQUIRE(world_source::StoreScenario(file, name + ".scn", text, {{stored.substr(folder.path().size()), package.stands_for}}, counts, world_source::StoredRecords::newest).empty());
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
}

Scenery read(test::scratch_folder const &folder, std::string const &name) {
	Scenery scenery;
	auto const failure{scenery.Read(folder.path(), name)};
	INFO(failure);
	REQUIRE(failure.empty());
	return scenery;
}

std::map<std::string, std::string, std::less<>> filesOf(test::scratch_folder const &folder, std::string_view const part) {
	std::map<std::string, std::string, std::less<>> files;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{folder.root()}) {
		if (std::string bytes; entry.is_regular_file() && entry.path().generic_string().find(part) != std::string::npos && world_source::ReadBytes(entry.path().generic_string(), bytes))
			files.try_emplace(entry.path().generic_string(), std::move(bytes));
	}
	return files;
}

// the text of the new scenario with the text of its map in it
struct Joined {
	std::string scenario;
	std::string map;
};
Joined make(test::scratch_folder const &folder, Scenery const &base, Scenery const &added, Options options, Report &report) {
	options.result = "joined.scn";
	auto const failure{scenery_merge::Make(base, added, options, report)};
	INFO(failure);
	REQUIRE(failure.empty());
	Joined joined;
	auto const stored{world_source::StoredFileName(folder.path(), folder.path() + "joined.scn")};
	REQUIRE(world_source::ReadStoredFile(stored, joined.scenario));
	std::vector<world_source::stored_run> runs;
	REQUIRE(world_source::StoredScenarioRuns(stored, runs).empty());
	REQUIRE(runs.size() == 1);
	REQUIRE(world_source::read(folder.path() + runs.front().folder, joined.map).empty());
	CHECK(joined.scenario.find(world_source::LfLineEnds(runs.front().standsFor)) != std::string::npos);
	return joined;
}

bool holds(std::string_view const text, std::string_view const part) { return text.find(part) != std::string_view::npos; }

bool lineEndsAt(Scenery const &scenery, glm::dvec3 const &place) {
	return std::ranges::any_of(scenery.Lines(), [&place](scenery_merge::TrackLine const &line) { return glm::distance(line.points.front(), place) < 0.01 || glm::distance(line.points.back(), place) < 0.01; });
}

constexpr auto scenarioTail{"FirstInit\ntrainset rozklad t1 10 0\nnode -1 0 loko dynamic PKP/EU07_v1 303e 303e 0 headdriver 0 0 enddynamic\nendtrainset\n"};

} // namespace

TEST_CASE("two sceneries on one grid are joined by the places of their zeros, the names both use changed in the added one") {
	test::scratch_folder const folder{"merge_grid"};
	folder.write("sem.inc", "origin (p2) (p3) (p4)\nrotate 0 (p5) 0\nnode 1000 0 (p1)_sem model 0 0 0 0 pkp/sem.t3d none endmodel\nendorigin\nrotate 0 0 0\nevent (p1)_s1 lights 0 (p1)_sem 1 endevent\n");
	auto const map{[](std::string const &own) {
		return std::format("{0}include sem.inc sem_a 3 1 50 180 end\nevent wjazd multiple 0 none sem_a_s1 odc:busy endevent\nevent odc:busy updatevalues 0 kom * 1 * endevent\n"
		                   "event lineinfo:PL-1#Sem updatevalues 0 kom * 1 * endevent\nevent lineinfo:PL-1#{1} updatevalues 0 kom * 1 * endevent\n"
		                   "node -1 0 kom memcell 1 2 3 x 0 0 none endmemcell\nnode 500 0 {1} model 20 0 30 0 dom.t3d none endmodel\n",
		                   track("t1", {0, 1, 0}, {0, 1, 100}, "event1 wjazd event2 lineinfo:PL-1#Sem isolated odc"), own);
	}};
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n//$n Pierwsza\n", map("dom_a"), std::string{"time 10:00 0 0 endtime\n"} + scenarioTail);
	makeScenery(folder, "b", "//$g PUWG1992 490 520\n//$n Druga\n", map("dom_b"), std::string{"time 20:00 0 0 endtime\nevent wlasny updatevalues 0 kom * 2 * endevent\n"} + scenarioTail);
	auto const before{filesOf(folder, "/")};
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	auto const suggestion{scenery_merge::Suggest(base, added)};
	CHECK(suggestion.match == scenery_merge::Match::grid);
	CHECK(suggestion.placement.shift == glm::dvec3{10000.0, 0.0, 20000.0});
	Options options;
	options.placement = suggestion.placement;
	Report report;
	auto const joined{make(folder, base, added, options, report)};
	CAPTURE(joined.map);
	CAPTURE(joined.scenario);
	// nothing of the two is changed
	for (auto const &[name, bytes] : before) {
		std::string now;
		REQUIRE(world_source::ReadBytes(name, now));
		CHECK(now == bytes);
	}
	// both maps, the added one at its place
	auto const result{read(folder, "joined.scn")};
	CHECK(lineEndsAt(result, {0, 1, 100}));
	CHECK(lineEndsAt(result, {10000, 1, 20100}));
	CHECK(holds(joined.map, "dom_a"));
	CHECK(holds(joined.map, "dom_b"));
	// the names and all that refers to them, those of the template too
	for (auto const *name : {" b_t1 ", " b_wjazd ", "include sem.inc b_sem_a ", " b_sem_a_s1", "b_odc:busy", " b_kom ", "isolated b_odc", "event1 b_wjazd", "event2 b_lineinfo:PL-1#Sem", "event b_lineinfo:PL-1#Sem ", "event lineinfo:PL-1#dom_b "})
		CHECK_MESSAGE(holds(joined.map, name), name);
	CHECK(holds(joined.map, "event wlasny updatevalues 0 b_kom"));
	// the scenario is that of the first, with the trains of both
	CHECK(holds(joined.scenario, "10:00"));
	CHECK_FALSE(holds(joined.scenario, "20:00"));
	CHECK(holds(joined.scenario, "//$n Pierwsza"));
	CHECK_FALSE(holds(joined.scenario, "Druga"));
	CHECK(holds(joined.scenario, "trainset rozklad t1 "));
	CHECK(holds(joined.scenario, "trainset rozklad b_t1 "));
	CHECK(joined.scenario.find("joined/") < joined.scenario.find("FirstInit"));
	CHECK(report.objects == 0);
	CHECK(report.sameTracks == 0);
	// no other under the name
	options.result = "joined.scn";
	CHECK_FALSE(scenery_merge::Make(base, added, options, report).empty());
}

TEST_CASE("the events bound by the name of a thing go with it, and one switched off by its name stays off") {
	test::scratch_folder const folder{"merge_bound"};
	auto const event{[](std::string const &name) { return std::format("event {} updatevalues 0 kom * 1 * endevent\n", name); }};
	auto const common{track("t1", {0, 0, 0}, {0, 0, 100}, "isolated odc") + "node -1 0 kom memcell 1 2 3 x 0 0 none endmemcell\nnode 500 0 brama model 20 0 30 0 brama.t3d none endmodel\n" + event("none_stary") + event("none+")};
	// an event of the base for a track the added scenery alone has
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", common + event("t2:event2"), "FirstInit\n");
	std::vector<std::string> const bound{"t1:event1", "t1:eventall0", "t1:forced+", "t1+", "t1-", "odc:inc", "odc:dec", "kom:sent", "brama.skrzydlo:done"};
	std::string own{track("t2", {50, 0, 0}, {50, 0, 100}) + event("t3+") + "event lista multiple 0 none none_stary t1+ endevent\n"};
	for (auto const &name : bound)
		own += event(name);
	makeScenery(folder, "b", "//$g PUWG1992 510 500\n", common + own, "FirstInit\n");
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	Options options;
	options.placement = scenery_merge::Suggest(base, added).placement;
	Report report;
	auto const joined{make(folder, base, added, options, report)};
	CAPTURE(joined.map);
	for (auto const &name : bound) {
		CHECK_MESSAGE(holds(joined.map, std::format("event b_{} ", name)), name);
		CHECK_FALSE_MESSAGE(holds(joined.map, std::format("event {} ", name)), name);
	}
	CHECK(holds(joined.map, " b_t2 "));
	CHECK(holds(joined.map, "event t2:event2 "));
	CHECK(holds(joined.map, "event t3+ "));
	CHECK(holds(joined.map, "event none_stary "));
	CHECK(holds(joined.map, "event none_b_stary "));
	CHECK(holds(joined.map, "multiple 0 none none_b_stary b_t1+ "));
	CHECK_FALSE(holds(joined.map, "b_none_"));
	// the word none itself is the name of nothing
	CHECK_FALSE(holds(joined.map, "b_none "));
}

TEST_CASE("the tracks both sceneries have stay in one of them, and what is on its land goes with them") {
	test::scratch_folder const folder{"merge_same"};
	std::string first;
	std::string second;
	// the first one runs from 0 to 1000 m, the second from 800 to 2000 m, 1 m to the side; each with a building by every track
	for (int part = 0; part < 10; ++part)
		first += std::format("{0}node 500 0 da{1} model 20 0 {2} 0 dom.t3d none endmodel\n", track(std::format("a{}", part), {0, 0, part * 100}, {0, 0, part * 100 + 100}), part, part * 100 + 50);
	for (int part = 8; part < 20; ++part)
		second += std::format("{0}node 500 0 db{1} model 21 0 {2} 0 dom.t3d none endmodel\n", track(std::format("b{}", part), {1, 0, part * 100}, {1, 0, part * 100 + 100}, part == 8 ? "event1 zgubione" : ""), part, part * 100 + 50);
	// a signal of the first by its last track, whose distant signal stands on the land of the second
	folder.write("sem.inc", "node 1000 0 (p1) model (p2) 0 (p3) 0 sem.t3d none endmodel\nevent (p1)_s1 multiple 0 none (p4)_os1 endevent\n");
	folder.write("tarcza.inc", "node 1000 0 (p1) model (p2) 0 (p3) 0 to.t3d none endmodel\nevent (p1)_os1 lights 0 (p1) 1 endevent\n");
	first += "include sem.inc sa 3 950 ta end\ninclude tarcza.inc ta 3 1100 end\ninclude tarcza.inc tb 3 1150 end\n";
	second += "event tor visible 0 db8 1 endevent\nevent oba multiple 0 none tor inne endevent\nevent inne updatevalues 0 k * 1 * endevent\nnode -1 0 k memcell 0 0 1900 x 0 0 none endmemcell\n";
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", first, "FirstInit\n");
	makeScenery(folder, "b", "//$g PUWG1992 500 500\n", second, "FirstInit\n");
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	Report report;
	auto const joined{make(folder, base, added, {}, report)};
	CAPTURE(joined.map);
	CHECK(report.sameTracks == 2);
	CHECK(report.objects == 3);
	for (auto const *name : {" b8 ", " b9 ", " db8 ", " db9 ", "event tor ", "tarcza.inc tb "})
		CHECK_FALSE_MESSAGE(holds(joined.map, name), name);
	for (auto const *name : {" a9 ", " da9 ", " b10 ", " db10 ", "event inne ", "sem.inc sa ", "tarcza.inc ta "})
		CHECK_MESSAGE(holds(joined.map, name), name);
	// the list without the event left out
	CHECK(holds(joined.map, "multiple 0 none inne"));
	// one line from end to end: the seam has a track of its own
	REQUIRE(report.joined.size() == 1);
	CHECK(report.apart.empty());
	auto const result{read(folder, "joined.scn")};
	CHECK(result.Ends().size() == 2);

	SUBCASE("with the land not divided everything of both stays") {
		std::filesystem::remove_all(folder.root() / "source/joined");
		for (auto const &[file, bytes] : filesOf(folder, "joined"))
			std::filesystem::remove(file);
		Options options;
		options.divide = false;
		auto const whole{make(folder, base, added, options, report)};
		CHECK(holds(whole.map, " b8 "));
		CHECK(holds(whole.map, " db8 "));
		CHECK(report.objects == 0);
	}
}

TEST_CASE("the budget categories of the models of both go into the new scenery, those of the base first") {
	using enum budget_category::Category;
	test::scratch_folder const folder{"merge_categories"};
	auto const model{[](std::string const &name, double const x) { return std::format("node 500 0 none model {} 0 30 0 {}.t3d none endmodel\n", x, name); }};
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", track("a1", {0, 0, 0}, {0, 0, 100}) + model("wspolny", 5) + model("wlasny", 6), "FirstInit\n", {{"wspolny", tree}, {"wlasny", person}});
	makeScenery(folder, "b", "//$g PUWG1992 510 500\n", track("b1", {0, 0, 0}, {0, 0, 100}) + model("wspolny", 5) + model("inny", 6), "FirstInit\n", {{"wspolny", bush}, {"inny", fence}});
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	Options options;
	options.placement = scenery_merge::Suggest(base, added).placement;
	Report report;
	static_cast<void>(make(folder, base, added, options, report));
	std::vector<world_source::stored_run> runs;
	REQUIRE(world_source::StoredScenarioRuns(world_source::StoredFileName(folder.path(), folder.path() + "joined.scn"), runs).empty());
	REQUIRE(runs.size() == 1);
	world_source::package made;
	REQUIRE(world_source::ReadPackage(folder.path() + runs.front().folder, made).empty());
	CHECK(made.categories == std::map<std::string, budget_category::Category, std::less<>>{{"wspolny", tree}, {"wlasny", person}, {"inny", fence}});
}

TEST_CASE("the model of the tracks doesn't go into the new scenery, which is said of the scenery that has one") {
	test::scratch_folder const folder{"merge_model"};
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", track("t1", {0, 1, 0}, {0, 1, 100}), scenarioTail);
	makeScenery(folder, "b", "//$g PUWG1992 490 520\n", track("t2", {0, 1, 0}, {0, 1, 100}), scenarioTail, {}, "a model");
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	for (auto const turn : {0.0, 90.0}) {
		Options options;
		options.placement = {{10000.0, 0.0, 20000.0}, turn};
		options.result = "joined.scn";
		Report report;
		REQUIRE(scenery_merge::Check(base, added, options, report).empty());
		REQUIRE(report.warnings.size() == 1);
		CHECK(report.warnings.front().Text().starts_with("the tracks of \"b.scn\" go into the new scenery without their model"));
	}
}

TEST_CASE("the ground of a scenery stays where the other one has a track but no ground of its own") {
	test::scratch_folder const folder{"merge_bare"};
	auto const triangle{[](std::string const &material, double const x, double const z, double const size) {
		std::string text{std::format("node -1 0 none triangles {}\n", material)};
		for (auto const &[right, up, end] : {std::tuple{0.0, 0.0, "end"}, std::tuple{size, 0.0, "end"}, std::tuple{0.0, size, "endtri"}})
			text += std::format("{} 0 {} 0 1 0 0 0 {}\n", x + right, z + up, end);
		return text;
	}};
	// the first has ground by the half of its track alone; both pieces of that of the second lie nearer to that track
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", track("a1", {0, 0, 0}, {0, 0, 1000}) + triangle("grunt_a", -100, 0, 400), "FirstInit\n");
	makeScenery(folder, "b", "//$g PUWG1992 500 500\n", track("b1", {600, 0, 0}, {600, 0, 1000}) + triangle("grunt_b", 10, 20, 60) + triangle("grunt_c", 10, 700, 60), "FirstInit\n");
	Report report;
	auto const joined{make(folder, read(folder, "a.scn"), read(folder, "b.scn"), {}, report)};
	CAPTURE(joined.map);
	CHECK(holds(joined.map, "grunt_a"));
	CHECK_FALSE(holds(joined.map, "grunt_b"));
	CHECK(holds(joined.map, "grunt_c"));
	CHECK(report.triangles == 1);
}

TEST_CASE("a scenery not on the map is turned to join the end of a track, its templates and its catenary with it") {
	test::scratch_folder const folder{"merge_turn"};
	folder.write("sem.inc", "origin (p2) (p3) (p4)\nrotate 0 (p5) 0\nnode 1000 0 (p1) model 0 0 0 0 sem.t3d none endmodel\nendorigin\nrotate 0 0 0\n");
	// its angle in the place of the model: it turns with the rotation ahead of it
	folder.write("dom.inc", "node 1000 0 none model (p1) 0 (p2) (p3) dom.t3d none endmodel\n");
	// a turn of its own: its statements go in its place
	folder.write("krzywy.inc", "rotate 0 30 0\nnode 1000 0 none model 10 0 0 0 (p1) none endmodel\nrotate 0 0 0\n");
	makeScenery(folder, "a", "", track("t1", {0, 0, 0}, {0, 0, 100}), "FirstInit\n");
	makeScenery(folder, "b", "",
	            track("u1", {5, 2, 0}, {105, 2, 0}) + "include sem.inc s1 50 2 3 90 end\ninclude dom.inc 60 4 10 end\ninclude krzywy.inc k.t3d end\n"
	                "node 100 0 linia powerline\nconductor afl-6_240\npoint 0 10 0\npoint 100 10 0\nendpowerline\n",
	            "FirstInit\n");
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	CHECK(scenery_merge::Suggest(base, added).match == scenery_merge::Match::none);
	REQUIRE(base.Ends().size() == 2);
	REQUIRE(added.Ends().size() == 2);
	auto const at{[](Scenery const &scenery, double const x, double const z) { return *std::ranges::min_element(scenery.Ends(), {}, [x, z](scenery_merge::TrackEnd const &end) { return std::hypot(end.point.x - x, end.point.z - z); }); }};
	Options options;
	options.placement = scenery_merge::Join(at(base, 0, 100), at(added, 5, 0), true);
	Report report;
	auto const joined{make(folder, base, added, options, report)};
	CAPTURE(joined.map);
	auto const result{read(folder, "joined.scn")};
	// the track along x goes on along z from the end of the first
	CHECK(lineEndsAt(result, {0, 0, 200}));
	CHECK(result.Ends().size() == 2);
	// 45 m from the joint along it, 3 m to its side, turned by the same angle
	auto const place{scenery_merge::Placed(options.placement, {50, 2, 3})};
	CHECK(place.z == doctest::Approx(145.0));
	CHECK(std::abs(place.x) == doctest::Approx(3.0));
	// the loader passes over a rotate around a track (TTrack::Load()): its own numbers are turned
	std::string const own{joined.map.substr(joined.map.find(" u1 "), 400)};
	CAPTURE(own);
	CHECK_FALSE(holds(own, " 105 "));
	CHECK_FALSE(holds(joined.map, "krzywy.inc"));
	CHECK(holds(joined.map, "k.t3d"));
	CHECK(holds(joined.map, "include sem.inc s1 "));
	CHECK(report.warnings.empty());
}

TEST_CASE("a scenery moved by hand is drawn to the near end which goes on in its line, and turns about a point") {
	test::scratch_folder const folder{"merge_snap"};
	makeScenery(folder, "a", "", track("t1", {0, 0, 0}, {0, 0, 100}), "FirstInit\n");
	makeScenery(folder, "b", "", track("u1", {0, 2, 0}, {20, 2, 100}), "FirstInit\n");
	auto const base{read(folder, "a.scn")};
	auto const added{read(folder, "b.scn")};
	scenery_merge::Placement const beside{{6.0, 0.0, 108.0}, 0.0};
	CHECK_FALSE(scenery_merge::Snap(base, added, beside, 9.0, true).has_value());
	auto const turned{scenery_merge::Snap(base, added, beside, 11.0, true)};
	REQUIRE(turned.has_value());
	CHECK(glm::distance(turned->point, glm::dvec3{0.0, 0.0, 100.0}) < 0.001);
	CHECK(glm::distance(scenery_merge::Placed(turned->placement, {0, 2, 0}), turned->point) < 0.001);
	// in the line of the first
	CHECK(std::abs(scenery_merge::Placed(turned->placement, {20, 2, 100}).x) < 0.001);
	auto const moved{scenery_merge::Snap(base, added, beside, 11.0, false)};
	REQUIRE(moved.has_value());
	CHECK(moved->placement.turn == 0.0);
	CHECK(glm::distance(moved->placement.shift, glm::dvec3{0.0, -2.0, 100.0}) < 0.001);
	// the ends beside each other but going the same way aren't put together
	CHECK_FALSE(scenery_merge::Snap(base, added, {{-20.0, 0.0, 2.0}, 0.0}, 11.0, true).has_value());

	auto const joint{scenery_merge::Nearest(base, added, beside)};
	REQUIRE(joint.has_value());
	CHECK(joint->base.point == glm::dvec3{0.0, 0.0, 100.0});
	CHECK(glm::distance(joint->added.point, glm::dvec3{6.0, 2.0, 108.0}) < 0.001);
	// 2 m higher than the first: lowered to it
	CHECK(scenery_merge::LevelWith(base, added, beside) == doctest::Approx(-2.0));

	auto const about{scenery_merge::Turned(beside, {50.0, 60.0}, 90.0)};
	CHECK(about.turn == doctest::Approx(90.0));
	auto const own{glm::dvec3{50.0, 0.0, 60.0} - beside.shift};
	CHECK(glm::distance(scenery_merge::Placed(about, own), glm::dvec3{50.0, 0.0, 60.0}) < 0.001);
}

TEST_CASE("two sceneries made of one another fall on each other by their tracks, though their zeros are given to a kilometre") {
	test::scratch_folder const folder{"merge_tracks"};
	std::string first;
	std::string second;
	for (int part = 0; part < 30; ++part) {
		glm::dvec3 const from{part * part * 0.7, part * 0.1, part * 53.0};
		glm::dvec3 const to{(part + 1) * (part + 1) * 0.7, (part + 1) * 0.1, (part + 1) * 53.0};
		first += track(std::format("a{}", part), from, to);
		second += track(std::format("b{}", part), from + glm::dvec3{12.5, 3.0, -7.25}, to + glm::dvec3{12.5, 3.0, -7.25});
	}
	makeScenery(folder, "a", "//$g PUWG1992 500 500\n", first, "FirstInit\n");
	makeScenery(folder, "b", "//$g PUWG1992 500 500\n", second, "FirstInit\n");
	auto const suggestion{scenery_merge::Suggest(read(folder, "a.scn"), read(folder, "b.scn"))};
	CHECK(suggestion.match == scenery_merge::Match::tracks);
	CHECK(glm::distance(suggestion.placement.shift, glm::dvec3{-12.5, -3.0, 7.25}) < 0.001);
}

TEST_CASE("the heightmap terrains of two sceneries become one: the added one moved, turned, and led into the other where both have ground") {
	test::scratch_folder const folder{"merge_ground"};
	auto const write{[&folder](std::string const &name, std::string const &material, std::vector<std::pair<heightmap::chunk_key, float>> const &chunks) {
		std::filesystem::path const root{folder.path(name)};
		std::filesystem::create_directories(root);
		heightmap::manifest manifest;
		manifest.layers = {{material, 0.f}};
		heightmap::water_body water;
		water.name = name;
		water.level = 5.0;
		water.outline = {{10, 10}, {20, 10}, {20, 20}};
		manifest.water.push_back(water);
		water.outline = {{210, 10}, {220, 10}, {220, 20}};
		manifest.water.push_back(water);
		REQUIRE(heightmap::save_manifest(root / "terrain.yaml", manifest));
		std::vector<heightmap::chunk_ptr> made;
		for (auto const &[key, height] : chunks)
			made.push_back(heightmap::chunk_data::make_flat(key, 5.f, height));
		REQUIRE(heightmap::write_pack(root / heightmap::pack_file_name({0, 0}), {0, 0}, made, true));
	}};
	write("a", "trawa", {{{0, 0}, 10.f}, {{1, 0}, 10.f}});
	write("b", "pole", {{{0, 0}, 20.f}, {{1, 0}, 20.f}});
	scenery_merge::Ground first;
	scenery_merge::Ground second;
	REQUIRE(first.Open(folder.path("a")).empty());
	REQUIRE(second.Open(folder.path("b")).empty());
	auto const added{[](double const x, double) { return x > 375.0 ? 1.0 : 0.0; }};
	auto const cut{[](bool, double, double) { return false; }};
	scenery_merge::Ground made;
	SUBCASE("moved by whole chunks") {
		REQUIRE(scenery_merge::JoinGround(&first, &second, {{250.0, 1.0, 0.0}, 0.0}, {added, cut}, folder.path("made")).empty());
		REQUIRE(made.Open(folder.path("made")).empty());
		REQUIRE(made.Chunks().size() == 3);
		CHECK(made.Chunk({0, 0})->height_at(100.0, 100.0) == doctest::Approx(10.0));
		CHECK(made.Chunk({1, 0})->height_at(260.0, 100.0) == doctest::Approx(10.0));
		CHECK(made.Chunk({1, 0})->height_at(490.0, 100.0) == doctest::Approx(21.0));
		CHECK(made.Chunk({2, 0})->height_at(600.0, 100.0) == doctest::Approx(21.0));
		REQUIRE(made.Description().layers.size() == 2);
		CHECK(made.Chunk({2, 0})->layers.front() == 1);
		// of the two of the added one the first lies on the land of the other
		REQUIRE(made.Description().water.size() == 3);
		CHECK(made.Description().water.back().level == doctest::Approx(6.0));
		CHECK(made.Description().water.back().outline.front() == glm::dvec2{460.0, 10.0});
	}
	SUBCASE("turned, alone") {
		REQUIRE(scenery_merge::JoinGround(nullptr, &second, {{1000.0, 0.0, 1000.0}, 90.0}, {added, cut}, folder.path("made")).empty());
		REQUIRE(made.Open(folder.path("made")).empty());
		auto const place{scenery_merge::Placed({{1000.0, 0.0, 1000.0}, 90.0}, {300.0, 0.0, 100.0})};
		auto const chunk{made.Chunk(heightmap::chunk_at(place.x, place.z))};
		REQUIRE(chunk != nullptr);
		CHECK(chunk->height_at(place.x, place.z) == doctest::Approx(20.0));
		CHECK_FALSE(chunk->hole_at(place.x, place.z));
	}
	SUBCASE("turned by any angle: the box around a chunk has chunks with no ground under them") {
		std::vector<std::pair<heightmap::chunk_key, float>> square;
		for (int index = 0; index < 36; ++index)
			square.emplace_back(heightmap::chunk_key{index % 6, index / 6}, 20.f);
		write("c", "pole", square);
		scenery_merge::Ground third;
		REQUIRE(third.Open(folder.path("c")).empty());
		for (auto const turn : {5.0, 30.0, 45.0, 85.0}) {
			CAPTURE(turn);
			scenery_merge::Placement const placement{{1010.0, 0.0, 1020.0}, turn};
			auto const name{std::format("made{}", turn)};
			REQUIRE(scenery_merge::JoinGround(nullptr, &third, placement, {added, cut}, folder.path(name)).empty());
			scenery_merge::Ground whole;
			REQUIRE(whole.Open(folder.path(name)).empty());
			for (auto const &[x, z] : {std::pair{10.0, 10.0}, std::pair{1490.0, 10.0}, std::pair{750.0, 750.0}, std::pair{1490.0, 1490.0}}) {
				auto const place{scenery_merge::Placed(placement, {x, 0.0, z})};
				auto const chunk{whole.Chunk(heightmap::chunk_at(place.x, place.z))};
				REQUIRE(chunk != nullptr);
				CHECK(chunk->height_at(place.x, place.z) == doctest::Approx(20.0));
			}
		}
	}
}
