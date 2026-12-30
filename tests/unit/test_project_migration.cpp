// the //$ lines of an old scenery taken into the project file (editor/project/projectMigration.cpp, editor-tracks-domain.md §9, §10): the
// sceneries of data/records/ and of data/project/migration/ made into projects, written and read back to the same; the alignments the
// domain lays as the editor laid them made lines of it, within a millimetre of the old design; the grade line along one made its breaks;
// the rest kept as it was written, each kind read back by editor_records as from the scenery; the scenery files left as they were

#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "editor/editorAlignment.hpp"
#include "editor/editorRecords.hpp"
#include "editor/editorSwitchDesign.hpp"
#include "editor/project/projectMigration.hpp"
#include "layout_fixture.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <string>

namespace {

using layout::line_id;
using layout::node_id;

std::string file_text(std::filesystem::path const &Path) {
	std::ifstream file{Path, std::ios::binary};
	REQUIRE(file.is_open());
	return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::string notes_of(std::vector<std::string> const &Notes) {
	std::string result;
	for (auto const &note : Notes) {
		result += note + "\n";
	}
	return result;
}

project::marked_file records_file(std::string const &Name) {
	auto const text{file_text(std::string{EU07_UNIT_TESTS_DATA} + "/records/" + Name)};
	return {"records/" + Name, {}, project::marked_lines(text)};
}

project::legacy_record const *legacy_of(project::document const &Project, char const Mark, std::size_t const Nth = 0) {
	std::size_t seen{0};
	for (auto const &record : Project.legacy) {
		if (record.mark == Mark) {
			if (seen == Nth) {
				return &record;
			}
			++seen;
		}
	}
	return nullptr;
}

// written and read back: the same project
project::document round_trip(project::document const &Project) {
	auto const text{project::write(Project)};
	auto const read{project::read(text)};
	REQUIRE_MESSAGE(read.project.has_value(), read.error);
	CHECK(project::same(*read.project, Project));
	CHECK(project::write(*read.project) == text);
	return *read.project;
}

// the line of the domain against the design it was made of: the points along it within a millimetre, the heights too
void check_follows(layout::line const &Line, alignment::result const &Design) {
	REQUIRE(Line.solved.valid());
	CHECK(Line.solved.length == doctest::Approx(Design.length).epsilon(1e-9));
	for (int i = 0; i <= 50; ++i) {
		auto const s{Design.length * i / 50.0};
		auto const old{alignment::evaluate(Design, s)};
		auto const now{Line.solved.point(std::min(s, Line.solved.length))};
		CAPTURE(s);
		CHECK(glm::distance(glm::dvec2{old.position.x, old.position.z}, glm::dvec2{now.x, now.z}) < 0.001);
	}
}

} // namespace

TEST_CASE("project migration: the //$ lines of a scenery file by their marks, the old letters read under the new ones, not those of other tools") {
	auto const lines{project::marked_lines("// a comment\n  //$h alignment 1 2 3\r\n//$h\tend\n//$hx not a mark\n//$f fitted tor_1 00ff\n//$f something else\n//$n gradeline a 1\n//$a point 1 2\n//$k\n"
	                                       "//$r include linia/sygnalizacja.scm end\n//$r # switches\n//$b anything\n")};
	CHECK(lines.at('h') == std::vector<std::string>{"alignment 1 2 3", "end"});
	CHECK(lines.at('t') == std::vector<std::string>{"fitted tor_1 00ff"});
	CHECK(lines.at('w') == std::vector<std::string>{"gradeline a 1"});
	CHECK(lines.at('z') == std::vector<std::string>{"point 1 2"});
	CHECK(lines.at('r') == std::vector<std::string>{"# switches"});
	CHECK(lines.at('b') == std::vector<std::string>{"anything"});
	CHECK_FALSE(lines.contains('k'));
	CHECK_FALSE(lines.contains('f'));
	CHECK_FALSE(lines.contains('x'));
}

TEST_CASE("project migration: the golden //$ lines of data/records made into a project and back, each kind as it was") {
	std::vector<project::marked_file> files;
	for (auto const *name : {"alignment.scn", "profile.scn", "switch.scn", "kilometrage.scn", "fitted.scn", "gradeline.scn", "binding.scn", "station.scn", "camera.scn", "orthophoto.scn", "area.scn"}) {
		files.push_back(records_file(name));
	}
	auto const migrated{project::migrate(files)};
	auto const &project{migrated.project};
	CAPTURE(notes_of(migrated.notes));

	// the first alignment, of a curve with clothoids, is a line; the compound curve kept for a part of its line isn't
	REQUIRE(project.network.lines().size() == 1);
	auto const &line{project.network.lines().begin()->second};
	CHECK(line.id == line_id{1});
	REQUIRE(line.shape.vertices.size() == 1);
	CHECK(line.shape.vertices.front().radius == 400.0);
	CHECK(line.shape.vertices.front().transition_in == 60.0);
	CHECK(line.shape.vertices.front().transition_out == 60.0);
	CHECK(line.shape.vertices.front().cant == 80.0);
	CHECK(line.shape.transition == layout::transition_shape::clothoid);
	CHECK(line.chainage_start == 1200.0);
	CHECK(line.category.vmax == 100.0);
	CHECK(project.network.nodes().size() == 2);
	CHECK(project.network.find(line.start)->position == glm::dvec3{0.0, 0.0, 0.0});
	CHECK(project.network.find(line.end)->position == glm::dvec3{1000.0, 0.0, 1000.0});
	auto const records{editor_records::read_alignments(files.front().lines.at('h'), {}, 0)};
	REQUIRE(records.size() == 2);
	check_follows(line, alignment::compute(records.front().design));

	// the records kept as they were: the alignments with the line each one became, or why it didn't
	auto const *first{legacy_of(project, 'h', 0)};
	auto const *second{legacy_of(project, 'h', 1)};
	REQUIRE(first != nullptr);
	REQUIRE(second != nullptr);
	CHECK(first->line == line_id{1});
	CHECK(first->why.empty());
	CHECK(first->file == "records/alignment.scn");
	CHECK(second->line == line_id::none);
	CHECK(second->why == "a design kept for a part of its line");
	auto const *profile{legacy_of(project, 'p')};
	REQUIRE(profile != nullptr);
	CHECK(profile->line == line_id::none);
	CHECK(profile->why == "along no line of an alignment taken into the project");
	// each kind of the rest kept whole, as the file has it
	for (auto const &[mark, name] : std::vector<std::pair<char, std::string>>{{'r', "switch.scn"}, {'k', "kilometrage.scn"}, {'t', "fitted.scn"}, {'w', "gradeline.scn"}, {'b', "binding.scn"}, {'s', "station.scn"}}) {
		CAPTURE(mark);
		auto const *kept{legacy_of(project, mark)};
		REQUIRE(kept != nullptr);
		CHECK(kept->file == "records/" + name);
		CHECK(kept->lines == records_file(name).lines.at(mark));
		CHECK(kept->line == line_id::none);
	}
	// the camera, the orthophoto and the area aren't the tracks: left in the files, told
	CHECK(legacy_of(project, 'c') == nullptr);
	CHECK(legacy_of(project, 'o') == nullptr);
	CHECK(legacy_of(project, 'z') == nullptr);
	CHECK(notes_of(migrated.notes).find("records/camera.scn: the //$c lines are the editor's own") != std::string::npos);

	// written and read back, the same data: the lines kept read by editor_records as from the scenery files
	auto const read{round_trip(project)};
	CHECK(read.network.find(line_id{1})->solved == line.solved);
	auto const scenery_records{editor_records::read_alignments(files.front().lines.at('h'), {}, 0)};
	std::vector<std::string> kept_lines{legacy_of(read, 'h', 0)->lines};
	kept_lines.insert(kept_lines.end(), legacy_of(read, 'h', 1)->lines.begin(), legacy_of(read, 'h', 1)->lines.end());
	auto const kept_records{editor_records::read_alignments(kept_lines, {}, 0)};
	REQUIRE(kept_records.size() == scenery_records.size());
	for (std::size_t i = 0; i < kept_records.size(); ++i) {
		CHECK(kept_records[i].design.vertices.size() == scenery_records[i].design.vertices.size());
		CHECK(kept_records[i].clicks == scenery_records[i].clicks);
		CHECK(kept_records[i].origin == scenery_records[i].origin);
	}
	CHECK(editor_records::read_switches(legacy_of(read, 'r')->lines, {}, 0).size() == 3);
	CHECK(editor_records::read_fitted(legacy_of(read, 't')->lines).size() == 2);
	auto const station{editor_records::read_station(legacy_of(read, 's')->lines[1])};
	REQUIRE(station.has_value());
	CHECK(station->code == "MMz");
	CHECK(station->name == editor_records::read_station(files[7].lines.at('s')[1])->name);
}

TEST_CASE("project migration: a map with no //$ lines gets an empty project") {
	test::scratch_folder folder{"project_migration_none"};
	std::ofstream{folder.root() / "pusta.scm", std::ios::binary} << "node -1 0 t1 track normal 100 1.435 0.2 25 20 0 flat vis 0 0 0 0 0 0 0 0 0 0 100 0 endtrack\n";
	auto const opened{project::open_project(folder.root(), "pusta.scm", {})};
	REQUIRE_MESSAGE(opened.project.project.has_value(), opened.project.error);
	CHECK(opened.project.project->network.lines().empty());
	CHECK_FALSE(opened.migrated);
}

TEST_CASE("project migration: a map opened for the first time gets its project of the //$ lines of its files; the files stay as they were") {
	test::scratch_folder folder{"project_migration"};
	auto const source{std::filesystem::path{EU07_UNIT_TESTS_DATA} / "project" / "migration"};
	std::filesystem::copy(source, folder.root(), std::filesystem::copy_options::recursive);
	auto const map_before{file_text(folder.root() / "trasa.scm")};
	auto const tracks_before{file_text(folder.root() / "trasa" / "tory.scm")};

	// the files of the map with the placement of their includes
	auto const files{project::marked_files(folder.root(), "trasa.scm")};
	REQUIRE(files.size() == 2);
	CHECK(files[0].file == "trasa.scm");
	CHECK(files[1].file == "trasa/tory.scm");
	CHECK(files[1].context.offset == glm::dvec3{1000.0, 0.0, 2000.0});

	auto const opened{project::open_project(folder.root(), "trasa.scm", {})};
	CAPTURE(notes_of(opened.notes));
	REQUIRE_MESSAGE(opened.project.project.has_value(), opened.project.error);
	CHECK(opened.migrated);
	CHECK(file_text(folder.root() / "trasa.scm") == map_before);
	CHECK(file_text(folder.root() / "trasa" / "tory.scm") == tracks_before);
	auto const &project{*opened.project.project};
	auto const &network{project.network};

	// two alignments, a curve and a straight going on from it, joined at a node; the compound curve kept as it was
	REQUIRE(network.lines().size() == 2);
	CHECK(network.nodes().size() == 3);
	auto const *curve{network.find(line_id{1})};
	auto const *straight{network.find(line_id{2})};
	REQUIRE(curve != nullptr);
	REQUIRE(straight != nullptr);
	CHECK(curve->end == straight->start);
	CHECK(network.find(curve->end)->ends.size() == 2);
	CHECK(network.find(curve->start)->position == glm::dvec3{1000.0, 10.0, 2000.0});
	CHECK(network.find(curve->end)->position == glm::dvec3{1600.0, 12.0, 2600.0});
	CHECK(curve->chainage_start == 1200.0);
	CHECK(straight->chainage_start == 2500.0);
	CHECK(straight->category.vmax == 120.0);
	CHECK(straight->shape.transition == layout::transition_shape::cubic_parabola);
	REQUIRE(curve->shape.vertices.size() == 1);
	CHECK(curve->shape.vertices.front().point == glm::dvec2{1000.0, 2600.0});
	CHECK(curve->shape.vertices.front().radius == 500.0);
	// the curve laid as the old design, in the world
	auto const tracks{project::marked_lines(tracks_before)};
	scene::layer_context origin;
	origin.offset = {1000.0, 0.0, 2000.0};
	auto const designs{editor_records::read_alignments(tracks.at('h'), origin, 0)};
	REQUIRE(designs.size() == 3);
	check_follows(*curve, alignment::compute(designs.front().design));

	// the grade line along the straight: its break with its vertical curve, the heights of its ends those of the nodes
	REQUIRE(straight->shape.grades.size() == 1);
	CHECK(straight->shape.grades.front().chainage == 400.0);
	CHECK(straight->shape.grades.front().elevation == 14.0);
	CHECK(straight->shape.grades.front().vertical_radius == 10000.0);
	CHECK(network.find(straight->end)->position.y == 13.0);
	CHECK(straight->solved.elevation(400.0) == doctest::Approx(14.0 - 37.5 * 37.5 / (2.0 * 10000.0)));
	// the one along the curve has a break with no vertical curve: kept as it was, the curve keeps the grade between its nodes
	CHECK(curve->shape.grades.empty());
	auto const *refused{legacy_of(project, 'p', 0)};
	REQUIRE(refused != nullptr);
	CHECK(refused->line == line_id::none);
	CHECK(refused->why == "a break of the grade with no vertical curve at 500.0 m");
	CHECK(legacy_of(project, 'p', 1)->line == line_id{2});
	CHECK(legacy_of(project, 'h', 2)->why == "a design kept for a part of its line");
	// the other kinds kept whole, the old mark of the fitted tracks under the new one; the camera and the orthophoto left
	CHECK(legacy_of(project, 't')->lines.back() == "fitted tor_9 0000000000000001");
	CHECK(legacy_of(project, 'c') == nullptr);
	CHECK(legacy_of(project, 'r')->file == "trasa/tory.scm");
	CHECK(legacy_of(project, 'k')->lines.size() == 4);
	CHECK(legacy_of(project, 'b')->lines.size() == 3);

	// opened again: the model kept read, not made again
	auto const again{project::open_project(folder.root(), "trasa.scm", project::write(project))};
	REQUIRE(again.project.project.has_value());
	CHECK_FALSE(again.migrated);
	CHECK(project::same(*again.project.project, project));
	round_trip(project);
}

TEST_CASE("project migration: the //$r switches on the lines made of the alignments become turnouts, the rest kept as written with why") {
	// the first alignment of data/records: a straight north for 570 m, then a curve to the east; switches on its straight both ways, one
	// beside it, one of no type of the catalogue and a connection
	auto alignment{file_text(std::string{EU07_UNIT_TESTS_DATA} + "/records/alignment.scn")};
	// up to the end of its record, not to its ends
	auto const end{alignment.find("//$h end\r\n") != std::string::npos ? alignment.find("//$h end\r\n") : alignment.find("//$h end\n")};
	REQUIRE(end != std::string::npos);
	alignment = alignment.substr(0, end + 8) + "\n";
	std::vector<std::string> const switches{
	    "switch z1 Rz 60E1 500.000 12.000 L 20.797 20.797 0.000 parts 1 z1 start 0.0000 0.0000 200.0000 dir 0.000000000 1.000000000 km - number - source designed",
	    "switch z2 Rz 60E1 190.000 9.000 R 10.523 16.615 0.000 parts 1 z2 start 0.0000 0.0000 450.0000 dir 0.000000000 -1.000000000 km - number - source designed",
	    "switch z3 Rz 60E1 500.000 12.000 L 20.797 20.797 0.000 parts 1 z3 start 50.0000 0.0000 300.0000 dir 0.000000000 1.000000000 km - number - source designed",
	    "switch z4 Rz 60E1 777.000 13.000 L 1.000 1.000 0.000 parts 1 z4 start 0.0000 0.0000 100.0000 dir 0.000000000 1.000000000 km - number - source designed",
	    "connection c1 Rz 60E1 500.000 12.000 R 20.797 20.797 0.000 parts 2 c3 c4 start 0.0000 0.0000 350.0000 dir 0.000000000 1.000000000 km - number - source designed",
	};
	std::string text{alignment + "//$r # switches placed in the track editor, the simulation skips these lines\n"};
	for (auto const &line : switches) {
		text += "//$r " + line + "\n";
	}
	auto const migrated{project::migrate({{"switches.scn", {}, project::marked_lines(text)}})};
	CAPTURE(notes_of(migrated.notes));
	auto const &project{migrated.project};
	auto const &network{project.network};
	REQUIRE(network.turnouts().size() == 2);
	// the old design breaks the norms in its curve, which the turnouts may not add to (edit_policy::no_new_block)
	test::layout_fixture::check_structure(network);
	CHECK(layout::check_all(network).reasons.empty());
	// the two on the straight: their types, hands and ways along the line, their starts where the records put them
	std::map<std::string, layout::turnout const *, std::less<>> by_type;
	for (auto const &[id, turnout] : network.turnouts()) {
		by_type[turnout.type] = &turnout;
	}
	REQUIRE(by_type.contains("Rz 60E1-500-1:12"));
	REQUIRE(by_type.contains("Rz 60E1-190-1:9"));
	auto const &first{*by_type.at("Rz 60E1-500-1:12")};
	auto const &second{*by_type.at("Rz 60E1-190-1:9")};
	// the hands as the records have them: L to the negative cross of the direction of the switch, R to the positive one, as
	// switch_store::classify() tells them; checked where the diverging track ends, not only by the number
	CHECK(first.hand == -1);
	CHECK(first.direction == 1);
	CHECK(second.hand == 1);
	CHECK(second.direction == -1);
	auto const side = [&network](layout::turnout const &Turnout, glm::dvec2 const &Direction) {
		auto const &diverging{network.find(Turnout.diverging)->solved};
		auto const start{geometry::plan_of(network.find(Turnout.start)->position)};
		// the diverging track is laid from the start of the turnout
		return geometry::cross(Direction, geometry::plan_of(diverging.end.position) - start);
	};
	CHECK(side(first, {0.0, 1.0}) < 0.0);  // z1, L
	CHECK(side(second, {0.0, -1.0}) > 0.0); // z2, R
	CHECK(glm::distance(geometry::plan_of(network.find(first.start)->position), glm::dvec2{0.0, 200.0}) < 1e-9);
	CHECK(glm::distance(geometry::plan_of(network.find(second.start)->position), glm::dvec2{0.0, 450.0}) < 1e-9);
	// each a record of its own with its main track; the rest of the block kept as written, why with it
	std::vector<project::legacy_record const *> records;
	for (auto const &record : project.legacy) {
		if (record.mark == 'r') {
			records.push_back(&record);
		}
	}
	REQUIRE(records.size() == 3);
	auto const &kept{*records[0]};
	CHECK(kept.line == line_id::none);
	CHECK(kept.lines == std::vector<std::string>{"# switches placed in the track editor, the simulation skips these lines", switches[2], switches[3], switches[4]});
	CAPTURE(kept.why);
	CHECK(kept.why.find("z3: Rz 60E1-500-1:12: its start lies on no line of the domain") != std::string::npos);
	CHECK(kept.why.find("z4: no Rz of the catalogue") != std::string::npos);
	CHECK(kept.why.find("c1: a connection of switches") != std::string::npos);
	CHECK(records[1]->lines == std::vector<std::string>{switches[0]});
	CHECK(records[1]->line == first.main);
	CHECK(records[2]->lines == std::vector<std::string>{switches[1]});
	CHECK(records[2]->line == second.main);
	// all of the lines of the block in the project, written and read back the same
	CHECK(editor_records::read_switches(kept.lines, {}, 0).size() == 3);
	round_trip(project);
}

// the first alignment of data/records with a //$r block of the switches, up to the end of its record
std::string alignment_with(std::vector<std::string> const &Switches) {
	auto alignment{file_text(std::string{EU07_UNIT_TESTS_DATA} + "/records/alignment.scn")};
	auto const end{alignment.find("//$h end\r\n") != std::string::npos ? alignment.find("//$h end\r\n") : alignment.find("//$h end\n")};
	REQUIRE(end != std::string::npos);
	std::string text{alignment.substr(0, end + 8) + "\n//$r # switches placed in the track editor, the simulation skips these lines\n"};
	for (auto const &line : Switches) {
		text += "//$r " + line + "\n";
	}
	return text;
}

TEST_CASE("project migration: a switch bent into a curve, written as Rlj by the editor, is taken for the Rz of the catalogue it's bent from") {
	// as switch_store::classify() writes a bent switch: Rlj with the radius of the ordinary one; on the straight of the alignment
	std::vector<std::string> const switches{
	    "switch z5 Rlj 60E1 500.000 12.000 L 20.797 20.797 0.000 parts 1 z5 start 0.0000 0.0000 200.0000 dir 0.000000000 1.000000000 km - number - source designed"};
	auto const migrated{project::migrate({{"bent.scn", {}, project::marked_lines(alignment_with(switches))}})};
	CAPTURE(notes_of(migrated.notes));
	auto const &network{migrated.project.network};
	REQUIRE(network.turnouts().size() == 1);
	auto const &turnout{network.turnouts().begin()->second};
	CHECK(turnout.type == "Rz 60E1-500-1:12");
	CHECK(turnout.hand == -1);
	test::layout_fixture::check_structure(network);
	round_trip(migrated.project);
}

TEST_CASE("project migration: a switch record two types of the catalogue fit isn't taken for either of them, why kept with it") {
	// two entries of the catalogue the record can't tell apart: the double switches of one geometry with their seconds staggered
	// otherwise, say; the ordinary frog is taken over the movable nose, so two with the same frog
	auto const &entries{switch_design::catalogue_entries()};
	switch_design::design const *first{nullptr};
	switch_design::design const *second{nullptr};
	for (auto const &one : entries) {
		for (auto const &other : entries) {
			if (&one != &other && one.type == "Rpd" && other.type == one.type && one.rail == other.rail && one.movable == other.movable && std::abs(one.ratio - other.ratio) <= 0.01 &&
			    std::abs(one.radius - other.radius) <= 0.5 && std::abs(one.a - other.a) <= 0.002 && first == nullptr) {
				first = &one;
				second = &other;
			}
		}
	}
	REQUIRE_MESSAGE(first != nullptr, "the catalogue has no two Rpd alike in what a record tells");
	CAPTURE(first->name);
	CAPTURE(second->name);
	std::vector const switches{std::format("switch z6 Rpd {} {:.3f} {:.3f} L {:.3f} {:.3f} 0.000 parts 1 z6 start 0.0000 0.0000 200.0000 dir 0.000000000 1.000000000 km - number - source designed",
	                                       first->rail, first->radius, first->ratio, first->a, first->b)};
	auto const migrated{project::migrate({{"double.scn", {}, project::marked_lines(alignment_with(switches))}})};
	CAPTURE(notes_of(migrated.notes));
	CHECK(migrated.project.network.turnouts().empty());
	auto const *kept{legacy_of(migrated.project, 'r')};
	REQUIRE(kept != nullptr);
	CAPTURE(kept->why);
	CHECK(kept->why.find("z6: Rpd fits ") != std::string::npos);
	CHECK(kept->lines.back() == switches.front());
}

TEST_CASE("project migration: a model with the assumptions alone still takes the //$ lines in, once") {
	test::scratch_folder folder{"project_setup_first"};
	std::filesystem::copy(std::string{EU07_UNIT_TESTS_DATA} + "/project/migration", folder.root(), std::filesystem::copy_options::recursive);
	project::document only;
	only.setup.emplace();
	only.setup->speed = 80.0;
	auto const opened{project::open_project(folder.root(), "trasa.scm", project::write(only))};
	REQUIRE(opened.project.project.has_value());
	CHECK(opened.migrated);
	CHECK_FALSE(opened.project.project->network.lines().empty());
	CHECK(opened.project.project->setup == only.setup);
	CHECK_FALSE(project::open_project(folder.root(), "trasa.scm", project::write(*opened.project.project)).migrated);
}

TEST_CASE("project migration: the //$ lines of a map only the packages hold") {
	auto const folder{std::filesystem::path{std::string{EU07_UNIT_TESTS_DATA} + "/project/migration"}};
	auto const there{project::marked_files(folder, "trasa.scm")};
	test::scratch_folder empty{"project_packaged"};
	auto const packaged{project::marked_files({empty.root(), [&folder](std::string const &Name) { return scenery_text::file_text(folder / Name); }}, "trasa.scm")};
	REQUIRE(packaged.size() == there.size());
	for (std::size_t i = 0; i < there.size(); ++i) {
		CHECK(packaged[i].file == there[i].file);
		CHECK(packaged[i].lines == there[i].lines);
	}
}
