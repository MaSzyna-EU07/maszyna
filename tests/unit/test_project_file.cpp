// the project file of the track geometry (editor/project/projectFile.cpp, editor-tracks-domain.md §9): written, read and written again it
// comes out the same, to the bit of every number, the turnouts and their diverging tracks too

#include "stdafx.h"
#include "doctest.h"
#include "layout_fixture.h"
#include "scratch.h"
#include "editor/project/projectFile.hpp"
#include "world/worldsourcebinary.h"

#include <format>
#include <fstream>
#include <iterator>
#include <string>

namespace {

using namespace test::layout_fixture;
using layout::line_id;
using layout::node_id;

std::string notes_of(project::read_result const &Read) {
	std::string result{Read.error};
	for (auto const &note : Read.notes) {
		result += "; " + note;
	}
	return result;
}

// two lines and the state of a project around them: a line of three curves, a straight one of another class going on from its end,
// one deleted between them, a profile for an area and one for a line, generated tracks, //$ lines kept
layout::model edited_model() {
	norms::area_map areas;
	areas.scenery = norms::profile_id::plk;
	areas.areas.push_back({"granica", norms::profile_id::ch, {{-500.0, 0.0}, {-100.0, 0.0}, {-100.0, 400.0}}});
	areas.lines.emplace_back("91", norms::profile_id::tsi);
	layout::model model{areas};
	REQUIRE(model.execute(three_curves()).done);
	layout::create_line spare;
	spare.start = {0.0, 0.0, 5000.0};
	spare.end = {0.0, 0.0, 5400.0};
	spare.category = line_class();
	REQUIRE(model.execute(spare).done);
	layout::create_line straight;
	straight.start = {3000.0, 104.0, 600.0};
	straight.end = {3500.0, 105.0, 600.0};
	straight.category = line_class();
	straight.category.vmax = 120.0;
	straight.category.kind = norms::traffic::passenger;
	straight.chainage_start = 2345.678;
	REQUIRE(model.execute(straight).done);
	// the spare one taken away again: its identifiers stay handed out
	REQUIRE(model.execute(layout::delete_line{line_id{2}}).done);
	return model;
}

project::document document_of(layout::model const &Model) {
	project::document result;
	result.network = Model.state();
	result.generated.emplace_back("track", "l1_s11", line_id{1}, "trasa/tory.scm", 0x0123456789abcdefULL);
	result.generated.emplace_back("track", "l3_se1", line_id{3}, "trasa/tory nowe.scm", 0xffULL);
	result.hand_changed.insert(line_id{3});
	result.legacy.push_back({'h', "trasa/tory.scm", line_id{1}, {}, {"alignment 0.0000 0.0000 0.0000 1.0000 0.0000 1.0000", "", "end"}});
	result.legacy.push_back({'r', "trasa/tory.scm", line_id::none, "", {"# switches placed in the track editor, the simulation skips these lines", "switch z1 Rz 60E1 500.000"}});
	result.legacy.push_back({'h', "trasa/tory.scm", line_id::none, "a compound curve", {"alignment 1 2 3 4 5 6", "end"}});
	auto &signal{result.anchors.emplace_back()};
	signal.id = 1;
	signal.kind = "model";
	signal.name = "sem a";
	signal.key = "models/sem.t3d";
	signal.group = infra::category::signal;
	signal.location = {10.0, 1.5, 20.0};
	signal.yaw = 90.0;
	signal.line = line_id{1};
	signal.at = {120.5, -3.2, 0.5};
	signal.confidence = 0.95;
	signal.reasons = {"named by the track a", "3.2  m off"};
	auto &wire{result.anchors.emplace_back()};
	wire.id = 2;
	wire.kind = "traction";
	wire.key = "zasilanie";
	wire.line = line_id{1};
	wire.points = {{100.0, 0.2, 5.5}, {140.0, -0.2, 5.5}};
	wire.poles = {1, 3};
	project_setup::setup setup;
	setup.speed = 120.0;
	setup.track = norms::track_kind::side;
	setup.gauge = 1520;
	setup.rail = "49E1";
	setup.ballast = "podsypka/nowa 1";
	result.setup = setup;
	return result;
}

// the fields of a project file, changed by Change and packed again
template <typename Action>
project::read_result read_changed(std::string const &Bytes, Action const &Change) {
	std::string fields;
	REQUIRE(world_source_binary::Unpack(Bytes, project::file_type, fields).empty());
	Change(fields);
	return project::read(world_source_binary::Pack(project::file_type, {fields}));
}

} // namespace

TEST_CASE("project file: written, read and written again it's the same bytes, the lines and the nodes the same to the bit") {
	auto const model{edited_model()};
	auto const project{document_of(model)};
	auto const text{project::write(project)};
	CHECK(world_source_binary::IsKind(text, project::file_type));
	auto const read{project::read(text)};
	REQUIRE_MESSAGE(read.project.has_value(), notes_of(read));
	CHECK_MESSAGE(read.notes.empty(), notes_of(read));
	// the lines laid again between the nodes as read are the ones the model laid: the solved lines are compared too
	CHECK(read.project->network.same(model.state()));
	CHECK(project::same(*read.project, project));
	CHECK(read.project->network.handed() == model.state().handed());
	CHECK(project::write(*read.project) == text);
	// the class of each line, by value
	CHECK(read.project->network.find(line_id{3})->category.vmax == 120.0);
	CHECK(read.project->network.find(line_id{3})->category.kind == norms::traffic::passenger);
	CHECK(read.project->network.find(line_id{3})->chainage_start == 2345.678);
	CHECK(read.project->setup == project.setup);
	CHECK(read.project->anchors == project.anchors);
	CHECK(read.project->legacy[2].why == "a compound curve");
	CHECK(read.project->network.areas.areas.size() == 1);
	CHECK(read.project->network.areas.at({-300.0, 100.0}, {}) == norms::profile_id::ch);
	CHECK(read.project->network.areas.at({0.0, 0.0}, "91") == norms::profile_id::tsi);
}

TEST_CASE("project file: the turnouts and their tracks written and read back, the diverging tracks laid by them the same to the bit") {
	layout::model model;
	layout::create_line straight;
	straight.start = {0.0, 100.0, 0.0};
	straight.end = {1000.0, 104.0, 0.0};
	straight.category = line_class();
	REQUIRE(model.execute(straight).done);
	auto const line{model.state().lines().begin()->first};
	// a 1:12 to the left along the line, a 1:9 to the right against it on the line going on from it; the line a profile of its own
	auto const first{model.execute(layout::insert_turnout{line, 300.0, "Rz 60E1-500-1:12", 1, 1})};
	REQUIRE_MESSAGE(first.done, reasons_of(first));
	auto const second{model.execute(layout::insert_turnout{first.lines[1], 200.0, "Rz 60E1-190-1:9", -1, -1})};
	REQUIRE_MESSAGE(second.done, reasons_of(second));
	REQUIRE(model.execute(layout::set_line_profile{line, norms::profile_id::tsi}).done);
	// the network as settle() leaves it: the model lays the diverging track of the second turnout before the node at its start takes the
	// grade of the line laid beyond it, the grade of the track 1e-16 off the one laid again from the node (E2b); the file lays it from the
	// nodes as they are
	auto settled{model.state()};
	{
		layout::transaction change{settled};
		for (auto const &[id, each] : settled.turnouts()) {
			change.change(id);
		}
		layout::settle(change);
	}
	project::document project;
	project.network = settled;
	auto const text{project::write(project)};
	auto const read{project::read(text)};
	REQUIRE_MESSAGE(read.project.has_value(), notes_of(read));
	CHECK_MESSAGE(read.notes.empty(), notes_of(read));
	auto const &network{read.project->network};
	CHECK(network.turnouts().size() == 2);
	// the turnouts, their tracks of them, the diverging ones laid off their main tracks: the same to the bit
	CHECK(network.same(settled));
	CHECK(network.handed() == model.state().handed());
	CHECK(network.handed().turnout == 2);
	CHECK(network.find(line)->profile == std::optional<norms::profile_id>{norms::profile_id::tsi});
	auto const &turnout{network.turnouts().begin()->second};
	CHECK(turnout.type == "Rz 60E1-500-1:12");
	CHECK(network.find(turnout.diverging)->turnout == turnout.id);
	CHECK(network.find(turnout.diverging)->solved.valid());
	CHECK(project::write(*read.project) == text);
	// the model's own state written, read and written again: the same text
	project.network = model.state();
	auto const own{project::write(project)};
	auto const own_read{project::read(own)};
	REQUIRE(own_read.project.has_value());
	CHECK(project::write(*own_read.project) == own);
	// a turnout whose diverging track says it's of another one: refused
	layout::network broken{settled};
	{
		layout::transaction change{broken};
		change.change(turnout.diverging).turnout = layout::turnout_id{7};
	}
	project.network = broken;
	CHECK_FALSE(project::read(project::write(project)).project.has_value());
}

TEST_CASE("project file: a one-sided double switch laid with its second switch on the main track stays so, a new one has it on the diverging track") {
	for (auto const *type : {"Rpj 49E1-190-1:9 old", "Rpj 49E1-190-1:9", "Rps 60E1-300-1:9"}) {
		CAPTURE(type);
		layout::model model;
		layout::create_line straight;
		straight.end = {1000.0, 0.0, 0.0};
		straight.category = line_class();
		REQUIRE(model.execute(straight).done);
		auto const made{model.execute(layout::insert_turnout{model.state().lines().begin()->first, 300.0, type, 1, 1})};
		REQUIRE(made.done);
		auto network{model.state()};
		if (std::string_view{type}.ends_with(" old")) {
			// as the builds which offered it wrote it: under the name the new one has
			layout::transaction change{network};
			change.change(made.turnouts.front()).type = "Rpj 49E1-190-1:9";
		}
		project::document document;
		document.network = network;
		auto const read{project::read(project::write(document))};
		CAPTURE(notes_of(read));
		REQUIRE(read.project.has_value());
		CHECK(read.notes.empty());
		auto const &turnout{*read.project->network.find(made.turnouts.front())};
		CHECK(turnout.type == type);
		// laid as it was
		for (auto const id : layout::tracks_of(turnout)) {
			auto const &before{model.state().find(id)->solved};
			auto const &after{read.project->network.find(id)->solved};
			REQUIRE(after.valid());
			CHECK(glm::distance(before.position(before.length), after.position(after.length)) < 1e-9);
		}
	}
}

TEST_CASE("project file: a newer schema is refused cleanly, and a file which isn't a project file or is broken") {
	auto const project{document_of(edited_model())};
	auto const bytes{project::write(project)};
	// a newer version: nothing of it read, the reason told
	auto const newer{read_changed(bytes, [](std::string &Fields) { Fields[0] = 2; })};
	CHECK_FALSE(newer.project.has_value());
	CHECK(newer.error.find("version 2") != std::string::npos);
	CHECK(newer.error.find("newer") != std::string::npos);
	CHECK_FALSE(read_changed(bytes, [](std::string &Fields) { Fields[0] = 0; }).project.has_value());
	CHECK_FALSE(project::read("").project.has_value());
	CHECK_FALSE(project::read("node 1 at 0 0 0\n").project.has_value());
	CHECK_FALSE(project::read(std::string_view{bytes}.substr(0, bytes.size() / 2)).project.has_value());
	// a file of the packages of another kind
	CHECK_FALSE(project::read(world_source_binary::Pack(world_source_binary::region_type, {"abc"})).project.has_value());
	// more than the project has
	CHECK_FALSE(read_changed(bytes, [](std::string &Fields) { Fields += '\0'; }).project.has_value());
	// the identifiers handed out, after the version: lower than the ones in use, taken past them and told
	auto const lower{read_changed(bytes, [](std::string &Fields) { Fields.replace(4, 16, 16, '\0'); })};
	REQUIRE_MESSAGE(lower.project.has_value(), notes_of(lower));
	CHECK_FALSE(lower.notes.empty());
	CHECK(lower.project->network.handed().line == 3u);
	// the last one there can be: the one after it would be 0
	CHECK_FALSE(read_changed(bytes, [](std::string &Fields) { Fields.replace(4, 4, 4, '\xff'); }).project.has_value());
	// a line whose end no node holds
	auto loose{project};
	{
		layout::transaction change{loose.network};
		change.change(node_id{1}).ends.clear();
	}
	CHECK_FALSE(project::read(project::write(loose)).project.has_value());
}

TEST_CASE("project file: a line which can't be laid as its data say is kept and told") {
	for (auto const end : {layout::line_end::start, layout::line_end::end}) {
		CAPTURE(static_cast<int>(end));
		auto project{document_of(edited_model())};
		{
			layout::transaction change{project.network};
			auto &straight{change.change(line_id{3})};
			REQUIRE(straight.shape.vertices.empty());
			(end == layout::line_end::start ? straight.start_continues : straight.end_continues) = true;
		}
		auto const read{project::read(project::write(project))};
		REQUIRE_MESSAGE(read.project.has_value(), notes_of(read));
		REQUIRE(read.notes.size() == 1);
		CHECK(read.notes.front() == "line 3: a line going on from a curve at its end needs a vertex for the curve");
		CHECK_FALSE(read.project->network.find(line_id{3})->solved.valid());
		// the other line is laid
		CHECK(read.project->network.find(line_id{1})->solved.valid());
	}
}

TEST_CASE("project file: cut off anywhere it is refused, and with any byte changed it is read or refused, never more") {
	auto const bytes{project::write(document_of(edited_model()))};
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes, project::file_type, fields).empty());
	std::size_t taken{0};
	for (std::size_t length = 0; length < fields.size(); length += 7) {
		taken += project::read(world_source_binary::Pack(project::file_type, {std::string_view{fields}.substr(0, length)})).project.has_value() ? 1 : 0;
	}
	CHECK(taken == 0);
	for (std::size_t at = 0; at < fields.size(); at += 3) {
		auto changed{fields};
		changed[at] = static_cast<char>(static_cast<unsigned char>(changed[at]) ^ 0x80u);
		auto const read{project::read(world_source_binary::Pack(project::file_type, {changed}))};
		CHECK(read.project.has_value() == read.error.empty());
	}
}

TEST_CASE("project file: the identifiers aren't handed out again after deletions and a save and a load") {
	layout::model model{norms::area_map{}};
	auto const first{model.execute(three_curves())};
	REQUIRE(first.done);
	layout::create_line straight;
	straight.start = {0.0, 0.0, 5000.0};
	straight.end = {0.0, 0.0, 5400.0};
	straight.vertices = {curve({20.0, 5200.0}, 600.0)};
	straight.category = line_class();
	auto const second{model.execute(straight)};
	REQUIRE(second.done);
	auto const handed{model.state().handed()};
	CHECK(handed == layout::network::handed_out{4, 2, 4});
	// the last ones made taken away: their numbers are past the highest in use
	REQUIRE(model.execute(layout::delete_line{second.lines.front()}).done);
	CHECK(model.state().lines().size() == 1);
	CHECK(model.state().nodes().size() == 2);

	project::document saved;
	saved.network = model.state();
	auto const loaded{project::read(project::write(saved))};
	REQUIRE_MESSAGE(loaded.project.has_value(), notes_of(loaded));
	CHECK(loaded.project->network.handed() == handed);

	// the next ones past those handed out, not past the highest in use
	auto again{loaded.project->network};
	CHECK(again.new_line() == line_id{3});
	CHECK(again.new_node() == node_id{5});
	CHECK(again.new_node() == node_id{6});
	CHECK(layout::number(again.new_vertex()) == 5);
	// handed out and not used, as by a command refused: kept handed out too
	saved.network = again;
	auto const reloaded{project::read(project::write(saved))};
	REQUIRE(reloaded.project.has_value());
	CHECK(reloaded.project->network.handed() == layout::network::handed_out{6, 3, 5});
}

TEST_CASE("the index of the scenarios: the words of the names and the files") {
	CHECK(project::word("tory nowe.scm") == "tory%20nowe.scm");
	CHECK(project::word("100%") == "100%25");
	CHECK(project::word("") == "-");
	CHECK(project::word("-") == "%2D");
	for (std::string const text : {"tory nowe.scm", "100%", "", "-", "a%20b", "tab\there"}) {
		CHECK(project::unword(project::word(text)) == text);
	}
}
