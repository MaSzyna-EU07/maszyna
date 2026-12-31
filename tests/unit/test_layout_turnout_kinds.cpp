// the kinds of turnouts of the catalogue in the domain model of the track geometry (editor/layout, editor-tracks-domain.md §4 "Rozjazd",
// §7, stage E5): the double switches with their second switch on the main track, the symmetric ones at the free end of a line, the S42
// switches with secant blades, the slips and the diamond crossings with their crossing track and slip curves; every type laid on a straight
// both ways to both sides, its legs where the catalogue puts them, its tracks and legs nodes; the kinds which aren't bent refused in a curve;
// random edits with every type along lines with arcs and transitions, the seed in the name of the case; every type made into the tracks of
// the simulator and read back by TTrack::Load, the legs at the nodes to the bit; the project file keeping them

#include "stdafx.h"
#include "doctest.h"
#include "layout_fixture.h"
#include "layout_random_edits.h"
#include "track_text.h"
#include "editor/layout/layoutGenerator.hpp"
#include "editor/project/projectFile.hpp"

#include <algorithm>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace {

using namespace test::layout_fixture;
using layout::line_id;
using layout::node_id;
using layout::turnout_id;
using layout::turnout_kind;

// a straight line along x on a grade of 4 per mille
layout::create_line straight(glm::dvec3 const &Start = {0.0, 100.0, 0.0}, double const Length = 1000.0) {
	layout::create_line result;
	result.start = Start;
	result.end = Start + glm::dvec3{Length, Length * 0.004, 0.0};
	result.category = line_class();
	return result;
}

// the chainage a turnout of the type starts at on the line of the length: in its middle, or at its end for a symmetric switch
double start_for(layout::turnout_type const &Type, double const Length, int const Direction) {
	if (Type.kind == turnout_kind::symmetric) {
		return Direction > 0 ? Length : 0.0;
	}
	return Direction > 0 ? Length * 0.4 : Length * 0.6;
}

glm::dvec2 plan(layout::network const &Network, node_id const Node) {
	auto const *at{Network.find(Node)};
	REQUIRE(at != nullptr);
	return geometry::plan_of(at->position);
}

// the turn of the parts of a diverging track and the angle of its blade
double turn_of(std::vector<switch_design::part> const &Parts, double const Entry) {
	auto result{Entry};
	for (auto const &part : Parts) {
		auto const k1{part.radius1 != 0.0 ? 1.0 / part.radius1 : 0.0};
		auto const k2{part.radius2 != 0.0 ? 1.0 / part.radius2 : 0.0};
		result += 0.5 * (k1 + k2) * part.length;
	}
	return result;
}

// the legs of the turnout where the type puts them on a straight from its start along the direction, to the hand
void check_legs(layout::network const &State, layout::turnout const &Turnout, layout::turnout_type const &Type, glm::dvec2 const &Along) {
	auto const start{plan(State, Turnout.start)};
	auto const hand{static_cast<double>(Turnout.hand)};
	auto const heading_at_end = [&](line_id const Track) { return State.find(Track)->solved.end.heading; };
	switch (Type.kind) {
	case turnout_kind::symmetric: {
		// each track turning by half of the angle between them, to both sides
		auto const half{0.5 * std::atan(1.0 / Type.ratio)};
		CHECK(geometry::signed_angle(Along, heading_at_end(Turnout.main)) == doctest::Approx(-hand * half).epsilon(1e-9));
		CHECK(geometry::signed_angle(Along, heading_at_end(Turnout.diverging)) == doctest::Approx(hand * half).epsilon(1e-9));
		CHECK(State.find(Turnout.start)->ends.size() == 3);
		break;
	}
	case turnout_kind::slip:
	case turnout_kind::crossing: {
		// the crossing track across the middle at the angle of the slip, its ends half of its length from the crossing
		auto const centre{start + Along * Type.half};
		auto const across{geometry::turned(Along, hand * Type.angle)};
		CHECK(glm::distance(plan(State, Turnout.main_end), start + Along * 2.0 * Type.half) < 1e-9);
		CHECK(glm::distance(plan(State, Turnout.cross_start), centre - across * Type.half) < 1e-9);
		CHECK(glm::distance(plan(State, Turnout.cross_end), centre + across * Type.half) < 1e-9);
		CHECK(std::abs(geometry::signed_angle(across, heading_at_end(Turnout.crossing))) < 1e-12);
		if (Type.kind == turnout_kind::slip) {
			// the slip curves from the start to the end of the crossing track, from its start to the end of the main one
			CHECK(std::abs(geometry::signed_angle(across, heading_at_end(Turnout.diverging))) < 1e-12);
			// along the track it leaves up to the slip curve, the curve, along the track it meets after it
			CHECK(State.find(Turnout.diverging)->solved.length == doctest::Approx(2.0 * (Type.half - Type.curve.tangent()) + Type.curve.length()).epsilon(1e-12));
			CHECK(State.find(Turnout.cross_end)->ends.size() == 2);
			if (Type.slip_curves == 2) {
				CHECK(std::abs(geometry::signed_angle(Along, heading_at_end(Turnout.diverging2))) < 1e-12);
				CHECK(State.find(Turnout.cross_start)->ends.size() == 2);
				CHECK(State.find(Turnout.main_end)->ends.size() == 3);
			}
			// the speed of the slip curves, the line's on the tracks crossing
			CHECK(Turnout.speed_diverging == switch_curve::branch_speed(Type.radius, Type.ratio, 0.0, 0.0, false).speed);
		}
		CHECK(Turnout.speed_main == 80.0);
		break;
	}
	case turnout_kind::twofold: {
		// the second switch at the stagger along the main track, its diverging track to the other side or the same one
		CHECK(glm::distance(plan(State, Turnout.second), start + Along * Type.stagger) < 1e-9);
		CHECK(glm::distance(plan(State, Turnout.main_end), start + Along * Type.length) < 1e-9);
		CHECK(geometry::signed_angle(Along, heading_at_end(Turnout.diverging)) == doctest::Approx(hand * turn_of(Type.parts, Type.entry)).epsilon(1e-9));
		auto const hand2{Type.opposite ? -hand : hand};
		CHECK(geometry::signed_angle(Along, heading_at_end(Turnout.diverging2)) == doctest::Approx(hand2 * turn_of(Type.parts2, Type.entry2)).epsilon(1e-9));
		CHECK(State.find(Turnout.second)->ends.size() == 3);
		break;
	}
	case turnout_kind::branched: {
		// the main track whole, both diverging tracks off the start to the hand and together up to the second switch, the inner one ending
		// at 1:n and the outer one at that angle to it
		CHECK(glm::distance(plan(State, Turnout.main_end), start + Along * Type.length) < 1e-9);
		CHECK(Turnout.second == node_id::none);
		CHECK(State.find(Turnout.start)->ends.size() == 4);
		auto const &outer{State.find(Turnout.diverging)->solved};
		auto const &inner{State.find(Turnout.diverging2)->solved};
		auto const angle{std::atan(1.0 / Type.ratio)};
		CHECK(geometry::signed_angle(Along, inner.end.heading) == doctest::Approx(hand * angle).epsilon(1e-5));
		CHECK(geometry::signed_angle(inner.end.heading, outer.end.heading) == doctest::Approx(hand * angle).epsilon(1e-4));
		for (auto const at : {0.25, 0.5, 1.0}) {
			CHECK(glm::distance(inner.position(Type.stagger * at), outer.position(Type.stagger * at)) < 1e-6);
		}
		CHECK(glm::distance(inner.position(Type.stagger + 5.0), outer.position(Type.stagger + 5.0)) > 0.05);
		CHECK(Turnout.speed_diverging == switch_curve::branch_speed(Type.radius, Type.ratio, 0.0, 0.0, false).speed);
		break;
	}
	default: {
		// the main track a + b, the end of the diverging track at 1:n to the hand
		CHECK(glm::distance(plan(State, Turnout.main_end), start + Along * Type.length) < 1e-9);
		CHECK(geometry::signed_angle(Along, heading_at_end(Turnout.diverging)) == doctest::Approx(hand * std::atan(1.0 / Type.ratio)).epsilon(1e-9));
		CHECK(geometry::cross(Along, plan(State, Turnout.diverging_end) - start) * hand > 0.0);
		// the speed rule of the editor on a straight: tab. 11.2, no more than formula 9.9 gives the small radii of the industrial ones
		CHECK(Turnout.speed_diverging == switch_curve::branch_speed(Type.radius, Type.ratio, 0.0, 0.0, Type.movable).speed);
		break;
	}
	}
}

} // namespace

TEST_CASE("layout turnout kinds: every type of the catalogue is a type the model lays: ordinary, secant, symmetric, double, slips, crossings") {
	auto const names{layout::turnout_types()};
	auto const &entries{switch_design::catalogue_entries()};
	// the retired ones are known, for the tracks laid of them, and not offered
	auto const retired{std::ranges::count_if(entries, &switch_design::design::retired)};
	CHECK(retired == 5);
	CHECK(names.size() + static_cast<std::size_t>(retired) == entries.size());
	std::map<turnout_kind, int> kinds;
	for (auto const &entry : entries) {
		CAPTURE(entry.name);
		std::string why;
		auto const type{layout::turnout_type_of(entry.name, &why)};
		CAPTURE(why);
		REQUIRE(type.has_value());
		++kinds[type->kind];
		if (entry.blades == "secant" && type->kind == turnout_kind::ordinary) {
			// the blades meet the stock rail at their angle at the end of the pre-blade stretch
			CHECK(type->entry == doctest::Approx(glm::radians(entry.entry)));
			CHECK(type->lead > 0.0);
		}
	}
	MESSAGE("the kinds: ordinary " << kinds[turnout_kind::ordinary] << ", symmetric " << kinds[turnout_kind::symmetric] << ", double " << kinds[turnout_kind::twofold] << ", slips "
	                               << kinds[turnout_kind::slip] << ", crossings " << kinds[turnout_kind::crossing]);
	CHECK(kinds[turnout_kind::symmetric] == 3);
	CHECK(kinds[turnout_kind::twofold] == 15);
	CHECK(kinds[turnout_kind::branched] == 3);
	CHECK(kinds[turnout_kind::slip] == 18);
	CHECK(kinds[turnout_kind::crossing] == 20);
	std::string why;
	CHECK_FALSE(layout::turnout_type_of("Rz 60E1-999-1:99", &why).has_value());
}

namespace {

// the type laid on a straight to the hand along the direction: its legs, moved and back, taken out, undone
void check_laid(std::string const &Name, layout::turnout_type const &Type, int const Hand, int const Direction) {
	CAPTURE(Name);
	CAPTURE(Hand);
	CAPTURE(Direction);
	layout::model model;
	auto const length{Type.kind == turnout_kind::symmetric ? 400.0 : 1000.0};
	REQUIRE(model.execute(straight({0.0, 100.0, 0.0}, length)).done);
	auto const line{model.state().lines().begin()->first};
	auto const before{model.state()};
	auto const chainage{start_for(Type, length, Direction)};
	auto const made{model.execute(layout::insert_turnout{line, chainage, Name, Hand, Direction})};
	CAPTURE(reasons_of(made));
	if (false == made.done && Type.name.find("16/12") != std::string::npos) {
		// fitted to the tangents measured on a scenery, not of Id-4: its transition curve too short for the norms at its speed
		CHECK(reasons_of(made).find("ST-T1-A6 tab. 9.14") != std::string::npos);
		CHECK(model.state().same(before));
		return;
	}
	REQUIRE(made.done);
	auto const &state{model.state()};
	check_invariants(state);
	REQUIRE(made.turnouts.size() == 1);
	auto const &turnout{*state.find(made.turnouts.front())};
	CHECK(layout::kind_of(turnout) == Type.kind);
	// the start where it was put, the turnout running along the line or against it; a symmetric switch away from its line
	glm::dvec2 const along{static_cast<double>(Direction), 0.0};
	CHECK(glm::distance(plan(state, turnout.start), glm::dvec2{chainage, 0.0}) < 1e-9);
	check_legs(state, turnout, Type, along);
	// moved along its line and back, the same to the micrometre; a symmetric switch isn't moved off the end of its line
	auto const moved{model.execute(layout::move_turnout{turnout.id, 7.5})};
	CAPTURE(reasons_of(moved));
	CHECK(moved.done == (Type.kind != turnout_kind::symmetric));
	if (moved.done) {
		check_invariants(model.state());
		CHECK(glm::distance(plan(model.state(), model.state().find(turnout.id)->start), glm::dvec2{chainage + Direction * 7.5, 0.0}) < 1e-9);
		REQUIRE(model.undo());
	}
	// taken out: the line one again, as it was laid
	auto const removed{model.execute(layout::remove_turnout{turnout.id})};
	REQUIRE(removed.done);
	check_invariants(model.state());
	CHECK(model.state().lines().size() == 1);
	CHECK(model.state().turnouts().empty());
	REQUIRE(model.undo());
	REQUIRE(model.undo());
	CHECK(model.state().same(before));
}

} // namespace

TEST_CASE("layout turnout kinds: every type laid on a straight both ways to both sides: its legs where the catalogue puts them, one step to undo") {
	for (auto const &name : layout::turnout_types()) {
		auto const type{layout::turnout_type_of(name)};
		REQUIRE(type.has_value());
		for (auto const hand : {1, -1}) {
			check_laid(name, *type, hand, 1);
			check_laid(name, *type, hand, -1);
		}
	}
}

TEST_CASE("layout turnout kinds: the secant blades of S42 meet the stock rail at their angle at the end of the pre-blade stretch") {
	layout::model model;
	REQUIRE(model.execute(straight()).done);
	auto const line{model.state().lines().begin()->first};
	auto const made{model.execute(layout::insert_turnout{line, 400.0, "Rz S42-190-1:7", 1, 1})};
	CAPTURE(reasons_of(made));
	REQUIRE(made.done);
	auto const &state{model.state()};
	auto const &turnout{*state.find(made.turnouts.front())};
	auto const type{layout::turnout_type_of("Rz S42-190-1:7")};
	auto const &elements{state.find(turnout.diverging)->solved.elements};
	REQUIRE(elements.size() >= 2);
	// along the main track for the pre-blade stretch, then turned by 25' at the tip of the blade, the arc turning the rest of 1:7
	CHECK(elements.front().kind == layout::element_kind::straight);
	CHECK(elements.front().length == doctest::Approx(type->lead));
	auto const kink{geometry::signed_angle(elements[0].tangent(elements[0].length), elements[1].direction)};
	CHECK(kink == doctest::Approx(glm::radians(25.0 / 60.0)));
	CHECK(geometry::signed_angle({1.0, 0.0}, state.find(turnout.diverging)->solved.end.heading) == doctest::Approx(std::atan(1.0 / 7.0)).epsilon(1e-9));
	// the turn at the tip isn't a step of the line: the node at the start holds the heading of the main track
	check_invariants(state);
}

TEST_CASE("layout turnout kinds: double switches, slips, crossings and symmetric switches aren't laid into a curve (ST-T1-A6 11.4 pkt 4)") {
	layout::model model;
	layout::create_line curved;
	curved.start = {0.0, 100.0, 0.0};
	curved.end = {1400.0, 100.0, 400.0};
	layout::vertex corner;
	corner.point = {700.0, 0.0};
	corner.radius = 1200.0;
	corner.transition_in = 70.0;
	corner.transition_out = 70.0;
	curved.vertices = {corner};
	curved.category = line_class();
	curved.category.track = norms::track_kind::side;
	REQUIRE(model.execute(curved).done);
	auto const line{model.state().lines().begin()->first};
	auto const &laid{model.state().find(line)->solved};
	double middle{0.0};
	for (auto const &e : laid.elements) {
		if (e.role == layout::element_role::arc) {
			middle = e.chainage + 0.5 * e.length;
		}
	}
	auto const before{model.state()};
	for (auto const *name : {"Rpd 49E1-190-1:9/1:9", "Rkpd 60E1-190-1:9", "Rkp 49E1-190-1:9", "Skrz 49E1-1:9"}) {
		CAPTURE(name);
		auto const refused{model.execute(layout::insert_turnout{line, middle, name, 1, 1})};
		CHECK_FALSE(refused.done);
		CAPTURE(reasons_of(refused));
		CHECK(reasons_of(refused).find("11.4 pkt 4") != std::string::npos);
		CHECK(model.state().same(before));
	}
	// an ordinary switch with secant blades is bent, in a side track
	auto const bent{model.execute(layout::insert_turnout{line, middle, "Rz S42-205-1:9 I", 1, 1})};
	CAPTURE(reasons_of(bent));
	CHECK(bent.done);
	if (bent.done) {
		check_invariants(model.state());
		CHECK(model.state().find(bent.turnouts.front())->bent());
		REQUIRE(model.undo());
	}
	// a symmetric switch at the end of a line ending in its curve
	auto const split{model.execute(layout::split_line{line, middle})};
	REQUIRE(split.done);
	REQUIRE(model.execute(layout::delete_line{split.lines.front()}).done);
	auto const symmetric{model.execute(layout::insert_turnout{line, model.state().find(line)->solved.length, "Rls 49E1-215-1:4,8", 1, 1})};
	CHECK_FALSE(symmetric.done);
	CAPTURE(reasons_of(symmetric));
	CHECK(reasons_of(symmetric).find("symmetric") != std::string::npos);
}

namespace {

// a turnout of the type laid into a line, to any side both ways; a symmetric switch at an end of it
layout::command inserted_turnout(random_run &Run, layout::line const &Line, std::string const &Type) {
	auto chainage{Run.uniform(0.0, Line.solved.length)};
	auto const direction{Run.either()};
	if (layout::turnout_type_of(Type)->kind == turnout_kind::symmetric) {
		chainage = direction > 0 ? Line.solved.length : 0.0;
	}
	return layout::insert_turnout{Line.id, chainage, Type, Run.either(), direction};
}

// the turnouts of the network counted by their kinds
void count_kinds(layout::network const &State, std::vector<turnout_id> const &Turnouts, std::map<turnout_kind, int> &Counts) {
	for (auto const id : Turnouts) {
		if (auto const *made{State.find(id)}) {
			++Counts[layout::kind_of(*made)];
		}
	}
}

// the edit of the roll with the type drawn; none, if there's nothing to make it with
std::optional<layout::command> drawn_edit(random_run &Run, network_parts const &Parts, std::string const &Type, double const Roll) {
	auto const &state{Run.model.state()};
	if (Roll < 0.40 && false == Parts.plain.empty()) {
		return inserted_turnout(Run, *state.find(Run.one_of(Parts.plain)), Type);
	}
	if (Roll < 0.55 && false == Parts.turnouts.empty()) {
		return layout::move_turnout{Run.one_of(Parts.turnouts), Run.uniform(-30.0, 30.0)};
	}
	if (Roll < 0.62 && false == Parts.turnouts.empty()) {
		return layout::change_turnout{Run.one_of(Parts.turnouts), Type};
	}
	if (Roll < 0.70 && false == Parts.turnouts.empty()) {
		return layout::remove_turnout{Run.one_of(Parts.turnouts)};
	}
	if (Roll < 0.80 && false == Parts.plain.empty()) {
		return Run.split_of(*state.find(Run.one_of(Parts.plain)));
	}
	if (Roll < 0.90 && Parts.free.size() >= 2) {
		return Run.join_of(Parts.free);
	}
	if (Parts.plain.size() > 2) {
		return layout::delete_line{Run.one_of(Parts.plain)};
	}
	return std::nullopt;
}

// random edits with every type of the catalogue: laid along the lines (symmetric switches at their free ends), moved, changed to any
// other type, taken out, with splits, joins and deletions of the lines, undoing and redoing; after each the invariants, a refusal changing
// nothing, an undo giving the state before
void random_kind_edits(unsigned const Seed, int const Count) {
	random_run run{Seed};
	auto &model{run.model};
	auto const types{layout::turnout_types()};
	REQUIRE(model.execute(three_curves()).done);
	REQUIRE(model.execute(straight({0.0, 100.0, -300.0}, 1200.0)).done);
	REQUIRE(model.execute(straight({0.0, 100.0, -600.0}, 300.0)).done);
	run.keep();
	std::map<turnout_kind, int> laid;
	check_invariants(model.state());
	for (int step = 0; step < Count; ++step) {
		CAPTURE(step);
		network_parts const parts{model.state()};
		auto const roll{run.uniform(0.0, 1.0)};
		if (run.undone_or_redone(roll, 0.07, 0.10, check_invariants)) {
			continue;
		}
		auto const &type{run.one_of(types)};
		auto const command{drawn_edit(run, parts, type, roll)};
		if (false == command.has_value()) {
			continue;
		}
		if (auto const result{run.execute(*command)}; result.done) {
			count_kinds(model.state(), result.turnouts, laid);
		}
		check_invariants(model.state());
	}
	MESSAGE("seed " << Seed << ": " << run.summary() << "laid: ordinary " << laid[turnout_kind::ordinary] << ", symmetric " << laid[turnout_kind::symmetric] << ", double "
	                << laid[turnout_kind::twofold] << ", slips " << laid[turnout_kind::slip] << ", crossings " << laid[turnout_kind::crossing] << "; " << model.state().turnouts().size()
	                << " turnouts at the end");
	auto &tally{run.tally};
	CHECK(tally["insert turnout"].first >= 5);
	CHECK(tally["insert turnout"].second >= 1);
	CHECK(tally["move turnout"].first >= 2);
	CHECK(tally["remove turnout"].first >= 1);
	CHECK(laid.size() >= 3);
	// every state undone back to the start, the lines laid first left
	while (model.undoable() > 3) {
		REQUIRE(model.undo());
		check_invariants(model.state());
	}
	CHECK(model.state().same(run.history.front()));
}

} // namespace

TEST_CASE("layout turnout kinds P: 200 random edits with every type along arcs and transitions, seed 5150: valid nodes or a refusal, undo exact") {
	random_kind_edits(5150u, 200);
}

TEST_CASE("layout turnout kinds P: 200 random edits with every type along arcs and transitions, seed 2718: valid nodes or a refusal, undo exact") {
	random_kind_edits(2718u, 200);
}

TEST_CASE("layout turnout kinds P: 200 random edits with every type along arcs and transitions, seed 1618: valid nodes or a refusal, undo exact") {
	random_kind_edits(1618u, 200);
}

namespace {

// the ends of the two paths of a switch track read back, the pieces of each joined to the bit
std::vector<glm::dvec3> switch_ends(layout::generated_part const &Part, layout::turnout const &Turnout, bool const Movable) {
	std::vector<glm::dvec3> result;
	auto const track{test::read_track(Part.text)};
	REQUIRE(track->eType == tt_Switch);
	REQUIRE(track->m_paths.size() == 2);
	CHECK(track->name() == Part.name);
	REQUIRE(track->SwitchExtension != nullptr);
	CHECK(track->SwitchExtension->fVelocity == static_cast<float>(Turnout.velocity));
	CHECK(track->SwitchExtension->m_movablenose == Movable);
	for (auto const &path : track->m_paths) {
		auto const &pieces{path.pieces.empty() ? std::vector{path} : path.pieces};
		for (std::size_t k = 1; k < pieces.size(); ++k) {
			CHECK(pieces[k - 1].points[segment_data::point::end] == pieces[k].points[segment_data::point::start]);
		}
		result.push_back(path.points[segment_data::point::start]);
		result.push_back(path.points[segment_data::point::end]);
	}
	return result;
}

// the ends of the pieces of a plain track read back
std::vector<glm::dvec3> plain_ends(layout::generated_part const &Part) {
	std::vector<glm::dvec3> result;
	for (auto const &piece : Part.pieces[0]) {
		auto const track{test::read_track(piece.text)};
		REQUIRE(track->eType == tt_Normal);
		CHECK(track->name() == piece.name);
		result.push_back(track->m_paths.front().points[segment_data::point::start]);
		result.push_back(track->m_paths.front().points[segment_data::point::end]);
	}
	return result;
}

} // namespace

TEST_CASE("layout turnout kinds G: every type made into the tracks of the simulator, read back by TTrack::Load, the legs at the nodes to the bit") {
	test::track_reading const reading;
	for (auto const &name : layout::turnout_types()) {
		CAPTURE(name);
		auto const type{layout::turnout_type_of(name)};
		layout::model model;
		auto const length{type->kind == turnout_kind::symmetric ? 400.0 : 1000.0};
		REQUIRE(model.execute(straight({0.0, 100.0, 0.0}, length)).done);
		auto const line{model.state().lines().begin()->first};
		auto const made{model.execute(layout::insert_turnout{line, start_for(*type, length, 1), name, -1, 1})};
		CAPTURE(reasons_of(made));
		if (false == made.done && type->name.find("16/12") != std::string::npos) {
			continue;
		}
		REQUIRE(made.done);
		auto const &state{model.state()};
		auto const &turnout{*state.find(made.turnouts.front())};
		auto const generated{layout::generate(state, turnout.id)};
		CAPTURE(generated.text);
		for (auto const &error : generated.errors) {
			CAPTURE(error);
			CHECK(false);
		}
		REQUIRE_FALSE(generated.parts.empty());
		// the legs of the turnout, the nodes of its own and those of the line it lies on
		std::vector<glm::dvec3> legs;
		for (auto const id : {turnout.start, turnout.main_end, turnout.diverging_end, turnout.diverging2_end, turnout.cross_start, turnout.cross_end}) {
			if (id != node_id::none && std::ranges::find(legs, state.find(id)->position) == legs.end()) {
				legs.push_back(state.find(id)->position);
			}
		}
		// each end of each path read back: at a leg, or meeting the end of another path of the turnout there to the bit
		std::vector<glm::dvec3> ends;
		std::set<std::size_t> legs_met;
		for (auto const &part : generated.parts) {
			CAPTURE(part.name);
			auto const met{part.is_switch ? switch_ends(part, turnout, type->movable) : plain_ends(part)};
			ends.insert(ends.end(), met.begin(), met.end());
		}
		// the paths of a switch from its start: its two starts at one point, counted once
		std::map<std::tuple<double, double, double>, int> counts;
		for (auto const &end : ends) {
			++counts[{end.x, end.y, end.z}];
		}
		for (auto const &end : ends) {
			CAPTURE(end.x);
			CAPTURE(end.z);
			if (auto const at_leg{std::ranges::find(legs, end)}; at_leg != legs.end()) {
				legs_met.insert(static_cast<std::size_t>(at_leg - legs.begin()));
				continue;
			}
			// inside the turnout: two ends meet, or the ends of the paths of the switch which ends there and of the track going on
			CHECK(counts[{end.x, end.y, end.z}] >= 2);
		}
		CHECK(legs_met.size() == legs.size());
	}
}

TEST_CASE("layout turnout kinds G: the project file keeps the double switches, slips and crossings and lays their tracks again the same to the bit") {
	layout::model model;
	REQUIRE(model.execute(straight()).done);
	auto const line{model.state().lines().begin()->first};
	auto const twofold{model.execute(layout::insert_turnout{line, 100.0, "Rpd 49E1-190-1:9/1:9", 1, 1})};
	CAPTURE(reasons_of(twofold));
	REQUIRE(twofold.done);
	std::vector<line_id> plain;
	for (auto const &[id, each] : model.state().lines()) {
		if (each.turnout == turnout_id::none && each.solved.length > 200.0) {
			plain.push_back(id);
		}
	}
	REQUIRE_FALSE(plain.empty());
	auto const tail{plain.back()};
	REQUIRE(model.execute(layout::insert_turnout{tail, 200.0, "Rkpd 49E1-300-1:9", -1, -1}).done);
	for (auto const &[id, each] : model.state().lines()) {
		if (each.turnout == turnout_id::none && each.solved.length > 300.0) {
			REQUIRE(model.execute(layout::insert_turnout{id, 150.0, "Skrz 49E1-1:9", 1, 1}).done);
			break;
		}
	}
	REQUIRE(model.state().turnouts().size() == 3);
	check_invariants(model.state());
	// the network as settle() leaves it (test_project_file.cpp): the tracks a turnout lays laid before the node at its start takes the grade
	// of the line laid beyond it, 1e-16 off the ones laid again from the nodes as they are
	auto settled{model.state()};
	{
		layout::transaction change{settled};
		for (auto const &[id, each] : settled.turnouts()) {
			change.change(id);
		}
		layout::settle(change);
	}
	project::document written;
	written.network = settled;
	auto const text{project::write(written)};
	auto const read{project::read(text)};
	CAPTURE(read.error);
	REQUIRE(read.project.has_value());
	CHECK(read.notes.empty());
	auto const &network{read.project->network};
	CHECK(network.same(settled));
	for (auto const &[id, each] : settled.lines()) {
		CAPTURE(layout::number(id));
		CHECK(network.find(id)->solved == each.solved);
	}
	CHECK(project::write(*read.project) == text);
}

TEST_CASE("layout turnout kinds: over a break of the grade line a double switch keeps its tracks at the heights of the main one, a slip and a crossing are refused") {
	for (auto const *name : {"Rpd 49E1-190-1:9/1:9", "Rkpd 60E1-190-1:9", "Skrz 49E1-1:9"}) {
		CAPTURE(name);
		auto const type{layout::turnout_type_of(name)};
		REQUIRE(type.has_value());
		auto const twofold{type->kind == turnout_kind::twofold};
		// the break in the middle of the second part of a double switch, of the whole of the others
		auto const at{100.0 + (twofold ? 0.5 * (type->stagger + type->length) : 0.5 * type->length)};
		layout::model model;
		auto broken{straight()};
		auto const length{glm::length(broken.end - broken.start)};
		broken.grades = {{at, broken.start.y, 2000.0}};
		broken.end.y = broken.start.y + (length - at) * 0.004;
		auto const laid{model.execute(broken)};
		CAPTURE(reasons_of(laid));
		REQUIRE(laid.done);
		auto const made{model.execute(layout::insert_turnout{model.state().lines().begin()->first, 100.0, name, 1, 1})};
		CAPTURE(reasons_of(made));
		REQUIRE(made.done == twofold);
		if (false == twofold) {
			CHECK(reasons_of(made).find("the grade line breaks under it") != std::string::npos);
			continue;
		}
		check_structure(model.state());
		auto const &turnout{model.state().turnouts().begin()->second};
		auto const &main{model.state().find(turnout.main)->solved};
		auto const &main2{model.state().find(turnout.main2)->solved};
		REQUIRE(main2.profile.size() == 3);
		auto const main_height = [&](double const S) { return S <= main.length ? main.elevation(S) : main2.elevation(std::min(S - main.length, main2.length)); };
		auto const &diverging{model.state().find(turnout.diverging)->solved};
		for (int metre = 0; metre <= diverging.length; ++metre) {
			auto const s{static_cast<double>(metre)};
			CAPTURE(s);
			CHECK(diverging.elevation(s) == doctest::Approx(main_height(s)).epsilon(1e-6));
		}
		auto const &diverging2{model.state().find(turnout.diverging2)->solved};
		for (int metre = 0; metre <= diverging2.length; ++metre) {
			auto const s{static_cast<double>(metre)};
			CAPTURE(s);
			CHECK(diverging2.elevation(s) == doctest::Approx(main_height(main.length + s)).epsilon(1e-6));
		}
	}
}
