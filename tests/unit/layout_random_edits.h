#pragma once

// what the random edits of the track geometry share (test_layout_commands.cpp, test_layout_turnouts.cpp, test_layout_turnout_kinds.cpp):
// the draws of a seed, the model edited, the states its undoes and redoes go to, and the count of the commands kept and refused; after each
// edit a refusal has changed nothing, and an undo gives the state before. The order of the draws is part of the tests: the seeds are picked
// for the edits they make

#include "doctest.h"
#include "draws.h"
#include "editor/layout/layoutCommands.hpp"

#include <cstddef>
#include <format>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace test::layout_fixture {

// what a random edit of the network may take, in the order of the ids
struct network_parts {
	std::vector<layout::line_id> lines;
	std::vector<layout::line_id> curved; // the ones with vertices
	std::vector<layout::line_id> plain; // the ones no turnout laid
	std::vector<layout::turnout_id> turnouts;
	std::vector<layout::node_id> free; // the nodes with one end

	explicit network_parts(layout::network const &Network) {
		for (auto const &[id, line] : Network.lines()) {
			lines.push_back(id);
			if (false == line.shape.vertices.empty()) {
				curved.push_back(id);
			}
			if (line.turnout == layout::turnout_id::none) {
				plain.push_back(id);
			}
		}
		for (auto const &[id, turnout] : Network.turnouts()) {
			turnouts.push_back(id);
		}
		for (auto const &[id, node] : Network.nodes()) {
			if (node.ends.size() == 1) {
				free.push_back(id);
			}
		}
	}
};

struct random_run {
	portable_draws draws;
	layout::model model;
	std::vector<layout::network> history; // the states the undoes go back to, the one now last
	std::vector<layout::network> redone;
	std::map<std::string, std::pair<int, int>, std::less<>> tally; // done, refused, by the kind of the command

	explicit random_run(unsigned const Seed) : draws{Seed} {}

	double uniform(double const Low, double const High) { return draws.uniform(Low, High); }
	bool chance(double const Share) { return uniform(0.0, 1.0) < Share; }
	// a side or a direction, 1 or -1
	int either() { return chance(0.5) ? 1 : -1; }
	template <typename Item>
	Item const &one_of(std::vector<Item> const &Items) {
		return Items[draws.pick(Items.size())];
	}
	// a line split at any place of it
	layout::split_line split_of(layout::line const &Line) { return {Line.id, uniform(0.0, Line.solved.length)}; }
	// two of the nodes joined, not the same one twice
	layout::join_ends join_of(std::vector<layout::node_id> const &Nodes) {
		auto const a{draws.pick(Nodes.size())};
		auto b{draws.pick(Nodes.size() - 1)};
		b += b >= a ? 1 : 0;
		return {Nodes[a], Nodes[b]};
	}

	void keep() { history.push_back(model.state()); }

	// an undo or a redo in place of an edit, if the roll is below its bound and there's one to make; Check is given the state it left
	template <typename Checks>
	bool undone_or_redone(double const Roll, double const UndoBelow, double const RedoBelow, Checks const &Check) {
		if (Roll < UndoBelow && history.size() > 1) {
			REQUIRE(model.undo());
			redone.push_back(history.back());
			history.pop_back();
			++tally["undo"].first;
		}
		else if (Roll < RedoBelow && false == redone.empty()) {
			REQUIRE(model.redo());
			history.push_back(redone.back());
			redone.pop_back();
			++tally["redo"].first;
		}
		else {
			return false;
		}
		CHECK(model.state().same(history.back()));
		Check(model.state());
		return true;
	}

	// the command done, or refused with its reasons and the state left as it was
	layout::outcome execute(layout::command const &Command, layout::edit_policy const Policy = layout::edit_policy::refuse_block) {
		auto &[done, refused]{tally[layout::command_name(Command)]};
		auto const before{model.state()};
		auto result{model.execute(Command, Policy)};
		if (result.done) {
			++done;
			keep();
			redone.clear();
		}
		else {
			++refused;
			CHECK_FALSE(result.reasons.empty());
			CHECK(model.state().same(before));
		}
		return result;
	}

	// how many of each kind were done, of all of it
	std::string summary() const {
		std::string result;
		for (auto const &[kind, counts] : tally) {
			result += std::format("{} {}/{}, ", kind, counts.first, counts.first + counts.second);
		}
		return result;
	}
};

} // namespace test::layout_fixture
