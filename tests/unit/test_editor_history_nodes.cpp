#include "stdafx.h"
#include "doctest.h"

#include "application/editorhistorynodes.h"
#include "model/AnimModel.h"
#include "scene/scenenode.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <set>
#include <string>
#include <vector>

// a node deleted in the editor leaves the steps of the history, those to be done again too (editor_mode::nullify_history_pointers())

namespace {

// what a step of the history (editor_mode::EditorSnapshot) keeps of the nodes
struct step {
	struct copy {
		TAnimModel *model { nullptr };
		std::string name;
	};
	struct followed {
		struct {
			scene::basic_node *node { nullptr };
		} saved;
	};
	std::uint64_t serial { 0 };
	scene::basic_node *node_ptr { nullptr };
	std::string node_name;
	std::vector<copy> copies;
	std::vector<followed> infra;
	bool joined { false };
};

// the steps of changes of so many steps each, the first of each change not joined to the one before
std::vector<step> changes_of(std::vector<std::size_t> const &lengths) {
	std::vector<step> steps;
	for (auto const length : lengths)
		for (std::size_t i { 0 }; i < length; ++i) {
			steps.emplace_back();
			steps.back().joined = i > 0;
		}
	return steps;
}

} // namespace

TEST_CASE("editor history: a deleted model leaves the steps, the copies of an array too") {
	TAnimModel gone{scene::node_data{}};
	TAnimModel kept{scene::node_data{}};
	std::vector<step> steps(3);
	steps[0].node_ptr = &gone;
	steps[1].node_ptr = &kept;
	// the structures under a track built twice, and both taken back: the step which took the first ones out waits to be done again
	steps[2].copies = {{&gone}, {&kept}};
	steps[2].infra.resize(2);
	steps[2].infra[0].saved.node = &gone;
	steps[2].infra[1].saved.node = &kept;

	history_steps::forget_node(steps, &gone);
	CHECK(steps[0].node_ptr == nullptr);
	CHECK(steps[1].node_ptr == &kept);
	REQUIRE(steps[2].copies.size() == 2);
	CHECK(steps[2].copies[0].model == nullptr);
	CHECK(steps[2].copies[1].model == &kept);
	REQUIRE(steps[2].infra.size() == 1);
	CHECK(steps[2].infra[0].saved.node == &kept);
}

TEST_CASE("editor history: one step made is told in a full history too") {
	std::vector<step> steps;
	auto const make = [&steps](std::uint64_t const serial, std::size_t const most) {
		if (steps.size() >= most)
			steps.erase(steps.begin());
		steps.emplace_back();
		steps.back().serial = serial;
	};

	// nothing made yet, then the first step
	CHECK_FALSE(history_steps::one_since(steps, 0));
	make(1, 3);
	CHECK(history_steps::one_since(steps, 0));
	CHECK_FALSE(history_steps::one_since(steps, 1));
	// one and two more
	make(2, 3);
	CHECK(history_steps::one_since(steps, 1));
	CHECK_FALSE(history_steps::one_since(steps, 0));
	CHECK_FALSE(history_steps::one_since(steps, 2));
	make(3, 3);
	CHECK_FALSE(history_steps::one_since(steps, 1));
	// the history full: the number of the steps stays the same
	make(4, 3);
	REQUIRE(steps.size() == 3);
	CHECK(history_steps::one_since(steps, 3));
	CHECK_FALSE(history_steps::one_since(steps, 4));
	CHECK_FALSE(history_steps::one_since(steps, 2));
}

TEST_CASE("editor history: one step made is told in a history of a single step") {
	std::vector<step> steps(1);
	steps.back().serial = 7;
	CHECK_FALSE(history_steps::one_since(steps, 7));
	// the step before was dropped for this one
	steps.back().serial = 8;
	CHECK(history_steps::one_since(steps, 7));
}

TEST_CASE("editor history: the names of the models a step may put back") {
	std::vector<step> steps(3);
	// a model deleted, the copies taken out by a step, one still in the scene, which the step has no name of
	steps[0].node_name = "structure_a";
	steps[1].copies.resize(3);
	steps[1].copies[0].name = "structure_b";
	steps[1].copies[1].name = "structure_c";

	std::set<std::string, std::less<>> names { "kept" };
	history_steps::add_names(steps, names);
	CHECK(names == std::set<std::string, std::less<>> { "kept", "structure_a", "structure_b", "structure_c" });
}

TEST_CASE("editor history: single steps over the limit go one by one, the oldest first") {
	CHECK(history_steps::oldest_over(std::vector<step> {}, 0) == 0);
	CHECK(history_steps::oldest_over(changes_of({1, 1, 1}), 3) == 0);
	CHECK(history_steps::oldest_over(changes_of({1, 1, 1}), 2) == 1);
	CHECK(history_steps::oldest_over(changes_of({1, 1, 1}), 1) == 2);
}

TEST_CASE("editor history: a change of many steps goes whole or stays whole") {
	// one step too many, but the oldest change is of three
	CHECK(history_steps::oldest_over(changes_of({3, 1, 1}), 4) == 3);
	CHECK(history_steps::oldest_over(changes_of({3, 1, 1}), 5) == 0);
	// a single one first, then the change behind it
	CHECK(history_steps::oldest_over(changes_of({1, 3, 2}), 5) == 1);
	CHECK(history_steps::oldest_over(changes_of({1, 3, 2}), 4) == 4);
}

TEST_CASE("editor history: the last change stays, longer than the limit too") {
	CHECK(history_steps::oldest_over(changes_of({5}), 3) == 0);
	CHECK(history_steps::oldest_over(changes_of({2, 5}), 3) == 2);
	CHECK(history_steps::oldest_over(changes_of({1, 1}), 0) == 1);
	// and goes whole once there's another after it
	CHECK(history_steps::oldest_over(changes_of({5, 1}), 3) == 5);
}

TEST_CASE("editor history: a history which begins in the middle of a change has no step left out") {
	auto steps { changes_of({3, 1}) };
	steps.erase(steps.begin());
	CHECK(history_steps::oldest_over(steps, 2) == 2);
	CHECK(history_steps::oldest_over(steps, 3) == 0);
}
