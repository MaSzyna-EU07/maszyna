#include "stdafx.h"
#include "doctest.h"

#include "application/editorhistorynodes.h"
#include "model/AnimModel.h"
#include "scene/scenenode.h"

#include <cstdint>
#include <vector>

// a node deleted in the editor leaves the steps of the history, those to be done again too (editor_mode::nullify_history_pointers())

namespace {

// what a step of the history (editor_mode::EditorSnapshot) keeps of the nodes
struct step {
	struct copy {
		TAnimModel *model { nullptr };
	};
	struct followed {
		struct {
			scene::basic_node *node { nullptr };
		} saved;
	};
	std::uint64_t serial { 0 };
	scene::basic_node *node_ptr { nullptr };
	std::vector<copy> copies;
	std::vector<followed> infra;
};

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
