#include "stdafx.h"
#include "doctest.h"

#include "world/SleeperFastenings.h"
#include "world/SleeperGeometry.h"
#include "world/SleeperRules.h"

// the file under test needs nothing of the tracks. the tests don't link it, so it's taken in here
#include "../../world/SleeperClips.cpp" // NOSONAR(cpp:S5536) see above

#include <algorithm>
#include <vector>

// which fastenings of the rails close beside one another, as at a frog, have their clips in a rail, and what goes on the timber in their
// place (world/SleeperClips.cpp). the timber lies along x from 0 to 3 m, the foot of a rail reaches 75 mm to each side

namespace {

using namespace track_sleepers;
using role = fastened_rails::role;

// a model with the parts said to be there; only whether they're there is looked at
beam_model model_of(bool const Slide, bool const Clip) {
	static int part{0};
	auto *const there{reinterpret_cast<TSubModel *>(&part)};
	beam_model model;
	model.stretchable = true;
	model.seat = 0.02f;
	auto const add = [&](int const Part, glm::vec2 const &Span, glm::vec2 const &Heights) {
		model.parts[Part] = there;
		model.spans[Part] = Span;
		model.heights[Part] = Heights;
	};
	add(part_plate, {-0.165f, 0.165f}, {0.f, 0.1f});
	add(part_check, {-0.165f, 0.278f}, {0.f, 0.14f});
	if (Slide)
		add(part_slide, {-0.32f, -0.079f}, {0.f, 0.036f});
	if (Clip)
		add(part_clip, {0.056f, 0.15f}, {0.02f, 0.1f});
	return model;
}

beam timber() {
	beam result;
	result.from = {0.0, 0.0, 0.0};
	result.to = {3.0, 0.0, 0.0};
	return result;
}

fastened_rails::hit rail_at(double const At, role const Kind = role::plain) {
	return {At, Kind, {1.0, 0.0}, 0.075, 0.0};
}

fastening plate_at(double const At, float const Scale = 1.f) {
	return {part_plate, {At, 0.0, 0.0}, {1.0, 0.0}, Scale};
}

// where the clips are, along the timber, on the left (below zero) or the right side of their rails
std::vector<double> clips_in(std::vector<fastening> const &Fastenings) {
	std::vector<double> result;
	for (auto const &fastening : Fastenings)
		if (fastening.part == part_clip)
			result.push_back(fastening.point.x * fastening.across.x);
	std::ranges::sort(result);
	return result;
}

} // namespace

TEST_CASE("fastenings: a rail with room around it keeps its plate") {
	auto const model{model_of(true, true)};
	std::vector<fastening> fastenings{plate_at(1.0)};
	part_clips(fastenings, {rail_at(1.0), rail_at(1.5)}, timber(), model);
	REQUIRE(fastenings.size() == 1);
	CHECK(fastenings.front().part == part_plate);
	CHECK(fastenings.front().scale == 1.f);
}

TEST_CASE("fastenings: a plate narrowed between rails is a plain one as wide, the clips where there's room") {
	auto const model{model_of(true, true)};
	// two rails whose feet nearly meet: one plate squeezed from 0.835 to 1.33 under both
	std::vector<fastening> fastenings{plate_at(1.0, 1.5f)};
	fastenings.front().shift = 0.0825f;
	std::vector const rails{rail_at(1.0), rail_at(1.165)};
	auto const before{fastening_reach(fastenings.front(), {0.0, 0.0}, {1.0, 0.0}, model)};
	CHECK(clips_sunk(fastenings.front(), rails, {0.0, 0.0}, {1.0, 0.0}, model));
	part_clips(fastenings, rails, timber(), model);
	REQUIRE(fastenings.size() == 3);
	auto const &plain{fastenings.front()};
	CHECK(plain.part == part_slide);
	auto const after{fastening_reach(plain, {0.0, 0.0}, {1.0, 0.0}, model)};
	CHECK(after.x == doctest::Approx(before.x));
	CHECK(after.y == doctest::Approx(before.y));
	// its top as high as the seat of the rails
	CHECK(plain.lift + model.heights[part_slide].x + plain.height * (model.heights[part_slide].y - model.heights[part_slide].x) == doctest::Approx(model.seat));
	// one on the outer side of each rail, none between them
	CHECK(clips_in(fastenings) == std::vector{-1.0, 1.165});
	CHECK_FALSE(clips_sunk(plain, rails, {0.0, 0.0}, {1.0, 0.0}, model));
}

TEST_CASE("fastenings: a plate cut short beside a rail is made long enough for its clip, short of the plate beside") {
	auto const model{model_of(true, true)};
	auto const narrow{plate_at(1.0, 0.5f)}; // from 0.9175 to 1.0825
	std::vector fastenings{narrow};
	part_clips(fastenings, {rail_at(1.0)}, timber(), model);
	auto const alone{fastening_reach(fastenings.front(), {0.0, 0.0}, {1.0, 0.0}, model)};
	CHECK(alone.x == doctest::Approx(0.84));
	CHECK(alone.y == doctest::Approx(1.16));
	CHECK(clips_in(fastenings) == std::vector{-1.0, 1.0});
	// another plate from 1.1 on: no clip on that side
	fastenings = {narrow, plate_at(1.265)};
	part_clips(fastenings, {rail_at(1.0), rail_at(1.265)}, timber(), model);
	auto const beside{fastening_reach(fastenings.front(), {0.0, 0.0}, {1.0, 0.0}, model)};
	CHECK(beside.y == doctest::Approx(1.09));
	CHECK(clips_in(fastenings) == std::vector{-1.0});
}

TEST_CASE("fastenings: a clip stands over the joint of two plain plates lying end to end") {
	auto const model{model_of(true, true)};
	// the room for one clip between the feet, with the plates of the two rails meeting in the middle of it
	std::vector fastenings{plate_at(1.0, 0.5f), plate_at(1.23, 0.5f)};
	part_clips(fastenings, {rail_at(1.0), rail_at(1.23)}, timber(), model);
	auto const clips{clips_in(fastenings)};
	REQUIRE(clips.size() == 3);
	CHECK(clips[0] == doctest::Approx(-1.0));
	CHECK(clips[1] == doctest::Approx(1.0));
	CHECK(clips[2] == doctest::Approx(1.23));
}

TEST_CASE("fastenings: a fastening of two rails apart otherwise than its seats has its clips in them") {
	auto const model{model_of(true, true)};
	fastening both{part_check, {1.0, 0.0, 0.0}, {1.0, 0.0}, 1.f, 0.0565f};
	both.both = true;
	CHECK_FALSE(clips_sunk(both, {rail_at(1.0), rail_at(1.113)}, {0.0, 0.0}, {1.0, 0.0}, model));
	CHECK(clips_sunk(both, {rail_at(0.97), rail_at(1.143)}, {0.0, 0.0}, {1.0, 0.0}, model));
}

TEST_CASE("fastenings: a check rail is held on its outer side, a stock rail by its chair") {
	auto model{model_of(true, true)};
	std::vector<fastening> fastenings{plate_at(1.0, 2.f)};
	// the check rail lies on the side the rail faces, to the right, 113 mm from it: no clip between the two
	part_clips(fastenings, {rail_at(1.0, role::checked)}, timber(), model);
	auto const clips{clips_in(fastenings)};
	REQUIRE(clips.size() == 2);
	CHECK(clips[0] == doctest::Approx(-1.0));
	CHECK(clips[1] == doctest::Approx(1.113));
	model.parts[part_chair] = model.parts[part_plate];
	fastenings = {plate_at(1.0, 0.7f)};
	part_clips(fastenings, {rail_at(1.0, role::stock)}, timber(), model);
	CHECK(fastenings.front().part == part_slide);
	CHECK(clips_in(fastenings).empty());
}

TEST_CASE("fastenings: a model with no clips of their own goes without them there, one with no slide plate is as before") {
	std::vector const rails{rail_at(1.0), rail_at(1.165)};
	std::vector<fastening> fastenings{plate_at(1.0, 0.5f)};
	part_clips(fastenings, rails, timber(), model_of(true, false));
	REQUIRE(fastenings.size() == 1);
	CHECK(fastenings.front().part == part_slide);
	fastenings = {plate_at(1.0, 0.5f)};
	part_clips(fastenings, rails, timber(), model_of(false, true));
	REQUIRE(fastenings.size() == 1);
	CHECK(fastenings.front().part == part_plate);
	CHECK(fastenings.front().scale == 0.5f);
}

TEST_CASE("fastenings: a rail with room beside it and no clip there is told") {
	auto const model{model_of(true, true)};
	auto const told = [&](std::vector<fastening> const &Fastenings, std::vector<fastened_rails::hit> const &Rails) { return missing_clips(Fastenings, Rails, timber(), model, clip_reach).size(); };
	CHECK(told({plate_at(1.0)}, {rail_at(1.0)}) == 0);
	CHECK(told({}, {rail_at(1.0)}) == 2);
	// two rails close beside each other: the outer sides only
	std::vector const close{rail_at(1.0), rail_at(1.165)};
	CHECK(told({}, close) == 2);
	// the ones put in the place of squeezed plates hold all there's room for, the check rail too
	for (auto const &rails : {close, std::vector{rail_at(1.0, role::checked)}, std::vector{rail_at(1.0), rail_at(1.07), rail_at(1.2)}}) {
		std::vector<fastening> fastenings{plate_at(1.0, 0.5f)};
		fastenings.push_back(plate_at(1.1, 0.8f));
		fastenings.push_back(plate_at(1.2, 0.5f));
		fastenings.resize(rails.size() == 1 ? 1 : 3, plate_at(1.0));
		part_clips(fastenings, rails, timber(), model);
		CAPTURE(rails.size());
		CHECK(told(fastenings, rails) == 0);
	}
}
