#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <numbers>

#include "vehicle/bones.h"

// the bones of the vehicle models (vehicle/bones.h): the rods of a steam locomotive pinned to the cranks of its
// wheels and to the crossheads, and the couplers following the next vehicle. the figures are those of the rods of the
// Ty2: a crank of 330 mm, a connecting rod of about 3 m

namespace {

double const radius{0.33};
glm::dvec3 const axle{0.0, 0.0, 0.7};

bones::rig rods() {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"pin", "crank", "wheel3", "-1.2", "0.0", "1.03"}).empty());
	REQUIRE(bones::add_point(rig, {"cross", "slide", "pin", "-1.2", "3.0", "0.7", "0", "1", "0"}).empty());
	REQUIRE(bones::add_bone(rig, {"korbowod", "pin", "cross"}).empty());
	REQUIRE(bones::add_bone(rig, {"wiazar", "pin", "none"}).empty());
	REQUIRE(bones::add_bone(rig, {"wodzik", "cross", "none"}).empty());
	return rig;
}

bones::drive turned(bones::rig const &Rig, double Angle) {
	bones::drive drive;
	drive.wheels.resize(Rig.points.size());
	drive.couplers.resize(Rig.points.size());
	drive.wheels[0] = {glm::dvec3{-1.2, 0.0, 0.7}, glm::dvec3{1.0, 0.0, 0.0}, Angle};
	return drive;
}

// where the point of the submodel, given as it stands in the model, goes with the animation
glm::dvec3 animated(bones::animation const &Animation, glm::dvec3 Origin, glm::dmat3 Rotation, glm::dvec3 Point) {
	auto const local{glm::transpose(Rotation) * (Point - Origin)};
	return Origin + Rotation * glm::dvec3(glm::dmat4(Animation.matrix) * glm::dvec4(local, 1.0));
}

} // namespace

TEST_CASE("bones: a crank pin goes round with its wheel, the crosshead slides keeping the rod's length") {
	auto const rig{rods()};
	auto const length{glm::length(rig.points[1].rest - rig.points[0].rest)};
	auto lowest{1e9};
	auto highest{-1e9};
	for (auto degrees{0}; degrees < 360; degrees += 5) {
		auto const angle{static_cast<double>(degrees)};
		CAPTURE(angle);
		auto const points{bones::pose(rig, turned(rig, angle))};
		// the pin on its circle
		CHECK(glm::length(points[0] - glm::dvec3{-1.2, 0.0, 0.7}) == doctest::Approx(radius));
		// the crosshead on its guide, the rod's length kept
		CHECK(points[1].x == doctest::Approx(-1.2));
		CHECK(points[1].z == doctest::Approx(0.7));
		CHECK(glm::length(points[1] - points[0]) == doctest::Approx(length));
		lowest = std::min(lowest, points[1].y);
		highest = std::max(highest, points[1].y);
	}
	// the stroke of the piston: twice the crank
	CHECK(highest - lowest == doctest::Approx(2.0 * radius).epsilon(0.01));
	// a quarter turn about x takes the pin from over the axle to behind it
	auto const quarter{bones::crank(glm::dvec3{0.0, 0.0, 1.0}, {glm::dvec3{0.0}, glm::dvec3{1.0, 0.0, 0.0}, 90.0})};
	CHECK(quarter.y == doctest::Approx(-1.0));
	CHECK(quarter.z == doctest::Approx(0.0).scale(1.0));
}

TEST_CASE("bones: the connecting rod keeps its ends on the pin and the crosshead, whatever its submodel's frame") {
	auto const rig{rods()};
	// the submodel with its origin in the middle of the rod, turned half round about z the way some models are made
	glm::dvec3 const origin{-1.2, 1.5, 0.86};
	auto const rotation{glm::dmat3(glm::rotate(glm::dmat4(1.0), std::numbers::pi, glm::dvec3{0.0, 0.0, 1.0}))};
	auto const pinrest{rig.points[0].rest};
	auto const crossrest{rig.points[1].rest};
	for (auto angle : {0.0, 37.0, 90.0, 180.0, 271.0}) {
		CAPTURE(angle);
		auto const points{bones::pose(rig, turned(rig, angle))};
		auto const motion{bones::bone_motion(pinrest, points[0], crossrest, points[1])};
		auto const animation{bones::localise(motion, origin, rotation)};
		auto const pin{animated(animation, origin, rotation, pinrest)};
		auto const cross{animated(animation, origin, rotation, crossrest)};
		CHECK(glm::length(pin - points[0]) == doctest::Approx(0.0).scale(1.0));
		CHECK(glm::length(cross - points[1]) == doctest::Approx(0.0).scale(1.0));
		// the angles do what TSubModel::RaAnimation() does with them after the translation
		auto matrix{glm::translate(glm::mat4(1.f), animation.translation)};
		matrix = glm::rotate(matrix, glm::radians(animation.angles.x), glm::vec3(1.f, 0.f, 0.f));
		matrix = glm::rotate(matrix, glm::radians(animation.angles.y), glm::vec3(0.f, 1.f, 0.f));
		matrix = glm::rotate(matrix, glm::radians(animation.angles.z), glm::vec3(0.f, 0.f, 1.f));
		for (auto column{0}; column < 4; ++column) {
			for (auto row{0}; row < 4; ++row) {
				CHECK(matrix[column][row] == doctest::Approx(animation.matrix[column][row]).scale(1.0).epsilon(1e-4));
			}
		}
	}
}

TEST_CASE("bones: a coupling rod moves with its pin without turning") {
	auto const rig{rods()};
	auto const points{bones::pose(rig, turned(rig, 120.0))};
	auto const motion{bones::bone_motion(rig.points[0].rest, points[0], std::nullopt, std::nullopt)};
	auto const animation{bones::localise(motion, glm::dvec3{-1.2, -1.65, 1.03}, glm::dmat3{1.0})};
	CHECK(animation.angles.x == doctest::Approx(0.0).scale(1.0));
	CHECK(glm::length(glm::dvec3(animation.translation) - (points[0] - rig.points[0].rest)) == doctest::Approx(0.0).scale(1.0));
}

TEST_CASE("bones: a coupler faces the coupler of the next vehicle as it moves") {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"hinge", "fixed", "0", "6.2", "1.06"}).empty());
	REQUIRE(bones::add_point(rig, {"hook", "coupler", "front", "0", "6.9", "1.06"}).empty());
	REQUIRE(bones::add_bone(rig, {"sprzeg", "hinge", "hook"}).empty());
	bones::drive drive;
	drive.wheels.resize(2);
	drive.couplers = {std::nullopt, glm::dvec3{0.2, -0.05, 0.0}};
	auto const points{bones::pose(rig, drive)};
	CHECK(points[1].x == doctest::Approx(0.2));
	auto const motion{bones::bone_motion(rig.points[0].rest, points[0], rig.points[1].rest, points[1])};
	auto const facing{motion.rotation * (rig.points[1].rest - rig.points[0].rest)};
	CHECK(glm::length(glm::normalize(facing) - glm::normalize(points[1] - points[0])) == doctest::Approx(0.0).scale(1.0));
	// not coupled: as made
	drive.couplers[1] = std::nullopt;
	CHECK(bones::pose(rig, drive)[1] == rig.points[1].rest);
}

TEST_CASE("bones: what the .mmd can get wrong") {
	bones::rig rig;
	CHECK_FALSE(bones::add_point(rig, {"p", "wobble", "1", "2", "3"}).empty());
	CHECK_FALSE(bones::add_point(rig, {"p", "fixed", "1", "2"}).empty());
	CHECK_FALSE(bones::add_point(rig, {"p", "fixed", "1", "x", "3"}).empty());
	// a slide driven by a point defined later
	CHECK_FALSE(bones::add_point(rig, {"c", "slide", "pin", "0", "3", "0.7", "0", "1", "0"}).empty());
	CHECK_FALSE(bones::add_point(rig, {"c", "coupler", "middle", "0", "3", "0.7"}).empty());
	CHECK(bones::add_point(rig, {"p", "fixed", "1", "2", "3"}).empty());
	CHECK_FALSE(bones::add_point(rig, {"p", "fixed", "1", "2", "3"}).empty());
	CHECK_FALSE(bones::add_bone(rig, {"rod", "q", "none"}).empty());
	CHECK_FALSE(bones::add_bone(rig, {"rod", "p", "q"}).empty());
	CHECK(bones::add_bone(rig, {"rod", "p", "none"}).empty());
	CHECK(rig.points.size() == 1);
	CHECK(rig.bones.size() == 1);
}

namespace {

// a hose of 1.3 m hanging between two points 1 m apart, in the frame of the model file (z up)
bones::rig hose() {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"kurek", "fixed", "0", "0", "0"}).empty());
	REQUIRE(bones::add_point(rig, {"zlaczka", "fixed", "1", "0", "0"}).empty());
	REQUIRE(bones::add_chain(rig, {"waz", "kurek", "zlaczka", "3", "0.25", "0", "-0.25", "0.5", "0", "-0.35", "0.75", "0", "-0.25"}).empty());
	return rig;
}

bones::chain_physics downwards() {
	bones::chain_physics physics;
	physics.gravity = glm::dvec3{0.0, 0.0, -9.81};
	return physics;
}

std::vector<glm::dvec3> rests(bones::rig const &Rig) {
	std::vector<glm::dvec3> nodes;
	for (auto const node : Rig.chains[0].nodes) {
		nodes.push_back(Rig.points[node].rest);
	}
	return nodes;
}

void settle(bones::rig const &Rig, bones::chain_state &State, glm::dvec3 Start, glm::dvec3 End, double Seconds) {
	for (auto step{0L}; step < std::lround(Seconds / 0.02); ++step) {
		bones::simulate(Rig.chains[0].lengths, State, Start, End, 0.02, downwards());
	}
}

} // namespace

TEST_CASE("bones: a chain hangs between its ends, its pieces keeping their lengths") {
	auto const rig{hose()};
	REQUIRE(rig.chains.size() == 1);
	CHECK(rig.find("waz.2") >= 0);
	CHECK(rig.chains[0].lengths.size() == 4);
	bones::chain_state state;
	glm::dvec3 const start{0.0};
	glm::dvec3 const end{1.0, 0.0, 0.0};
	bones::start_chain(state, rests(rig), start, end);
	settle(rig, state, start, end, 20.0);
	std::vector<glm::dvec3> points{start};
	points.insert(points.end(), state.now.begin(), state.now.end());
	points.push_back(end);
	for (std::size_t piece{0}; piece < rig.chains[0].lengths.size(); ++piece) {
		CAPTURE(piece);
		CHECK(glm::length(points[piece + 1] - points[piece]) == doctest::Approx(rig.chains[0].lengths[piece]).epsilon(0.01));
	}
	// hanging below its ends, the middle the lowest, and at rest
	CHECK(state.now[1].z < state.now[0].z);
	CHECK(state.now[1].z < -0.3);
	CHECK(state.now[1].x == doctest::Approx(0.5).epsilon(0.01));
	CHECK(glm::length(state.now[1] - state.before[1]) < 1e-5);
}

TEST_CASE("bones: a chain jerked by its ends swings after them and settles") {
	auto const rig{hose()};
	bones::chain_state state;
	glm::dvec3 const start{0.0};
	glm::dvec3 const end{1.0, 0.0, 0.0};
	bones::start_chain(state, rests(rig), start, end);
	settle(rig, state, start, end, 20.0);
	auto const hanging{state.now[1]};
	// both ends 0.4 m on in a tenth of a second, as the vehicle jerked by its coupler
	glm::dvec3 const shift{0.0, 0.4, 0.0};
	bones::simulate(rig.chains[0].lengths, state, start + shift, end + shift, 0.1, downwards());
	// the middle lags behind, swinging
	CHECK(state.now[1].y - hanging.y < 0.35);
	auto farthest{0.0};
	for (auto step{0L}; step < std::lround(2.0 / 0.02); ++step) {
		bones::simulate(rig.chains[0].lengths, state, start + shift, end + shift, 0.02, downwards());
		farthest = std::max(farthest, state.now[1].y - hanging.y);
	}
	// and overshoots the ends before it comes back
	CHECK(farthest > 0.4);
	settle(rig, state, start + shift, end + shift, 20.0);
	CHECK(state.now[1].y - hanging.y == doctest::Approx(0.4).epsilon(0.01));
}

TEST_CASE("bones: the hoses of two vehicles meet halfway between their cocks") {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"kurek", "fixed", "0.45", "7.6", "0.95"}).empty());
	REQUIRE(bones::add_point(rig, {"kurek_sasiada", "coupler", "front", "0.45", "8.3", "0.95"}).empty());
	REQUIRE(bones::add_point(rig, {"spotkanie", "mid", "kurek", "kurek_sasiada"}).empty());
	CHECK(rig.points[2].rest.y == doctest::Approx(7.95));
	bones::drive drive;
	drive.wheels.resize(3);
	drive.couplers = {std::nullopt, glm::dvec3{0.1, -0.2, 0.0}, std::nullopt};
	auto const points{bones::pose(rig, drive)};
	CHECK(points[2].x == doctest::Approx(0.5));
	CHECK(points[2].y == doctest::Approx(7.85));
	// a chain's node doesn't drive other points
	REQUIRE(bones::add_chain(rig, {"waz", "kurek", "spotkanie", "1", "0.45", "7.8", "0.6"}).empty());
	CHECK_FALSE(bones::add_point(rig, {"x", "mid", "kurek", "waz.1"}).empty());
	CHECK_FALSE(bones::add_chain(rig, {"waz2", "kurek", "nic", "1", "0", "0", "0"}).empty());
	CHECK_FALSE(bones::add_chain(rig, {"waz3", "kurek", "spotkanie", "2", "0", "0", "0"}).empty());
}

TEST_CASE("bones: a hose hung between two vehicles is the same chain from either end") {
	// each vehicle hangs it from its own cock to the other's: the coupling heads meet only if the two come out the same
	std::vector<double> const lengths{0.78, 0.78};
	glm::dvec3 const ours{-0.57, 7.47, 1.07};
	glm::dvec3 const theirs{-0.57, 8.445, 1.07};
	bones::chain_state forwards;
	bones::chain_state backwards;
	bones::start_chain(forwards, {glm::dvec3{-0.57, 7.9575, 0.49}}, ours, theirs);
	bones::start_chain(backwards, {glm::dvec3{-0.57, 7.9575, 0.49}}, theirs, ours);
	for (auto step{0}; step < 300; ++step) {
		// the two rocking and jerking against each other
		auto const sway{glm::dvec3{0.05 * std::sin(step * 0.13), 0.03 * std::sin(step * 0.07), 0.04 * std::cos(step * 0.11)}};
		bones::simulate(lengths, forwards, ours, theirs + sway, 0.02, downwards());
		bones::simulate(lengths, backwards, theirs + sway, ours, 0.02, downwards());
		REQUIRE(forwards.now[0] == backwards.now[0]);
	}
	// and it hangs, the pieces about their lengths
	CHECK(forwards.now[0].z < 0.6);
	CHECK(glm::length(forwards.now[0] - ours) == doctest::Approx(0.78).epsilon(0.02));
}

TEST_CASE("bones: the skin of a bent submodel follows its spine smoothly") {
	std::vector<glm::dvec3> const rest{{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 2.0, 0.0}};
	// the spine bent a quarter turn at its middle
	std::vector<glm::dvec3> const now{{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}};
	std::vector<glm::dvec3> const skin{{0.1, 0.0, 0.0}, {0.1, 1.0, 0.0}, {0.1, 2.0, 0.0}, {0.0, 1.5, 0.1}};
	auto const binds{bones::bind_skin(rest, skin)};
	REQUIRE(binds.size() == skin.size());
	auto const turns{bones::spine_turns(rest, now)};
	REQUIRE(turns.size() == 3);
	auto const at = [&binds, &now, &turns](std::size_t Index) { return bones::pose_skin(binds[Index], now, turns).position; };
	// the start as it was
	CHECK(glm::length(at(0) - glm::dvec3{0.1, 0.0, 0.0}) == doctest::Approx(0.0).scale(1.0));
	// the end turned with the last piece
	CHECK(glm::length(at(2) - glm::dvec3{1.0, 0.9, 0.0}) == doctest::Approx(0.0).scale(1.0));
	// at the bend halfway between the turns of the two pieces, as far off the spine as it was
	CHECK(glm::length(at(1) - glm::dvec3{0.1 * std::sqrt(0.5), 1.0 - 0.1 * std::sqrt(0.5), 0.0}) == doctest::Approx(0.0).scale(1.0));
	// a point off the plane of the bend stays off it
	CHECK(at(3).z == doctest::Approx(0.1));
	CHECK(at(3).x == doctest::Approx(0.5));
	// a bent submodel needs its spine
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"a", "fixed", "0", "0", "0"}).empty());
	REQUIRE(bones::add_point(rig, {"b", "fixed", "0", "1", "0"}).empty());
	CHECK(bones::add_bend(rig, {"waz", "a", "b"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"waz", "a"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"waz", "a", "c"}).empty());
	CHECK_FALSE(rig.empty());
}

TEST_CASE("bones: a hose on a running vehicle hangs as it does standing, its swing against the vehicle damped") {
	auto const rig{hose()};
	glm::dvec3 const start{0.0};
	glm::dvec3 const end{1.0, 0.0, 0.0};
	bones::chain_state standing;
	bones::start_chain(standing, rests(rig), start, end);
	for (auto step{0L}; step < std::lround(20.0 / 0.02); ++step) {
		bones::simulate(rig.chains[0].lengths, rig.chains[0].bends, standing, start, end, 0.02, downwards());
	}
	// the same at 50 km/h along the track, the frame going with it
	bones::chain_state running;
	bones::start_chain(running, rests(rig), start, end);
	glm::dvec3 const velocity{0.0, 13.9, 0.0};
	glm::dvec3 travelled{0.0};
	for (auto step{0L}; step < std::lround(20.0 / 0.02); ++step) {
		travelled += velocity * 0.02;
		bones::simulate(rig.chains[0].lengths, rig.chains[0].bends, running, start + travelled, end + travelled, 0.02, downwards());
	}
	for (std::size_t node{0}; node < standing.now.size(); ++node) {
		CAPTURE(node);
		CHECK(glm::length((bones::drawn(running, node) - travelled) - bones::drawn(standing, node)) < 0.01);
	}
	// stiff, it keeps more of its curve than a limp one: the middle hangs less far below where it was made
	bones::chain_state limp;
	bones::start_chain(limp, rests(rig), start, end);
	for (auto step{0L}; step < std::lround(20.0 / 0.02); ++step) {
		bones::simulate(rig.chains[0].lengths, limp, start, end, 0.02, downwards());
	}
	auto const made{rig.points[rig.chains[0].nodes[1]].rest};
	CHECK(glm::length(standing.now[1] - made) <= glm::length(limp.now[1] - made) + 1e-6);
}

TEST_CASE("bones: a hose on a running vehicle keeps still through frames of changing length, from its start") {
	auto const rig{hose()};
	glm::dvec3 const start{0.0};
	glm::dvec3 const end{1.0, 0.0, 0.0};
	bones::chain_state standing;
	bones::start_chain(standing, rests(rig), start, end);
	for (auto step{0L}; step < std::lround(20.0 / 0.02); ++step) {
		bones::simulate(rig.chains[0].lengths, rig.chains[0].bends, standing, start, end, 0.02, downwards());
	}
	// started at 50 km/h, with frames now short, now long: the substeps change their length from frame to frame
	bones::chain_state running;
	bones::start_chain(running, rests(rig), start, end);
	glm::dvec3 const velocity{0.0, 13.9, 0.0};
	glm::dvec3 travelled{0.0};
	auto firstsecond{0.0};
	auto settled{0.0};
	auto time{0.0};
	for (auto frame{0}; time < 20.0; ++frame) {
		auto const deltatime{frame % 2 == 0 ? 0.005 : 0.035};
		time += deltatime;
		travelled += velocity * deltatime;
		bones::simulate(rig.chains[0].lengths, rig.chains[0].bends, running, start + travelled, end + travelled, deltatime, downwards());
		for (std::size_t node{0}; node < standing.now.size(); ++node) {
			auto const off{glm::length((bones::drawn(running, node) - travelled) - bones::drawn(standing, node))};
			if (time < 1.0) {
				firstsecond = std::max(firstsecond, glm::length((bones::drawn(running, node) - travelled) - rig.points[rig.chains[0].nodes[node]].rest));
			}
			else if (time > 10.0) {
				settled = std::max(settled, off);
			}
		}
	}
	// no whip at the start: the hose doesn't fly past where it hangs, left behind by the vehicle
	CHECK(firstsecond < 0.5);
	CHECK(settled < 0.005);
}

TEST_CASE("bones: a hose clamped in its cocks swings less to the side than one hung on pins") {
	auto const rig{hose()};
	glm::dvec3 const start{0.0};
	glm::dvec3 const end{1.0, 0.0, 0.0};
	auto const &chain{rig.chains[0]};
	auto const made{rests(rig)};
	// the clamps where the nodes next to the ends are, as made
	bones::chain_ends clamped{start, end, made.front(), made.back()};
	// both swung 40 degrees to the side about the line between the ends, and let go
	auto const swung{glm::angleAxis(glm::radians(40.0), glm::dvec3{1.0, 0.0, 0.0})};
	std::vector<glm::dvec3> aside;
	for (auto const &node : made) {
		aside.push_back(swung * node);
	}
	bones::chain_state free;
	bones::start_chain(free, aside, start, end);
	bones::chain_state held;
	bones::start_chain(held, aside, start, end);
	auto widestfree{0.0};
	auto widestheld{0.0};
	for (auto step{0}; step < 50; ++step) {
		bones::simulate(chain.lengths, chain.bends, free, start, end, 0.02, downwards());
		bones::simulate(chain.lengths, chain.bends, held, clamped, 0.02, downwards());
		if (step >= 10) {
			widestfree = std::max(widestfree, std::abs(free.now[1].y));
			widestheld = std::max(widestheld, std::abs(held.now[1].y));
		}
	}
	// the clamped one comes back to hang under its ends sooner, and settles where made
	CHECK(widestheld < widestfree);
	CHECK(glm::length(held.now[1] - made[1]) < glm::length(free.now[1] - made[1]) + 1e-6);
}

TEST_CASE("bones: the half of a bellows rooted on the end of a car bends its face to the joint, the body left as made") {
	bones::rig rig;
	// the face of the car at y 0, the joint 1 m past it, the line of the head from 1 m inside this car to 2 m into the next
	REQUIRE(bones::add_point(rig, {"root", "fixed", "0", "0", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"joint", "fixed", "0", "1", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"ours", "fixed", "0", "-1", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"theirs", "fixed", "0", "3", "2"}).empty());
	// rooted, before or after the head
	REQUIRE(bones::add_bend(rig, {"miech", "root", "joint", "head", "ours", "theirs", "rooted"}).empty());
	REQUIRE(bones::add_bend(rig, {"miech", "root", "joint", "rooted", "head", "ours", "theirs"}).empty());
	REQUIRE(bones::add_bend(rig, {"waz", "root", "joint", "head", "ours", "theirs"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "head", "rooted", "ours"}).empty());
	REQUIRE(rig.bends.size() == 3);
	for (auto const &bend : rig.bends) {
		CHECK(bend.spine.size() == 2);
		CHECK(bend.head_from == 2);
		CHECK(bend.head_to == 3);
	}
	CHECK(rig.bends[0].rooted);
	CHECK(rig.bends[1].rooted);
	CHECK_FALSE(rig.bends[2].rooted);
	auto const &bend{rig.bends[0]};
	std::vector<glm::dvec3> const spine{{0.0, 0.0, 2.0}, {0.0, 1.0, 2.0}};
	// a vertex of the body behind the face, one at the face, one on the bellows halfway, one on its face at the joint
	std::vector<glm::dvec3> const skin{{1.4, -3.0, 1.0}, {1.4, 0.0, 1.0}, {1.4, 0.5, 1.0}, {1.4, 1.0, 1.0}};
	auto const binds{bones::bind_skin(spine, skin)};
	CHECK(bones::behind_root(bend, binds[0]));
	CHECK(bones::behind_root(bend, binds[1]));
	CHECK_FALSE(bones::behind_root(bend, binds[2]));
	CHECK_FALSE(bones::behind_root(bend, binds[3]));
	CHECK_FALSE(bones::behind_root(rig.bends[2], binds[0]));
	// the next car turned 0.2 rad about the joint: the face held to the line from 1 m inside this car to 2 m into the
	// next, which halves the angle between the two cars
	auto const angle{0.2};
	glm::dvec3 const theirs{2.0 * std::sin(angle), 1.0 + 2.0 * std::cos(angle), 2.0};
	auto turns{bones::spine_turns(spine, spine)};
	turns.back() = bones::line_turn(glm::dvec3{0.0, -1.0, 2.0}, glm::dvec3{0.0, 3.0, 2.0}, glm::dvec3{0.0, -1.0, 2.0}, theirs);
	bones::hold_root(bend, turns);
	auto const at = [&binds, &spine, &turns](std::size_t Index) { return bones::pose_skin(binds[Index], spine, turns).position; };
	// at the root as made
	CHECK(glm::length(at(1) - skin[1]) == doctest::Approx(0.0).scale(1.0));
	// the face on the plane through the joint square to the line of the head
	auto const line{glm::normalize(theirs - glm::dvec3{0.0, -1.0, 2.0})};
	CHECK(glm::dot(at(3) - spine[1], line) == doctest::Approx(0.0).scale(1.0));
	CHECK(glm::length(at(3) - spine[1]) == doctest::Approx(glm::length(skin[3] - spine[1])));
	// halfway turned half as much
	auto const halfway{at(2) - glm::dvec3{0.0, 0.5, 2.0}};
	CHECK(std::atan2(-halfway.y, halfway.x) == doctest::Approx(0.25 * angle).epsilon(0.02));
	// a bend not rooted turns its root with the spine
	auto unheld{turns};
	unheld.front() = glm::dquat{std::cos(0.05), 0.0, 0.0, std::sin(0.05)};
	bones::hold_root(rig.bends[2], unheld);
	CHECK(unheld.front().w == doctest::Approx(std::cos(0.05)));
}

namespace {

// a hose of the EU07's kind, 33 nodes hanging between two points 1 m apart, the first node clamped
bones::rig long_hose() {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"kurek", "fixed", "0", "0", "0"}).empty());
	REQUIRE(bones::add_point(rig, {"zlaczka", "fixed", "1", "0", "0"}).empty());
	std::vector<std::string> words{"waz", "kurek", "zlaczka", "33"};
	for (auto node{1}; node <= 33; ++node) {
		auto const along{node / 34.0};
		words.push_back(std::to_string(along));
		words.emplace_back("0");
		words.push_back(std::to_string(-1.4 * along * (1.0 - along)));
	}
	REQUIRE(bones::add_chain(rig, words).empty());
	return rig;
}

} // namespace

TEST_CASE("bones: a long hose standing keeps still through frames of every length, and is left at rest") {
	auto const rig{long_hose()};
	auto const &chain{rig.chains[0]};
	bones::chain_state state;
	bones::start_chain(state, rests(rig), glm::dvec3{0.0}, glm::dvec3{1.0, 0.0, 0.0});
	bones::chain_ends const ends{glm::dvec3{0.0}, glm::dvec3{1.0, 0.0, 0.0}, glm::dvec3{1.0 / 34.0, 0.0, -0.05}, std::nullopt};
	// frames of 4 to 9 ms, as a game running fast has them
	auto const frame = [](int Frame) { return 0.004 + 0.005 * ((Frame * 37) % 11) / 10.0; };
	auto trembled{0.0};
	auto frames{0};
	auto rested{false};
	for (auto time{0.0}; time < 20.0; ++frames) {
		auto const deltatime{frame(frames)};
		time += deltatime;
		std::vector<glm::dvec3> before;
		for (std::size_t node{0}; node < state.now.size(); ++node) {
			before.push_back(bones::drawn(state, node));
		}
		bones::simulate(chain.lengths, chain.bends, state, ends, deltatime, downwards());
		if (time > 15.0) {
			rested = rested || state.asleep;
			for (std::size_t node{0}; node < before.size(); ++node) {
				trembled = std::max(trembled, glm::distance(bones::drawn(state, node), before[node]));
			}
		}
	}
	// the nodes as still as with frames all of one length: before, they trembled by about 2 mm a frame
	CHECK(trembled < 1.0e-5);
	CHECK(rested);
	// an end moved wakes it, and the hose swings after it
	auto const hanging{state.now[16]};
	bones::chain_ends const moved{glm::dvec3{0.0, 0.05, 0.0}, glm::dvec3{1.0, 0.05, 0.0}, glm::dvec3{1.0 / 34.0, 0.05, -0.05}, std::nullopt};
	for (auto step{0}; step < 100; ++step) {
		bones::simulate(chain.lengths, chain.bends, state, moved, 0.01, downwards());
	}
	CHECK_FALSE(state.asleep);
	CHECK(state.now[16].y - hanging.y == doctest::Approx(0.05).epsilon(0.1));
}

TEST_CASE("bones: a hose on a running vehicle is drawn with its ends, not left behind by the time short of a substep") {
	auto const rig{hose()};
	bones::chain_state state;
	bones::start_chain(state, rests(rig), glm::dvec3{0.0}, glm::dvec3{1.0, 0.0, 0.0});
	glm::dvec3 const velocity{0.0, 30.0, 0.0};
	glm::dvec3 travelled{0.0};
	// a frame of 3 ms, shorter than a substep: nothing simulated, the nodes drawn gone along with the ends
	auto const before{bones::drawn(state, 1)};
	travelled += velocity * 0.003;
	bones::simulate(rig.chains[0].lengths, rig.chains[0].bends, state, travelled, glm::dvec3{1.0, 0.0, 0.0} + travelled, 0.003, downwards());
	CHECK(state.pending == doctest::Approx(0.003));
	CHECK(glm::distance(bones::drawn(state, 1), before + travelled) < 1.0e-9);
}

TEST_CASE("bones: a joint keeps the lengths of its pieces as made, stretched or pressed by the play of the coupling") {
	std::vector<glm::dvec3> const rest{{0.0, 0.0, 2.0}, {0.0, 0.2, 2.0}, {0.0, 0.4, 2.0}};
	// the next car 3 cm farther, turned a little round a curve
	std::vector<glm::dvec3> now{{0.0, 0.0, 2.0}, {0.01, 0.215, 2.0}, {0.03, 0.43, 2.0}};
	auto const turned{glm::normalize(now[2] - now[1])};
	bones::keep_lengths(rest, now);
	CHECK(now[0] == glm::dvec3{0.0, 0.0, 2.0});
	CHECK(glm::distance(now[1], now[0]) == doctest::Approx(0.2));
	CHECK(glm::distance(now[2], now[1]) == doctest::Approx(0.2));
	// each piece still pointing where it pointed
	auto const kept{glm::normalize(now[2] - now[1])};
	CHECK(glm::dot(kept, turned) == doctest::Approx(1.0));
	// pressed together, the same
	std::vector<glm::dvec3> pressed{{0.0, 0.0, 2.0}, {0.0, 0.18, 2.0}, {0.0, 0.36, 2.0}};
	bones::keep_lengths(rest, pressed);
	CHECK(pressed[2].y == doctest::Approx(0.4));
}

TEST_CASE("bones: the sway of a joint, the part of the pitch and roll of the next car it follows") {
	bones::rig rig;
	for (auto const &name : {"root", "joint", "far", "axis", "over"})
	{
		REQUIRE(bones::add_point(rig, {name, "fixed", "0", "0", "0"}).empty());
	}
	REQUIRE(bones::add_bend(rig, {"miech", "root", "joint", "far", "head", "far", "axis", "over", "sway", "0.5", "rooted"}).empty());
	REQUIRE(bones::add_bend(rig, {"kable", "root", "joint", "far", "head", "far", "axis", "over", "rooted"}).empty());
	CHECK(rig.bends[0].sway == doctest::Approx(0.5));
	CHECK(rig.bends[0].head_up == 4);
	CHECK(rig.bends[0].spine.size() == 3);
	CHECK(rig.bends[0].rooted);
	CHECK(rig.bends[1].sway == doctest::Approx(0.0));
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "sway", "2", "rooted"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "sway"}).empty());
	// a sway which isn't a number is refused, not read as 0
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "sway", "abc", "rooted"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "sway", "0.5x", "rooted"}).empty());
}

TEST_CASE("bones: a joint of sway 0 is posed as before the sway, level and turned only about the vertical") {
	std::vector<glm::dvec3> const rest{{0.0, 0.0, 2.0}, {0.0, 0.2, 2.0}, {0.0, 0.4, 2.0}};
	// the next car 3 cm farther, a little round a curve and 2 cm higher at the far end
	std::vector<glm::dvec3> const moved{{0.0, 0.0, 2.0}, {0.01, 0.215, 2.01}, {0.03, 0.43, 2.02}};
	// the spine: before the sway, keep_level() alone
	auto before{moved};
	bones::keep_level(rest, before);
	auto swayed{moved};
	bones::sway_spine(rest, swayed, 0.0);
	REQUIRE(swayed.size() == before.size());
	for (std::size_t node = 0; node < before.size(); ++node)
	{
		CAPTURE(node);
		CHECK(swayed[node].x == doctest::Approx(before[node].x));
		CHECK(swayed[node].y == doctest::Approx(before[node].y));
		CHECK(swayed[node].z == doctest::Approx(before[node].z));
	}
	// the head: before the sway, yaw_only() alone
	auto const turn{glm::angleAxis(glm::radians(10.0), glm::dvec3{0.0, 0.0, 1.0}) * glm::angleAxis(glm::radians(5.0), glm::dvec3{1.0, 0.0, 0.0}) *
	                glm::angleAxis(glm::radians(3.0), glm::dvec3{0.0, 1.0, 0.0})};
	CHECK(std::abs(glm::dot(bones::sway_turn(turn, 0.0), bones::yaw_only(turn))) == doctest::Approx(1.0));
	// the whole sway follows the next car: the turn as it is, the spine as long as made but rising with it
	CHECK(std::abs(glm::dot(bones::sway_turn(turn, 1.0), turn)) == doctest::Approx(1.0));
	auto followed{moved};
	bones::sway_spine(rest, followed, 1.0);
	auto lengths{moved};
	bones::keep_lengths(rest, lengths);
	CHECK(followed[2].z == doctest::Approx(lengths[2].z));
	CHECK(followed[2].z > before[2].z);
}

TEST_CASE("bones: the buffers of two coupled ends pressed on the straight and on a curve") {
	// two ends 1 m apart along y, the buffers 0.875 m to each side of the axis, the coupling deflected 2 cm
	bones::buffer_ends straight;
	straight.our_centre = {0.0, 0.0, 0.0};
	straight.their_centre = {0.0, 1.0, 0.0};
	straight.outwards = {0.0, 1.0, 0.0};
	straight.ours = {glm::dvec3{-0.875, 0.0, 0.0}, glm::dvec3{0.875, 0.0, 0.0}};
	straight.theirs = {glm::dvec3{0.875, 1.0, 0.0}, glm::dvec3{-0.875, 1.0, 0.0}};
	// on the straight both as the end: the deflection, as the buffers were pressed before
	auto const level{bones::buffers_pressed(straight, -0.02, 0.1)};
	CHECK(level[0] == doctest::Approx(-0.02));
	CHECK(level[1] == doctest::Approx(-0.02));
	// round a curve to the left the heads on the left 2 cm nearer, on the right 2 cm farther: the left pressed in a
	// centimetre more, the right a centimetre less
	auto curve{straight};
	curve.theirs = {glm::dvec3{0.875, 1.02, 0.0}, glm::dvec3{-0.875, 0.98, 0.0}};
	auto const pressed{bones::buffers_pressed(curve, -0.02, 0.1)};
	CHECK(pressed[0] == doctest::Approx(-0.03));
	CHECK(pressed[1] == doctest::Approx(-0.01));
	// pressed no farther than the stroke, and never pulled out
	auto sharp{straight};
	sharp.theirs = {glm::dvec3{0.875, 1.4, 0.0}, glm::dvec3{-0.875, 0.6, 0.0}};
	auto const limited{bones::buffers_pressed(sharp, -0.02, 0.1)};
	CHECK(limited[0] == doctest::Approx(-0.1));
	CHECK(limited[1] == doctest::Approx(0.0));
}

TEST_CASE("bones: a stiff joint turns only about the vertical, level and as long as made") {
	std::vector<glm::dvec3> const rest{{0.0, 0.0, 2.0}, {0.0, 0.2, 2.0}, {0.0, 0.4, 2.0}};
	// the next car 3 cm farther, a little round a curve and 2 cm higher at the far end
	std::vector<glm::dvec3> now{{0.0, 0.0, 2.0}, {0.01, 0.215, 2.01}, {0.03, 0.43, 2.02}};
	bones::keep_level(rest, now);
	CHECK(now[2].z == doctest::Approx(2.0));
	CHECK(glm::distance(now[1], now[0]) == doctest::Approx(0.2));
	CHECK(glm::distance(now[2], now[1]) == doctest::Approx(0.2));
	CHECK(now[2].x > 0.0);
	// a turn of 10 degrees round the vertical with 5 of pitch: only the 10 kept
	auto const yaw{glm::angleAxis(glm::radians(10.0), glm::dvec3{0.0, 0.0, 1.0})};
	auto const pitch{glm::angleAxis(glm::radians(5.0), glm::dvec3{1.0, 0.0, 0.0})};
	auto const kept{bones::yaw_only(yaw * pitch)};
	auto const ahead{kept * glm::dvec3{0.0, 1.0, 0.0}};
	CHECK(ahead.z == doctest::Approx(0.0));
	CHECK(glm::degrees(std::atan2(-ahead.x, ahead.y)) == doctest::Approx(10.0).epsilon(0.01));
}

TEST_CASE("bones: a joint held to the whole turn of the next car, spread evenly along it from either side") {
	bones::rig rig;
	REQUIRE(bones::add_point(rig, {"root", "fixed", "0", "0", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"joint", "fixed", "0", "1", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"far", "fixed", "0", "2", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"axis", "fixed", "0", "4", "2"}).empty());
	REQUIRE(bones::add_point(rig, {"over", "fixed", "0", "2", "3"}).empty());
	REQUIRE(bones::add_bend(rig, {"miech", "root", "joint", "far", "head", "far", "axis", "over", "rooted"}).empty());
	REQUIRE(bones::add_bend(rig, {"waz", "root", "joint", "head", "far", "axis"}).empty());
	CHECK_FALSE(bones::add_bend(rig, {"miech", "root", "joint", "head", "far", "axis", "nowhere"}).empty());
	CHECK(rig.bends[0].head_up == 4);
	CHECK(rig.bends[0].rooted);
	CHECK(rig.bends[1].head_up == -1);
	// the next car turned 0.2 rad about the vertical and rolled 0.1 rad: the joint halfway takes half of the whole turn
	std::vector<glm::dvec3> const rest{{0.0, 0.0, 2.0}, {0.0, 1.0, 2.0}, {0.0, 2.0, 2.0}};
	auto const whole{glm::angleAxis(0.2, glm::dvec3{0.0, 0.0, 1.0}) * glm::angleAxis(0.1, glm::dvec3{0.0, 1.0, 0.0})};
	std::vector<glm::dquat> turns{glm::dquat{1.0, 0.0, 0.0, 0.0}, glm::dquat{1.0, 0.0, 0.0, 0.0}, whole};
	bones::spread_turns(rest, turns);
	auto const half{glm::slerp(glm::dquat{1.0, 0.0, 0.0, 0.0}, whole, 0.5)};
	CHECK(std::abs(glm::dot(turns[1], half)) == doctest::Approx(1.0));
	// from the next car the same joint: its root the whole turn back, and halfway the same turn in the world
	std::vector<glm::dquat> back{glm::dquat{1.0, 0.0, 0.0, 0.0}, glm::dquat{1.0, 0.0, 0.0, 0.0}, glm::inverse(whole)};
	bones::spread_turns(rest, back);
	CHECK(std::abs(glm::dot(whole * back[1], turns[1])) == doctest::Approx(1.0));
}
