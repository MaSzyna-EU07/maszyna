#include "stdafx.h"
#include "doctest.h"

#include "world/animalfences.h"

#include <array>

// the fences in the way of the deer and the wild boars (world/animalfences.h)

namespace {

// 24 m away from the track, along +x
std::array<glm::dvec2, 2> const way{{{0.0, 0.0}, {24.0, 0.0}}};

// a panel of a fence seen from above: upright, so a line
bool blocks(glm::dvec2 const &From, glm::dvec2 const &To) { return animal_fences::InTheWay(way, {From, To, To}); }

} // namespace

TEST_CASE("animal fences: told by the folder and by the name of the file") {
	using animal_fences::IsFence;
	CHECK(IsFence("models/ogrodzenia/przeslo-ogrodzeniowe-eliza-iii-polargos_10120cm.t3d"));
	CHECK(IsFence("ogrodzenia\\plot_beton_plyty2_100m.t3d"));
	CHECK(IsFence("szlakowe/ekranakustyczny_20m.t3d"));
	CHECK(IsFence("Miejskie/Plot_beton_10m.t3d"));
	CHECK(IsFence("ogrodzenie_2slupki"));
	CHECK(IsFence("slimson/mur.t3d"));
	CHECK(IsFence("plants/zywoplot_10m.t3d"));
	CHECK_FALSE(IsFence("przytorowe/murawa.t3d"));
	CHECK_FALSE(IsFence("animals/jelen_je.t3d"));
	CHECK_FALSE(IsFence("tree.t3d"));
	CHECK_FALSE(IsFence(""));
}

TEST_CASE("animal fences: a fence along the track is in the way") {
	// 4.6 m from the axis of the track, as in Orzechowo
	CHECK(blocks({4.6, -50.0}, {4.6, 50.0}));
	// askew
	CHECK(blocks({2.0, -10.0}, {20.0, 10.0}));
}

TEST_CASE("animal fences: a fence beside the way or past its end isn't") {
	CHECK_FALSE(blocks({0.0, 3.0}, {24.0, 3.0}));
	CHECK_FALSE(blocks({10.0, 1.0}, {10.0, 50.0}));
	CHECK_FALSE(blocks({26.0, -50.0}, {26.0, 50.0}));
	CHECK_FALSE(blocks({-5.0, -50.0}, {-5.0, 50.0}));
}

TEST_CASE("animal fences: the animal takes some room about its way") {
	CHECK(blocks({10.0, 0.5}, {10.0, 50.0}));
	CHECK(blocks({24.5, -50.0}, {24.5, 50.0}));
}

TEST_CASE("animal fences: a way of several pieces") {
	std::array<glm::dvec2, 3> const bent{{{0.0, 0.0}, {10.0, 0.0}, {10.0, 20.0}}};
	CHECK(animal_fences::InTheWay(bent, {glm::dvec2{5.0, 10.0}, glm::dvec2{15.0, 10.0}, glm::dvec2{15.0, 10.0}}));
	CHECK_FALSE(animal_fences::InTheWay(bent, {glm::dvec2{0.0, 10.0}, glm::dvec2{8.0, 10.0}, glm::dvec2{8.0, 10.0}}));
	CHECK_FALSE(animal_fences::InTheWay(std::span{bent}.first(1), {glm::dvec2{0.0, 0.0}, glm::dvec2{1.0, 0.0}, glm::dvec2{1.0, 1.0}}));
}
