/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/JunctionLightsModel.h"

#include "model/t3dwriter.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <numbers>
#include <string_view>
#include <vector>

namespace junction_furniture
{

namespace
{

glm::ivec3 const steelColour{128, 131, 134};
glm::ivec3 const blackColour{24, 25, 26};
glm::ivec3 const rubberColour{12, 12, 13};
glm::ivec3 const boardColour{18, 19, 20};
glm::ivec3 const rimColour{232, 233, 230};

// the mesh the others hang on: the post, the mast or the box of a head on its own
constexpr std::string_view bodyPart{"body"};

// the dimensions [m] give the look of the lights made for the polish roads, with lamps of 300 mm on a post of 114 mm. they weren't
// taken from the regulation. the head stands on the top of the post, over the sign on it
constexpr double postDepth{1.0}; // under the ground, for a shoulder falling away
constexpr double postRadius{0.057};
constexpr double postTop{2.84};
constexpr double headBottom{3.10};
constexpr double doorHeight{0.356};
constexpr double doorPitch{0.36};
constexpr double doorWidth{0.345};
constexpr double doorDepth{0.016};
constexpr double headHeight{3.0 * doorPitch};
constexpr double headFront{0.11}; // from the axis of the post
constexpr double headBack{-0.11};
constexpr double lensRadius{0.142};
constexpr double lensDepth{0.024};
constexpr double visorRadius{0.156};
constexpr int roundSides{32};
constexpr int farSides{10};
// [m] the small parts aren't drawn past this, and the glasses and the hoods are drawn simpler
constexpr double detailRange{80.0};
// the brightness of a light which falls to nothing at lampReach, percent: a light of 100% has the brightness of 10, and is given up
// where it falls below 0.01 (rendering/common/locallights.cpp)
constexpr double lampPower{100.0 * lampReach * lampReach * 0.01 / 10.0};

struct Corner
{
	glm::dvec3 point;
	glm::dvec3 normal;
};
using Ring = std::vector<Corner>;

// a triangle with the normals of its corners, turned to the side they point to
void addTriangle(t3d::MeshPart &part, Corner const &a, Corner const &b, Corner const &c)
{
	auto const face{glm::cross(b.point - a.point, c.point - a.point)};
	if (glm::length(face) < 1e-9)
	{
		return;
	}
	auto const outwards{glm::dot(face, a.normal + b.normal + c.normal) >= 0.0};
	for (auto const *corner : {&a, outwards ? &b : &c, outwards ? &c : &b})
	{
		part.points.emplace_back(corner->point);
		part.normals.emplace_back(corner->normal);
		part.uvs.emplace_back(0.f, 0.f);
	}
}

// the surface between two rings of the same number of corners. the rings of a closed surface end where they start
void addStrip(t3d::MeshPart &part, Ring const &first, Ring const &second)
{
	for (std::size_t index = 0; index + 1 < first.size(); ++index)
	{
		addTriangle(part, first[index], first[index + 1], second[index + 1]);
		addTriangle(part, first[index], second[index + 1], second[index]);
	}
}

Ring facing(Ring ring, glm::dvec3 const &normal)
{
	for (auto &corner : ring)
	{
		corner.normal = normal;
	}
	return ring;
}

// a circle facing +z, its normals leaning forwards by Lean: 0 outwards, 1 all the way
Ring circle(glm::dvec3 const &centre, double const radius, double const lean, int const sides = roundSides)
{
	Ring ring;
	for (int side = 0; side <= sides; ++side)
	{
		auto const angle{2.0 * std::numbers::pi * side / sides};
		glm::dvec3 const outwards{std::cos(angle), std::sin(angle), 0.0};
		ring.emplace_back(centre + outwards * radius, glm::normalize(outwards * (1.0 - lean) + glm::dvec3{0.0, 0.0, lean}));
	}
	return ring;
}

// the box of the lamps, narrower at the back
void addBox(t3d::MeshPart &part)
{
	constexpr double front{headFront - doorDepth - 0.004};
	constexpr double middle{-0.045};
	std::array<glm::dvec2, 6> const plan{glm::dvec2{-0.163, front}, {0.163, front}, {0.163, middle}, {0.105, headBack}, {-0.105, headBack}, {-0.163, middle}};
	t3d::Builder const box{part, 1.0};
	auto const at = [](glm::dvec2 const &place, double const height) { return glm::dvec3{place.x, headBottom + height, place.y}; };
	glm::dvec3 const up{0.0, 1.0, 0.0};
	for (std::size_t index = 0; index < plan.size(); ++index)
	{
		auto const &from{plan[index]};
		auto const &to{plan[(index + 1) % plan.size()]};
		glm::dvec3 const outwards{from.x + to.x, 0.0, from.y + to.y};
		box.Quad(at(from, 0.0), at(to, 0.0), at(to, headHeight), at(from, headHeight), outwards);
		box.Triangle(at({0.0, 0.0}, headHeight), at(from, headHeight), at(to, headHeight), up);
		box.Triangle(at({0.0, 0.0}, 0.0), at(from, 0.0), at(to, 0.0), -up);
	}
	// the frame the doors close on
	box.Bar({0.0, headBottom, front - 0.022}, {0.0, headBottom, front}, doorWidth, headHeight);
}

// how far the hood reaches out over the lamp at the height, from 1 at its top to -1 at its bottom: straight down at its end, then cut
// slantwise back to the door
double visorReach(double const height)
{
	constexpr double longest{0.285};
	constexpr double shortest{0.018};
	constexpr double cut{0.30};
	auto const share{std::clamp((height + 1.0) / (1.0 + cut), 0.0, 1.0)};
	// round where the two meet
	constexpr double bend{0.18};
	auto const eased{share > 1.0 - bend ? 1.0 - bend + bend * std::sin(0.5 * std::numbers::pi * (share - 1.0 + bend) / bend) : share};
	return std::lerp(shortest, longest, eased);
}

// the hood over a lamp: a thin tube hanging a little, its end cut slantwise, on a collar on the door
void addVisor(t3d::MeshPart &part, glm::dvec3 const &centre, int const sides)
{
	constexpr double thickness{0.004};
	constexpr double droop{0.10}; // down for each metre out
	Ring outerBack;
	Ring outerFront;
	Ring innerBack;
	Ring innerFront;
	for (int side = 0; side <= sides; ++side)
	{
		auto const angle{2.0 * std::numbers::pi * side / sides};
		glm::dvec3 const outwards{std::sin(angle), std::cos(angle), 0.0};
		auto const reach{visorReach(outwards.y)};
		glm::dvec3 const forwards{0.0, -droop * reach, reach};
		outerBack.emplace_back(centre + outwards * visorRadius, outwards);
		outerFront.emplace_back(centre + outwards * visorRadius + forwards, outwards);
		innerBack.emplace_back(centre + outwards * (visorRadius - thickness), -outwards);
		innerFront.emplace_back(centre + outwards * (visorRadius - thickness) + forwards, -outwards);
	}
	glm::dvec3 const rim{0.0, 0.0, 1.0};
	addStrip(part, outerBack, outerFront);
	addStrip(part, innerBack, innerFront);
	if (sides < roundSides)
	{
		return;
	}
	addStrip(part, facing(outerFront, rim), facing(innerFront, rim));
	auto const front{centre + glm::dvec3{0.0, 0.0, 0.014}};
	addStrip(part, circle(centre, visorRadius + 0.010, 0.0), circle(front, visorRadius + 0.008, 0.0));
	addStrip(part, circle(front, visorRadius + 0.008, 1.0), circle(front, visorRadius - 0.001, 1.0));
}

// the glass of a lamp, bulging, in level ribs with a groove under each. a rib is tilted up and a groove down
void addGlass(t3d::MeshPart &ribs, t3d::MeshPart &grooves, glm::dvec3 const &centre)
{
	constexpr int rows{15};
	constexpr int columns{12};
	constexpr double groove{0.22}; // of the height of a row
	auto const strip = [&centre](t3d::MeshPart &part, double const bottom, double const top, double const tilt) {
		auto const edge = [&centre, tilt](double const height) {
			auto const half{std::sqrt(std::max(0.0, lensRadius * lensRadius - height * height))};
			Ring line;
			for (int column = 0; column <= columns; ++column)
			{
				auto const across{half * (2.0 * column / columns - 1.0)};
				auto const share{(across * across + height * height) / (lensRadius * lensRadius)};
				glm::dvec3 const normal{across / lensRadius * 0.45, height / lensRadius * 0.45 + tilt, 1.0};
				line.emplace_back(centre + glm::dvec3{across, height, lensDepth * (1.0 - share)}, glm::normalize(normal));
			}
			return line;
		};
		addStrip(part, edge(bottom), edge(top));
	};
	constexpr double pitch{2.0 * lensRadius / rows};
	for (int row = 0; row < rows; ++row)
	{
		auto const bottom{-lensRadius + pitch * row};
		strip(grooves, bottom, bottom + groove * pitch, -0.5);
		strip(ribs, bottom + groove * pitch, bottom + pitch, 0.18);
	}
}

// the same from afar: flat, just behind the ribs
void addDisc(t3d::MeshPart &part, glm::dvec3 const &centre)
{
	auto const edge{circle(centre - glm::dvec3{0.0, 0.0, 0.0005}, lensRadius, 1.0, farSides)};
	Corner const middle{centre - glm::dvec3{0.0, 0.0, 0.0005}, {0.0, 0.0, 1.0}};
	for (std::size_t index = 0; index + 1 < edge.size(); ++index)
	{
		addTriangle(part, middle, edge[index], edge[index + 1]);
	}
}

// a glass as a disc, the mesh parent, with the ribs over it nearby, switched on and off with it. their names start with name: the game
// takes any part named Light_On... for a lamp
void addLens(t3d::Model &model, t3d::MeshPart &disc, std::string const &parent, std::string const &name, std::array<glm::ivec3, 2> const &colours, glm::dvec3 const &glass)
{
	addDisc(disc, glass);
	auto &ribs{model.Mesh(name + "_ribs", parent, {}, colours[0])};
	auto &grooves{model.Mesh(name + "_grooves", parent, {}, colours[1])};
	for (auto *part : {&ribs, &grooves})
	{
		part->maxDistance = detailRange;
		part->selfIllum = disc.selfIllum;
	}
	addGlass(ribs, grooves, glass);
}

struct Lamp
{
	glm::ivec3 lit;
	glm::ivec3 litGroove;
	glm::ivec3 dark;
	glm::ivec3 darkGroove;
};

// from the top: red, yellow, green
std::array<Lamp, 3> const lamps{Lamp{{255, 28, 16}, {205, 8, 6}, {92, 10, 9}, {48, 5, 5}}, Lamp{{255, 160, 8}, {215, 112, 0}, {112, 62, 8}, {62, 33, 5}},
                                Lamp{{10, 240, 150}, {0, 185, 112}, {8, 84, 68}, {4, 46, 38}}};

void addPost(t3d::Model &model)
{
	auto &post{model.Mesh(bodyPart, {}, {}, steelColour)};
	t3d::Builder{post, 0.5}.Frustum({.base = {0.0, -postDepth, 0.0}, .length = postDepth + postTop, .baseRadius = postRadius, .topRadius = postRadius, .segments = 24, .uRepeat = 1.0, .caps = true});

	// the door of the terminals of the cables, at the back, with the gap round it
	auto const panel = [](t3d::MeshPart &part, double const bottom, double const top, double const opening, double const radius) {
		constexpr int sides{8};
		Ring lower;
		Ring upper;
		for (int side = 0; side <= sides; ++side)
		{
			auto const angle{opening * (2.0 * side / sides - 1.0)};
			glm::dvec3 const outwards{std::sin(angle), 0.0, -std::cos(angle)};
			lower.emplace_back(outwards * radius + glm::dvec3{0.0, bottom, 0.0}, outwards);
			upper.emplace_back(outwards * radius + glm::dvec3{0.0, top, 0.0}, outwards);
		}
		addStrip(part, lower, upper);
	};
	auto &gap{model.Mesh("gap", bodyPart, {}, {60, 62, 63})};
	gap.maxDistance = detailRange;
	panel(gap, 0.597, 0.903, 0.75, postRadius + 0.0012);
	auto &door{model.Mesh("door", bodyPart, {}, steelColour)};
	door.maxDistance = detailRange;
	panel(door, 0.602, 0.898, 0.68, postRadius + 0.0024);
}

// the mast of the lights over the road
constexpr double mastTop{6.45};
constexpr double mastBottomRadius{0.125};
constexpr double mastTopRadius{0.085};
constexpr double armPlugRadius{0.075}; // of the arm at the mast
constexpr double armEndRadius{0.045};
constexpr double armPastHead{0.45}; // the arm ends this far past the farthest head

double mastRadius(double const height)
{
	return std::lerp(mastBottomRadius, mastTopRadius, std::clamp(height / mastTop, 0.0, 1.0));
}

// the pole with its base plate and bolts
void addPole(t3d::Model &model)
{
	auto &pole{model.Mesh(bodyPart, {}, {}, steelColour)};
	t3d::Builder const steel{pole, 0.5};
	steel.Frustum({.base = {0.0, -postDepth, 0.0}, .length = postDepth, .baseRadius = 0.24, .topRadius = 0.24, .segments = 24});
	steel.Bar({0.0, 0.0, -0.21}, {0.0, 0.0, 0.21}, 0.42, 0.025);
	steel.Frustum({.base = {0.0, 0.025, 0.0}, .length = mastTop - 0.025, .baseRadius = mastBottomRadius, .topRadius = mastTopRadius, .segments = 32});
	steel.Frustum({.base = {0.0, mastTop, 0.0}, .length = 0.05, .baseRadius = mastTopRadius + 0.008, .topRadius = 0.03, .segments = 32});
	auto &bolts{model.Mesh("bolts", bodyPart, {}, {92, 94, 96})};
	bolts.maxDistance = detailRange;
	for (auto const x : {-0.165, 0.165})
	{
		for (auto const z : {-0.165, 0.165})
		{
			t3d::Builder{bolts, 0.5}.Frustum({.base = {x, 0.025, z}, .length = 0.05, .baseRadius = 0.02, .topRadius = 0.02, .segments = 6});
		}
	}
	auto &door{model.Mesh("door", bodyPart, {}, {112, 115, 118})};
	door.maxDistance = detailRange;
	t3d::Builder{door, 0.5}.Bar({0.0, 0.6, -mastRadius(0.6) - 0.006}, {0.0, 0.6, -mastRadius(0.6) + 0.05}, 0.11, 0.42);
}

// the arm over the road, with the holders of the heads
void addMastArm(t3d::Model &model, int const lanes, double const laneWidth)
{
	auto &arm{model.Mesh("arm", bodyPart, {}, steelColour)};
	t3d::Builder const steel{arm, 0.5};
	glm::dvec3 const overRoad{-1.0, 0.0, 0.0};
	auto const length{LaneReach(lanes - 1, laneWidth) + armPastHead};
	steel.Frustum({.base = {0.0, armHeight, 0.0}, .axis = overRoad, .length = length, .baseRadius = armPlugRadius, .topRadius = armEndRadius, .segments = 24});
	// the collar on the pole and the flanges the arm is bolted on by
	steel.Frustum({.base = {0.0, armHeight - 0.16, 0.0}, .length = 0.32, .baseRadius = 0.105, .topRadius = 0.105, .segments = 32});
	for (auto const at : {0.16, 0.19})
	{
		steel.Frustum({.base = {-at, armHeight, 0.0}, .axis = overRoad, .length = 0.022, .baseRadius = 0.135, .topRadius = 0.135, .segments = 24});
	}
	auto &holders{model.Mesh("holders", bodyPart, {}, blackColour)};
	t3d::Builder const cast{holders, 1.0};
	for (int lane = 0; lane < lanes; ++lane)
	{
		auto const at{-LaneReach(lane, laneWidth)};
		auto const radius{std::lerp(armPlugRadius, armEndRadius, -at / length) + 0.008};
		cast.Frustum({.base = {at + 0.05, armHeight, 0.0}, .axis = overRoad, .length = 0.10, .baseRadius = radius, .topRadius = radius, .segments = 24});
		cast.Bar({at, armHeight - 0.04, 0.0}, {at, armHeight - 0.04, laneHeadFront + headBack + 0.01}, 0.07, 0.08);
	}
	// the ones of the head on the pole
	for (auto const height : {0.12, headHeight - 0.16})
	{
		auto const at{sideHeadBottom + height};
		cast.Bar({0.0, at, 0.0}, {0.0, at, sideHeadFront + headBack + 0.01}, 0.06, 0.05);
		cast.Frustum({.base = {0.0, at, 0.0}, .length = 0.05, .baseRadius = mastRadius(at) + 0.006, .topRadius = mastRadius(at) + 0.006, .segments = 32});
	}
}

// the board behind a head over the road, black with a white edge, for the lamps to stand out against the sky
void addBoard(t3d::Model &model)
{
	constexpr double width{0.66};
	constexpr double height{1.44};
	constexpr double edge{0.04};
	constexpr double bottom{headBottom + 0.5 * (headHeight - height)};
	auto const sheet = [](t3d::MeshPart &part, double const inset, double const back, double const front) {
		t3d::Builder{part, 1.0}.Bar({0.0, bottom + inset, back}, {0.0, bottom + inset, front}, width - 2.0 * inset, height - 2.0 * inset);
	};
	auto &board{model.Mesh("board", bodyPart, {}, boardColour)};
	sheet(board, 0.0, 0.004, 0.010);
	sheet(model.Mesh("rim", bodyPart, {}, rimColour), 0.002, 0.010, 0.016);
	sheet(board, edge, 0.016, 0.022);
}

// what holds the head: the cable head on the top of the post, with the arm the boss of the box stands on
void addMount(t3d::Model &model)
{
	auto &mount{model.Mesh("mount", bodyPart, {}, blackColour)};
	t3d::Builder const cast{mount, 1.0};
	auto const turned = [&cast](double const from, double const to, double const lower, double const upper) {
		cast.Frustum({.base = {0.0, from, 0.0}, .length = to - from, .baseRadius = lower, .topRadius = upper, .segments = 24});
	};
	turned(postTop - 0.07, postTop + 0.03, 0.066, 0.066);
	turned(postTop - 0.045, postTop - 0.030, 0.070, 0.070);
	turned(postTop + 0.03, postTop + 0.045, 0.071, 0.071);
	turned(postTop + 0.045, postTop + 0.13, 0.070, 0.062);
	turned(postTop + 0.13, postTop + 0.17, 0.062, 0.040);
	turned(postTop + 0.17, headBottom - 0.035, 0.040, 0.046);
	turned(headBottom - 0.035, headBottom + 0.002, 0.060, 0.068);
	// the ribs of the cast part
	for (auto const across : {-0.03, 0.03})
	{
		cast.Bar({across, postTop + 0.05, -0.078}, {across, postTop + 0.05, 0.0}, 0.012, 0.09);
	}
	// the plug of the other end of the box
	turned(headBottom + headHeight, headBottom + headHeight + 0.014, 0.050, 0.050);
	turned(headBottom + headHeight + 0.014, headBottom + headHeight + 0.032, 0.050, 0.026);
}

glm::ivec3 const boxColour{34, 35, 37};

// an arrow to the left, as the drivers see it, just in front of the glass
void addArrow(t3d::MeshPart &part, glm::dvec3 const &glass)
{
	auto const middle{glass + glm::dvec3{0.0, 0.0, lensDepth + 0.002}};
	auto const at = [&middle](double const across, double const height) { return middle + glm::dvec3{across, height, 0.0}; };
	glm::dvec3 const forwards{0.0, 0.0, 1.0};
	t3d::Builder const sheet{part, 1.0};
	sheet.Quad(at(-0.02, -0.021), at(0.108, -0.021), at(0.108, 0.021), at(-0.02, 0.021), forwards);
	sheet.Triangle(at(-0.112, 0.0), at(-0.02, -0.082), at(-0.02, 0.082), forwards);
}

void addLamp(t3d::Model &model, std::size_t const index, bool const arrow)
{
	auto const bottom{headBottom + doorPitch * static_cast<double>(lamps.size() - 1 - index) + 0.5 * (doorPitch - doorHeight)};
	auto &doors{model.Mesh("doors", bodyPart, {}, blackColour)};
	t3d::Builder const plate{doors, 1.0};
	plate.Bar({0.0, bottom, headFront - doorDepth}, {0.0, bottom, headFront}, doorWidth, doorHeight);
	auto &hinges{model.Mesh("hinges", bodyPart, {}, rubberColour)};
	hinges.maxDistance = detailRange;
	for (auto const height : {0.05, doorHeight - 0.09})
	{
		glm::dvec3 const hinge{0.5 * doorWidth, bottom + height, headFront - doorDepth - 0.014};
		t3d::Builder{hinges, 1.0}.Bar(hinge, hinge + glm::dvec3{0.0, 0.0, 0.022}, 0.012, 0.04);
	}

	glm::dvec3 const middle{0.0, bottom + 0.5 * doorHeight, headFront};
	auto &hoods{model.Mesh("visors", bodyPart, {}, blackColour)};
	hoods.maxDistance = detailRange;
	addVisor(hoods, middle, roundSides);
	auto &farHoods{model.Mesh("far_visors", bodyPart, {}, blackColour)};
	farHoods.minDistance = detailRange;
	addVisor(farHoods, middle, farSides);
	// the seal of the glass
	auto const glass{middle + glm::dvec3{0.0, 0.0, 0.004}};
	auto &seals{model.Mesh("seals", bodyPart, {}, rubberColour)};
	seals.maxDistance = detailRange;
	addStrip(seals, circle(middle + glm::dvec3{0.0, 0.0, 0.001}, visorRadius - 0.003, 1.0), circle(glass, lensRadius, 1.0));

	auto const &lamp{lamps[index]};
	auto const on{std::format("Light_On{:02}", index)};
	auto const off{std::format("Light_Off{:02}", index)};
	auto &lit{model.Mesh(on, bodyPart, {}, lamp.lit)};
	lit.selfIllum = t3d::SelfIllumAlways;
	auto &dark{model.Mesh(off, bodyPart, {}, lamp.dark)};
	if (arrow && index + 1 == lamps.size())
	{
		// of the green lamp only the arrow lights
		addArrow(lit, glass);
		addArrow(dark, glass);
		addLens(model, model.Mesh("mask", bodyPart, {}, {15, 16, 16}), "mask", "mask", {glm::ivec3{15, 16, 16}, {8, 9, 9}}, glass);
	}
	else
	{
		addLens(model, lit, on, std::format("on{}", index), {lamp.lit, lamp.litGroove}, glass);
		addLens(model, dark, off, std::format("off{}", index), {lamp.dark, lamp.darkGroove}, glass);
		if (arrow)
		{
			addArrow(model.Mesh("arrows", bodyPart, {}, {6, 6, 6}), glass);
		}
	}
	// what it lights around it. it has no glare, and leaves the shadows to the lamps of the streets
	model.Light({.name = std::format("glow{}", index),
	             .parent = on,
	             .position = glass + glm::dvec3{0.0, 0.0, lensDepth + 0.03},
	             .direction = {0.0, 0.0, 1.0},
	             .colour = glm::dvec3{lamp.lit},
	             .falloffAngle = 150.0,
	             .hotspotAngle = 40.0,
	             .hotspotPower = lampPower,
	             .farDecayRadius = lampReach,
	             .lightOnly = true,
	             .castShadows = false});
}

void addLamps(t3d::Model &model, bool const arrow)
{
	for (std::size_t index = 0; index < lamps.size(); ++index)
	{
		addLamp(model, index, arrow);
	}
}

} // namespace

std::string LightsModel(bool const Arrow)
{
	t3d::Model model;
	addPost(model);
	addMount(model);
	addBox(model.Mesh("box", bodyPart, {}, boxColour));
	addLamps(model, Arrow);
	return model.Text(glm::dvec3{0.0});
}

std::string HeadModel(bool const Board, bool const Arrow)
{
	t3d::Model model;
	addBox(model.Mesh(bodyPart, {}, {}, boxColour));
	if (Board)
	{
		addBoard(model);
	}
	addLamps(model, Arrow);
	return model.Text(glm::dvec3{0.0, headBottom, 0.0});
}

std::string MastModel(int const Lanes, double const LaneWidth)
{
	t3d::Model model;
	addPole(model);
	addMastArm(model, Lanes, LaneWidth);
	return model.Text(glm::dvec3{0.0});
}

double LaneReach(int const Lane, double const LaneWidth)
{
	return besideMast + (Lane + 0.5) * LaneWidth;
}

} // namespace junction_furniture
