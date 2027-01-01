/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/animalfences.h"

#include <algorithm>

#include "world/budgetcategory.h"

// what tells a fence and where it stands in the way, without the scenery (that part is in world/animalfences.cpp)
namespace animal_fences {

namespace {

// how the names of the files begin of the fences kept outside of the folder of the fences (ogrodzenia/)
constexpr std::array<std::string_view, 5> beginnings{"ogrodzen", "plot", "parkan", "siatka", "ekranakust"};
constexpr std::string_view wall{"mur"};

double distance(glm::dvec2 const &Point, glm::dvec2 const &Start, glm::dvec2 const &End) {
	auto const along{End - Start};
	auto const length{glm::dot(along, along)};
	auto const at{length > 0.0 ? std::clamp(glm::dot(Point - Start, along) / length, 0.0, 1.0) : 0.0};
	return glm::distance(Point, Start + along * at);
}

double cross(glm::dvec2 const &A, glm::dvec2 const &B) { return A.x * B.y - A.y * B.x; }

// whether the two pieces cross each other
bool crossing(glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C, glm::dvec2 const &D) {
	return cross(B - A, C - A) * cross(B - A, D - A) < 0.0 && cross(D - C, A - C) * cross(D - C, B - C) < 0.0;
}

bool touching(glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C, glm::dvec2 const &D) {
	return crossing(A, B, C, D) || std::min({distance(A, C, D), distance(B, C, D), distance(C, A, B), distance(D, A, B)}) < Halfroom;
}

} // namespace

bool IsFence(std::string_view const Name) {
	using enum budget_category::Category;
	if (auto const category{budget_category::OfModel(Name)}; category != none) {
		return category == fence || category == hedge;
	}
	auto const key{budget_category::ModelKey(Name)};
	std::string_view file{key};
	if (auto const slash{file.rfind('/')}; slash != std::string_view::npos) {
		file.remove_prefix(slash + 1);
	}
	return file == wall || std::ranges::any_of(beginnings, [file](std::string_view const Beginning) { return file.starts_with(Beginning); });
}

bool InTheWay(std::span<glm::dvec2 const> const Way, std::array<glm::dvec2, 3> const &Triangle) {
	auto const &[a, b, c]{Triangle};
	auto const lowest{glm::min(a, glm::min(b, c)) - Halfroom};
	auto const highest{glm::max(a, glm::max(b, c)) + Halfroom};
	for (std::size_t i = 1; i < Way.size(); ++i) {
		auto const &from{Way[i - 1]};
		auto const &to{Way[i]};
		// most of the triangles of a long fence are far from the way
		if (std::max(from.x, to.x) < lowest.x || std::min(from.x, to.x) > highest.x || std::max(from.y, to.y) < lowest.y || std::min(from.y, to.y) > highest.y) {
			continue;
		}
		if (touching(from, to, a, b) || touching(from, to, b, c) || touching(from, to, c, a)) {
			return true;
		}
	}
	return false;
}

} // namespace animal_fences
