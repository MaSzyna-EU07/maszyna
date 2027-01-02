/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <span>
#include <string>
#include <vector>
#include "editor/editorTrack.hpp"

// where a switch goes which can't lie right where it was asked for, along a straight or a curve alike: only distances along the line and
// what the caller tells of them, no tracks

namespace switch_place
{

enum class outcome
{
	none, // nothing fits
	asked, // right where it was asked for
	moved, // at the nearest place which takes it
	lengthened, // on past a free end of the line
	shorter // a shorter switch of the same rail
};

struct place
{
	outcome how{outcome::none};
	int shape{-1}; // the template laid
	double along{0.0}; // where the switch starts
	double by{0.0}; // how far it was moved
	double before{0.0}; // how much longer the line has to be before its start and past its end
	double after{0.0};
	bool found() const { return how != outcome::none; }
	bool otherwise() const { return found() && how != outcome::asked; }
};

struct request
{
	std::span<editor_track::switch_template const> templates;
	int armed{-1};
	double length{0.0}; // of the line
	int direction{1}; // the switch runs along the line, below 0 against it
	double pressed{0.0}; // where it was asked to start
	bool free_start{false}; // nothing joined to the line there: it can be lengthened
	bool free_end{false};
	std::function<double(int)> wanted; // where the template would start, drawn to the joints and the like
	std::function<bool(int, double)> takes; // whether the line takes the template starting there
};

place find(request const &Request);

// the templates to try in place of the one chosen: of its kind and rail, shorter, the longest first
std::vector<int> shorter(std::span<editor_track::switch_template const> const Templates, int const Armed);

} // namespace switch_place
