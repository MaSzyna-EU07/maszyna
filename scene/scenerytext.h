/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <cstddef>
#include <ios>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace scene
{

// location of a piece of text in a scenery file, as byte offsets
struct source_span
{
	std::streamoff begin{-1};
	std::streamoff end{-1};

	bool valid() const
	{
		return begin >= 0 && end > begin;
	}
};

// the text of the scenery files as the editor patches it when it saves a scenery (scene/scenelayerssave.cpp): the
// definitions of the nodes changed in the editor have the values of their placement replaced, every other byte of the
// file is carried over as it is
namespace scenery_text
{

struct text_token
{
	std::size_t begin;
	std::size_t end;
	std::string text; // lower case
};

struct text_change
{
	std::size_t begin;
	std::size_t end;
	std::string text;
};

bool is_separator(char Char);
// splits scenery text into tokens the same way the scenery parser does: comments are skipped, quoted text is kept together
std::vector<text_token> tokenize(std::string const &Text);
// a value as the editor writes it, with three decimals
std::string number(double Value);
std::string numbers(glm::dvec3 const &Values);
// makes the changes, which mustn't overlap, in the text
void apply(std::string &Text, std::vector<text_change> Changes);

// placement to write into definition of a model instance. empty parts are left as they are
struct model_placement
{
	std::optional<glm::dvec3> location; // in the coordinates used by the definition
	std::optional<glm::vec3> angles; // complete rotation of the instance
	glm::vec3 rotation{0.f}; // rotation the loader adds to the angle specified in the definition
	std::optional<glm::vec3> scale; // scale factor to put in the definition
	std::optional<std::string> name; // name of the node
};

bool about_equal(float Left, float Right);
// the definition of a model instance with the parts of the placement given replaced. returns: false, with Error, if
// the text isn't a definition of a model instance
bool patch_model(std::string &Text, model_placement const &Placement, std::string &Error);
// the definition of a memory cell with the location, if given, and the track, if given and another, replaced
bool patch_memcell(std::string &Text, std::optional<glm::dvec3> const &Location, std::string const &Track, std::string &Error);
// the definition of an event launcher with the location replaced
bool patch_launcher(std::string &Text, glm::dvec3 const &Location, std::string &Error);
// the line end of the text, from its first line; Fallback for a text of one line
std::string detect_eol(std::string const &Text, std::string const &Fallback);
// a line end at the end of the text, unless it has one or is empty
void ensure_newline(std::string &Text, std::string_view Eol);
// locations of the node definitions of specified kinds in the text of a scenery file: from "node" to the closing "end<kind>",
// tokens split as the parser does it, comments skipped
std::vector<source_span> node_definitions(std::string const &Text, std::set<std::string> const &Kinds);

} // namespace scenery_text

} // namespace scene
