/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <ios>
#include <optional>
#include <set>
#include <span>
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

// what a change the scenery save made to a file concerns
enum class SaveEditKind
{
	node, // the definition of a node: changed, added or removed
	mark, // a comment line of editor data, "//$c" and the like
	include, // an include directive, of a layer or of a template, or the text of a merged layer in its place
	shape, // the definition of a shape (triangles), removed
	addition // other text the save adds: statements, the first line of a new file
};

// a change the scenery save made to a file: the bytes [begin, end) of the file as it was give way to the text
struct SaveEdit
{
	std::string file; // name of the file, relative to the scenery directory, as in save_result::files
	std::streamoff begin{0};
	std::streamoff end{0};
	std::string text;
	SaveEditKind kind{SaveEditKind::addition};
	basic_node const *node{nullptr}; // node the text defines, if any
	instance_handle instance{0}; // include of a template the text makes, if any
};

// the text of a file with the edits of the save made to it. the edits are those of this file, in the order of the file: each begins
// where the one before ended or past it, insertions at one place in the order given. returns: nothing if they aren't in order or
// reach past the text
std::optional<std::string> ApplyEdits(std::string_view Text, std::span<SaveEdit const> Edits);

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
std::vector<source_span> node_definitions(std::string const &Text, std::set<std::string, std::less<>> const &Kinds);

// the new text of a file as the save puts it together, kept as the pieces it is made of: the ones carried over from the old text
// and the ones the save wrote. the pieces written are the edits of the file. only the sizes are kept, the text is given to Edits()
class EditTrail
{
  public:
	// text carried over from the old text, from the given place on, follows
	void Copy(std::streamoff Begin, std::size_t Length);
	// text written by the save follows, in place of the given part of the old text; an empty part puts it in at its place
	void Write(std::size_t Length, SaveEditKind Kind, source_span Replaced, basic_node const *Node = nullptr, instance_handle Instance = 0);
	// text written by the save in addition to the old text follows
	void Write(std::size_t Length, SaveEditKind Kind, basic_node const *Node = nullptr, instance_handle Instance = 0);
	// a line end written to keep the pieces apart follows; it goes with the edit next to it
	void Pad(std::size_t Length);
	// the pieces of another text of the same file put in at the given place of this text
	void Insert(std::size_t Location, EditTrail const &Other);
	// the edits which make the given new text of the old text, in the order of the file
	std::vector<SaveEdit> Edits(std::string_view File, std::string_view Text) const;

  private:
	struct Piece
	{
		std::size_t length{0};
		bool copied{false};
		bool pad{false};
		// place in the old text: of a piece copied, or of the part a piece written replaces; invalid for a piece written in addition
		std::streamoff begin{-1};
		std::streamoff end{-1};
		SaveEditKind kind{SaveEditKind::addition};
		basic_node const *node{nullptr};
		instance_handle instance{0};
	};
	// the first of the pieces which start at the given place of the text, after the piece holding the place is split in two there
	std::vector<Piece>::iterator split(std::size_t Location);

	std::vector<Piece> pieces;
	std::size_t size{0};
};

} // namespace scenery_text

} // namespace scene
