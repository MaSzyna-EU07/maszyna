/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/layout/layoutAnchors.hpp"
#include "editor/layout/layoutNetwork.hpp"

#include "editor/editorProjectSetup.hpp"
#include "world/worldcache.h"

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

// The model of the track geometry (editor-tracks-domain.md §9): the domain of the editor, kept in the very file of the world source its
// tracks are in, the package of their map or the stored scenario (scene::LayerStore::Model(), world_source_binary::model_version), and
// written with them. The tracks stay what the simulator reads. Binary, in the container of the files of the packages
// (world/worldsourcebinary.h) with a type of its own: the version of the schema first, then the fields of document in their order. Read
// and written here only, a newer schema refused.
namespace project
{

inline constexpr std::uint32_t schema_version{1};
inline constexpr std::uint32_t file_type{world_cache::four_cc('E', 'S', 'T', 'P')};

// a node of the simulator written by the generator: the name, the line it's made of (the main track of a turnout for its switch track),
// the file it's written into and the checksum of its text (checksum()), to tell a change made outside the editor
struct generated_node
{
	std::string kind{"track"};
	std::string name;
	layout::line_id line{layout::line_id::none};
	std::string file; // relative to the folder of the scenery, as the includes name it
	std::uint64_t sum{0};

	bool operator==(generated_node const &) const = default;
};

// the //$ lines of a kind read from a scenery file when the map was first opened (§9: they stay in the file until the author removes
// them): an //$h or an //$p record with the line it became, if it became one, and why not; the lines of the other kinds as a whole
struct legacy_record
{
	char mark{'h'};
	std::string file;
	layout::line_id line{layout::line_id::none};
	std::string why;
	std::vector<std::string> lines; // the mark taken off

	bool operator==(legacy_record const &) const = default;
};

struct document
{
	layout::network network; // the lines, the nodes and the turnouts, the profiles of the norms by place, the identifiers handed out
	std::vector<generated_node> generated;
	std::set<layout::line_id> hand_changed;
	std::vector<layout::anchor> anchors; // of the lineside objects
	std::vector<legacy_record> legacy;
	std::optional<project_setup::setup> setup; // the assumptions of the project; none: not said yet
};

// the same contents: the lines and the nodes, the norms, the identifiers handed out and the rest
bool same(document const &A, document const &B);

// the bytes of the model; empty if they couldn't be packed
std::string write(document const &Project);

struct read_result
{
	std::optional<document> project;
	std::string error; // why there's none: not a project file, a newer schema, a field it can't read
	std::vector<std::string> notes; // the lines which can't be laid as they are kept
};
// the lines are laid between their nodes as read; the nodes keep what's written of them
read_result read(std::string_view const Bytes);

// the words of the index of the scenarios: a name with no blanks, %20 for a blank, %25 for a percent sign; - for none
std::string word(std::string_view const Text);
std::string unword(std::string_view const Word);

} // namespace project
