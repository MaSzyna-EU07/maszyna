/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scenelayers.h"
#include "scene/scenerytext.h"
#include "world/Track.h"
#include "world/Road.h"
#include "world/Sweep.h"
#include "world/RoadPoint.h"
#include "world/TrackPoint.h"
#include "world/powerline_entry.h"

#include "simulation/simulation.h"
#include "model/AnimModel.h"
#include "scene/scenenodegroups.h"
#include "world/MemCell.h"
#include "world/Traction.h"
#include "world/EvLaunch.h"
#include "world/Event.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "utilities/translation.h"
#include "editor/editorFormat.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <format>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

// scenery save for sceneries opened for editing.
// the scenery files are patched rather than generated: text of a file is carried over as it is, except for the
// definitions of nodes changed in the editor and the include directives affected by layer changes. this keeps
// everything the editor doesn't understand or didn't touch, comments and formatting included.

namespace scene
{

namespace
{

using namespace scenery_text;

// definition layout: node <max> <min> <name> traction <supply> <voltage> <current> <resistivity> <material> <thickness> <damage>
//   <point 1> <point 2> <point 3> <point 4> <minimal height> <segment length> <wires> <offset> <vis> [parallel <name>] endtraction
bool patch_traction(std::string &Text, TTraction const &Traction, glm::dvec3 const &Offset, std::string &Error)
{
	auto const tokens{tokenize(Text)};
	if (tokens.size() < 30 || tokens[0].text != "node" || tokens[4].text != "traction" || tokens.back().text != "endtraction")
	{
		Error = "unexpected layout of traction definition";
		return false;
	}
	std::vector<text_change> changes;
	std::size_t index{12};
	for (auto const &point : {Traction.pPoint1, Traction.pPoint2, Traction.pPoint3, Traction.pPoint4})
	{
		auto const local{point - Offset};
		for (auto const value : {local.x, local.y, local.z})
		{
			changes.emplace_back(tokens[index].begin, tokens[index].end, number(value));
			++index;
		}
	}
	auto const &p1{Traction.pPoint1};
	auto const &p2{Traction.pPoint2};
	auto const &p3{Traction.pPoint3};
	auto const &p4{Traction.pPoint4};
	changes.emplace_back(tokens[24].begin, tokens[24].end, number((p3.y - p1.y + p4.y - p2.y) * 0.5 - Traction.fHeightDifference));
	if (Traction.iNumSections > 0)
	{
		// the load truncates length / segment length, the margin keeps the rounding of the number from losing a section
		changes.emplace_back(tokens[25].begin, tokens[25].end, number(glm::length(p1 - p2) / (Traction.iNumSections + 0.001)));
	}
	apply(Text, changes);
	return true;
}

bool read_file(std::string const &Path, std::string &Content)
{
	std::ifstream input{Path, std::ios_base::binary | std::ios_base::ate};
	if (false == input.is_open())
	{
		return false;
	}
	// in one read: through the stream a character at a time, a big file took about four times as long
	auto const size{std::max(std::streamoff{0}, static_cast<std::streamoff>(input.tellg()))};
	input.seekg(0);
	Content.resize(static_cast<std::size_t>(size));
	input.read(Content.data(), size);
	Content.resize(static_cast<std::size_t>(input.gcount()));
	return true;
}

// the files of the layers the store holds get back the bytes they had before the save
void restorePackages(LayerStore &Store)
{
	if (auto const failure{Store.TakeBack()}; false == failure.empty())
	{
		ErrorLog("Scenery save: the packages couldn't be taken back: " + failure);
	}
}

constexpr layer_handle rootLayer{1}; // the scenario file

bool isBlank(char const Char)
{
	return Char == ' ' || Char == '\t';
}

// the place the blanks ahead of the location begin at, not looking past the limit
std::streamoff blanksBegin(std::string_view const Text, std::streamoff Location, std::streamoff const Limit)
{
	while (Location > Limit && isBlank(Text[static_cast<std::size_t>(Location - 1)]))
	{
		--Location;
	}
	return Location;
}

// true if the location is at the start of a line
bool startsLine(std::string_view const Text, std::streamoff const Location)
{
	return Location == 0 || Text[static_cast<std::size_t>(Location - 1)] == '\n';
}

// the place a file with the scenario initialization receives additions at: ahead of the initialization, on a line of its own where
// the initialization has one
std::streamoff placeAhead(std::string_view const Text, std::streamoff const Init)
{
	auto const linebegin{blanksBegin(Text, Init, 0)};
	return startsLine(Text, linebegin) ? linebegin : Init;
}

// what goes from the text along with a definition removed from it: if the definition had a line for itself the whole line does,
// instead of being left blank. the text ahead of Begin and past Limit is taken by other changes
source_span removedSpan(std::string_view const Text, source_span const &Definition, std::streamoff const Begin, std::streamoff const Limit)
{
	auto const size{static_cast<std::streamoff>(Text.size())};
	auto const at = [Text](std::streamoff const Location) { return Text[static_cast<std::size_t>(Location)]; };
	auto const linebegin{blanksBegin(Text, Definition.begin, Begin)};
	auto lineend{Definition.end};
	while (lineend < Limit && isBlank(at(lineend)))
	{
		++lineend;
	}
	auto endsline{lineend == size};
	if (lineend + 1 < Limit && at(lineend) == '\r' && at(lineend + 1) == '\n')
	{
		lineend += 2;
		endsline = true;
	}
	else if (lineend < Limit && at(lineend) == '\n')
	{
		lineend += 1;
		endsline = true;
	}
	return startsLine(Text, linebegin) && endsline ? source_span{linebegin, lineend} : Definition;
}

// takes out the line break the text ends with, if there's one
void dropNewline(std::string &Text)
{
	if (false == Text.ends_with('\n'))
	{
		return;
	}
	Text.pop_back();
	if (Text.ends_with('\r'))
	{
		Text.pop_back();
	}
}

// the definition of the node as it is now, without the line break at its end
std::string definitionText(basic_node const &Node)
{
	std::string text;
	Node.export_as_text(text);
	text.erase(text.find_last_not_of(" \t\r\n") + 1);
	return text;
}

// the definition of the node with its points given from the offset
std::string textAt(TTrack &Path, glm::dvec3 const &Offset)
{
	// a track made of what the editor keeps elsewhere has a text of its own
	if (Layers.path_writer)
	{
		if (auto own{Layers.path_writer(Path, Offset)})
		{
			own->erase(own->find_last_not_of(" \t\r\n") + 1);
			return std::move(*own);
		}
	}
	auto const paths{Path.m_paths};
	for (auto &path : Path.m_paths)
	{
		path.translate(-Offset);
	}
	auto text{definitionText(Path)};
	Path.m_paths = paths;
	if (Layers.path_written)
		Layers.path_written(Path, Offset, text);
	return text;
}

std::string textAt(road_node &Road, glm::dvec3 const &Offset)
{
	auto const definition{Road.definition()};
	auto local{definition};
	local.axis.points[segment_data::point::start] -= Offset;
	local.axis.points[segment_data::point::end] -= Offset;
	Road.define(local);
	auto text{definitionText(Road)};
	Road.define(definition);
	return text;
}

std::string textAt(sweep_node &Sweep, glm::dvec3 const &Offset)
{
	auto const definition{Sweep.definition()};
	auto local{definition};
	for (auto &piece : local.pieces)
	{
		piece.points[segment_data::point::start] -= Offset;
		piece.points[segment_data::point::end] -= Offset;
	}
	Sweep.define(local);
	auto text{definitionText(Sweep)};
	Sweep.define(definition);
	return text;
}

std::string textAt(junction_node &Junction, glm::dvec3 const &Offset)
{
	auto const definition{Junction.definition()};
	auto local{definition};
	local.centre -= Offset;
	for (auto &arm : local.arms)
	{
		arm.position -= Offset;
	}
	Junction.define(local);
	auto text{definitionText(Junction)};
	Junction.define(definition);
	return text;
}

std::string textAt(roadpoint_node &Point, glm::dvec3 const &Offset)
{
	auto const definition{Point.definition()};
	auto local{definition};
	local.position -= Offset;
	Point.define(local);
	auto text{definitionText(Point)};
	Point.define(definition);
	return text;
}

std::string textAt(TrackPoint &Point, glm::dvec3 const &Offset)
{
	auto const definition{Point.Definition()};
	auto local{definition};
	local.position -= Offset;
	Point.Define(local);
	auto text{definitionText(Point)};
	Point.Define(definition);
	return text;
}

std::string textAt(powerline_entry const &Line, glm::dvec3 const &Offset)
{
	return Line.TextAt(Offset);
}

// true if the node was removed in the editor
template <typename Node_>
bool removedInEditor(Node_ const &Node)
{
	return Node.m_editorremoved;
}

bool removedInEditor(powerline_entry const &Line)
{
	return Line.editorRemoved;
}

// true if the node is one the save writes. the lanes of the roads aren't saved, they're generated from the definition of the road
template <typename Node_>
bool isSaved(Node_ const &)
{
	return true;
}

bool isSaved(TTrack const &Path)
{
	return (Path.iCategoryFlag & 0x80) == 0 && Path.m_road == nullptr;
}

// what the save says of the files it wrote
std::string savedMessage(save_result const &Result)
{
	if (Result.files.empty())
	{
		return STR_C("No changes to save");
	}
	std::string files;
	for (auto const &file : Result.files)
	{
		files += file + (&file != &Result.files.back() ? ", " : "");
	}
	auto message{format(STR_C("Saved: %s"), files.c_str())};
	for (auto const &backup : Result.backups)
	{
		message += format(STR_C(". Backup before the ground was taken out: %s"), std::filesystem::path(backup).filename().string().c_str());
	}
	return message;
}

// and of the changed nodes it couldn't write, also in the log
std::string unwrittenMessage(std::vector<std::string> const &Unwritten)
{
	std::string names;
	for (std::size_t i = 0; i < std::min<std::size_t>(Unwritten.size(), 5); ++i)
	{
		names += (i > 0 ? ", " : "") + Unwritten[i];
	}
	if (Unwritten.size() > 5)
	{
		names += ", ...";
	}
	WriteLog(std::format("Scenery save: {} changed nodes not saved, their files are included with parameters or more than once: {}", Unwritten.size(), names), logtype::generic);
	return format(STR_C("Changed nodes left unsaved (their files are included with parameters or more than once): %zu, %s"), Unwritten.size(), names.c_str());
}

} // namespace

// changes to make in the text of a single scenery file
struct node_layers::file_patch
{
	struct edit
	{
		std::streamoff begin{0}; // replaced range of the original text. empty range inserts, negative location stands for the end of the text
		std::streamoff end{0};
		std::string text; // replacement
		std::size_t lead{0}; // size of the part of replacement preceding the definition it carries
		std::size_t length{0}; // size of that definition
		basic_node const *node{nullptr}; // node defined by the replacement
		layer_handle site{null_handle}; // layer included by the directive in the replacement
		instance_handle instance{0}; // include of a template made by the directive in the replacement
		layer_handle inlined{null_handle}; // layer whose content replaces the range
		SaveEditKind kind{SaveEditKind::node}; // what the change concerns, for save_result::edits
	};
	std::vector<edit> edits;

	// puts the changes in the order of the file, the ones without a place of their own at the place of the additions
	void arrange(std::streamoff const Addition)
	{
		for (auto &edit : edits)
		{
			if (edit.begin < 0)
			{
				edit.end = Addition;
				edit.begin = edit.end;
			}
		}
		std::ranges::stable_sort(edits, [](edit const &Left, edit const &Right) { return Left.begin < Right.begin; });
	}
	// true if one of the changes takes the place of the given part of the file
	bool replaces(source_span const &Span) const
	{
		return std::ranges::any_of(edits, [&Span](edit const &Edit) { return Edit.begin == Span.begin && Edit.end == Span.end; });
	}
	// true if the changes, in the order of the file, neither overlap nor reach past a file of the given size
	bool fits(std::streamoff const Size) const
	{
		std::streamoff cursor{0};
		for (auto const &edit : edits)
		{
			if (edit.begin < cursor || edit.end < edit.begin || edit.end > Size)
			{
				return false;
			}
			cursor = edit.end;
		}
		return true;
	}
	// what the change with the given index takes out of the text of the file, past the place the change before it ended at
	source_span replaced(std::size_t const Index, std::string_view const Text, std::streamoff const Cursor) const
	{
		auto const &edit{edits[Index]};
		source_span const span{edit.begin, edit.end};
		if (false == edit.text.empty() || edit.inlined != null_handle || span.end <= span.begin)
		{
			return span;
		}
		return removedSpan(Text, span, Cursor, Index + 1 < edits.size() ? edits[Index + 1].begin : static_cast<std::streamoff>(Text.size()));
	}
};

// text of a scenery file after the changes, with the new locations of what it defines
struct node_layers::composition
{
	struct node_place
	{
		basic_node const *node;
		source_span span;
		bool rewritten;
	};
	struct site_place
	{
		layer_handle layer;
		source_span span;
	};
	struct instance_place
	{
		instance_handle instance;
		source_span span;
	};
	std::string text;
	std::vector<node_place> nodes;
	std::vector<site_place> sites;
	std::vector<instance_place> instances;
	source_span init; // location of what performs the scenario initialization, see basic_layer::init
	EditTrail trail; // what of the text was carried over from the file and what was written, for save_result::edits

	// text of the original file, from Begin up to End, follows
	void copy(std::string_view const Base, std::streamoff const Begin, std::streamoff const End)
	{
		text.append(Base, static_cast<std::size_t>(Begin), static_cast<std::size_t>(End - Begin));
		trail.Copy(Begin, static_cast<std::size_t>(End - Begin));
	}
	// text written by the save follows
	void add(std::string_view const Text, SaveEditKind const Kind, basic_node const *Node = nullptr, instance_handle const Instance = 0)
	{
		text += Text;
		trail.Write(Text.size(), Kind, Node, Instance);
	}
	// a line break at the end, unless there's one already
	void newline(std::string_view const Eol)
	{
		auto const size{text.size()};
		ensure_newline(text, Eol);
		trail.Pad(text.size() - size);
	}
	// the whole text counts as written by the save, in place of specified range of the file it goes to
	void written(SaveEditKind const Kind, source_span const Replaced = {})
	{
		trail = {};
		trail.Write(text.size(), Kind, Replaced);
	}

	// what the change writes follows, in place of the given part of the file
	void replace(file_patch::edit const &Edit, source_span const &Replaced)
	{
		// the line break leading the replacement isn't needed if the text ahead happens to end with one
		auto const lead{(text.empty() || text.back() == '\n') ? std::size_t{0} : Edit.lead};
		auto const offset{static_cast<std::streamoff>(text.size() + lead)};
		source_span const span{offset, offset + static_cast<std::streamoff>(Edit.length)};
		if (Edit.node != nullptr)
		{
			nodes.emplace_back(Edit.node, span, true);
		}
		if (Edit.site != null_handle)
		{
			sites.emplace_back(Edit.site, span);
		}
		if (Edit.instance != 0)
		{
			instances.emplace_back(Edit.instance, span);
		}
		text.append(Edit.text, Edit.lead - lead, std::string::npos);
		trail.Write(Edit.text.size() - (Edit.lead - lead), Edit.kind, Replaced, Edit.node, Edit.instance);
	}
	// content of an included file follows, in place of its include directive
	void inlined(composition &Included, std::string_view const Base, source_span const &Directive, std::string_view const Eol)
	{
		if (auto const next{static_cast<std::size_t>(Directive.end)}; next < Base.size() && (Base[next] == '\r' || Base[next] == '\n'))
		{
			// the line break which followed the directive ends the included text now, a second one would leave a blank line
			dropNewline(Included.text);
		}
		else
		{
			ensure_newline(Included.text, Eol);
		}
		Included.written(SaveEditKind::include, Directive);
		append(Included);
	}
	// a line written by the save, on a line of its own, follows. returns: where the line is
	source_span addLine(std::string const &Line, std::string const &Eol, SaveEditKind const Kind, basic_node const *Node = nullptr, instance_handle const Instance = 0)
	{
		newline(Eol);
		auto const offset{static_cast<std::streamoff>(text.size())};
		add(Line + Eol, Kind, Node, Instance);
		return {offset, offset + static_cast<std::streamoff>(Line.size())};
	}
	void addLines(std::vector<std::string> const &Lines, std::string const &Eol, SaveEditKind const Kind)
	{
		for (auto const &line : Lines)
		{
			addLine(line, Eol, Kind);
		}
	}
	// what is added to the file follows; with the scenario initialization in the text it goes ahead of it
	void addition(composition &Added, std::string const &Eol)
	{
		if (Added.text.empty())
		{
			return;
		}
		if (false == init.valid())
		{
			newline(Eol);
			append(Added);
			return;
		}
		// the scenario initialization is meant to be followed by nothing but the vehicles, so the additions go ahead
		// of it. they take whole lines, with the initialization left at the start of a line the way it was
		Added.newline(Eol);
		if (auto const location{blanksBegin(text, init.begin, 0)}; startsLine(text, location))
		{
			insert(location, Added);
			return;
		}
		composition separated;
		separated.text = Eol;
		separated.trail.Pad(Eol.size());
		separated.append(Added);
		insert(init.begin, separated);
	}

	// adds another piece of text at the end
	void append(composition const &Other)
	{
		insert(static_cast<std::streamoff>(text.size()), Other);
	}
	// adds another piece of text at specified location
	void insert(std::streamoff const Location, composition const &Other)
	{
		auto const size{static_cast<std::streamoff>(Other.text.size())};
		auto const move = [=](source_span &Span) {
			if (Span.begin >= Location)
			{
				Span.begin += size;
				Span.end += size;
			}
		};
		for (auto &place : nodes)
		{
			move(place.span);
		}
		for (auto &place : sites)
		{
			move(place.span);
		}
		for (auto &place : instances)
		{
			move(place.span);
		}
		if (init.valid())
		{
			move(init);
		}
		else if (Other.init.valid())
		{
			init = {Other.init.begin + Location, Other.init.end + Location};
		}
		text.insert(static_cast<std::size_t>(Location), Other.text);
		trail.Insert(static_cast<std::size_t>(Location), Other.trail);
		for (auto place : Other.nodes)
		{
			place.span.begin += Location;
			place.span.end += Location;
			nodes.emplace_back(place);
		}
		for (auto place : Other.sites)
		{
			place.span.begin += Location;
			place.span.end += Location;
			sites.emplace_back(place);
		}
		for (auto place : Other.instances)
		{
			place.span.begin += Location;
			place.span.end += Location;
			instances.emplace_back(place);
		}
	}
};

// the save of a scenery: its stages, and what they work out for each other
struct node_layers::save_state
{
	// locations in the original text past which everything is shifted by given amount
	using shift_list = std::vector<std::pair<std::streamoff, std::streamoff>>;
	using layer_lines = std::map<layer_handle, std::vector<std::string>>;

	// additional statements to write, see node_layers::save()
	struct Statements
	{
		std::vector<std::string> const &root;
		std::vector<std::string> const &trailing;
		layer_lines const &layers;
	};
	// the stages, in their order
	class NodeChanges;
	class LineChanges;
	class LayerChanges;
	class TextWriter;
	class FileWriter;
	class Bookkeeping;

	// what is added to the files besides the new definitions, by target layer
	struct Additions
	{
		layer_lines marks; // new comment lines with the data of the editor
		layer_lines blocks; // new node definitions written as a whole
		std::map<layer_handle, std::vector<instance_handle>> includes; // directives made in the editor
	};
	// layer changes
	struct LayerMoves
	{
		std::map<layer_handle, std::vector<layer_handle>> appended; // merged layers placed at the end of their target
		std::set<layer_handle> absorbed; // merged layers which cease to exist as files
		std::set<layer_handle> detached; // layers whose include directives are replaced
	};

	explicit save_state(node_layers &Owner) : layers{Owner} {}

	node_layers &layers;
	std::map<layer_handle, std::string> content; // original text of the files
	std::map<layer_handle, file_patch> patches;
	std::map<layer_handle, std::vector<basic_node const *>> nodes; // unchanged nodes defined in each file
	std::map<layer_handle, std::vector<layer_handle>> includes; // unchanged include directives in each file, by included layer
	std::map<layer_handle, std::vector<instance_handle>> instances; // unchanged includes of templates in each file
	std::string eol{"\r\n"};
	std::string error;

	// changed and deleted nodes
	std::set<basic_node const *> rewritten;
	std::set<basic_node const *> relocated; // models written anew with their group, or out of it
	std::map<layer_handle, std::vector<std::pair<basic_node const *, std::string>>> created; // new definitions, by target layer
	std::vector<std::string> unwritten; // changes which can't be written, as their definition stands for more than one node
	std::vector<basic_node *> saved; // nodes which have their changes in the files after the save
	std::vector<basic_node const *> dropped; // nodes which are gone from the files after the save

	Additions additions;
	LayerMoves moves;

	std::vector<layer_handle> outputs; // files to write
	std::vector<layer_handle> composed; // and the ones whose text ends up in them
	std::map<layer_handle, composition> texts; // new texts of the files to write

	// works out the new texts of the files. returns: false, with the error, if the scenery can't be saved
	bool prepare(Statements const &Lines, node_blocks const *Blocks);
	// loads text of specified layer file, if it wasn't loaded yet
	bool load(layer_handle const Layer)
	{
		if (layers.layer(Layer).created || content.contains(Layer))
		{
			return true;
		}
		std::string text;
		if (false == (layers.Stored(Layer) ? loadStored(Layer, text) : loadFile(Layer, text)))
		{
			return false;
		}
		content.try_emplace(Layer, std::move(text));
		return true;
	}
	// a layer is saved if it's still a part of the scenery, as a file of its own
	bool isOutput(layer_handle const Layer) const
	{
		return layers.listed(Layer) && false == layers.layer(Layer).removed && false == layers.layer(Layer).binary;
	}
	// text of the definition with the given origin. NOTE: the layer file has to be loaded. returns: false if the file doesn't hold it
	bool definition(basic_node const &Node, node_source const &Source, std::string &Text)
	{
		auto const &file{content[Source.layer]};
		if (Source.span.end > static_cast<std::streamoff>(file.size()))
		{
			error = "definition of \"" + Node.name() + "\" is out of bounds of file \"" + layers.layer(Source.layer).name + "\"";
			return false;
		}
		Text = file.substr(static_cast<std::size_t>(Source.span.begin), static_cast<std::size_t>(Source.span.end - Source.span.begin));
		return true;
	}
	// replaces the given part of the layer file
	void pushEdit(layer_handle const Layer, source_span const &Span, std::string Text, basic_node const *Node, SaveEditKind const Kind = SaveEditKind::node)
	{
		file_patch::edit edit;
		edit.begin = Span.begin;
		edit.end = Span.end;
		edit.length = Text.size();
		edit.text = std::move(Text);
		edit.node = Node;
		edit.kind = Kind;
		patches[Layer].edits.emplace_back(std::move(edit));
	}
	// adds to the new text of the file what the changes didn't touch in it, which only moves along with the text around it
	void carryOver(layer_handle const Layer, shift_list const &Shifts, composition &Output) const
	{
		if (auto const lookup{nodes.find(Layer)}; lookup != nodes.end())
		{
			for (auto const *node : lookup->second)
			{
				Output.nodes.emplace_back(node, shifted(layers.m_sources.at(node).span, Shifts), false);
			}
		}
		if (auto const lookup{includes.find(Layer)}; lookup != includes.end())
		{
			for (auto const included : lookup->second)
			{
				Output.sites.emplace_back(included, shifted(layers.layer(included).sites.front().span, Shifts));
			}
		}
		if (auto const lookup{instances.find(Layer)}; lookup != instances.end())
		{
			for (auto const included : lookup->second)
			{
				Output.instances.emplace_back(included, shifted(layers.instance(included).span, Shifts));
			}
		}
	}
	static source_span shifted(source_span Span, shift_list const &Shifts)
	{
		auto const lookup{std::ranges::upper_bound(Shifts, Span.begin, {}, &std::pair<std::streamoff, std::streamoff>::first)};
		auto const offset{lookup == std::begin(Shifts) ? 0 : std::prev(lookup)->second};
		Span.begin += offset;
		Span.end += offset;
		return Span;
	}

  private:
	bool loadStored(layer_handle const Layer, std::string &Text)
	{
		// the packages which hold it are written only by the editor while it holds them
		if (false == layers.Read(Layer, Text))
		{
			error = "can't read file \"" + layers.layer(Layer).name + "\"";
			return false;
		}
		return true;
	}
	bool loadFile(layer_handle const Layer, std::string &Text)
	{
		auto const &source{layers.layer(Layer)};
		std::error_code failure;
		auto const filepath{std::filesystem::path(layers.path(Layer))};
		auto const filesize{std::filesystem::file_size(filepath, failure)};
		auto const filetime{failure ? std::filesystem::file_time_type{} : std::filesystem::last_write_time(filepath, failure)};
		if (failure || false == read_file(layers.path(Layer), Text))
		{
			error = "can't read file \"" + source.name + "\"";
			return false;
		}
		if (filesize != source.filesize || filetime != source.filetime || Text.size() != filesize)
		{
			// locations of the definitions are no longer valid
			error = "file \"" + source.name + "\" was changed outside of the editor since the scenery was loaded";
			return false;
		}
		return true;
	}
};

// produces text of specified file with the changes applied
bool node_layers::compose(save_state &State, layer_handle const Layer, composition &Output, int const Depth) const
{
	if (Depth > 32)
	{
		State.error = "layers include each other in a loop";
		return false;
	}
	static std::string const empty;
	auto const contentlookup{State.content.find(Layer)};
	auto const &base{contentlookup != State.content.end() ? contentlookup->second : empty};
	auto const basesize{static_cast<std::streamoff>(base.size())};
	auto const eol{detect_eol(base, State.eol)};

	file_patch patch;
	if (auto const lookup{State.patches.find(Layer)}; lookup != State.patches.end())
	{
		patch = lookup->second;
	}
	// what's added to the file goes ahead of the scenario initialization, if the file takes a part in it
	auto const &init{layer(Layer).init};
	auto const hasinit{init.valid() && init.end <= basesize};
	patch.arrange(hasinit ? placeAhead(base, init.begin) : basesize);
	if (false == patch.fits(basesize))
	{
		State.error = "conflicting changes in file \"" + layer(Layer).name + "\"";
		return false;
	}

	save_state::shift_list shifts;
	std::streamoff cursor{0};
	for (std::size_t idx = 0; idx < patch.edits.size(); ++idx)
	{
		auto const &edit{patch.edits[idx]};
		auto const span{patch.replaced(idx, base, cursor)};
		Output.copy(base, cursor, span.begin);
		if (edit.inlined != null_handle)
		{
			composition included;
			if (false == compose(State, edit.inlined, included, Depth + 1))
			{
				return false;
			}
			Output.inlined(included, base, span, eol);
		}
		else
		{
			Output.replace(edit, span);
		}
		cursor = span.end;
		shifts.emplace_back(span.end, static_cast<std::streamoff>(Output.text.size()) - span.end);
	}
	Output.copy(base, cursor, basesize);
	State.carryOver(Layer, shifts, Output);
	// NOTE: with the file holding the initialization inlined, its own mark was carried over along with its text. the directive
	// standing for the initialization can be replaced or removed too
	if (hasinit && false == patch.replaces(init) && false == Output.init.valid())
	{
		Output.init = save_state::shifted(init, shifts);
	}
	return true;
}

// the first stage of the save: the definitions of the nodes changed, removed and made in the editor
class node_layers::save_state::NodeChanges
{
  public:
	explicit NodeChanges(save_state &State) : state{State}, layers{State.layers} {}

	// returns: false, with the error in the state, if the scenery can't be saved
	bool collect()
	{
		// NOTE: the order matters, it's the one the new definitions of a file are written in
		return placements() && looseModels() && groups() && movedWithTracks() && wholeNodes(simulation::Paths.sequence()) && wholeNodes(simulation::Roads.sequence()) &&
		       wholeNodes(simulation::Sweeps.sequence()) && wholeNodes(simulation::Junctions.sequence()) && wholeNodes(simulation::Roadpoints.sequence()) &&
		       wholeNodes(simulation::TrackPoints.sequence()) && wholeNodes(PowerlineEntries());
	}

  private:
	using definition_list = std::vector<std::pair<basic_node const *, std::string>>;

	// what of a node differs from its definition
	struct Difference
	{
		bool moved{false};
		bool rotated{false};
		bool scaled{false};
		bool renamed{false};
		std::string track; // of a memory cell assigned to a track

		bool any() const { return moved || rotated || scaled || renamed || false == track.empty(); }
	};

	static glm::vec3 anglesOf(TAnimModel const *Model) { return Model != nullptr ? Model->Angles() : glm::vec3{0.f}; }
	static glm::vec3 scaleOf(TAnimModel const *Model) { return Model != nullptr ? Model->Scale() : glm::vec3{1.f}; }

	// models and memory cells placed elsewhere than their definitions say, and new models
	bool placements()
	{
		return std::ranges::all_of(simulation::Instances.sequence(), [this](TAnimModel const *Model) { return Model == nullptr || placement(*Model, Model); }) &&
		       std::ranges::all_of(simulation::Memory.sequence(), [this](TMemCell const *Cell) { return Cell == nullptr || placement(*Cell, nullptr); });
	}
	bool placement(basic_node const &Node, TAnimModel const *Model)
	{
		auto const nodelayer{layers.resolve(Node.layer())};
		if (false == state.isOutput(nodelayer))
		{
			return true;
		}
		if (Model != nullptr && Groups.relocating(&Node))
		{
			// written anew along with its group, below
			return true;
		}
		if (auto const lookup{layers.m_sources.find(&Node)}; lookup != layers.m_sources.end())
		{
			return rewritePlacement(Node, Model, lookup->second);
		}
		if (Model == nullptr || Node.from_template())
		{
			return true;
		}
		// created in the editor. the definition is added to the layer file, with the placement in effect at the place it goes to
		std::string text;
		if (false == newDefinition(*Model, nodelayer, text))
		{
			return false;
		}
		state.created[nodelayer].emplace_back(&Node, std::move(text));
		return true;
	}
	Difference difference(basic_node const &Node, TAnimModel const *Model, node_source const &Source) const
	{
		Difference result;
		result.moved = glm::distance(Node.location(), Source.location) > 1e-4;
		result.rotated = false == glm::all(glm::epsilonEqual(anglesOf(Model), Source.angles, 1e-3f));
		result.scaled = false == glm::all(glm::epsilonEqual(scaleOf(Model), Source.scale, 1e-4f));
		result.renamed = Model != nullptr && layers.m_renamed.contains(&Node);
		return result;
	}
	// defined in a scenery file. rewrites the placement in its definition if it's no longer the one it was loaded with
	bool rewritePlacement(basic_node const &Node, TAnimModel const *Model, node_source const &Source)
	{
		auto const changes{difference(Node, Model, Source)};
		auto const track{Model == nullptr ? trackOf(static_cast<TMemCell const &>(Node)) : std::string{}};
		if (false == changes.any() && (track.empty() || false == Node.dirty()))
		{
			return true;
		}
		if (false == layers.writable(Source.layer))
		{
			// one definition stands for more than one node. the editor doesn't let these be picked, but they follow their track
			leftUnwritten(Node);
			return true;
		}
		std::string original;
		if (false == state.load(Source.layer) || false == state.definition(Node, Source, original))
		{
			return false;
		}
		auto text{original};
		std::optional<glm::dvec3> location; // of a memory cell which was moved
		if (Model == nullptr && changes.moved)
		{
			location = Source.context.to_local(Node.location());
		}
		std::string failure;
		if (auto const patched{Model != nullptr ? patch_model(text, placementOf(*Model, Source, changes), failure) : patch_memcell(text, location, track, failure)}; false == patched)
		{
			return badDefinition(Node, Source, failure);
		}
		if (text != original)
		{
			state.pushEdit(Source.layer, Source.span, std::move(text), &Node);
			state.rewritten.emplace(&Node);
		}
		return true;
	}
	static std::string trackOf(TMemCell const &Cell) { return Cell.Track != nullptr ? Cell.Track->name() : std::string{}; }
	static model_placement placementOf(TAnimModel const &Model, node_source const &Source, Difference const &Changes)
	{
		model_placement placement;
		placement.rotation = Source.context.rotation;
		if (Changes.moved)
		{
			placement.location = Source.context.to_local(Model.location());
		}
		if (Changes.rotated)
		{
			placement.angles = Model.Angles();
		}
		if (Changes.scaled)
		{
			placement.scale = Model.Scale() / Source.context.scale;
		}
		if (Changes.renamed)
		{
			placement.name = (Model.name().empty() ? "none" : Model.name());
		}
		return placement;
	}
	bool badDefinition(basic_node const &Node, node_source const &Source, std::string const &Error)
	{
		state.error = Error + " of \"" + Node.name() + "\" in file \"" + layers.layer(Source.layer).name + "\"";
		return false;
	}
	// the definition of the model for the place the file of the given layer receives additions at
	bool newDefinition(TAnimModel const &Model, layer_handle const Target, std::string &Text)
	{
		Text = definitionText(Model);
		auto const &context{layers.layer(Target).context_insert()};
		if (context.matches(layer_context()))
		{
			return true;
		}
		model_placement placement;
		placement.rotation = context.rotation;
		placement.location = context.to_local(Model.location());
		placement.angles = Model.Angles();
		placement.scale = Model.Scale() / context.scale;
		if (std::string failure; false == patch_model(Text, placement, failure))
		{
			state.error = failure + " of \"" + Model.name() + "\"";
			return false;
		}
		return true;
	}

	// models grouped or ungrouped in the editor: their definitions are taken out of where they are and written anew, a group
	// as one block between group and endgroup in the layer of its first model, a model of a dissolved group on its own
	bool looseModels()
	{
		return std::ranges::all_of(Groups.loose(), [this](basic_node const *Node) {
			auto const target{layers.resolve(Node->layer())};
			auto const *model{groupedModel(Node)};
			return model == nullptr || false == state.isOutput(target) || relocate(*model, target, state.created[target]);
		});
	}
	bool groups()
	{
		return std::ranges::all_of(Groups.rewritten(), [this](auto const Group) { return group(Groups.group(Group).nodes); });
	}
	template <typename Nodes_>
	bool group(Nodes_ const &Nodes)
	{
		if (Nodes.empty() || false == state.isOutput(layers.resolve(Nodes.front()->layer())))
		{
			return true;
		}
		auto const target{layers.resolve(Nodes.front()->layer())};
		auto &output{state.created[target]};
		// NOTE: lines with no node are written as they are, without a place in the bookkeeping
		output.emplace_back(nullptr, "group");
		for (auto const *node : Nodes)
		{
			if (auto const *model{groupedModel(node)}; model != nullptr && false == relocate(*model, target, output))
			{
				return false;
			}
		}
		output.emplace_back(nullptr, "endgroup");
		return true;
	}
	// the node as a model which can go with a group, if it's one
	static TAnimModel const *groupedModel(basic_node const *Node)
	{
		auto const *model{dynamic_cast<TAnimModel const *>(Node)};
		return model != nullptr && false == model->from_template() ? model : nullptr;
	}
	bool relocate(TAnimModel const &Model, layer_handle const Target, definition_list &Output)
	{
		if (auto const lookup{layers.m_sources.find(&Model)}; lookup != layers.m_sources.end())
		{
			auto const &source{lookup->second};
			if (false == layers.writable(source.layer))
			{
				// one definition stands for more than one node, it stays where it is
				leftUnwritten(Model);
				return true;
			}
			if (false == state.load(source.layer))
			{
				return false;
			}
			state.pushEdit(source.layer, source.span, {}, nullptr);
			state.rewritten.emplace(&Model);
		}
		std::string text;
		if (false == newDefinition(Model, Target, text))
		{
			return false;
		}
		Output.emplace_back(&Model, std::move(text));
		state.relocated.emplace(&Model);
		return true;
	}

	// traction and event launchers are rewritten when the editor moved them along with the track they belong to
	bool movedWithTracks()
	{
		auto const traction = [this](TTraction *Traction) {
			return Traction == nullptr ||
			       patch(*Traction, [Traction](std::string &Text, node_source const &Source, std::string &Error) { return patch_traction(Text, *Traction, Source.context.offset, Error); });
		};
		auto const launcher = [this](TEventLauncher *Launcher) {
			return Launcher == nullptr ||
			       patch(*Launcher, [Launcher](std::string &Text, node_source const &Source, std::string &Error) { return patch_launcher(Text, Source.context.to_local(Launcher->location()), Error); });
		};
		return std::ranges::all_of(simulation::Traction.sequence(), traction) && std::ranges::all_of(simulation::Events.launchers(), launcher);
	}
	template <typename Patch_>
	bool patch(basic_node &Node, Patch_ const &Patch)
	{
		auto const lookup{layers.m_sources.find(&Node)};
		if (lookup == layers.m_sources.end() || false == Node.dirty())
		{
			return true;
		}
		auto const &source{lookup->second};
		if (false == state.isOutput(layers.resolve(source.layer)))
		{
			return true;
		}
		if (false == layers.writable(source.layer))
		{
			leftUnwritten(Node);
			return true;
		}
		std::string text;
		if (false == state.load(source.layer) || false == state.definition(Node, source, text))
		{
			return false;
		}
		if (std::string failure; false == Patch(text, source, failure))
		{
			return badDefinition(Node, source, failure);
		}
		state.pushEdit(source.layer, source.span, std::move(text), &Node);
		state.rewritten.emplace(&Node);
		state.saved.push_back(&Node);
		return true;
	}

	// tracks, roads, models laid along curves, road junctions, level crossings and traffic points of the roads, points of the
	// train protection on the tracks, conductors of the power lines and their poles: the definition is written anew whole
	template <typename Nodes_>
	bool wholeNodes(Nodes_ const &Nodes)
	{
		return std::ranges::all_of(Nodes, [this](auto *Node) { return Node == nullptr || false == isSaved(*Node) || Node->from_template() || wholeNode(*Node); });
	}
	template <typename Node_>
	bool wholeNode(Node_ &Node)
	{
		auto const nodelayer{layers.resolve(Node.layer())};
		if (false == state.isOutput(nodelayer))
		{
			return true;
		}
		auto const lookup{layers.m_sources.find(&Node)};
		if (lookup == layers.m_sources.end())
		{
			if (false == removedInEditor(Node) && Node.dirty())
			{
				newWholeNode(Node, nodelayer);
			}
			return true;
		}
		auto const &source{lookup->second};
		if (false == removedInEditor(Node) && false == Node.dirty())
		{
			return true;
		}
		if (false == layers.writable(source.layer))
		{
			leftUnwritten(Node);
			return true;
		}
		if (false == state.load(source.layer))
		{
			return false;
		}
		if (removedInEditor(Node))
		{
			state.pushEdit(source.layer, source.span, {}, nullptr);
			state.dropped.push_back(&Node);
		}
		else
		{
			state.pushEdit(source.layer, source.span, textAt(Node, source.context.offset), &Node);
			state.saved.push_back(&Node);
		}
		state.rewritten.emplace(&Node);
		return true;
	}
	template <typename Node_>
	void newWholeNode(Node_ &Node, layer_handle const Layer)
	{
		auto target{Layer};
		if constexpr (std::is_same_v<Node_, TTrack>)
		{
			// a file included more than once would get a copy of the new path at every inclusion
			target = layers.writable(Layer) ? Layer : rootLayer;
		}
		state.created[target].emplace_back(&Node, textAt(Node, layers.layer(target).context_insert().offset));
		state.saved.push_back(&Node);
	}
	// the user is told of the change which can't be written
	void leftUnwritten(basic_node const &Node)
	{
		state.unwritten.push_back(Node.name().empty() ? std::string{STR_C("(no name)")} : Node.name());
	}

	save_state &state;
	node_layers &layers;
};

// the second stage: what else changes in the files line by line
class node_layers::save_state::LineChanges
{
  public:
	explicit LineChanges(save_state &State) : state{State}, layers{State.layers} {}

	bool collect(node_blocks const *Blocks)
	{
		erased();
		marks();
		movedMarks();
		return (Blocks == nullptr || blocks(*Blocks)) && templates();
	}

  private:
	// definitions of nodes and shapes deleted in the editor
	void erased()
	{
		std::set<std::pair<layer_handle, std::streamoff>> erasedshapes;
		for (auto const &shape : layers.m_shapes)
		{
			if (shape.erased)
			{
				erasedshapes.emplace(shape.layer, shape.span.begin);
			}
		}
		for (auto const &[erasedlayer, span] : layers.m_erased)
		{
			state.pushEdit(erasedlayer, span, {}, nullptr, erasedshapes.contains({erasedlayer, span.begin}) ? SaveEditKind::shape : SaveEditKind::node);
		}
	}

	// editor data in the comment lines: the old lines go, the new ones are added to the file like new definitions
	void marks()
	{
		for (auto const &[place, lines] : layers.m_marking)
		{
			auto const &[markedlayer, mark]{place};
			eraseMarks(markedlayer, mark);
			auto const target{layers.resolve(markedlayer)};
			if (lines.empty() || false == state.isOutput(target))
			{
				continue;
			}
			for (auto const &text : lines)
			{
				state.additions.marks[target].push_back(mark + ' ' + text);
			}
		}
	}
	void eraseMarks(layer_handle const Layer, std::string_view const Mark)
	{
		auto const lookup{layers.m_marked.find(Layer)};
		if (lookup == layers.m_marked.end())
		{
			return;
		}
		for (auto const &line : lookup->second)
		{
			if (line.mark == Mark)
			{
				state.pushEdit(Layer, line.span, {}, nullptr, SaveEditKind::mark);
			}
		}
	}
	// the lines read from the letters the marks had before go to the mark they have now, also those the editor didn't change
	void movedMarks()
	{
		for (auto const &[markedlayer, lines] : layers.m_marked)
		{
			auto const target{layers.resolve(markedlayer)};
			if (layers.layer(markedlayer).dead || false == state.isOutput(target) || false == layers.writable(markedlayer))
			{
				continue;
			}
			for (auto const &line : lines)
			{
				if (line.moved && false == layers.m_marking.contains({markedlayer, line.mark}))
				{
					state.pushEdit(markedlayer, line.span, {}, nullptr, SaveEditKind::mark);
					state.additions.marks[target].push_back(line.mark + ' ' + line.text);
				}
			}
		}
	}

	// node definitions written anew as a whole: the old ones go, the new ones are added to the file like new definitions
	bool blocks(node_blocks const &Blocks)
	{
		for (auto const &[blocklayer, lines] : Blocks.lines)
		{
			auto const target{layers.resolve(blocklayer)};
			if (false == state.isOutput(target))
			{
				continue;
			}
			if (false == state.load(target))
			{
				return false;
			}
			for (auto const &span : node_definitions(state.content[target], Blocks.kinds))
			{
				state.pushEdit(target, span, {}, nullptr);
			}
			auto &text{state.additions.blocks[target]};
			text.insert(text.end(), lines.begin(), lines.end());
		}
		return true;
	}

	// includes of templates
	bool templates()
	{
		for (std::size_t idx = 0; idx < layers.m_instances.size(); ++idx)
		{
			auto const &included{layers.m_instances[idx]};
			auto const handle{static_cast<instance_handle>(idx + 1)};
			if (included.dead)
			{
				continue;
			}
			if (included.span.valid())
			{
				templateChanged(included, handle);
			}
			else if (false == templatePlaced(included, handle))
			{
				return false;
			}
		}
		return true;
	}
	void templateChanged(include_instance const &Included, instance_handle const Handle)
	{
		if (Included.removed)
		{
			state.pushEdit(Included.layer, Included.span, {}, nullptr, SaveEditKind::include);
		}
		else if (false == Included.directive.empty())
		{
			// changed in the editor, the new directive takes the place of the one in the file
			state.pushEdit(Included.layer, Included.span, Included.directive, nullptr, SaveEditKind::include);
			state.patches[Included.layer].edits.back().instance = Handle;
		}
	}
	bool templatePlaced(include_instance const &Included, instance_handle const Handle)
	{
		auto const target{layers.resolve(Included.layer)};
		if (Included.removed || Included.directive.empty() || false == state.isOutput(target))
		{
			return true;
		}
		if (false == Included.context.matches(layers.layer(target).context_insert()))
		{
			// shouldn't happen, merge of layers is refused when it'd lead to this
			state.error = format(STR_C("include \"%s\" was placed for different origin, rotation or scale than its layer file receives it with"), Included.file->c_str());
			return false;
		}
		state.additions.includes[target].emplace_back(Handle);
		return true;
	}

	save_state &state;
	node_layers &layers;
};

// the third stage: the include directives of the layers merged, removed and made in the editor
class node_layers::save_state::LayerChanges
{
  public:
	explicit LayerChanges(save_state &State) : state{State}, layers{State.layers} {}

	bool collect()
	{
		for (std::size_t idx = 0; idx < layers.m_layers.size(); ++idx)
		{
			auto const candidate{static_cast<layer_handle>(idx + 1)};
			auto const &source{layers.layer(candidate)};
			if (source.dead)
			{
				continue;
			}
			if (source.merged != null_handle)
			{
				merged(candidate, source);
			}
			else if (source.removed)
			{
				if (hasSite(source))
				{
					takeOut(candidate, source, null_handle);
				}
			}
			else if (source.created && false == created(candidate, source))
			{
				return false;
			}
		}
		return true;
	}

  private:
	// true if the layer is included by a directive the save can take out
	static bool hasSite(basic_layer const &Layer)
	{
		return false == Layer.created && Layer.sites.size() == 1 && false == Layer.sites.front().fixed && Layer.sites.front().span.valid();
	}
	// takes out the include directive of the layer, optionally puts the text of given layer in its place
	void takeOut(layer_handle const Layer, basic_layer const &Source, layer_handle const Inlined)
	{
		auto const &site{Source.sites.front()};
		state.pushEdit(site.parent, site.span, {}, nullptr, SaveEditKind::include);
		state.patches[site.parent].edits.back().inlined = Inlined;
		state.moves.detached.emplace(Layer);
	}
	void merged(layer_handle const Layer, basic_layer const &Source)
	{
		auto const target{layers.resolve(Layer)};
		auto const inlined{hasSite(Source) && layers.resolve(Source.sites.front().parent) == target};
		state.moves.absorbed.emplace(Layer);
		if (false == inlined)
		{
			state.moves.appended[target].emplace_back(Layer);
		}
		if (hasSite(Source))
		{
			takeOut(Layer, Source, inlined ? Layer : null_handle);
		}
	}
	// include directive for the new file, on a line of its own
	bool created(layer_handle const Layer, basic_layer const &Source)
	{
		auto const parent{Source.parent};
		auto const directive{"include " + Source.name + " end"};
		file_patch::edit edit;
		edit.site = Layer;
		edit.kind = SaveEditKind::include;
		edit.length = directive.size();
		if (auto const *anchor{anchorSite(Source)}; anchor != nullptr)
		{
			edit.end = anchor->span.end;
			edit.begin = edit.end;
			edit.text = state.eol + directive;
			edit.lead = state.eol.size();
		}
		else
		{
			// NOTE: negative location stands for the place the file receives additions at
			edit.end = -1;
			edit.begin = edit.end;
			if (false == layers.layer(parent).created)
			{
				if (false == state.load(parent))
				{
					return false;
				}
				// dropped by compose() if the text ahead ends with a line break already
				edit.text = state.eol;
				edit.lead = state.eol.size();
			}
			edit.text += directive + state.eol;
		}
		state.patches[parent].edits.emplace_back(std::move(edit));
		return true;
	}
	// the directive the one of the new layer goes after, if there's one in the same file
	include_site const *anchorSite(basic_layer const &Source) const
	{
		if (false == layers.valid(Source.anchor))
		{
			return nullptr;
		}
		auto const &sites{layers.layer(Source.anchor).sites};
		return sites.size() == 1 && sites.front().parent == Source.parent && sites.front().span.valid() ? &sites.front() : nullptr;
	}

	save_state &state;
	node_layers &layers;
};

// the fourth stage: the new texts of the files
class node_layers::save_state::TextWriter
{
  public:
	TextWriter(save_state &State, Statements const &Lines) : state{State}, layers{State.layers}, statements{Lines} {}

	bool compose()
	{
		listOutputs();
		if (false == std::ranges::all_of(state.composed, [this](layer_handle const Layer) { return state.load(Layer); }))
		{
			return false;
		}
		listUnchanged();
		return std::ranges::all_of(state.outputs, [this](layer_handle const Layer) { return composeFile(Layer, state.texts[Layer]); });
	}

  private:
	void listOutputs()
	{
		for (std::size_t idx = 0; idx < layers.m_layers.size(); ++idx)
		{
			auto const candidate{static_cast<layer_handle>(idx + 1)};
			if (state.isOutput(candidate) && isChanged(candidate))
			{
				state.outputs.emplace_back(candidate);
			}
		}
		// text of the merged layers travels with the file they end up in, but changes made to it are still theirs
		state.composed = state.outputs;
		state.composed.insert(std::end(state.composed), std::begin(state.moves.absorbed), std::end(state.moves.absorbed));
	}
	bool isChanged(layer_handle const Layer) const
	{
		return layers.layer(Layer).created || state.patches.contains(Layer) || state.moves.appended.contains(Layer) || hasAdditions(Layer);
	}
	bool hasAdditions(layer_handle const Layer) const
	{
		return state.created.contains(Layer) || state.additions.includes.contains(Layer) || state.additions.marks.contains(Layer) || state.additions.blocks.contains(Layer) || statements.layers.contains(Layer) ||
		       (Layer == rootLayer && (false == statements.root.empty() || false == statements.trailing.empty()));
	}
	// what is defined in these files and isn't rewritten moves along with the text
	void listUnchanged()
	{
		for (auto const &[node, source] : layers.m_sources)
		{
			if (state.content.contains(source.layer) && false == state.rewritten.contains(node))
			{
				state.nodes[source.layer].emplace_back(node);
			}
		}
		for (std::size_t idx = 0; idx < layers.m_layers.size(); ++idx)
		{
			auto const candidate{static_cast<layer_handle>(idx + 1)};
			auto const &included{layers.layer(candidate)};
			if (included.dead || included.created || state.moves.detached.contains(candidate) || included.sites.size() != 1 || included.sites.front().fixed || false == included.sites.front().span.valid())
			{
				continue;
			}
			state.includes[included.sites.front().parent].emplace_back(candidate);
		}
		for (std::size_t idx = 0; idx < layers.m_instances.size(); ++idx)
		{
			auto const &included{layers.m_instances[idx]};
			if (false == included.dead && false == included.removed && included.directive.empty() && included.span.valid() && state.content.contains(included.layer))
			{
				state.instances[included.layer].emplace_back(static_cast<instance_handle>(idx + 1));
			}
		}
	}

	bool composeFile(layer_handle const Output, composition &Text)
	{
		auto const &source{layers.layer(Output)};
		auto const lookup{state.content.find(Output)};
		auto const lineend{detect_eol(lookup != state.content.end() ? lookup->second : std::string{}, state.eol)};
		if (source.created)
		{
			// NOTE: the parser treats an empty file as a missing one
			Text.add((source.header.empty() ? std::string{"// scenery layer created in the editor"} : source.header) + lineend, SaveEditKind::addition);
		}
		composition body;
		if (false == layers.compose(state, Output, body, 0))
		{
			return false;
		}
		Text.append(body);
		composition added;
		if (false == addMerged(Output, lineend, added))
		{
			return false;
		}
		addDefinitions(Output, lineend, added);
		addTexts(Output, lineend, added);
		if (Output == rootLayer && false == statements.trailing.empty())
		{
			composition trailing;
			for (auto const &statement : statements.trailing)
			{
				trailing.add(statement + lineend, SaveEditKind::addition);
			}
			Text.newline(lineend);
			Text.append(trailing);
		}
		Text.addition(added, lineend);
		return true;
	}
	// what the editor adds to the file: the layers merged with it,
	bool addMerged(layer_handle const Output, std::string const &Eol, composition &Added)
	{
		auto const lookup{state.moves.appended.find(Output)};
		if (lookup == state.moves.appended.end())
		{
			return true;
		}
		for (auto const merged : lookup->second)
		{
			composition mergedtext;
			if (false == layers.compose(state, merged, mergedtext, 0))
			{
				return false;
			}
			Added.newline(Eol);
			mergedtext.written(SaveEditKind::include);
			Added.append(mergedtext);
		}
		return true;
	}
	// the new definitions and the includes of templates,
	void addDefinitions(layer_handle const Output, std::string const &Eol, composition &Added) const
	{
		if (auto const lookup{state.created.find(Output)}; lookup != state.created.end())
		{
			for (auto const &[node, text] : lookup->second)
			{
				auto const span{Added.addLine(text, Eol, SaveEditKind::node, node)};
				if (node != nullptr)
				{
					Added.nodes.emplace_back(node, span, true);
				}
			}
		}
		if (auto const lookup{state.additions.includes.find(Output)}; lookup != state.additions.includes.end())
		{
			for (auto const included : lookup->second)
			{
				Added.instances.emplace_back(included, Added.addLine(layers.instance(included).directive, Eol, SaveEditKind::include, nullptr, included));
			}
		}
	}
	// and the lines given to the save
	void addTexts(layer_handle const Output, std::string const &Eol, composition &Added) const
	{
		if (auto const lookup{state.additions.marks.find(Output)}; lookup != state.additions.marks.end())
		{
			Added.addLines(lookup->second, Eol, SaveEditKind::mark);
		}
		if (Output == rootLayer)
		{
			Added.addLines(statements.root, Eol, SaveEditKind::addition);
		}
		if (auto const lookup{statements.layers.find(Output)}; lookup != statements.layers.end())
		{
			Added.addLines(lookup->second, Eol, SaveEditKind::addition);
		}
		if (auto const lookup{state.additions.blocks.find(Output)}; lookup != state.additions.blocks.end())
		{
			Added.addLines(lookup->second, Eol, SaveEditKind::node);
		}
	}

	save_state &state;
	node_layers &layers;
	Statements const &statements;
};

// the fifth stage: the files. new content goes to temporary files first, so a failure half way through doesn't leave the scenery
// with only a part of the changes
class node_layers::save_state::FileWriter
{
  public:
	FileWriter(save_state &State, save_result &Result) : state{State}, layers{State.layers}, result{Result} {}

	bool write()
	{
		// the directives of the includes are read again from the files this may write, also those left half way by a failed save.
		// those of the other files are kept: they stay where they are, and in a big scenery reading them all again takes seconds
		layers.forgetDirectives(state.composed);
		if (false == (checkScenario() && writeTemporaries() && backupGround() && backupOriginals() && writeStore() && replaceFiles()))
		{
			return false;
		}
		for (auto const &[file, original] : storebefore)
		{
			result.files.emplace_back(file);
			result.previous.emplace_back(original);
		}
		for (auto const &file : result.files)
		{
			WriteLog("Scenery save: file \"" + file + "\" updated");
		}
		listEdits();
		return true;
	}
	// the files with new content, the ones held by the store last
	std::vector<layer_handle> changed() const
	{
		auto files{written};
		files.insert(files.end(), storewritten.begin(), storewritten.end());
		return files;
	}

  private:
	bool checkScenario()
	{
		auto const scenario{state.texts.find(rootLayer)};
		if (layers.m_store == nullptr || scenario == state.texts.end())
		{
			return true;
		}
		if (auto const failure{layers.m_store->CheckScenario(scenario->second.text)}; false == failure.empty())
		{
			state.error = failure;
			return false;
		}
		return true;
	}
	bool writeTemporaries()
	{
		for (auto const output : state.outputs)
		{
			auto const lookup{state.content.find(output)};
			if (lookup != state.content.end() && lookup->second == state.texts[output].text)
			{
				continue;
			}
			// a layer made in the editor goes into the binary format too, where the scenery is in it
			auto const &file{layers.layer(output)};
			if (layers.Stored(output) || (file.created && layers.m_store != nullptr && false == layers.m_store->Beside(file.name).empty()))
			{
				if (false == layers.Stored(output))
					layers.m_store->AddFile(file.name);
				storewritten.emplace_back(output);
				storetexts.emplace_back(layers.layer(output).name, state.texts[output].text);
				storebefore.emplace_back(layers.layer(output).name, lookup != state.content.end() ? lookup->second : std::string{});
				continue;
			}
			if (false == writeTemporary(output))
			{
				return false;
			}
			written.emplace_back(output);
		}
		return true;
	}
	bool writeTemporary(layer_handle const Output)
	{
		std::error_code failure;
		if (auto const filepath{std::filesystem::path(layers.path(Output))}; filepath.has_parent_path())
		{
			std::filesystem::create_directories(filepath.parent_path(), failure);
		}
		std::ofstream file{layers.path(Output) + ".tmp", std::ios_base::binary | std::ios_base::trunc};
		file << state.texts[Output].text;
		file.close();
		if (file.fail())
		{
			removeTemporaries();
			std::filesystem::remove(layers.path(Output) + ".tmp", failure);
			state.error = format(STR_C("can't write file \"%s\""), layers.layer(Output).name.c_str());
			return false;
		}
		return true;
	}
	void removeTemporaries() const
	{
		std::error_code failure;
		for (auto const leftover : written)
		{
			std::filesystem::remove(layers.path(leftover) + ".tmp", failure);
		}
	}
	bool noBackup(layer_handle const Output, std::error_code const &Cause)
	{
		removeTemporaries();
		state.error = format(STR_C("can't make a backup of file \"%s\": %s"), layers.layer(Output).name.c_str(), Cause.message().c_str());
		return false;
	}
	// a file which loses its ground to the terrain of the editor keeps a copy of itself each time, whatever was saved before.
	// without the copy nothing is replaced
	bool backupGround()
	{
		auto const now{std::chrono::system_clock::to_time_t(std::chrono::system_clock::now())};
		std::tm const local{local_tm(now)};
		auto const stamp{std::format("{:04}{:02}{:02}-{:02}{:02}{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec)};
		for (auto const output : written)
		{
			std::error_code failure;
			std::filesystem::path const filepath{layers.path(output)};
			if (bool const losesground{std::ranges::any_of(layers.m_shapes, [output](shape_source const &Shape) { return Shape.erased && Shape.layer == output; })};
			    false == losesground || false == std::filesystem::exists(filepath, failure))
			{
				continue;
			}
			auto const backup{layers.path(output) + ".bak-" + stamp + "-przed-terenem-edytora"};
			if (std::error_code copyerror; false == std::filesystem::copy_file(filepath, backup, std::filesystem::copy_options::overwrite_existing, copyerror))
			{
				return noBackup(output, copyerror);
			}
			WriteLog("Scenery save: the triangles of the ground go from \"" + layers.layer(output).name + "\", its previous content is kept in \"" + backup + "\"");
			result.backups.emplace_back(backup);
		}
		return true;
	}
	// the first save of a file leaves its original content next to it. made before any file is replaced: without the copy
	// (the disk full) nothing is
	bool backupOriginals()
	{
		for (auto const output : written)
		{
			std::error_code failure;
			std::filesystem::path const filepath{layers.path(output)};
			auto const backup{std::filesystem::path{filepath}.concat(".bak")};
			if (layers.layer(output).editormade || false == std::filesystem::exists(filepath, failure) || std::filesystem::exists(backup, failure))
			{
				continue;
			}
			if (std::error_code copyerror; false == std::filesystem::copy_file(filepath, backup, copyerror))
			{
				std::filesystem::remove(backup, failure);
				return noBackup(output, copyerror);
			}
		}
		return true;
	}
	// the packages, written before the files are replaced: they can't be held open by another program
	bool writeStore()
	{
		if (layers.m_store == nullptr)
		{
			return true;
		}
		if (layers.before_store)
		{
			if (auto failure{layers.before_store(savedPlaces())}; false == failure.empty())
			{
				removeTemporaries();
				state.error = std::move(failure);
				return false;
			}
		}
		modelstored = layers.m_store->ModelWaits();
		if (storetexts.empty() && false == modelstored)
		{
			return true;
		}
		if (auto const failure{layers.m_store->Write(storetexts, result.packages)}; false == failure.empty())
		{
			removeTemporaries();
			result.packages.clear();
			state.error = failure;
			return false;
		}
		result.stored = layers.m_store->Replaced();
		return true;
	}
	// the nodes written anew and the layers they go into
	std::map<basic_node const *, layer_handle> savedPlaces() const
	{
		std::set<basic_node const *> const saved{state.saved.begin(), state.saved.end()};
		std::map<basic_node const *, layer_handle> places;
		for (auto const output : state.outputs)
		{
			for (auto const &place : state.texts[output].nodes)
			{
				if (saved.contains(place.node))
				{
					places.emplace(place.node, output);
				}
			}
		}
		return places;
	}
	bool replaceFiles()
	{
		std::vector<layer_handle> replaced;
		RenameWait wait;
		for (auto const output : written)
		{
			std::error_code failure;
			auto const filepath{layers.path(output)};
			RenameHeld(filepath + ".tmp", filepath, failure, wait);
			if (failure)
			{
				auto const cause{failure.message()};
				takeBack(replaced);
				state.error = format(STR_C("can't replace file \"%s\": %s"), layers.layer(output).name.c_str(), cause.c_str());
				return false;
			}
			replaced.emplace_back(output);
			result.files.emplace_back(layers.layer(output).name);
			auto const before{state.content.find(output)};
			result.previous.emplace_back(before != state.content.end() ? std::optional{before->second} : std::nullopt);
		}
		return true;
	}
	// e.g. the file is held open by another program. takes back what was done so far: the scenery files
	// have to stay in step with each other, and with what we know about them
	void takeBack(std::vector<layer_handle> const &Replaced)
	{
		if (modelstored || false == storebefore.empty())
		{
			restorePackages(*layers.m_store);
			result.packages.clear();
			result.stored.clear();
		}
		for (auto const restored : Replaced)
		{
			auto const lookup{state.content.find(restored)};
			if (lookup != state.content.end())
			{
				std::ofstream{layers.path(restored), std::ios_base::binary | std::ios_base::trunc} << lookup->second;
				layers.stat(restored);
			}
			else
			{
				std::error_code failure;
				std::filesystem::remove(layers.path(restored), failure);
			}
		}
		removeTemporaries();
		result.files.clear();
		result.previous.clear();
	}
	// what was changed in the files, for what follows them up without reading them again
	void listEdits()
	{
		for (auto const output : written)
		{
			auto const lookup{state.content.find(output)};
			auto const &name{layers.layer(output).name};
			auto const &newtext{state.texts[output].text};
			auto edits{state.texts[output].trail.Edits(name, newtext)};
			if (ApplyEdits(lookup != state.content.end() ? std::string_view{lookup->second} : std::string_view{}, edits) != newtext)
			{
				ErrorLog(std::format("Scenery save: the edits worked out for file \"{}\" don't make its new text, none are given", name));
				result.edits.clear();
				result.before.clear();
				return;
			}
			result.edits.insert(result.edits.end(), std::make_move_iterator(edits.begin()), std::make_move_iterator(edits.end()));
			result.before.emplace_back(lookup != state.content.end() ? std::move(lookup->second) : std::string{});
		}
	}

	save_state &state;
	node_layers &layers;
	save_result &result;
	std::vector<layer_handle> written;
	// the files the store holds go into it instead, after the temporary files of the others are written
	std::vector<layer_handle> storewritten;
	std::vector<std::pair<std::string, std::string>> storetexts;
	bool modelstored{false}; // the store was given the model of the tracks to write
	std::vector<std::pair<std::string, std::string>> storebefore;
};

namespace
{

// tells whether a template, or one it includes, defines shapes or lines, which the game keeps in the binary terrain of the scenery
bool definesTerrain(std::string const &File)
{
	std::set<std::string, std::less<>> const terrain{"triangles", "triangle_strip", "triangle_fan", "lines", "line_strip", "line_loop"};
	cParser parser{File, cParser::buffer_FILE, Global.asCurrentSceneryPath, false};
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>())
	{
		if (terrain.contains(token))
		{
			return true;
		}
	}
	return false;
}

} // namespace

// the last stage: the scenery files now match the scene, the bookkeeping is updated to reflect it
class node_layers::save_state::Bookkeeping
{
  public:
	explicit Bookkeeping(save_state &State) : state{State}, layers{State.layers} {}

	void update(std::vector<layer_handle> const &Written)
	{
		Groups.saved();
		for (auto const output : state.outputs)
		{
			auto const &text{state.texts[output]};
			updateNodes(output, text);
			updateIncludes(output, text);
			updateInitialization(output, text);
		}
		auto const removedterrain{updateLayers() || layers.m_shapeserased};
		for (auto const output : Written)
		{
			layers.stat(output);
			// from the text written, not read back from the disk
			layers.scan(output, state.texts[output].text);
		}
		collectRemovedTemplates();
		forgetChanges();
		layers.m_shapeserased = false;
		if (removedterrain || templatesChangeTerrain())
		{
			removeTerrain();
		}
	}

  private:
	void updateNodes(layer_handle const Output, composition const &Text)
	{
		for (auto const &place : Text.nodes)
		{
			auto &source{layers.m_sources[place.node]};
			auto const isnew{source.layer == null_handle};
			source.layer = Output;
			source.span = place.span;
			// a definition written anew elsewhere is in the placement of the place it went to, as a new one is
			if (isnew || state.relocated.contains(place.node))
			{
				source.context = layers.layer(Output).context_insert();
			}
			if (isnew || place.rewritten)
			{
				auto const *model{dynamic_cast<TAnimModel const *>(place.node)};
				source.location = place.node->location();
				source.angles = (model != nullptr ? model->Angles() : glm::vec3{0.f});
				source.scale = (model != nullptr ? model->Scale() : glm::vec3{1.f});
			}
		}
	}
	void updateIncludes(layer_handle const Output, composition const &Text)
	{
		for (auto const &place : Text.instances)
		{
			auto &included{layers.m_instances[place.instance - 1]};
			included.layer = Output;
			included.span = place.span;
			if (false == included.directive.empty() && included.file != nullptr)
			{
				// placed or changed in the editor
				templates.insert(*included.file);
			}
			included.directive.clear();
		}
		for (auto const &place : Text.sites)
		{
			auto &included{layers.layer(place.layer)};
			if (included.sites.empty())
			{
				// directive of a layer created in the editor
				included.sites.emplace_back();
			}
			included.sites.front().parent = Output;
			included.sites.front().span = place.span;
			included.parent = Output;
		}
	}
	// the mark of the scenario initialization moved along with the text around it, or came with the text of a merged layer
	void updateInitialization(layer_handle const Output, composition const &Text)
	{
		auto &file{layers.layer(Output)};
		if (false == file.init.valid() && Text.init.valid())
		{
			for (std::size_t idx = 0; idx < layers.m_layers.size(); ++idx)
			{
				auto const &merged{layers.m_layers[idx]};
				if (merged.init.valid() && merged.merged != null_handle && layers.resolve(static_cast<layer_handle>(idx + 1)) == Output)
				{
					file.context_init = merged.context_init;
				}
			}
		}
		file.init = Text.init;
	}
	// returns: true if a layer which went from the scenery had a part in its terrain
	bool updateLayers()
	{
		auto removedterrain{false};
		for (auto &layer : layers.m_layers)
		{
			if (layer.dead)
			{
				continue;
			}
			if (layer.merged != null_handle || layer.removed)
			{
				removedterrain |= layer.removed && (layer.items[static_cast<std::size_t>(layer_item::shape)] + layer.items[static_cast<std::size_t>(layer_item::lines)] > 0);
				layer.dead = true;
				layer.sites.clear();
			}
			layer.created = false;
			layer.anchor = null_handle;
		}
		return removedterrain;
	}
	void collectRemovedTemplates()
	{
		for (auto const &included : layers.m_instances)
		{
			if (included.removed && false == included.dead && included.file != nullptr)
			{
				templates.insert(*included.file);
			}
		}
	}
	// the binary terrain doesn't know of the shapes of the templates placed, and holds the ones of those moved or removed where they were
	bool templatesChangeTerrain() const
	{
		auto const files{terrainFiles()};
		auto const present{std::ranges::any_of(files, [](std::string const &File) {
			std::error_code failure;
			return std::filesystem::exists(File, failure);
		})};
		return present && std::ranges::any_of(templates, definesTerrain);
	}
	// the changes are in the files, nothing awaits the save
	void forgetChanges()
	{
		// the lines of the merged layers are now in the files of their targets, read again with them: all of them, the ones the
		// editor didn't change too, or the next save would write the lines moved off the letters of the starters twice
		std::erase_if(layers.m_marked, [this](auto const &Marked) { return layers.resolve(Marked.first) != Marked.first; });
		layers.m_marking.clear();
		for (auto &included : layers.m_instances)
		{
			// removed includes are gone from the files now
			included.dead = included.dead || included.removed;
		}
		layers.m_erased.clear();
		layers.m_renamed.clear();
		// the shapes of the rewritten files are somewhere else in them now
		std::erase_if(layers.m_shapes, [this](shape_source const &Shape) { return std::ranges::find(state.composed, Shape.layer) != std::end(state.composed); });
		for (auto *node : state.saved)
		{
			node->m_dirty = false;
		}
		for (auto const *node : state.dropped)
		{
			layers.m_sources.erase(node);
		}
	}
	// the binary terrain files of the scenery: the one of the unbounded world the game reads by default (world.binary), and the one
	// of the classic square, which stands in for it where it's missing
	std::array<std::string, 2> terrainFiles() const
	{
		auto terrainfile{layers.layer(rootLayer).name};
		while (terrainfile.starts_with('$'))
		{
			terrainfile.erase(0, 1);
		}
		erase_extension(terrainfile);
		terrainfile = Global.asCurrentSceneryPath + terrainfile;
		return {FileOnDisk(terrainfile + ".unbounded.sbt"), FileOnDisk(terrainfile + ".sbt")};
	}
	// they still hold geometry of the dropped layer, have them rebuilt on the next load
	void removeTerrain() const
	{
		auto removed{false};
		for (auto const &file : terrainFiles())
		{
			std::error_code failure;
			removed |= std::filesystem::remove(file, failure);
		}
		if (removed)
		{
			WriteLog("Scenery save: binary terrain file removed, it'll be generated again on the next load");
		}
	}

	save_state &state;
	node_layers &layers;
	std::set<std::string, std::less<>> templates; // of the includes placed, changed or removed since the last save
};

bool node_layers::save_state::prepare(Statements const &Lines, node_blocks const *Blocks)
{
	if (false == load(rootLayer))
	{
		return false;
	}
	eol = detect_eol(content[rootLayer], "\r\n");
	return NodeChanges{*this}.collect() && LineChanges{*this}.collect(Blocks) && LayerChanges{*this}.collect() && TextWriter{*this, Lines}.compose();
}

// writes changes made in the editor to the scenery files
save_result node_layers::save(std::vector<std::string> const &Rootstatements, std::vector<std::string> const &Trailingstatements, std::map<layer_handle, std::vector<std::string>> const &Layerstatements, node_blocks const *Blocks)
{
	save_result result;
	if (m_layers.empty())
	{
		result.message = STR_C("The scenery wasn't opened for editing, there are no layers to save");
		return result;
	}
	save_state state{*this};
	save_state::Statements const statements{Rootstatements, Trailingstatements, Layerstatements};
	save_state::FileWriter files{state, result};
	// with everything worked out it's safe to touch the files
	if (false == (state.prepare(statements, Blocks) && files.write()))
	{
		result.message = format(STR_C("Scenery not saved: %s"), state.error.c_str());
		ErrorLog(result.message);
		return result;
	}
	save_state::Bookkeeping{state}.update(files.changed());

	result.success = true;
	result.message = savedMessage(result);
	if (false == state.unwritten.empty())
	{
		auto const warning{unwrittenMessage(state.unwritten)};
		result.message = result.files.empty() ? warning : result.message + ". " + warning;
	}
	return result;
}

} // namespace scene

//---------------------------------------------------------------------------
