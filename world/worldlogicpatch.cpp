/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldlogicpatch.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <map>
#include <ranges>
#include <set>
#include <span>
#include <sstream>
#include <string_view>
#include <thread>
#include <utility>

#include "utilities/parser.h"
#include "world/worldtapepatch.h"

namespace world_logic_patch {

namespace {

using world_logic_cache::context;
using world_logic_cache::split_blocks;
using world_logic_cache::statement;

// a node moved stays in the region of its statement when it is this far from the edges of the region: the place written may differ
// from the one the editor holds by the rounding of its numbers [m]
constexpr double nodeMargin{1.0};

double secondsSince(std::chrono::steady_clock::time_point const Start) {
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - Start).count();
}

// cParser folds only the ASCII letters
char lowerAscii(char const Char) {
	return (Char >= 'A' && Char <= 'Z') ? static_cast<char>(Char - 'A' + 'a') : Char;
}

std::string lowered(std::string_view const Text) {
	std::string result{Text};
	std::ranges::transform(result, result.begin(), lowerAscii);
	return result;
}

// the directives which set the transformations the statements after them are read with
bool isDirective(std::string_view const Token) {
	auto const keyword{lowered(Token)};
	return keyword == "origin" || keyword == "endorigin" || keyword == "scale" || keyword == "endscale" || keyword == "rotate";
}

// the kinds of the nodes of shapes, which world.terrain keeps in the cache of the shapes rather than on the tape
bool isShape(std::string_view const Token) {
	auto const keyword{lowered(Token)};
	return keyword == "triangles" || keyword == "triangle_strip" || keyword == "triangle_fan" || keyword == "lines" || keyword == "line_strip" || keyword == "line_loop";
}

template <typename Test_>
bool anyToken(world_tape_patch::PreparedEdit const &Edit, Test_ const &Test) {
	auto const holds{[&Test](world_tape_patch::StatementToken const &Token) { return Test(Token.text); }};
	return std::ranges::any_of(Edit.oldTokens, holds) || std::ranges::any_of(Edit.newTokens, holds);
}

// whether every point within the margin of the point on the plane lies in the region
bool inRegion(double const X, double const Z, double const Margin, std::uint64_t const Region) {
	for (auto const x : {X - Margin, X + Margin}) {
		for (auto const z : {Z - Margin, Z + Margin}) {
			if (world_logic_cache::statement_region(x, z) != Region)
				return false;
		}
	}
	return true;
}

// the number of the token as cParser reads it: a number from start to end converted at once, anything else by a stream
template <typename Type_>
Type_ number(std::string const &Token) {
	Type_ value{};
	if (!cParser::parseNumber(Token, value)) {
		std::stringstream converter{Token};
		converter >> value;
	}
	return value;
}

// the transformations as the loader holds them while it reads the statements of a segment (state_serializer::deserialize_origin and the
// rest): the tops of the stacks of the origins and of the scales which the segment knows, with whether the stacks hold more below them
// that it doesn't, and the rotation
struct Transformations {
	std::vector<std::array<double, 3>> offsets;
	bool offsetsBelow{false};
	std::vector<std::array<float, 3>> scales;
	bool scalesBelow{false};
	std::array<float, 3> rotation{0.0f, 0.0f, 0.0f};
	// a stack was emptied of what the segment knows, so the state is that of the table at the next statement
	bool unknown{false};

	friend bool operator==(Transformations const &, Transformations const &) = default;

	static Transformations Of(context const &Context) {
		Transformations result;
		if (Context.has_offset)
			result.offsets.emplace_back(std::array<double, 3>{Context.offset_x, Context.offset_y, Context.offset_z});
		result.offsetsBelow = Context.has_offset;
		if (Context.has_scale)
			result.scales.push_back({Context.scale_x, Context.scale_y, Context.scale_z});
		result.scalesBelow = Context.has_scale;
		result.rotation = {Context.rotation_x, Context.rotation_y, Context.rotation_z};
		return result;
	}

	context Current() const {
		context result;
		result.has_offset = !offsets.empty();
		if (result.has_offset) {
			result.offset_x = offsets.back()[0];
			result.offset_y = offsets.back()[1];
			result.offset_z = offsets.back()[2];
		}
		result.has_scale = !scales.empty();
		if (result.has_scale) {
			result.scale_x = scales.back()[0];
			result.scale_y = scales.back()[1];
			result.scale_z = scales.back()[2];
		}
		result.rotation_x = rotation[0];
		result.rotation_y = rotation[1];
		result.rotation_z = rotation[2];
		return result;
	}

	// the directive of the statement, its keyword and the three numbers after it. returns false for a directive cut short
	bool Apply(std::vector<std::string> const &Head) {
		if (Head.empty())
			return true;
		auto const keyword{lowered(Head.front())};
		if (keyword == "endorigin") {
			pop(offsets, offsetsBelow);
			return true;
		}
		if (keyword == "endscale") {
			pop(scales, scalesBelow);
			return true;
		}
		if (keyword != "origin" && keyword != "scale" && keyword != "rotate")
			return true;
		if (Head.size() < 4)
			return false;
		if (keyword == "origin")
			origin({number<double>(Head[1]), number<double>(Head[2]), number<double>(Head[3])});
		else if (keyword == "scale")
			scale({number<float>(Head[1]), number<float>(Head[2]), number<float>(Head[3])});
		else
			rotation = {number<float>(Head[1]), number<float>(Head[2]), number<float>(Head[3])};
		return true;
	}

private:
	template <typename Item_>
	void pop(std::vector<Item_> &Stack, bool const Below) {
		// an empty stack stays as it is, as the loader leaves it
		if (Stack.empty())
			return;
		Stack.pop_back();
		if (Stack.empty() && Below)
			unknown = true;
	}

	void origin(std::array<double, 3> const &Offset) {
		auto const top{offsets.empty() ? std::array<double, 3>{0.0, 0.0, 0.0} : offsets.back()};
		offsets.emplace_back(std::array<double, 3>{Offset[0] + top[0], Offset[1] + top[1], Offset[2] + top[2]});
	}

	void scale(std::array<float, 3> Factor) {
		if (Factor[0] <= 0.0f || Factor[1] <= 0.0f || Factor[2] <= 0.0f)
			Factor = {1.0f, 1.0f, 1.0f};
		auto const parent{scales.empty() ? std::array<float, 3>{1.0f, 1.0f, 1.0f} : scales.back()};
		scales.push_back({Factor[0] * parent[0], Factor[1] * parent[1], Factor[2] * parent[2]});
	}
};

// the first four tokens of each statement of the tape
std::vector<std::vector<std::string>> statementHeads(std::string_view const Tape, std::span<statement const> const Statements) {
	std::vector<std::vector<std::string>> heads(Statements.size());
	parser_tape::reader input{Tape};
	std::size_t next{0};
	std::size_t current{Statements.size()};
	while (input.next_kind() != parser_tape::entry_kind::end) {
		for (; next < Statements.size() && Statements[next].offset <= input.next_offset(); ++next)
			current = next;
		if (input.next_kind() == parser_tape::entry_kind::token && current < Statements.size() && heads[current].size() < 4)
			heads[current].emplace_back(input.next_text());
		input.pop();
	}
	return heads;
}

// the transformations each statement of a segment is read with, the loader followed over the directives of its tape
struct Emulation {
	std::vector<context> contexts;
	Transformations end;
};

// the table the emulation starts from and takes the state from where the segment doesn't know it: the statements of the segment in the
// table as it was, and its contexts; and the statements of the segment the state mustn't be taken over at, those of the edits
struct EmulationBase {
	std::span<statement const> statements;
	std::vector<context> const &contexts;
	std::vector<std::pair<std::size_t, std::size_t>> guarded;
};

std::string emulate(std::string_view const Tape, std::span<statement const> const Statements, EmulationBase const &Base, Emulation &Result) {
	auto const heads{statementHeads(Tape, Statements)};
	auto state{Transformations::Of(Base.contexts[Base.statements.front().context])};
	Result.contexts.clear();
	for (std::size_t index = 0; index < Statements.size(); ++index) {
		if (state.unknown) {
			if (std::ranges::any_of(Base.guarded, [index](std::pair<std::size_t, std::size_t> const &Range) { return index >= Range.first && index <= Range.second; }))
				return "an include edited ends an origin or a scale it didn't begin";
			state = Transformations::Of(Base.contexts[Base.statements[index].context]);
		}
		Result.contexts.push_back(state.Current());
		if (!state.Apply(heads[index]))
			return "a directive of the transformations is cut short";
	}
	Result.end = state;
	return {};
}

std::string const &nameOf(split_blocks const &Blocks, std::size_t const Index) {
	return Blocks.files[Index];
}

// whether the segment of the scenario holds statements of the included files, as a run of them too small to be shared: what makes it
// shared once it is larger
bool includedRun(std::string_view const Tape, std::string_view const Scenario) {
	parser_tape::reader input{Tape};
	while (input.next_kind() != parser_tape::entry_kind::token && input.next_kind() != parser_tape::entry_kind::end)
		input.pop();
	if (input.next_kind() != parser_tape::entry_kind::token)
		return false;
	input.pop();
	auto const &name{input.file_name(input.current().file)};
	return !name.empty() && name != Scenario;
}

// a segment patched: its tape before, and what the patch made of it
struct PatchedPart {
	std::size_t segment{0};
	std::string before;
	world_tape_patch::PatchedSegment result;
	std::string failure;
	// the patch changed its tape or the places of its statements
	bool changed{false};
};

// where the statements of an edit are in the table
struct Placement {
	std::size_t segment{0};
	std::size_t first{0};
	std::size_t last{0};
};

class CachePatch {
public:
	CachePatch(Request const &Asked, Outcome &Result) : request{Asked}, outcome{Result} {}

	std::string Run();

private:
	std::string read();
	std::string prepare();
	std::string wholeIncludes() const;
	std::string patchSegments();
	void patchOne(PatchedPart &Part) const;
	std::string placeEdits();
	std::string followContexts();
	std::string followPart(PatchedPart const &Part);
	std::string checkRegions() const;
	std::string checkRegion(Edit const &Item, Placement const &Place) const;
	std::string buildTable();
	std::string buildSegments(std::vector<world_logic_cache::segment> &Segments) const;
	std::string write(std::vector<world_logic_cache::segment> const &Segments);
	std::span<statement const> statementsOf(std::size_t const Segment) const {
		return std::span{blocks.statements.statements}.subspan(firsts[Segment], firsts[Segment + 1] - firsts[Segment]);
	}

	Request const &request;
	Outcome &outcome;
	split_blocks blocks;
	std::string segmentFolder;
	std::vector<std::size_t> indices;
	world_logic_cache::load_settings settings;
	std::vector<world_tape_patch::PreparedFile> prepared;
	// the first statement of each segment in the table, and the count of the statements after the last one
	std::vector<std::size_t> firsts;
	// where each inline tape begins among the inline tapes
	std::vector<std::size_t> inlineOffsets;
	std::vector<PatchedPart> parts;
	// of each prepared edit, where its statements are in the table, once patched
	std::vector<std::vector<std::optional<Placement>>> placements;
	// the transformations of the statements of the table the edits changed, by their indices
	std::map<std::size_t, context> contexts;
	world_logic_cache::statement_table table;
};

std::string CachePatch::Run() {
	auto const start{std::chrono::steady_clock::now()};
	if (auto const failure{read()}; !failure.empty())
		return failure;
	outcome.readSeconds = secondsSince(start);
	auto const patching{std::chrono::steady_clock::now()};
	for (auto const step : {&CachePatch::prepare, &CachePatch::patchSegments, &CachePatch::placeEdits, &CachePatch::followContexts}) {
		if (auto const failure{(this->*step)()}; !failure.empty())
			return failure;
	}
	if (auto const failure{checkRegions()}; !failure.empty())
		return failure;
	if (auto const failure{buildTable()}; !failure.empty())
		return failure;
	std::vector<world_logic_cache::segment> segments;
	if (auto const failure{buildSegments(segments)}; !failure.empty())
		return failure;
	outcome.patchSeconds = secondsSince(patching);
	auto const writing{std::chrono::steady_clock::now()};
	auto const failure{write(segments)};
	outcome.writeSeconds = secondsSince(writing);
	return failure;
}

std::string CachePatch::read() {
	auto const split{request.cacheFile.find_last_of("/\\")};
	segmentFolder = (split == std::string::npos) ? std::string{} : request.cacheFile.substr(0, split + 1);
	if (auto const failure{world_logic_cache::read_split_blocks(request.cacheFile, request.engine, blocks)}; !failure.empty())
		return std::format("the cache written before doesn't read: {}", failure);
	if (auto const failure{CheckBaseline(blocks, request, indices, settings)}; !failure.empty())
		return failure;
	outcome.previousSource = blocks.source;
	outcome.settings = settings;
	outcome.segments = blocks.segments.size();
	outcome.statements = blocks.statements.statements.size();
	// the statements of each segment follow one another in the table, as the segments do
	firsts.assign(blocks.segments.size() + 1, 0);
	std::vector<std::size_t> counts(blocks.segments.size(), 0);
	for (auto const &item : blocks.statements.statements) {
		if (item.segment >= counts.size() || (item.segment + 1 < counts.size() && counts[item.segment + 1] != 0))
			return "the statements of the table aren't in the order of the segments";
		++counts[item.segment];
	}
	for (std::size_t index = 0; index < counts.size(); ++index)
		firsts[index + 1] = firsts[index] + counts[index];
	std::size_t offset{0};
	for (auto const &item : blocks.segments) {
		inlineOffsets.push_back(offset);
		offset += (item.shared == 0) ? static_cast<std::size_t>(item.size) : 0;
	}
	if (offset != blocks.inline_tapes.size())
		return "the tapes of the scenario don't match the list of segments";
	return {};
}

std::string CachePatch::prepare() {
	std::vector<world_tape_patch::FileEdits> edits;
	for (auto const &file : request.files) {
		auto &item{edits.emplace_back()};
		item.file = file.file;
		item.before = file.before;
		for (auto const &edit : file.edits)
			item.edits.emplace_back(world_tape_patch::SpanEdit{edit.begin, edit.end, edit.text});
	}
	if (auto const failure{world_tape_patch::PrepareEdits(edits, request.sceneryFolder, request.loadTraction, prepared)}; !failure.empty())
		return failure;
	if (auto const failure{wholeIncludes()}; !failure.empty())
		return failure;
	if (!settings.terrain)
		return {};
	// world.terrain: the shapes are in the cache of the shapes, which the patch doesn't make
	for (auto const &file : prepared) {
		for (auto const &edit : file.edits) {
			if (anyToken(edit, isShape))
				return std::format(R"("{}":{}: a shape of the cache of the shapes)", file.file, edit.line);
		}
	}
	return {};
}

// the includes of the scenario file a shared segment holds whole are named by their directives and the transformations in force at them
// (include_key()), which an include or a directive edited in the scenario file would change
std::string CachePatch::wholeIncludes() const {
	if (std::ranges::none_of(blocks.segments, [](split_blocks::listed const &Item) { return Item.include != 0; }))
		return {};
	for (std::size_t index = 0; index < request.files.size(); ++index) {
		if (indices[index] != 0)
			continue;
		auto const &file{request.files[index]};
		auto const directive{std::ranges::any_of(prepared[index].edits, [](world_tape_patch::PreparedEdit const &Edit) { return anyToken(Edit, isDirective); })};
		if (directive || std::ranges::any_of(file.edits, [](Edit const &Item) { return Item.kind == EditKind::include; }))
			return std::format(R"("{}": an include or a directive of the scenario file, before an include a segment holds whole)", file.file);
	}
	return {};
}

void CachePatch::patchOne(PatchedPart &Part) const {
	if (auto const &listed{blocks.segments[Part.segment]}; listed.shared == 0)
		Part.before = blocks.inline_tapes.substr(inlineOffsets[Part.segment], static_cast<std::size_t>(listed.size));
	else if (auto const failure{world_logic_cache::read_shared_segment(segmentFolder, request.engine, listed.shared, listed.size, Part.before)}; !failure.empty()) {
		Part.failure = failure;
		return;
	}
	auto const statements{statementsOf(Part.segment)};
	Part.failure = world_tape_patch::PatchSegment(Part.before, statements, prepared, blocks.files.front(), Part.result);
	Part.changed = Part.failure.empty() && (Part.result.tape != Part.before || !std::ranges::equal(Part.result.statements, statements));
}

std::string CachePatch::patchSegments() {
	auto const targets{SegmentsOf(blocks, indices)};
	parts.resize(targets.size());
	for (std::size_t index = 0; index < targets.size(); ++index)
		parts[index].segment = targets[index];
	{
		// the segments are patched each on a thread of its own: tens of megabytes each, read, unpacked and written again
		std::vector<std::jthread> workers;
		for (auto &part : parts)
			workers.emplace_back([this, &part] { patchOne(part); });
	}
	for (auto const &part : parts) {
		if (!part.failure.empty())
			return std::format("segment {}: {}", part.segment, part.failure);
		if (part.changed) {
			++outcome.patched;
			outcome.bytes += part.result.tape.size();
		}
	}
	return {};
}

std::string CachePatch::placeEdits() {
	placements.resize(prepared.size());
	for (std::size_t index = 0; index < prepared.size(); ++index)
		placements[index].resize(prepared[index].edits.size());
	for (auto const &part : parts) {
		for (std::size_t index = 0; index < part.result.patched.size(); ++index) {
			auto const [file, edit]{part.result.patched[index]};
			auto &place{placements[file][edit]};
			if (place.has_value())
				return std::format(R"(the statement edited at "{}":{} is on two tapes)", prepared[file].file, prepared[file].edits[edit].line);
			auto const first{firsts[part.segment]};
			place = Placement{part.segment, first + part.result.ranges[index].first, first + part.result.ranges[index].second};
		}
	}
	// every edit of a token was found on the tapes, once: an edit of a statement the tapes don't hold (left out for the cache of the
	// shapes, or read from elsewhere) can't be patched
	for (std::size_t file = 0; file < prepared.size(); ++file) {
		for (std::size_t edit = 0; edit < prepared[file].edits.size(); ++edit) {
			auto const &item{prepared[file].edits[edit]};
			if (!item.oldTokens.empty() && !placements[file][edit].has_value())
				return std::format(R"(the statement edited at "{}":{} isn't on the tapes)", prepared[file].file, item.line);
		}
	}
	return {};
}

std::string CachePatch::followContexts() {
	for (auto const &part : parts) {
		if (auto const failure{followPart(part)}; !failure.empty())
			return failure;
	}
	return {};
}

// the transformations of the statements of a segment patched after an edit of an include whose template sets them: the loader followed
// over the tape as it was, which has to give the transformations the table has, then over the tape patched. the transformations after
// the segment have to stay as they were, as the segments after it aren't followed
std::string CachePatch::followPart(PatchedPart const &Part) {
	EmulationBase base{statementsOf(Part.segment), blocks.statements.contexts, {}};
	auto directives{false};
	for (std::size_t index = 0; index < Part.result.patched.size(); ++index) {
		auto const [file, edit]{Part.result.patched[index]};
		directives = directives || anyToken(prepared[file].edits[edit], isDirective);
		base.guarded.push_back(Part.result.ranges[index]);
	}
	if (!directives || base.statements.empty())
		return {};
	Emulation before;
	if (auto const failure{emulate(Part.before, base.statements, base, before)}; !failure.empty())
		return std::format("segment {}: {}", Part.segment, failure);
	for (std::size_t index = 0; index < base.statements.size(); ++index) {
		if (!(before.contexts[index] == base.contexts[base.statements[index].context]))
			return std::format("segment {}: the transformations followed over its tape aren't those of the table", Part.segment);
	}
	Emulation after;
	if (auto const failure{emulate(Part.result.tape, Part.result.statements, base, after)}; !failure.empty())
		return std::format("segment {}: {}", Part.segment, failure);
	if (!(after.end == before.end))
		return std::format("segment {}: an include edited changes the transformations of what follows it", Part.segment);
	for (std::size_t index = 0; index < after.contexts.size(); ++index) {
		if (!(after.contexts[index] == before.contexts[index]))
			contexts[firsts[Part.segment] + index] = after.contexts[index];
	}
	return {};
}

std::string CachePatch::checkRegion(Edit const &Item, Placement const &Place) const {
	auto const &statements{blocks.statements.statements};
	if (Item.kind == EditKind::node) {
		if (Place.first != Place.last)
			return "the edit of a node spans more than one statement";
		auto const region{statements[Place.first].region};
		if (region == 0)
			return {};
		if (!Item.location.has_value())
			return "a node of a region whose place isn't known";
		if (!inRegion((*Item.location)[0], (*Item.location)[1], nodeMargin, region))
			return "a node moves out of the region of its statement, or near its edge";
		return {};
	}
	// where an include puts the nodes of its template depends on their kinds, on the parameters and on how far the template reaches,
	// none of which the patch follows: the region of each of its statements would have to be worked out as the loader does. so an edit
	// of an include holding a statement of a region (a node, a track, an event placed in one) is left to the compiler
	if (auto const ofRegion{[&statements](std::size_t const Index) { return statements[Index].region != 0; }}; std::ranges::any_of(std::views::iota(Place.first, Place.last + 1), ofRegion))
		return "an include edited holds statements of a region";
	return {};
}

std::string CachePatch::checkRegions() const {
	for (std::size_t file = 0; file < request.files.size(); ++file) {
		for (std::size_t edit = 0; edit < request.files[file].edits.size(); ++edit) {
			auto const &place{placements[file][edit]};
			if (!place.has_value())
				continue;
			if (auto const failure{checkRegion(request.files[file].edits[edit], *place)}; !failure.empty())
				return std::format(R"("{}":{}: {})", prepared[file].file, prepared[file].edits[edit].line, failure);
		}
	}
	// an include of a template which leaves a transformation open moves the statements after it, whose regions the patch doesn't work
	// out again: a statement of a region whose transformation changed is left to the compiler
	if (auto const &statements{blocks.statements.statements}; std::ranges::any_of(contexts,[&statements](auto const &Changed) { return statements[Changed.first].region != 0; }))
		return "a transformation edited moves a statement of a region";
	return {};
}

std::string CachePatch::buildTable() {
	table = std::move(blocks.statements);
	for (auto const &part : parts) {
		if (!part.changed)
			continue;
		std::ranges::copy(part.result.statements, table.statements.begin() + static_cast<std::ptrdiff_t>(firsts[part.segment]));
	}
	if (contexts.empty())
		return {};
	// the list of the transformations is made again as the recording makes it, one added where a statement has others than the one
	// before. with world.terrain the statements of the cache of the shapes, left out of the table, had theirs in the list too
	if (settings.terrain)
		return "the transformations changed, with the statements of the cache of the shapes left out of the table";
	world_logic_cache::statement_table remade;
	for (std::size_t index = 0; index < table.statements.size(); ++index) {
		auto const changed{contexts.find(index)};
		auto &item{table.statements[index]};
		item.context = remade.context_index(changed != contexts.end() ? changed->second : table.contexts[item.context]);
	}
	table.contexts = std::move(remade.contexts);
	return {};
}

std::string CachePatch::buildSegments(std::vector<world_logic_cache::segment> &Segments) const {
	Segments.resize(blocks.segments.size());
	for (std::size_t index = 0; index < blocks.segments.size(); ++index) {
		auto const &listed{blocks.segments[index]};
		auto &part{Segments[index]};
		for (auto const file : listed.files)
			part.files.push_back(nameOf(blocks, file));
		part.key = listed.key;
		part.include = listed.include;
		part.shared = listed.shared;
		if (listed.shared != 0)
			part.taken = static_cast<std::size_t>(listed.size);
		else
			part.tape = blocks.inline_tapes.substr(inlineOffsets[index], static_cast<std::size_t>(listed.size));
	}
	for (auto const &patched : parts) {
		if (!patched.changed)
			continue;
		auto &part{Segments[patched.segment]};
		auto const size{patched.result.tape.size()};
		// a run of the included files is shared from its size on, and stays in the cache of the scenario below it
		if (part.shared != 0 && size < world_logic_cache::shared_segment_minimum)
			return std::format("segment {}: a shared segment becomes too small to be shared", patched.segment);
		if (part.shared == 0 && size >= world_logic_cache::shared_segment_minimum && includedRun(patched.result.tape, blocks.files.front()))
			return std::format("segment {}: a run of the included files becomes large enough to be shared", patched.segment);
		part.tape = patched.result.tape;
		part.taken = 0;
		part.key = 0;
		if (part.shared != 0)
			part.shared = world_logic_cache::segment_hash(part.tape);
	}
	return {};
}

std::string CachePatch::write(std::vector<world_logic_cache::segment> const &Segments) {
	auto stamps{blocks.stamps};
	for (std::size_t index = 0; index < request.files.size(); ++index) {
		auto const &file{request.files[index]};
		auto const stamp{world_logic_cache::stamp_files({file.file}).front()};
		if (stamp.size != file.after.size() || stamp.content != world_logic_cache::fnv1a(file.after))
			return std::format(R"(the file "{}" isn't the text the save wrote)", file.file);
		stamps[indices[index]] = stamp;
	}
	outcome.source = world_logic_cache::source_hash(blocks.files, stamps, settings);
	return world_logic_cache::write_split(request.cacheFile, segmentFolder, Segments, blocks.files, stamps, request.engine, settings, table);
}

} // namespace

std::string KindRefusal(std::vector<FileEdits> const &Files) {
	for (auto const &file : Files) {
		for (auto const &edit : file.edits) {
			auto const replaced{edit.begin < edit.end && !edit.text.empty()};
			if (edit.kind == EditKind::other)
				return std::format(R"("{}": text added or a shape)", file.file);
			if (edit.kind == EditKind::node && !replaced)
				return std::format(R"("{}": a node added or removed)", file.file);
			if (edit.kind == EditKind::include && !replaced)
				return std::format(R"("{}": an include added or removed)", file.file);
		}
	}
	return {};
}

std::string CheckBaseline(split_blocks const &Blocks, Request const &Request, std::vector<std::size_t> &Indices, world_logic_cache::load_settings &Settings) {
	Indices.clear();
	std::vector<bool> written(Blocks.files.size(), false);
	for (auto const &file : Request.files) {
		auto const found{std::ranges::find(Blocks.files, file.file)};
		if (found == Blocks.files.end())
			return std::format(R"(the file "{}" isn't among the files of the cache)", file.file);
		auto const index{static_cast<std::size_t>(found - Blocks.files.begin())};
		if (auto const &stamp{Blocks.stamps[index]}; stamp.size != file.before.size() || stamp.content != world_logic_cache::fnv1a(file.before))
			return std::format(R"(the cache wasn't made of the text of "{}" the save started from)", file.file);
		Indices.push_back(index);
		written[index] = true;
	}
	for (std::size_t index = 0; index < Blocks.files.size(); ++index) {
		if (!written[index] && !world_logic_cache::stamp_current(Blocks.files[index], Blocks.stamps[index]))
			return std::format(R"(the file "{}" changed since the cache was written)", Blocks.files[index]);
	}
	auto const matched{std::ranges::find_if(Request.settings, [&Blocks](world_logic_cache::load_settings const &Candidate) {
		return world_logic_cache::source_hash(Blocks.files, Blocks.stamps, Candidate) == Blocks.source;
	})};
	if (matched == Request.settings.end())
		return "the source hash of the cache isn't that of any of the settings";
	Settings = *matched;
	return {};
}

std::vector<std::size_t> SegmentsOf(split_blocks const &Blocks, std::vector<std::size_t> const &Indices) {
	std::set<std::size_t> const wanted{Indices.begin(), Indices.end()};
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < Blocks.segments.size(); ++index) {
		if (std::ranges::any_of(Blocks.segments[index].files, [&wanted](std::uint32_t const File) { return wanted.contains(File); }))
			result.push_back(index);
	}
	return result;
}

std::string Patch(Request const &Request, Outcome &Outcome) {
	Outcome = {};
	Outcome.settings = Request.settings.empty() ? world_logic_cache::load_settings{} : Request.settings.front();
	if (Request.files.empty())
		return {};
	if (auto const failure{KindRefusal(Request.files)}; !failure.empty())
		return failure;
	CachePatch patch{Request, Outcome};
	return patch.Run();
}

} // namespace world_logic_patch
