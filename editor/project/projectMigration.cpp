/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/projectMigration.hpp"
#include "editor/editorAlignment.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorRecords.hpp"
#include "editor/editorSwitchDesign.hpp"
#include "editor/layout/layoutCommands.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "editor/project/sceneryText.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>

namespace project
{

namespace
{

using geometry::plan_of;
using layout::node_id;

double constexpr kLength{0.005}; // m: the domain lays a design as the editor laid it, the lengths within this
double constexpr kEnds{0.05}; // m: a grade line runs along a line, its ends and its length within this
double constexpr kJoint{0.0005}; // m: the ends of two lines this close are one node
double constexpr kKink{1e-3}; // rad: the ends of two lines turning more than this aren't joined
double constexpr kHeading{1e-9}; // rad: the turn at a node the domain takes for none (layoutNetwork.cpp)

// the marks of the //$ lines taken into the project, in their order there; the camera, the orthophoto and the area aren't the tracks
constexpr std::string_view kept_marks{"hprktwbs"};
constexpr std::string_view passed_marks{"coz"};

// the marks some kinds had before, read by the word the editor wrote in their lines or the comment before them (scenelayers.cpp)
struct moved_mark
{
	char before;
	char now;
	std::string_view word;
	std::string_view note;
};
constexpr std::array<moved_mark, 3> moved_marks{{
    {'a', 'z', "point", "# the area the editor downloads"},
    {'n', 'w', "gradeline", "# the tracks sharing a grade line"},
    {'f', 't', "fitted", "# the tracks whose grade line was fitted"},
}};

std::string_view first_word(std::string_view const Text)
{
	return Text.substr(0, Text.find_first_of(" \t"));
}

// other tools put lines of their own after some marks, Rainsted its includes after //$r: the editor's lines are told by their first
// words, as the editor tells them (scenelayers.cpp, editor_line())
bool editor_line(char const Mark, std::string_view const Text)
{
	static std::array<std::pair<char, std::array<std::string_view, 11>>, 7> const words{{
	    {'h', {"#", "alignment", "source", "ends", "norms", "pieces", "kept", "vertex", "click", "element", "end"}},
	    {'r', {"#", "switch", "slip", "crossing", "double", "connection"}},
	    {'s', {"#", "station"}},
	    {'k', {"#", "mark", "via"}},
	    {'z', {"#", "point"}},
	    {'w', {"#", "gradeline"}},
	    {'t', {"#", "fitted"}},
	}};
	auto const lookup{std::ranges::find_if(words, [&](auto const &Entry) { return Entry.first == Mark; })};
	if (lookup == words.end())
		return true;
	auto const word{first_word(Text)};
	return std::ranges::any_of(lookup->second, [&](std::string_view const Known) { return false == Known.empty() && Known == word; });
}

// the records of a kind written between a first line and an end line: //$h alignment ... end, //$p profile ... end
std::vector<std::vector<std::string>> records_of(std::vector<std::string> const &Lines, std::string_view const First)
{
	std::vector<std::vector<std::string>> result;
	bool inside{false};
	for (auto const &line : Lines)
	{
		auto const word{first_word(line)};
		if (word == First)
		{
			result.emplace_back();
			inside = true;
		}
		if (false == inside)
			continue;
		result.back().push_back(line);
		if (word == "end")
			inside = false;
	}
	return result;
}

struct alignment_candidate
{
	std::size_t legacy{0}; // the record kept as it was
	std::optional<alignment_store::record> entry;
	alignment::result result;
	std::string why; // it doesn't become a line
	// a grade line along it
	std::optional<std::size_t> profile;
	std::vector<layout::grade_break> grades;
	double start_height{0.0};
	double end_height{0.0};
};

struct profile_candidate
{
	std::size_t legacy{0};
	std::optional<editor_records::grade_profile> entry;
	std::string why;
};

// the //$r lines of a file, the switches of the editor: kept as one record till they become turnouts
struct switch_block
{
	std::size_t legacy{0};
	std::string file;
	scene::layer_context context;
	std::vector<std::string> lines;
};

double constexpr kOnLine{0.01}; // m: the start of a switch lies on a line within this
double constexpr kAlong{1e-3}; // of the sine: its direction runs along the line within this

// the entry of the catalogue is of the type, rail, radius, ratio and a (and b of an ordinary one) the record gives. A switch bent into a
// curve is written as Rlj or Rld (switch_store::classify) with the radius of the ordinary switch it's bent from, an Rz of the catalogue
bool same_type(switch_design::design const &Entry, switch_store::record const &Record)
{
	if (auto const kind{Record.type == "Rlj" || Record.type == "Rld" ? std::string_view{"Rz"} : std::string_view{Record.type}}; Entry.type != kind || Entry.rail != Record.rail || std::abs(Entry.ratio - Record.ratio) > 0.01 || std::abs(Entry.a - Record.a) > 0.002)
		return false;
	if (Entry.type != "Skrz" && std::abs(Entry.radius - Record.radius) > 0.5)
		return false;
	return (Entry.type != "Rz" && Entry.type != "Rls") || std::abs(Entry.b - Record.b) <= 0.002;
}

// the type of the catalogue the switch of the editor is of; empty where none is, or where the record fits more than one, Why told then.
// A frog with a movable nose isn't in the record: the ordinary frog is taken where the catalogue has both
std::string catalogue_type(switch_store::record const &Record, std::string &Why)
{
	std::vector<switch_design::design const *> found;
	for (auto const &entry : switch_design::catalogue_entries())
		if (same_type(entry, Record))
			found.push_back(&entry);
	if (std::ranges::any_of(found, [](switch_design::design const *Entry) { return false == Entry->movable; }))
		std::erase_if(found, [](switch_design::design const *Entry) { return Entry->movable; });
	if (found.size() > 1)
	{
		Why = std::format("{} fits {} types of the catalogue, {} and {}, which the record doesn't tell apart", Record.type, found.size(), found[0]->name, found[1]->name);
		return {};
	}
	return found.empty() ? std::string{} : found.front()->name;
}

// the line of its own the switch starts on, along it or against it: its chainage there
struct switch_place
{
	layout::line_id line{layout::line_id::none};
	double chainage{0.0};
	int direction{1};
};

std::optional<switch_place> place_of(layout::network const &Network, switch_store::record const &Record)
{
	glm::dvec2 const start{Record.start.x, Record.start.z};
	for (auto const &[id, line] : Network.lines())
	{
		if (line.turnout != layout::turnout_id::none || false == line.solved.valid())
			continue;
		auto const &solved{line.solved};
		auto s{0.0};
		auto nearest{std::numeric_limits<double>::max()};
		auto const count{std::max(2, static_cast<int>(std::ceil(solved.length / 2.0)))};
		for (int i = 0; i <= count; ++i)
			if (auto const d{glm::distance(solved.position(solved.length * i / count), start)}; d < nearest)
			{
				nearest = d;
				s = solved.length * i / count;
			}
		for (int i = 0; i < 20; ++i)
			s = std::clamp(s + glm::dot(start - solved.position(s), glm::normalize(solved.tangent(s))), 0.0, solved.length);
		auto const tangent{glm::normalize(solved.tangent(s))};
		if (glm::distance(solved.position(s), start) > kOnLine || std::abs(geometry::cross(tangent, Record.direction)) > kAlong)
			continue;
		return switch_place{id, s, glm::dot(tangent, Record.direction) > 0.0 ? 1 : -1};
	}
	return std::nullopt;
}

// the switch of the editor made a turnout of the domain where it can be: of a type of the catalogue, on a line of the domain, bent as that
// line is; the main track of the turnout, or none and why not
layout::line_id switch_turnout(layout::network &Network, switch_store::record const &Record, std::string &Why)
{
	if (Record.kind == "connection")
	{
		Why = "a connection of switches, which the solver of the connections lays anew";
		return layout::line_id::none;
	}
	if (Record.lifted())
	{
		Why = "its outer track lifted, which the domain has no place for";
		return layout::line_id::none;
	}
	if (Record.kind == "slip" || Record.kind == "crossing")
	{
		Why = std::format("a {}, whose record doesn't tell the side of its crossing track", Record.kind);
		return layout::line_id::none;
	}
	auto const type{catalogue_type(Record, Why)};
	if (false == Why.empty())
		return layout::line_id::none;
	if (type.empty())
	{
		Why = std::format("no {} of the catalogue of {} R {:.0f} 1:{:.3f} a {:.3f} b {:.3f}", Record.type, Record.rail, Record.radius, Record.ratio, Record.a, Record.b);
		return layout::line_id::none;
	}
	if (Record.hand != 'L' && Record.hand != 'R')
	{
		Why = std::format("{}: the side it leaves to isn't in its record", type);
		return layout::line_id::none;
	}
	auto const place{place_of(Network, Record)};
	if (false == place.has_value())
	{
		Why = std::format("{}: its start lies on no line of the domain, along it", type);
		return layout::line_id::none;
	}
	// bent as its record says, the line under it bent so
	auto const *line{Network.find(place->line)};
	auto const catalogued{layout::turnout_type_of(type)};
	if (line == nullptr || false == catalogued.has_value())
	{
		Why = std::format("{}: not a type the domain lays", type);
		return layout::line_id::none;
	}
	if (auto const curvature{std::abs(line->solved.curvature(std::clamp(place->chainage + place->direction * 0.5 * catalogued->length, 0.0, line->solved.length)))};
	    (Record.main_radius == 0.0) != (curvature < 1e-6) || (Record.main_radius != 0.0 && std::abs(1.0 / curvature - std::abs(Record.main_radius)) > 0.05 * std::abs(Record.main_radius)))
	{
		Why = std::format("{}: bent to R {:.0f} m as written, where its line runs at R {:.0f} m", type, Record.main_radius, curvature > 1e-9 ? 1.0 / curvature : 0.0);
		return layout::line_id::none;
	}
	layout::model model{Network};
	// the store writes R where the diverging end lies to the positive cross of the direction (switch_store::classify), the side of
	// hand 1 of the domain, whose curvature above 0 turns that way
	auto const made{model.execute(layout::insert_turnout{place->line, place->chainage, type, Record.hand == 'R' ? 1 : -1, place->direction}, layout::edit_policy::no_new_block)};
	if (false == made.done)
	{
		Why = type + ":";
		for (auto const &reason : made.reasons)
			Why += " " + reason + ";";
		return layout::line_id::none;
	}
	Network = model.state();
	return Network.find(made.turnouts.front())->main;
}

// the switches of the blocks of //$r lines made turnouts: each one which became one a record of its own with its main track, the rest kept
// as it was in the block, why not with it
void migrate_switches(document &Project, std::vector<switch_block> const &Blocks, std::vector<std::string> &Notes)
{
	// from the last block on, the records of one put in place of it
	for (auto block{Blocks.rbegin()}; block != Blocks.rend(); ++block)
	{
		std::vector<std::string> kept;
		std::vector<std::string> whys;
		std::vector<legacy_record> made;
		for (auto const &text : block->lines)
		{
			auto const records{editor_records::read_switches({text}, block->context, null_handle)};
			if (records.empty())
			{
				kept.push_back(text);
				continue;
			}
			std::string why;
			auto const main{switch_turnout(Project.network, records.front(), why)};
			if (main == layout::line_id::none)
			{
				kept.push_back(text);
				whys.push_back(std::format("{}: {}", records.front().name, why));
				continue;
			}
			made.push_back({'r', block->file, main, {}, {text}});
			Notes.push_back(std::format("{}: switch {} became turnout {}", block->file, records.front().name, layout::number(Project.network.find(main)->turnout)));
		}
		auto &legacy{Project.legacy};
		auto const at{legacy.begin() + static_cast<std::ptrdiff_t>(block->legacy)};
		auto const switches_left{std::ranges::any_of(kept, [&](std::string const &Text) { return false == editor_records::read_switches({Text}, block->context, null_handle).empty(); })};
		if (made.empty() || switches_left)
		{
			at->lines = kept;
			for (auto const &why : whys)
				at->why += (at->why.empty() ? "" : "; ") + why;
			if (false == whys.empty())
				Notes.push_back(std::format("{}: switches kept as they were: {}", block->file, at->why));
			legacy.insert(at + 1, made.begin(), made.end());
		}
		else
		{
			// nothing but the comments left of the block: they go with the first switch which became a turnout
			made.front().lines.insert(made.front().lines.begin(), kept.begin(), kept.end());
			*at = made.front();
			legacy.insert(at + 1, made.begin() + 1, made.end());
		}
	}
}

// what in the design the domain hasn't a place for, or lays otherwise; empty if nothing
std::string unfit(alignment_candidate const &Candidate)
{
	if (false == Candidate.entry.has_value())
		return "a record which can't be read";
	auto const &entry{*Candidate.entry};
	if (false == Candidate.result.valid)
		return "a design the editor can't lay" + (Candidate.result.errors.empty() ? std::string{} : ": " + Candidate.result.errors.front());
	if (false == entry.whole())
		return "a design kept for a part of its line";
	for (auto const &vertex : entry.design.vertices)
	{
		if (vertex.compound)
			return "a compound curve";
		if (vertex.spirals)
			return "two transition curves with no arc between them";
		if (vertex.own_ramps())
			return "cant ramps of its own, not along the transitions";
		if (vertex.reverse_turn)
			return "a curve turning the longer way";
	}
	if (entry.design.start_held || entry.design.end_held)
		return "a curve going on from the diverging track of a switch";
	if ((entry.design.start_curved && entry.design.start_radius <= 0.0) || (entry.design.end_curved && entry.design.end_radius <= 0.0))
		return "a curve going on from an adjoining curve of no radius";
	if (Candidate.result.vertices.size() != entry.design.vertices.size())
		return "a design whose vertices don't match its curves";
	return {};
}

// the line the design is in the domain, laid between its ends as nodes would hold them
struct laid_line
{
	layout::line_shape shape;
	layout::end_condition start;
	layout::end_condition end;
	layout::solved_line solved;
};

laid_line lay(alignment_candidate const &Candidate, bool const Graded)
{
	auto const &design{Candidate.entry->design};
	laid_line result;
	for (std::size_t i = 0; i < design.vertices.size(); ++i)
	{
		auto const &source{design.vertices[i]};
		layout::vertex vertex;
		vertex.point = Candidate.result.vertices[i];
		vertex.radius = source.radius;
		vertex.transition_in = source.transition_in;
		vertex.transition_out = source.transition_out;
		vertex.cant = source.cant;
		result.shape.vertices.push_back(vertex);
	}
	result.shape.transition = design.shape == alignment::transition_shape::clothoid ? layout::transition_shape::clothoid : layout::transition_shape::cubic_parabola;
	result.shape.ramp = layout::ramp_shape::linear;
	result.start.position = design.start;
	result.end.position = design.end;
	if (Graded)
	{
		result.shape.grades = Candidate.grades;
		result.start.position.y = Candidate.start_height;
		result.end.position.y = Candidate.end_height;
	}
	// a curve going on from the adjoining track: the curvature and the cant of it as the line runs, the side it turns to giving the sign
	if (design.start_curved)
	{
		result.start.continues = true;
		result.start.curvature = design.start_turn / design.start_radius;
		result.start.cant = design.start_cant * design.start_turn;
	}
	if (design.end_curved)
	{
		result.end.continues = true;
		result.end.curvature = design.end_turn / design.end_radius;
		result.end.cant = design.end_cant * design.end_turn;
	}
	result.solved = layout::solve(result.shape, result.start, result.end);
	return result;
}

// why the line laid isn't the design, empty if it is
std::string differs(alignment_candidate const &Candidate, laid_line const &Line)
{
	if (false == Line.solved.valid())
		return "the domain can't lay it" + (Line.solved.errors.empty() ? std::string{} : ": " + Line.solved.errors.front());
	if (auto const difference{Line.solved.length - Candidate.result.length}; std::abs(difference) > kLength)
		return std::format("the domain lays it {:.1f} mm {}", std::abs(difference) * 1000.0, difference > 0.0 ? "longer" : "shorter");
	return {};
}

// the grade line along the design: its breaks and the heights of its ends, or why it isn't one
std::string grade_line(alignment_candidate &Candidate, editor_records::grade_profile const &Profile)
{
	auto const &design{Candidate.entry->design};
	auto const close_by = [](glm::dvec3 const &A, glm::dvec3 const &B) { return glm::distance(plan_of(A), plan_of(B)) <= kEnds; };
	bool reversed{false};
	if (close_by(Profile.start, design.start) && close_by(Profile.end, design.end))
		reversed = false;
	else if (close_by(Profile.start, design.end) && close_by(Profile.end, design.start))
		reversed = true;
	else
		return "-";
	if (std::abs(Profile.length - Candidate.result.length) > kEnds)
		return "-";
	auto const &points{Profile.line.points};
	if (points.size() < 2 || std::abs(points.front().chainage) > kEnds || std::abs(points.back().chainage - Profile.length) > kEnds)
		return "a grade line which doesn't reach the ends of its line";
	std::vector<layout::grade_break> grades;
	for (std::size_t i = 1; i + 1 < points.size(); ++i)
	{
		auto const &point{points[i]};
		if (point.radius <= 0.0)
			return std::format("a break of the grade with no vertical curve at {:.1f} m", point.chainage);
		grades.emplace_back(reversed ? Profile.length - point.chainage : point.chainage, point.elevation, point.radius);
	}
	if (reversed)
		std::ranges::reverse(grades);
	Candidate.grades = std::move(grades);
	Candidate.start_height = reversed ? points.back().elevation : points.front().elevation;
	Candidate.end_height = reversed ? points.front().elevation : points.back().elevation;
	return {};
}

double angle(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return std::atan2(std::abs(A.x * B.y - A.y * B.x), glm::dot(A, B));
}

// the free ends at the two nodes joined at the one kept, where the lines run on from one another
void join_nodes(layout::network &Network, node_id const Kept, node_id const Gone, std::vector<std::string> &Notes)
{
	auto const *a{Network.find(Kept)};
	auto const *b{Network.find(Gone)};
	// each node joined once: one which holds two ends now, or is gone, isn't loose any more
	if (a == nullptr || b == nullptr || a->ends.size() != 1 || b->ends.size() != 1 || b->ends.front().line == a->ends.front().line || glm::distance(a->position, b->position) > kJoint)
		return;
	auto const along{glm::dot(a->heading, b->heading) >= 0.0};
	auto moved{b->ends.front()};
	moved.sense = along ? moved.sense : -moved.sense;
	auto const turn{angle(a->heading, along ? b->heading : -b->heading)};
	if (moved.side() == a->ends.front().side() || turn > kKink)
		return;
	if (turn > kHeading)
		Notes.push_back(std::format("node {}: the ends of lines {} and {} joined there turn by {:.2g} rad", layout::number(Kept), layout::number(a->ends.front().line), layout::number(moved.line), turn));
	layout::transaction change{Network};
	change.change(Kept).ends.push_back(moved);
	auto &line{change.change(moved.line)};
	(moved.end == layout::line_end::start ? line.start : line.end) = Kept;
	change.erase(Gone);
	layout::settle(change);
}

// the free ends of the lines at one place joined at a node, where they run on from one another: the free nodes swept along x, each
// pair close enough looked at once
void join_ends(layout::network &Network, std::vector<std::string> &Notes)
{
	std::vector<std::pair<double, node_id>> loose;
	for (auto const &[id, node] : Network.nodes())
		if (node.ends.size() == 1)
			loose.emplace_back(node.position.x, id);
	std::ranges::sort(loose);
	for (std::size_t i = 0; i < loose.size(); ++i)
		for (std::size_t j = i + 1; j < loose.size() && loose[j].first - loose[i].first <= kJoint; ++j)
			join_nodes(Network, std::min(loose[i].second, loose[j].second), std::max(loose[i].second, loose[j].second), Notes);
}

// what the lines of the files hold for the domain, each with the record it's kept as
struct candidates
{
	std::vector<alignment_candidate> alignments;
	std::vector<profile_candidate> profiles;
	std::vector<switch_block> switches;
};

void collect_alignments(marked_file const &File, std::vector<std::string> const &Lines, document &Project, candidates &Into)
{
	for (auto &record : records_of(Lines, "alignment"))
	{
		alignment_candidate candidate;
		candidate.legacy = Project.legacy.size();
		if (auto entries{editor_records::read_alignments(record, File.context, null_handle)}; false == entries.empty())
		{
			candidate.entry = std::move(entries.front());
			candidate.result = alignment::compute(candidate.entry->design);
		}
		Project.legacy.emplace_back('h', File.file, layout::line_id::none, std::string{}, std::move(record));
		Into.alignments.push_back(std::move(candidate));
	}
}

void collect_profiles(marked_file const &File, std::vector<std::string> const &Lines, document &Project, candidates &Into)
{
	for (auto &record : records_of(Lines, "profile"))
	{
		profile_candidate candidate;
		candidate.legacy = Project.legacy.size();
		if (auto entries{editor_records::read_profiles(record, File.context, null_handle)}; false == entries.empty())
			candidate.entry = std::move(entries.front());
		else
			candidate.why = "a record which can't be read";
		Project.legacy.emplace_back('p', File.file, layout::line_id::none, std::string{}, std::move(record));
		Into.profiles.push_back(std::move(candidate));
	}
}

// the lines of the file kept as they were, each kind of them; the alignments and the grade lines one by one
void collect(marked_file const &File, document &Project, candidates &Into)
{
	for (auto const mark : kept_marks)
	{
		auto const found{File.lines.find(mark)};
		if (found == File.lines.end() || found->second.empty())
			continue;
		auto const &lines{found->second};
		if (mark == 'h')
			collect_alignments(File, lines, Project, Into);
		else if (mark == 'p')
			collect_profiles(File, lines, Project, Into);
		else
		{
			if (mark == 'r')
				Into.switches.emplace_back(Project.legacy.size(), File.file, File.context, lines);
			Project.legacy.emplace_back(mark, File.file, layout::line_id::none, std::string{}, lines);
		}
	}
}

// the lines of the file which aren't taken, told
void tell_left(marked_file const &File, std::vector<std::string> &Notes)
{
	for (auto const &[mark, lines] : File.lines)
	{
		if (passed_marks.find(mark) != std::string_view::npos)
			Notes.push_back(std::format("{}: the //${} lines are the editor's own, not the tracks: left in the scenery file", File.file, mark));
		else if (kept_marks.find(mark) == std::string_view::npos)
			Notes.push_back(std::format("{}: the //${} lines aren't known: left in the scenery file", File.file, mark));
	}
}

// the grade line, the one of the index, given to the first alignment it runs along, or why it isn't
void match_profile(profile_candidate &Profile, std::size_t const Index, std::vector<alignment_candidate> &Alignments)
{
	if (false == Profile.entry.has_value())
		return;
	for (auto &candidate : Alignments)
	{
		if (false == candidate.why.empty() || candidate.profile.has_value())
			continue;
		auto const why{grade_line(candidate, *Profile.entry)};
		if (why == "-")
			continue;
		if (why.empty())
			candidate.profile = Index;
		else
			Profile.why = why;
		return;
	}
	Profile.why = "along no line of an alignment taken into the project";
}

// the design laid as the domain lays it, with its grade line where that can be; none where it comes out otherwise, why told then
std::optional<laid_line> lay_design(alignment_candidate &Candidate, std::vector<profile_candidate> &Profiles)
{
	auto line{lay(Candidate, Candidate.profile.has_value())};
	auto why{differs(Candidate, line)};
	if (false == why.empty() && Candidate.profile.has_value())
	{
		// laid with no grade line of its own then, the grade line kept as it was
		Profiles[*Candidate.profile].why = "the line can't be laid with it: " + why;
		Candidate.profile.reset();
		line = lay(Candidate, false);
		why = differs(Candidate, line);
	}
	if (why.empty())
		return line;
	Candidate.why = why;
	return std::nullopt;
}

// a node of its own at the end of the line
layout::node node_at(layout::network &Network, layout::end_condition const &At, glm::dvec2 const &Heading, layout::end_ref const &End)
{
	layout::node result;
	result.id = Network.new_node();
	result.position = At.position;
	result.heading = Heading;
	result.curvature = At.curvature;
	result.cant = At.cant;
	result.ends.push_back(End);
	return result;
}

// the line put into the network between two nodes of its own
layout::line_id add_line(layout::network &Network, laid_line const &Line, alignment_store::record const &Entry)
{
	layout::transaction change{Network};
	auto const id{Network.new_line()};
	auto first{node_at(Network, Line.start, Line.solved.start.heading, {id, layout::line_end::start, 1})};
	auto last{node_at(Network, Line.end, Line.solved.end.heading, {id, layout::line_end::end, 1})};
	layout::line laid;
	laid.id = id;
	laid.start = first.id;
	laid.end = last.id;
	laid.shape = Line.shape;
	for (auto &vertex : laid.shape.vertices)
		vertex.id = Network.new_vertex();
	laid.start_continues = Line.start.continues;
	laid.end_continues = Line.end.continues;
	laid.chainage_start = Entry.origin;
	laid.category.vmax = Entry.design.speed;
	change.add(std::move(first));
	change.add(std::move(last));
	change.add(std::move(laid));
	layout::settle(change);
	return id;
}

// the records which didn't become lines, why put with each
template <class Candidate> void tell_kept(std::vector<Candidate> const &Candidates, std::string_view const What, document &Project, std::vector<std::string> &Notes)
{
	for (auto const &candidate : Candidates)
	{
		if (candidate.why.empty())
			continue;
		auto &record{Project.legacy[candidate.legacy]};
		record.why = candidate.why;
		Notes.push_back(std::format("{}: {} kept as it was: {}", record.file, What, candidate.why));
	}
}

} // namespace

std::map<char, std::vector<std::string>> marked_lines(std::string_view const Text)
{
	std::map<char, std::vector<std::string>> result;
	std::size_t at{0};
	while (at < Text.size())
	{
		auto end{Text.find('\n', at)};
		end = (end == std::string_view::npos ? Text.size() : end);
		auto line{Text.substr(at, end - at)};
		at = end + 1;
		auto const first{line.find_first_not_of(" \t")};
		if (first == std::string_view::npos)
			continue;
		line.remove_prefix(first);
		while (false == line.empty() && (line.back() == '\r' || line.back() == '\n'))
			line.remove_suffix(1);
		if (line.size() < 4 || false == line.starts_with("//$") || (line.size() > 4 && line[4] != ' ' && line[4] != '\t'))
			continue;
		auto mark{line[3]};
		auto text{line.substr(4)};
		auto const begin{text.find_first_not_of(" \t")};
		text = (begin == std::string_view::npos ? std::string_view{} : text.substr(begin));
		if (auto const moved{std::ranges::find_if(moved_marks, [&](moved_mark const &Moved) { return Moved.before == mark; })}; moved != moved_marks.end())
			mark = (first_word(text) == moved->word || text.starts_with(moved->note)) ? moved->now : '\0';
		else if (false == editor_line(mark, text))
			mark = '\0';
		if (mark != '\0')
			result[mark].emplace_back(text);
	}
	return result;
}

migration migrate(std::vector<marked_file> const &Files, norms::area_map const &Areas)
{
	migration result;
	auto &project{result.project};
	project.network.areas = Areas;
	candidates found;
	for (auto const &file : Files)
	{
		collect(file, project, found);
		tell_left(file, result.notes);
	}

	// what of the designs the domain lays as the editor laid them, the grade lines along them
	for (auto &candidate : found.alignments)
		candidate.why = unfit(candidate);
	for (std::size_t p = 0; p < found.profiles.size(); ++p)
		match_profile(found.profiles[p], p, found.alignments);

	// the lines and their nodes
	for (auto &candidate : found.alignments)
	{
		if (false == candidate.why.empty())
			continue;
		auto const line{lay_design(candidate, found.profiles)};
		if (false == line.has_value())
			continue;
		auto const id{add_line(project.network, *line, *candidate.entry)};
		project.legacy[candidate.legacy].line = id;
		if (candidate.profile.has_value())
			project.legacy[found.profiles[*candidate.profile].legacy].line = id;
	}
	join_ends(project.network, result.notes);

	tell_kept(found.alignments, "an alignment", project, result.notes);
	tell_kept(found.profiles, "a grade line", project, result.notes);
	// the switches on the lines made of the alignments become their turnouts (E5)
	migrate_switches(project, found.switches, result.notes);
	return result;
}

std::vector<marked_file> marked_files(scenery_text::source_folder const &Folder, std::string const &Map)
{
	std::vector<marked_file> result;
	scenery_text::read_options options;
	options.map = Map;
	options.keep = [](std::string_view, std::string_view) { return false; };
	auto const scenery{scenery_text::read(Folder, Map, options)};
	for (auto const &file : scenery.files)
	{
		if (file.missing || file.skipped || std::ranges::any_of(result, [&](marked_file const &Marked) { return scenery_text::same_file(Marked.file, file.name); }))
			continue;
		// the templates (*.inc) are a part of the layer including them, their own lines are the descriptions (//$e)
		if (scenery_text::lowered(file.name).ends_with(".inc"))
			continue;
		auto const text{Folder.text(file.name)};
		auto lines{marked_lines(text.value_or(std::string{}))};
		if (lines.empty())
			continue;
		result.emplace_back(file.name, file.context, std::move(lines));
	}
	return result;
}

opened open_project(scenery_text::source_folder const &Folder, std::string const &Map, std::string_view const Kept, norms::area_map const &Areas)
{
	opened result;
	std::optional<project_setup::setup> setup;
	if (false == Kept.empty())
	{
		result.project = read(Kept);
		// one with the assumptions of the project alone, no line ever laid in it: the //$ lines are taken into it now
		if (false == result.project.project.has_value() || result.project.project->network.handed() != layout::network::handed_out{} || false == result.project.project->legacy.empty())
			return result;
		setup = result.project.project->setup;
		result.project = {};
	}
	auto made{migrate(marked_files(Folder, Map), Areas)};
	if (setup.has_value())
	{
		made.project.setup = setup;
		made.project.network.areas.scenery = setup->profile;
	}
	result.notes = std::move(made.notes);
	result.migrated = false == made.project.network.lines().empty() || false == made.project.network.nodes().empty();
	if (result.migrated)
		// as it's read from now on
		result.project = read(write(made.project));
	else
		result.project.project = std::move(made.project);
	return result;
}

} // namespace project
