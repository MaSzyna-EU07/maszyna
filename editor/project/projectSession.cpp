/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/projectSession.hpp"
#include "editor/project/projectGenerated.hpp"
#include "editor/project/projectMigration.hpp"

#include <algorithm>
#include <iterator>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace project
{

void differences(layout::network const &Before, layout::network const &After, std::set<layout::line_id> &Changed, std::set<layout::line_id> &Removed)
{
	for (auto const &[id, line] : After.lines())
		if (auto const *earlier{Before.find(id)}; earlier == nullptr || false == (*earlier == line))
			Changed.insert(id);
	for (auto const &[id, line] : Before.lines())
		if (After.find(id) == nullptr)
			Removed.insert(id);
}

session::open_result session::open(scenery_text::source_folder const &Folder, std::string const &Map, std::string_view const Kept, norms::area_map const &Areas)
{
	close();
	open_result result;
	auto opened{open_project(Folder, Map, Kept, Areas)};
	result.migrated = opened.migrated;
	result.notes = std::move(opened.notes);
	if (false == opened.project.project.has_value())
	{
		result.error = opened.project.error;
		return result;
	}
	result.notes.insert(result.notes.end(), opened.project.notes.begin(), opened.project.notes.end());
	m_project = std::move(*opened.project.project);
	m_folder = Folder;
	m_map = Map;
	// the tracks written by the generator, as the files have them now: one changed or gone outside the editor marks its line
	result.hand_changes = find_hand_changes(m_project, [this](std::string const &File) { return m_folder.text(File); });
	mark_hand_changes(m_project, result.hand_changes);
	m_model = layout::model{m_project.network};
	m_open = true;
	result.done = true;
	return result;
}

void session::close()
{
	m_open = false;
	m_folder = {};
	m_map.clear();
	m_project = {};
	m_model = {};
	m_done.clear();
	m_undone.clear();
}

session::effect session::trial(layout::command const &Command, layout::edit_policy const Policy) const
{
	effect result;
	layout::model copy{m_model.state()};
	result.outcome = copy.execute(Command, Policy);
	if (result.outcome.done)
		differences(m_model.state(), copy.state(), result.changed, result.removed);
	return result;
}

std::set<layout::line_id> session::hand_changed(effect const &Effect, std::set<layout::line_id> const &Seen) const
{
	std::set<layout::line_id> result;
	for (auto const *lines : {&Effect.changed, &Effect.removed})
		for (auto const line : *lines)
			if (false == may_overwrite(m_project, line) || Seen.contains(line))
				result.insert(line);
	return result;
}

session::applied session::execute(layout::command const &Command, std::set<layout::line_id> const &Overwrite, layout::edit_policy const Policy)
{
	applied result;
	auto const before{m_model.state()};
	result.outcome = m_model.execute(Command, Policy);
	if (false == result.outcome.done)
		return result;
	differences(before, m_model.state(), result.changed, result.removed);
	step kept;
	kept.token = ++m_last_token;
	kept.hand_before = m_project.hand_changed;
	for (auto const line : Overwrite)
		m_project.hand_changed.erase(line);
	kept.hand_after = m_project.hand_changed;
	m_done.push_back(std::move(kept));
	// the model forgets the steps taken back once a command is kept: so do the tokens
	m_undone.clear();
	result.token = m_last_token;
	return result;
}

session::applied session::adopt(std::string Name, layout::network const &Network)
{
	applied result;
	auto const before{m_model.state()};
	result.outcome.done = m_model.adopt(std::move(Name), Network);
	if (false == result.outcome.done)
		return result;
	differences(before, m_model.state(), result.changed, result.removed);
	result.token = ++m_last_token;
	auto &kept{m_done.emplace_back()};
	kept.token = result.token;
	kept.hand_before = m_project.hand_changed;
	kept.hand_after = m_project.hand_changed;
	m_undone.clear();
	return result;
}

bool session::undo(std::uint64_t const Token, effect *Effect)
{
	if (m_done.empty() || m_done.back().token != Token)
		return false;
	auto const before{m_model.state()};
	if (false == m_model.undo())
		return false;
	auto taken{std::move(m_done.back())};
	m_done.pop_back();
	m_project.hand_changed = taken.hand_before;
	if (Effect != nullptr)
	{
		*Effect = {};
		Effect->outcome.done = true;
		differences(before, m_model.state(), Effect->changed, Effect->removed);
	}
	m_undone.push_back(std::move(taken));
	return true;
}

bool session::redo(std::uint64_t const Token, effect *Effect)
{
	if (m_undone.empty() || m_undone.back().token != Token)
		return false;
	auto const before{m_model.state()};
	if (false == m_model.redo())
		return false;
	auto taken{std::move(m_undone.back())};
	m_undone.pop_back();
	m_project.hand_changed = taken.hand_after;
	if (Effect != nullptr)
	{
		*Effect = {};
		Effect->outcome.done = true;
		differences(before, m_model.state(), Effect->changed, Effect->removed);
	}
	m_done.push_back(std::move(taken));
	return true;
}

layout::generated_line session::generate(layout::line_id const Line) const
{
	return layout::generate(m_model.state(), Line, m_options);
}

layout::generated_turnout session::generate(layout::turnout_id const Turnout) const
{
	return layout::generate(m_model.state(), Turnout, m_options);
}

namespace
{

using track_names = std::set<std::pair<std::string, std::string>>; // the kinds and the names

track_names tracks_made(layout::generated_line const &Line)
{
	track_names result;
	for (auto const &piece : Line.pieces)
		result.emplace("track", piece.name);
	return result;
}

// the parts of a turnout, all of them recorded by its main track
track_names tracks_made(layout::generated_turnout const &Turnout)
{
	track_names result;
	for (auto const &part : Turnout.parts)
	{
		if (part.is_switch)
		{
			result.emplace("switch", part.name);
			continue;
		}
		for (auto const &piece : part.pieces[0])
			result.emplace("track", piece.name);
	}
	return result;
}

} // namespace

void session::record_written(layout::line_id const Line, std::vector<written_piece> const &Pieces, std::string_view const File)
{
	auto pieces{Pieces};
	for (auto &piece : pieces)
		if (piece.file.empty())
			piece.file = File;
	record_written(Line, pieces);
}

void session::record_written(layout::line_id const Line, std::vector<written_piece> const &Pieces, std::vector<std::string> const &There)
{
	// the scenery writes only the tracks changed since it was saved: the records of the other tracks the line still has stay as they
	// were, or after a track moved and moved back the line would keep a record of that one track alone, and own only it when opened
	auto const *owner{layout::owner_of(m_model.state(), Line)};
	auto const current{owner != nullptr ? tracks_made(generate(owner->id)) : tracks_made(generate(Line))};
	auto const written_now = [&Pieces](std::string const &Name) { return std::ranges::any_of(Pieces, [&Name](written_piece const &Piece) { return Piece.name == Name; }); };
	std::vector<generated_node> kept;
	for (auto const &node : m_project.generated)
		// the pieces its tracks were cut into too, which the generator doesn't make
		if (node.line == Line && (current.contains({node.kind, node.name}) || std::ranges::find(There, node.name) != There.end()) && false == written_now(node.name))
			kept.push_back(node);
	// the other records of the line, of whatever kind and file, give way to the ones written now
	std::erase_if(m_project.generated, [Line](generated_node const &Node) { return Node.line == Line; });
	for (auto const &piece : Pieces)
	{
		generated_node node;
		node.kind = piece.kind;
		node.name = piece.name;
		node.line = Line;
		node.file = piece.file;
		node.sum = checksum(piece.text);
		m_project.generated.push_back(std::move(node));
	}
	m_project.generated.insert(m_project.generated.end(), kept.begin(), kept.end());
	// along the line, as it takes them when it's opened again
	auto const of_line{std::ranges::stable_partition(m_project.generated, [Line](generated_node const &Node) { return Node.line != Line; })};
	std::ranges::stable_sort(of_line, {}, [&There](generated_node const &Node) { return std::ranges::find(There, Node.name) - There.begin(); });
	// written again by the editor: the author decided
	m_project.hand_changed.erase(Line);
}

void session::mark_hand_changed(layout::line_id const Line)
{
	m_project.hand_changed.insert(Line);
}

std::string session::bytes(std::string &Error)
{
	if (false == m_open)
	{
		Error = "no project is open";
		return {};
	}
	auto const &now{m_model.state()};
	// the tracks of the lines gone went from the scenery with them
	std::erase_if(m_project.generated, [&now](generated_node const &Node) { return now.find(Node.line) == nullptr; });
	for (auto line{m_project.hand_changed.begin()}; line != m_project.hand_changed.end();)
		line = now.find(*line) == nullptr ? m_project.hand_changed.erase(line) : std::next(line);
	m_project.network = now;
	auto result{write(m_project)};
	if (result.empty())
		Error = "it can't be packed";
	return result;
}

void session::setup(project_setup::setup const &Setup)
{
	m_project.setup = Setup;
	m_model.scenery_profile(Setup.profile);
}

} // namespace project
