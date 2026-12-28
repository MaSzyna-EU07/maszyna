/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the events and the records of a package in eu07-package's document (tools/package/packagedocument.h): each an edit of the run it is in

#include "stdafx.h"
#include "tools/package/packagedocument.h"

#include <algorithm>
#include <format>
#include <iterator>
#include <map>
#include <optional>
#include <ranges>
#include <set>
#include <utility>

#include "utilities/utilities.h"

namespace package_tool {

namespace {

bool blank(char const letter) {
	return letter == ' ' || letter == '\t';
}

// the bytes a statement takes away from its run: with the blanks ahead of it on its line, and the rest of its line, when the line holds
// nothing else
std::pair<std::size_t, std::size_t> lineOf(std::string_view const text, std::size_t begin, std::size_t end) {
	auto start{begin};
	while (start > 0 && blank(text[start - 1]))
		--start;
	auto stop{end};
	while (stop < text.size() && blank(text[stop]))
		++stop;
	if (stop < text.size() && text[stop] == '\r')
		++stop;
	if (stop < text.size() && text[stop] == '\n')
		++stop;
	if (auto const ownLine{(start == 0 || text[start - 1] == '\n') && (stop == text.size() || text[stop - 1] == '\n')}; ownLine) {
		begin = start;
		end = stop;
	}
	return {begin, end};
}

// the start of the last line ahead of the end when it closes the origin or the scale the run's opening began (endscale, endorigin),
// none otherwise
std::optional<std::size_t> closingLine(std::string_view const text, std::size_t const end) {
	if (end == 0)
		return std::nullopt;
	auto const last{text.find_last_not_of(" \t\r\n", end - 1)};
	if (last == std::string_view::npos)
		return std::nullopt;
	auto const lineEnd{text.rfind('\n', last)};
	auto const begin{lineEnd == std::string_view::npos ? 0 : lineEnd + 1};
	auto line{text.substr(begin, last + 1 - begin)};
	line.remove_prefix(std::min(line.size(), line.find_first_not_of(" \t")));
	if (line == "endscale" || line == "endorigin")
		return begin;
	return std::nullopt;
}

bool separating(char const letter) {
	return blank(letter) || letter == '\r' || letter == '\n' || letter == ';';
}

// where the deletion of the record from Begin to End begins: past the whole comments which start on the line of the statement before
// it (endevent // about a), which stay there, and the line end after them; never past the start of its own statement, nor into a
// comment it doesn't take whole
std::size_t deletionBegin(std::string_view const text, std::size_t const begin, std::size_t const end) {
	auto const lineStart{text.substr(0, begin).rfind('\n')};
	if (auto const from{lineStart == std::string_view::npos ? 0 : lineStart + 1}; text.substr(from, begin - from).find_first_not_of(" \t\r") == std::string_view::npos)
		return begin;
	auto kept{begin};
	auto at{begin};
	while (at < end) {
		if (blank(text[at]) || text[at] == '\r') {
			++at;
			continue;
		}
		if (text[at] == '\n')
			return at + 1;
		auto close{std::string_view::npos};
		if (auto const rest{text.substr(at, end - at)}; rest.starts_with("//"))
			close = std::min(text.find('\n', at), end);
		else if (rest.starts_with("/*")) {
			if (auto const closing{text.find("*/", at + 2)}; closing != std::string_view::npos && closing + 2 <= end)
				close = closing + 2;
		}
		if (close == std::string_view::npos)
			return kept;
		kept = close;
		at = close;
	}
	return kept;
}

// where a new statement goes in the run: ahead of the lines closing its origin and its scale, so that the statement is read with the
// transformation of the run as its other statements are (putvalues adds the origin to its place)
std::size_t insertionPoint(std::string_view const text) {
	auto end{text.size()};
	auto begin{closingLine(text, end)};
	while (begin.has_value()) {
		end = *begin;
		begin = closingLine(text, end);
	}
	return end;
}

// bytes which end a word written right before them: a separator or a comment
bool apart(std::string_view const bytes) {
	return separating(bytes.front()) || bytes.starts_with("//") || bytes.starts_with("/*");
}

} // namespace

std::vector<EventSource> Document::runSources() const {
	std::vector<EventSource> sources;
	std::size_t runs{0};
	if (m_kind == FileKind::package)
		runs = m_package.runs.size();
	else if (m_kind == FileKind::region)
		runs = m_regionFile.runs.size();
	for (std::size_t run = 0; run < runs; ++run)
		sources.emplace_back(run, runText(run), HoldsRecords() ? &runPieces(run) : nullptr);
	return sources;
}

EventIndex const &Document::Events() const {
	if (m_events.has_value())
		return *m_events;
	return m_events.emplace(runSources());
}

std::string Document::RunLabel(std::size_t const run) const {
	if (m_kind == FileKind::region)
		return std::format("run {}", m_regionFile.runs[run].index);
	auto const region{std::ranges::find_if(m_regions, [run](RegionEntry const &entry) { return std::ranges::find(entry.runs, run) != entry.runs.end(); })};
	return region == m_regions.end() ? std::format("run {}", run) : std::format("run {}, {}", run, region->name);
}

std::string Document::EventText(std::size_t const event) const {
	auto const &entry{Events().Events()[event]};
	auto const text{std::string_view{runText(entry.source)}.substr(entry.statement.begin, entry.statement.end - entry.statement.begin)};
	// as an edit of the run decides it (Edit()), by the text of the run as it was opened
	return isCp1250(originalRun(entry.source)) ? Cp1250ToUtf8(text) : std::string{text};
}

std::string Document::ShownName(std::string_view const bytes) const {
	return IsDataUtf8(bytes) ? std::string{bytes} : Cp1250ToUtf8(bytes);
}

std::string Document::runEditRefusal(std::size_t const run) const {
	if (false == m_readOnly.empty())
		return m_readOnly;
	return runReadOnly(run);
}

std::vector<world_source_record::Piece> const &Document::runPieces(std::size_t const run) const {
	auto const edited{m_pieceEdits.find(run)};
	return edited == m_pieceEdits.end() ? m_package.runs[run].pieces : edited->second;
}

void Document::setPieces(std::size_t const run, std::vector<world_source_record::Piece> pieces) {
	auto text{world_source_record::Text(pieces)};
	if (pieces == m_package.runs[run].pieces)
		m_pieceEdits.erase(run);
	else
		m_pieceEdits[run] = std::move(pieces);
	setRun(run, std::move(text));
	// a record may change with its text the same (a number of another spelling reads the same): an edit all the same
	if (m_pieceEdits.contains(run))
		m_runEdits.try_emplace(run, m_package.runs[run].text);
	m_originalTexts.reset();
}

std::string Document::replaceInPieces(std::size_t const run, std::vector<RunChange> const &changes) {
	world_source_prefab::OnlyDefinitions const own{ownDefinitions()};
	std::vector<world_source_record::Piece> result;
	std::size_t offset{0};
	auto next{changes.begin()};
	for (auto const &piece : runPieces(run)) {
		auto const size{TextSize(piece)};
		auto const first{next};
		while (next != changes.end() && next->begin >= offset && (next->begin < offset + size || size == 0) && next->end <= offset + size)
			++next;
		if (first == next)
			result.push_back(piece);
		else {
			// the piece as its text with the edits in it, made into pieces again: a record of a record, an instance of a directive
			auto text{world_source_record::Text({piece})};
			for (auto const &change : std::ranges::subrange{first, next} | std::views::reverse)
				text.replace(change.begin - offset, change.end - change.begin, change.bytes);
			auto made{piecesOf(text)};
			std::ranges::move(made, std::back_inserter(result));
		}
		offset += size;
	}
	if (next != changes.end())
		return "the text isn't of one object of the package";
	setPieces(run, std::move(result));
	return {};
}

std::string Document::replaceInRun(std::size_t const run, std::size_t const begin, std::size_t const end, std::string_view const bytes) {
	return replaceInRun(run, {{begin, end, std::string{bytes}}});
}

std::string Document::replaceInRun(std::size_t const run, std::vector<RunChange> const &changes) {
	if (HoldsRecords())
		return replaceInPieces(run, changes);
	auto text{runText(run)};
	// from the last one, so that the places of the others stay
	for (auto const &change : changes | std::views::reverse)
		text.replace(change.begin, change.end - change.begin, change.bytes);
	setRun(run, std::move(text));
	return {};
}

void Document::separate(std::vector<world_source_record::Piece> const &pieces, std::size_t const place, world_source_record::Record &record) {
	// the last piece ahead with any text
	std::string before;
	auto at{place};
	while (at > 0 && before.empty()) {
		--at;
		before = world_source_record::Text({pieces[at]});
	}
	auto const joined{false == before.empty() && false == separating(before.back()) && (record.lead.empty() || false == apart(record.lead))};
	if (joined || (EndsInLineComment(before) && false == record.lead.starts_with('\n') && false == record.lead.starts_with("\r\n")))
		record.lead.insert(0, "\n");
}

std::size_t Document::insertRecord(std::size_t const run, world_source_record::Record record) {
	auto pieces{runPieces(run)};
	// ahead of the pieces closing the transformations of the run, whose text is past the point a new statement goes to
	auto const point{insertionPoint(runText(run))};
	std::size_t offset{0};
	std::size_t place{0};
	while (place < pieces.size() && offset + TextSize(pieces[place]) <= point)
		offset += TextSize(pieces[place++]);
	if (place < pieces.size() && point > offset) {
		// the point is within a piece: a text is split there, a record with its closing line in its lead stays after the new one
		if (auto &piece{pieces[place]}; false == piece.record.has_value() && false == piece.instance.has_value()) {
			world_source_record::Piece rest;
			rest.text = piece.text.substr(point - offset);
			piece.text.resize(point - offset);
			pieces.insert(pieces.begin() + static_cast<std::ptrdiff_t>(++place), std::move(rest));
		}
	}
	// a line of its own: after the end of the line ahead, and with one after it
	if (auto const before{world_source_record::Text({pieces.begin(), pieces.begin() + static_cast<std::ptrdiff_t>(place)})}; false == before.empty() && false == before.ends_with('\n') && false == record.lead.starts_with('\n'))
		record.lead.insert(0, "\n");
	auto const after{place < pieces.size() ? world_source_record::Text({pieces[place]}) : std::string{}};
	world_source_record::Piece made;
	made.record = std::move(record);
	pieces.insert(pieces.begin() + static_cast<std::ptrdiff_t>(place), std::move(made));
	if (false == after.starts_with('\n') && false == after.starts_with("\r\n")) {
		world_source_record::Piece lineEnd;
		lineEnd.text = "\n";
		pieces.insert(pieces.begin() + static_cast<std::ptrdiff_t>(place) + 1, std::move(lineEnd));
	}
	setPieces(run, std::move(pieces));
	return place;
}

void Document::setRun(std::size_t const run, std::string text) {
	if (text == originalRun(run))
		m_runEdits.erase(run);
	else
		m_runEdits[run] = std::move(text);
	m_originalTexts.reset();
	m_events.reset();
	m_records.reset();
	m_prefabs.reset();
}

std::string Document::checkedStatement(std::size_t const run, std::string_view const statement, std::string &bytes, std::vector<std::string> &warnings) const {
	if (auto const failure{editedBytes(originalRun(run), statement, bytes)}; false == failure.empty())
		return failure;
	if (world_source::HoldsRunMark(bytes))
		return "a line starting with //$x is the mark of the runs: read from the text form, it would start a run";
	auto const check{CheckEvent(bytes)};
	if (false == check.refusal.empty())
		return std::format("the game's parser of the events doesn't take it: {}", check.refusal);
	for (auto const &name : check.names) {
		if (name != "none" && false == Events().Knows(name))
			warnings.push_back(std::format("\"{}\" is no event or node of this package (it may be in another one, or made by an include)", ShownName(name)));
	}
	return {};
}

std::string Document::EditEvent(std::size_t const event, std::string_view const statement, std::vector<std::string> &warnings) {
	auto const entry{Events().Events()[event]};
	if (auto const refusal{runEditRefusal(entry.source)}; false == refusal.empty())
		return refusal;
	std::string bytes;
	if (auto const failure{checkedStatement(entry.source, statement, bytes, warnings)}; false == failure.empty())
		return failure;
	auto const &text{runText(entry.source)};
	// a comment to the end of the line closing the statement would take in what follows it on its line
	if (auto const after{std::string_view{text}.substr(entry.statement.end)}; EndsInLineComment(bytes) && false == after.empty() && false == after.starts_with('\n') && false == after.starts_with("\r\n"))
		bytes += '\n';
	return replaceInRun(entry.source, entry.statement.begin, entry.statement.end, bytes);
}

std::string Document::AddEvent(std::string_view const statement, std::vector<std::string> &warnings, std::size_t &added) {
	if (m_kind != FileKind::package)
		return "events are added to a package";
	// first the run of the first node of the logic the statement names (as the window has it, or in Windows-1250), then the last run of
	// the logic: a tile of the surroundings is read only as the camera comes near, and an event in it wouldn't be there at the start
	std::optional<std::size_t> run;
	for (auto const &name : CheckEvent(statement).names) {
		std::string cp1250;
		std::size_t source{0};
		auto const found{Events().NodeSource(name, source) || (Utf8ToCp1250(name, cp1250) && Events().NodeSource(cp1250, source))};
		if (found && false == m_package.runs[source].surroundings) {
			run = source;
			break;
		}
	}
	if (false == run.has_value()) {
		auto const logic{std::ranges::find_if(m_package.runs.rbegin(), m_package.runs.rend(), [](world_source::run const &part) { return false == part.surroundings; })};
		if (logic == m_package.runs.rend())
			return "the package has no run of the logic to put an event in";
		run = static_cast<std::size_t>(m_package.runs.rend() - logic) - 1;
	}
	if (auto const refusal{runEditRefusal(*run)}; false == refusal.empty())
		return refusal;
	std::string bytes;
	if (auto const failure{checkedStatement(*run, statement, bytes, warnings)}; false == failure.empty())
		return failure;
	auto const check{CheckEvent(bytes)};
	if (auto const &events{Events().Events()}; std::ranges::any_of(events, [&check](EventEntry const &entry) { return entry.statement.name == check.name; }))
		warnings.push_back(std::format("an event \"{}\" is there already: the events of a repeated name run one after another", ShownName(check.name)));
	auto const &text{runText(*run)};
	auto const place{insertionPoint(text)};
	std::string_view const lineEnd{place > 0 && text[place - 1] != '\n' ? "\n" : ""};
	if (auto const failure{addText(*run, place, std::format("{}{}\n", lineEnd, bytes))}; false == failure.empty())
		return failure;
	// its place among the events of the package read anew
	auto const begin{place + lineEnd.size()};
	auto const &events{Events().Events()};
	auto const entry{std::ranges::find_if(events, [run, begin, &bytes](EventEntry const &event) {
		return event.source == *run && event.statement.begin >= begin && event.statement.begin < begin + bytes.size();
	})};
	added = static_cast<std::size_t>(entry - events.begin());
	return {};
}

std::string Document::DeleteEvent(std::size_t const event) {
	auto const entry{Events().Events()[event]};
	if (auto const refusal{runEditRefusal(entry.source)}; false == refusal.empty())
		return refusal;
	if (HoldsRecords()) {
		auto const &records{Records().Records()};
		if (auto const record{std::ranges::find_if(records, [&entry](RecordEntry const &each) { return each.source == entry.source && each.begin <= entry.statement.begin && entry.statement.end <= each.end; })};
		    record != records.end())
			return DeleteRecord(static_cast<std::size_t>(record - records.begin()));
		return replaceInRun(entry.source, entry.statement.begin, entry.statement.end, {});
	}
	auto text{runText(entry.source)};
	auto const [begin, end]{lineOf(text, entry.statement.begin, entry.statement.end)};
	text.erase(begin, end - begin);
	setRun(entry.source, std::move(text));
	return {};
}

RecordIndex const &Document::Records() const {
	if (m_records.has_value())
		return *m_records;
	return m_records.emplace(runSources());
}

world_source_record::Record Document::ShownRecord(std::size_t const record) const {
	auto const &entry{Records().Records()[record]};
	auto shown{entry.record};
	if (isCp1250(originalRun(entry.source)))
		ConvertWords(shown, [](std::string &word) {
			word = Cp1250ToUtf8(word);
			return true;
		});
	return shown;
}

std::vector<std::string> Document::UnknownReferences(world_source_record::Record const &record) const {
	std::vector<std::string> unknown;
	for (auto const &[refers, name] : NamesReferred(record)) {
		// what no object of a package is: a circuit is there by its name alone, a profile is a file
		if (refers == "isolated circuit" || refers == "rail profile")
			continue;
		auto const lower{world_source_record::Lowered(name)};
		std::string cp1250;
		if (auto const known{[this](std::string const &word) { return Records().Knows(word) || Events().Knows(word); }}; lower == "none" || known(lower) || (Utf8ToCp1250(lower, cp1250) && known(cp1250)))
			continue;
		unknown.push_back(std::format("\"{}\" ({}) is no record, event or node of this package (it may be in another one, or made by an include)", name, refers));
	}
	return unknown;
}

std::string Document::NamedKind(std::string_view const name) const {
	auto const kindOf{[this](std::string const &word) {
		if (auto const record{Records().Find(word)}; record.has_value())
			return RecordKind(Records().Records()[*record].record);
		return Events().KindOf(word);
	}};
	auto const lower{world_source_record::Lowered(name)};
	if (auto kind{kindOf(lower)}; false == kind.empty())
		return kind;
	std::string cp1250;
	return Utf8ToCp1250(lower, cp1250) ? kindOf(cp1250) : std::string{};
}

std::vector<EventCaller> Document::OtherCallers(std::size_t const record) const {
	auto const &name{Records().Records()[record].name};
	if (name.empty())
		return {};
	auto callers{Events().Callers(world_source_record::Lowered(name))};
	// an event which is a record is among the records referring to it already
	auto const referrers{Records().Referrers(record)};
	std::erase_if(callers, [this, &referrers](EventCaller const &caller) {
		if (false == caller.kind.starts_with("event"))
			return false;
		auto const found{Records().Find(caller.name)};
		return found.has_value() && std::ranges::find(referrers, *found) != referrers.end();
	});
	return callers;
}

std::string Document::checkedRecord(std::size_t const run, world_source_record::Record const &record, std::string &bytes, std::vector<std::string> &warnings) const {
	if (auto const failure{world_source_record::Check(record)}; false == failure.empty())
		return std::format("the record isn't as its form has it: {}", failure);
	auto mended{record};
	if (auto failure{MendComments(mended.lead)}; false == failure.empty())
		return failure;
	if (auto const failure{editedBytes(originalRun(run), world_source_record::Statement(mended), bytes)}; false == failure.empty())
		return failure;
	if (world_source::HoldsRunMark(bytes))
		return "a line starting with //$x is the mark of the runs: read from the text form, it would start a run";
	// as the game reads it: this record alone, with no other text (the end word or an include as the value of a field)
	if (auto const read{piecesOf(bytes)};
	    std::ranges::count_if(read, [&record](world_source_record::Piece const &piece) { return piece.record.has_value() && piece.record->type == record.type; }) != 1
	    || std::ranges::any_of(read, [](world_source_record::Piece const &piece) { return piece.instance.has_value() || GameReads(piece.text); }))
		return "a value of it would end the statement early, or start another one";
	warnings = UnknownReferences(record);
	return {};
}

std::string Document::encodedRecord(std::size_t const run, world_source_record::Record &record) const {
	if (auto fault{MendComments(record.lead)}; false == fault.empty())
		return fault;
	std::string failure;
	auto const converted{ConvertWords(record, [this, run, &failure](std::string &word) {
		std::string bytes;
		failure = editedBytes(originalRun(run), word, bytes);
		if (false == failure.empty())
			return false;
		word = std::move(bytes);
		return true;
	})};
	return converted ? std::string{} : failure;
}

std::string Document::addText(std::size_t const run, std::size_t const place, std::string_view const bytes) {
	if (false == HoldsRecords())
		return replaceInRun(run, place, place, bytes);
	auto made{world_source_record::RecordPieces(bytes)};
	auto const record{std::ranges::find_if(made, [](world_source_record::Piece const &piece) { return piece.record.has_value(); })};
	if (record == made.end())
		return "the game can't keep this statement as an object";
	insertRecord(run, std::move(*record->record));
	return {};
}

std::string Document::EditRecord(std::size_t const record, world_source_record::Record const &edited, std::vector<std::string> &warnings) {
	auto const entry{Records().Records()[record]};
	if (false == m_readOnly.empty())
		return m_readOnly;
	std::string bytes;
	if (auto const failure{checkedRecord(entry.source, edited, bytes, warnings)}; false == failure.empty())
		return failure;
	if (entry.piece.has_value()) {
		auto written{edited};
		if (auto const failure{encodedRecord(entry.source, written)}; false == failure.empty())
			return failure;
		auto pieces{runPieces(entry.source)};
		separate(pieces, *entry.piece, written);
		// a piece of its own: what the one before kept beside the record is of its statement
		world_source_record::Piece made;
		made.record = std::move(written);
		pieces[*entry.piece] = std::move(made);
		setPieces(entry.source, std::move(pieces));
		return {};
	}
	auto text{runText(entry.source)};
	if (auto const after{std::string_view{text}.substr(entry.end)}; EndsInLineComment(bytes) && false == after.empty() && false == after.starts_with('\n') && false == after.starts_with("\r\n"))
		bytes += '\n';
	// the statement apart from the one before it, where its lead was empty or was taken away; a comment ending the word before it, as a
	// lead glued to an end word does (WordEnd()), stays where it was
	if (entry.begin > 0 && false == separating(text[entry.begin - 1]) && (bytes.empty() || false == apart(bytes)))
		bytes.insert(0, "\n");
	text.replace(entry.begin, entry.end - entry.begin, bytes);
	setRun(entry.source, std::move(text));
	return {};
}

std::string Document::AddRecord(world_source_record::Record const &record, std::vector<std::string> &warnings, std::size_t &added) {
	if (m_kind != FileKind::package)
		return "records are added to a package";
	if (false == m_readOnly.empty())
		return m_readOnly;
	auto const logic{std::ranges::find_if(m_package.runs.rbegin(), m_package.runs.rend(), [](world_source::run const &part) { return false == part.surroundings; })};
	if (logic == m_package.runs.rend())
		return "the package has no run of the logic to put a record in";
	auto const run{static_cast<std::size_t>(m_package.runs.rend() - logic) - 1};
	std::string bytes;
	if (auto const failure{checkedRecord(run, record, bytes, warnings)}; false == failure.empty())
		return failure;
	if (auto const name{RecordName(record)}; false == name.empty() && Records().Knows(name))
		warnings.push_back(std::format("a record \"{}\" is there already", name));
	if (HoldsRecords()) {
		auto written{record};
		if (auto const failure{encodedRecord(run, written)}; false == failure.empty())
			return failure;
		auto const piece{insertRecord(run, std::move(written))};
		auto const &made{Records().Records()};
		added = static_cast<std::size_t>(std::ranges::find_if(made, [run, piece](RecordEntry const &each) { return each.source == run && each.piece == piece; }) - made.begin());
		return {};
	}
	auto text{runText(run)};
	auto const place{insertionPoint(text)};
	std::string_view const lineEnd{place > 0 && text[place - 1] != '\n' ? "\n" : ""};
	text.insert(place, std::format("{}{}\n", lineEnd, bytes));
	setRun(run, std::move(text));
	auto const begin{place + lineEnd.size()};
	auto const &records{Records().Records()};
	auto const entry{std::ranges::find_if(records, [run, begin, &bytes](RecordEntry const &made) { return made.source == run && made.end > begin && made.begin <= begin + bytes.size(); })};
	added = static_cast<std::size_t>(entry - records.begin());
	return {};
}

std::string Document::DeleteRecord(std::size_t const record) {
	auto const entry{Records().Records()[record]};
	if (false == m_readOnly.empty())
		return m_readOnly;
	if (entry.piece.has_value()) {
		auto pieces{runPieces(entry.source)};
		// what stands on the line of the statement before it (endevent // about a) stays there
		auto const &text{runText(entry.source)};
		world_source_record::Piece before;
		before.text = text.substr(entry.begin, deletionBegin(text, entry.begin, entry.end) - entry.begin);
		if (before.text.find_first_not_of(" \t\r\n;") != std::string::npos) {
			pieces[*entry.piece] = std::move(before);
		}
		else
			pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(*entry.piece));
		setPieces(entry.source, std::move(pieces));
		return {};
	}
	auto text{runText(entry.source)};
	auto const [begin, end]{lineOf(text, deletionBegin(text, entry.begin, entry.end), entry.end)};
	text.erase(begin, end - begin);
	setRun(entry.source, std::move(text));
	return {};
}

std::filesystem::path Document::SceneryFolder() const {
	if (m_kind == FileKind::prefab)
		return SceneryFolderOf(m_path.parent_path());
	return m_kind == FileKind::package ? SceneryFolderOf(m_folder) : std::filesystem::path{};
}

PrefabIndex const &Document::Prefabs() const {
	if (m_prefabs.has_value())
		return *m_prefabs;
	// the templates of the instances are found by the definitions the package names (FindTemplate())
	world_source_prefab::OnlyDefinitions const own{ownDefinitions()};
	return m_prefabs.emplace(runSources(), SceneryFolder());
}

std::string Document::RepointInstance(std::size_t const instance, std::uint64_t const definition, std::string_view const name) {
	return RepointInstances({instance}, definition, name);
}

std::string Document::RepointInstances(std::vector<std::size_t> const &instances, std::uint64_t const definition, std::string_view const name) {
	if (false == m_readOnly.empty())
		return m_readOnly;
	if (m_kind != FileKind::package || m_packageFile.version < world_source_binary::prefab_version)
		return std::format("a package of version {} keeps its templates as their files: an instance names a definition of its own in a package of version {} or newer", m_packageFile.version, world_source_binary::prefab_version);
	std::map<std::size_t, std::vector<RunChange>> changes;
	std::set<std::string, std::less<>> files;
	for (auto const instance : instances) {
		auto const &entry{Prefabs().Instances()[instance]};
		auto const file{name.empty() ? VariantFile(entry.file, definition) : std::string{name}};
		auto directive{DirectiveText(file, entry.parameters)};
		if (directive.empty())
			return "the directive can't be written with one space between its words (a value of white space, a ;, a quote or a comment)";
		files.insert(file);
		changes[entry.source].emplace_back(entry.begin, entry.end, std::move(directive));
	}
	// a name stands for one definition: the first noted would be written for every use of it
	auto const own{ownDefinitions()};
	for (auto const &file : files) {
		auto const named{own.find(world_source_prefab::NotedName(file))};
		if (auto const noted{named == own.end() ? world_source_prefab::Noted(file) : std::optional{named->second}}; noted.has_value() && *noted != definition)
			return "another template has this name";
	}
	for (auto const &file : files) {
		if (own.contains(world_source_prefab::NotedName(file)))
			continue;
		world_source_prefab::Note(file, definition);
		m_repointed.emplace_back(file, definition);
	}
	for (auto &[run, ofRun] : changes) {
		std::ranges::sort(ofRun, {}, &RunChange::begin);
		if (auto failure{replaceInRun(run, ofRun)}; false == failure.empty())
			return failure;
	}
	return {};
}

std::string Document::EditInstance(std::size_t const instance, std::vector<std::string> const &parameters) {
	auto const entry{Prefabs().Instances()[instance]};
	if (false == m_readOnly.empty())
		return m_readOnly;
	std::vector<std::string> values;
	for (auto const &parameter : parameters) {
		std::string bytes;
		if (auto const failure{editedBytes(originalRun(entry.source), parameter, bytes)}; false == failure.empty())
			return failure;
		values.push_back(std::move(bytes));
	}
	auto const directive{DirectiveText(entry.file, values)};
	if (directive.empty())
		return "a value is no word of a directive (white space, a ;, a quote or a comment in it, end, include, or none)";
	return replaceInRun(entry.source, entry.begin, entry.end, directive);
}

} // namespace package_tool
