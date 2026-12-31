/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagecommands.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cctype>
#include <cstddef>
#include <exception>
#include <format>
#include <fstream>
#include <iterator>
#include <ranges>
#include <string_view>
#include <system_error>
#include <utility>

#include "tools/package/packagedocument.h"
#include "tools/package/packagescript.h"
#include "utilities/parser.h"
#include "world/scenarioindex.h"
#include "world/worldcache.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

namespace package_tool {

namespace {

namespace fs = std::filesystem;

// what makes the text form of a package unable to hold its runs: a line of a run starting with the mark of the runs, or a run which
// doesn't end with a line end ahead of another run of its region file, which would then start inside its last line
std::string textFormRefusal(world_source::package const &package) {
	if (false == package.model.empty())
		return "it holds the model of its tracks, which the text form can't";
	for (std::size_t index = 0; index < package.runs.size(); ++index) {
		auto const &part{package.runs[index]};
		if (world_source::HoldsRunMark(part.text))
			return std::format("the run {} holds a line starting with //$x, which the text form takes for the start of a run", index);
		if (part.layer.find('\n') != std::string::npos)
			return std::format("the file of the map of the run {} holds a line end", index);
		if (part.text.ends_with('\n') || part.text.empty())
			continue;
		auto const later{std::ranges::find_if(package.runs.begin() + static_cast<std::ptrdiff_t>(index) + 1, package.runs.end(),
		                                      [&part](world_source::run const &other) { return other.region == part.region && other.surroundings == part.surroundings; })};
		if (later != package.runs.end())
			return std::format("the run {} doesn't end with a line end, and the text form would join it with the run after it", index);
	}
	return {};
}

// the package as read back from the folder written: the same runs and header, or the reason why not
std::string checkWritten(fs::path const &folder, world_source::package const &written) {
	world_source::package back;
	if (auto const failure{world_source::ReadPackage(folder.string(), back)}; false == failure.empty())
		return std::format("the package written can't be read back: {}", failure);
	// as the writer writes it since 22.12.2026: no key, the text it stands for with "\n"
	if (back.runs != written.runs || back.stands_for != world_source::LfLineEnds(written.stands_for) || back.files != written.files || back.source != written.source
	    || back.key != 0)
		return "the package written doesn't read back the same";
	return {};
}

// the folder written into: a new or an empty one, as the writer removes what else it finds in logic/ and surroundings/ there; one
// which isn't empty only by force, copied first to <out>.previous with its package file as package.eu07.bak: not <out>.bak, the
// name of the editor's copy of a package file, and with no package file the editor (world_source_patch::ScenarioPackages()) would
// take for a package
std::string checkOut(fs::path const &out, bool const force) {
	std::error_code error;
	if (false == fs::exists(out, error))
		return {};
	if (false == fs::is_directory(out, error))
		return std::format("\"{}\" is a file, not a folder", PathText(out));
	if (fs::is_empty(out, error) && !error)
		return {};
	if (false == force)
		return std::format(R"(the folder "{}" isn't empty, and the package written there would take the place of what is in it: give a new or an empty folder, )"
		                   R"(or --force, which copies it to "{}.previous" first)",
		                   PathText(out), PathText(out));
	auto backup{out};
	backup += ".previous";
	if (fs::exists(backup, error))
		return std::format("\"{}\" is there already: move it away first", PathText(backup));
	fs::copy(out, backup, fs::copy_options::recursive, error);
	if (error)
		return std::format(R"("{}" can't be copied to "{}": {})", PathText(out), PathText(backup), error.message());
	if (fs::exists(backup / "package.eu07", error))
		fs::rename(backup / "package.eu07", backup / "package.eu07.bak", error);
	if (error)
		return std::format("the package file in \"{}\" can't be renamed: {}", PathText(backup), error.message());
	return {};
}

std::string convert(fs::path const &from, fs::path const &out, bool const binary, bool const force) {
	std::error_code error;
	if (fs::exists(out, error) && fs::equivalent(from, out, error))
		return "the folder written can't be the folder read";
	if (false == fs::is_regular_file(from / "package.eu07", error))
		return std::format("\"{}\" is not a package folder: it has no package.eu07", PathText(from));
	world_source::package package;
	if (auto const failure{world_source::ReadPackage(from.string(), package)}; false == failure.empty())
		return std::format("\"{}\" can't be read: {}", PathText(from), failure);
	if (package.binary == binary)
		return std::format("\"{}\" is of the {} form already", PathText(from), binary ? "binary" : "text");
	if (auto const failure{binary ? std::string{} : textFormRefusal(package)}; false == failure.empty())
		return failure;
	if (auto const failure{checkOut(out, force)}; false == failure.empty())
		return failure;
	package.binary = binary;
	if (auto const failure{world_source::write(out.string(), package)}; false == failure.empty())
		return failure;
	// the key of the run of the package which was there, kept apart, would let a compile take the package written for it
	if (auto const key{KeyFileOf(out)}; force && false == key.empty()) {
		std::error_code removed;
		fs::remove(key, removed);
	}
	return checkWritten(out, package);
}

int fail(std::ostream &errors, std::string_view const text) {
	errors << "eu07-package: " << text << '\n';
	return 1;
}

int usage(std::ostream &errors) {
	errors << HelpText();
	return 2;
}

int show(std::vector<std::string> const &arguments, bool const cat, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	Document document;
	if (auto const failure{document.Open(PathOf(arguments[1]))}; false == failure.empty())
		return fail(errors, failure);
	out << (cat ? document.Cat() : document.Describe());
	return 0;
}

// the events of a package, one a line: name, type, where, and why the game's parser doesn't take one; those of a filter only, if given
int listEvents(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2 && arguments.size() != 3)
		return usage(errors);
	Document document;
	if (auto const failure{document.Open(PathOf(arguments[1]))}; false == failure.empty())
		return fail(errors, failure);
	auto const &index{document.Events()};
	for (auto const event : index.Filter(arguments.size() == 3 ? arguments[2] : std::string{})) {
		auto const &entry{index.Events()[event]};
		out << std::format("{}\t{}\t{}", entry.statement.name, entry.statement.type, document.RunLabel(entry.source));
		if (false == entry.check.refusal.empty())
			out << std::format("\tnot taken: {}", entry.check.refusal);
		out << '\n';
	}
	return 0;
}

// the kinds of the files of the sceneries which hold statements the game reads; the .mat, .fiz, .mmd and the .txt timetables stay text
constexpr std::array<std::string_view, 5> statementKinds{".scn", ".scm", ".ctr", ".inc", ".txtf"};

// whether the file holds statements a script is made of: those above but the terrain files, which are numbers
bool holdsStatements(fs::path const &path) {
	auto extension{PathText(path.extension())};
	std::ranges::transform(extension, extension.begin(), [](unsigned char const letter) { return static_cast<char>(std::tolower(letter)); });
	return extension != ".txtf" && std::ranges::find(statementKinds, extension) != statementKinds.end();
}

// the words the parser reads in the text
std::size_t parsedWords(std::string const &text) {
	cParser parser{text, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	std::size_t count{0};
	while (false == parser.getToken<std::string>(false).empty())
		++count;
	return count;
}

// the file into the census of its kind
void countFile(fs::path const &path, KindCensus &kind) {
	std::ifstream file{path, std::ios_base::binary};
	std::string const text{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::RecordPieces(text, PathText(path), world_source_record::TextEnd::file, world_source_record::TextStart::file)};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	++kind.files;
	for (auto const &piece : pieces) {
		if (piece.record.has_value())
			++kind.records;
		else
			kind.words += parsedWords(piece.text);
	}
	for (auto const &[statement, count] : census.untyped)
		kind.left[statement] += count;
	for (auto const &[reason, count] : census.kept)
		kind.left[reason] += count;
	if (std::ranges::count(world_source_record::Text(pieces), '\n') != std::ranges::count(text, '\n'))
		++kind.lines;
}

// the census of the files of the statements of the folder and its folders, the text left in them: the exit code 0 where there is none
char const *severityText(Severity const severity) {
	using enum Severity;
	if (severity == error)
		return "error";
	return severity == warning ? "warning" : "note";
}

// the count of the problems of the severity
std::size_t &countOf(ScriptReport &report, Severity const severity) {
	using enum Severity;
	if (severity == error)
		return report.errors;
	return severity == warning ? report.warnings : report.notes;
}

// what is wrong in the text, which the file of the name stands for, into the report
void checkText(std::string const &name, std::string text, ScriptReport &report) {
	Script script;
	script.SetText(std::move(text));
	script.CheckAll();
	for (auto const &problem : script.Problems()) {
		auto const line{script.LineOf(problem.begin)};
		++countOf(report, problem.severity);
		report.text += std::format("{}:{}:{}: {}: {}\n", name, line + 1, problem.begin - script.LineStart(line) + 1, severityText(problem.severity), problem.message);
	}
}

// a file of statements, or one of the source of the world format, by the text it stands for (eu07-package cat)
void checkFile(fs::path const &path, ScriptReport &report) {
	auto const unreadable{[&path, &report](std::string_view const reason) {
		++report.unreadable;
		report.text += std::format("{}: error: it can't be read: {}\n", PathText(path), reason);
	}};
	if (path.extension() != ".eu07") {
		std::ifstream file{path, std::ios_base::binary};
		if (false == file.is_open()) {
			unreadable("the file can't be opened");
			return;
		}
		std::string bytes{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
		++report.files;
		checkText(PathText(path), IsDataUtf8(bytes) ? std::move(bytes) : Cp1250ToUtf8(bytes), report);
		return;
	}
	Document document;
	if (auto const failure{document.Open(path)}; false == failure.empty()) {
		unreadable(failure);
		return;
	}
	if (false == document.Problem().empty()) {
		unreadable(document.Problem());
		return;
	}
	// neither the binary form nor the text of a package or of an index
	if (document.Kind() == FileKind::text) {
		unreadable("it is no file of the source of the world format");
		return;
	}
	if (document.HoldsScript()) {
		++report.files;
		checkText(PathText(path), document.NodeText(document.Nodes().back()), report);
		return;
	}
	for (auto const &node : document.Nodes()) {
		if (node.type != NodeType::regionFile)
			continue;
		++report.files;
		checkText(document.Kind() == FileKind::package ? PathText(document.Folder() / fs::path{document.Regions()[node.index].name}) : PathText(path), document.NodeText(node), report);
	}
}

// whether the file of a folder is checked: one of statements, a stored one, a definition of a prefab, a package by its package file, which
// has its regions
bool isChecked(fs::path const &path) {
	if (path.extension() != ".eu07")
		return holdsStatements(path);
	std::error_code error;
	auto const inPackage{[&error](fs::path const &folder) { return fs::exists(folder / "package.eu07", error); }};
	// the region of the number 0 has the name of the file of a package too, in the folder logic/
	if (path.filename() == "package.eu07")
		return path.parent_path().filename() != "logic";
	return false == inPackage(path.parent_path()) && false == inPackage(path.parent_path().parent_path());
}

// what is wrong in the statements of the file or of the folder: the exit code 1 where the game doesn't read one as it is written
int checkCommand(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	auto const path{PathOf(arguments[1])};
	if (std::error_code error; false == fs::exists(path, error))
		return fail(errors, std::format("\"{}\" isn't there", PathText(path)));
	auto const report{CheckScripts(path)};
	out << report.text << std::format("files: {}, errors: {}, warnings: {}, notes: {}\n", report.files, report.errors, report.warnings, report.notes);
	if (report.unreadable > 0)
		out << std::format("not read: {}\n", report.unreadable);
	return report.errors == 0 && report.unreadable == 0 ? 0 : 1;
}

int censusCommand(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	auto const folder{PathOf(arguments[1])};
	if (std::error_code error; false == fs::is_directory(folder, error))
		return fail(errors, std::format("\"{}\" isn't a folder", PathText(folder)));
	auto const census{CountText(folder)};
	out << CensusText(census);
	return std::ranges::all_of(census, [](auto const &kind) { return kind.second.words == 0 && kind.second.lines == 0; }) ? 0 : 1;
}

int scanCommand(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	auto const folder{PathOf(arguments[1])};
	if (std::error_code error; false == fs::is_directory(folder, error))
		return fail(errors, std::format("\"{}\" isn't a folder", PathText(folder)));
	auto const scan{FindStatementText(folder)};
	out << BinaryTextReport(scan);
	return scan.found.empty() && scan.unreadable.empty() ? 0 : 1;
}

// the text with its comments as spaces, in one pass as the parser reads them: a line one to the line end, a block one to its end, either passed over
// inside the other, and both passed over inside a quoted word ("http://x"), which the parser reads to its closing quote
void blankComments(std::string &text) {
	std::size_t at{0};
	while (at + 1 < text.size()) {
		if (text[at] == '"') {
			at = std::min(text.find('"', at + 1), text.size() - 1) + 1;
			continue;
		}
		if (text[at] != '/' || (text[at + 1] != '/' && text[at + 1] != '*')) {
			++at;
			continue;
		}
		std::size_t end{0};
		if (text[at + 1] == '/')
			end = std::min(text.find_first_of("\r\n", at), text.size());
		else if (auto const close{text.find("*/", at + 2)}; close != std::string::npos)
			end = close + 2;
		else
			end = text.size();
		std::fill(text.begin() + static_cast<std::ptrdiff_t>(at), text.begin() + static_cast<std::ptrdiff_t>(end), ' ');
		at = end;
	}
}

bool partOfWord(char const letter) {
	return std::isalnum(static_cast<unsigned char>(letter)) != 0 || letter == '_';
}

// whether the text in lower case holds the word as a word of its own
bool holdsWord(std::string_view const text, std::string_view const word) {
	for (auto at{text.find(word)}; at != std::string_view::npos; at = text.find(word, at + 1)) {
		if ((at == 0 || false == partOfWord(text[at - 1])) && (at + word.size() == text.size() || false == partOfWord(text[at + word.size()])))
			return true;
	}
	return false;
}

// the first end word of a statement (world_source_prefab::IsEndWord()) in the text in lower case, as a word of its own; empty where
// there is none
std::string endWordIn(std::string_view const text) {
	for (auto at{text.find("end")}; at != std::string_view::npos; at = text.find("end", at + 1)) {
		if (at > 0 && partOfWord(text[at - 1]))
			continue;
		auto length{std::size_t{0}};
		while (at + length < text.size() && partOfWord(text[at + length]))
			++length;
		if (auto const word{text.substr(at, length)}; world_source_prefab::IsEndWord(word))
			return std::string{word};
	}
	return {};
}

// the texts of a definition of a prefab (its file named by its name): the template of version 6, the pieces of text of the body of
// one of records
std::string definitionTexts(fs::path const &file, std::string_view const packed, std::vector<std::string> &texts) {
	auto const stem{PathText(file.stem())};
	std::uint64_t name{0};
	if (auto const [end, error]{std::from_chars(stem.data(), stem.data() + stem.size(), name, 16)}; error != std::errc{} || end != stem.data() + stem.size())
		return "its file isn't named by the name of a definition";
	world_source_prefab::Definition definition;
	if (auto failure{world_source_prefab::Unpack(packed, name, definition)}; false == failure.empty())
		return failure;
	if (definition.body.empty()) {
		texts.push_back(std::move(definition.bytes));
		return {};
	}
	std::vector<world_source_record::Piece> pieces;
	if (auto failure{world_source_prefab_records::UnpackBody(definition.body, pieces)}; false == failure.empty())
		return failure;
	for (auto &piece : pieces) {
		if (false == piece.record.has_value() && false == piece.instance.has_value())
			texts.push_back(std::move(piece.text));
	}
	return {};
}

// the texts the file holds as text (world_source::HeldTexts(), definitionTexts()), their comments passed over, searched for an end word
// of a statement: a statement the file holds as text, not as a record
void scanFile(fs::path const &file, BinaryText &scan) {
	std::string bytes;
	if (false == world_source::ReadBytes(file.string(), bytes) || false == world_source_binary::IsBinary(bytes) || bytes.size() < world_source_binary::header_size)
		return;
	auto const type{world_cache::four_cc(bytes[4], bytes[5], bytes[6], bytes[7])};
	std::vector<std::string> texts;
	auto failure{type == world_source_prefab::definition_type ? definitionTexts(file, bytes, texts) : world_source::HeldTexts(bytes, texts)};
	auto const version{world_source_binary::HeaderVersion(bytes, type)};
	if (failure.empty() && false == version.has_value())
		failure = "its header can't be read";
	if (false == failure.empty()) {
		scan.unreadable.emplace_back(file, std::move(failure));
		return;
	}
	auto const kind{std::format("{} v{}", std::string_view{bytes}.substr(4, 4), *version)};
	++scan.kinds[kind];
	// each file listed once: the first text with an end word, the first with an include directive
	auto ended{false};
	auto included{false};
	for (auto &text : texts) {
		blankComments(text);
		std::ranges::transform(text, text.begin(), [](unsigned char const letter) { return static_cast<char>(std::tolower(letter)); });
		if (auto word{endWordIn(text)}; false == ended && false == word.empty()) {
			scan.found.emplace_back(file, kind, std::move(word));
			ended = true;
		}
		if (false == included && holdsWord(text, "include")) {
			scan.includes.emplace_back(file, kind, "include");
			included = true;
		}
	}
}

int convertCommand(std::vector<std::string> arguments, bool const binary, std::ostream &out, std::ostream &errors) {
	auto const force{std::erase(arguments, std::string{"--force"}) > 0};
	if (arguments.size() != 3)
		return usage(errors);
	auto const from{PathOf(arguments[1])};
	auto const to{PathOf(arguments[2])};
	try {
		auto const failure{binary ? PackPackage(from, to, force) : UnpackPackage(from, to, force)};
		if (false == failure.empty())
			return fail(errors, failure);
	}
	catch (std::exception const &failure) {
		return fail(errors, failure.what());
	}
	out << std::format("{} \"{}\" into \"{}\".\n", binary ? "Packed" : "Unpacked", PathText(from), PathText(to));
	return 0;
}

} // namespace

fs::path PathOf(std::string_view const argument) {
	return fs::path{std::u8string{argument.begin(), argument.end()}};
}

fs::path ExportFolder(fs::path const &package) {
	auto const scenery{SceneryFolderOf(package)};
	auto name{package.filename()};
	name += ".scm";
	if (scenery.empty())
		return package.parent_path() / name;
	return (scenery / "exported" / package.parent_path().lexically_relative(scenery / "source") / name).lexically_normal();
}

std::string UnpackPackage(fs::path const &package, fs::path const &out, bool const force) {
	return convert(package, out, false, force);
}

std::string PackPackage(fs::path const &text, fs::path const &out, bool const force) {
	return convert(text, out, true, force);
}

ScriptReport CheckScripts(fs::path const &path) {
	world_source_checks::Register();
	ScriptReport report;
	std::error_code error;
	if (false == fs::is_directory(path, error)) {
		checkFile(path, report);
		return report;
	}
	fs::recursive_directory_iterator entry{path, fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		if (entry->is_regular_file(error) && isChecked(entry->path()))
			checkFile(entry->path(), report);
		entry.increment(error);
	}
	if (error) {
		++report.unreadable;
		report.text += std::format("{}: error: its files can't all be listed: {}\n", PathText(path), error.message());
	}
	return report;
}

TextCensus CountText(fs::path const &folder) {
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	TextCensus census;
	std::error_code error;
	fs::recursive_directory_iterator entry{folder, fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		if (entry->is_regular_file(error)) {
			auto extension{PathText(entry->path().extension())};
			std::ranges::transform(extension, extension.begin(), [](unsigned char const letter) { return static_cast<char>(std::tolower(letter)); });
			if (std::ranges::find(statementKinds, extension) != statementKinds.end())
				countFile(entry->path(), census[extension]);
		}
		entry.increment(error);
	}
	return census;
}

std::string CensusText(TextCensus const &census) {
	std::string text{"kind\tfiles\trecords\twords left as text\tfiles whose lines differ\n"};
	std::size_t words{0};
	for (auto const &[kind, counts] : census) {
		text += std::format("{}\t{}\t{}\t{}\t{}\n", kind, counts.files, counts.records, counts.words, counts.lines);
		std::vector<std::pair<std::size_t, std::string_view>> left;
		for (auto const &[statement, count] : counts.left)
			left.emplace_back(count, statement);
		std::ranges::sort(left, std::ranges::greater{});
		for (auto const &[count, statement] : left)
			text += std::format("\t{}\t{}\n", count, statement);
		words += counts.words;
	}
	text += std::format("words left as text: {}\n", words);
	return text;
}

BinaryText FindStatementText(fs::path const &folder) {
	BinaryText scan;
	std::error_code error;
	fs::recursive_directory_iterator entry{folder, fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		if (entry->is_regular_file(error) && entry->path().extension() == ".eu07")
			scanFile(entry->path(), scan);
		entry.increment(error);
	}
	std::ranges::sort(scan.found, {}, &StatementText::file);
	std::ranges::sort(scan.includes, {}, &StatementText::file);
	return scan;
}

namespace {

// eu07-package store: the scenario file into the binary format, beside it
int storeCommand(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	fs::path const file{arguments[1]};
	std::string text;
	if (false == world_source::ReadBytes(file.string(), text))
		return fail(errors, std::format("\"{}\" can't be read", PathText(file)));
	auto folder{file.has_parent_path() ? file.parent_path().generic_string() : std::string{"."}};
	folder += '/';
	auto const name{file.filename().generic_string()};
	if (std::error_code error; fs::exists(world_source::StoredFileName(folder, folder + name), error))
		return fail(errors, std::format("\"{}\" is in the binary format already", PathText(file)));
	if (auto const failure{scenario_index::StoreNew(folder, name, text, {})}; false == failure.empty())
		return fail(errors, failure);
	out << std::format("\"{}\" stored; it is read from there once the text file is gone\n", PathText(file));
	return 0;
}

} // namespace

std::string BinaryTextReport(BinaryText const &scan) {
	std::string text;
	for (auto const &found : scan.found)
		text += std::format("{}\t{}\t{}\n", found.kind, found.word, PathText(found.file));
	for (auto const &[file, failure] : scan.unreadable)
		text += std::format("unreadable\t{}\t{}\n", PathText(file), failure);
	for (auto const &found : scan.includes)
		text += std::format("{}\tinclude as text\t{}\n", found.kind, PathText(found.file));
	text += "kind\tfiles\n";
	for (auto const &[kind, count] : scan.kinds)
		text += std::format("{}\t{}\n", kind, count);
	text += std::format("files holding an include directive as text: {}\n", scan.includes.size());
	text += std::format("files holding the text of statements: {}\n", scan.found.size());
	return text;
}

std::string HelpText() {
	return "eu07-package: shows and edits the files of the source of the world format of MaSzyna (.eu07; docs/world-format-eu07.md, section 13)\n"
	       "\n"
	       "  eu07-package [<file>]              the window: the tree of the file and its texts, a search, the runs of a package, a stored file\n"
	       "                                     and the index of a scenario edited and saved (Ctrl+S) with the game's writer; the events of\n"
	       "                                     a package listed, edited, added and deleted, each read by the game's parser of the events; the\n"
	       "                                     points of a profile of the rails edited, with a preview of its outline\n"
	       "  eu07-package info <file>           what the file is and holds: its kind, the header of the binary form, what a package file says\n"
	       "  eu07-package cat <file>            its text: of a package file what it says and the text it stands for, of a region file its runs\n"
	       "                                     with their marks, of a stored file its bytes; for diffs (git: diff.eu07.textconv)\n"
	       "  eu07-package events <file> [<text>]  the events of a package (or of a region file): name, type, run, and why the game's parser\n"
	       "                                     doesn't take one; with a text, those whose name, type or a name they refer to holds it\n"
	       "  eu07-package unpack <package> <out>  the package (its folder) in the text form (versions 3 and 4) into the folder out, a new or\n"
	       "                                     an empty one (--force: one which isn't, copied to <out>.previous first)\n"
	       "  eu07-package pack <text> <out>     a package of the text form in the binary form (version 5): unpacked and packed, the same bytes\n"
	       "  eu07-package check <file or folder>  what is wrong in the statements of a .scn, .scm, .ctr, .inc or .eu07, or of all those of a folder:\n"
	       "                                     <file>:<line>:<column>: error|warning|note: <message>; the exit code 1 with an error\n"
	       "  eu07-package census <folder>       what the records leave as text in the files of the sceneries of the folder and its folders\n"
	       "                                     (.scn, .scm, .ctr, .inc, .txtf), by kind: the words left and the statements they are in;\n"
	       "                                     the exit code 0 where none is left\n"
	       "  eu07-package scan <folder>         the files of the binary form (.eu07) of the folder and its folders whose fields hold the text\n"
	       "                                     of a statement (an end word of one outside the comments), and the files by kind and version;\n"
	       "                                     the exit code 0 where none does: the check of a folder of a scenery before it goes to the SVN\n"
	       "  eu07-package store <scenario.scn>  a scenario file with no packages into the binary format, beside it (source/files/); the text\n"
	       "                                     file stays, and wins as long as it is there\n"
	       "  eu07-package --register            opens the files .eu07 with this program, for this user (HKCU\\Software\\Classes, Windows)\n"
	       "  eu07-package --unregister          takes that back\n"
	       "  eu07-package --help                this text\n"
	       "\n"
	       "A file is one of: package.eu07 of a package folder (binary or text), a region file (logic/*.eu07, surroundings/*.eu07), a stored\n"
	       "file (source/files/**/*.eu07), the index of a scenario (source/*.scenario.eu07), a profile of the rails\n"
	       "(source/railprofiles/*.eu07). A save keeps the first copy of this session of the\n"
	       "files it replaces: those of a package beside its folder (<folder>.backup/<file>.bak), the others beside them (.bak); before a change of the\n"
	       "version in <folder>.format<version>.backup and .format<version>.bak, which no later save replaces. It refuses an edit of a run\n"
	       "the text form couldn't hold (a line starting with //$x, the last line end taken away) and a file changed on the disk since it was\n"
	       "opened; it doesn't check that a node stays in its region.\n";
}

std::optional<int> RunCommand(std::vector<std::string> const &arguments, fs::path const &program, std::ostream &out, std::ostream &errors) {
	if (arguments.empty())
		return std::nullopt;
	auto const &command{arguments.front()};
	if (command == "--help" || command == "-h" || command == "/?") {
		out << HelpText();
		return 0;
	}
	if (command == "info" || command == "cat")
		return show(arguments, command == "cat", out, errors);
	if (command == "events")
		return listEvents(arguments, out, errors);
	if (command == "unpack" || command == "pack")
		return convertCommand(arguments, command == "pack", out, errors);
	if (command == "check")
		return checkCommand(arguments, out, errors);
	if (command == "census")
		return censusCommand(arguments, out, errors);
	if (command == "store")
		return storeCommand(arguments, out, errors);
	if (command == "scan")
		return scanCommand(arguments, out, errors);
	if (command == "--register" || command == "--unregister") {
		if (auto const failure{command == "--register" ? RegisterAssociation(program) : UnregisterAssociation()}; false == failure.empty())
			return fail(errors, failure);
		out << (command == "--register" ? std::format("The files .eu07 open with \"{}\" now.\n", PathText(program)) : std::string{"The files .eu07 aren't opened with eu07-package any more.\n"});
		return 0;
	}
	if (arguments.size() == 1 && false == command.starts_with("-"))
		return std::nullopt;
	return usage(errors);
}

} // namespace package_tool
