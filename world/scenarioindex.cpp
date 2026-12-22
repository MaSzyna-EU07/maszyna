/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/scenarioindex.h"

#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/worldsourcebinary.h"

#include <algorithm>
#include <charconv>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <system_error>

namespace scenario_index {

namespace {

// the trainset at whose keyword the parser stands, as the launcher reads it (launcher/scenery_scanner.cpp)
void readTrainset(cParser &parser, std::string_view const file, Trainset &trainset) {
	trainset.file = file;
	trainset.firstLine = static_cast<int>(parser.Line());
	parser.getTokens(4);
	parser >> trainset.name >> trainset.track >> trainset.offset >> trainset.velocity;

	parser.getTokens();
	if (parser.peek() == "reversed") {
		trainset.reversed = true;
		parser.getTokens();
	}
	while (parser.peek() == "node") {
		auto &vehicle{trainset.vehicles.emplace_back()};
		std::string coupling;

		parser.getTokens(2); // range_max, range_min
		parser.getTokens(1, false); // name
		parser >> vehicle.name;

		if (false == parser.expectToken("dynamic"))
			break;

		parser.getTokens(7, false);
		parser >> vehicle.folder >> vehicle.skin >> vehicle.mmd >> vehicle.offset >> vehicle.driver >> coupling >> vehicle.loadCount;

		if (auto const dot{coupling.find('.')}; dot != std::string::npos) {
			vehicle.parameters = coupling.substr(dot + 1);
			coupling.erase(dot);
		}
		std::istringstream couplings{coupling};
		couplings >> vehicle.coupling;

		parser.getTokens();
		if (parser.peek() != "enddynamic") {
			parser >> vehicle.loadType;
			parser.getTokens();
		}
		parser.getTokens();
	}
	trainset.lastLine = static_cast<int>(parser.Line());
}

// the lines of the bytes, split at "\n" as std::getline() splits them, each with its number from 1
std::vector<std::pair<int, std::string_view>> lines(std::string_view const bytes) {
	std::vector<std::pair<int, std::string_view>> result;
	std::size_t start{0};
	while (start < bytes.size()) {
		auto end{bytes.find('\n', start)};
		if (end == std::string_view::npos)
			end = bytes.size();
		result.emplace_back(static_cast<int>(result.size()) + 1, bytes.substr(start, end - start));
		start = end + 1;
	}
	return result;
}

// the files the bytes include plainly (include <file> end, or include <file> at the end), as written
std::vector<std::string> plainIncludes(std::string const &bytes) {
	std::vector<std::string> result;
	cParser parser(bytes, cParser::buffer_TEXT);
	parser.expandIncludes = false;
	while (false == parser.eof()) {
		if (ToLower(parser.getToken<std::string>(false)) != "include")
			continue;
		auto const file{parser.getToken<std::string>(false)};
		if (file.empty())
			break;
		if (auto const next{ToLower(parser.getToken<std::string>(false))}; next == "end" || next.empty())
			result.push_back(file);
	}
	return result;
}

// the statements of the scenario file StarterNG reads, with their tokens as written
std::vector<Statement> statements(std::string const &bytes) {
	std::vector<Statement> result;
	cParser parser(bytes, cParser::buffer_TEXT);
	parser.expandIncludes = false;
	while (false == parser.eof()) {
		auto const keyword{parser.getToken<std::string>(false)};
		auto const lower{ToLower(keyword)};
		if (lower != "time" && lower != "atmo" && lower != "config")
			continue;
		auto &statement{result.emplace_back()};
		statement.line = static_cast<int>(parser.Line());
		statement.text = keyword;
		auto const end{"end" + lower};
		for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
			statement.text += ' ' + token;
			if (ToLower(token) == end)
				break;
		}
	}
	return result;
}

std::string withSlashes(std::string name) {
	std::ranges::replace(name, '\\', '/');
	return name;
}

// whether the names are of the same file, in any case and with either slash, as the game finds the files of the sceneries
bool sameFile(std::string const &left, std::string const &right) {
	return ToLower(withSlashes(left)) == ToLower(withSlashes(right));
}

// the text of the file in the index written before
FileText const *earlierText(Index const *earlier, std::string const &file) {
	if (earlier == nullptr)
		return nullptr;
	auto const found{std::ranges::find_if(earlier->texts, [&file](FileText const &text) { return sameFile(text.file, file); })};
	return found != earlier->texts.end() ? std::to_address(found) : nullptr;
}

std::string formatNumber(float const value) {
	return std::format("{}", value);
}

// the fields of a line split at the tabs, at most count of them: the last takes the rest of the line
std::vector<std::string_view> fields(std::string_view line, std::size_t const count) {
	std::vector<std::string_view> result;
	while (result.size() + 1 < count) {
		auto const tab{line.find('\t')};
		if (tab == std::string_view::npos)
			break;
		result.push_back(line.substr(0, tab));
		line.remove_prefix(tab + 1);
	}
	result.push_back(line);
	return result;
}

template <typename Number> bool parseNumber(std::string_view const text, Number &value) {
	auto const [end, error]{std::from_chars(text.data(), text.data() + text.size(), value)};
	return error == std::errc{} && end == text.data() + text.size();
}

// the state of a reading of the text of an index: where it is, and the trainset its vehicle and description lines go to
struct TextReader {
	std::string_view text;
	std::size_t position{0};
	int lineNumber{0};
	Index &result;

	bool atEnd() const { return position >= text.size(); }

	std::string_view nextLine() {
		auto end{text.find('\n', position)};
		if (end == std::string_view::npos)
			end = text.size();
		auto const line{text.substr(position, end - position)};
		position = end + 1;
		++lineNumber;
		return line;
	}

	std::string failure(std::string_view const what) const { return std::format("line {}: {}", lineNumber, what); }

	std::string readLine(std::string_view line);
	std::string readTrainset(std::vector<std::string_view> const &parts);
	std::string readVehicle(std::vector<std::string_view> const &parts);
	std::string readText(std::vector<std::string_view> const &parts);
	std::string readStored(std::string_view key, std::string_view line);
};

std::string TextReader::readLine(std::string_view const line) {
	if (line.empty() || line.starts_with("//"))
		return {};
	auto const key{line.substr(0, line.find('\t'))};
	if (key == "version") {
		int version{0};
		if (auto const parts{fields(line, 2)}; parts.size() < 2 || false == parseNumber(parts[1], version))
			return failure("a bad version");
		if (version > formatVersion)
			return std::format("the index is of version {}, newer than this build reads ({})", version, formatVersion);
		return {};
	}
	if (key == "scenario") {
		result.scenario = fields(line, 2).back();
		return {};
	}
	if (key == "mark" || key == "statement") {
		auto const parts{fields(line, 3)};
		int number{0};
		if (parts.size() < 3 || false == parseNumber(parts[1], number))
			return failure(std::format("a bad {}", key));
		if (key == "mark")
			result.marks.emplace_back(number, std::string{parts[2]});
		else
			result.statements.emplace_back(number, std::string{parts[2]});
		return {};
	}
	if (key == "held") {
		result.held.emplace_back(fields(line, 2).back());
		return {};
	}
	// storedfiles and stored
	if (key.starts_with("stored"))
		return readStored(key, line);
	if (key == "description") {
		if (result.trainsets.empty())
			return failure("a description of no trainset");
		result.trainsets.back().description = fields(line, 2).back();
		return {};
	}
	if (key == "trainset")
		return readTrainset(fields(line, 9));
	if (key == "vehicle")
		return readVehicle(fields(line, 11));
	if (key == "text")
		return readText(fields(line, 3));
	// a key of a later version of the same format
	return {};
}

// the list of the stored files, which may be empty, then each of them
std::string TextReader::readStored(std::string_view const key, std::string_view const line) {
	if (key == "storedfiles") {
		result.stored.emplace();
		return {};
	}
	if (false == result.stored.has_value())
		return failure("a stored file with no list of them");
	result.stored->emplace_back(fields(line, 2).back());
	return {};
}

std::string TextReader::readTrainset(std::vector<std::string_view> const &parts) {
	auto &trainset{result.trainsets.emplace_back()};
	if (parts.size() < 9 || false == parseNumber(parts[2], trainset.firstLine) || false == parseNumber(parts[3], trainset.lastLine) || false == parseNumber(parts[6], trainset.offset) ||
	    false == parseNumber(parts[7], trainset.velocity) || (parts[8] != "0" && parts[8] != "1"))
		return failure("a bad trainset");
	trainset.file = parts[1];
	trainset.name = parts[4];
	trainset.track = parts[5];
	trainset.reversed = parts[8] == "1";
	return {};
}

std::string TextReader::readVehicle(std::vector<std::string_view> const &parts) {
	if (result.trainsets.empty())
		return failure("a vehicle of no trainset");
	auto &vehicle{result.trainsets.back().vehicles.emplace_back()};
	if (parts.size() < 11 || false == parseNumber(parts[5], vehicle.offset) || false == parseNumber(parts[7], vehicle.coupling) || false == parseNumber(parts[9], vehicle.loadCount))
		return failure("a bad vehicle");
	vehicle.name = parts[1];
	vehicle.folder = parts[2];
	vehicle.skin = parts[3];
	vehicle.mmd = parts[4];
	vehicle.driver = parts[6];
	vehicle.parameters = parts[8];
	vehicle.loadType = parts[10];
	return {};
}

std::string TextReader::readText(std::vector<std::string_view> const &parts) {
	std::size_t size{0};
	if (parts.size() < 3 || false == parseNumber(parts[2], size) || size > text.size() - std::min(position, text.size()))
		return failure("a bad text");
	auto const bytes{text.substr(position, size)};
	result.texts.emplace_back(std::string{parts[1]}, std::string{bytes});
	position += size;
	lineNumber += static_cast<int>(std::ranges::count(bytes, '\n'));
	// the line end after the bytes
	if (position < text.size() && text[position] == '\n')
		++position;
	return {};
}

// the fields of the binary form: a count ahead of each list, lines and counts as uint32, the numbers of the launcher as float32
void writeTrainset(world_source_binary::FieldWriter &fields, Trainset const &trainset) {
	fields.Text(trainset.file);
	fields.U32(static_cast<std::uint32_t>(trainset.firstLine));
	fields.U32(static_cast<std::uint32_t>(trainset.lastLine));
	fields.Text(trainset.name);
	fields.Text(trainset.track);
	fields.F32(trainset.offset);
	fields.F32(trainset.velocity);
	fields.U8(trainset.reversed ? 1 : 0);
	fields.Text(trainset.description);
	fields.U32(static_cast<std::uint32_t>(trainset.vehicles.size()));
	for (auto const &vehicle : trainset.vehicles) {
		fields.Text(vehicle.name);
		fields.Text(vehicle.folder);
		fields.Text(vehicle.skin);
		fields.Text(vehicle.mmd);
		fields.F32(vehicle.offset);
		fields.Text(vehicle.driver);
		fields.U32(vehicle.coupling);
		fields.Text(vehicle.parameters);
		fields.U32(static_cast<std::uint32_t>(vehicle.loadCount));
		fields.Text(vehicle.loadType);
	}
}

void readTrainsetFields(world_source_binary::FieldReader &fields, Trainset &trainset) {
	trainset.file = fields.Text();
	trainset.firstLine = static_cast<int>(fields.U32());
	trainset.lastLine = static_cast<int>(fields.U32());
	trainset.name = fields.Text();
	trainset.track = fields.Text();
	trainset.offset = fields.F32();
	trainset.velocity = fields.F32();
	trainset.reversed = fields.U8() != 0;
	trainset.description = fields.Text();
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto &vehicle{trainset.vehicles.emplace_back()};
		vehicle.name = fields.Text();
		vehicle.folder = fields.Text();
		vehicle.skin = fields.Text();
		vehicle.mmd = fields.Text();
		vehicle.offset = fields.F32();
		vehicle.driver = fields.Text();
		vehicle.coupling = fields.U32();
		vehicle.parameters = fields.Text();
		vehicle.loadCount = static_cast<int>(fields.U32());
		vehicle.loadType = fields.Text();
	}
}

void writeTexts(world_source_binary::FieldWriter &fields, std::vector<std::string> const &texts) {
	fields.U32(static_cast<std::uint32_t>(texts.size()));
	for (auto const &text : texts)
		fields.Text(text);
}

void readTexts(world_source_binary::FieldReader &fields, std::vector<std::string> &texts) {
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count)
		texts.emplace_back(fields.Text());
}

// the words of a statement, which its text has with a space between them
std::vector<std::string> wordsOf(std::string_view const text) {
	std::vector<std::string> words;
	std::size_t from{0};
	for (auto space{text.find(' ')}; space != std::string_view::npos; space = text.find(' ', from)) {
		words.emplace_back(text.substr(from, space - from));
		from = space + 1;
	}
	words.emplace_back(text.substr(from));
	return words;
}

std::string joined(std::vector<std::string> const &words) {
	std::string text;
	for (std::size_t place = 0; place < words.size(); ++place) {
		if (place > 0)
			text += ' ';
		text += words[place];
	}
	return text;
}

} // namespace

FileContents ReadText(std::string const &bytes, std::string_view const file) {
	FileContents result;
	cParser parser(bytes, cParser::buffer_TEXT);
	parser.expandIncludes = false;
	while (false == parser.eof()) {
		parser.getTokens();
		if (parser.peek() == "trainset")
			readTrainset(parser, file, result.trainsets.emplace_back());
	}

	for (auto const &[number, line] : lines(bytes)) {
		if (false == line.starts_with("//$"))
			continue;
		result.marks.emplace_back(number, std::string{line.substr(3)});
		if (line.size() < 6 || line[3] != 'o')
			continue;
		for (auto &trainset : result.trainsets) {
			if (number >= trainset.firstLine && number <= trainset.lastLine)
				trainset.description = line.substr(5);
		}
	}
	return result;
}

std::string Make(std::string const &scenario, FileReader const &read, std::vector<std::string> held, Index const *earlier, Index &result) {
	result = {};
	result.scenario = scenario;
	std::string bytes;
	if (false == read(scenario, bytes))
		return std::format(R"(the scenario file "{}" can't be read)", scenario);

	auto own{ReadText(bytes, scenario)};
	result.marks = std::move(own.marks);
	result.trainsets = std::move(own.trainsets);
	result.statements = statements(bytes);

	for (auto const &file : plainIncludes(bytes)) {
		// a file included again is listed once, whatever the case of its name and its slashes
		if (std::ranges::any_of(result.texts, [&file](FileText const &text) { return sameFile(text.file, file); }))
			continue;
		std::string included;
		if (false == read(withSlashes(file), included)) {
			auto const *kept{earlierText(earlier, file)};
			if (kept == nullptr)
				continue;
			included = kept->bytes;
		}
		auto contents{ReadText(included, file)};
		if (contents.trainsets.empty())
			continue;
		std::ranges::move(contents.trainsets, std::back_inserter(result.trainsets));
		result.texts.emplace_back(file, std::move(included));
	}

	std::ranges::sort(held);
	auto const [first, last]{std::ranges::unique(held)};
	held.erase(first, last);
	result.held = std::move(held);
	return {};
}

std::string FileName(std::string_view const sceneryFolder, std::string_view scenario) {
	if (scenario.ends_with(".scn"))
		scenario.remove_suffix(4);
	return std::format("{}source/{}.scenario.eu07", sceneryFolder, scenario);
}

std::string Text(Index const &index) {
	std::string text{"// the index of a scenario of MaSzyna for the starters (docs/world-format-eu07.md, section 13): its trainsets, its marks,\n"
	                 "// the statements a starter reads, the files the packages of its maps hold and the files it includes with trainsets\n"};
	text += std::format("version\t{}\nscenario\t{}\n", formatVersion, index.scenario);
	for (auto const &mark : index.marks)
		text += std::format("mark\t{}\t{}\n", mark.line, mark.text);
	for (auto const &statement : index.statements)
		text += std::format("statement\t{}\t{}\n", statement.line, statement.text);
	for (auto const &file : index.held)
		text += std::format("held\t{}\n", file);
	if (index.stored.has_value()) {
		text += std::format("storedfiles\t{}\n", index.stored->size());
		for (auto const &file : *index.stored)
			text += std::format("stored\t{}\n", file);
	}
	for (auto const &trainset : index.trainsets) {
		text += std::format("trainset\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n", trainset.file, trainset.firstLine, trainset.lastLine, trainset.name, trainset.track, formatNumber(trainset.offset),
		                    formatNumber(trainset.velocity), trainset.reversed ? 1 : 0);
		if (false == trainset.description.empty())
			text += std::format("description\t{}\n", trainset.description);
		for (auto const &vehicle : trainset.vehicles)
			text += std::format("vehicle\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n", vehicle.name, vehicle.folder, vehicle.skin, vehicle.mmd, formatNumber(vehicle.offset), vehicle.driver,
			                    vehicle.coupling, vehicle.parameters, vehicle.loadCount, vehicle.loadType);
	}
	for (auto const &file : index.texts)
		text += std::format("text\t{}\t{}\n{}\n", file.file, file.bytes.size(), file.bytes);
	return text;
}

std::string Parse(std::string_view const text, Index &result) {
	result = {};
	TextReader reader{text, 0, 0, result};
	while (false == reader.atEnd()) {
		if (auto const failure{reader.readLine(reader.nextLine())}; false == failure.empty())
			return failure;
	}
	return {};
}

std::string Bytes(Index const &index) {
	world_source_binary::FieldWriter fields;
	fields.U32(layoutVersion);
	fields.Text(index.scenario);
	fields.U32(static_cast<std::uint32_t>(index.marks.size()));
	for (auto const &mark : index.marks) {
		fields.U32(static_cast<std::uint32_t>(mark.line));
		fields.Text(mark.text);
	}
	fields.U32(static_cast<std::uint32_t>(index.statements.size()));
	for (auto const &statement : index.statements) {
		fields.U32(static_cast<std::uint32_t>(statement.line));
		writeTexts(fields, wordsOf(statement.text));
	}
	writeTexts(fields, index.held);
	fields.U8(index.stored.has_value() ? 1 : 0);
	if (index.stored.has_value())
		writeTexts(fields, *index.stored);
	fields.U32(static_cast<std::uint32_t>(index.trainsets.size()));
	for (auto const &trainset : index.trainsets)
		writeTrainset(fields, trainset);
	fields.U32(static_cast<std::uint32_t>(index.texts.size()));
	for (auto const &file : index.texts) {
		fields.Text(file.file);
		fields.Text(file.bytes);
	}
	return world_source_binary::Pack(world_source_binary::index_type, {fields.Bytes()});
}

std::string Decode(std::string_view const bytes, Index &result) {
	result = {};
	if (false == world_source_binary::IsBinary(bytes))
		return Parse(bytes, result);
	std::string unpacked;
	if (auto const failure{world_source_binary::Unpack(bytes, world_source_binary::index_type, unpacked)}; false == failure.empty())
		return failure;
	world_source_binary::FieldReader fields{unpacked};
	if (auto const layout{fields.U32()}; layout > layoutVersion)
		return std::format("the index is of the layout {}, newer than this build reads ({})", layout, layoutVersion);
	result.scenario = fields.Text();
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const line{static_cast<int>(fields.U32())};
		result.marks.emplace_back(line, std::string{fields.Text()});
	}
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const line{static_cast<int>(fields.U32())};
		std::vector<std::string> words;
		readTexts(fields, words);
		result.statements.emplace_back(line, joined(words));
	}
	readTexts(fields, result.held);
	if (fields.U8() != 0)
		readTexts(fields, result.stored.emplace());
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count)
		readTrainsetFields(fields, result.trainsets.emplace_back());
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const file{fields.Text()};
		result.texts.emplace_back(std::string{file}, std::string{fields.Text()});
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

std::string Write(std::filesystem::path const &path, Index const &index) {
	std::error_code error;
	std::filesystem::create_directories(path.parent_path(), error);
	auto const bytes{Bytes(index)};
	if (bytes.empty() || false == WriteFileWhole(path, bytes))
		return std::format(R"("{}" couldn't be written)", path.generic_string());
	return {};
}

std::string Read(std::filesystem::path const &path, Index &result) {
	std::ifstream file{path, std::ios_base::binary};
	if (false == file.is_open())
		return std::format(R"("{}" can't be opened)", path.generic_string());
	std::string const text{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
	if (file.bad())
		return std::format(R"("{}" can't be read)", path.generic_string());
	return Decode(text, result);
}

} // namespace scenario_index
