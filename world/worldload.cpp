/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldload.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/workerpool.h"
#include "world/worldsource.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>

namespace world_load {

namespace {

// a whole number in groups of 7 bits, the lowest first (world_source_record::writeVarint())
std::uint64_t readVarint(world_source_binary::FieldReader &reader) {
	std::uint64_t value{0};
	for (auto shift = 0; shift < 64 && false == reader.Failed(); shift += 7) {
		auto const byte{reader.U8()};
		value |= static_cast<std::uint64_t>(byte & 0x7f) << shift;
		if ((byte & 0x80) == 0)
			return value;
	}
	return value;
}

// a number as world_source_record::writeNumber() writes it: the digits of its shortest form, twice that and its sign, then its exponent,
// zigzag. read as world_source_record::readNumber() reads it, with no text made on the heap
double readNumber(world_source_binary::FieldReader &reader) {
	auto const digits{readVarint(reader)};
	auto const zigzag{readVarint(reader)};
	auto const exponent{(zigzag & 1) != 0 ? -static_cast<std::int64_t>((zigzag + 1) / 2) : static_cast<std::int64_t>(zigzag / 2)};
	std::array<char, 48> text{};
	auto *at{text.data()};
	if ((digits & 1) != 0)
		*at++ = '-';
	at = std::to_chars(at, text.data() + text.size(), digits / 2).ptr;
	*at++ = 'e';
	at = std::to_chars(at, text.data() + text.size(), exponent).ptr;
	double value{0.};
	if (auto const [end, error]{std::from_chars(text.data(), at, value)}; error != std::errc{} || end != at)
		return std::numeric_limits<double>::quiet_NaN();
	return value;
}

template <typename Number_> void readWord(std::string_view const word, Number_ &into) {
	if (false == cParser::parseNumber(word, into)) {
		std::stringstream converter{std::string{word}};
		converter >> into;
	}
}

struct census_store {
	std::mutex lock;
	Census done;
};

census_store &census() {
	static census_store store;
	return store;
}

// a statement the text way makes: the text of a run, the statement made of a record no reader took, the directive of an instance of a
// prefab with its definition noted for the parser. the text is read by the parser as a scenery file holds it
class text_statement final : public Statement {
public:
	text_statement(Origin const &Where, std::string Words, std::uint32_t const Type) : Statement{Where}, text{std::move(Words)} { Statement::Tag(Type); }
	text_statement(Origin const &Where, world_source_prefab::Instance Instance)
	    : Statement{Where}, text{world_source_prefab::Directive(Instance)}, instance{std::move(Instance)} {}

	void Make(Context &Load) override {
		if (instance.has_value())
			world_source_prefab::Note(instance->file, instance->definition);
		MakeText(Load, text, Where());
	}
	bool Text() const override { return true; }

private:
	std::string text;
	std::optional<world_source_prefab::Instance> instance;
};

// the lines the text holds
std::size_t linesOf(std::string_view const text) {
	return static_cast<std::size_t>(std::ranges::count(text, '\n'));
}

// the record which begins at the reader as its statement: by the reader of its type, else made into text
std::unique_ptr<Statement> readRecord(world_source_binary::FieldReader &fields, Origin const &where, std::string &failure) {
	auto const start{fields};
	auto const tag{fields.U32()};
	auto const version{fields.U32()};
	auto const form{fields.U32()};
	static_cast<void>(fields.Text());
	auto const values{fields.Text()};
	if (fields.Failed()) {
		failure = "its fields are broken";
		return nullptr;
	}
	if (auto const reader{ReaderOf(tag)}; reader != nullptr) {
		if (auto const *type{world_source_record::FindType(tag)}; type != nullptr && version <= type->version) {
			Fields read{values};
			if (auto statement{reader(form, version, read, where)}; statement != nullptr) {
				if (read.Failed()) {
					failure = std::format("the fields of a record of the type {} are broken", type->name);
					return nullptr;
				}
				statement->Tag(tag);
				return statement;
			}
		}
	}
	auto again{start};
	world_source_record::Record record;
	failure = world_source_record::Read(again, record);
	if (false == failure.empty())
		return nullptr;
	return std::make_unique<text_statement>(where, world_source_record::Statement(record), tag);
}

// a piece of a run of a region file of version 6 to 8 into the run: its statement, the line of the next one counted on. the empty string, or
// why the piece can't be read
std::string readPiece(world_source_binary::FieldReader &fields, ReadRegion::Run &run, Origin &where) {
	auto const kind{fields.U8()};
	if (kind == 0) {
		auto const text{fields.Text()};
		run.statements.push_back(std::make_unique<text_statement>(where, std::string{text}, 0));
		where.line += linesOf(text);
		return {};
	}
	if (kind == world_source_record::record_piece) {
		// its lead (the comments and the white space ahead of it) is the text of the region file ahead of its statement
		auto lead{fields};
		static_cast<void>(lead.U32());
		static_cast<void>(lead.U32());
		static_cast<void>(lead.U32());
		where.line += linesOf(lead.Text());
		std::string failure;
		auto statement{readRecord(fields, where, failure)};
		if (statement == nullptr)
			return failure;
		run.statements.push_back(std::move(statement));
		return {};
	}
	world_source_prefab::Instance instance;
	if ((kind != 1 && kind != world_source_prefab::typed_instance_piece) || false == world_source_prefab::Read(fields, instance, kind == world_source_prefab::typed_instance_piece))
		return "its fields are broken";
	// the parser of the directive counts the lines of the marks ahead of it
	auto const lines{linesOf(world_source_prefab::Directive(instance))};
	run.statements.push_back(std::make_unique<text_statement>(where, std::move(instance)));
	where.line += lines;
	return {};
}

// the runs of the fields of a region file into the region: of version 6 to 8 their pieces, of version 5 their texts. the lines as the
// text of the region file has them (world_source::RegionFileText()), each run after the line of its mark
std::string readRuns(world_source_binary::FieldReader &fields, ReadRegion &region, bool const pieces) {
	region.surroundings = fields.U8() != 0;
	region.region = fields.U64();
	std::size_t line{1};
	for (auto count{fields.U64()}; count > 0 && false == fields.Failed(); --count) {
		auto &run{region.runs.emplace_back()};
		run.index = static_cast<std::size_t>(fields.U64());
		Origin where{region.package, region.file, fields.Text(), line + 1, {}, 0};
		if (false == pieces) {
			auto const text{fields.Text()};
			run.statements.push_back(std::make_unique<text_statement>(where, std::string{text}, 0));
			where.line += linesOf(text);
		}
		for (auto left{pieces ? fields.U64() : 0}; left > 0 && false == fields.Failed(); --left) {
			if (auto failure{readPiece(fields, run, where)}; false == failure.empty())
				return failure;
		}
		line = where.line;
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

// whether the statement belongs to the part
bool inPart(Statement const &statement, Part const what) {
	switch (what) {
	case Part::logic:
		return false == statement.Shows();
	case Part::shows:
		return statement.Shows() || statement.Places();
	default:
		return true;
	}
}

// makes the statement if it belongs to the part, counted in the census
void makeStatement(Statement &statement, Context &load, Part const what) {
	if (false == inPart(statement, what))
		return;
	if (statement.Tag() != 0)
		Count(statement.Tag(), false == statement.Text());
	statement.Make(load);
}

} // namespace

bool Enabled() {
	return Global.world_load_records;
}

Fields::Fields(std::string_view const Values, std::span<std::string const> const Parameters, std::string (*const Missing)(std::uint32_t))
    : reader{Values}, parameters{Parameters}, missing{Missing} {}

bool Fields::Present() {
	return reader.U8() != 0;
}

std::size_t Fields::Count() {
	return reader.U32();
}

std::uint8_t Fields::ScalarTag() {
	return reader.U8();
}

std::string Fields::ParameterWord(std::uint32_t const Number) const {
	if (Number >= 1 && Number <= parameters.size())
		return parameters[Number - 1];
	return missing != nullptr ? missing(Number) : std::format("(p{})", Number);
}

std::string_view Fields::SlotWord(std::uint8_t const Tag) {
	// a parameter, or a text of words and parameters (world_source_record::writeScalar())
	if (Tag == 1) {
		scratch = ParameterWord(reader.U32());
		return scratch;
	}
	scratch.clear();
	for (auto parts{reader.U32()}; parts > 0 && false == reader.Failed(); --parts) {
		if (reader.U8() == 1)
			scratch += ParameterWord(reader.U32());
		else
			scratch += reader.Text();
	}
	return scratch;
}

double Fields::Real() {
	if (vertexCount > 0) {
		auto const index{vertexRead++};
		auto value{readNumber(reader)};
		if (nextSlot < vertexSlots.size() && vertexSlots[nextSlot].first == index) {
			readWord(vertexSlots[nextSlot].second, value);
			++nextSlot;
		}
		if (vertexRead == vertexCount) {
			// the list read whole: on past its slots
			reader = past;
			vertexCount = 0;
		}
		return value;
	}
	auto const tag{ScalarTag()};
	if (tag == 0)
		return readNumber(reader);
	double value{0.};
	readWord(SlotWord(tag), value);
	return value;
}

float Fields::Float() {
	if (vertexCount > 0) {
		auto const index{vertexRead};
		auto const slot{nextSlot < vertexSlots.size() && vertexSlots[nextSlot].first == index};
		if (false == slot)
			return FloatOf(Real());
		float value{0.f};
		std::string const word{vertexSlots[nextSlot].second};
		static_cast<void>(Real());
		readWord(word, value);
		return value;
	}
	auto const tag{ScalarTag()};
	if (tag == 0)
		return FloatOf(readNumber(reader));
	float value{0.f};
	readWord(SlotWord(tag), value);
	return value;
}

std::int64_t Fields::Integer() {
	auto const tag{ScalarTag()};
	if (tag == 0)
		return static_cast<std::int64_t>(reader.U64());
	std::int64_t value{0};
	readWord(SlotWord(tag), value);
	return value;
}

bool Fields::Flag() {
	if (auto const tag{ScalarTag()}; tag != 0) {
		std::int64_t value{0};
		readWord(SlotWord(tag), value);
		return value != 0;
	}
	return reader.U8() != 0;
}

std::string_view Fields::Text() {
	if (auto const tag{ScalarTag()}; tag != 0)
		return SlotWord(tag);
	return reader.Text();
}

std::string_view Fields::Lowered() {
	auto const word{Text()};
	scratch = Lower(word);
	return scratch;
}

std::size_t Fields::Vertices(std::size_t const Components) {
	auto const points{static_cast<std::size_t>(reader.U32())};
	auto const numbers{points * std::max<std::size_t>(Components, 1)};
	// the slots follow the numbers: read ahead of them on a copy of the reader, which then goes on from past them
	past = reader;
	for (std::size_t index = 0; index < numbers && false == past.Failed(); ++index) {
		readVarint(past);
		readVarint(past);
	}
	vertexSlots.clear();
	nextSlot = 0;
	for (auto slots{readVarint(past)}; slots > 0 && false == past.Failed(); --slots) {
		auto const index{readVarint(past)};
		std::string word;
		if (past.U8() == 1) {
			word = ParameterWord(static_cast<std::uint32_t>(readVarint(past)));
		}
		else {
			for (auto parts{readVarint(past)}; parts > 0 && false == past.Failed(); --parts) {
				if (past.U8() == 1)
					word += ParameterWord(static_cast<std::uint32_t>(readVarint(past)));
				else
					word += past.Text();
			}
		}
		vertexSlots.emplace_back(index, std::move(word));
	}
	vertexRead = 0;
	vertexCount = numbers;
	if (numbers == 0)
		reader = past;
	return points;
}

bool Fields::Failed() const {
	return reader.Failed() || past.Failed();
}

float FloatOf(double const Value) {
	auto const nearest{static_cast<float>(Value)};
	if (static_cast<double>(nearest) == Value || false == std::isfinite(Value))
		return nearest;
	// the double is right between two floats only where the float of the other side of it and the nearest one are equally far
	auto const other{std::nextafter(nearest, Value > static_cast<double>(nearest) ? std::numeric_limits<float>::infinity() : -std::numeric_limits<float>::infinity())};
	if ((static_cast<double>(nearest) + static_cast<double>(other)) / 2. != Value)
		return nearest;
	// the word the double is written as (world_source_record::Word()), read as the parser reads a float
	auto const word{world_source_record::Word(Value)};
	float read{nearest};
	readWord(word, read);
	return read;
}

std::string Lower(std::string_view const Word) {
	std::string lowered{Word};
	for (auto &letter : lowered) {
		if (letter >= 'A' && letter <= 'Z')
			letter = static_cast<char>(letter - 'A' + 'a');
	}
	return lowered;
}

void ReadNumber(std::string_view const Word, double &Into) {
	readWord(Word, Into);
}

void ReadNumber(std::string_view const Word, float &Into) {
	readWord(Word, Into);
}

void ReadNumber(std::string_view const Word, std::int64_t &Into) {
	readWord(Word, Into);
}

std::string Origin::Text() const {
	auto const place{file.empty() ? std::format(R"(file "{}/{}" (line {}))", package, region, line) : std::format(R"(file "{}" in "{}/{}" (line {}))", file, package, region, line)};
	if (templateFile.empty())
		return place;
	return std::format(R"(file "{}" (line {}) of {})", templateFile, templateLine, place);
}

std::unique_ptr<ReadRegion> ReadRegionFile(std::string const &Package, std::string const &Region) {
	auto region{std::make_unique<ReadRegion>()};
	region->package = Package;
	region->file = Region;
	std::string packed;
	if (false == world_source::ReadBytes(std::format("{}/{}", Package, Region), packed)) {
		region->failure = "it can't be read";
		return region;
	}
	std::uint32_t version{0};
	if (auto failure{world_source_binary::Unpack(packed, world_source_binary::region_type, region->bytes, &version)}; false == failure.empty()) {
		region->failure = std::move(failure);
		return region;
	}
	world_source_binary::FieldReader fields{region->bytes};
	region->failure = readRuns(fields, *region, version >= world_source_binary::prefab_version);
	return region;
}

bool MakeRegion(ReadRegion const &Region, Context &Load, Part const What, Cursor &From, std::chrono::steady_clock::duration const Budget) {
	auto const until{std::chrono::steady_clock::now() + Budget};
	for (; From.run < Region.runs.size(); ++From.run, From.statement = 0) {
		auto const &statements{Region.runs[From.run].statements};
		for (; From.statement < statements.size(); ++From.statement) {
			if (std::chrono::steady_clock::now() >= until)
				return false;
			makeStatement(*statements[From.statement], Load, What);
		}
	}
	return true;
}

bool PackageLoad::Takes(std::string const &Folder) {
	std::string bytes;
	return world_source::ReadBytes(std::format("{}/package.eu07", Folder), bytes) && world_source_binary::IsBinary(bytes);
}

PackageLoad::PackageLoad(std::string Folder, bool const Surroundings) {
	std::string bytes;
	world_source::PackageFile package;
	if (false == world_source::ReadBytes(std::format("{}/package.eu07", Folder), bytes)) {
		failure = "no package file";
		return;
	}
	failure = world_source::ReadPackageFile(bytes, package);
	if (false == failure.empty())
		return;
	if (false == Surroundings) {
		// the runs of the tiles left unread leave gaps in the order of the package: the runs of the logic need none of them
		std::erase_if(package.regions, [this](std::string const &name) {
			if (false == name.starts_with("surroundings/"))
				return false;
			surroundings.push_back(name);
			return true;
		});
	}
	regions.resize(package.regions.size());
	worker_pool pool{std::chrono::microseconds{0}};
	pool.run(regions.size(), worker_pool::capacity(), [this, &Folder, &package](std::size_t const index) { regions[index] = ReadRegionFile(Folder, package.regions[index]); });
	std::map<std::size_t, std::pair<ReadRegion const *, std::size_t>> runs;
	for (auto const &region : regions) {
		if (false == region->failure.empty()) {
			failure = std::format(R"(the region file "{}": {})", region->file, region->failure);
			return;
		}
		for (std::size_t run = 0; run < region->runs.size(); ++run) {
			if (false == runs.try_emplace(region->runs[run].index, region.get(), run).second) {
				failure = std::format("the run {} is in the package twice", region->runs[run].index);
				return;
			}
		}
	}
	order.reserve(runs.size());
	for (auto const &[index, run] : runs) {
		if (Surroundings && index != order.size()) {
			failure = std::format("the run {} is missing", order.size());
			order.clear();
			return;
		}
		order.push_back(run);
	}
}

bool PackageLoad::Make(Context &Load, Part const What, std::chrono::steady_clock::duration const Budget) {
	auto const until{std::chrono::steady_clock::now() + Budget};
	for (; next < order.size(); ++next, statement = 0) {
		auto const &statements{order[next].first->runs[order[next].second].statements};
		for (; statement < statements.size(); ++statement) {
			if (std::chrono::steady_clock::now() >= until)
				return false;
			makeStatement(*statements[statement], Load, What);
		}
	}
	return true;
}

void Count(std::uint32_t const Tag, bool const Loaded) {
	auto const *type{world_source_record::FindType(Tag)};
	auto const name{type != nullptr ? type->name : std::string_view{"unknown"}};
	auto &store{census()};
	std::scoped_lock const lock{store.lock};
	auto &counts{Loaded ? store.done.loaded : store.done.text};
	if (auto const found{counts.find(name)}; found != counts.end())
		++found->second;
	else
		counts.emplace(name, 1);
}

Census TakeCensus() {
	auto &store{census()};
	std::scoped_lock const lock{store.lock};
	return std::exchange(store.done, Census{});
}

namespace {

std::vector<std::string> &streamedNames() {
	static std::vector<std::string> names;
	return names;
}

} // namespace

void StreamNames(std::vector<std::string> Names) {
	std::ranges::sort(Names);
	streamedNames() = std::move(Names);
}

bool Streamed(std::string_view const Name) {
	return std::ranges::binary_search(streamedNames(), Name, std::less<>{});
}

void Log(Census const &Done) {
	std::size_t text{0};
	for (auto const &[name, count] : Done.text)
		text += count;
	WriteLog(std::format("World load: {} statements made into text, by type", text));
	for (auto const &[name, count] : Done.text)
		WriteLog(std::format("World load: {} of the type {} made into text", count, name));
	for (auto const &[name, count] : Done.loaded)
		WriteLog(std::format("World load: {} of the type {} loaded from their records", count, name));
}

} // namespace world_load
