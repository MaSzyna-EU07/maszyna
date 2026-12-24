/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstring>
#include <filesystem>
#include <format>
#include <limits>
#include <map>
#include <optional>
#include <fstream>
#include <ranges>
#include <span>
#include <sstream>
#include <stdexcept>

#include <charconv>
#include <chrono>
#include <functional>
#include <iterator>
#include <mutex>
#include <set>
#include <system_error>
#include <thread>
#include <unordered_map>

#include "scene/regionfile.h"
#include "utilities/Logs.h"
#include "utilities/mappedfile.h"
#include "utilities/utilities.h"
#include "world/worldsourcepaths.h"

namespace world_logic_cache {

namespace {

// the bytes of a number, little-endian, for the hash
std::array<char, 8> bytes_of(std::uint64_t const Value) {
	std::array<char, 8> bytes{};
	for (std::size_t k = 0; k < bytes.size(); ++k)
		bytes[k] = static_cast<char>((Value >> (8 * k)) & 0xFFu);
	return bytes;
}

} // namespace

std::uint64_t mix(std::uint64_t const Hash, std::uint64_t const Value) {
	auto const bytes{bytes_of(Value)};
	return fnv1a(std::string_view{bytes.data(), bytes.size()}, Hash);
}

namespace {

// the value of each field of the stamp of a file that isn't there
constexpr std::uint64_t missing{~std::uint64_t{0}};

// the file the parser read under the name: the parser names the files in lowercase and opens them in the case they have on a
// case-sensitive file system, and so is the file looked at here
std::filesystem::path source_path(std::string const &Name) {
	std::error_code error;
	std::filesystem::path path{Name};
	if (!std::filesystem::exists(path, error)) {
		if (auto const cased{FileCased(path)}; !cased.empty())
			path = cased;
	}
	return path;
}

// the size and the time of the last change of the file; all ones when it isn't there
std::pair<std::uint64_t, std::uint64_t> file_state(std::filesystem::path const &Path) {
	std::error_code error;
	auto const size{std::filesystem::file_size(Path, error)};
	if (error)
		return {missing, missing};
	auto const time{std::filesystem::last_write_time(Path, error)};
	if (error)
		return {size, missing};
	return {size, static_cast<std::uint64_t>(time.time_since_epoch().count())};
}

// the hash of a text with each "\r\n" as "\n" (text_hash()), its bytes given a part at a time: a "\r" at the end of a part waits for
// the first byte of the next
struct text_hasher {
	std::uint64_t hash{fnv1a(std::string_view{})};
	bool pendingReturn{false};

	void Add(std::string_view Bytes) {
		if (Bytes.empty())
			return;
		if (pendingReturn && Bytes.front() != '\n')
			hash = fnv1a("\r", hash);
		pendingReturn = Bytes.back() == '\r';
		if (pendingReturn)
			Bytes.remove_suffix(1);
		std::size_t from{0};
		auto at{Bytes.find("\r\n")};
		while (at != std::string_view::npos) {
			hash = fnv1a(Bytes.substr(from, at - from), hash);
			from = at + 1;
			at = Bytes.find("\r\n", from);
		}
		hash = fnv1a(Bytes.substr(from), hash);
	}

	std::uint64_t End() const { return pendingReturn ? fnv1a("\r", hash) : hash; }
};

// the hashes of the bytes of a file: of its text (text_hash()), which a stamp holds, and of the bytes as they are, which a stamp made
// before 21.12.2026 holds
struct content_hashes {
	std::uint64_t text{missing};
	std::uint64_t bytes{missing};
};

// the hashes of the bytes of the file, read in parts; all ones when it can't be read
content_hashes content_hash(std::filesystem::path const &Path) {
	std::ifstream input{Path, std::ios::binary};
	if (!input)
		return {};
	std::vector<char> buffer(std::size_t{1} << 20);
	text_hasher text;
	auto bytes{fnv1a(std::string_view{})};
	while (input) {
		input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
		std::string_view const part{buffer.data(), static_cast<std::size_t>(input.gcount())};
		text.Add(part);
		bytes = fnv1a(part, bytes);
	}
	if (input.bad())
		return {};
	return {text.End(), bytes};
}

} // namespace

std::uint64_t statement_region(double const X, double const Z) {
	auto const tile{world_geometry::plane_tile_at({world_geometry::micrometres(X), 0, world_geometry::micrometres(Z)}, world_geometry::logic_region_level)};
	return tile.raw();
}

namespace {

void put_varint(std::string &Output, std::uint64_t Value) {
	while (Value >= 0x80) {
		Output.push_back(static_cast<char>((Value & 0x7F) | 0x80));
		Value >>= 7;
	}
	Output.push_back(static_cast<char>(Value));
}

bool get_varint(std::string_view const Bytes, std::size_t &Position, std::uint64_t &Value) {
	Value = 0;
	for (int shift = 0; shift < 64; shift += 7) {
		if (Position >= Bytes.size())
			return false;
		auto const byte{static_cast<std::uint8_t>(Bytes[Position++])};
		Value |= static_cast<std::uint64_t>(byte & 0x7F) << shift;
		if ((byte & 0x80) == 0)
			return true;
	}
	return false;
}

void put_bits(std::string &Output, double const Value) {
	put_varint(Output, std::bit_cast<std::uint64_t>(Value));
}

void put_bits(std::string &Output, float const Value) {
	put_varint(Output, std::bit_cast<std::uint32_t>(Value));
}

bool get_bits(std::string_view const Bytes, std::size_t &Position, double &Value) {
	std::uint64_t raw{0};
	if (!get_varint(Bytes, Position, raw))
		return false;
	Value = std::bit_cast<double>(raw);
	return true;
}

bool get_bits(std::string_view const Bytes, std::size_t &Position, float &Value) {
	std::uint64_t raw{0};
	if (!get_varint(Bytes, Position, raw) || raw > 0xFFFF'FFFFULL)
		return false;
	Value = std::bit_cast<float>(static_cast<std::uint32_t>(raw));
	return true;
}

void put_context(std::string &Output, context const &Context) {
	Output.push_back(static_cast<char>((Context.has_offset ? 1 : 0) | (Context.has_scale ? 2 : 0)));
	put_bits(Output, Context.offset_x);
	put_bits(Output, Context.offset_y);
	put_bits(Output, Context.offset_z);
	put_bits(Output, Context.scale_x);
	put_bits(Output, Context.scale_y);
	put_bits(Output, Context.scale_z);
	put_bits(Output, Context.rotation_x);
	put_bits(Output, Context.rotation_y);
	put_bits(Output, Context.rotation_z);
}

bool get_context(std::string_view const Bytes, std::size_t &Position, context &Context) {
	if (Position >= Bytes.size())
		return false;
	auto const flags{static_cast<std::uint8_t>(Bytes[Position++])};
	if (flags > 3)
		return false;
	Context.has_offset = (flags & 1) != 0;
	Context.has_scale = (flags & 2) != 0;
	return get_bits(Bytes, Position, Context.offset_x) && get_bits(Bytes, Position, Context.offset_y) && get_bits(Bytes, Position, Context.offset_z)
	    && get_bits(Bytes, Position, Context.scale_x) && get_bits(Bytes, Position, Context.scale_y) && get_bits(Bytes, Position, Context.scale_z)
	    && get_bits(Bytes, Position, Context.rotation_x) && get_bits(Bytes, Position, Context.rotation_y) && get_bits(Bytes, Position, Context.rotation_z);
}

std::uint64_t zigzag(std::int64_t const Value) {
	return (static_cast<std::uint64_t>(Value) << 1) ^ static_cast<std::uint64_t>(Value >> 63);
}

std::int64_t unzigzag(std::uint64_t const Raw) {
	return static_cast<std::int64_t>(Raw >> 1) ^ -static_cast<std::int64_t>(Raw & 1);
}

void put_tape_state(std::string &Output, parser_tape::state const &State) {
	put_varint(Output, State.file);
	put_varint(Output, State.line);
	put_varint(Output, zigzag(State.line_main));
	put_varint(Output, zigzag(State.begin));
	put_varint(Output, zigzag(State.end));
	Output.push_back(State.layer_file ? 1 : 0);
}

bool get_tape_state(std::string_view const Bytes, std::size_t &Position, parser_tape::state &State) {
	std::uint64_t file{0};
	std::uint64_t line{0};
	std::uint64_t main{0};
	std::uint64_t begin{0};
	std::uint64_t end{0};
	if (!get_varint(Bytes, Position, file) || !get_varint(Bytes, Position, line) || !get_varint(Bytes, Position, main) || !get_varint(Bytes, Position, begin)
	    || !get_varint(Bytes, Position, end) || Position >= Bytes.size() || file > 0xFFFF'FFFFULL)
		return false;
	State.file = static_cast<std::uint32_t>(file);
	State.line = static_cast<std::size_t>(line);
	State.line_main = static_cast<int>(unzigzag(main));
	State.begin = static_cast<std::streamoff>(unzigzag(begin));
	State.end = static_cast<std::streamoff>(unzigzag(end));
	State.layer_file = Bytes[Position++] != 0;
	return true;
}

bool get_statement(std::string_view const Bytes, std::size_t &Position, std::uint64_t &Offset, std::uint32_t &Segment, std::size_t const Contexts, statement &Item) {
	std::uint64_t delta{0};
	std::uint64_t index{0};
	std::uint64_t segment{0};
	if (!get_varint(Bytes, Position, segment) || segment > 0xFFFF'FFFFULL)
		return false;
	if (segment != Segment)
		Offset = 0;
	Segment = static_cast<std::uint32_t>(segment);
	Item.segment = Segment;
	std::uint64_t vehicles{0};
	if (!get_varint(Bytes, Position, delta) || !get_varint(Bytes, Position, Item.region) || !get_varint(Bytes, Position, vehicles) || vehicles > 1
	    || !get_varint(Bytes, Position, index) || index >= Contexts)
		return false;
	Item.vehicles = vehicles != 0;
	Offset += delta;
	Item.offset = Offset;
	Item.context = static_cast<std::uint32_t>(index);
	return get_tape_state(Bytes, Position, Item.start);
}

bool get_bindings(std::string_view const Bytes, std::size_t &Position, std::vector<region_binding> &Bindings) {
	std::uint64_t count{0};
	if (!get_varint(Bytes, Position, count) || count > Bytes.size())
		return false;
	Bindings.resize(static_cast<std::size_t>(count));
	for (auto &item : Bindings)
		if (!get_varint(Bytes, Position, item.first) || !get_varint(Bytes, Position, item.second))
			return false;
	return true;
}

bool get_regions(std::string_view const Bytes, std::size_t &Position, std::vector<std::uint64_t> &Regions) {
	std::uint64_t count{0};
	if (!get_varint(Bytes, Position, count) || count > Bytes.size())
		return false;
	Regions.resize(static_cast<std::size_t>(count));
	for (auto &item : Regions)
		if (!get_varint(Bytes, Position, item))
			return false;
	return true;
}

bool get_deferred(std::string_view const Bytes, std::size_t &Position, std::vector<std::pair<std::string, std::uint64_t>> &Events) {
	std::uint64_t count{0};
	if (!get_varint(Bytes, Position, count) || count > Bytes.size())
		return false;
	Events.resize(static_cast<std::size_t>(count));
	for (auto &[name, region] : Events) {
		std::uint64_t length{0};
		if (!get_varint(Bytes, Position, length) || length > Bytes.size() - Position)
			return false;
		name.assign(Bytes.substr(Position, static_cast<std::size_t>(length)));
		Position += static_cast<std::size_t>(length);
		if (!get_varint(Bytes, Position, region))
			return false;
	}
	return true;
}

// the region a region is joined to, following the chain to its end, and shortening it on the way
std::uint64_t root_of(std::map<std::uint64_t, std::uint64_t> &Parents, std::uint64_t Region) {
	auto root{Region};
	while (Parents[root] != root)
		root = Parents[root];
	while (Parents[Region] != root) {
		auto const next{Parents[Region]};
		Parents[Region] = root;
		Region = next;
	}
	return root;
}

} // namespace

void bind_regions(statement_table &Table, std::uint64_t const First, std::uint64_t const Second) {
	if (First == Second || First == 0 || Second == 0)
		return;
	region_binding const binding{std::min(First, Second), std::max(First, Second)};
	if (auto const place{std::ranges::lower_bound(Table.bindings, binding)}; place == Table.bindings.end() || *place != binding)
		Table.bindings.insert(place, binding);
}

std::vector<std::vector<std::uint64_t>> bound_regions(statement_table const &Table) {
	std::map<std::uint64_t, std::uint64_t> parents;
	for (auto const &item : Table.bindings) {
		parents.try_emplace(item.first, item.first);
		parents.try_emplace(item.second, item.second);
	}
	for (auto const &item : Table.bindings) {
		auto const first{root_of(parents, item.first)};
		auto const second{root_of(parents, item.second)};
		if (first != second)
			parents[std::max(first, second)] = std::min(first, second);
	}
	// the regions go in ascending order, so each group is sorted and the groups come by their first region
	std::map<std::uint64_t, std::vector<std::uint64_t>> groups;
	for (auto const &entry : parents)
		groups[root_of(parents, entry.first)].push_back(entry.first);
	std::vector<std::vector<std::uint64_t>> result;
	result.reserve(groups.size());
	for (auto &entry : groups)
		result.push_back(std::move(entry.second));
	return result;
}

std::vector<std::uint64_t> with_bound_regions(statement_table const &Table, std::vector<std::uint64_t> Regions) {
	std::erase(Regions, std::uint64_t{0});
	std::ranges::sort(Regions);
	// the groups are apart, so what one of them adds touches no other
	auto const asked{Regions};
	for (auto const &group : bound_regions(Table)) {
		auto const touches{std::ranges::any_of(group, [&asked](std::uint64_t const Region) { return std::ranges::binary_search(asked, Region); })};
		if (touches)
			Regions.insert(Regions.end(), group.begin(), group.end());
	}
	std::ranges::sort(Regions);
	auto const [first, last]{std::ranges::unique(Regions)};
	Regions.erase(first, last);
	return Regions;
}

std::vector<std::uint64_t> LaunchRegions(statement_table const &Table, std::vector<std::uint64_t> Launched, std::map<std::uint64_t, std::vector<std::size_t>> const &Waiting) {
	if (Launched.empty())
		return {};
	auto regions{with_bound_regions(Table, std::move(Launched))};
	std::erase_if(regions, [&Waiting](std::uint64_t const Region) { return false == Waiting.contains(Region); });
	return regions;
}

std::uint64_t parked_vehicle_region(statement_table const &Table, std::string_view const Name) {
	auto const lookup{std::ranges::lower_bound(Table.parked_vehicles, Name, std::less<>{}, [](auto const &Item) { return std::string_view{Item.first}; })};
	return (lookup != Table.parked_vehicles.end() && lookup->first == Name ? lookup->second : 0);
}

std::uint64_t region_of_statement(statement_table const &Table, std::size_t const Index) {
	return (Index < Table.statements.size() ? Table.statements[Index].region : 0);
}

bool StatementsTogether(statement_table const &table, std::size_t const first, std::size_t const last) {
	if (last >= table.statements.size() || first > last)
		return true;
	auto const span{std::span{table.statements}.subspan(first, last - first + 1)};
	auto const &head{span.front()};
	return std::ranges::all_of(span, [&head](statement const &item) { return item.region == head.region && item.vehicles == head.vehicles; });
}

bool KeepTogether(statement_table &table, std::size_t const first, std::size_t const last) {
	if (StatementsTogether(table, first, last))
		return false;
	for (auto &item : std::span{table.statements}.subspan(first, last - first + 1)) {
		item.region = 0;
		item.vehicles = false;
	}
	return true;
}

void TrainsetRecording::Open(std::size_t const index, bool const leftOpen) {
	if (leftOpen && !trainsets.empty() && trainsets.back().last == index)
		trainsets.back().last = index - 1;
	first = index;
	vehicleStatements.clear();
}

void TrainsetRecording::AddVehicle(std::size_t const index) {
	vehicleStatements.push_back(index);
}

void TrainsetRecording::Close(std::size_t const index, RecordedTrainset record) {
	record.first = first;
	record.last = index;
	record.vehicleStatements = std::move(vehicleStatements);
	vehicleStatements.clear();
	trainsets.push_back(std::move(record));
}

std::vector<std::uint64_t> PlaceTrainset(statement_table &table, RecordedTrainset const &trainset) {
	if (trainset.last >= table.statements.size() || trainset.first > trainset.last)
		return {};
	auto const range{std::span{table.statements}.subspan(trainset.first, trainset.last - trainset.first + 1)};
	// a region on the statement of one of its vehicles is that of a track the vehicle made (TTrack::NullCreate()); a region on any other
	// statement of the range is foreign, as trainset, reversed, assignment and endtrainset make nothing
	auto const others{std::ranges::any_of(std::views::iota(trainset.first, trainset.last + 1), [&table, &trainset](std::size_t const index) {
		return table.statements[index].region != 0 && std::ranges::find(trainset.vehicleStatements, index) == trainset.vehicleStatements.end();
	})};
	if (trainset.keeps || trainset.regions.empty() || others) {
		KeepTogether(table, trainset.first, trainset.last);
		return {};
	}
	auto regions{trainset.regions};
	for (auto const &item : range) {
		if (item.region != 0)
			regions.push_back(item.region);
	}
	std::ranges::sort(regions);
	auto const [last, end]{std::ranges::unique(regions)};
	regions.erase(last, end);
	for (auto &item : range) {
		item.region = regions.front();
		item.vehicles = true;
	}
	for (auto const &vehicle : trainset.vehicles)
		table.parked_vehicles.emplace_back(vehicle, regions.front());
	return regions;
}

std::vector<std::string> CheckTrainsets(statement_table &table, std::vector<RecordedTrainset> const &trainsets) {
	std::vector<std::string> split;
	for (auto const &trainset : trainsets) {
		if (KeepTogether(table, trainset.first, trainset.last) && !trainset.vehicles.empty())
			split.push_back(trainset.vehicles.front());
	}
	return split;
}

std::vector<std::uint64_t> event_regions(std::vector<std::uint64_t> Regions) {
	std::erase(Regions, std::uint64_t{0});
	std::ranges::sort(Regions);
	auto const [first, last]{std::ranges::unique(Regions)};
	Regions.erase(first, last);
	return Regions;
}

namespace {

// placing the events: the table, the events and what the placement did so far
struct event_placer {
	statement_table &table;
	std::vector<event_references> const &events;
	event_placement result;
	std::set<std::pair<std::string, std::uint64_t>> deferred;

	// the region of the statement of the event of the index, none (0) for an event of no statement of its own
	std::uint64_t region_of(std::size_t const Event) const { return (Event < events.size() ? region_of_statement(table, events[Event].statement) : 0); }
	// whether the event has a statement of its own, which can go into a region
	bool placeable(std::size_t const Event) const { return events[Event].statement < table.statements.size(); }

	void bind(std::size_t const Event, bool const Children, std::uint64_t const First, std::uint64_t const Second) {
		auto const before{table.bindings.size()};
		bind_regions(table, First, Second);
		if (table.bindings.size() != before)
			result.bindings.emplace_back( Event, Children, First, Second );
	}

	// an event of the whole package goes into the first region of what it refers to, binding the others
	void place(std::size_t const Event) {
		if (false == placeable(Event) || table.statements[events[Event].statement].region != 0)
			return;
		auto const regions{event_regions(events[Event].regions)};
		if (regions.empty())
			return;
		for (auto const region : regions)
			bind(Event, false, regions.front(), region);
		table.statements[events[Event].statement].region = regions.front();
		++result.placed;
	}

	// an event in a region comes with the events it sets off. an event of the whole package stays there and binds nothing: the events
	// it sets off in regions are deferred, so an event which sets off events all over the map doesn't bind the map into one group
	void follow_children(std::size_t const Event) {
		if (false == placeable(Event))
			return;
		auto const region{region_of(Event)};
		for (auto const child : events[Event].children) {
			auto const childregion{region_of(child)};
			if (region != 0)
				bind(Event, true, region, childregion);
			else if (childregion != 0)
				deferred.emplace(events[child].name, childregion);
		}
	}

	// a launcher of the whole package sets its event off wherever the event is, so the event is deferred as a child is
	void follow_launched(std::size_t const Event) {
		if (auto const region{region_of(Event)}; region != 0)
			deferred.emplace(events[Event].name, region);
	}
};

} // namespace

event_placement place_events(statement_table &Table, std::vector<event_references> const &Events, std::vector<std::size_t> const &Launched) {
	event_placer placer{Table, Events, {}, {}};
	for (std::size_t index = 0; index < Events.size(); ++index)
		placer.place(index);
	for (std::size_t index = 0; index < Events.size(); ++index)
		placer.follow_children(index);
	for (auto const event : Launched)
		placer.follow_launched(event);
	Table.deferred_events.assign(placer.deferred.begin(), placer.deferred.end());
	return std::move(placer.result);
}

std::vector<std::size_t> start_statements(statement_table const &Table) {
	std::vector<std::size_t> order;
	if (Table.start_regions.empty())
		return order;
	std::vector<std::size_t> package;
	for (std::size_t index = 0; index < Table.statements.size(); ++index) {
		auto const &item{Table.statements[index]};
		if (item.region == 0)
			package.push_back(index);
		else if (false == std::ranges::binary_search(Table.start_regions, item.region))
			continue;
		else if (item.vehicles)
			package.push_back(index);
		else
			order.push_back(index);
	}
	order.insert(order.end(), package.begin(), package.end());
	return order;
}

std::uint32_t statement_table::context_index(context const &Context) {
	if (contexts.empty() || !(contexts.back() == Context))
		contexts.push_back(Context);
	return static_cast<std::uint32_t>(contexts.size() - 1);
}

std::string encode_statements(statement_table const &Table) {
	std::string bytes;
	put_varint(bytes, Table.contexts.size());
	for (auto const &item : Table.contexts)
		put_context(bytes, item);
	put_varint(bytes, Table.statements.size());
	// the offsets as differences within a segment, from 0 at the start of each
	std::uint64_t previous{0};
	std::uint32_t segment{0};
	for (auto const &item : Table.statements) {
		put_varint(bytes, item.segment);
		if (item.segment != segment)
			previous = 0;
		segment = item.segment;
		put_varint(bytes, item.offset - previous);
		put_varint(bytes, item.region);
		put_varint(bytes, item.vehicles ? 1 : 0);
		put_varint(bytes, item.context);
		put_tape_state(bytes, item.start);
		previous = item.offset;
	}
	put_varint(bytes, Table.bindings.size());
	for (auto const &item : Table.bindings) {
		put_varint(bytes, item.first);
		put_varint(bytes, item.second);
	}
	put_varint(bytes, Table.start_regions.size());
	for (auto const region : Table.start_regions)
		put_varint(bytes, region);
	for (auto const *named : {&Table.deferred_events, &Table.parked_vehicles, &Table.repeated_events}) {
		put_varint(bytes, named->size());
		for (auto const &[name, region] : *named) {
			put_varint(bytes, name.size());
			bytes += name;
			put_varint(bytes, region);
		}
	}
	return bytes;
}

bool decode_statements(std::string_view const Bytes, statement_table &Table) {
	std::size_t position{0};
	std::uint64_t count{0};
	if (!get_varint(Bytes, position, count) || count > Bytes.size())
		return false;
	statement_table result;
	result.contexts.resize(static_cast<std::size_t>(count));
	for (auto &item : result.contexts)
		if (!get_context(Bytes, position, item))
			return false;
	if (!get_varint(Bytes, position, count) || count > Bytes.size())
		return false;
	result.statements.resize(static_cast<std::size_t>(count));
	std::uint64_t offset{0};
	std::uint32_t segment{0};
	for (auto &item : result.statements)
		if (!get_statement(Bytes, position, offset, segment, result.contexts.size(), item))
			return false;
	if (!get_bindings(Bytes, position, result.bindings) || !get_regions(Bytes, position, result.start_regions)
	    || !get_deferred(Bytes, position, result.deferred_events) || !get_deferred(Bytes, position, result.parked_vehicles)
	    || !get_deferred(Bytes, position, result.repeated_events))
		return false;
	if (position != Bytes.size())
		return false;
	Table = std::move(result);
	return true;
}

std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile, bool const Chosentrainsets, bool const Noassets) {
	// the Rainsted marks stay: a scenario written with them holds other trainsets and time than the one without
	auto name{Scenariofile};
	if (auto const dot{name.rfind('.')}; dot != std::string::npos && name.find_first_of("/\\", dot) == std::string::npos)
		name.erase(dot);
	return std::format("{}{}{}{}.logic.eu07", Sceneryfolder, name, Chosentrainsets ? ".trainsets" : "", Noassets ? ".noassets" : "");
}

std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile, load_settings const &Settings) {
	return file_name(Sceneryfolder, Scenariofile, !Settings.trainset_overrides.empty(), Settings.noAssets);
}

std::uint64_t fnv1a(std::string_view const Bytes, std::uint64_t Hash) {
	for (auto const byte : Bytes) {
		Hash ^= static_cast<std::uint64_t>(static_cast<unsigned char>(byte));
		Hash *= 0x0000'0100'0000'01B3ull;
	}
	return Hash;
}

std::uint64_t engine_hash(std::string_view const Version) {
	return fnv1a(Version);
}

std::uint64_t text_hash(std::string_view const Bytes) {
	text_hasher text;
	text.Add(Bytes);
	return text.End();
}

bool stamp_of(file_stamp const &Stamp, std::string_view const Bytes) {
	return Stamp.size == Bytes.size() && (Stamp.content == text_hash(Bytes) || Stamp.content == fnv1a(Bytes));
}

std::vector<file_stamp> stamp_files(std::vector<std::string> const &Files) {
	std::vector<file_stamp> stamps;
	stamps.reserve(Files.size());
	for (auto const &name : Files) {
		if (name.empty()) {
			stamps.emplace_back();
			continue;
		}
		auto const path{source_path(name)};
		auto const [size, time]{file_state(path)};
		stamps.emplace_back(size, time, size == missing ? missing : content_hash(path).text);
	}
	return stamps;
}

namespace {

// what the memo of the stamps holds of a file: its size, its time and the hashes of its bytes
struct memo_entry {
	std::uint64_t size{0};
	std::uint64_t time{0};
	content_hashes hashes;
};

// the memo of the stamps (use_stamp_memo): the files a check hashed, by their full names, as read from its file and added since
struct stamp_memo {
	std::mutex lock;
	std::filesystem::path file;
	bool loaded{false};
	bool changed{false};
	std::map<std::string, memo_entry, std::less<>> stamps;
};

stamp_memo &memo() {
	static stamp_memo state;
	return state;
}

// 2: the hash of the text of each file and that of its bytes; a memo of version 1, of the hash of the bytes alone, is as none
constexpr std::string_view memo_header{"eu07 file stamps 2"};

// a number of a line of the memo, in hex from the position on, and the space after it
bool get_hex(std::string_view const Line, std::size_t &Position, std::uint64_t &Value) {
	auto const *const end{Line.data() + Line.size()};
	auto const [next, error]{std::from_chars(Line.data() + Position, end, Value, 16)};
	if (error != std::errc{} || next == end || *next != ' ')
		return false;
	Position = static_cast<std::size_t>(next - Line.data()) + 1;
	return true;
}

// the files of the memo file, a line for each: the size, the time, the hash of the text and that of the bytes in hex, then the name;
// none when the file isn't there, or anything in it doesn't read
std::map<std::string, memo_entry, std::less<>> read_memo(std::filesystem::path const &File) {
	std::ifstream input{File, std::ios::binary};
	std::string line;
	if (!std::getline(input, line) || line != memo_header)
		return {};
	std::map<std::string, memo_entry, std::less<>> stamps;
	while (std::getline(input, line)) {
		std::size_t position{0};
		memo_entry entry;
		if (!get_hex(line, position, entry.size) || !get_hex(line, position, entry.time) || !get_hex(line, position, entry.hashes.text) || !get_hex(line, position, entry.hashes.bytes)
		    || position == line.size())
			return {};
		stamps.insert_or_assign(line.substr(position), entry);
	}
	return stamps;
}

// writes the memo through a temporary file of a name of its own, as two games may write it at once (the later one is kept). a memo
// that couldn't be written costs only the hashing again
void write_memo(std::filesystem::path const &File, std::map<std::string, memo_entry, std::less<>> const &Stamps) {
	std::error_code error;
	std::filesystem::create_directories(File.parent_path(), error);
	auto const unique{std::hash<std::thread::id>{}(std::this_thread::get_id()) ^ static_cast<std::size_t>(std::chrono::steady_clock::now().time_since_epoch().count())};
	auto own{File};
	own += std::format(".{:x}", unique);
	std::ofstream output{own, std::ios::binary | std::ios::trunc};
	output << memo_header << '\n';
	for (auto const &[name, entry] : Stamps)
		output << std::format("{:x} {:x} {:x} {:x} {}\n", entry.size, entry.time, entry.hashes.text, entry.hashes.bytes, name);
	output.close();
	if (!output.fail())
		std::filesystem::rename(own, File, error);
	if (output.fail() || error) {
		std::error_code ignored;
		std::filesystem::remove(own, ignored);
	}
}

// the hashes of the bytes of the file, which has this size and time: from the memo when it has them for both, otherwise read and added
// to the memo
content_hashes memo_content(std::filesystem::path const &Path, std::uint64_t const Size, std::uint64_t const Time) {
	auto &state{memo()};
	std::scoped_lock const guard{state.lock};
	std::error_code error;
	auto const full{std::filesystem::absolute(Path, error).generic_u8string()};
	if (state.file.empty() || error)
		return content_hash(Path);
	if (!state.loaded) {
		state.stamps = read_memo(state.file);
		state.loaded = true;
	}
	std::string const name(full.begin(), full.end());
	if (auto const known{state.stamps.find(name)}; known != state.stamps.end() && known->second.size == Size && known->second.time == Time)
		return known->second.hashes;
	auto const hashes{content_hash(Path)};
	if (hashes.text != missing) {
		state.stamps.insert_or_assign(name, memo_entry{Size, Time, hashes});
		state.changed = true;
	}
	return hashes;
}

// writes the memo of the stamps when a check added to it
void save_stamp_memo() {
	auto &state{memo()};
	std::scoped_lock const guard{state.lock};
	if (!state.changed)
		return;
	state.changed = false;
	write_memo(state.file, state.stamps);
}

} // namespace

bool stamp_current(std::string const &Name, file_stamp const &Stamp) {
	if (Name.empty())
		return true;
	// the files of a scenery are on this machine
	if (world_source_paths::OnNetwork(Name))
		return false;
	auto const path{source_path(Name)};
	auto const [size, time]{file_state(path)};
	if (size == Stamp.size && time == Stamp.time)
		return true;
	if (size == missing)
		return false;
	// a stamp made before 21.12.2026, of the bytes, is taken at the same size; one of the text at any, as the same text with other line
	// ends (a checkout of svn:eol-style native on another system) has another size
	auto const hashes{memo_content(path, size, time)};
	if (size == Stamp.size && hashes.bytes == Stamp.content)
		return true;
	return hashes.text != missing && hashes.text == Stamp.content;
}

void use_stamp_memo(std::filesystem::path File) {
	auto &state{memo()};
	std::scoped_lock const guard{state.lock};
	state.file = std::move(File);
	state.loaded = false;
	state.changed = false;
	state.stamps.clear();
}

std::uint64_t source_hash(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings) {
	// the files stamped by their bytes since version 2, by their text since 21.12.2026 (text_hash()): the version stays, so that the
	// stamps made before, which stamp_current() still takes, keep their caches current
	auto hash{fnv1a("eu07 logic cache 2")};
	for (std::size_t index = 0; index < Files.size(); ++index) {
		auto const &name{Files[index]};
		if (name.empty())
			continue;
		auto const stamp{index < Stamps.size() ? Stamps[index] : file_stamp{missing, missing, missing}};
		hash = mix(fnv1a(name, hash), name.size());
		hash = mix(mix(hash, stamp.size), stamp.content);
	}
	hash = mix(hash, Settings.load_traction ? 1 : 0);
	hash = mix(hash, Settings.binary_terrain ? 1 : 0);
	hash = mix(hash, Settings.file_binary_terrain ? 1 : 0);
	hash = mix(hash, Settings.planet ? 1 : 0);
	// mixed in only on the planet, so that the caches of the plane stay current; those of the planet made before its place was a part
	// of the key, all at latitude 0, longitude 0, are made anew
	if (Settings.planet && false == Settings.planetPlacement.empty())
		hash = mix(fnv1a(Settings.planetPlacement, hash), Settings.planetPlacement.size());
	// mixed in only when on, so that the caches made without it stay current
	if (Settings.terrain)
		hash = mix(hash, 1);
	if (Settings.terrain && Settings.switchTrackbeds)
		hash = mix(hash, 2);
	if (Settings.terrain && Settings.terrain_heights)
		hash = mix(hash, 3);
	if (Settings.terrain && Settings.includedSbt)
		hash = mix(hash, 4);
	if (Settings.classicTrees)
		hash = mix(hash, 5);
	if (Settings.noAssets)
		hash = mix(hash, 6);
	hash = mix(fnv1a(Settings.prepend, hash), Settings.prepend.size());
	hash = mix(fnv1a(Settings.trainset_overrides, hash), Settings.trainset_overrides.size());
	return hash;
}

std::uint64_t settings_hash(load_settings const &Settings) {
	auto maps{Settings};
	maps.prepend.clear();
	maps.trainset_overrides.clear();
	return source_hash({}, {}, maps);
}

std::uint64_t include_key(std::string_view const File, std::vector<std::string> const &Parameters, context const &Context, std::uint64_t const Settings, bool const Binaryterrain) {
	auto hash{mix(fnv1a(File, fnv1a("eu07 include 1")), File.size())};
	hash = mix(hash, Parameters.size());
	for (auto const &parameter : Parameters)
		hash = mix(fnv1a(parameter, hash), parameter.size());
	std::string transformations;
	put_context(transformations, Context);
	hash = mix(mix(fnv1a(transformations, hash), Settings), Binaryterrain ? 1 : 0);
	// never 0, which names no include
	return hash | 1u;
}

namespace {

// whether the file isn't there at all: not one that is there and can't be read (access denied, a directory, a share gone)
bool not_found(std::string const &Name) {
	if (world_source_paths::OnNetwork(Name))
		return false;
	std::error_code error;
	return std::filesystem::status(source_path(Name), error).type() == std::filesystem::file_type::not_found;
}

} // namespace

std::string sources_current(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings, std::uint64_t const Source, bool const AbsentStamped) {
	if (Stamps.size() != Files.size())
		return "the files have no stamps";
	if (Source != source_hash(Files, Stamps, Settings))
		return "the sources or the settings changed";
	std::string reason;
	std::size_t absent{0};
	for (std::size_t index = 0; index < Files.size(); ++index) {
		if (AbsentStamped && false == Files[index].empty() && not_found(Files[index])) {
			++absent;
			continue;
		}
		if (!stamp_current(Files[index], Stamps[index])) {
			reason = std::format("the file \"{}\" changed", Files[index]);
			break;
		}
	}
	save_stamp_memo();
	if (reason.empty() && absent > 0)
		WriteLog(std::format("World format: {} of the {} source files of the cache aren't there, the cache stands for them (world.binary.standalone)", absent, Files.size()));
	return reason;
}

namespace {

std::string encode_stamps(std::vector<file_stamp> const &Stamps) {
	std::string bytes;
	put_varint(bytes, Stamps.size());
	for (auto const &stamp : Stamps) {
		put_varint(bytes, stamp.size);
		put_varint(bytes, stamp.time);
		put_varint(bytes, stamp.content);
	}
	return bytes;
}

// the stamps of the bytes; none if they aren't a whole list
std::vector<file_stamp> decode_stamps(std::string_view const Bytes) {
	std::size_t position{0};
	std::uint64_t count{0};
	if (!get_varint(Bytes, position, count) || count > Bytes.size())
		return {};
	std::vector<file_stamp> stamps(static_cast<std::size_t>(count));
	for (auto &stamp : stamps)
		if (!get_varint(Bytes, position, stamp.size) || !get_varint(Bytes, position, stamp.time) || !get_varint(Bytes, position, stamp.content))
			return {};
	if (position != Bytes.size())
		return {};
	return stamps;
}

} // namespace

std::string write(std::string const &Filename, std::string const &Tape, std::vector<std::string> const &Files, std::uint64_t const Engine, load_settings const &Settings, statement_table const &Statements) {
	auto const &text{Tape};
	world_cache::file_contents contents;
	contents.header.body = world_geometry::body::plane();
	contents.header.layer = world_cache::layer_kind::logic;
	contents.header.tile_level = world_geometry::logic_region_level;
	contents.header.engine_hash = Engine;
	auto const stamps{stamp_files(Files)};
	contents.header.source_hash = source_hash(Files, stamps, Settings);
	for (std::size_t start = 0; start < text.size(); start += tape_part_size) {
		auto const length{std::min(tape_part_size, text.size() - start)};
		world_cache::package_block block;
		block.tag = tape_tag;
		block.data.resize(length);
		std::memcpy(block.data.data(), text.data() + start, length);
		contents.package.push_back(std::move(block));
	}
	if (!Statements.statements.empty()) {
		auto const table{encode_statements(Statements)};
		world_cache::package_block block;
		block.tag = statements_tag;
		block.data.resize(table.size());
		std::memcpy(block.data.data(), table.data(), table.size());
		contents.package.push_back(std::move(block));
	}
	{
		auto const table{encode_stamps(stamps)};
		world_cache::package_block block;
		block.tag = stamps_tag;
		block.data.resize(table.size());
		std::memcpy(block.data.data(), table.data(), table.size());
		contents.package.push_back(std::move(block));
	}
	// a failure throws, so the temporary file is removed rather than put in place
	return scene::region_file::write_through_temporary(Filename, [&contents](std::ostream &Output) {
		if (auto const failure{world_cache::write(Output, contents)}; !failure.empty())
			throw std::runtime_error{failure};
	});
}

std::string read(std::string const &Filename, std::uint64_t const Engine, load_settings const &Settings, std::string &Tape) {
	statement_table statements;
	std::vector<std::string> files;
	return read(Filename, Engine, Settings, Tape, statements, files);
}

std::string read(std::string const &Filename, std::uint64_t const Engine, load_settings const &Settings, std::string &Tape, statement_table &Statements, std::vector<std::string> &Files) {
	std::ifstream input{std::filesystem::path{Filename}, std::ios::binary};
	if (!input)
		return "no cache";
	world_cache::reader cache;
	if (auto const error{cache.open(input)}; !error.empty())
		return error;
	if (cache.header().layer != world_cache::layer_kind::logic || cache.header().body.kind != world_geometry::body_kind::plane)
		return "not a cache of the logic on the plane";
	if (cache.header().engine_hash != Engine)
		return "made by another build";
	std::string text;
	std::size_t total{0};
	for (auto const &entry : cache.package())
		total += entry.tag == tape_tag ? entry.raw_size : 0;
	text.reserve(total);
	std::vector<std::byte> part;
	statement_table statements;
	std::vector<file_stamp> stamps;
	for (auto const &entry : cache.package()) {
		if (entry.tag != tape_tag && entry.tag != statements_tag && entry.tag != stamps_tag)
			continue;
		if (auto const error{cache.read_package_block(input, entry, part)}; !error.empty())
			return error;
		if (entry.tag == tape_tag) {
			text.append(reinterpret_cast<char const *>(part.data()), part.size());
		}
		else if (entry.tag == stamps_tag) {
			stamps = decode_stamps(std::string_view{reinterpret_cast<char const *>(part.data()), part.size()});
		}
		else if (!decode_statements(std::string_view{reinterpret_cast<char const *>(part.data()), part.size()}, statements)) {
			return "the statement table doesn't read";
		}
	}
	std::vector<std::string> files;
	std::size_t entries{0};
	if (!parser_tape::check(text, files, entries))
		return "the tape doesn't read";
	if (auto const reason{sources_current(files, stamps, Settings, cache.header().source_hash)}; !reason.empty())
		return reason;
	Tape = std::move(text);
	Statements = std::move(statements);
	Files = std::move(files);
	return {};
}

namespace {

// the end of the statement on the tape: where the next one begins, the last one ahead of the end mark
std::size_t statement_end(statement_table const &Table, std::size_t const Index, std::size_t const Tapesize) {
	return Index + 1 < Table.statements.size() ? static_cast<std::size_t>(Table.statements[Index + 1].offset) : Tapesize - 1;
}

// moves the reader past the entries ahead of the first token
void skip_leading(parser_tape::reader &Reader) {
	while (Reader.next_kind() != parser_tape::entry_kind::token && Reader.next_kind() != parser_tape::entry_kind::end)
		Reader.pop();
}

// whether the statement came from an included file, and the index of the file of its first token: one of the millions of
// statements of a large scenery, so no name of its own
struct statement_origin {
	bool included{false};
	std::uint32_t file{0};
};

statement_origin origin_of(parser_tape::reader &Reader) {
	using enum parser_tape::entry_kind;
	while (Reader.next_kind() != token && Reader.next_kind() != end)
		Reader.pop();
	if (Reader.next_kind() == end)
		return {};
	Reader.pop();
	auto const &state{Reader.current()};
	// index 0 is the scenario file; a file with no name is a text the program made
	return {state.file != 0 && !Reader.file_name(state.file).empty(), state.file};
}

// the place an include of the outermost file opened at within the entries from Begin to End, the last one of them, if any
std::optional<std::size_t> include_opened(std::vector<std::size_t> const &Includes, std::size_t const Begin, std::size_t const End) {
	auto const after{std::ranges::lower_bound(Includes, End)};
	if (after != Includes.begin() && *std::prev(after) >= Begin)
		return *std::prev(after);
	return std::nullopt;
}

// copies the entry of the reader which is neither a token nor a text: a side effect of an include, or an include opened by a file the
// scenario file includes, by which the patch of a tape after an edit finds the statements of the templates (world/worldtapepatch.h).
// the includes the scenario file opens itself stay off the tapes of the segments, as a shared segment is the same whatever the
// scenario around it, and so do the ends of the includes
void copy_other(parser_tape::reader const &Reader, parser_tape::writer &Writer) {
	auto const kind{Reader.next_kind()};
	if (kind == parser_tape::entry_kind::include) {
		if (auto const &include{Reader.next_include()}; include.parent != 0)
			Writer.include(Reader.file_name(include.parent), Reader.file_name(include.file), include);
	}
	else if (kind != parser_tape::entry_kind::include_end)
		Writer.side_effect(kind);
}

// copies the entries the reader is moved over to the writer, or only those ahead of the first token. returns: whether a token of the
// scenario file, the first file of the tape, was among them
bool copy_entries(parser_tape::reader &Reader, parser_tape::writer &Writer, bool const Leading = false) {
	auto scenario{false};
	while (Reader.next_kind() != parser_tape::entry_kind::end) {
		auto const kind{Reader.next_kind()};
		if (kind == parser_tape::entry_kind::token && Leading)
			return scenario;
		if (kind == parser_tape::entry_kind::token) {
			std::string const text{Reader.next_text()};
			Reader.pop();
			auto const &state{Reader.current()};
			Writer.token(text, Reader.file_name(state.file), state);
			scenario = scenario || state.file == 0;
			continue;
		}
		if (kind == parser_tape::entry_kind::text)
			Writer.text(Reader.next_text());
		else
			copy_other(Reader, Writer);
		Reader.pop();
	}
	return scenario;
}

// copies the statement the reader is moved to onto the tape of the segment of the index, and moves it there. one of the shapes of
// the cache leaves only the entries it holds besides its tokens and texts; Leftout is where the first of those left out since the
// last statement copied began, which the next statement copied begins at, so that it holds what they did on the way. returns: whether
// a token of the scenario file, the first file of the tape, was among the entries of the statement, copied or left out
bool copy_statement(parser_tape::reader &Reader, parser_tape::writer &Writer, statement &Item, std::uint32_t const Segment, std::optional<std::size_t> &Leftout) {
	if (Item.cachedShapes) {
		using enum parser_tape::entry_kind;
		if (!Leftout.has_value())
			Leftout = Writer.position();
		auto scenario{false};
		while (Reader.next_kind() != end) {
			auto const kind{Reader.next_kind()};
			if (kind != token && kind != text)
				copy_other(Reader, Writer);
			Reader.pop();
			scenario = scenario || (kind == token && Reader.current().file == 0);
		}
		return scenario;
	}
	Item.offset = Leftout.value_or(Writer.position());
	Item.start = Writer.last_state();
	Item.segment = Segment;
	Leftout.reset();
	return copy_entries(Reader, Writer);
}

// a run of statements of the shapes of the cache alone keeps its last one, which holds what they did on the way
void keep_last_of_shapes(std::span<statement> const Run) {
	if (!Run.empty() && std::ranges::all_of(Run, &statement::cachedShapes))
		Run.back().cachedShapes = false;
}

// the statements of the repeated events as they are once the statements of the shapes of the cache before them are left out of the
// table; the statement of an event is never one of those
void renumber_repeated_events(statement_table &Table) {
	if (Table.repeated_events.empty())
		return;
	std::vector<std::uint64_t> leftout;
	for (std::size_t index = 0; index < Table.statements.size(); ++index) {
		if (Table.statements[index].cachedShapes)
			leftout.push_back(index);
	}
	for (auto &event : Table.repeated_events)
		event.second -= static_cast<std::uint64_t>(std::ranges::lower_bound(leftout, event.second) - leftout.begin());
}

void put_blocks(world_cache::file_contents &Contents, std::uint32_t const Tag, std::string_view const Bytes) {
	for (std::size_t start = 0; start < Bytes.size(); start += tape_part_size) {
		auto const length{std::min(tape_part_size, Bytes.size() - start)};
		world_cache::package_block block;
		block.tag = Tag;
		block.data.resize(length);
		std::memcpy(block.data.data(), Bytes.data() + start, length);
		Contents.package.push_back(std::move(block));
	}
}

// as put_blocks(), with the blocks referring to the bytes rather than holding a copy of them: for the tapes, which can be gigabytes.
// the bytes have to outlive the writing of the file
void refer_blocks(world_cache::file_contents &Contents, std::uint32_t const Tag, std::string_view const Bytes) {
	auto const bytes{std::as_bytes(std::span{Bytes.data(), Bytes.size()})};
	for (std::size_t start = 0; start < bytes.size(); start += tape_part_size) {
		world_cache::package_block block;
		block.tag = Tag;
		block.view = bytes.subspan(start, std::min(tape_part_size, bytes.size() - start));
		Contents.package.push_back(std::move(block));
	}
}

world_cache::file_contents logic_contents(std::uint64_t const Engine, std::uint64_t const Source) {
	world_cache::file_contents contents;
	contents.header.body = world_geometry::body::plane();
	contents.header.layer = world_cache::layer_kind::logic;
	contents.header.tile_level = world_geometry::logic_region_level;
	contents.header.engine_hash = Engine;
	contents.header.source_hash = Source;
	return contents;
}

std::string write_contents(std::string const &Filename, world_cache::file_contents const &Contents) {
	// a failure throws, so the temporary file is removed rather than put in place
	return scene::region_file::write_through_temporary(Filename, [&Contents](std::ostream &Output) {
		if (auto const failure{world_cache::write(Output, Contents)}; !failure.empty())
			throw std::runtime_error{failure};
	});
}

// opens the cache file for its blocks, if it's a cache of the logic of this build
std::string open_cache(std::ifstream &Input, std::uint64_t const Engine, world_cache::reader &Cache) {
	if (!Input)
		return "no cache";
	if (auto const error{Cache.open(Input)}; !error.empty())
		return error;
	if (Cache.header().layer != world_cache::layer_kind::logic || Cache.header().body.kind != world_geometry::body_kind::plane)
		return "not a cache of the logic on the plane";
	if (Cache.header().engine_hash != Engine)
		return "made by another build";
	return {};
}

// the package blocks of the file with the tags asked for, the blocks of each tag joined in their order, and its source hash
std::string read_blocks(std::string const &Filename, std::uint64_t const Engine, std::map<std::uint32_t, std::string> &Blocks, std::uint64_t &Source) {
	std::ifstream input{std::filesystem::path{Filename}, std::ios::binary};
	world_cache::reader cache;
	if (auto const error{open_cache(input, Engine, cache)}; !error.empty())
		return error;
	std::vector<std::byte> part;
	for (auto const &entry : cache.package()) {
		auto const lookup{Blocks.find(entry.tag)};
		if (lookup == Blocks.end())
			continue;
		if (auto const error{cache.read_package_block(input, entry, part)}; !error.empty())
			return error;
		lookup->second.append(reinterpret_cast<char const *>(part.data()), part.size());
	}
	Source = cache.header().source_hash;
	return {};
}

} // namespace

std::uint64_t segment_hash(std::string_view const Tape) {
	return fnv1a(Tape) | 1u;
}

namespace {

// a number for a name of a temporary file of its own, as two games may write the same file at once
std::size_t unique_number() {
	return std::hash<std::thread::id>{}(std::this_thread::get_id()) ^ static_cast<std::size_t>(std::chrono::steady_clock::now().time_since_epoch().count());
}

// the tape blocks of the cache file one after another into the stream, a block at a time, and its source hash
std::string unpack_tape(std::string const &Filename, std::uint64_t const Engine, std::ostream &Output, std::uint64_t &Source) {
	std::ifstream input{std::filesystem::path{Filename}, std::ios::binary};
	world_cache::reader cache;
	if (auto const error{open_cache(input, Engine, cache)}; !error.empty())
		return error;
	std::vector<std::byte> part;
	for (auto const &entry : cache.package()) {
		if (entry.tag != tape_tag)
			continue;
		if (auto const error{cache.read_package_block(input, entry, part)}; !error.empty())
			return error;
		Output.write(reinterpret_cast<char const *>(part.data()), static_cast<std::streamsize>(part.size()));
	}
	Source = cache.header().source_hash;
	return {};
}

// the tape of the shared segment unpacked into a temporary file next to its own and mapped: the replay reads its pages, which the
// system can drop again, rather than private memory. the file goes with the mapping, also when the game ends without letting it go
std::string map_tape(std::string const &Filename, std::uint64_t const Engine, segment &Part, std::uint64_t &Source) {
	auto const temporary{std::format("{}.{:x}.tmp", Filename, unique_number())};
	std::string error;
	{
		std::ofstream output{std::filesystem::path{temporary}, std::ios::binary | std::ios::trunc};
		if (!output)
			return std::format("can't write file \"{}\"", temporary);
		error = unpack_tape(Filename, Engine, output, Source);
		output.close();
		if (error.empty() && !output)
			error = std::format("can't write file \"{}\"", temporary);
	}
	if (error.empty()) {
		Part.mapped = std::make_shared<MappedFile const>(std::filesystem::path{temporary}, true);
		if (Part.mapped->IsMapped())
			return {};
		Part.mapped.reset();
		error = std::format("can't read file \"{}\"", temporary);
	}
	std::error_code ignored;
	std::filesystem::remove(std::filesystem::path{temporary}, ignored);
	return error;
}

// reads the segment named in the list: its tape from the cache of the scenario or from its own file. Mapped: a shared one is mapped
// whatever its size
std::string read_segment(std::string const &Sceneryfolder, std::uint64_t const Engine, std::uint64_t const Size, std::string &Inline, std::size_t &Inlineposition, segment &Part, bool const Mapped = false) {
	if (Part.shared == 0) {
		// past a segment taken over, the bytes are gone: a damaged list naming another one is refused here
		if (Inlineposition > Inline.size() || Size > Inline.size() - Inlineposition)
			return "a segment of the scenario is cut short";
		if (Inlineposition == 0 && Size == Inline.size()) {
			// the only segment of the scenario: its bytes are taken over rather than copied, which would hold them twice for a while
			Part.tape = std::move(Inline);
			Inline.clear();
			Inlineposition = static_cast<std::size_t>(Size);
			return {};
		}
		Part.tape = Inline.substr(Inlineposition, static_cast<std::size_t>(Size));
		Inlineposition += static_cast<std::size_t>(Size);
		return {};
	}
	std::uint64_t hash{0};
	auto const name{segment_file_name(Sceneryfolder, Part.shared)};
	if (Mapped || Size > mapped_segment_minimum) {
		if (auto const error{map_tape(name, Engine, Part, hash)}; !error.empty())
			return std::format("a shared segment \"{}\": {}", name, error);
	}
	else {
		std::map<std::uint32_t, std::string> shared{{tape_tag, {}}};
		if (auto const error{read_blocks(name, Engine, shared, hash)}; !error.empty())
			return std::format("a shared segment \"{}\": {}", name, error);
		Part.tape = std::move(shared[tape_tag]);
	}
	if (hash != Part.shared || Part.bytes().size() != Size || segment_hash(Part.bytes()) != Part.shared)
		return std::format("a shared segment \"{}\" differs from its name", name);
	return {};
}

// the shared segment named in the list left in its file (segment::stored) for ReadSegment(), once the file is found whole: of this build,
// named after its bytes in its header, its blocks of the size of the tape and each as its CRC says, which is read without unpacking it
std::string leaveStored(std::string const &sceneryFolder, std::uint64_t const engine, std::size_t const size, segment &part) {
	auto const name{segment_file_name(sceneryFolder, part.shared)};
	std::ifstream input{std::filesystem::path{name}, std::ios::binary};
	world_cache::reader cache;
	if (auto const error{open_cache(input, engine, cache)}; !error.empty())
		return std::format("a shared segment \"{}\": {}", name, error);
	std::uint64_t blocks{0};
	for (auto const &entry : cache.package()) {
		if (entry.tag != tape_tag)
			continue;
		if (auto const error{cache.check_package_block(input, entry)}; !error.empty())
			return std::format("a shared segment \"{}\": {}", name, error);
		blocks += entry.raw_size;
	}
	if (cache.header().source_hash != part.shared || blocks != size)
		return std::format("a shared segment \"{}\" differs from its name", name);
	part.stored = name;
	part.unread = size;
	return {};
}

} // namespace

std::string ReadSegment(segment &part, std::uint64_t const engine, bool const mapped) {
	if (part.unread == 0)
		return {};
	std::uint64_t hash{0};
	std::string error;
	if (mapped || part.unread > mapped_segment_minimum) {
		error = map_tape(part.stored, engine, part, hash);
	}
	else {
		std::map<std::uint32_t, std::string> shared{{tape_tag, {}}};
		error = read_blocks(part.stored, engine, shared, hash);
		part.tape = std::move(shared[tape_tag]);
	}
	if (error.empty() && (hash != part.shared || part.bytes().size() != part.unread))
		error = "differs from its name";
	if (!error.empty()) {
		std::string{}.swap(part.tape);
		part.mapped.reset();
		return std::format("a shared segment \"{}\": {}", part.stored, error);
	}
	part.unread = 0;
	return {};
}

void LetGoOfSegment(segment &part) {
	if (part.stored.empty() || part.unread != 0)
		return;
	part.unread = part.bytes().size();
	std::string{}.swap(part.tape);
	part.mapped.reset();
}

namespace {

// the file a tape of a segment is written out to, as split_tape() makes it
struct spilled_segment {
	std::string name;
	std::ofstream output;
};

// sends the tape of the segment out to the file as it's made. returns the empty string on success, the reason of the failure otherwise
std::string start_spill(std::string const &Name, parser_tape::writer &Writer, spilled_segment &Spilled) {
	Spilled.name = Name;
	Spilled.output.open(std::filesystem::path{Name}, std::ios::binary | std::ios::trunc);
	if (!Spilled.output)
		return std::format("can't write file \"{}\"", Name);
	Writer.spill(Spilled.output);
	return {};
}

// ends the tape of the segment. one written out to a file stays there, with the hash of its bytes, unless it is too small to be
// shared after all: then it's read back. returns the empty string on success, the reason of the failure otherwise
std::string finish_segment(parser_tape::writer &Writer, bool const Shared, spilled_segment &Spilled, segment &Part) {
	Part.files = Writer.files();
	Part.tape = Writer.finish();
	if (Spilled.name.empty()) {
		Part.shared = (Shared && Part.tape.size() >= shared_segment_minimum) ? segment_hash(Part.tape) : 0;
		return {};
	}
	Spilled.output.close();
	std::string error;
	if (!Spilled.output) {
		error = std::format("can't write file \"{}\"", Spilled.name);
	}
	else {
		MappedFile const bytes{std::filesystem::path{Spilled.name}};
		if (!bytes.IsMapped())
			error = std::format("can't read file \"{}\"", Spilled.name);
		else if (bytes.Bytes().size() >= shared_segment_minimum) {
			Part.shared = segment_hash(bytes.Bytes());
			Part.file = Spilled.name;
			return {};
		}
		else
			Part.tape = bytes.Bytes();
	}
	// the file goes: its tape is held in memory, or it failed and isn't in the segments the caller removes the files of
	std::error_code ignored;
	std::filesystem::remove(std::filesystem::path{Spilled.name}, ignored);
	return error;
}

// a run of statements split_tape() makes a segment of, and its bounds on the whole tape
struct run_span {
	std::size_t first{0};
	std::size_t last{0};
	// where its first statement is copied from, if not from its beginning, and whether its leading entries went with the run before
	std::optional<std::size_t> from;
	bool skipleading{false};
	// the entries of the statement after it which go with it: those up to the opening of the include the next run begins with, or
	// those ahead of the first token of a statement of the scenario file after a run of the included files
	std::optional<std::size_t> opening;
	bool leading{false};
};

// copies the statements of the run, and the entries of the statement after it which go with it, onto the tape of its segment.
// returns: whether a token of the scenario file, the first file of the tape, was among the entries of the statements of the run
bool copy_run(parser_tape::reader &Reader, parser_tape::writer &Writer, statement_table &Table, std::vector<std::string> const &Files, run_span const &Run, std::uint32_t const Segment) {
	auto &statements{Table.statements};
	auto const tapesize{Reader.size()};
	std::optional<std::size_t> leftout;
	auto scenariotokens{false};
	for (auto index{Run.first}; index < Run.last; ++index) {
		auto &item{statements[index]};
		auto const begin{(index == Run.first && Run.from.has_value()) ? *Run.from : static_cast<std::size_t>(item.offset)};
		Reader.seek(begin, statement_end(Table, index, tapesize), item.start, Files);
		if (index == Run.first && Run.skipleading)
			skip_leading(Reader);
		scenariotokens = copy_statement(Reader, Writer, item, Segment, leftout) || scenariotokens;
	}
	if (Run.opening.has_value()) {
		Reader.seek(static_cast<std::size_t>(statements[Run.last].offset), *Run.opening, statements[Run.last].start, Files);
		copy_entries(Reader, Writer);
	}
	else if (Run.leading) {
		Reader.seek(static_cast<std::size_t>(statements[Run.last].offset), statement_end(Table, Run.last, tapesize), statements[Run.last].start, Files);
		copy_entries(Reader, Writer, true);
	}
	return scenariotokens;
}

} // namespace

std::uint64_t quick_hash(std::string_view const Bytes, std::uint64_t Hash) {
	constexpr std::uint64_t multiplier{0x9E3779B97F4A7C15u};
	auto const step{[](std::uint64_t const Value, std::uint64_t const Word) { return std::rotl((Value ^ Word) * multiplier, 29); }};
	std::size_t position{0};
	for (; position + sizeof(std::uint64_t) <= Bytes.size(); position += sizeof(std::uint64_t)) {
		std::uint64_t word{0};
		std::memcpy(&word, Bytes.data() + position, sizeof(word));
		Hash = step(Hash, word);
	}
	std::uint64_t tail{0};
	if (position < Bytes.size())
		std::memcpy(&tail, Bytes.data() + position, Bytes.size() - position);
	Hash = step(step(Hash, tail), Bytes.size());
	// the last steps spread over all the bits
	Hash ^= Hash >> 33;
	Hash *= 0xFF51AFD7ED558CCDu;
	Hash ^= Hash >> 33;
	return Hash;
}

std::uint64_t mix_state(std::uint64_t Hash, parser_tape::state const &State) {
	Hash = mix(Hash, State.file);
	Hash = mix(Hash, State.line);
	Hash = mix(Hash, static_cast<std::uint64_t>(static_cast<std::int64_t>(State.line_main)));
	Hash = mix(Hash, static_cast<std::uint64_t>(State.begin));
	Hash = mix(Hash, static_cast<std::uint64_t>(State.end));
	return mix(Hash, State.layer_file ? 1 : 0);
}

std::uint64_t files_hash(std::vector<std::string> const &Files) {
	auto hash{mix(fnv1a(std::string_view{}), Files.size())};
	for (auto const &name : Files)
		hash = mix(fnv1a(name, hash), name.size());
	return hash;
}

namespace {

// the key of a run of statements: what its segment is copied from. those are its entries up to its first token, the first token as
// it is read, then the bytes of the whole tape from there to the end of the entries after the run which go with it, read from the
// places and with the states of its statements, and how it begins and ends. the state of the first token is taken as it is read, as
// on the tape it is told from that of the token before, which may be one of the scenario file, whose places an edit moves. the same
// key stands for the same segment and the same places of its statements on it. 0 for a run with statements left out.
// Fileshash: files_hash() of the files
std::uint64_t run_key(parser_tape::reader &Reader, std::string_view const Tape, statement_table const &Table, std::vector<std::string> const &Files, run_span const &Run, std::uint64_t const Fileshash) {
	auto const &statements{Table.statements};
	auto const run{std::span{statements}.subspan(Run.first, Run.last - Run.first)};
	if (std::ranges::any_of(run, &statement::cachedShapes))
		return 0;
	auto hash{Fileshash};
	Reader.seek(Run.from.value_or(static_cast<std::size_t>(run.front().offset)), statement_end(Table, Run.first, Tape.size()), run.front().start, Files);
	if (Run.skipleading)
		skip_leading(Reader);
	for (; Reader.next_kind() != parser_tape::entry_kind::token && Reader.next_kind() != parser_tape::entry_kind::end; Reader.pop())
		hash = mix(fnv1a(Reader.next_text(), hash), static_cast<std::uint64_t>(Reader.next_kind()));
	if (Reader.next_kind() != parser_tape::entry_kind::token)
		return 0;
	// the bytes after the first token
	auto const begin{Reader.consumed()};
	hash = fnv1a(Reader.next_text(), hash);
	Reader.pop();
	hash = mix_state(hash, Reader.current());
	auto end{statement_end(Table, Run.last - 1, Tape.size())};
	if (Run.opening.has_value())
		end = *Run.opening;
	else if (Run.leading) {
		Reader.seek(end, statement_end(Table, Run.last, Tape.size()), statements[Run.last].start, Files);
		skip_leading(Reader);
		end = Reader.next_offset();
	}
	if (end < begin)
		return 0;
	hash = quick_hash(Tape.substr(begin, end - begin), hash);
	hash = mix(hash, Run.from.has_value() ? 1 : 0);
	hash = mix(hash, Run.skipleading ? 1 : 0);
	hash = mix(hash, Run.opening.has_value() ? 1 : 0);
	hash = mix(hash, Run.leading ? 1 : 0);
	hash = mix(hash, run.size());
	for (auto const &item : run.subspan(1))
		hash = mix_state(mix(hash, item.offset - begin), item.start);
	return hash | 1u;
}

// what split_tape() copies the statements of a run from onto the tape of its segment
struct run_source {
	parser_tape::reader &reader;
	statement_table &table;
	std::vector<std::string> const &files;
	// the Spillfiles of split_tape()
	std::string const &spillfiles;
};

// sets the end of the run which begins at Run.first, and how the entries of the statement after it go with it. Opened: the place
// the include which the statement of the index begins opens at, if any; Cut: whether the statement of the index begins a segment
// whatever comes before it (split_tape(), Cuts). a run of the included files ends too with its shared_run_statements statements, and
// the run after it, of the same include, keeps the entries ahead of its first token, as any statement in a run does. that cut isn't
// one of Cut: the include goes on past it, so split_tape() doesn't take the run for one holding its include whole, and a run ended
// by Cut takes the leading entries of the statement after it as it did before
template <typename Opened, typename Cut>
void end_run(std::vector<statement_origin> const &Origins, Opened const &opened, Cut const &cut, run_span &Run) {
	auto const shared{Origins[Run.first].included};
	Run.last = Run.first + 1;
	while (Run.last < Origins.size() && Origins[Run.last].included == shared && !(shared && (opened(Run.last).has_value() || Run.last - Run.first == shared_run_statements)) && !cut(Run.last))
		++Run.last;
	Run.opening.reset();
	Run.leading = false;
	if (Run.last == Origins.size())
		return;
	if (auto const opening{opened(Run.last)}; Origins[Run.last].included && opening.has_value())
		Run.opening = opening;
	else
		Run.leading = shared && (!Origins[Run.last].included || cut(Run.last));
}

// makes the tape of the segment of the run, the segment of the index: a shared one, which starts in the file of the run's first token
// (Sharedfile), or one of the scenario. Scenariotokens: whether a token of the scenario file was among its statements. returns the
// empty string on success, the reason of the failure otherwise
std::string make_segment(run_source const &Source, run_span const &Run, std::optional<std::uint32_t> const Sharedfile, std::uint32_t const Index, segment &Part, bool &Scenariotokens) {
	auto const &first{Source.table.statements[Run.first]};
	parser_tape::writer writer;
	// a shared segment starts in the file of its first token, with nothing of the scenario file which led to it. the tokens
	// read from an include know no line of the scenario file (cParser::LineMain() is -1 for them)
	if (Sharedfile.has_value())
		writer.begin(Source.files[*Sharedfile], parser_tape::state{});
	else
		writer.begin(first.start.file < Source.files.size() ? Source.files[first.start.file] : std::string{}, first.start);
	spilled_segment spilled;
	if (auto const error{(Sharedfile.has_value() && !Source.spillfiles.empty()) ? start_spill(std::format("{}{}", Source.spillfiles, Index), writer, spilled) : std::string{}}; !error.empty())
		return error;
	Scenariotokens = copy_run(Source.reader, writer, Source.table, Source.files, Run, Index);
	if (auto const error{finish_segment(writer, Sharedfile.has_value(), spilled, Part)}; !error.empty())
		return error;
	if (Part.shared == 0)
		Part.key = 0;
	return {};
}

// takes the segment of the key over from the cache written before, if it has one of the run's statements: they move to the places
// they have on it. returns: whether it was taken over and held an include whole when it was made (earlier_segment::whole)
bool take_earlier(earlier_cache const &Earlier, std::span<statement> const Run, std::uint32_t const Segment, segment &Part) {
	auto const found{Earlier.segments.find(Part.key)};
	if (Part.key == 0 || found == Earlier.segments.end() || found->second.statements.size() != Run.size())
		return false;
	for (std::size_t index = 0; index < Run.size(); ++index) {
		Run[index].offset = found->second.statements[index].first;
		Run[index].start = found->second.statements[index].second;
		Run[index].segment = Segment;
	}
	Part.shared = found->second.shared;
	Part.taken = found->second.size;
	Part.files = found->second.files;
	return found->second.whole;
}

// the segment of the run: taken over from the cache written before, given and holding it, else made (make_segment()). scenarioTokens:
// whether a token of the scenario file came within the run. returns: the reason of the failure, empty on success
std::string fillSegment(run_source const &source, earlier_cache const *earlier, run_span const &run, std::optional<std::uint32_t> const sharedFile, std::uint32_t const index, segment &part, bool &scenarioTokens) {
	auto earlierwhole{false};
	if (earlier != nullptr)
		earlierwhole = take_earlier(*earlier, std::span{source.table.statements}.subspan(run.first, run.last - run.first), index, part);
	// a segment taken over has the tokens it had when it was made of the same bytes: none of the scenario file only if it held an
	// include whole then
	scenarioTokens = part.taken != 0 && !earlierwhole;
	if (part.taken != 0)
		return {};
	return make_segment(source, run, sharedFile, index, part, scenarioTokens);
}

// whether what ends a run at the statement last comes after the include which opened within the first statement of the run ended: the
// end, a cut, the opening of another include, or a statement of the scenario file. opened, cut: as for end_run()
template <typename Opened, typename Cut>
bool endsPastInclude(std::vector<statement_origin> const &origins, Opened const &opened, Cut const &cut, std::size_t const last) {
	return last == origins.size() || cut(last) || opened(last).has_value() || (!origins[last].included && origins[last].file == 0);
}

} // namespace

std::string split_tape(std::string_view const Tape, std::vector<std::string> const &Files, std::vector<std::size_t> const &Includes, statement_table &Table, std::vector<segment> &Segments, std::string const &Spillfiles, earlier_cache const *Earlier, std::vector<std::size_t> const &Cuts) {
	Segments.clear();
	auto &statements{Table.statements};
	if (statements.empty() || Tape.empty())
		return "no statements";
	// with the include entries, which the tapes of the segments keep (copy_other)
	parser_tape::reader reader{Tape, true};
	std::vector<statement_origin> origins(statements.size());
	for (std::size_t index = 0; index < statements.size(); ++index) {
		auto const begin{static_cast<std::size_t>(statements[index].offset)};
		auto const end{statement_end(Table, index, Tape.size())};
		reader.seek(begin, end, statements[index].start, Files);
		origins[index] = origin_of(reader);
	}
	// the include the statement begins, if any: the last place an include of the outermost file opened at within its entries
	auto const tapesize{Tape.size()};
	auto const opened{[&statements, &Table, &Includes, tapesize](std::size_t const Index) {
		return include_opened(Includes, static_cast<std::size_t>(statements[Index].offset), statement_end(Table, Index, tapesize)); // NOSONAR: statements isn't empty here (the early return above), so the element exists
	}};
	auto const fileshash{files_hash(Files)};
	// the runs of statements of the same origin, each into a tape of its own; a run of the included files ends where another
	// include of the outermost file opens. the entries at the boundary (the end of the group of a template, as an include closes,
	// comes on the tape ahead of the first token after it) go with the run they end: those ahead of the opening of the next include,
	// or ahead of the first token of a statement of the scenario file after a run of the included files. so the bytes of a run are
	// the same whatever the scenario has around it. each statement moves to its segment in place once it was copied: what the
	// copying and opened() read of the statements after it is still their place on the whole tape
	run_source const source{reader, Table, Files, Spillfiles};
	auto const cut{[&Cuts](std::size_t const Index) { return std::ranges::binary_search(Cuts, Index); }};
	run_span run;
	while (run.first < statements.size()) {
		auto const shared{origins[run.first].included};
		end_run(origins, opened, cut, run);
		// the include a shared run may hold whole: the one which opened within its first statement, found before the statement moves
		// to its segment
		auto const opening{shared ? opened(run.first) : std::nullopt};
		keep_last_of_shapes(std::span{statements}.subspan(run.first, run.last - run.first));
		auto const index{static_cast<std::uint32_t>(Segments.size())};
		segment part;
		if (shared)
			part.key = run_key(reader, Tape, Table, Files, run, fileshash);
		auto scenariotokens{false};
		if (auto const error{fillSegment(source, Earlier, run, shared ? std::optional{origins[run.first].file} : std::nullopt, index, part, scenariotokens)}; !error.empty())
			return error;
		// the include which opened within the first statement of a shared run is held whole when nothing of the scenario file came
		// within the run, and what ends the run comes after the include ended
		auto const whole{!scenariotokens && endsPastInclude(origins, opened, cut, run.last)};
		if (part.shared != 0 && whole && opening.has_value())
			part.opening = *opening;
		Segments.push_back(std::move(part));
		run.from = run.opening;
		run.skipleading = run.leading;
		run.first = run.last;
	}
	renumber_repeated_events(Table);
	// the table of a tape of millions of statements gives back the memory of those left out
	if (std::erase_if(statements, [](statement const &Item) { return Item.cachedShapes; }) > 0)
		statements.shrink_to_fit();
	return {};
}

void name_includes(std::vector<segment> &Segments, std::map<std::size_t, std::uint64_t> const &Keys) {
	for (auto &part : Segments) {
		if (auto const key{Keys.find(part.opening)}; part.shared != 0 && key != Keys.end())
			part.include = key->second;
	}
}

namespace {

// the statements of a table recorded on the tape, the others being taken over in runs: their indices in the table, and the places
// among them of those which follow a run (split_tape(), Cuts). returns: false if the runs aren't in the order of the table, apart,
// and within it
bool recorded_statements(std::vector<reused_run> const &Runs, std::size_t const Count, std::vector<std::size_t> &Recorded, std::vector<std::size_t> &Cuts) {
	std::size_t index{0};
	for (auto const &run : Runs) {
		if (run.first < index || run.first > Count || run.count == 0 || run.count > Count - run.first)
			return false;
		for (; index < run.first; ++index)
			Recorded.push_back(index);
		index += run.count;
		if (!Recorded.empty())
			Cuts.push_back(Recorded.size());
	}
	for (; index < Count; ++index)
		Recorded.push_back(index);
	return true;
}

// whether the run takes over the whole of its segment: the statements of the segment in the source table, and only those
bool takes_whole_segment(reused_run const &Run, std::vector<segment> const &Reused, statement_table const &Source) {
	auto const &statements{Source.statements};
	if (Run.segment >= Reused.size() || Run.source >= statements.size() || Run.count > statements.size() - Run.source)
		return false;
	auto const last{Run.source + Run.count};
	auto const own{[&Run](statement const &Item) { return Item.segment == Run.segment; }};
	return std::ranges::all_of(std::span{statements}.subspan(Run.source, Run.count), own) && (Run.source == 0 || !own(statements[Run.source - 1]))
	    && (last == statements.size() || !own(statements[last]));
}

} // namespace

std::string split_reused(std::string_view const Tape, std::vector<std::string> const &Files, std::vector<std::size_t> const &Includes, std::vector<reused_run> const &Runs, std::vector<segment> &Reused, statement_table const &Source, statement_table &Table, std::vector<segment> &Segments, std::string const &Spillfiles) {
	Segments.clear();
	auto &statements{Table.statements};
	std::vector<std::size_t> recordedindices;
	std::vector<std::size_t> cuts;
	if (!recorded_statements(Runs, statements.size(), recordedindices, cuts))
		return "the runs taken over don't lie in the table";
	if (!std::ranges::all_of(Runs, [&Reused, &Source](reused_run const &Run) { return takes_whole_segment(Run, Reused, Source); }))
		return "a run taken over isn't the whole of its segment";
	// the statements of the table keep their numbers, as the repeated events name them (statement_table::repeated_events): none is
	// left out as a statement of the shapes of the cache (world.terrain), whose recording takes over no include
	if (std::ranges::any_of(statements, &statement::cachedShapes))
		return "a statement of the shapes of the cache in a tape with includes taken over";
	statement_table recorded;
	recorded.statements.reserve(recordedindices.size());
	for (auto const index : recordedindices)
		recorded.statements.push_back(statements[index]);
	std::vector<segment> parts;
	if (!recorded.statements.empty()) {
		if (auto const error{split_tape(Tape, Files, Includes, recorded, parts, Spillfiles, nullptr, cuts)}; !error.empty())
			return error;
	}
	// the segments in the order of the statements: those recorded as their first statement comes, those taken over as their run does
	constexpr auto none{static_cast<std::size_t>(-1)};
	std::vector placed(parts.size(), none);
	std::vector taken(Reused.size(), none);
	std::size_t next{0};
	auto run{Runs.begin()};
	for (std::size_t index = 0; index < statements.size();) {
		if (run != Runs.end() && run->first == index) {
			if (taken[run->segment] == none) {
				taken[run->segment] = Segments.size();
				Segments.push_back(std::move(Reused[run->segment]));
			}
			else {
				// the same include again: its segment once more, as a recording would have it
				segment copy{Segments[taken[run->segment]]};
				Segments.push_back(std::move(copy));
			}
			for (std::size_t item = 0; item < run->count; ++item) {
				auto const &from{Source.statements[run->source + item]};
				auto &to{statements[index + item]};
				to.offset = from.offset;
				to.start = from.start;
				to.segment = static_cast<std::uint32_t>(Segments.size() - 1);
			}
			index += run->count;
			++run;
			continue;
		}
		auto const &moved{recorded.statements[next++]};
		if (placed[moved.segment] == none) {
			placed[moved.segment] = Segments.size();
			Segments.push_back(std::move(parts[moved.segment]));
		}
		auto &to{statements[index]};
		to.offset = moved.offset;
		to.start = moved.start;
		to.segment = static_cast<std::uint32_t>(placed[moved.segment]);
		++index;
	}
	return {};
}

std::string_view segment::bytes() const {
	return mapped != nullptr ? mapped->Bytes() : std::string_view{tape};
}

std::size_t segment::Size() const {
	return unread != 0 ? unread : bytes().size();
}

std::string TapeFileName(std::string const &Cachefile) {
	return std::format("{}.{:x}.tape.tmp", Cachefile, unique_number());
}

namespace {

// whether the file is one TapeFileName() names for the cache, or the file of a segment split_tape() made of it:
// <cache>.<hex>.tape.tmp, <cache>.<hex>.tape.tmp.segment<index>
bool is_tape_file(std::u8string_view Name, std::u8string_view const Cache) {
	if (!Name.starts_with(Cache) || !Name.substr(Cache.size()).starts_with(u8"."))
		return false;
	Name.remove_prefix(Cache.size() + 1);
	auto const number{Name.find_first_not_of(u8"0123456789abcdef")};
	if (number == 0 || number == std::u8string_view::npos || !Name.substr(number).starts_with(u8".tape.tmp"))
		return false;
	Name.remove_prefix(number + std::u8string_view{u8".tape.tmp"}.size());
	if (Name.empty())
		return true;
	constexpr std::u8string_view segmentmark{u8".segment"};
	return Name.size() > segmentmark.size() && Name.starts_with(segmentmark) && Name.substr(segmentmark.size()).find_first_not_of(u8"0123456789") == std::u8string_view::npos;
}

} // namespace

void RemoveStaleTapeFiles(std::string const &Cachefile) {
	std::filesystem::path const cache{Cachefile};
	auto const name{cache.filename().u8string()};
	auto const folder{cache.has_parent_path() ? cache.parent_path() : std::filesystem::path{"."}};
	std::error_code error;
	for (std::filesystem::directory_iterator entry{folder, error}; !error && entry != std::filesystem::directory_iterator{}; entry.increment(error)) {
		if (is_tape_file(entry->path().filename().u8string(), name)) {
			std::error_code ignored;
			std::filesystem::remove(entry->path(), ignored);
		}
	}
}

std::filesystem::path OpenTapeFile(std::string const &Cachefile, std::ofstream &Output) {
	RemoveStaleTapeFiles(Cachefile);
	std::filesystem::path file{TapeFileName(Cachefile)};
	Output.open(file, std::ios::binary | std::ios::trunc);
	if (!Output.is_open())
		return {};
	return file;
}

std::string segment_file_name(std::string const &Sceneryfolder, std::uint64_t const Hash) {
	return std::format("{}logic/{:016x}.tape.eu07", Sceneryfolder, Hash);
}

namespace {

// whether the shared segment of the name is there and was made by this build for these bytes: one made by another build is
// refused when read, and is written anew rather than kept
bool segment_is_current(std::string const &Name, std::uint64_t const Engine, std::uint64_t const Hash) {
	std::ifstream input{std::filesystem::path{Name}, std::ios::binary};
	if (!input)
		return false;
	world_cache::reader cache;
	if (auto const error{cache.open(input)}; !error.empty())
		return false;
	auto const &header{cache.header()};
	return header.layer == world_cache::layer_kind::logic && header.body.kind == world_geometry::body_kind::plane && header.engine_hash == Engine
	    && header.source_hash == Hash;
}

// writes a shared segment through a temporary file of a name of its own, so that two games writing the same segment at once don't
// write into one temporary file. the same bytes give the same file, so when the other game put its copy in place first, that one
// is kept
std::string write_segment(std::string const &Name, world_cache::file_contents const &Contents, std::uint64_t const Engine, std::uint64_t const Hash) {
	auto const own{std::format("{}.{:x}", Name, unique_number())};
	if (auto const failure{write_contents(own, Contents)}; !failure.empty())
		return failure;
	std::error_code error;
	std::filesystem::rename(std::filesystem::path{own}, std::filesystem::path{Name}, error);
	if (!error)
		return {};
	std::error_code ignored;
	std::filesystem::remove(std::filesystem::path{own}, ignored);
	if (segment_is_current(Name, Engine, Hash))
		return {};
	return std::format("can't replace file \"{}\": {}", Name, error.message());
}

// the shared segments the list of a cache names
void listed_segments(std::string_view const List, std::set<std::uint64_t> &Listed) {
	std::size_t position{0};
	std::uint64_t count{0};
	if (!get_varint(List, position, count) || count > List.size())
		return;
	for (std::uint64_t index = 0; index < count; ++index) {
		std::uint64_t shared{0};
		std::uint64_t size{0};
		if (!get_varint(List, position, shared) || !get_varint(List, position, size))
			return;
		if (shared != 0)
			Listed.insert(shared);
	}
}

// removes the shared segments of the folder that no current cache of the sceneries in it names any more. each edit of a scenery
// gives its changed part another name, and caches made by another build are written anew, so without this the folder only grows
void remove_unlisted_segments(std::string const &Sceneryfolder, std::uint64_t const Engine) {
	std::filesystem::path const folder{Sceneryfolder.empty() ? std::string{"."} : Sceneryfolder};
	std::filesystem::path const logic{folder / "logic"};
	std::error_code error;
	if (!std::filesystem::is_directory(logic, error))
		return;
	std::set<std::uint64_t> listed;
	for (std::filesystem::recursive_directory_iterator entry{folder, std::filesystem::directory_options::skip_permission_denied, error}, end;
	     !error && entry != end; entry.increment(error)) {
		auto const name{entry->path().filename().string()};
		std::error_code kind;
		if (!name.ends_with(".logic.eu07") || !entry->is_regular_file(kind))
			continue;
		std::map<std::uint32_t, std::string> blocks{{segments_tag, {}}};
		std::uint64_t source{0};
		if (read_blocks(entry->path().string(), Engine, blocks, source).empty())
			listed_segments(blocks[segments_tag], listed);
	}
	if (error)
		return; // a folder that couldn't be read through may hold a cache naming any of them
	for (std::filesystem::directory_iterator entry{logic, error}, end; !error && entry != end; entry.increment(error)) {
		// the names segment_file_name() gives: 16 hexadecimal digits and the extension
		auto const name{entry->path().filename().string()};
		if (name.size() != 16 + std::string_view{".tape.eu07"}.size() || !name.ends_with(".tape.eu07"))
			continue;
		std::uint64_t hash{0};
		if (auto const [parsedend, failure]{std::from_chars(name.data(), name.data() + 16, hash, 16)}; failure != std::errc{} || parsedend != name.data() + 16 || listed.contains(hash))
			continue;
		std::error_code ignored;
		std::filesystem::remove(entry->path(), ignored);
	}
}

} // namespace

namespace {

// the files of each segment by their indices among the files of the whole tape (segment_files_tag): a name the whole tape has more than
// once (those left empty, of a text the program made) by the first of them. returns the empty string on success, the reason of the
// failure otherwise
std::string encode_segment_files(std::vector<segment> const &Segments, std::vector<std::string> const &Files, std::string &Bytes) {
	std::unordered_map<std::string_view, std::uint32_t> indices;
	for (std::size_t index = 0; index < Files.size(); ++index)
		indices.try_emplace(Files[index], static_cast<std::uint32_t>(index));
	put_varint(Bytes, Segments.size());
	for (auto const &part : Segments) {
		put_varint(Bytes, part.files.size());
		for (auto const &name : part.files) {
			auto const found{indices.find(name)};
			if (found == indices.end())
				return std::format("the file \"{}\" of a segment isn't among the files of the tape", name);
			put_varint(Bytes, found->second);
		}
	}
	return {};
}

// the files of each of the Count segments, by their indices among the Files of the whole tape; none if the bytes don't read whole
std::optional<std::vector<std::vector<std::uint32_t>>> decode_segment_files(std::string_view const Bytes, std::size_t const Count, std::size_t const Files) {
	std::size_t position{0};
	std::uint64_t count{0};
	if (!get_varint(Bytes, position, count) || count != Count)
		return std::nullopt;
	std::vector<std::vector<std::uint32_t>> result(Count);
	for (auto &files : result) {
		if (!get_varint(Bytes, position, count) || count > Bytes.size())
			return std::nullopt;
		files.resize(static_cast<std::size_t>(count));
		for (auto &file : files) {
			std::uint64_t index{0};
			if (!get_varint(Bytes, position, index) || index >= Files)
				return std::nullopt;
			file = static_cast<std::uint32_t>(index);
		}
	}
	if (position != Bytes.size())
		return std::nullopt;
	return result;
}

// the names of the files of the FILE block, a line each
std::vector<std::string> file_names(std::string const &Block) {
	std::vector<std::string> files;
	std::istringstream names{Block};
	for (std::string name; std::getline(names, name);)
		files.push_back(name);
	return files;
}

} // namespace

std::string write_split(std::string const &Filename, std::string const &Sceneryfolder, std::vector<segment> const &Segments, std::vector<std::string> const &Files, std::uint64_t const Engine, load_settings const &Settings, statement_table const &Statements) {
	auto const stamps{stamp_files(Files)};
	return write_split(Filename, Sceneryfolder, Segments, Files, stamps, Engine, Settings, Statements);
}

std::string write_split(std::string const &Filename, std::string const &Sceneryfolder, std::vector<segment> const &Segments, std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, std::uint64_t const Engine, load_settings const &Settings, statement_table const &Statements) {
	std::string list;
	std::string keys;
	std::string inline_tapes;
	std::string segmentfiles;
	if (auto const failure{encode_segment_files(Segments, Files, segmentfiles)}; !failure.empty())
		return failure;
	std::string includes;
	put_varint(list, Segments.size());
	put_varint(keys, Segments.size());
	put_varint(includes, settings_hash(Settings));
	for (auto const &part : Segments) {
		put_varint(keys, part.key);
		put_varint(includes, part.include);
		if (part.taken != 0) {
			// taken over from the cache written before: its file holds it already
			put_varint(list, part.shared);
			put_varint(list, part.taken);
			if (auto const name{segment_file_name(Sceneryfolder, part.shared)}; !segment_is_current(name, Engine, part.shared))
				return std::format("the shared segment \"{}\" taken over is gone", name);
			continue;
		}
		// the tape of a segment split_tape() wrote out to a file is read from there, a part at a time as the file is written
		std::optional<MappedFile> spilled;
		std::string_view tape{part.bytes()};
		if (!part.file.empty()) {
			spilled.emplace(std::filesystem::path{part.file});
			if (!spilled->IsMapped())
				return std::format("can't read file \"{}\"", part.file);
			tape = spilled->Bytes();
		}
		put_varint(list, part.shared);
		put_varint(list, tape.size());
		if (part.shared == 0) {
			inline_tapes += tape;
			continue;
		}
		// the same bytes have the same name: a file already there is the one this would write, if this build made it
		auto const name{segment_file_name(Sceneryfolder, part.shared)};
		if (segment_is_current(name, Engine, part.shared))
			continue;
		std::error_code error;
		std::filesystem::create_directories(std::filesystem::path{name}.parent_path(), error);
		auto contents{logic_contents(Engine, part.shared)};
		refer_blocks(contents, tape_tag, tape);
		if (auto const failure{write_segment(name, contents, Engine, part.shared)}; !failure.empty())
			return failure;
	}
	std::string names;
	for (auto const &name : Files) {
		names += name;
		names.push_back('\n');
	}
	auto contents{logic_contents(Engine, source_hash(Files, Stamps, Settings))};
	put_blocks(contents, files_tag, names);
	put_blocks(contents, stamps_tag, encode_stamps(Stamps));
	put_blocks(contents, segments_tag, list);
	put_blocks(contents, keys_tag, keys);
	put_blocks(contents, segment_files_tag, segmentfiles);
	put_blocks(contents, includes_tag, includes);
	refer_blocks(contents, tape_tag, inline_tapes);
	put_blocks(contents, statements_tag, encode_statements(Statements));
	if (auto const failure{write_contents(Filename, contents)}; !failure.empty())
		return failure;
	remove_unlisted_segments(Sceneryfolder, Engine);
	return {};
}

std::string read_earlier(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t const Engine, earlier_cache &Earlier) {
	Earlier.segments.clear();
	std::map<std::uint32_t, std::string> blocks{{segments_tag, {}}, {keys_tag, {}}, {includes_tag, {}}, {statements_tag, {}}, {files_tag, {}}, {segment_files_tag, {}}};
	std::uint64_t source{0};
	if (auto const error{read_blocks(Filename, Engine, blocks, source)}; !error.empty())
		return error;
	std::string_view const list{blocks[segments_tag]};
	std::string_view const keys{blocks[keys_tag]};
	std::string_view const includes{blocks[includes_tag]};
	std::size_t listposition{0};
	std::size_t keyposition{0};
	std::size_t includeposition{0};
	// the includes the segments held whole, when the cache names them (the INCL block, after the hash of the settings)
	std::uint64_t settings{0};
	auto named{get_varint(includes, includeposition, settings)};
	std::uint64_t count{0};
	if (std::uint64_t keycount{0}; !get_varint(list, listposition, count) || !get_varint(keys, keyposition, keycount) || count != keycount || count > list.size())
		return "no keys of the segments";
	statement_table table;
	if (!decode_statements(blocks[statements_tag], table))
		return "the statement table doesn't read";
	// a segment taken over keeps the files of its tape, which the same key gives the same indices among the same files of the tape
	auto const files{file_names(blocks[files_tag])};
	auto const segmentfiles{decode_segment_files(blocks[segment_files_tag], static_cast<std::size_t>(count), files.size())};
	if (!segmentfiles.has_value())
		return "no files of the segments";
	// the key of each segment which can be taken over, 0 for the others
	std::vector<std::uint64_t> taken(static_cast<std::size_t>(count), 0);
	std::unordered_map<std::uint64_t, earlier_segment> segments;
	for (auto &key : taken) {
		std::uint64_t shared{0};
		std::uint64_t size{0};
		if (!get_varint(list, listposition, shared) || !get_varint(list, listposition, size) || !get_varint(keys, keyposition, key))
			return "the list of segments doesn't read";
		std::uint64_t include{0};
		named = named && get_varint(includes, includeposition, include);
		auto const whole{named && include != 0};
		// a key met before stands for the same segment, whose statements that one gets. a segment of no bytes is a damaged list
		if (shared == 0 || key == 0 || size == 0 || !segment_is_current(segment_file_name(Sceneryfolder, shared), Engine, shared) || !segments.try_emplace(key, earlier_segment{shared, static_cast<std::size_t>(size), {}, {}, whole}).second)
			key = 0;
	}
	for (auto const &item : table.statements) {
		if (item.segment < taken.size() && taken[item.segment] != 0)
			segments[taken[item.segment]].statements.emplace_back(item.offset, item.start);
	}
	for (std::size_t index = 0; index < taken.size(); ++index) {
		if (taken[index] == 0)
			continue;
		auto &names{segments[taken[index]].files};
		names.clear();
		for (auto const file : (*segmentfiles)[index])
			names.push_back(files[file]);
	}
	// a statement past the end of its segment is a damaged table: that segment isn't taken over
	std::erase_if(segments, [](std::pair<std::uint64_t const, earlier_segment> const &Item) {
		return std::ranges::any_of(Item.second.statements, [size = Item.second.size](std::pair<std::uint64_t, parser_tape::state> const &Statement) { return Statement.first >= size; });
	});
	Earlier.segments = std::move(segments);
	return {};
}

namespace {

// the segment of the list with its hash read: a shared one left in its file, one of the scenario taken from the tapes the cache holds
std::string readPart(std::string const &sceneryFolder, std::uint64_t const engine, std::uint64_t const size, std::string &inlineTapes, std::size_t &inlinePosition, segment &part) {
	if (part.shared != 0)
		return leaveStored(sceneryFolder, engine, static_cast<std::size_t>(size), part);
	if (auto error{read_segment(sceneryFolder, engine, size, inlineTapes, inlinePosition, part)}; !error.empty())
		return error;
	std::size_t entries{0};
	if (!parser_tape::check(part.bytes(), part.files, entries))
		return "the tape of a segment doesn't read";
	return {};
}

bool withinSegments(statement_table const &table, std::vector<segment> const &parts) {
	return std::ranges::all_of(table.statements, [&parts](statement const &item) { return item.segment < parts.size() && item.offset < parts[item.segment].Size(); });
}

} // namespace

std::string read_split(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t const Engine, load_settings const &Settings, std::vector<segment> &Segments, statement_table &Statements,
                       bool const AbsentStamped) {
	std::map<std::uint32_t, std::string> blocks{{files_tag, {}}, {stamps_tag, {}}, {segments_tag, {}}, {segment_files_tag, {}}, {tape_tag, {}}, {statements_tag, {}}};
	std::uint64_t source{0};
	if (auto const error{read_blocks(Filename, Engine, blocks, source)}; !error.empty())
		return error;
	if (blocks[segments_tag].empty())
		return "not a split cache";
	auto const files{file_names(blocks[files_tag])};
	if (auto const reason{sources_current(files, decode_stamps(blocks[stamps_tag]), Settings, source, AbsentStamped)}; !reason.empty())
		return reason;
	statement_table table;
	if (!decode_statements(blocks[statements_tag], table))
		return "the statement table doesn't read";
	std::string_view const list{blocks[segments_tag]};
	std::size_t position{0};
	std::uint64_t count{0};
	if (!get_varint(list, position, count) || count > list.size())
		return "the list of segments doesn't read";
	auto const segmentfiles{decode_segment_files(blocks[segment_files_tag], static_cast<std::size_t>(count), files.size())};
	if (!segmentfiles.has_value())
		return "no files of the segments";
	std::vector<segment> parts(static_cast<std::size_t>(count));
	std::size_t inlineposition{0};
	auto &inline_tapes{blocks[tape_tag]};
	auto const inlinesize{inline_tapes.size()};
	for (std::size_t index = 0; index < parts.size(); ++index) {
		auto &part{parts[index]};
		std::uint64_t size{0};
		if (!get_varint(list, position, part.shared) || !get_varint(list, position, size) || size == 0)
			return "the list of segments doesn't read";
		if (auto const error{readPart(Sceneryfolder, Engine, size, inline_tapes, inlineposition, part)}; !error.empty())
			return error;
		if (part.shared != 0)
			std::ranges::transform((*segmentfiles)[index], std::back_inserter(part.files), [&files](std::uint32_t const file) { return files[file]; });
	}
	if (position != list.size() || inlineposition != inlinesize)
		return "the list of segments doesn't match the tapes";
	if (!withinSegments(table, parts))
		return "a statement lies outside the segments";
	Segments = std::move(parts);
	Statements = std::move(table);
	return {};
}

std::string read_split_blocks(std::string const &Filename, std::uint64_t const Engine, split_blocks &Blocks) {
	std::map<std::uint32_t, std::string> blocks{{files_tag, {}}, {stamps_tag, {}}, {segments_tag, {}}, {keys_tag, {}}, {includes_tag, {}}, {segment_files_tag, {}}, {tape_tag, {}}, {statements_tag, {}}};
	split_blocks result;
	if (auto const error{read_blocks(Filename, Engine, blocks, result.source)}; !error.empty())
		return error;
	result.files = file_names(blocks[files_tag]);
	result.stamps = decode_stamps(blocks[stamps_tag]);
	if (result.stamps.size() != result.files.size())
		return "the files have no stamps";
	std::string_view const list{blocks[segments_tag]};
	std::string_view const keys{blocks[keys_tag]};
	std::string_view const includes{blocks[includes_tag]};
	std::size_t listposition{0};
	std::size_t keyposition{0};
	std::size_t includeposition{0};
	std::uint64_t count{0};
	if (std::uint64_t keycount{0}; !get_varint(list, listposition, count) || !get_varint(keys, keyposition, keycount) || count != keycount || count == 0 || count > list.size())
		return "not a split cache with the keys of its segments";
	// the hash of the settings ahead of the includes, which the write makes anew
	if (std::uint64_t settings{0}; !get_varint(includes, includeposition, settings))
		return "no includes of the segments";
	auto const segmentfiles{decode_segment_files(blocks[segment_files_tag], static_cast<std::size_t>(count), result.files.size())};
	if (!segmentfiles.has_value())
		return "no files of the segments";
	result.segments.resize(static_cast<std::size_t>(count));
	for (std::size_t index = 0; index < result.segments.size(); ++index) {
		auto &item{result.segments[index]};
		if (!get_varint(list, listposition, item.shared) || !get_varint(list, listposition, item.size) || !get_varint(keys, keyposition, item.key) || !get_varint(includes, includeposition, item.include))
			return "the list of segments doesn't read";
		item.files = (*segmentfiles)[index];
	}
	if (listposition != list.size() || keyposition != keys.size() || includeposition != includes.size())
		return "the list of segments doesn't read";
	if (!decode_statements(blocks[statements_tag], result.statements))
		return "the statement table doesn't read";
	result.inline_tapes = std::move(blocks[tape_tag]);
	Blocks = std::move(result);
	return {};
}

std::string read_shared_segment(std::string const &Sceneryfolder, std::uint64_t const Engine, std::uint64_t const Shared, std::uint64_t const Size, std::string &Tape) {
	auto const name{segment_file_name(Sceneryfolder, Shared)};
	std::map<std::uint32_t, std::string> blocks{{tape_tag, {}}};
	std::uint64_t hash{0};
	if (auto const error{read_blocks(name, Engine, blocks, hash)}; !error.empty())
		return std::format("a shared segment \"{}\": {}", name, error);
	auto &tape{blocks[tape_tag]};
	if (hash != Shared || tape.size() != Size || segment_hash(tape) != Shared)
		return std::format("a shared segment \"{}\" differs from its name", name);
	Tape = std::move(tape);
	return {};
}

std::vector<bool> SegmentsInUse(statement_table const &table, std::size_t const segments, std::vector<std::size_t> const &statements) {
	std::vector<bool> used(segments, false);
	for (auto const index : statements)
		if (index < table.statements.size() && table.statements[index].segment < segments)
			used[table.statements[index].segment] = true;
	return used;
}

std::size_t KeptStatements::Find(std::size_t const index) const {
	auto const place{std::ranges::lower_bound(indices, index)};
	return (place == indices.end() || *place != index) ? std::string::npos : static_cast<std::size_t>(place - indices.begin());
}

KeptStatements KeepStatements(statement_table const &table, std::vector<std::size_t> indices, std::vector<std::size_t> const &sizes) {
	std::erase_if(indices, [&table](std::size_t const index) { return index >= table.statements.size(); });
	std::ranges::sort(indices);
	auto const [last, end]{std::ranges::unique(indices)};
	indices.erase(last, end);
	KeptStatements kept;
	kept.statements.reserve(indices.size());
	kept.ends.reserve(indices.size());
	std::vector renumbered(table.contexts.size(), std::numeric_limits<std::uint32_t>::max());
	for (auto const index : indices) {
		auto item{table.statements[index]};
		auto const next{index + 1};
		kept.ends.push_back((next < table.statements.size() && table.statements[next].segment == item.segment) ? table.statements[next].offset
		                                                                                                       : sizes[item.segment] - 1);
		if (item.context < renumbered.size()) {
			if (renumbered[item.context] == std::numeric_limits<std::uint32_t>::max()) {
				renumbered[item.context] = static_cast<std::uint32_t>(kept.contexts.size());
				kept.contexts.push_back(table.contexts[item.context]);
			}
			item.context = renumbered[item.context];
		}
		kept.statements.push_back(item);
	}
	kept.indices = std::move(indices);
	return kept;
}

namespace {

// the tape held in memory moved into a temporary file of the name and mapped from there. returns: false, the tape staying in memory,
// when the file can't be written or mapped
bool mapHeldTape(segment &part, std::string const &filename) {
	std::filesystem::path const temporary{TapeFileName(filename)};
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output.write(part.tape.data(), static_cast<std::streamsize>(part.tape.size()));
		output.close();
		if (!output) {
			std::error_code ignored;
			std::filesystem::remove(temporary, ignored);
			return false;
		}
	}
	// the file goes with the mapping
	auto mapped{std::make_shared<MappedFile const>(temporary, true)};
	if (!mapped->IsMapped() || mapped->Bytes() != part.tape) {
		mapped.reset();
		std::error_code ignored;
		std::filesystem::remove(temporary, ignored);
		return false;
	}
	part.mapped = std::move(mapped);
	std::string{}.swap(part.tape);
	return true;
}

} // namespace

KeptSegments KeepSegments(std::vector<segment> &segments, std::vector<bool> const &used, std::string const &filename) {
	KeptSegments result;
	for (std::size_t index = 0; index < segments.size(); ++index) {
		auto &part{segments[index]};
		if (index >= used.size() || !used[index]) {
			result.dropped += part.tape.capacity() + (part.mapped != nullptr ? part.mapped->Bytes().size() : 0);
			std::string{}.swap(part.tape);
			part.mapped.reset();
			continue;
		}
		if (part.mapped != nullptr || part.tape.empty())
			continue;
		auto const held{part.tape.capacity()};
		if (mapHeldTape(part, filename))
			result.mapped += held;
		else
			result.held += held;
	}
	return result;
}

std::optional<StatementToReplay> ToReplay(statement_table const &table, KeptStatements const &kept, std::vector<segment> const &segments, std::size_t const index) {
	if (!kept.indices.empty()) {
		auto const place{kept.Find(index)};
		if (place == std::string::npos)
			return std::nullopt;
		auto const &item{kept.statements[place]};
		return StatementToReplay{&item, static_cast<std::size_t>(kept.ends[place]), &kept.contexts[item.context]};
	}
	if (index >= table.statements.size())
		return std::nullopt;
	auto const &item{table.statements[index]};
	// the statement ends where the next one of its segment begins, the last one ahead of the end mark of the tape of the segment
	auto const next{index + 1};
	auto const end{(next < table.statements.size() && table.statements[next].segment == item.segment) ? static_cast<std::size_t>(table.statements[next].offset)
	                                                                                                   : segments[item.segment].Size() - 1};
	return StatementToReplay{&item, end, &table.contexts[item.context]};
}

namespace {

// whether every file but the first (the scenario file) is as stamped. returns the empty string if so, the reason why not otherwise
std::string includes_current(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps) {
	if (Files.empty() || Stamps.size() != Files.size())
		return "the files have no stamps";
	std::string reason;
	for (std::size_t index = 1; index < Files.size(); ++index)
		if (!stamp_current(Files[index], Stamps[index])) {
			reason = std::format("the file \"{}\" changed", Files[index]);
			break;
		}
	save_stamp_memo();
	return reason;
}

// the segments the list names, with the includes they hold whole, and the tapes of the shared ones among those
std::string read_includes(std::string_view const List, std::string_view const Includes, std::string const &Sceneryfolder, std::uint64_t const Engine, reusable_cache &Cache) {
	std::size_t position{0};
	std::size_t keyposition{0};
	std::uint64_t count{0};
	std::uint64_t settings{0};
	if (!get_varint(List, position, count) || count > List.size() || !get_varint(Includes, keyposition, settings))
		return "the list of segments doesn't read";
	Cache.segments.resize(static_cast<std::size_t>(count));
	std::string none;
	std::size_t noneposition{0};
	for (std::size_t index = 0; index < Cache.segments.size(); ++index) {
		auto &part{Cache.segments[index]};
		std::uint64_t size{0};
		if (!get_varint(List, position, part.shared) || !get_varint(List, position, size) || !get_varint(Includes, keyposition, part.include))
			return "the list of segments doesn't read";
		if (part.shared == 0 || part.include == 0)
			continue;
		// mapped: the segments stay until the recording is written, the system can drop their pages while the rest is read
		if (auto const error{read_segment(Sceneryfolder, Engine, size, none, noneposition, part, true)}; !error.empty())
			return error;
		std::size_t entries{0};
		if (!parser_tape::check(part.bytes(), part.files, entries))
			return "the tape of a segment doesn't read";
		Cache.includes.try_emplace(part.include, index);
	}
	if (position != List.size() || keyposition != Includes.size())
		return "the list of segments doesn't match the includes";
	return {};
}

} // namespace

std::string read_reusable(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t const Engine, load_settings const &Settings, reusable_cache &Cache) {
	std::map<std::uint32_t, std::string> blocks{{files_tag, {}}, {stamps_tag, {}}, {segments_tag, {}}, {includes_tag, {}}, {statements_tag, {}}};
	std::uint64_t source{0};
	if (auto const error{read_blocks(Filename, Engine, blocks, source)}; !error.empty())
		return error;
	std::string_view const includes{blocks[includes_tag]};
	std::size_t position{0};
	std::uint64_t settings{0};
	if (blocks[segments_tag].empty() || !get_varint(includes, position, settings))
		return "no includes named";
	if (settings != settings_hash(Settings))
		return "the settings changed";
	reusable_cache cache;
	std::istringstream names{blocks[files_tag]};
	for (std::string name; std::getline(names, name);)
		cache.files.push_back(name);
	if (auto const reason{includes_current(cache.files, decode_stamps(blocks[stamps_tag]))}; !reason.empty())
		return reason;
	statement_table table;
	if (!decode_statements(blocks[statements_tag], table))
		return "the statement table doesn't read";
	// of the table only the places of the statements on the tapes of their segments are taken over
	cache.statements.statements = std::move(table.statements);
	if (auto const error{read_includes(blocks[segments_tag], includes, Sceneryfolder, Engine, cache)}; !error.empty())
		return error;
	if (cache.includes.empty())
		return "no include is held whole by a shared segment";
	cache.first.assign(cache.segments.size(), 0);
	cache.count.assign(cache.segments.size(), 0);
	for (std::size_t index = 0; index < cache.statements.statements.size(); ++index) {
		auto const part{cache.statements.statements[index].segment};
		if (part >= cache.segments.size())
			return "a statement lies outside the segments";
		if (cache.count[part] == 0)
			cache.first[part] = index;
		++cache.count[part];
	}
	Cache = std::move(cache);
	return {};
}

} // namespace world_logic_cache
