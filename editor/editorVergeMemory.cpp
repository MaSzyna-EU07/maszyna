/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#include "stdafx.h"
#include "editor/editorVergeMemory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <map>
#include <numeric>
#include <ranges>
#include <set>
#include <span>
#include <utility>

#include "zstd.h"

namespace verge
{

namespace
{

std::string_view constexpr fileMark{"EU07VERGE2"};
std::string_view constexpr firstMark{"EU07VERGE1"}; // of the files without the samples found the same
std::size_t constexpr mostBytes{std::size_t{1} << 31U}; // of a memory unpacked: a larger one isn't written, and read it's a broken file
int constexpr mostSamples{4096}; // along the side of a chunk
int constexpr packLevel{3};

glm::dvec2 placeOf(glm::dvec2 const &corner, int const samples, std::size_t const sample)
{
	auto const side{static_cast<std::size_t>(samples) + 1};
	return corner + heightmap::chunk_size / samples * glm::dvec2{static_cast<double>(sample % side), static_cast<double>(sample / side)};
}

void dropEmpty(Sheet &sheet)
{
	std::erase_if(sheet.of, [](auto const &entry) { return std::ranges::all_of(entry.second, [](std::uint8_t const value) { return value == 0; }); });
	if (sheet.of.empty())
		sheet.samples = 0;
}

struct SheetBack
{
	Sheet sheet;
	Kept kept;
	bool full{false};
	bool unknown{false};
};

struct PutBackOrder
{
	glm::dvec2 corner;
	std::size_t most; // entries a chunk has room for
	std::function<bool(glm::dvec2 const &)> const &taken;
	bool keep;
	bool whole; // the shares of a sample add up to the whole ground
	std::vector<Trace const *> others; // of the other strips
};

// whether the strip lies on the sample
bool holds(Trace const &trace, std::size_t const sample)
{
	return false == trace.before.SameAt(trace.made, sample) || false == trace.same.SameAt({}, sample);
}

// whether the sample is as another strip made it
bool madeByOther(Sheet const &now, std::size_t const sample, std::vector<Trace const *> const &others)
{
	return std::ranges::any_of(others, [&now, sample](Trace const *other) { return false == other->before.SameAt(other->made, sample) && now.SameAt(other->made, sample); });
}

// the samples to go back to what was there before the strip; the others changed since are kept
std::vector<std::size_t> samplesBack(Sheet const &now, Trace const &trace, PutBackOrder const &order, Kept &kept)
{
	std::vector<std::size_t> back;
	for (std::size_t sample = 0; sample < now.Count(); ++sample)
	{
		if (false == holds(trace, sample))
			continue;
		if (now.SameAt(trace.made, sample))
		{
			if (false == trace.before.SameAt(trace.made, sample))
				back.push_back(sample);
			continue;
		}
		auto const own{false == madeByOther(now, sample, order.others) && false == order.taken(placeOf(order.corner, now.samples, sample))};
		if (own && false == order.keep)
			back.push_back(sample);
		else
			kept.Keep(sample, own);
	}
	return back;
}

// the entries the sheet can have with the samples put back: those it still uses, and of the ones to come in the ones covering the most.
// The first is the one which stands in for those with no room
struct Room
{
	std::vector<std::uint16_t> entries;
	bool Holds(std::uint16_t const index) const { return std::ranges::find(entries, index) != entries.end(); }
};
Room roomOf(Sheet const &left, Sheet const &before, std::vector<std::size_t> const &back, std::size_t const most)
{
	std::map<std::uint16_t, std::size_t> weights;
	for (auto const &[index, values] : before.of)
		if (auto const weight{std::accumulate(back.begin(), back.end(), std::size_t{0}, [&values](std::size_t const sum, std::size_t const sample) { return sum + values[sample]; })}; weight > 0)
			weights[index] = weight;
	std::set<std::uint16_t> used;
	for (auto const &[index, values] : left.of)
		if (std::ranges::any_of(values, [](std::uint8_t const value) { return value > 0; }))
			used.insert(index);
	std::vector<std::uint16_t> wanted;
	std::ranges::copy(std::views::keys(weights), std::back_inserter(wanted));
	std::ranges::stable_sort(wanted, std::greater{}, [&weights](std::uint16_t const index) { return weights.at(index); });
	Room room;
	auto free{most - std::min(most, used.size())};
	for (auto const index : wanted)
	{
		if (false == used.contains(index) && free == 0)
			continue;
		free -= used.contains(index) ? 0 : 1;
		room.entries.push_back(index);
	}
	if (room.entries.empty())
		room.entries.assign(used.begin(), used.end());
	return room;
}

// the sample as it was before, but for the entries with no room. whole: the shares add up to the whole ground (the textures), so the
// share of those goes to the largest one there; returns whether there were any
bool putSample(Sheet &sheet, Sheet const &before, std::size_t const sample, Room const &room, bool const whole)
{
	std::uint8_t lost{0};
	std::uint8_t largest{0};
	auto to{room.entries.empty() ? std::uint16_t{0} : room.entries.front()};
	for (auto const &[index, values] : before.of)
	{
		if (sample >= values.size() || values[sample] == 0)
			continue;
		if (false == room.Holds(index))
		{
			lost = static_cast<std::uint8_t>(lost + values[sample]); // the shares of a sample never add up to more than 255
			continue;
		}
		sheet.Put(index, sample, values[sample]);
		if (values[sample] > largest)
		{
			largest = values[sample];
			to = index;
		}
	}
	if (lost > 0 && whole)
		sheet.Put(to, sample, static_cast<std::uint8_t>(largest + lost));
	return lost > 0;
}

SheetBack putBack(Sheet const &now, Trace const &trace, PutBackOrder const &order)
{
	SheetBack result{now, {order.corner, now.samples}};
	// with the samples laid out in another way since, nothing can be told of them
	if (trace.made.samples != now.samples && trace.before.samples != now.samples && trace.same.samples != now.samples)
	{
		result.unknown = trace.made.samples > 0 || trace.before.samples > 0;
		return result;
	}
	auto const back{samplesBack(now, trace, order, result.kept)};
	for (auto const sample : back)
		result.sheet.Clear(sample);
	auto const room{roomOf(result.sheet, trace.before, back, order.most)};
	for (auto const sample : back)
		result.full = putSample(result.sheet, trace.before, sample, room, order.whole) || result.full;
	return result;
}

// the sheet with another number of samples, each as the nearest one it had
Sheet fitted(Sheet const &sheet, int const samples)
{
	if (sheet.samples == samples)
		return sheet;
	Sheet result{.samples = samples};
	auto const side{static_cast<std::size_t>(samples) + 1};
	auto const nearest = [&sheet, samples](std::size_t const at) { return (2 * at * static_cast<std::size_t>(sheet.samples) + static_cast<std::size_t>(samples)) / (2 * static_cast<std::size_t>(samples)); };
	for (auto const &[index, values] : sheet.of)
	{
		auto &own{result.of[index]};
		own.reserve(side * side);
		for (std::size_t sample = 0; sample < side * side; ++sample)
			own.push_back(values[nearest(sample / side) * (static_cast<std::size_t>(sheet.samples) + 1) + nearest(sample % side)]);
	}
	return result;
}

// the samples the memory of a chunk goes by: those of what was kept, or of the chunk as it was
int samplesOf(Sheet const &start, Sheet const &laid, Kept const &kept)
{
	if (kept.Count() > 0)
		return kept.Samples();
	return start.of.empty() ? laid.samples : start.samples;
}

Trace remembered(Sheet const &from, Sheet const &to, Trace const &old, Kept const &kept, PutBackOrder const &order, std::function<bool(glm::dvec2 const &)> const &covered)
{
	Trace trace;
	auto const samples{samplesOf(from, to, kept)};
	auto const start{fitted(from, samples)};
	auto const laid{fitted(to, samples)};
	trace.before.samples = samples;
	trace.made.samples = samples;
	trace.same.samples = samples;
	for (std::size_t sample = 0; sample < trace.made.Count(); ++sample)
	{
		if (kept.At(sample))
		{
			if (order.taken(placeOf(order.corner, samples, sample)))
				continue;
			trace.before.Copy(old.before, sample);
			trace.made.Copy(old.made, sample);
			trace.same.Copy(old.same, sample);
		}
		else if (false == start.SameAt(laid, sample))
		{
			trace.before.Copy(start, sample);
			trace.made.Copy(laid, sample);
		}
		else if (covered && covered(placeOf(order.corner, samples, sample)))
		{
			trace.before.Copy(laid, sample);
			trace.made.Copy(laid, sample);
			trace.same.Put(0, sample, 1);
		}
	}
	dropEmpty(trace.before);
	dropEmpty(trace.made);
	dropEmpty(trace.same);
	return trace;
}

void handDown(Trace &over, Trace const &gone, Trace const &still)
{
	auto const samples{std::max({over.before.samples, over.made.samples, over.same.samples})};
	if (samples == 0 || samples != std::max(gone.before.samples, gone.made.samples))
		return;
	// one with nothing in it has no samples, and is about to get some
	over.before.samples = samples;
	over.made.samples = samples;
	over.same.samples = samples;
	for (std::size_t sample = 0; sample < over.made.Count(); ++sample)
	{
		if (auto const covered{false == gone.before.SameAt(gone.made, sample) && holds(over, sample) && over.before.SameAt(gone.made, sample)}; false == covered || (still.before.SameAt(gone.before, sample) && still.made.SameAt(gone.made, sample)))
			continue;
		auto const same{over.before.SameAt(over.made, sample)};
		over.before.Copy(gone.before, sample);
		if (same) // the one gone had made it so, and the ground there is taken back with it
			over.made.Copy(gone.before, sample);
		else if (over.before.SameAt(over.made, sample))
			over.same.Put(0, sample, 1);
	}
	dropEmpty(over.before);
	dropEmpty(over.made);
	dropEmpty(over.same);
}

// the slots of the chunk filled from the sheet, in the order of the slots it had, the new ones after them
template <std::size_t Most_> std::vector<std::uint8_t> slotsOf(Sheet const &sheet, std::array<std::uint16_t, Most_> &slots)
{
	std::vector<std::uint16_t> order;
	std::ranges::copy_if(slots, std::back_inserter(order), [&sheet](std::uint16_t const index) { return sheet.of.contains(index); });
	for (auto const index : std::views::keys(sheet.of))
		if (std::ranges::find(order, index) == order.end())
			order.push_back(index);
	slots.fill(heightmap::no_layer);
	std::ranges::copy(order, slots.begin()); // no more than there's room for: roomOf() sees to it
	std::vector<std::uint8_t> planes;
	for (auto const index : order)
		planes.insert(planes.end(), sheet.of.at(index).begin(), sheet.of.at(index).end());
	return planes;
}

void setPaint(heightmap::chunk_data &chunk, Sheet sheet)
{
	dropEmpty(sheet);
	if (sheet.samples == 0)
		return; // a chunk always has a texture
	chunk.weights = slotsOf(sheet, chunk.layers);
	chunk.paint = sheet.samples;
	// with a single texture left the samples go, and come back as the default ones: other ones are left, or the samples kept would
	// be told of other places
	if (sheet.samples == heightmap::default_paint_samples)
		chunk.compact_layers();
}

void setGrass(heightmap::chunk_data &chunk, Sheet sheet)
{
	dropEmpty(sheet);
	chunk.grass_density = slotsOf(sheet, chunk.grass_kinds);
	chunk.grass = sheet.samples;
	chunk.compact_grass();
}

// ---- the file

class Writer
{
  public:
	void Number(std::int64_t const value)
	{
		for (int i = 0; i < 8; ++i)
			m_bytes.push_back(static_cast<std::uint8_t>(static_cast<std::uint64_t>(value) >> (8 * i)));
	}
	void Text(std::string_view const text)
	{
		Number(std::ssize(text));
		m_bytes.insert(m_bytes.end(), text.begin(), text.end());
	}
	void Put(Sheet const &sheet)
	{
		Number(sheet.samples);
		Number(std::ssize(sheet.of));
		for (auto const &[index, values] : sheet.of)
		{
			Number(index);
			m_bytes.insert(m_bytes.end(), values.begin(), values.end());
		}
	}
	std::vector<std::uint8_t> const &Bytes() const { return m_bytes; }

  private:
	std::vector<std::uint8_t> m_bytes;
};

// reads what the Writer wrote; past the end, or with a number which can't be, it's broken and gives nothing more
class Reader
{
  public:
	explicit Reader(std::span<std::uint8_t const> const bytes) : m_bytes{bytes} {}
	std::int64_t Number(std::int64_t const least, std::int64_t const most)
	{
		auto const part{take(8)};
		std::uint64_t value{0};
		for (std::size_t i = 0; i < part.size(); ++i)
			value |= static_cast<std::uint64_t>(part[i]) << (8 * i);
		if (auto const number{static_cast<std::int64_t>(value)}; number >= least && number <= most)
			return number;
		m_sound = false;
		return least;
	}
	std::size_t Count() { return static_cast<std::size_t>(Number(0, static_cast<std::int64_t>(m_bytes.size()))); }
	std::string Text()
	{
		auto const part{take(Count())};
		return {part.begin(), part.end()};
	}
	Sheet TakeSheet()
	{
		Sheet sheet;
		sheet.samples = static_cast<int>(Number(0, mostSamples));
		auto const count{Count()};
		for (std::size_t i = 0; i < count && m_sound; ++i)
		{
			auto const index{static_cast<std::uint16_t>(Number(0, heightmap::no_layer - 1))};
			auto const part{take(sheet.Count())};
			sheet.of[index].assign(part.begin(), part.end());
		}
		return sheet;
	}
	bool Sound() const { return m_sound; }

  private:
	std::span<std::uint8_t const> take(std::size_t const count)
	{
		if (false == m_sound || count > m_bytes.size())
		{
			m_sound = false;
			return {};
		}
		auto const part{m_bytes.first(count)};
		m_bytes = m_bytes.subspan(count);
		return part;
	}

	std::span<std::uint8_t const> m_bytes;
	bool m_sound{true};
};

void putNames(Writer &writer, std::vector<std::string> const &names)
{
	writer.Number(std::ssize(names));
	for (auto const &name : names)
		writer.Text(name);
}

// the index in the palette now of each entry the file was written with
using Moved = std::vector<std::optional<std::uint16_t>>;
Moved takeNames(Reader &reader, std::vector<std::string> const &names)
{
	Moved moved;
	auto const count{reader.Count()};
	for (std::size_t i = 0; i < count; ++i)
	{
		if (false == reader.Sound())
			break;
		auto const name{reader.Text()};
		// two entries may be named the same: the one at its old place comes first
		if (i < names.size() && names[i] == name)
			moved.emplace_back(static_cast<std::uint16_t>(i));
		else if (auto const there{std::ranges::find(names, name)}; there != names.end())
			moved.emplace_back(static_cast<std::uint16_t>(there - names.begin()));
		else
			moved.emplace_back(std::nullopt);
	}
	return moved;
}

// the sheet with the indices of the palette now; false when one of them isn't there any more
bool move(Sheet &sheet, Moved const &moved)
{
	Shares8 result;
	for (auto &[index, values] : sheet.of)
	{
		if (index >= moved.size() || false == moved[index].has_value() || false == result.try_emplace(*moved[index], std::move(values)).second)
			return false;
	}
	sheet.of = std::move(result);
	return true;
}

// whether the two sheets can be of one place: with as many samples, where both have any
bool sound(Trace const &trace)
{
	auto const none = [](Sheet const &sheet) { return sheet.samples == 0; };
	if (std::ranges::any_of(std::array{&trace.before, &trace.made, &trace.same}, [&none](Sheet const *const sheet) { return none(*sheet) && false == sheet->of.empty(); }))
		return false;
	auto const alike = [&none](Sheet const &one, Sheet const &other) { return none(one) || none(other) || one.samples == other.samples; };
	return alike(trace.before, trace.made) && alike(trace.before, trace.same) && alike(trace.made, trace.same);
}

MemoryRead takeMemory(Reader &reader, bool const first, Moved const &paint, Moved const &grass)
{
	std::int64_t constexpr farthest{1000000};
	MemoryRead read;
	auto const count{reader.Count()};
	for (std::size_t i = 0; i < count; ++i)
	{
		if (false == reader.Sound())
			break;
		auto const x{static_cast<int>(reader.Number(-farthest, farthest))};
		auto const z{static_cast<int>(reader.Number(-farthest, farthest))};
		ChunkMemory chunk;
		chunk.paint.before = reader.TakeSheet();
		chunk.paint.made = reader.TakeSheet();
		chunk.grass.before = reader.TakeSheet();
		chunk.grass.made = reader.TakeSheet();
		if (false == first)
		{
			chunk.paint.same = reader.TakeSheet();
			chunk.grass.same = reader.TakeSheet();
		}
		if (sound(chunk.paint) && sound(chunk.grass) && move(chunk.paint.before, paint) && move(chunk.paint.made, paint) && move(chunk.grass.before, grass) && move(chunk.grass.made, grass))
			read.memory.try_emplace({x, z}, std::move(chunk));
		else
			++read.lost;
	}
	return read;
}

bool marked(std::vector<std::uint8_t> const &bytes, std::string_view const mark)
{
	return bytes.size() > mark.size() && std::equal(mark.begin(), mark.end(), bytes.begin());
}

std::optional<std::vector<std::uint8_t>> unpacked(std::vector<std::uint8_t> const &bytes)
{
	if (false == marked(bytes, fileMark) && false == marked(bytes, firstMark))
		return std::nullopt;
	std::span const packed{std::span{bytes}.subspan(fileMark.size())};
	auto const size{ZSTD_getFrameContentSize(packed.data(), packed.size())};
	if (size == ZSTD_CONTENTSIZE_ERROR || size == ZSTD_CONTENTSIZE_UNKNOWN || size > mostBytes)
		return std::nullopt;
	std::vector<std::uint8_t> plain(static_cast<std::size_t>(size));
	if (auto const got{ZSTD_decompress(plain.data(), plain.size(), packed.data(), packed.size())}; ZSTD_isError(got) != 0 || got != plain.size())
		return std::nullopt;
	return plain;
}

} // namespace

bool Sheet::SameAt(Sheet const &other, std::size_t const sample) const
{
	auto const at = [sample](Sheet const &sheet, std::uint16_t const index) {
		auto const found{sheet.of.find(index)};
		return found != sheet.of.end() && sample < found->second.size() ? found->second[sample] : std::uint8_t{0};
	};
	return std::ranges::all_of(of, [&](auto const &entry) { return at(*this, entry.first) == at(other, entry.first); }) &&
	       std::ranges::all_of(other.of, [&](auto const &entry) { return at(*this, entry.first) == at(other, entry.first); });
}

void Sheet::Clear(std::size_t const sample)
{
	for (auto &values : std::views::values(of))
		values[sample] = 0;
}

void Sheet::Copy(Sheet const &from, std::size_t const sample)
{
	Clear(sample);
	for (auto const &[index, values] : from.of)
	{
		if (sample < values.size() && values[sample] > 0)
			Put(index, sample, values[sample]);
	}
}

void Sheet::Put(std::uint16_t const index, std::size_t const sample, std::uint8_t const share)
{
	auto &own{of[index]};
	own.resize(Count(), 0);
	own[sample] = share;
}

Sheet PaintOf(heightmap::chunk_data const &chunk)
{
	Sheet sheet;
	sheet.samples = chunk.paint > 0 ? chunk.paint : heightmap::default_paint_samples;
	if (chunk.paint <= 0)
	{
		sheet.of[chunk.layers[0] == heightmap::no_layer ? std::uint16_t{0} : chunk.layers[0]].assign(sheet.Count(), 255);
		return sheet;
	}
	for (std::size_t slot = 0; slot < chunk.layer_count(); ++slot)
	{
		auto const from{chunk.weights.begin() + static_cast<std::ptrdiff_t>(slot * sheet.Count())};
		sheet.of[chunk.layers[slot]].assign(from, from + static_cast<std::ptrdiff_t>(sheet.Count()));
	}
	return sheet;
}

Sheet GrassOf(heightmap::chunk_data const &chunk)
{
	Sheet sheet;
	sheet.samples = chunk.grass > 0 ? chunk.grass : heightmap::default_paint_samples;
	for (std::size_t slot = 0; slot < chunk.grass_count(); ++slot)
	{
		auto const from{chunk.grass_density.begin() + static_cast<std::ptrdiff_t>(slot * sheet.Count())};
		sheet.of[chunk.grass_kinds[slot]].assign(from, from + static_cast<std::ptrdiff_t>(sheet.Count()));
	}
	return sheet;
}

bool ChunkMemory::Empty() const
{
	auto const none = [](Trace const &trace) { return trace.before.of.empty() && trace.made.of.empty() && trace.same.of.empty(); };
	return none(paint) && none(grass);
}

void Kept::Keep(std::size_t const sample, bool const byHand)
{
	if (m_at.empty())
		m_at.resize(static_cast<std::size_t>(m_samples + 1) * (m_samples + 1), false);
	if (sample >= m_at.size() || m_at[sample])
		return;
	m_at[sample] = true;
	++m_count;
	m_byHand += byHand ? 1 : 0;
}

bool Kept::Holds(double const x, double const z) const
{
	if (m_at.empty())
		return false;
	auto const step{heightmap::chunk_size / m_samples};
	auto const ix{std::clamp(std::lround((x - m_corner.x) / step), 0L, static_cast<long>(m_samples))};
	auto const iz{std::clamp(std::lround((z - m_corner.y) / step), 0L, static_cast<long>(m_samples))};
	return m_at[static_cast<std::size_t>(iz) * (static_cast<std::size_t>(m_samples) + 1) + static_cast<std::size_t>(ix)];
}

TakenBack TakeBack(heightmap::chunk_data const &now, ChunkMemory const &memory, std::function<bool(glm::dvec2 const &)> const &taken, bool const keep, std::vector<ChunkMemory const *> const &others)
{
	TakenBack result;
	result.data = std::make_shared<heightmap::chunk_data>(now);
	if (memory.Empty())
		return result;
	std::vector<Trace const *> paints;
	std::vector<Trace const *> grasses;
	std::ranges::transform(others, std::back_inserter(paints), [](ChunkMemory const *other) { return &other->paint; });
	std::ranges::transform(others, std::back_inserter(grasses), [](ChunkMemory const *other) { return &other->grass; });
	auto paint{putBack(PaintOf(now), memory.paint, {now.corner(), heightmap::max_chunk_layers, taken, keep, true, std::move(paints)})};
	auto grass{putBack(GrassOf(now), memory.grass, {now.corner(), heightmap::max_chunk_grass, taken, keep, false, std::move(grasses)})};
	// what isn't changed is left as it is, with the entries which cover nothing
	if (paint.sheet != PaintOf(now))
		setPaint(*result.data, std::move(paint.sheet));
	if (grass.sheet != GrassOf(now))
		setGrass(*result.data, std::move(grass.sheet));
	result.paint = std::move(paint.kept);
	result.grass = std::move(grass.kept);
	result.full = paint.full;
	result.grassFull = grass.full;
	result.unknown = paint.unknown || grass.unknown;
	return result;
}

ChunkMemory Remembered(TakenBack const &start, heightmap::chunk_data const &laid, ChunkMemory const &old, std::function<bool(glm::dvec2 const &)> const &taken, Covered const &covered)
{
	auto const corner{laid.corner()};
	return {remembered(PaintOf(*start.data), PaintOf(laid), old.paint, start.paint, {corner, heightmap::max_chunk_layers, taken, true, true, {}}, covered.paint),
	        remembered(GrassOf(*start.data), GrassOf(laid), old.grass, start.grass, {corner, heightmap::max_chunk_grass, taken, true, false, {}}, covered.grass)};
}

void HandDown(ChunkMemory &over, ChunkMemory const &gone, ChunkMemory const &still)
{
	handDown(over.paint, gone.paint, still.paint);
	handDown(over.grass, gone.grass, still.grass);
}

Palette PaletteOf(heightmap::manifest const &manifest)
{
	Palette palette;
	std::ranges::transform(manifest.layers, std::back_inserter(palette.paint), [](heightmap::layer_def const &layer) { return std::format("{} {:.2f} {:.2f}", layer.material, layer.size, layer.rotation); });
	std::ranges::transform(manifest.grass, std::back_inserter(palette.grass), &heightmap::grass_def::name);
	return palette;
}

std::vector<std::uint8_t> WriteMemories(std::map<std::string, Memory const *, std::less<>> const &memories, Palette const &palette)
{
	Writer writer;
	putNames(writer, palette.paint);
	putNames(writer, palette.grass);
	writer.Number(std::ssize(memories));
	for (auto const &[id, memory] : memories)
	{
		writer.Text(id);
		writer.Number(std::ssize(*memory));
		for (auto const &[key, chunk] : *memory)
		{
			writer.Number(key.first);
			writer.Number(key.second);
			for (auto const *sheet : {&chunk.paint.before, &chunk.paint.made, &chunk.grass.before, &chunk.grass.made, &chunk.paint.same, &chunk.grass.same})
				writer.Put(*sheet);
		}
	}
	auto const &plain{writer.Bytes()};
	if (plain.size() > mostBytes)
		return {};
	std::vector<std::uint8_t> bytes(fileMark.begin(), fileMark.end());
	bytes.resize(fileMark.size() + ZSTD_compressBound(plain.size()));
	auto const packed{ZSTD_compress(bytes.data() + fileMark.size(), bytes.size() - fileMark.size(), plain.data(), plain.size(), packLevel)};
	if (ZSTD_isError(packed) != 0)
		return {};
	bytes.resize(fileMark.size() + packed);
	return bytes;
}

std::optional<std::map<std::string, MemoryRead, std::less<>>> ReadMemories(std::vector<std::uint8_t> const &bytes, Palette const &palette)
{
	auto const plain{unpacked(bytes)};
	if (false == plain.has_value())
		return std::nullopt;
	Reader reader{*plain};
	auto const paint{takeNames(reader, palette.paint)};
	auto const grass{takeNames(reader, palette.grass)};
	std::map<std::string, MemoryRead, std::less<>> memories;
	auto const count{reader.Count()};
	for (std::size_t i = 0; i < count; ++i)
	{
		if (false == reader.Sound())
			break;
		auto id{reader.Text()};
		memories.try_emplace(std::move(id), takeMemory(reader, marked(bytes, firstMark), paint, grass));
	}
	if (false == reader.Sound())
		return std::nullopt;
	return memories;
}

} // namespace verge
