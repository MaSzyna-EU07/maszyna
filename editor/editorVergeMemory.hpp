/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

// What the green strips laid on a terrain leave behind, so they can be laid again without going over what was changed by hand: of
// each sample of the textures and of the 3D grass, what was there before and what the strip made of it. A sample which isn't as the
// strip left it was changed by hand. Nothing here knows of the editor; tests/unit/test_verge_memory.cpp

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "scene/heightmapterrain.h"

namespace verge
{

// the shares of the textures or of the kinds of grass at the samples of a chunk, by their index in the palette; what isn't there
// has none anywhere
using Shares8 = std::map<std::uint16_t, std::vector<std::uint8_t>>;
struct Sheet
{
	int samples{0}; // along a side, less one; 0: none
	Shares8 of;

	std::size_t Count() const { return samples > 0 ? static_cast<std::size_t>(samples + 1) * (samples + 1) : 0; }
	bool SameAt(Sheet const &other, std::size_t sample) const;
	void Copy(Sheet const &from, std::size_t sample);
	void Clear(std::size_t sample);
	void Put(std::uint16_t index, std::size_t sample, std::uint8_t share);
	bool operator==(Sheet const &) const = default;
};
Sheet PaintOf(heightmap::chunk_data const &chunk);
Sheet GrassOf(heightmap::chunk_data const &chunk);

// what a strip made of the samples it lies on; elsewhere the sheets hold nothing
struct Trace
{
	Sheet before;
	Sheet made;
	// 1 at the samples the strip lies on and found just as it would have made them: before and made are the same there, and hold what it is
	Sheet same;
	bool operator==(Trace const &) const = default;
};
struct ChunkMemory
{
	Trace paint;
	Trace grass;
	bool Empty() const;
	bool operator==(ChunkMemory const &) const = default;
};
using Memory = std::map<heightmap::chunk_key, ChunkMemory>;

// the samples a strip laid again leaves as they are
class Kept
{
  public:
	Kept() = default;
	Kept(glm::dvec2 const &corner, int samples) : m_corner{corner}, m_samples{samples} {}
	// byHand: whether it's told as changed by hand, not only left
	void Keep(std::size_t sample, bool byHand = true);
	bool At(std::size_t sample) const { return sample < m_at.size() && m_at[sample]; }
	bool Holds(double x, double z) const;
	std::size_t Count() const { return m_count; }
	std::size_t ByHand() const { return m_byHand; }
	int Samples() const { return m_samples; }

  private:
	glm::dvec2 m_corner{0.0};
	int m_samples{0};
	std::vector<bool> m_at; // empty: none
	std::size_t m_count{0};
	std::size_t m_byHand{0};
};

// a chunk with what a strip made taken back from it
struct TakenBack
{
	std::shared_ptr<heightmap::chunk_data> data;
	Kept paint; // changed since, left as found
	Kept grass;
	// there wasn't room for all the textures there were before beside those put there since: another one of the chunk stands in for
	// the ones left out
	bool full{false};
	bool grassFull{false}; // the same of the grass: the kinds left out are gone
	bool unknown{false}; // the samples are laid out in another way since: they're left as they are
};
// taken: where a field, a road or water lies now. There the ground isn't put back once it was changed, and isn't told as changed by
// hand. keep: whether the samples changed by hand are left; without it all of them go back to what was there before the strip.
// others: of the other strips on the chunk; what one of them made over this one is left as well, and isn't told as changed by hand
TakenBack TakeBack(heightmap::chunk_data const &now, ChunkMemory const &memory, std::function<bool(glm::dvec2 const &)> const &taken, bool keep, std::vector<ChunkMemory const *> const &others = {});
// what to remember of the chunk laid: start as TakeBack() gave it, laid as it is now. Of the samples kept the old memory stays, so
// they're told as changed by hand the next time too; but not where the place is taken now. covered: whether the strip lays a texture,
// or its grass, at a place: where that changed nothing, it's remembered as well, to tell what is changed there by hand later
struct Covered
{
	std::function<bool(glm::dvec2 const &)> paint;
	std::function<bool(glm::dvec2 const &)> grass;
};
ChunkMemory Remembered(TakenBack const &start, heightmap::chunk_data const &laid, ChunkMemory const &old, std::function<bool(glm::dvec2 const &)> const &taken, Covered const &covered = {});

// Where a strip was laid over another one, it remembers what that one made as the ground there was before. Once the other one is
// taken back there, it's the ground from before both: gone is what the other one remembered, still what it remembers now
void HandDown(ChunkMemory &over, ChunkMemory const &gone, ChunkMemory const &still);

// the palette of the terrain by names, so a memory is read right with a palette in another order
struct Palette
{
	std::vector<std::string> paint;
	std::vector<std::string> grass;
	bool operator==(Palette const &) const = default;
};
Palette PaletteOf(heightmap::manifest const &manifest);
// the memories of the strips by their ids, as the bytes of a file; empty when there's too much of it to be read again
std::vector<std::uint8_t> WriteMemories(std::map<std::string, Memory const *, std::less<>> const &memories, Palette const &palette);
struct MemoryRead
{
	Memory memory;
	std::size_t lost{0}; // chunks left out: with a texture or a grass the palette doesn't have any more, or broken
	bool operator==(MemoryRead const &) const = default;
};
// none for bytes which aren't such a file
std::optional<std::map<std::string, MemoryRead, std::less<>>> ReadMemories(std::vector<std::uint8_t> const &bytes, Palette const &palette);

} // namespace verge
