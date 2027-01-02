/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/heightmapterrain.h"

#include "scene/sceneterrain.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <span>
#include <sstream>
#include <string_view>
#include <cstdio>
#include <cstdlib>

#include <yaml-cpp/yaml.h>
#include "zstd.h"

namespace heightmap
{

namespace
{

std::uint32_t constexpr fourcc(char const A, char const B, char const C, char const D)
{
	return static_cast<std::uint32_t>(static_cast<std::uint8_t>(A)) | (static_cast<std::uint32_t>(static_cast<std::uint8_t>(B)) << 8) |
	       (static_cast<std::uint32_t>(static_cast<std::uint8_t>(C)) << 16) | (static_cast<std::uint32_t>(static_cast<std::uint8_t>(D)) << 24);
}

std::uint32_t constexpr tag_chunk{fourcc('C', 'H', 'N', 'K')};
std::uint32_t constexpr tag_heights{fourcc('H', 'G', 'H', 'T')};
std::uint32_t constexpr tag_base{fourcc('H', 'B', 'A', 'S')};
std::uint32_t constexpr tag_paint{fourcc('S', 'P', 'L', 'T')};
std::uint32_t constexpr tag_adjust{fourcc('H', 'A', 'D', 'J')};
std::uint32_t constexpr tag_origin{fourcc('O', 'R', 'G', 'N')};
std::uint32_t constexpr tag_holes{fourcc('H', 'O', 'L', 'E')};
std::uint32_t constexpr tag_grass{fourcc('G', 'R', 'A', 'S')};

std::uint32_t constexpr pack_magic{fourcc('T', 'C', 'H', '1')};
std::uint32_t constexpr pack_version{1};
std::size_t constexpr header_size{64};
std::size_t constexpr index_entry_size{16};
std::size_t constexpr slice_entry_size{32};
std::uint32_t constexpr codec_stored{0};
std::uint32_t constexpr codec_zstd{1};
int constexpr zstd_level{3}; // light and fast, the data is simple

// the slices are small, a slice larger than this is taken for a damaged file
std::uint32_t constexpr max_slice_size{256u * 1024u * 1024u};

template <typename Type_> void put(std::vector<std::uint8_t> &Out, Type_ const Value)
{
	auto const offset{Out.size()};
	Out.resize(offset + sizeof(Type_));
	std::memcpy(Out.data() + offset, &Value, sizeof(Type_));
}

template <typename Type_> void put_at(std::vector<std::uint8_t> &Out, std::size_t const Offset, Type_ const Value)
{
	std::memcpy(Out.data() + Offset, &Value, sizeof(Type_));
}

// reads values from a block of data, without going past its end
class reader
{
  public:
	reader(std::uint8_t const *Data, std::size_t const Size) : m_data(Data), m_size(Size) {}
	template <typename Type_> bool get(Type_ &Value)
	{
		if (m_offset + sizeof(Type_) > m_size)
			return false;
		std::memcpy(&Value, m_data + m_offset, sizeof(Type_));
		m_offset += sizeof(Type_);
		return true;
	}
	bool fill(std::span<std::byte> const Out)
	{
		if (m_offset + Out.size() > m_size)
			return false;
		std::memcpy(Out.data(), m_data + m_offset, Out.size());
		m_offset += Out.size();
		return true;
	}
	std::size_t left() const { return m_size - m_offset; }

  private:
	std::uint8_t const *m_data;
	std::size_t m_size;
	std::size_t m_offset{0};
};

} // namespace

void encode_heights(std::vector<float> const &Heights, std::vector<std::uint8_t> &Out)
{
	if (Heights.empty())
		return;
	auto const [low, high]{std::ranges::minmax_element(Heights)};
	auto const base{static_cast<std::int64_t>(std::floor(*low / height_step))};
	if (auto const top{static_cast<std::int64_t>(std::ceil(*high / height_step))}; top - base > 0xffff || base < std::numeric_limits<std::int32_t>::min() || top > std::numeric_limits<std::int32_t>::max())
	{
		// too high a range for the steps: kept as they are
		put<std::uint8_t>(Out, 1);
		for (auto const height : Heights)
			put<float>(Out, height);
		return;
	}
	put<std::uint8_t>(Out, 0);
	put<std::int32_t>(Out, static_cast<std::int32_t>(base));
	// differences of the neighbouring points are small and repeat a lot, which compresses well
	std::uint16_t previous{0};
	for (auto const height : Heights)
	{
		auto const steps{static_cast<std::uint16_t>(std::clamp<std::int64_t>(std::llround(height / height_step) - base, 0, 0xffff))};
		put<std::uint16_t>(Out, static_cast<std::uint16_t>(steps - previous));
		previous = steps;
	}
}

bool decode_heights(std::vector<std::uint8_t> const &Data, std::size_t const Count, std::vector<float> &Out)
{
	reader input{Data.data(), Data.size()};
	std::uint8_t encoding{0};
	if (false == input.get(encoding))
		return false;
	Out.resize(Count);
	if (encoding == 1)
	{
		if (input.left() != Count * sizeof(float))
			return false;
		return input.fill(std::as_writable_bytes(std::span{Out}));
	}
	if (encoding != 0)
		return false;
	std::int32_t base{0};
	if (false == input.get(base) || input.left() != Count * sizeof(std::uint16_t))
		return false;
	std::uint16_t value{0};
	for (std::size_t i = 0; i < Count; ++i)
	{
		std::uint16_t delta{0};
		input.get(delta);
		value = static_cast<std::uint16_t>(value + delta);
		Out[i] = static_cast<float>(static_cast<double>(static_cast<std::int64_t>(base) + value) * height_step);
	}
	return true;
}

namespace
{

std::uint32_t checksum(std::vector<std::uint8_t> const &Data)
{
	return scene::terrain_file::checksum(reinterpret_cast<char const *>(Data.data()), Data.size());
}

// reads the data of a slice of a pack file, unpacked and checked
template <typename Slice_> bool load_slice(std::ifstream &File, Slice_ const &Slice, std::vector<std::uint8_t> &Out)
{
	File.clear();
	std::vector<std::uint8_t> stored(Slice.stored);
	File.seekg(static_cast<std::streamoff>(Slice.offset));
	File.read(reinterpret_cast<char *>(stored.data()), stored.size());
	if (File.gcount() != static_cast<std::streamsize>(stored.size()))
		return false;
	if (Slice.codec == codec_stored)
		Out = std::move(stored);
	else if (Slice.codec == codec_zstd)
	{
		Out.resize(Slice.size);
		auto const result{ZSTD_decompress(Out.data(), Out.size(), stored.data(), stored.size())};
		if (ZSTD_isError(result) || result != Slice.size)
			return false;
	}
	else
		return false;
	return Out.size() == Slice.size && checksum(Out) == Slice.crc;
}

int floor_div(int const Value, int const Divisor)
{
	return (Value >= 0 ? Value / Divisor : -((-Value + Divisor - 1) / Divisor));
}

// the larger of two values, the corner between them rounded off over K
double soft_max(double const A, double const B, double const K)
{
	if (K <= 1e-6)
		return std::max(A, B);
	auto const h{std::max(K - std::abs(A - B), 0.0) / K};
	return std::max(A, B) + h * h * K * 0.25;
}

} // namespace

double natural_noise(double const X, double const Z, double const Scale, int const Channel)
{
	auto const hash = [](std::int64_t const Ix, std::int64_t const Iz) {
		auto h{static_cast<std::uint64_t>(Ix) * 0x9E3779B97F4A7C15ULL ^ static_cast<std::uint64_t>(Iz) * 0xC2B2AE3D27D4EB4FULL};
		h ^= h >> 31;
		h *= 0xBF58476D1CE4E5B9ULL;
		h ^= h >> 29;
		return static_cast<double>(h & 0xffffff) / static_cast<double>(0xffffff) * 2.0 - 1.0;
	};
	auto const octave = [&](double const U, double const V) {
		auto const iu{std::floor(U)};
		auto const iv{std::floor(V)};
		auto const fu{U - iu};
		auto const fv{V - iv};
		auto const su{fu * fu * (3.0 - 2.0 * fu)};
		auto const sv{fv * fv * (3.0 - 2.0 * fv)};
		auto const x{static_cast<std::int64_t>(iu)};
		auto const z{static_cast<std::int64_t>(iv)};
		auto const a{hash(x, z) + (hash(x + 1, z) - hash(x, z)) * su};
		auto const b{hash(x, z + 1) + (hash(x + 1, z + 1) - hash(x, z + 1)) * su};
		return a + (b - a) * sv;
	};
	auto const scale{std::max(0.5, Scale)};
	auto const u{X / scale + Channel * 101.7};
	auto const v{Z / scale - Channel * 57.3};
	return std::clamp(0.7 * octave(u, v) + 0.3 * octave(u * 2.7 + 17.3, v * 2.7 - 9.1), -1.0, 1.0);
}

int cells_for(float const Spacing)
{
	return static_cast<int>(std::lround(chunk_size / valid_spacing(Spacing)));
}

float valid_spacing(float const Spacing)
{
	float best{default_spacing};
	float distance{std::numeric_limits<float>::max()};
	for (auto const spacing : spacings)
		if (std::abs(spacing - Spacing) < distance)
		{
			distance = std::abs(spacing - Spacing);
			best = spacing;
		}
	return best;
}

int detail_samples(int const Cells)
{
	return std::max(default_paint_samples, Cells);
}

chunk_key chunk_at(double const X, double const Z)
{
	return {static_cast<int>(std::floor(X / chunk_size)), static_cast<int>(std::floor(Z / chunk_size))};
}

glm::dvec2 chunk_corner(chunk_key const &Key)
{
	return {Key.first * chunk_size, Key.second * chunk_size};
}

pack_key pack_of(chunk_key const &Key)
{
	return {floor_div(Key.first, pack_side), floor_div(Key.second, pack_side)};
}

glm::dvec2 pack_corner(pack_key const &Key)
{
	return {Key.first * pack_side * chunk_size, Key.second * pack_side * chunk_size};
}

std::string pack_file_name(pack_key const &Key)
{
	return std::format("{}_{}.tch", Key.first, Key.second);
}

// chunk_data

std::size_t chunk_data::layer_count() const
{
	std::size_t count{0};
	while (count < layers.size() && layers[count] != no_layer)
		++count;
	return count;
}

bool chunk_data::contains(double const X, double const Z) const
{
	auto const low{corner()};
	return X >= low.x && X <= low.x + chunk_size && Z >= low.y && Z <= low.y + chunk_size;
}

double chunk_data::height_at(double const X, double const Z) const
{
	return height_in(heights, X, Z);
}

double chunk_data::height_in(std::vector<float> const &Heights, double const X, double const Z) const
{
	if (cells <= 0 || Heights.size() != static_cast<std::size_t>(side()) * side())
		return 0.0;
	auto const low{corner()};
	auto const fx{(X - low.x) / spacing()};
	auto const fz{(Z - low.y) / spacing()};
	auto const ix{std::clamp(static_cast<int>(std::floor(fx)), 0, cells - 1)};
	auto const iz{std::clamp(static_cast<int>(std::floor(fz)), 0, cells - 1)};
	auto const tx{std::clamp(fx - ix, 0.0, 1.0)};
	auto const tz{std::clamp(fz - iz, 0.0, 1.0)};
	auto const at = [&](int const X_, int const Z_) { return static_cast<double>(Heights[static_cast<std::size_t>(Z_) * side() + X_]); };
	auto const h00{at(ix, iz)};
	auto const h10{at(ix + 1, iz)};
	auto const h01{at(ix, iz + 1)};
	auto const h11{at(ix + 1, iz + 1)};
	// the quads are cut along the diagonal from (x0, z1) to (x1, z0), as the mesh is made
	if (tx + tz <= 1.0)
		return h00 + tx * (h10 - h00) + tz * (h01 - h00);
	return h11 + (1.0 - tx) * (h01 - h11) + (1.0 - tz) * (h10 - h11);
}

std::array<chunk_data::TrianglePoint, 3> chunk_data::TriangleAt(double const X, double const Z) const
{
	// as height_in() picks and weighs them
	auto const low{corner()};
	auto const fx{(X - low.x) / spacing()};
	auto const fz{(Z - low.y) / spacing()};
	auto const ix{std::clamp(std::floor(fx), 0.0, cells - 1.0)};
	auto const iz{std::clamp(std::floor(fz), 0.0, cells - 1.0)};
	auto const tx{std::clamp(fx - ix, 0.0, 1.0)};
	auto const tz{std::clamp(fz - iz, 0.0, 1.0)};
	auto const at = [this, &low, ix, iz](double const x, double const z) { return low + glm::dvec2{ix + x, iz + z} * spacing(); };
	if (tx + tz <= 1.0)
		return {TrianglePoint{at(0.0, 0.0), 1.0 - tx - tz}, TrianglePoint{at(1.0, 0.0), tx}, TrianglePoint{at(0.0, 1.0), tz}};
	return {TrianglePoint{at(1.0, 1.0), tx + tz - 1.0}, TrianglePoint{at(0.0, 1.0), 1.0 - tx}, TrianglePoint{at(1.0, 0.0), 1.0 - tz}};
}

std::shared_ptr<chunk_data> chunk_data::make_flat(chunk_key const &Key, float const Spacing, float const Height)
{
	auto chunk{std::make_shared<chunk_data>()};
	chunk->key = Key;
	chunk->cells = cells_for(Spacing);
	chunk->heights.assign(static_cast<std::size_t>(chunk->side()) * chunk->side(), Height);
	chunk->layers[0] = 0;
	return chunk;
}

namespace
{

// the average of the heights of the chunk around the point, by a tent of the reach of Taps samples each way
double tentHeight(chunk_data const &Chunk, std::vector<float> const &Source, glm::dvec2 const &Point, double const Reach, int const Taps)
{
	double sum{0.0};
	double weightSum{0.0};
	for (int dz = -Taps; dz <= Taps; ++dz)
		for (int dx = -Taps; dx <= Taps; ++dx)
		{
			auto const weight{static_cast<double>((Taps + 1 - std::abs(dx)) * (Taps + 1 - std::abs(dz)))};
			sum += weight * Chunk.height_in(Source, Point.x + dx * Reach / Taps, Point.y + dz * Reach / Taps);
			weightSum += weight;
		}
	return sum / weightSum;
}

// the heights of the grid of the old chunk read at the points of the grid of the new one
void resampleGrid(chunk_data const &Old, chunk_data const &New, std::vector<float> const &Source, std::vector<float> &Target)
{
	auto const low{Old.corner()};
	auto const step{New.spacing()};
	// a coarser grid would otherwise pick single points of the finer one: each point inside the chunk takes the average of
	// the ground around it (a tent of the size of its cell). the points of the edges are the ground itself, as they're
	// shared with the neighbours, which keep theirs
	auto const reach{New.cells < Old.cells ? step * 0.5 : 0.0};
	auto const taps{reach > 0.0 ? std::max(1, static_cast<int>(std::ceil(reach / Old.spacing()))) : 0};
	Target.resize(static_cast<std::size_t>(New.side()) * New.side());
	for (int iz = 0; iz <= New.cells; ++iz)
		for (int ix = 0; ix <= New.cells; ++ix)
		{
			glm::dvec2 const point{low.x + ix * step, low.y + iz * step};
			auto const inside{taps > 0 && ix > 0 && iz > 0 && ix < New.cells && iz < New.cells};
			auto const value{inside ? tentHeight(Old, Source, point, reach, taps) : Old.height_in(Source, point.x, point.y)};
			Target[static_cast<std::size_t>(iz) * New.side() + ix] = static_cast<float>(value);
		}
}

// the weights of the layers of the chunk at a sample of a grid of Paint samples a side less one, blended from those around it;
// returns: their sum
double blendWeights(chunk_data const &Chunk, int const Paint, std::size_t const Ix, std::size_t const Iz, std::vector<double> &Values)
{
	auto const side{static_cast<std::size_t>(Chunk.paint + 1)};
	auto const fx{static_cast<double>(Ix) * Chunk.paint / Paint};
	auto const fz{static_cast<double>(Iz) * Chunk.paint / Paint};
	auto const x0{std::min(static_cast<std::size_t>(fx), side - 2)};
	auto const z0{std::min(static_cast<std::size_t>(fz), side - 2)};
	auto const tx{fx - x0};
	auto const tz{fz - z0};
	double total{0.0};
	for (std::size_t slot = 0; slot < Values.size(); ++slot)
	{
		auto const at = [&Chunk, slot, side](std::size_t const X, std::size_t const Z) { return static_cast<double>(Chunk.weights[slot * side * side + Z * side + X]); };
		Values[slot] = (at(x0, z0) * (1.0 - tx) + at(x0 + 1, z0) * tx) * (1.0 - tz) + (at(x0, z0 + 1) * (1.0 - tx) + at(x0 + 1, z0 + 1) * tx) * tz;
		total += Values[slot];
	}
	return total;
}

// the weights of the layers at the sample brought to 255 in all; Samples: how many there are of each layer
void storeWeights(std::vector<double> const &Values, double const Total, std::size_t const Sample, std::size_t const Samples, std::vector<std::uint8_t> &Weights)
{
	// rounded down, what's left of 255 goes to the heaviest
	int sum{0};
	std::size_t heaviest{0};
	for (std::size_t slot = 0; slot < Values.size(); ++slot)
	{
		auto weight{slot == 0 ? 255 : 0};
		if (Total > 0.0)
			weight = static_cast<int>(Values[slot] * 255.0 / Total);
		Weights[slot * Samples + Sample] = static_cast<std::uint8_t>(weight);
		sum += weight;
		if (Values[slot] > Values[heaviest])
			heaviest = slot;
	}
	Weights[heaviest * Samples + Sample] += static_cast<std::uint8_t>(255 - sum);
}

} // namespace

std::shared_ptr<chunk_data> chunk_data::resampled(float const Spacing, int const Paint) const
{
	auto chunk{std::make_shared<chunk_data>(*this)};
	chunk->cells = cells_for(Spacing);
	if (chunk->cells != cells)
	{
		resampleGrid(*this, *chunk, heights, chunk->heights);
		if (false == base.empty())
			resampleGrid(*this, *chunk, base, chunk->base);
		if (false == adjust.empty())
			resampleGrid(*this, *chunk, adjust, chunk->adjust);
	}
	if (Paint > 0 && paint > 0 && Paint != paint)
	{
		// the weights of the samples between the old ones blended from them, and brought back to 255 a sample
		auto const count{layer_count()};
		auto const newside{static_cast<std::size_t>(Paint + 1)};
		chunk->paint = Paint;
		chunk->weights.assign(newside * newside * count, 0);
		std::vector<double> values(count);
		for (std::size_t iz = 0; iz < newside; ++iz)
			for (std::size_t ix = 0; ix < newside; ++ix)
			{
				auto const total{blendWeights(*this, Paint, ix, iz, values)};
				storeWeights(values, total, iz * newside + ix, newside * newside, chunk->weights);
			}
	}
	return chunk;
}

std::uint8_t chunk_data::weight(std::size_t const Slot, int const Ix, int const Iz) const
{
	if (paint <= 0)
		return Slot == 0 ? 255 : 0;
	auto const samples{static_cast<std::size_t>(paint + 1) * (paint + 1)};
	auto const index{Slot * samples + static_cast<std::size_t>(Iz) * (paint + 1) + Ix};
	return index < weights.size() ? weights[index] : 0;
}

int chunk_data::slot_of(std::uint16_t const Layer) const
{
	for (std::size_t slot = 0; slot < layers.size(); ++slot)
		if (layers[slot] == Layer)
			return static_cast<int>(slot);
	return -1;
}

std::size_t chunk_data::dominant_slot() const
{
	auto const count{layer_count()};
	if (paint <= 0 || count < 2)
		return 0;
	auto const samples{static_cast<std::size_t>(paint + 1) * (paint + 1)};
	std::size_t best{0};
	std::uint64_t bestsum{0};
	for (std::size_t slot = 0; slot < count; ++slot)
	{
		std::uint64_t sum{0};
		for (std::size_t i = 0; i < samples && slot * samples + i < weights.size(); ++i)
			sum += weights[slot * samples + i];
		if (sum > bestsum)
		{
			bestsum = sum;
			best = slot;
		}
	}
	return best;
}

void chunk_data::ensure_paint(int const Samples)
{
	if (paint > 0)
		return;
	if (layers[0] == no_layer)
		layers[0] = 0;
	paint = std::max(1, Samples);
	auto const samples{static_cast<std::size_t>(paint + 1) * (paint + 1)};
	weights.assign(samples * layer_count(), 0);
	std::fill(weights.begin(), weights.begin() + samples, 255);
}

void chunk_data::compact_layers()
{
	if (paint <= 0)
		return;
	auto const samples{static_cast<std::size_t>(paint + 1) * (paint + 1)};
	auto const count{layer_count()};
	std::vector<std::uint8_t> kept;
	std::array<std::uint16_t, max_chunk_layers> keptlayers;
	keptlayers.fill(no_layer);
	std::size_t used{0};
	for (std::size_t slot = 0; slot < count; ++slot)
	{
		auto const begin{weights.begin() + slot * samples};
		if (std::all_of(begin, begin + samples, [](std::uint8_t const Weight) { return Weight == 0; }))
			continue;
		kept.insert(kept.end(), begin, begin + samples);
		keptlayers[used++] = layers[slot];
	}
	if (used == 0)
	{
		// nothing painted at all; shouldn't happen, but the chunk can't be left without a material
		keptlayers[0] = layers[0] == no_layer ? 0 : layers[0];
		used = 1;
		kept.clear();
	}
	layers = keptlayers;
	if (used == 1)
	{
		paint = 0;
		weights.clear();
		return;
	}
	weights = std::move(kept);
}

float chunk_data::hole_value(double const X, double const Z) const
{
	if (false == has_holes())
		return 0.f;
	auto const low{corner()};
	auto const step{chunk_size / holes};
	auto const fx{std::clamp((X - low.x) / step, 0.0, static_cast<double>(holes))};
	auto const fz{std::clamp((Z - low.y) / step, 0.0, static_cast<double>(holes))};
	auto const ix{std::min(static_cast<int>(fx), holes - 1)};
	auto const iz{std::min(static_cast<int>(fz), holes - 1)};
	auto const tx{fx - ix};
	auto const tz{fz - iz};
	auto const side{static_cast<std::size_t>(holes + 1)};
	auto const at = [&](int const X_, int const Z_) { return hole_mask[static_cast<std::size_t>(Z_) * side + X_] / 255.0; };
	return static_cast<float>((at(ix, iz) * (1.0 - tx) + at(ix + 1, iz) * tx) * (1.0 - tz) + (at(ix, iz + 1) * (1.0 - tx) + at(ix + 1, iz + 1) * tx) * tz);
}

bool chunk_data::cut_cells(int const Ix0, int const Iz0, int const Ix1, int const Iz1) const
{
	if (false == has_holes() || cells <= 0)
		return false;
	// every sample the surface of the cells is led from has to be cut, then all of it is
	auto const ratio{static_cast<double>(holes) / cells};
	auto const range = [&](int const From, int const To) {
		return std::make_pair(std::clamp(static_cast<int>(std::floor(From * ratio + 1e-9)), 0, holes), std::clamp(static_cast<int>(std::ceil(To * ratio - 1e-9)), 0, holes));
	};
	auto const [x0, x1]{range(Ix0, Ix1)};
	auto const [z0, z1]{range(Iz0, Iz1)};
	auto const side{static_cast<std::size_t>(holes + 1)};
	for (int z = z0; z <= z1; ++z)
		for (int x = x0; x <= x1; ++x)
			if (hole_mask[static_cast<std::size_t>(z) * side + x] < 128)
				return false;
	return true;
}

void chunk_data::ensure_holes()
{
	if (has_holes())
		return;
	holes = detail_samples(cells);
	hole_mask.assign(static_cast<std::size_t>(holes + 1) * (holes + 1), 0);
}

void chunk_data::compact_holes()
{
	if (has_holes() && std::ranges::any_of(hole_mask, [](std::uint8_t const Value) { return Value != 0; }))
		return;
	holes = 0;
	hole_mask.clear();
}

std::size_t chunk_data::grass_count() const
{
	if (grass <= 0)
		return 0;
	std::size_t count{0};
	while (count < grass_kinds.size() && grass_kinds[count] != no_layer)
		++count;
	return count;
}

int chunk_data::grass_slot_of(std::uint16_t const Kind) const
{
	for (std::size_t slot = 0; slot < grass_count(); ++slot)
		if (grass_kinds[slot] == Kind)
			return static_cast<int>(slot);
	return -1;
}

void chunk_data::ensure_grass()
{
	if (grass > 0)
		return;
	grass = default_paint_samples;
	grass_kinds.fill(no_layer);
	grass_density.clear();
}

void chunk_data::compact_grass()
{
	if (grass <= 0)
		return;
	auto const samples{static_cast<std::size_t>(grass + 1) * (grass + 1)};
	auto const count{grass_count()};
	std::vector<std::uint8_t> kept;
	std::array<std::uint16_t, max_chunk_grass> keptkinds;
	keptkinds.fill(no_layer);
	std::size_t used{0};
	for (std::size_t slot = 0; slot < count; ++slot)
	{
		auto const begin{grass_density.begin() + slot * samples};
		if (slot * samples + samples > grass_density.size() || std::all_of(begin, begin + samples, [](std::uint8_t const Value) { return Value == 0; }))
			continue;
		kept.insert(kept.end(), begin, begin + samples);
		keptkinds[used++] = grass_kinds[slot];
	}
	grass_kinds = keptkinds;
	grass_density = std::move(kept);
	if (used == 0)
	{
		grass = 0;
		grass_density.clear();
	}
}

// modifiers

std::pair<glm::dvec2, glm::dvec2> modifier::bounds() const
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	double widest{0.0};
	for (auto const &point : points)
	{
		low = glm::min(low, point.position);
		high = glm::max(high, point.position);
		widest = std::max(widest, point.half_width);
	}
	if (points.empty())
		return {glm::dvec2{0.0}, glm::dvec2{0.0}};
	auto const margin{widest + reach};
	return {low - glm::dvec2{margin}, high + glm::dvec2{margin}};
}

namespace
{
// the file of the patches a manifest names: a plain file name in the folder of the terrain. A path with folders, "..", or a root
// would have the patches read from any file the user can read, and written over any file the user can write as the terrain is
// saved, so it is taken as the default name instead
std::string patches_file_name(std::string_view const Name)
{
	if (std::filesystem::path const name{Name}; false == Name.empty() && name.filename() == name && Name != "." && Name != "..")
		return std::string{Name};
	ErrorLog(std::format("Bad terrain: patches_file \"{}\" isn't a plain file name, patches.txt used instead", Name), logtype::file);
	return "patches.txt";
}

std::uint64_t grid_key(int const X, int const Z)
{
	return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(X)) << 32) | static_cast<std::uint32_t>(Z);
}
} // namespace

modifier_shape::modifier_shape(modifier const &Modifier) : m_modifier(Modifier)
{
	for (auto const &point : Modifier.points)
		m_widest = std::max(m_widest, point.half_width);
	auto const [boundsmin, boundsmax]{Modifier.bounds()};
	m_min = boundsmin;
	m_max = boundsmax;
	auto const &points{Modifier.points};
	for (std::size_t i = 0; i + 1 < points.size(); ++i)
	{
		auto const &a{points[i].position};
		auto const &b{points[i + 1].position};
		auto const x0{static_cast<int>(std::floor(std::min(a.x, b.x) / m_cell))};
		auto const x1{static_cast<int>(std::floor(std::max(a.x, b.x) / m_cell))};
		auto const z0{static_cast<int>(std::floor(std::min(a.y, b.y) / m_cell))};
		auto const z1{static_cast<int>(std::floor(std::max(a.y, b.y) / m_cell))};
		for (auto x = x0; x <= x1; ++x)
			for (auto z = z0; z <= z1; ++z)
				m_grid.emplace_back(grid_key(x, z), static_cast<std::uint32_t>(i));
	}
	std::ranges::sort(m_grid);
}

bool modifier_shape::reaches(glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	return false == m_grid.empty() && Max.x >= m_min.x && Min.x <= m_max.x && Max.y >= m_min.y && Min.y <= m_max.y;
}

bool modifier_shape::apply(double const X, double const Z, float &Height) const
{
	auto const result{evaluate(X, Z, Height)};
	if (false == result.has_value() || std::abs(result->height - Height) < 0.001)
		return false;
	Height = static_cast<float>(result->height);
	return true;
}

namespace
{
// the stretch of the axis of a modifier nearest to a point, and what the formation is there
struct nearest_stretch
{
	double distance{0.0};
	double formation{0.0};
	double halfwidth{0.0};
	bool found{false};
};

// the stretches of the axis in a cell of the grid, the nearest of them to the point going into Nearest
void nearestInCell(modifier const &Modifier, std::vector<std::pair<std::uint64_t, std::uint32_t>> const &Grid, std::uint64_t const Key, glm::dvec2 const &Point, nearest_stretch &Nearest)
{
	auto const &points{Modifier.points};
	auto it{std::ranges::lower_bound(Grid, std::make_pair(Key, std::uint32_t{0}))};
	for (; it != Grid.end() && it->first == Key; ++it)
	{
		auto const i{it->second};
		auto const &a{points[i].position};
		auto const &b{points[i + 1].position};
		auto const run{b - a};
		auto const length{glm::dot(run, run)};
		auto const along{length > 1e-12 ? glm::dot(Point - a, run) / length : 0.0};
		if ((Modifier.open_start && i == 0 && along < 0.0) || (Modifier.open_end && i + 2 == points.size() && along > 1.0))
			continue;
		auto const t{std::clamp(along, 0.0, 1.0)};
		auto const offset{glm::length(Point - (a + run * t))};
		if (offset < Nearest.distance)
		{
			Nearest.distance = offset;
			Nearest.formation = points[i].formation + (points[i + 1].formation - points[i].formation) * t;
			Nearest.halfwidth = points[i].half_width + (points[i + 1].half_width - points[i].half_width) * t;
			Nearest.found = true;
		}
	}
}

// how far a slope has run at Out metres out of the edge of the formation, eased in over Rounding so the slope starts at the very
// edge (a soft maximum of 0 and the distance)
double slopeRun(double const Out, double const Rounding)
{
	if (Out <= 0.0)
		return 0.0;
	if (Rounding <= 1e-6)
		return Out;
	return Out < Rounding ? Out * Out / (2.0 * Rounding) : Out - 0.5 * Rounding;
}

// the height of the ground at the point once the formation under the axis and its slopes are cut into it
double slopedHeight(modifier const &Modifier, double const X, double const Z, double const Ground, nearest_stretch const &Nearest)
{
	auto const formation{Nearest.formation};
	auto const distance{Nearest.distance};
	auto const halfwidth{Nearest.halfwidth};
	// the formation under the axis, slopes from its edges down or up to the ground, the bends rounded off
	auto slope{std::max(0.1, Modifier.slope)};
	auto const rounding{std::max(0.0, Modifier.rounding)};
	auto const ground{Ground};
	// how far out of the formation, eased in over the rounding so the slope starts at the very edge of the formation: the foot
	// of the ballast stands on the formation, not on the ground already going down (a soft maximum of 0 and the distance reached
	// up to a quarter of the rounding into the formation, a quarter of a metre down by the foot of the ballast of an embankment)
	auto beyond{slopeRun(distance - halfwidth, rounding)};
	// the bends of the slopes round off only away from the formation: under it the ground is the formation itself, a cut or a
	// fill as shallow as the bend isn't let to sink or rise it
	auto bend{rounding / slope * std::clamp(beyond / std::max(rounding, 1e-6), 0.0, 1.0)};
	auto const &natural{Modifier.natural};
	// away from the edge of the formation only: the track bed keeps its width and its edges
	auto const fade{natural.any() ? std::clamp(beyond / 3.0, 0.0, 1.0) : 0.0};
	if (fade > 0.0)
	{
		auto const smooth{fade * fade * (3.0 - 2.0 * fade)};
		beyond = std::max(0.0, beyond - natural.wander * natural_noise(X, Z, natural.scale, 1) * smooth);
		slope *= 1.0 + std::max(0.0, natural.gentler) * (0.5 + 0.5 * natural_noise(X, Z, natural.scale * 0.7, 2)) * smooth;
		bend += std::max(0.0, natural.soften) * std::min(std::abs(ground - formation), 6.0) * smooth;
	}
	auto target{ground > formation ? -soft_max(-ground, -(formation + beyond / slope), bend) : soft_max(ground, formation - beyond / slope, bend)};
	if (fade > 0.0 && natural.roughness > 0.0)
	{
		// bumps on the face of the slope, none where it meets the ground
		auto const face{std::clamp(std::abs(target - ground) / 0.5, 0.0, 1.0)};
		target += natural.roughness * natural_noise(X, Z, 3.0, 3) * face * fade;
	}
	return target;
}

// what the ground of a slope may be at a probe Run metres out of the edge: the drops from the shallowest to the steepest, and the
// bumps of the face on top, as slopedHeight() shapes them. At a known place the noise of the wander and the gentler slope is the very
// one the shape has there, the bumps their whole roughness; with no place, the worst of it
struct SlopeBand
{
	double shallow{0.0}; // the least drop of the ground, with the gentlest slope
	double steep{0.0}; // the most drop of it
	double bumps{0.0}; // how far the roughness lifts or lowers it
	double smooth{0.0}; // how far the natural shape has come in, 0..1
};

SlopeBand slopeBandAt(modifier const &Modifier, double const Run, std::optional<glm::dvec2> const &At)
{
	auto const slope{std::max(0.1, Modifier.slope)};
	auto const &natural{Modifier.natural};
	auto const fade{natural.any() ? std::clamp(Run / 3.0, 0.0, 1.0) : 0.0};
	if (fade <= 0.0)
		return {Run / slope, Run / slope, 0.0, 0.0};
	auto const smooth{fade * fade * (3.0 - 2.0 * fade)};
	auto const gentler{std::max(0.0, natural.gentler)};
	auto const roughness{std::max(0.0, natural.roughness)};
	if (At.has_value())
	{
		auto const run{std::max(0.0, Run - natural.wander * natural_noise(At->x, At->y, natural.scale, 1) * smooth)};
		auto const gentlest{slope * (1.0 + gentler * (0.5 + 0.5 * natural_noise(At->x, At->y, natural.scale * 0.7, 2)) * smooth)};
		// the bumps keep their whole roughness: they fade out where the slope meets the ground, which isn't known here
		return {run / gentlest, run / gentlest, roughness * fade, smooth};
	}
	auto const wander{std::max(0.0, natural.wander) * smooth};
	return {std::max(0.0, Run - wander) / (slope * (1.0 + gentler * smooth)), (Run + wander) / slope, roughness * fade, smooth};
}

// the band of a probe: the bands at its corners, interpolated as its ground is. The grid of 2 m can't follow the bend at the edge nor
// the shorter waves of the natural shape, so the slope at the probe itself isn't the one its ground shows (eu07/maszyna#967, #975)
SlopeBand slopeBandOf(modifier const &Modifier, double const Offset, SlopeProbe const &Probe)
{
	auto const rounding{std::max(0.0, Modifier.rounding)};
	if (Probe.corners.empty())
		return slopeBandAt(Modifier, slopeRun(Offset, rounding), std::nullopt);
	SlopeBand band;
	for (auto const &corner : Probe.corners)
	{
		auto const there{slopeBandAt(Modifier, slopeRun(corner.outside, rounding), corner.at)};
		band.shallow += corner.weight * there.shallow;
		band.steep += corner.weight * there.steep;
		band.bumps += corner.weight * there.bumps;
		band.smooth += corner.weight * there.smooth;
	}
	return band;
}
} // namespace

double SlopeKeptAlong(modifier const &Modifier, double const Formation, bool const Fill, double const Tolerance, int const Steps, double const Step,
                      function_ref<std::optional<SlopeProbe>(double)> const Probe)
{
	auto const soften{std::max(0.0, Modifier.natural.soften)};
	double kept{0.0};
	for (int step = 1; step <= Steps; ++step)
	{
		auto const offset{Step * step};
		auto const probe{Probe(offset)};
		if (false == probe.has_value())
			return kept;
		auto const band{slopeBandOf(Modifier, offset, *probe)};
		auto const drop{Fill ? Formation - probe->ground : probe->ground - Formation};
		// the soft foot widens the bend of the slope into the ground (slopedHeight()) by this many metres of height, and the ground
		// rises above the slope by up to a quarter of the whole bend, at the foot
		auto const bend{0.25 * soften * std::min(std::abs(drop), 6.0) * band.smooth};
		if (auto const tolerance{Tolerance + band.bumps}; drop < band.shallow - (tolerance + bend) || drop > band.steep + tolerance)
			break;
		kept = offset;
	}
	return kept;
}

std::optional<modifier_shape::effect> modifier_shape::evaluate(double const X, double const Z, double const Ground) const
{
	if (m_grid.empty() || X < m_min.x || X > m_max.x || Z < m_min.y || Z > m_max.y)
		return std::nullopt;
	auto const reach{m_widest + m_modifier.reach};
	nearest_stretch nearest;
	nearest.distance = reach;
	auto const x0{static_cast<int>(std::floor((X - reach) / m_cell))};
	auto const x1{static_cast<int>(std::floor((X + reach) / m_cell))};
	auto const z0{static_cast<int>(std::floor((Z - reach) / m_cell))};
	auto const z1{static_cast<int>(std::floor((Z + reach) / m_cell))};
	glm::dvec2 const point{X, Z};
	for (auto x = x0; x <= x1; ++x)
		for (auto z = z0; z <= z1; ++z)
			nearestInCell(m_modifier, m_grid, grid_key(x, z), point, nearest);
	if (false == nearest.found)
		return std::nullopt;
	auto const target{slopedHeight(m_modifier, X, Z, Ground, nearest)};
	return effect{target, nearest.distance - nearest.halfwidth, nearest.distance};
}

// manifest

namespace
{
std::array<std::string_view, static_cast<std::size_t>(grass_archetype::count)> constexpr archetype_names{"blade", "cereal", "awned", "panicle", "rape", "stubble", "straw"};

// the parts of a kind of grass which only the plants other than the blade of grass have, as terrain.yaml holds them
void read_plant(YAML::Node const &Entry, grass_def &Kind)
{
	if (auto const archetype{Entry["archetype"]})
		Kind.archetype = grass_archetype_of(archetype.as<std::string>());
	if (auto const head{Entry["head"]}; head && head.IsSequence() && head.size() >= 3)
		Kind.head = glm::clamp(glm::vec3{head[0].as<float>(), head[1].as<float>(), head[2].as<float>()}, glm::vec3{0.f}, glm::vec3{1.f});
	auto const number = [&Entry](char const *Key, float &Value, float const Low, float const High) {
		if (auto const node{Entry[Key]})
			Value = std::clamp(node.as<float>(), Low, High);
	};
	number("head_length", Kind.head_length, 0.f, 1.f);
	number("head_width", Kind.head_width, 0.f, 0.2f);
	number("head_droop", Kind.head_droop, 0.f, 1.f);
	number("awns", Kind.awns, 0.f, 0.5f);
	number("translucency", Kind.translucency, 0.f, 1.f);
	number("sheen", Kind.sheen, 0.f, 1.f);
	number("reach", Kind.reach, 0.f, 1000.f);
	number("stems", Kind.stems, 0.f, 400.f);
	number("stem_height", Kind.stemHeight, 0.f, 3.f);
	number("dead", Kind.dead, 0.f, 1.f);
}

// written only where the kind has them, so a palette of blades of grass is written as it always was
void write_plant(YAML::Emitter &Out, grass_def const &Kind)
{
	if (Kind.archetype != grass_archetype::blade)
		Out << YAML::Key << "archetype" << YAML::Value << std::string{grass_archetype_name(Kind.archetype)};
	if (Kind.head != glm::vec3{0.f})
		Out << YAML::Key << "head" << YAML::Value << YAML::Flow << YAML::BeginSeq << Kind.head.r << Kind.head.g << Kind.head.b << YAML::EndSeq;
	auto const number = [&Out](char const *Key, float const Value) {
		if (Value != 0.f)
			Out << YAML::Key << Key << YAML::Value << Value;
	};
	number("head_length", Kind.head_length);
	number("head_width", Kind.head_width);
	// an upright ear is what a crop has without the key, for a grass it is told from the droop worked out
	if (Kind.head_droop > 0.f || (Kind.head_droop == 0.f && Kind.archetype == grass_archetype::blade))
		Out << YAML::Key << "head_droop" << YAML::Value << Kind.head_droop;
	number("awns", Kind.awns);
	number("translucency", Kind.translucency);
	number("sheen", Kind.sheen);
	number("reach", Kind.reach);
	auto const given = [&Out](char const *Key, float const Value) {
		if (Value >= 0.f)
			Out << YAML::Key << Key << YAML::Value << Value;
	};
	given("stems", Kind.stems);
	given("stem_height", Kind.stemHeight);
	given("dead", Kind.dead);
}

// the colour as it's seen, in linear rgb
glm::vec3 linearColour(glm::vec3 const &Seen)
{
	return glm::pow(glm::clamp(Seen, glm::vec3{0.f}, glm::vec3{1.f}), glm::vec3{2.2f});
}

// the stems and the dead blades of a kind of grass for gfx.grass.natural: as the kind has them, or such as grass of its height has
void swardOf(grass_def const &Kind, gfx::grass_kind &Entry)
{
	if (Kind.archetype != grass_archetype::blade || Kind.reach > 0.f)
		return;
	// a lawn is mown before it flowers
	auto const worked{Kind.height >= 0.2f ? 22.f : 0.f};
	Entry.dead = Kind.dead >= 0.f ? Kind.dead : 0.10f;
	Entry.stems = Kind.stems >= 0.f ? Kind.stems : worked;
	Entry.stemHeight = Kind.stemHeight >= 0.f ? Kind.stemHeight : Kind.height * 1.5f;
	if (Kind.head == glm::vec3{0.f})
		Entry.head = linearColour(glm::mix(Kind.tip, Kind.dry, 0.6f));
	if (Kind.head_length <= 0.f)
		Entry.head_length = Entry.stemHeight * 0.3f;
	if (Kind.head_width <= 0.f)
		Entry.head_width = 0.005f;
	if (Kind.head_droop < 0.f)
		Entry.head_droop = 0.35f;
}
} // namespace

std::string_view grass_archetype_name(grass_archetype const Archetype)
{
	auto const index{static_cast<std::size_t>(Archetype)};
	return index < archetype_names.size() ? archetype_names[index] : archetype_names[0];
}

grass_archetype grass_archetype_of(std::string_view const Name)
{
	auto const found{std::ranges::find(archetype_names, Name)};
	return found != archetype_names.end() ? static_cast<grass_archetype>(found - archetype_names.begin()) : grass_archetype::blade;
}

gfx::grass_kind GrassKind(grass_def const &kind)
{
	gfx::grass_kind entry;
	// the palette holds the colours as they're seen, the renderer lights them in linear rgb
	entry.base = glm::pow(glm::clamp(kind.base, glm::vec3{0.f}, glm::vec3{1.f}), glm::vec3{2.2f});
	entry.tip = glm::pow(glm::clamp(kind.tip, glm::vec3{0.f}, glm::vec3{1.f}), glm::vec3{2.2f});
	entry.height = kind.height;
	entry.variation = kind.variation;
	entry.width = kind.width;
	entry.density = kind.density;
	entry.bend = kind.bend;
	entry.dry = glm::pow(glm::clamp(kind.dry, glm::vec3{0.f}, glm::vec3{1.f}), glm::vec3{2.2f});
	entry.seasonal = kind.seasonal;
	entry.archetype = static_cast<int>(kind.archetype);
	entry.head = glm::pow(glm::clamp(kind.head, glm::vec3{0.f}, glm::vec3{1.f}), glm::vec3{2.2f});
	entry.head_length = kind.head_length;
	entry.head_width = kind.head_width;
	entry.head_droop = std::max(0.f, kind.head_droop);
	entry.awns = kind.awns;
	entry.translucency = kind.translucency;
	entry.sheen = kind.sheen;
	entry.reach = kind.reach;
	swardOf(kind, entry);
	return entry;
}

namespace
{
// a kind of the presets with flowering stems (gfx.grass.natural). Head: its colour; Shape: its length, width, droop and awns; Sward: the
// stems on a square metre, their height and the share of the dead blades
grass_def flowering(grass_def Kind, glm::vec3 const &Head, glm::vec4 const &Shape, glm::vec3 const &Sward)
{
	Kind.head = Head;
	Kind.head_length = Shape.x;
	Kind.head_width = Shape.y;
	Kind.head_droop = Shape.z;
	Kind.awns = Shape.w;
	Kind.stems = Sward.x;
	Kind.stemHeight = Sward.y;
	Kind.dead = Sward.z;
	return Kind;
}

// a kind of the presets which is a herb with a cap of flowers, drawn up to Reach metres
grass_def herb(grass_def Kind, glm::vec3 const &Head, float const Length, float const Width, float const Reach)
{
	Kind.archetype = grass_archetype::rape;
	Kind.head = Head;
	Kind.head_length = Length;
	Kind.head_width = Width;
	Kind.translucency = 0.5f;
	Kind.reach = Reach;
	return Kind;
}
} // namespace

std::vector<grass_def> const &grass_presets()
{
	static std::vector<grass_def> const presets{
	    // name, root, tip, height, variation, width, density, bend, dried out, follows the seasons
	    {"meadow", {0.22f, 0.33f, 0.09f}, {0.58f, 0.68f, 0.27f}, 0.25f, 0.45f, 0.020f, 90.f, 0.30f, {0.74f, 0.66f, 0.40f}, 1.f},
	    {"lawn", {0.18f, 0.30f, 0.08f}, {0.42f, 0.58f, 0.20f}, 0.07f, 0.30f, 0.012f, 200.f, 0.15f, {0.62f, 0.60f, 0.36f}, 0.6f},
	    {"dry grass", {0.36f, 0.32f, 0.16f}, {0.80f, 0.72f, 0.45f}, 0.30f, 0.45f, 0.016f, 70.f, 0.40f, {0.82f, 0.74f, 0.50f}, 0.5f},
	    {"tall grass", {0.18f, 0.27f, 0.07f}, {0.60f, 0.66f, 0.30f}, 0.70f, 0.35f, 0.022f, 40.f, 0.45f, {0.76f, 0.66f, 0.40f}, 1.f},
	    {"weeds", {0.16f, 0.25f, 0.08f}, {0.45f, 0.55f, 0.22f}, 0.16f, 0.60f, 0.030f, 30.f, 0.25f, {0.52f, 0.44f, 0.28f}, 1.f},
	    // the grasses of the line side, matched to photographs with gfx.grass.natural
	    flowering({"lush grass", {0.13f, 0.24f, 0.05f}, {0.42f, 0.62f, 0.17f}, 0.46f, 0.6f, 0.020f, 120.f, 0.32f, {0.70f, 0.66f, 0.40f}, 1.f}, {0.62f, 0.64f, 0.34f}, {0.18f, 0.004f, 0.35f, 0.f}, {10.f, 0.62f, 0.05f}),
	    flowering({"brome", {0.20f, 0.28f, 0.09f}, {0.55f, 0.63f, 0.28f}, 0.34f, 0.5f, 0.010f, 130.f, 0.42f, {0.78f, 0.72f, 0.48f}, 0.7f}, {0.76f, 0.77f, 0.50f}, {0.15f, 0.003f, 0.7f, 0.006f}, {90.f, 0.50f, 0.12f}),
	    flowering({"dry fescue", {0.26f, 0.28f, 0.12f}, {0.66f, 0.62f, 0.34f}, 0.33f, 0.6f, 0.008f, 60.f, 0.38f, {0.72f, 0.62f, 0.42f}, 0.4f}, {0.76f, 0.62f, 0.45f}, {0.12f, 0.0022f, 0.15f, 0.f}, {70.f, 0.52f, 0.28f}),
	    flowering({"reed grass", {0.30f, 0.32f, 0.14f}, {0.66f, 0.65f, 0.36f}, 0.44f, 0.6f, 0.008f, 120.f, 0.40f, {0.80f, 0.72f, 0.48f}, 0.5f}, {0.76f, 0.70f, 0.48f}, {0.15f, 0.0025f, 0.35f, 0.f}, {75.f, 0.68f, 0.35f}),
	    flowering({"broad-leaved grass", {0.16f, 0.29f, 0.06f}, {0.50f, 0.68f, 0.20f}, 0.36f, 0.5f, 0.034f, 90.f, 0.40f, {0.72f, 0.66f, 0.38f}, 0.3f}, {0.f, 0.f, 0.f}, {}, {0.f, 0.5f, 0.03f}),
	    flowering({"mown path", {0.40f, 0.42f, 0.20f}, {0.62f, 0.65f, 0.34f}, 0.06f, 0.5f, 0.010f, 260.f, 0.50f, {0.72f, 0.66f, 0.42f}, 0.5f}, {0.f, 0.f, 0.f}, {}, {0.f, 0.1f, 0.38f}),
	    herb({"goldenrod", {0.16f, 0.26f, 0.08f}, {0.34f, 0.46f, 0.16f}, 1.15f, 0.25f, 0.010f, 60.f, 0.15f, {0.74f, 0.66f, 0.40f}, 0.f}, {0.90f, 0.76f, 0.12f}, 0.24f, 0.03f, 120.f),
	    herb({"yellow herbs", {0.16f, 0.25f, 0.08f}, {0.34f, 0.48f, 0.18f}, 0.42f, 0.35f, 0.006f, 30.f, 0.20f, {0.74f, 0.66f, 0.40f}, 0.f}, {0.88f, 0.84f, 0.16f}, 0.10f, 0.018f, 45.f),
	    // by the roads, in the ditches and along the fences: the strip mown a few times a year, the taller and greener grass of a
	    // ditch with the rushes of its bottom, the tussocks nobody mows, and a tall herb among them
	    flowering({"mown verge", {0.30f, 0.36f, 0.15f}, {0.52f, 0.60f, 0.27f}, 0.11f, 0.7f, 0.014f, 180.f, 0.35f, {0.72f, 0.66f, 0.42f}, 0.6f}, {0.45f, 0.42f, 0.28f}, {0.04f, 0.004f, 0.f, 0.f}, {6.f, 0.28f, 0.22f}),
	    flowering({"ditch grass", {0.10f, 0.21f, 0.05f}, {0.34f, 0.54f, 0.16f}, 0.62f, 0.55f, 0.022f, 110.f, 0.38f, {0.72f, 0.66f, 0.40f}, 1.f}, {0.66f, 0.62f, 0.40f}, {0.22f, 0.004f, 0.45f, 0.004f}, {22.f, 1.15f, 0.10f}),
	    flowering({"rushes", {0.10f, 0.20f, 0.07f}, {0.24f, 0.40f, 0.15f}, 0.75f, 0.25f, 0.006f, 140.f, 0.10f, {0.58f, 0.50f, 0.30f}, 0.5f}, {0.36f, 0.24f, 0.12f}, {0.05f, 0.006f, 0.1f, 0.f}, {40.f, 0.70f, 0.25f}),
	    flowering({"fence-line grass", {0.20f, 0.27f, 0.09f}, {0.50f, 0.58f, 0.24f}, 0.50f, 0.7f, 0.018f, 85.f, 0.50f, {0.76f, 0.68f, 0.44f}, 1.f}, {0.72f, 0.68f, 0.44f}, {0.16f, 0.004f, 0.5f, 0.f}, {30.f, 0.95f, 0.30f}),
	    herb({"tansy", {0.14f, 0.24f, 0.07f}, {0.30f, 0.44f, 0.15f}, 0.90f, 0.25f, 0.012f, 35.f, 0.12f, {0.50f, 0.40f, 0.24f}, 0.f}, {0.92f, 0.78f, 0.10f}, 0.06f, 0.05f, 100.f),
	};
	return presets;
}

namespace
{

// what an entry needs to be read back. one without it is told of when the description is read, and isn't written
bool isWhole(surface_patch const &Patch)
{
	return Patch.outline.size() >= 3 && (Patch.follow || (Patch.columns >= 2 && Patch.rows >= 2 && Patch.heights.size() == static_cast<std::size_t>(Patch.columns) * Patch.rows));
}

bool isWhole(water_body const &Water)
{
	return Water.outline.size() >= 3;
}

bool isWhole(modifier const &Modifier)
{
	return Modifier.points.size() >= 2;
}

// the first thing which couldn't be read is the one told of
void noteUnread(std::string *Unread, std::string_view const What)
{
	if (Unread != nullptr && Unread->empty())
		*Unread = What;
}

// the outline of a patch or of a water body. false where a point of it isn't one
bool readOutline(YAML::Node const &Node, std::vector<glm::dvec2> &Outline)
{
	if (false == Node.IsSequence())
		return false;
	auto whole{true};
	for (auto const &point : Node)
	{
		if (point.IsSequence() && point.size() >= 2)
			Outline.emplace_back(point[0].as<double>(), point[1].as<double>());
		else
			whole = false;
	}
	return whole;
}

// the outline of a patch, and the grid of its heights where it has one of its own. false where a point of the outline isn't one
bool readShape(YAML::Node const &entry, surface_patch &patch)
{
	auto const outline{entry["outline"]};
	auto const whole{outline && readOutline(outline, patch.outline)};
	if (auto const grid{entry["grid"]}; grid && grid.IsSequence() && grid.size() >= 5)
	{
		patch.origin = {grid[0].as<double>(), grid[1].as<double>()};
		patch.spacing = std::max(0.1, grid[2].as<double>());
		patch.columns = std::max(0, grid[3].as<int>());
		patch.rows = std::max(0, grid[4].as<int>());
	}
	if (auto const heights{entry["heights"]}; heights && heights.IsSequence())
	{
		patch.heights.reserve(heights.size());
		for (auto const &height : heights)
			patch.heights.push_back(height.as<float>());
	}
	return whole;
}

// a patch of the manifest, kept where it has an outline and heights to follow or of its own. false where not all of it was read
bool readPatch(YAML::Node const &entry, std::vector<surface_patch> &patches)
{
	surface_patch patch;
	if (auto const name{entry["name"]})
		patch.name = name.as<std::string>();
	if (auto const material{entry["material"]})
		patch.material = material.as<std::string>();
	if (auto const size{entry["size"]})
		patch.size = std::max(0.f, size.as<float>());
	if (auto const rotation{entry["rotation"]})
		patch.rotation = rotation.as<float>();
	if (auto const lift{entry["lift"]})
		patch.lift = lift.as<float>();
	auto const whole{readShape(entry, patch)};
	if (auto const follow{entry["follow"]})
		patch.follow = follow.as<bool>();
	if (auto const paint{entry["paint"]})
	{
		patch.paint = paint.as<bool>();
		patch.follow = patch.follow || patch.paint;
	}
	if (auto const field{entry["feather"]})
		patch.feather = std::max(0.f, field.as<float>());
	if (auto const field{entry["noise"]})
		patch.noise = std::max(0.f, field.as<float>());
	if (auto const field{entry["noise_scale"]})
		patch.noise_scale = std::max(0.5f, field.as<float>());
	if (auto const field{entry["shape"]})
		patch.shape = field.as<std::string>();
	if (auto const field{entry["grass"]})
		patch.grass = std::max(-2, field.as<int>());
	if (auto const field{entry["field"]})
		patch.field = field.as<std::string>();
	if (patch.follow && !entry["grid"] && !entry["spacing"])
		patch.spacing = 2.0;
	if (auto const spacing{entry["spacing"]})
		patch.spacing = std::max(0.1, spacing.as<double>());
	if (false == isWhole(patch))
		return false;
	patches.push_back(std::move(patch));
	return whole;
}

// a modifier of the manifest, kept where it has two points or more. false where not all of it was read
bool readModifier(YAML::Node const &entry, std::vector<modifier> &modifiers)
{
	modifier item;
	if (auto const name{entry["name"]})
		item.name = name.as<std::string>();
	if (auto const slope{entry["slope"]})
		item.slope = slope.as<double>();
	if (auto const reach{entry["reach"]})
		item.reach = reach.as<double>();
	if (auto const rounding{entry["rounding"]})
		item.rounding = rounding.as<double>();
	// natural: {wander: , scale: , gentler: , soften: , roughness: }
	if (auto const natural{entry["natural"]}; natural && natural.IsMap())
	{
		auto const take = [&natural](char const *Key, double &Value) {
			if (auto const node{natural[Key]})
				Value = std::max(0.0, node.as<double>());
		};
		take("wander", item.natural.wander);
		take("scale", item.natural.scale);
		take("gentler", item.natural.gentler);
		take("soften", item.natural.soften);
		take("roughness", item.natural.roughness);
		item.natural.scale = std::max(0.5, item.natural.scale);
	}
	if (auto const open{entry["open_start"]})
		item.open_start = open.as<bool>();
	if (auto const open{entry["open_end"]})
		item.open_end = open.as<bool>();
	auto whole{true};
	if (auto const points{entry["points"]}; points && points.IsSequence())
		for (auto const &point : points)
		{
			if (point.IsSequence() && point.size() >= 4)
				item.points.push_back({{point[0].as<double>(), point[1].as<double>()}, point[2].as<double>(), point[3].as<double>()});
			else
				whole = false;
		}
	if (false == isWhole(item))
		return false;
	modifiers.push_back(std::move(item));
	return whole;
}

// a layer of the manifest: a material name, or a map with the material, the size its textures repeat at and the angle they're turned by.
// false for a map which names no material
bool readLayer(YAML::Node const &layer, std::vector<layer_def> &layers)
{
	if (false == layer.IsMap())
	{
		layers.emplace_back(layer.as<std::string>(), 0.f);
		return true;
	}
	layer_def entry;
	if (auto const material{layer["material"]})
		entry.material = material.as<std::string>();
	if (auto const size{layer["size"]})
		entry.size = std::max(0.f, size.as<float>());
	if (auto const rotation{layer["rotation"]})
		entry.rotation = rotation.as<float>();
	if (entry.material.empty())
		return false;
	layers.push_back(entry);
	return true;
}

// a water body of the manifest, kept where it has an outline. false where not all of it was read
bool readWater(YAML::Node const &entry, std::vector<water_body> &waters)
{
	water_body water;
	if (auto const name{entry["name"]})
		water.name = name.as<std::string>();
	if (auto const level{entry["level"]})
		water.level = level.as<double>();
	if (auto const material{entry["material"]})
		water.material = material.as<std::string>();
	if (auto const size{entry["size"]})
		water.size = std::max(0.f, size.as<float>());
	auto const outline{entry["outline"]};
	auto whole{outline && readOutline(outline, water.outline)};
	if (auto const levels{entry["levels"]}; levels && levels.IsSequence())
		for (auto const &height : levels)
			water.levels.push_back(height.as<double>());
	if (false == water.levels.empty() && 2 * water.levels.size() != water.outline.size())
	{
		water.levels.clear();
		whole = false;
	}
	if (false == isWhole(water))
		return false;
	waters.push_back(std::move(water));
	return whole;
}

void readColour(YAML::Node const &Node, glm::vec3 &Colour)
{
	if (Node && Node.IsSequence() && Node.size() >= 3)
		Colour = glm::clamp(glm::vec3{Node[0].as<float>(), Node[1].as<float>(), Node[2].as<float>()}, glm::vec3{0.f}, glm::vec3{1.f});
}

// a kind of the grass palette of the manifest
bool readGrass(YAML::Node const &entry, std::vector<grass_def> &kinds)
{
	grass_def kind;
	if (auto const name{entry["name"]})
		kind.name = name.as<std::string>();
	readColour(entry["base"], kind.base);
	readColour(entry["tip"], kind.tip);
	if (auto const height{entry["height"]})
		kind.height = std::max(0.01f, height.as<float>());
	if (auto const variation{entry["variation"]})
		kind.variation = std::clamp(variation.as<float>(), 0.f, 1.f);
	if (auto const width{entry["width"]})
		kind.width = std::max(0.001f, width.as<float>());
	if (auto const density{entry["density"]})
		kind.density = std::max(0.f, density.as<float>());
	if (auto const bend{entry["bend"]})
		kind.bend = std::clamp(bend.as<float>(), 0.f, 1.f);
	readColour(entry["dry"], kind.dry);
	if (auto const seasonal{entry["seasonal"]})
		kind.seasonal = std::clamp(seasonal.as<float>(), 0.f, 1.f);
	read_plant(entry, kind);
	kinds.push_back(std::move(kind));
	return true;
}

// the entries of a sequence of the manifest under its key, each read into the list. what isn't read whole goes to Unread
template <typename Item_, typename Read_>
void readEntries(YAML::Node const &Document, char const *Key, std::vector<Item_> &Items, Read_ const &Read, std::string &Unread)
{
	auto const list{Document[Key]};
	if (!list || list.IsNull())
		return;
	if (false == list.IsSequence())
	{
		noteUnread(&Unread, std::format("\"{}\" isn't a list", Key));
		return;
	}
	auto number{0};
	for (auto const &entry : list)
	{
		++number;
		if (false == Read(entry, Items))
			noteUnread(&Unread, std::format("entry {} of \"{}\" isn't whole", number, Key));
	}
}

} // namespace

bool load_manifest(std::filesystem::path const &Path, manifest &Manifest, std::string *Error)
{
	try
	{
		auto const document{YAML::LoadFile(Path.string())};
		if (false == document.IsMap())
		{
			// an empty file as well, what is left of one which wasn't written to its end
			noteUnread(Error, "there's no description in it");
			return false;
		}
		manifest result;
		std::string unread;
		result.layers.clear();
		if (auto const node{document["version"]})
			result.version = node.as<int>();
		if (auto const node{document["compress"]})
			result.compress = node.as<bool>();
		if (auto const node{document["spacing"]})
			result.spacing = valid_spacing(node.as<float>());
		if (auto const node{document["water_material"]})
			result.water_material = node.as<std::string>();
		readEntries(document, "layers", result.layers, readLayer, unread);
		if (result.layers.empty())
			result.layers.emplace_back("grass", 0.f);
		readEntries(document, "water", result.water, readWater, unread);
		readEntries(document, "patches", result.patches, readPatch, unread);
		if (auto const node{document["patches_file"]})
		{
			result.patches_file = patches_file_name(node.as<std::string>());
			auto const folder{Path.parent_path()};
			if (std::string error; false == load_patches((folder / result.patches_file).string(), result.patches, &error))
				noteUnread(&unread, error);
		}
		readEntries(document, "modifiers", result.modifiers, readModifier, unread);
		readEntries(document, "grass", result.grass, readGrass, unread);
		// the rest of the terrain is there to be drawn, without what couldn't be read
		Manifest = std::move(result);
		if (unread.empty())
			return true;
		if (Error != nullptr)
			*Error = unread;
		return false;
	}
	catch (YAML::Exception const &exception)
	{
		if (Error != nullptr)
			*Error = exception.what();
		return false;
	}
}

namespace
{

// one patch kept in the manifest itself
void writePatch(YAML::Emitter &out, surface_patch const &patch)
{
	out << YAML::BeginMap;
	out << YAML::Key << "name" << YAML::Value << patch.name;
	if (false == patch.material.empty())
		out << YAML::Key << "material" << YAML::Value << patch.material;
	if (patch.size > 0.f)
		out << YAML::Key << "size" << YAML::Value << patch.size;
	if (patch.rotation != 0.f)
		out << YAML::Key << "rotation" << YAML::Value << patch.rotation;
	if (patch.lift != 0.f)
		out << YAML::Key << "lift" << YAML::Value << patch.lift;
	out << YAML::Key << "outline" << YAML::Value << YAML::BeginSeq;
	for (auto const &point : patch.outline)
		out << YAML::Flow << YAML::BeginSeq << point.x << point.y << YAML::EndSeq;
	out << YAML::EndSeq;
	if (false == patch.shape.empty())
		out << YAML::Key << "shape" << YAML::Value << patch.shape;
	if (patch.grass != -2)
		out << YAML::Key << "grass" << YAML::Value << patch.grass;
	if (false == patch.field.empty())
		out << YAML::Key << "field" << YAML::Value << patch.field;
	if (patch.paint)
	{
		out << YAML::Key << "paint" << YAML::Value << true;
		out << YAML::Key << "feather" << YAML::Value << patch.feather;
		out << YAML::Key << "noise" << YAML::Value << patch.noise;
		out << YAML::Key << "noise_scale" << YAML::Value << patch.noise_scale;
	}
	else if (patch.follow)
	{
		out << YAML::Key << "follow" << YAML::Value << true;
		out << YAML::Key << "spacing" << YAML::Value << patch.spacing;
	}
	else
	{
		out << YAML::Key << "grid" << YAML::Value << YAML::Flow << YAML::BeginSeq << patch.origin.x << patch.origin.y << patch.spacing << patch.columns << patch.rows << YAML::EndSeq;
		out << YAML::Key << "heights" << YAML::Value << YAML::Flow << YAML::BeginSeq;
		for (auto const height : patch.heights)
			out << std::round(height * 1000.f) / 1000.f;
		out << YAML::EndSeq;
	}
	out << YAML::EndMap;
}

void writeLayer(YAML::Emitter &out, layer_def const &layer)
{
	if (layer.size > 0.f || layer.rotation != 0.f)
	{
		out << YAML::Flow << YAML::BeginMap << YAML::Key << "material" << YAML::Value << layer.material << YAML::Key << "size" << YAML::Value << layer.size;
		if (layer.rotation != 0.f)
			out << YAML::Key << "rotation" << YAML::Value << layer.rotation;
		out << YAML::EndMap;
	}
	else
		out << layer.material;
}

void writeWater(YAML::Emitter &out, water_body const &water)
{
	out << YAML::BeginMap;
	out << YAML::Key << "name" << YAML::Value << water.name;
	out << YAML::Key << "level" << YAML::Value << water.level;
	if (false == water.material.empty())
		out << YAML::Key << "material" << YAML::Value << water.material;
	if (water.size > 0.f)
		out << YAML::Key << "size" << YAML::Value << water.size;
	out << YAML::Key << "outline" << YAML::Value << YAML::BeginSeq;
	for (auto const &point : water.outline)
		out << YAML::Flow << YAML::BeginSeq << point.x << point.y << YAML::EndSeq;
	out << YAML::EndSeq;
	if (false == water.levels.empty())
		out << YAML::Key << "levels" << YAML::Value << YAML::Flow << water.levels;
	out << YAML::EndMap;
}

void writeModifier(YAML::Emitter &out, modifier const &item)
{
	out << YAML::BeginMap;
	out << YAML::Key << "name" << YAML::Value << item.name;
	out << YAML::Key << "slope" << YAML::Value << item.slope;
	out << YAML::Key << "reach" << YAML::Value << item.reach;
	out << YAML::Key << "rounding" << YAML::Value << item.rounding;
	if (item.natural.any())
	{
		out << YAML::Key << "natural" << YAML::Value << YAML::Flow << YAML::BeginMap;
		out << YAML::Key << "wander" << YAML::Value << item.natural.wander;
		out << YAML::Key << "scale" << YAML::Value << item.natural.scale;
		out << YAML::Key << "gentler" << YAML::Value << item.natural.gentler;
		out << YAML::Key << "soften" << YAML::Value << item.natural.soften;
		out << YAML::Key << "roughness" << YAML::Value << item.natural.roughness;
		out << YAML::EndMap;
	}
	if (item.open_start)
		out << YAML::Key << "open_start" << YAML::Value << true;
	if (item.open_end)
		out << YAML::Key << "open_end" << YAML::Value << true;
	out << YAML::Key << "points" << YAML::Value << YAML::BeginSeq;
	for (auto const &point : item.points)
		out << YAML::Flow << YAML::BeginSeq << point.position.x << point.position.y << point.formation << point.half_width << YAML::EndSeq;
	out << YAML::EndSeq;
	out << YAML::EndMap;
}

void writeGrass(YAML::Emitter &out, grass_def const &kind)
{
	out << YAML::BeginMap;
	out << YAML::Key << "name" << YAML::Value << kind.name;
	out << YAML::Key << "base" << YAML::Value << YAML::Flow << YAML::BeginSeq << kind.base.r << kind.base.g << kind.base.b << YAML::EndSeq;
	out << YAML::Key << "tip" << YAML::Value << YAML::Flow << YAML::BeginSeq << kind.tip.r << kind.tip.g << kind.tip.b << YAML::EndSeq;
	out << YAML::Key << "height" << YAML::Value << kind.height;
	out << YAML::Key << "variation" << YAML::Value << kind.variation;
	out << YAML::Key << "width" << YAML::Value << kind.width;
	out << YAML::Key << "density" << YAML::Value << kind.density;
	out << YAML::Key << "bend" << YAML::Value << kind.bend;
	out << YAML::Key << "dry" << YAML::Value << YAML::Flow << YAML::BeginSeq << kind.dry.r << kind.dry.g << kind.dry.b << YAML::EndSeq;
	out << YAML::Key << "seasonal" << YAML::Value << kind.seasonal;
	write_plant(out, kind);
	out << YAML::EndMap;
}

// kinds of grass have nothing they can't be read back without
bool isWhole(grass_def const &)
{
	return true;
}

// a list of the manifest under its key, left out where it's empty
template <typename Item_, typename Write_> void writeEntries(YAML::Emitter &out, char const *Key, std::vector<Item_> const &Items, Write_ const &Write)
{
	if (std::ranges::none_of(Items, [](Item_ const &Item) { return isWhole(Item); }))
		return;
	out << YAML::Key << Key << YAML::Value << YAML::BeginSeq;
	for (auto const &item : Items)
		if (isWhole(item))
			Write(out, item);
	out << YAML::EndSeq;
}

// the patches written in the manifest itself: with the file, only the ones with heights of their own stay here
void writeInlinePatches(YAML::Emitter &out, std::vector<surface_patch> const &Patches, std::string const &Sidecar)
{
	auto const inline_patch = [&Sidecar](surface_patch const &Patch) { return isWhole(Patch) && (Sidecar.empty() || false == Patch.follow); };
	if (std::ranges::none_of(Patches, inline_patch))
		return;
	out << YAML::Key << "patches" << YAML::Value << YAML::BeginSeq;
	for (auto const &patch : Patches)
		if (inline_patch(patch))
			writePatch(out, patch);
	out << YAML::EndSeq;
}

bool failWith(std::string *Error, std::string_view const Message)
{
	if (Error != nullptr)
		*Error = Message;
	return false;
}

} // namespace

std::string UnusedPatchesFile(std::filesystem::path const &Folder)
{
	std::string name{"patches.txt"};
	std::error_code ec;
	auto number{2};
	while (std::filesystem::exists(Folder / name, ec))
	{
		name = std::format("patches_{}.txt", number);
		++number;
	}
	return name;
}

bool save_manifest(std::filesystem::path const &Path, manifest const &Manifest, std::string *Error)
{
	YAML::Emitter out;
	out.SetDoublePrecision(12);
	out.SetFloatPrecision(7);
	out << YAML::Comment("MaSzyna heightmap terrain; the chunks are in the .tch files next to this one");
	out << YAML::BeginMap;
	out << YAML::Key << "version" << YAML::Value << Manifest.version;
	out << YAML::Key << "compress" << YAML::Value << Manifest.compress;
	out << YAML::Key << "spacing" << YAML::Value << Manifest.spacing;
	out << YAML::Key << "water_material" << YAML::Value << Manifest.water_material;
	out << YAML::Key << "layers" << YAML::Value << YAML::BeginSeq;
	for (auto const &layer : Manifest.layers)
		writeLayer(out, layer);
	out << YAML::EndSeq;
	writeEntries(out, "water", Manifest.water, writeWater);
	auto const sidecar{Manifest.patches_file.empty() && Manifest.patches.size() > patches_inline ? std::string{"patches.txt"} : Manifest.patches_file};
	if (false == sidecar.empty())
	{
		out << YAML::Key << "patches_file" << YAML::Value << sidecar;
		auto const folder{Path.parent_path()};
		if (false == save_patches((folder / sidecar).string(), Manifest.patches))
			return failWith(Error, "can't write " + sidecar);
	}
	writeInlinePatches(out, Manifest.patches, sidecar);
	writeEntries(out, "modifiers", Manifest.modifiers, writeModifier);
	writeEntries(out, "grass", Manifest.grass, writeGrass);
	out << YAML::EndMap;
	if (false == out.good())
		return failWith(Error, out.GetLastError());
	std::error_code ec;
	std::filesystem::create_directories(Path.parent_path(), ec);
	if (false == WriteFileWhole(Path, std::string{out.c_str()} + '\n'))
		return failWith(Error, "can't write " + Path.string());
	return true;
}

// pack files

bool pack_file::open(std::string const &Path, std::string *Error)
{
	auto const fail = [&](std::string const &Message) {
		if (Error != nullptr)
			*Error = Path + ": " + Message;
		return false;
	};
	m_path = Path;
	for (auto &slices : m_slices)
		slices.clear();
	std::ifstream file{Path, std::ios::binary};
	if (false == file.good())
		return fail("can't open the file");
	std::vector<std::uint8_t> header(header_size);
	file.read(reinterpret_cast<char *>(header.data()), header.size());
	if (file.gcount() != static_cast<std::streamsize>(header.size()))
		return fail("the file is too short");
	reader input{header.data(), header.size()};
	std::uint32_t magic{0};
	std::uint32_t version{0};
	std::uint32_t side{0};
	std::int32_t px{0};
	std::int32_t pz{0};
	float size{0.f};
	std::uint64_t indexoffset{0};
	input.get(magic);
	input.get(version);
	input.get(px);
	input.get(pz);
	input.get(side);
	input.get(size);
	input.get(indexoffset);
	if (magic != pack_magic)
		return fail("not a terrain chunks file");
	if (version != pack_version)
		return fail(std::format("unsupported version {}", version));
	if (side != pack_side || std::abs(size - chunk_size) > 1e-3)
		return fail("unsupported chunk layout");
	m_key = {px, pz};

	std::vector<std::uint8_t> index(pack_side * pack_side * index_entry_size);
	file.seekg(static_cast<std::streamoff>(indexoffset));
	file.read(reinterpret_cast<char *>(index.data()), index.size());
	if (file.gcount() != static_cast<std::streamsize>(index.size()))
		return fail("damaged chunk index");
	reader entries{index.data(), index.size()};
	for (auto &slices : m_slices)
	{
		std::uint64_t tableoffset{0};
		std::uint32_t count{0};
		std::uint32_t reserved{0};
		entries.get(tableoffset);
		entries.get(count);
		entries.get(reserved);
		if (tableoffset == 0 || count == 0)
			continue;
		if (count > 64)
			return fail("damaged chunk index");
		std::vector<std::uint8_t> table(count * slice_entry_size);
		file.seekg(static_cast<std::streamoff>(tableoffset));
		file.read(reinterpret_cast<char *>(table.data()), table.size());
		if (file.gcount() != static_cast<std::streamsize>(table.size()))
			return fail("damaged slice table");
		reader tableinput{table.data(), table.size()};
		slices.resize(count);
		for (auto &slice : slices)
		{
			std::uint32_t reserved2{0};
			tableinput.get(slice.tag);
			tableinput.get(slice.codec);
			tableinput.get(slice.offset);
			tableinput.get(slice.stored);
			tableinput.get(slice.size);
			tableinput.get(slice.crc);
			tableinput.get(reserved2);
			if (slice.stored > max_slice_size || slice.size > max_slice_size)
				return fail("damaged slice table");
		}
	}
	return true;
}

bool pack_file::has(chunk_key const &Key) const
{
	if (pack_of(Key) != m_key)
		return false;
	auto const x{Key.first - m_key.first * pack_side};
	auto const z{Key.second - m_key.second * pack_side};
	return false == m_slices[static_cast<std::size_t>(z) * pack_side + x].empty();
}

std::vector<chunk_key> pack_file::chunks() const
{
	std::vector<chunk_key> result;
	for (int z = 0; z < pack_side; ++z)
		for (int x = 0; x < pack_side; ++x)
			if (false == m_slices[static_cast<std::size_t>(z) * pack_side + x].empty())
				result.emplace_back(m_key.first * pack_side + x, m_key.second * pack_side + z);
	return result;
}

namespace
{

// the number of the cells of a chunk, read from the first of its slices that holds the chunk; 0 when it can't be read
template <typename Slices_> int chunkCellCount(std::ifstream &file, Slices_ const &slices)
{
	int cells{0};
	for (auto const &slice : slices)
	{
		if (slice.tag != tag_chunk)
			continue;
		std::vector<std::uint8_t> data;
		std::uint16_t count{0};
		if (file.is_open() && load_slice(file, slice, data))
		{
			reader input{data.data(), data.size()};
			if (input.get(count))
				cells = count;
		}
		break;
	}
	return cells;
}

} // namespace

std::vector<std::pair<chunk_key, int>> pack_file::chunk_cells() const
{
	std::vector<std::pair<chunk_key, int>> result;
	std::ifstream file{m_path, std::ios::binary};
	for (int z = 0; z < pack_side; ++z)
		for (int x = 0; x < pack_side; ++x)
		{
			auto const &slices{m_slices[static_cast<std::size_t>(z) * pack_side + x]};
			if (slices.empty())
				continue;
			auto const cells{chunkCellCount(file, slices)};
			result.emplace_back(chunk_key{m_key.first * pack_side + x, m_key.second * pack_side + z}, cells);
		}
	return result;
}

namespace
{

// the slices of a chunk by their kinds, null for the ones it doesn't have
template <typename Slice_> struct ChunkSlices
{
	Slice_ const *heights{nullptr};
	Slice_ const *base{nullptr};
	Slice_ const *adjust{nullptr};
	Slice_ const *paint{nullptr};
	Slice_ const *holes{nullptr};
	Slice_ const *grass{nullptr};
	Slice_ const *origin{nullptr};

	void take(Slice_ const &Slice)
	{
		if (Slice.tag == tag_heights)
			heights = &Slice;
		else if (Slice.tag == tag_base)
			base = &Slice;
		else if (Slice.tag == tag_adjust)
			adjust = &Slice;
		else if (Slice.tag == tag_paint)
			paint = &Slice;
		else if (Slice.tag == tag_holes)
			holes = &Slice;
		else if (Slice.tag == tag_grass)
			grass = &Slice;
		else if (Slice.tag == tag_origin)
			origin = &Slice;
		// slices of unknown kinds are left for newer versions of the simulator
	}
};

template <typename Slice_> bool readHeader(std::ifstream &File, Slice_ const &Slice, chunk_data &Chunk)
{
	std::vector<std::uint8_t> data;
	if (false == load_slice(File, Slice, data))
		return false;
	reader input{data.data(), data.size()};
	std::uint16_t cells{0};
	std::uint16_t samples{0};
	input.get(cells);
	input.get(samples);
	for (auto &layer : Chunk.layers)
		input.get(layer);
	Chunk.cells = cells;
	Chunk.paint = samples;
	return true;
}

template <typename Slice_> bool readHeights(std::ifstream &File, Slice_ const &Slice, chunk_data const &Chunk, std::vector<float> &Heights)
{
	auto const count{static_cast<std::size_t>(Chunk.side()) * Chunk.side()};
	std::vector<std::uint8_t> data;
	return load_slice(File, Slice, data) && decode_heights(data, count, Heights);
}

template <typename Slice_> bool readPaint(std::ifstream &File, Slice_ const *Slice, chunk_data &Chunk)
{
	auto const expected{static_cast<std::size_t>(Chunk.paint + 1) * (Chunk.paint + 1) * Chunk.layer_count()};
	return Slice != nullptr && load_slice(File, *Slice, Chunk.weights) && Chunk.weights.size() == expected;
}

template <typename Slice_> bool readHoles(std::ifstream &File, Slice_ const &Slice, chunk_data &Chunk)
{
	std::vector<std::uint8_t> data;
	if (false == load_slice(File, Slice, data))
		return false;
	reader input{data.data(), data.size()};
	std::uint16_t samples{0};
	input.get(samples);
	auto const count{static_cast<std::size_t>(samples + 1) * (samples + 1)};
	Chunk.holes = samples;
	Chunk.hole_mask.resize(count);
	return samples != 0 && input.left() == count && input.fill(std::as_writable_bytes(std::span{Chunk.hole_mask}));
}

template <typename Slice_> bool readGrassDensity(std::ifstream &File, Slice_ const &Slice, chunk_data &Chunk)
{
	std::vector<std::uint8_t> data;
	if (false == load_slice(File, Slice, data))
		return false;
	reader input{data.data(), data.size()};
	std::uint16_t samples{0};
	input.get(samples);
	for (auto &kind : Chunk.grass_kinds)
		input.get(kind);
	Chunk.grass = samples;
	auto const count{static_cast<std::size_t>(samples + 1) * (samples + 1) * Chunk.grass_count()};
	Chunk.grass_density.resize(count);
	return samples != 0 && input.left() == count && input.fill(std::as_writable_bytes(std::span{Chunk.grass_density}));
}

// of no use to the terrain itself: a damaged one is as good as none
template <typename Slice_> void readOrigin(std::ifstream &File, Slice_ const &Slice, chunk_data &Chunk)
{
	std::vector<std::uint8_t> data;
	if (false == load_slice(File, Slice, data) || data.empty())
		return;
	Chunk.by_hand = data.front() != 0;
	Chunk.origin.assign(data.begin() + 1, data.end());
}

// the slices of the chunk after its header read into it; returns: what is wrong with them, null when nothing is
template <typename Slice_> char const *readSlices(std::ifstream &File, ChunkSlices<Slice_> const &Slices, chunk_data &Chunk)
{
	if (false == readHeights(File, *Slices.heights, Chunk, Chunk.heights))
		return "damaged heights";
	if (Slices.base != nullptr && false == readHeights(File, *Slices.base, Chunk, Chunk.base))
		return "damaged base heights";
	// touch-ups go with the base heights only
	if (Slices.adjust != nullptr && false == Chunk.base.empty() && false == readHeights(File, *Slices.adjust, Chunk, Chunk.adjust))
		return "damaged touch-ups";
	if (Chunk.paint > 0 && false == readPaint(File, Slices.paint, Chunk))
		return "damaged paint";
	if (Slices.holes != nullptr && false == readHoles(File, *Slices.holes, Chunk))
		return "damaged holes";
	if (Slices.grass != nullptr && false == readGrassDensity(File, *Slices.grass, Chunk))
		return "damaged grass";
	if (Slices.origin != nullptr)
		readOrigin(File, *Slices.origin, Chunk);
	return nullptr;
}

} // namespace

std::shared_ptr<chunk_data> pack_file::read(chunk_key const &Key, std::string *Error) const
{
	auto const fail = [this, &Key, Error](std::string const &Message) -> std::shared_ptr<chunk_data> {
		if (Error != nullptr)
			*Error = std::format("{}: chunk {},{}: {}", m_path, Key.first, Key.second, Message);
		return nullptr;
	};
	if (false == has(Key))
		return fail("not in the file");
	auto const &slices{m_slices[static_cast<std::size_t>(Key.second - m_key.second * pack_side) * pack_side + (Key.first - m_key.first * pack_side)]};
	std::ifstream file{m_path, std::ios::binary};
	if (false == file.good())
		return fail("can't open the file");

	auto chunk{std::make_shared<chunk_data>()};
	chunk->key = Key;
	ChunkSlices<slice> found;
	bool header{false};
	for (auto const &entry : slices)
	{
		if (entry.tag != tag_chunk)
		{
			found.take(entry);
			continue;
		}
		if (false == readHeader(file, entry, *chunk))
			return fail("damaged chunk header");
		header = true;
	}
	if (false == header || found.heights == nullptr || chunk->cells <= 0 || chunk->cells > 4096)
		return fail("incomplete chunk");
	if (chunk->layers[0] == no_layer)
		chunk->layers[0] = 0;
	if (auto const *problem{readSlices(file, found, *chunk)}; problem != nullptr)
		return fail(problem);
	return chunk;
}

namespace
{

struct SliceRecord
{
	std::uint32_t tag;
	std::uint32_t codec;
	std::uint64_t offset;
	std::uint32_t stored;
	std::uint32_t size;
	std::uint32_t crc;
};

using SliceTables = std::array<std::vector<SliceRecord>, pack_side * pack_side>;

// gathers the data of the slices of a pack
struct SliceWriter
{
	bool compress;
	std::vector<std::uint8_t> payload{}; // slice data, placed after the header

	void add(std::vector<SliceRecord> &Table, std::uint32_t const Tag, std::vector<std::uint8_t> const &Data)
	{
		SliceRecord record{Tag, codec_stored, header_size + payload.size(), static_cast<std::uint32_t>(Data.size()), static_cast<std::uint32_t>(Data.size()), checksum(Data)};
		if (compress && Data.size() > 64)
		{
			std::vector<std::uint8_t> packed(ZSTD_compressBound(Data.size()));
			auto const result{ZSTD_compress(packed.data(), packed.size(), Data.data(), Data.size(), zstd_level)};
			if (false == ZSTD_isError(result) && result < Data.size())
			{
				packed.resize(result);
				record.codec = codec_zstd;
				record.stored = static_cast<std::uint32_t>(packed.size());
				payload.insert(payload.end(), packed.begin(), packed.end());
				Table.push_back(record);
				return;
			}
		}
		payload.insert(payload.end(), Data.begin(), Data.end());
		Table.push_back(record);
	}

	void addHeights(std::vector<SliceRecord> &Table, std::uint32_t const Tag, std::vector<float> const &Heights)
	{
		std::vector<std::uint8_t> data;
		encode_heights(Heights, data);
		add(Table, Tag, data);
	}

	void addChunk(std::vector<SliceRecord> &Table, chunk_data const &Chunk)
	{
		std::vector<std::uint8_t> data;
		put<std::uint16_t>(data, static_cast<std::uint16_t>(Chunk.cells));
		put<std::uint16_t>(data, static_cast<std::uint16_t>(Chunk.layer_count() > 1 ? Chunk.paint : 0));
		for (auto const layer : Chunk.layers)
			put<std::uint16_t>(data, layer);
		add(Table, tag_chunk, data);
		addHeights(Table, tag_heights, Chunk.heights);
		if (Chunk.base.size() == Chunk.heights.size())
		{
			addHeights(Table, tag_base, Chunk.base);
			if (Chunk.adjust.size() == Chunk.heights.size())
				addHeights(Table, tag_adjust, Chunk.adjust);
		}
		if (Chunk.paint > 0 && Chunk.layer_count() > 1)
			add(Table, tag_paint, Chunk.weights);
		if (Chunk.has_holes())
		{
			data.clear();
			put<std::uint16_t>(data, static_cast<std::uint16_t>(Chunk.holes));
			data.insert(data.end(), Chunk.hole_mask.begin(), Chunk.hole_mask.end());
			add(Table, tag_holes, data);
		}
		if (auto const kinds{Chunk.grass_count()}; kinds > 0 && Chunk.grass_density.size() == static_cast<std::size_t>(Chunk.grass + 1) * (Chunk.grass + 1) * kinds)
		{
			data.clear();
			put<std::uint16_t>(data, static_cast<std::uint16_t>(Chunk.grass));
			for (auto const kind : Chunk.grass_kinds)
				put<std::uint16_t>(data, kind);
			data.insert(data.end(), Chunk.grass_density.begin(), Chunk.grass_density.end());
			add(Table, tag_grass, data);
		}
		if (Chunk.by_hand || false == Chunk.origin.empty())
		{
			data.assign(1, Chunk.by_hand ? 1 : 0);
			data.insert(data.end(), Chunk.origin.begin(), Chunk.origin.end());
			add(Table, tag_origin, data);
		}
	}
};

// the whole content of a pack file
std::vector<std::uint8_t> packContent(pack_key const &Key, SliceTables const &Tables, std::vector<std::uint8_t> const &Payload)
{
	std::vector<std::uint8_t> file;
	file.reserve(header_size + Payload.size() + 4096);
	put<std::uint32_t>(file, pack_magic);
	put<std::uint32_t>(file, pack_version);
	put<std::int32_t>(file, Key.first);
	put<std::int32_t>(file, Key.second);
	put<std::uint32_t>(file, pack_side);
	put<float>(file, static_cast<float>(chunk_size));
	auto const indexfield{file.size()};
	put<std::uint64_t>(file, 0);
	file.resize(header_size, 0);
	file.insert(file.end(), Payload.begin(), Payload.end());
	// slice tables
	std::array<std::uint64_t, pack_side * pack_side> tableoffsets{};
	for (std::size_t i = 0; i < Tables.size(); ++i)
	{
		if (Tables[i].empty())
			continue;
		tableoffsets[i] = file.size();
		for (auto const &record : Tables[i])
		{
			put<std::uint32_t>(file, record.tag);
			put<std::uint32_t>(file, record.codec);
			put<std::uint64_t>(file, record.offset);
			put<std::uint32_t>(file, record.stored);
			put<std::uint32_t>(file, record.size);
			put<std::uint32_t>(file, record.crc);
			put<std::uint32_t>(file, 0);
		}
	}
	// chunk index
	put_at<std::uint64_t>(file, indexfield, file.size());
	for (std::size_t i = 0; i < Tables.size(); ++i)
	{
		put<std::uint64_t>(file, tableoffsets[i]);
		put<std::uint32_t>(file, static_cast<std::uint32_t>(Tables[i].size()));
		put<std::uint32_t>(file, 0);
	}
	return file;
}

// written next to the old file first, so a failed write doesn't take the old content with it
bool replaceFile(std::filesystem::path const &Path, std::vector<std::uint8_t> const &Content, std::string *Error)
{
	std::error_code ec;
	std::filesystem::create_directories(Path.parent_path(), ec);
	std::filesystem::path temporary{Path};
	temporary += ".tmp";
	{
		std::ofstream out{temporary, std::ios::binary | std::ios::trunc};
		out.write(reinterpret_cast<char const *>(Content.data()), Content.size());
		if (false == out.good())
			return failWith(Error, "can't write " + temporary.string());
	}
	std::filesystem::rename(temporary, Path, ec);
	if (ec)
	{
		// some systems won't replace an existing file with rename
		std::filesystem::remove(Path, ec);
		std::filesystem::rename(temporary, Path, ec);
		if (ec)
			return failWith(Error, "can't replace " + Path.string() + ": " + ec.message());
	}
	return true;
}

} // namespace

bool write_pack(std::filesystem::path const &Path, pack_key const &Key, std::vector<chunk_ptr> const &Chunks, bool const Compress, std::string *Error)
{
	SliceTables tables;
	SliceWriter writer{Compress};
	for (auto const &chunk : Chunks)
	{
		if (chunk == nullptr || false == chunk->valid() || pack_of(chunk->key) != Key)
			continue;
		auto &table{tables[static_cast<std::size_t>(chunk->key.second - Key.second * pack_side) * pack_side + (chunk->key.first - Key.first * pack_side)]};
		table.clear();
		writer.addChunk(table, *chunk);
	}
	return replaceFile(Path, packContent(Key, tables, writer.payload), Error);
}

void surface_patch::bounds(glm::dvec2 &Low, glm::dvec2 &High) const
{
	Low = glm::dvec2{std::numeric_limits<double>::max()};
	High = glm::dvec2{-std::numeric_limits<double>::max()};
	for (auto const &point : outline)
	{
		Low = glm::min(Low, point);
		High = glm::max(High, point);
	}
}

namespace
{

// the fields of a line of the patches file, apart by tabs
std::vector<std::string> tabFields(std::string_view const line)
{
	std::vector<std::string> fields;
	std::size_t start{0};
	for (;;)
	{
		auto const tab{line.find('\t', start)};
		fields.emplace_back(line.substr(start, tab == std::string_view::npos ? std::string_view::npos : tab - start));
		if (tab == std::string_view::npos)
			break;
		start = tab + 1;
	}
	return fields;
}

// the outline of a patch of the patches file, x z pairs apart by spaces, as far as they're pairs of numbers. false where something isn't
bool outlineOfField(std::string const &Field, std::vector<glm::dvec2> &Outline)
{
	std::istringstream points{Field};
	double x{0.0};
	double z{0.0};
	while (points >> x)
	{
		if (!(points >> z))
			return false;
		Outline.emplace_back(x, z);
	}
	return points.eof();
}

// the patch of a line of the patches file, nothing where it can't be one. Whole tells whether all of the line was read
std::optional<surface_patch> patchOfFields(std::vector<std::string> const &fields, bool &Whole)
{
	Whole = false;
	if (fields.size() < 7)
		return std::nullopt;
	auto const kinded{fields.size() >= 11 && (fields[6] == "paint" || fields[6] == "surface")};
	surface_patch patch;
	patch.follow = true;
	patch.name = fields[0];
	patch.material = fields[1];
	patch.size = std::max(0.f, static_cast<float>(std::atof(fields[2].c_str())));
	patch.rotation = static_cast<float>(std::atof(fields[3].c_str()));
	patch.lift = static_cast<float>(std::atof(fields[4].c_str()));
	patch.spacing = std::max(0.1, std::atof(fields[5].c_str()));
	if (kinded)
	{
		patch.paint = fields[6] == "paint";
		patch.feather = std::max(0.f, static_cast<float>(std::atof(fields[7].c_str())));
		patch.noise = std::max(0.f, static_cast<float>(std::atof(fields[8].c_str())));
		patch.noise_scale = std::max(0.5f, static_cast<float>(std::atof(fields[9].c_str())));
	}
	if (kinded && fields.size() >= 12)
		patch.shape = fields[11];
	if (kinded && fields.size() >= 13)
		patch.grass = std::max(-2, std::atoi(fields[12].c_str()));
	if (kinded && fields.size() >= 14)
		patch.field = fields[13];
	auto const pairs{outlineOfField(fields[kinded ? 10 : 6], patch.outline)};
	if (false == isWhole(patch))
		return std::nullopt;
	Whole = pairs;
	return patch;
}

} // namespace

// the patches file: a line a patch, its fields apart by tabs: name, material, repeat, rotation, lift, spacing, kind (paint or
// surface), transition, noise, the waves of the noise, then the outline as x z pairs apart by spaces. Lines starting with # are
// left out. The patches of it follow the terrain. The files written before the kind came have the outline right after the spacing.
// a line which isn't a patch, or has something else in its outline, is told of; what can be drawn is there
bool load_patches(std::string const &Path, std::vector<surface_patch> &Patches, std::string *Error)
{
	auto const name{std::filesystem::path{Path}.filename().string()};
	std::ifstream file{Path};
	if (false == file.is_open())
	{
		noteUnread(Error, "can't read " + name);
		return false;
	}
	auto whole{true};
	auto number{0};
	std::string line;
	while (std::getline(file, line))
	{
		++number;
		if (line[0] == '#' || line.find_first_not_of(" \t\r") == std::string::npos)
			continue;
		if (line.back() == '\r')
			line.pop_back();
		auto wholeline{false};
		if (auto patch{patchOfFields(tabFields(line), wholeline)}; patch.has_value())
			Patches.push_back(std::move(*patch));
		if (wholeline)
			continue;
		whole = false;
		noteUnread(Error, std::format("line {} of {} isn't a whole patch", number, name));
	}
	if (file.bad())
	{
		whole = false;
		noteUnread(Error, "can't read " + name + " to its end");
	}
	return whole;
}

bool save_patches(std::string const &Path, std::vector<surface_patch> const &Patches)
{
	std::ostringstream file;
	file << "# surfaces cut out of the terrain: name, material, repeat, rotation, lift, spacing, kind (paint/surface), transition, noise, waves of the noise, outline x z ... (tabs between the fields)\n";
	for (auto const &patch : Patches)
	{
		if (false == patch.follow || false == isWhole(patch))
			continue; // the ones with heights of their own stay in the manifest
		file << patch.name << '\t' << patch.material << '\t' << patch.size << '\t' << patch.rotation << '\t' << patch.lift << '\t' << patch.spacing << '\t' << (patch.paint ? "paint" : "surface") << '\t'
		     << patch.feather << '\t' << patch.noise << '\t' << patch.noise_scale << '\t';
		for (std::size_t i = 0; i < patch.outline.size(); ++i)
		{
			file << std::format("{}{:.2f} {:.2f}", i > 0 ? " " : "", patch.outline[i].x, patch.outline[i].y);
		}
		if (false == patch.shape.empty() || patch.grass != -2 || false == patch.field.empty())
			file << '\t' << patch.shape;
		if (patch.grass != -2 || false == patch.field.empty())
			file << '\t' << patch.grass;
		if (false == patch.field.empty())
			file << '\t' << patch.field;
		file << '\n';
	}
	// in text mode as it always was: the line ends of the system
	return WriteFileWhole(Path, file.view(), std::ios::out);
}

bool surface_patch::height(double const X, double const Z, double &Height) const
{
	if (columns < 2 || rows < 2 || heights.size() != static_cast<std::size_t>(columns) * rows)
		return false;
	auto const u{(X - origin.x) / spacing};
	auto const v{(Z - origin.y) / spacing};
	if (u < -1e-6 || v < -1e-6 || u > columns - 1 + 1e-6 || v > rows - 1 + 1e-6)
		return false;
	auto const ix{std::clamp(static_cast<int>(std::floor(u)), 0, columns - 2)};
	auto const iz{std::clamp(static_cast<int>(std::floor(v)), 0, rows - 2)};
	auto const fx{std::clamp(u - ix, 0.0, 1.0)};
	auto const fz{std::clamp(v - iz, 0.0, 1.0)};
	auto const at = [&](int const Column, int const Row) { return static_cast<double>(heights[static_cast<std::size_t>(Row) * columns + Column]); };
	Height = (at(ix, iz) * (1.0 - fx) + at(ix + 1, iz) * fx) * (1.0 - fz) + (at(ix, iz + 1) * (1.0 - fx) + at(ix + 1, iz + 1) * fx) * fz + lift;
	return true;
}

namespace
{
double cross(glm::dvec2 const &O, glm::dvec2 const &A, glm::dvec2 const &B)
{
	return (A.x - O.x) * (B.y - O.y) - (A.y - O.y) * (B.x - O.x);
}

bool insideTriangle(glm::dvec2 const &P, glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C)
{
	return cross(A, B, P) >= 0.0 && cross(B, C, P) >= 0.0 && cross(C, A, P) >= 0.0;
}

// the indices of the outline, turned counterclockwise
std::vector<std::uint32_t> counterclockwiseRing(std::vector<glm::dvec2> const &Outline)
{
	auto const count{Outline.size()};
	double area{0.0};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const &a{Outline[i]};
		auto const &b{Outline[(i + 1) % count]};
		area += a.x * b.y - b.x * a.y;
	}
	std::vector<std::uint32_t> ring(count);
	for (std::size_t i = 0; i < count; ++i)
		ring[i] = static_cast<std::uint32_t>(area >= 0.0 ? i : count - 1 - i);
	return ring;
}

// whether no other corner of the ring lies in the triangle of the corner and its neighbours
bool isEar(std::vector<glm::dvec2> const &Outline, std::vector<std::uint32_t> const &Ring, std::uint32_t const Prev, std::uint32_t const Curr, std::uint32_t const Next)
{
	auto const &a{Outline[Prev]};
	auto const &b{Outline[Curr]};
	auto const &c{Outline[Next]};
	return std::ranges::none_of(Ring, [&Outline, &a, &b, &c, Prev, Curr, Next](std::uint32_t const Other) {
		return Other != Prev && Other != Curr && Other != Next && insideTriangle(Outline[Other], a, b, c);
	});
}

// clips the first ear off the ring into the result; false when there is none
bool clipEar(std::vector<glm::dvec2> const &Outline, std::vector<std::uint32_t> &Ring, std::vector<std::uint32_t> &Result)
{
	auto const count{Ring.size()};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const prev{Ring[(i + count - 1) % count]};
		auto const curr{Ring[i]};
		auto const next{Ring[(i + 1) % count]};
		if (cross(Outline[prev], Outline[curr], Outline[next]) <= 1e-12)
			continue; // reflex or degenerate corner
		if (false == isEar(Outline, Ring, prev, curr, next))
			continue;
		Result.insert(Result.end(), {prev, curr, next});
		Ring.erase(Ring.begin() + i);
		return true;
	}
	return false;
}
} // namespace

std::vector<std::uint32_t> triangulate(std::vector<glm::dvec2> const &Outline)
{
	std::vector<std::uint32_t> result;
	auto const count{Outline.size()};
	if (count < 3)
		return result;
	// ear clipping, the outline turned counterclockwise first
	auto ring{counterclockwiseRing(Outline)};
	std::size_t guard{0};
	while (ring.size() > 3 && guard < count * count)
	{
		++guard;
		if (false == clipEar(Outline, ring, result))
			break; // a self-crossing outline; what's left goes as a fan
	}
	for (std::size_t i = 1; i + 1 < ring.size(); ++i)
		result.insert(result.end(), {ring[0], ring[i], ring[i + 1]});
	return result;
}

double water_body::level_near(glm::dvec2 const &Place) const
{
	auto nearest{std::numeric_limits<double>::max()};
	auto found{level};
	for (std::size_t i = 0; i < levels.size(); ++i)
		if (auto const distance{glm::distance(Place, 0.5 * (outline[i] + outline[outline.size() - 1 - i]))}; distance < nearest)
		{
			nearest = distance;
			found = levels[i];
		}
	return found;
}

void water_body::move_to(double const Level)
{
	for (auto &along : levels)
		along += Level - level;
	level = Level;
}

std::vector<std::uint32_t> water_triangles(water_body const &Water)
{
	if (Water.levels.empty())
		return triangulate(Water.outline);
	// from pair to pair of the banks
	std::vector<std::uint32_t> result;
	auto const last{static_cast<std::uint32_t>(Water.outline.size() - 1)};
	auto const add = [&Water, &result](std::uint32_t const A, std::uint32_t const B, std::uint32_t const C) {
		if (cross(Water.outline[A], Water.outline[B], Water.outline[C]) >= 0.0)
			result.insert(result.end(), {A, B, C});
		else
			result.insert(result.end(), {A, C, B});
	};
	for (std::uint32_t i = 1; i < Water.levels.size(); ++i)
	{
		add(i - 1, i, last - i);
		add(i - 1, last - i, last - i + 1);
	}
	return result;
}

// meshes

int max_stride(int const Cells)
{
	int stride{1};
	while (stride * 4 <= Cells)
		stride *= 2;
	return stride;
}

namespace
{
int segments(int const Cells, int const Stride)
{
	return (Cells + Stride - 1) / Stride;
}
} // namespace

std::size_t mesh_vertex_count(int const Cells, int const Stride)
{
	auto const n{static_cast<std::size_t>(segments(Cells, Stride))};
	return (n + 1) * (n + 1) + 4 * (n + 1);
}

void build_indices(int const Cells, int const Stride, gfx::index_array &Out)
{
	auto const n{static_cast<gfx::basic_index>(segments(Cells, Stride))};
	auto const row{n + 1};
	auto const grid{row * row};
	Out.clear();
	Out.reserve(static_cast<std::size_t>(n) * n * 6 + static_cast<std::size_t>(n) * 24);
	auto const at = [&](gfx::basic_index const I, gfx::basic_index const J) { return J * row + I; };
	for (gfx::basic_index j = 0; j < n; ++j)
		for (gfx::basic_index i = 0; i < n; ++i)
		{
			auto const v00{at(i, j)};
			auto const v10{at(i + 1, j)};
			auto const v01{at(i, j + 1)};
			auto const v11{at(i + 1, j + 1)};
			Out.insert(Out.end(), {v00, v01, v10, v11, v10, v01});
		}
	// skirts: south (low z) and east face the way the edge is walked turns them, north and west are turned around
	auto const skirt = [&](gfx::basic_index const Skirt, auto const &Edge, bool const Flip) {
		for (gfx::basic_index k = 0; k < n; ++k)
		{
			auto const a{Edge(k)};
			auto const b{Edge(k + 1)};
			auto const la{Skirt + k};
			auto const lb{Skirt + k + 1};
			if (Flip)
				Out.insert(Out.end(), {la, b, a, la, lb, b});
			else
				Out.insert(Out.end(), {a, b, la, b, lb, la});
		}
	};
	skirt(grid, [&at](gfx::basic_index const K) { return at(K, 0); }, false);
	skirt(grid + row, [&at, n](gfx::basic_index const K) { return at(K, n); }, true);
	skirt(grid + 2 * row, [&at](gfx::basic_index const K) { return at(0, K); }, true);
	skirt(grid + 3 * row, [&at, n](gfx::basic_index const K) { return at(n, K); }, false);
}

void cut_indices(chunk_data const &Chunk, int const Stride, gfx::index_array &Indices)
{
	if (false == Chunk.has_holes())
		return;
	auto const cells{Chunk.cells};
	auto const stride{std::clamp(Stride, 1, max_stride(cells))};
	auto const n{segments(cells, stride)};
	auto const grid{static_cast<std::size_t>(n) * n * 6};
	if (Indices.size() != grid + static_cast<std::size_t>(n) * 24)
		return;
	auto const coordinate = [&](int const I) { return std::min(I * stride, cells); };
	// the triangles of a cell cut out entirely become empty ones, so the count of the indices stays
	std::vector<bool> cut(static_cast<std::size_t>(n) * n, false);
	for (int j = 0; j < n; ++j)
		for (int i = 0; i < n; ++i)
		{
			if (false == Chunk.cut_cells(coordinate(i), coordinate(j), coordinate(i + 1), coordinate(j + 1)))
				continue;
			cut[static_cast<std::size_t>(j) * n + i] = true;
			std::fill_n(Indices.begin() + (static_cast<std::size_t>(j) * n + i) * 6, 6, Indices[(static_cast<std::size_t>(j) * n + i) * 6]);
		}
	// the skirts along the cells cut out would hang in the opening
	auto const skirt = [&](std::size_t const Skirt, auto const &Cell) {
		for (int k = 0; k < n; ++k)
			if (Cell(k))
			{
				auto const first{grid + (Skirt * n + k) * 6};
				std::fill_n(Indices.begin() + first, 6, Indices[first]);
			}
	};
	skirt(0, [&cut](int const K) { return cut[K]; });
	skirt(1, [&cut, &n](int const K) { return cut[static_cast<std::size_t>(n - 1) * n + K]; });
	skirt(2, [&cut, &n](int const K) { return cut[static_cast<std::size_t>(K) * n]; });
	skirt(3, [&cut, &n](int const K) { return cut[static_cast<std::size_t>(K) * n + n - 1]; });
}

void build_mesh(chunk_data const &Chunk, int const Stride, glm::dvec3 const &Origin, height_source const &Outside, mesh &Out)
{
	auto const cells{Chunk.cells};
	auto const stride{std::clamp(Stride, 1, max_stride(cells))};
	auto const n{segments(cells, stride)};
	auto const spacing{Chunk.spacing()};
	auto const low{Chunk.corner()};
	auto const texturebase{pack_corner(pack_of(Chunk.key))};
	auto const coordinate = [&](int const I) { return std::min(I * stride, cells); };

	// heights of the grid points, the neighbouring chunks asked about the points past the edges
	auto const sample = [&](int const Ix, int const Iz) -> double {
		if (Ix >= 0 && Ix <= cells && Iz >= 0 && Iz <= cells)
			return Chunk.height(Ix, Iz);
		if (double height; Outside && Outside(low.x + Ix * spacing, low.y + Iz * spacing, height))
			return height;
		return Chunk.height(std::clamp(Ix, 0, cells), std::clamp(Iz, 0, cells));
	};
	// normals from the differences over the stride, so the distant, coarse grid is lit as it's drawn
	auto const normal = [&](int const Ix, int const Iz) {
		auto const dx{(sample(Ix + stride, Iz) - sample(Ix - stride, Iz)) / (2.0 * stride * spacing)};
		auto const dz{(sample(Ix, Iz + stride) - sample(Ix, Iz - stride)) / (2.0 * stride * spacing)};
		return glm::normalize(glm::vec3(static_cast<float>(-dx), 1.f, static_cast<float>(-dz)));
	};

	// the skirt has to reach below the edge of a neighbour drawn with a coarser grid
	double deviation{0.0};
	{
		auto const coarse{std::min(stride * 4, cells)};
		auto const edge = [&](auto const &Height) {
			for (int start = 0; start < cells; start += coarse)
			{
				auto const end{std::min(start + coarse, cells)};
				auto const a{Height(start)};
				auto const b{Height(end)};
				for (int k = start + 1; k < end; ++k)
					deviation = std::max(deviation, std::abs(Height(k) - (a + (b - a) * (k - start) / double(end - start))));
			}
		};
		edge([&Chunk](int const K) { return static_cast<double>(Chunk.height(K, 0)); });
		edge([&Chunk, cells](int const K) { return static_cast<double>(Chunk.height(K, cells)); });
		edge([&Chunk](int const K) { return static_cast<double>(Chunk.height(0, K)); });
		edge([&Chunk, cells](int const K) { return static_cast<double>(Chunk.height(cells, K)); });
	}
	auto const skirtdepth{static_cast<float>(0.5 + 2.0 * deviation + 0.05 * stride * spacing)};

	Out.vertices.clear();
	Out.vertices.reserve(mesh_vertex_count(cells, stride));
	glm::dvec3 lowest{std::numeric_limits<double>::max()};
	glm::dvec3 highest{-std::numeric_limits<double>::max()};
	auto const vertex = [&](int const Ix, int const Iz, float const Drop) {
		gfx::basic_vertex v;
		glm::dvec3 const world{low.x + Ix * spacing, Chunk.height(Ix, Iz), low.y + Iz * spacing};
		lowest = glm::min(lowest, world);
		highest = glm::max(highest, world);
		v.position = glm::vec3(world - Origin);
		v.position.y -= Drop;
		v.normal = normal(Ix, Iz);
		// texture coordinates in metres from the corner of the pack: small enough for floats, and seamless for any
		// texture repeating a whole number of times over the pack. v runs along -z, the way the tangent space expects it
		v.texture = glm::vec2(static_cast<float>(world.x - texturebase.x), static_cast<float>(texturebase.y - world.z));
		auto const tangent{glm::vec3(1.f, 0.f, 0.f) - v.normal * v.normal.x};
		v.tangent = glm::vec4(glm::length(tangent) > 1e-6f ? glm::normalize(tangent) : glm::vec3(1.f, 0.f, 0.f), 1.f);
		Out.vertices.push_back(v);
	};
	for (int j = 0; j <= n; ++j)
		for (int i = 0; i <= n; ++i)
			vertex(coordinate(i), coordinate(j), 0.f);
	for (int k = 0; k <= n; ++k)
		vertex(coordinate(k), 0, skirtdepth);
	for (int k = 0; k <= n; ++k)
		vertex(coordinate(k), cells, skirtdepth);
	for (int k = 0; k <= n; ++k)
		vertex(0, coordinate(k), skirtdepth);
	for (int k = 0; k <= n; ++k)
		vertex(cells, coordinate(k), skirtdepth);

	build_indices(cells, stride, Out.indices);
	Out.cut = Chunk.has_holes();
	if (Out.cut)
		cut_indices(Chunk, stride, Out.indices);
	Out.centre = (lowest + highest) * 0.5;
	Out.radius = static_cast<float>(glm::length(highest - lowest) * 0.5 + skirtdepth);
	Out.low = lowest - glm::dvec3{0.0, skirtdepth, 0.0};
	Out.high = highest;
}

} // namespace heightmap
