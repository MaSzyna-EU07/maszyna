/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/scenerymergeground.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <limits>
#include <numeric>
#include <set>
#include <utility>

#include "utilities/utilities.h"

namespace scenery_merge {

namespace {

using heightmap::chunk_data;
using heightmap::chunk_key;
using heightmap::chunk_ptr;
using heightmap::chunk_size;
using heightmap::manifest;

constexpr std::size_t keptChunks{64};
// the squares the share of the two is asked for in
constexpr int shareCells{10};

// the numbers of the palettes of the added terrain in those of the one made
struct Palettes {
	std::vector<std::uint16_t> layers;
	std::vector<std::uint16_t> grass;
};

std::uint16_t numberIn(std::vector<std::uint16_t> const &numbers, std::uint16_t const number) {
	return number < numbers.size() ? numbers[number] : heightmap::no_layer;
}

bool sameGrass(heightmap::grass_def const &left, heightmap::grass_def const &right) {
	return left.name == right.name && left.base == right.base && left.tip == right.tip && left.height == right.height && left.density == right.density && left.archetype == right.archetype;
}

// ---- the making of a chunk

class ChunkMaking {
public:
	ChunkMaking(Ground const *base, Ground const *added, Placement const &placement, GroundRule const &rule, Palettes const &palettes) :
	    m_base{base}, m_added{added}, m_placement{placement}, m_back{Placed({glm::dvec3{0.0}, -placement.turn}, -placement.shift), -placement.turn}, m_rule{rule}, m_palettes{palettes} {
		auto const whole{[](double const number) { return std::abs(number / chunk_size - std::round(number / chunk_size)) < 1e-6; }};
		m_aligned = placement.turn == 0.0 && whole(placement.shift.x) && whole(placement.shift.z);
	}
	// the chunks of the added terrain the one of the key lies over
	std::vector<chunk_key> Under(chunk_key const &key) const {
		std::vector<chunk_key> under;
		if (m_added == nullptr)
			return under;
		auto const [low, high]{boxOf(key, m_back)};
		for (auto x{low.first}; x <= high.first; ++x) {
			for (auto z{low.second}; z <= high.second; ++z) {
				if (m_added->Chunks().contains({x, z}))
					under.emplace_back(x, z);
			}
		}
		return under;
	}
	// the chunks of the terrain made a chunk of the added one lies over
	std::vector<chunk_key> Over(chunk_key const &key) const {
		std::vector<chunk_key> over;
		auto const [low, high]{boxOf(key, m_placement)};
		for (auto x{low.first}; x <= high.first; ++x) {
			for (auto z{low.second}; z <= high.second; ++z)
				over.emplace_back(x, z);
		}
		return over;
	}
	chunk_ptr Make(chunk_key const &key) {
		m_key = key;
		m_own = m_base != nullptr ? m_base->Chunk(key) : nullptr;
		m_under.clear();
		for (auto const &place : Under(key)) {
			if (auto chunk{m_added->Chunk(place)}; chunk != nullptr)
				m_under.try_emplace(place, std::move(chunk));
		}
		auto const cut{findShares()};
		// a chunk of the box around a turned one may lie beside it, with no ground of either
		if (m_under.empty() && (m_own == nullptr || false == cut))
			return m_own;
		if (m_own == nullptr && m_aligned && m_under.size() == 1 && false == cut)
			return moved();
		return composed();
	}

private:
	using Keys = std::pair<chunk_key, chunk_key>;
	static Keys boxOf(chunk_key const &key, Placement const &placement) {
		auto const corner{heightmap::chunk_corner(key)};
		glm::dvec2 low{std::numeric_limits<double>::max()};
		glm::dvec2 high{std::numeric_limits<double>::lowest()};
		for (int index = 0; index < 4; ++index) {
			// a little in, so that a chunk on the grid of the other lies over one chunk alone
			auto const inside{[](int const side) { return side == 0 ? 0.01 : chunk_size - 0.01; }};
			auto const point{Placed(placement, {corner.x + inside(index % 2), 0.0, corner.y + inside(index / 2)})};
			low = glm::min(low, glm::dvec2{point.x, point.z});
			high = glm::max(high, glm::dvec2{point.x, point.z});
		}
		return {heightmap::chunk_at(low.x, low.y), heightmap::chunk_at(high.x, high.y)};
	}
	glm::dvec2 at(int const x, int const z, int const cells) const { return heightmap::chunk_corner(m_key) + glm::dvec2{x, z} * (chunk_size / cells); }
	// the chunk of the added terrain at the place and the place in it
	std::pair<chunk_data const *, glm::dvec2> underAt(glm::dvec2 const &place) const {
		auto const back{Placed(m_back, {place.x, 0.0, place.y})};
		glm::dvec2 const point{back.x, back.z};
		// one on the edge of two is in either
		for (auto const &[key, chunk] : m_under) {
			auto const inside{point - chunk->corner()};
			if (inside.x >= -1e-6 && inside.y >= -1e-6 && inside.x <= chunk_size + 1e-6 && inside.y <= chunk_size + 1e-6)
				return {chunk.get(), point};
		}
		return {nullptr, point};
	}
	// the shares and the cuts on a net over the chunk; returns whether anything is cut out of it
	bool findShares() {
		auto cut{false};
		for (int z = 0; z <= shareCells; ++z) {
			for (int x = 0; x <= shareCells; ++x) {
				auto const place{at(x, z, shareCells)};
				auto const under{underAt(place).first != nullptr};
				auto &node{m_net[static_cast<std::size_t>(z * (shareCells + 1) + x)]};
				if (m_own == nullptr)
					node.added = 1.0;
				else
					node.added = under ? m_rule.added(place.x, place.y) : 0.0;
				// where both have ground nothing is cut, the share leads one into the other
				auto const alone{(m_own != nullptr) != under};
				node.cut = alone && m_rule.cut(m_own != nullptr, place.x, place.y) ? 1.0 : 0.0;
				cut = cut || node.cut > 0.0 || (m_own == nullptr && false == under);
			}
		}
		return cut;
	}
	struct Node {
		double added{0.0};
		double cut{0.0};
	};
	Node shareAt(glm::dvec2 const &place) const {
		auto const inside{(place - heightmap::chunk_corner(m_key)) * (shareCells / chunk_size)};
		auto const x{std::clamp(static_cast<int>(inside.x), 0, shareCells - 1)};
		auto const z{std::clamp(static_cast<int>(inside.y), 0, shareCells - 1)};
		auto const part{glm::clamp(inside - glm::dvec2{x, z}, 0.0, 1.0)};
		auto const node{[this, x, z](int const right, int const up) { return m_net[static_cast<std::size_t>((z + up) * (shareCells + 1) + x + right)]; }};
		auto const lead{[&part, &node](double Node::*const value) {
			return glm::mix(glm::mix(node(0, 0).*value, node(1, 0).*value, part.x), glm::mix(node(0, 1).*value, node(1, 1).*value, part.x), part.y);
		}};
		return {lead(&Node::added), lead(&Node::cut)};
	}
	// how much of the ground at the place is of the added terrain, where it has any
	double addedAt(glm::dvec2 const &place, chunk_data const *under) const {
		if (under == nullptr)
			return 0.0;
		return m_own == nullptr ? 1.0 : shareAt(place).added;
	}
	chunk_ptr moved() const {
		auto chunk{std::make_shared<chunk_data>(*m_under.begin()->second)};
		chunk->key = m_key;
		for (auto *heights : {&chunk->heights, &chunk->base}) {
			for (auto &height : *heights)
				height += static_cast<float>(m_placement.shift.y);
		}
		for (auto &layer : chunk->layers)
			layer = numberIn(m_palettes.layers, layer);
		for (auto &kind : chunk->grass_kinds)
			kind = numberIn(m_palettes.grass, kind);
		return chunk;
	}
	chunk_ptr composed() const {
		auto chunk{std::make_shared<chunk_data>()};
		chunk->key = m_key;
		chunk->cells = m_own != nullptr ? m_own->cells : 1;
		auto shaped{m_own != nullptr && false == m_own->base.empty()};
		for (auto const &[key, under] : m_under) {
			chunk->cells = std::max(chunk->cells, under->cells);
			shaped = shaped || false == under->base.empty();
		}
		composeHeights(*chunk, shaped);
		composePaint(*chunk);
		composeHoles(*chunk);
		composeGrass(*chunk);
		return chunk;
	}
	void composeHeights(chunk_data &chunk, bool const shaped) const {
		using Field = std::vector<float> chunk_data::*;
		std::array<std::pair<Field, bool>, 3> const fields{std::pair{&chunk_data::heights, true}, std::pair{&chunk_data::base, shaped}, std::pair{&chunk_data::adjust, shaped}};
		for (auto const &[field, made] : fields) {
			if (false == made)
				continue;
			auto &heights{chunk.*field};
			heights.reserve(static_cast<std::size_t>(chunk.side()) * chunk.side());
			auto last{m_own == nullptr ? static_cast<float>(m_placement.shift.y) + m_under.begin()->second->heights.front() : 0.f};
			for (int z = 0; z < chunk.side(); ++z) {
				for (int x = 0; x < chunk.side(); ++x) {
					last = heightAt(at(x, z, chunk.cells), field, field == &chunk_data::adjust ? 0.f : last);
					heights.push_back(last);
				}
			}
		}
	}
	// the field of a chunk at the place: the heights where it has none before the modifiers, no touch-ups where it has none
	static double fieldOf(chunk_data const &chunk, std::vector<float> chunk_data::*const field, glm::dvec2 const &place) {
		auto const &own{chunk.*field};
		if (own.empty() && field == &chunk_data::adjust)
			return 0.0;
		return chunk.height_in(own.empty() ? chunk.heights : own, place.x, place.y);
	}
	float heightAt(glm::dvec2 const &place, std::vector<float> chunk_data::*const field, float const none) const {
		auto const [under, point]{underAt(place)};
		auto const lift{field == &chunk_data::adjust ? 0.0 : m_placement.shift.y};
		if (under == nullptr)
			return m_own != nullptr ? static_cast<float>(fieldOf(*m_own, field, place)) : none;
		auto const added{fieldOf(*under, field, point) + lift};
		return static_cast<float>(m_own != nullptr ? glm::mix(fieldOf(*m_own, field, place), added, addedAt(place, under)) : added);
	}
	// the weights of the materials of a chunk at the place, by the nearest sample, times the share
	static void addPaint(chunk_data const &chunk, glm::dvec2 const &place, double const share, std::vector<std::uint16_t> const *numbers, std::map<std::uint16_t, std::vector<float>> &paint, std::size_t const sample, std::size_t const samples) {
		if (share <= 0.0)
			return;
		auto const inside{(place - chunk.corner()) * (chunk.paint / chunk_size)};
		auto const x{std::clamp(static_cast<int>(std::lround(inside.x)), 0, chunk.paint)};
		auto const z{std::clamp(static_cast<int>(std::lround(inside.y)), 0, chunk.paint)};
		for (std::size_t slot = 0; slot < chunk.layer_count(); ++slot) {
			auto const weight{chunk.weight(slot, x, z)};
			auto const layer{numbers != nullptr ? numberIn(*numbers, chunk.layers[slot]) : chunk.layers[slot]};
			if (weight == 0 || layer == heightmap::no_layer)
				continue;
			auto &weights{paint[layer]};
			weights.resize(samples, 0.f);
			weights[sample] += static_cast<float>(weight * share);
		}
	}
	void composePaint(chunk_data &chunk) const {
		chunk.paint = heightmap::default_paint_samples;
		auto const side{static_cast<std::size_t>(chunk.paint) + 1};
		std::map<std::uint16_t, std::vector<float>> paint;
		for (std::size_t sample = 0; sample < side * side; ++sample) {
			auto const place{at(static_cast<int>(sample % side), static_cast<int>(sample / side), chunk.paint)};
			auto const [under, point]{underAt(place)};
			auto const added{addedAt(place, under)};
			if (under != nullptr)
				addPaint(*under, point, added, &m_palettes.layers, paint, sample, side * side);
			if (m_own != nullptr)
				addPaint(*m_own, place, 1.0 - added, nullptr, paint, sample, side * side);
		}
		// the materials which cover the most, as many as a chunk takes
		std::vector<std::pair<double, std::uint16_t>> order;
		for (auto const &[layer, weights] : paint)
			order.emplace_back(-std::accumulate(weights.begin(), weights.end(), 0.0), layer);
		std::ranges::sort(order);
		order.resize(std::min(order.size(), heightmap::max_chunk_layers));
		if (order.empty()) {
			chunk.paint = 0;
			chunk.layers.front() = 0;
			return;
		}
		chunk.weights.assign(order.size() * side * side, 0);
		for (std::size_t sample = 0; sample < side * side; ++sample)
			settleWeights(chunk, order, paint, sample, side * side);
		for (std::size_t slot = 0; slot < order.size(); ++slot)
			chunk.layers[slot] = order[slot].second;
		chunk.compact_layers();
	}
	// the weights of a sample add up to 255
	static void settleWeights(chunk_data &chunk, std::vector<std::pair<double, std::uint16_t>> const &order, std::map<std::uint16_t, std::vector<float>> const &paint, std::size_t const sample, std::size_t const samples) {
		auto sum{0.f};
		for (auto const &[cover, layer] : order)
			sum += paint.at(layer)[sample];
		auto left{255};
		for (std::size_t slot = 1; slot < order.size() && sum > 0.f; ++slot) {
			auto const weight{std::min(left, static_cast<int>(std::lround(paint.at(order[slot].second)[sample] * 255.f / sum)))};
			chunk.weights[slot * samples + sample] = static_cast<std::uint8_t>(weight);
			left -= weight;
		}
		chunk.weights[sample] = static_cast<std::uint8_t>(left);
	}
	void composeHoles(chunk_data &chunk) const {
		chunk.holes = heightmap::detail_samples(chunk.cells);
		auto const side{static_cast<std::size_t>(chunk.holes) + 1};
		chunk.hole_mask.reserve(side * side);
		for (std::size_t sample = 0; sample < side * side; ++sample) {
			auto const place{at(static_cast<int>(sample % side), static_cast<int>(sample / side), chunk.holes)};
			auto const [under, point]{underAt(place)};
			auto const share{shareAt(place)};
			auto const own{m_own != nullptr ? static_cast<double>(m_own->hole_value(place.x, place.y)) : 1.0};
			auto const added{under != nullptr ? static_cast<double>(under->hole_value(point.x, point.y)) : 1.0};
			auto hole{glm::mix(own, added, addedAt(place, under))};
			if (share.cut > 0.5 || (m_own == nullptr && under == nullptr))
				hole = 1.0;
			chunk.hole_mask.push_back(static_cast<std::uint8_t>(std::lround(std::clamp(hole, 0.0, 1.0) * 255.0)));
		}
		chunk.compact_holes();
	}
	static void addGrass(chunk_data const &chunk, glm::dvec2 const &place, double const share, std::vector<std::uint16_t> const *numbers, std::map<std::uint16_t, std::vector<float>> &grass, std::size_t const sample, std::size_t const samples) {
		if (share <= 0.0 || chunk.grass <= 0)
			return;
		auto const side{static_cast<std::size_t>(chunk.grass) + 1};
		auto const inside{(place - chunk.corner()) * (chunk.grass / chunk_size)};
		auto const x{static_cast<std::size_t>(std::clamp(static_cast<int>(std::lround(inside.x)), 0, chunk.grass))};
		auto const z{static_cast<std::size_t>(std::clamp(static_cast<int>(std::lround(inside.y)), 0, chunk.grass))};
		for (std::size_t slot = 0; slot < chunk.grass_count(); ++slot) {
			auto const density{chunk.grass_density[slot * side * side + z * side + x]};
			auto const kind{numbers != nullptr ? numberIn(*numbers, chunk.grass_kinds[slot]) : chunk.grass_kinds[slot]};
			if (density == 0 || kind == heightmap::no_layer)
				continue;
			auto &densities{grass[kind]};
			densities.resize(samples, 0.f);
			densities[sample] += static_cast<float>(density * share);
		}
	}
	void composeGrass(chunk_data &chunk) const {
		auto const cells{heightmap::detail_samples(chunk.cells)};
		auto const side{static_cast<std::size_t>(cells) + 1};
		std::map<std::uint16_t, std::vector<float>> grass;
		for (std::size_t sample = 0; sample < side * side; ++sample) {
			auto const place{at(static_cast<int>(sample % side), static_cast<int>(sample / side), cells)};
			auto const [under, point]{underAt(place)};
			auto const added{addedAt(place, under)};
			if (under != nullptr)
				addGrass(*under, point, added, &m_palettes.grass, grass, sample, side * side);
			if (m_own != nullptr)
				addGrass(*m_own, place, 1.0 - added, nullptr, grass, sample, side * side);
		}
		if (grass.empty())
			return;
		chunk.grass = cells;
		std::vector<std::pair<double, std::uint16_t>> order;
		for (auto const &[kind, densities] : grass)
			order.emplace_back(-std::accumulate(densities.begin(), densities.end(), 0.0), kind);
		std::ranges::sort(order);
		order.resize(std::min(order.size(), heightmap::max_chunk_grass));
		for (std::size_t slot = 0; slot < order.size(); ++slot) {
			chunk.grass_kinds[slot] = order[slot].second;
			for (auto const density : grass.at(order[slot].second))
				chunk.grass_density.push_back(static_cast<std::uint8_t>(std::clamp(density, 0.f, 255.f)));
		}
		chunk.compact_grass();
	}

	Ground const *m_base;
	Ground const *m_added;
	Placement m_placement;
	// from the terrain made into the added one
	Placement m_back;
	GroundRule const &m_rule;
	Palettes const &m_palettes;
	bool m_aligned{false};
	chunk_key m_key{0, 0};
	chunk_ptr m_own;
	std::map<chunk_key, chunk_ptr> m_under;
	std::array<Node, static_cast<std::size_t>((shareCells + 1) * (shareCells + 1))> m_net{};
};

// ---- the description

glm::dvec2 placedPoint(Placement const &placement, glm::dvec2 const &point) {
	auto const made{Placed(placement, {point.x, 0.0, point.y})};
	return {made.x, made.z};
}
void placePoints(Placement const &placement, std::vector<glm::dvec2> &points) {
	for (auto &point : points)
		point = placedPoint(placement, point);
}

// whether the thing of the outline is on land left to the other one: most of its points are
bool lost(std::vector<glm::dvec2> const &outline, bool const ofBase, GroundRule const &rule, Ground const *other) {
	auto const gone{std::ranges::count_if(outline, [ofBase, &rule, other](glm::dvec2 const &point) {
		if (other != nullptr && other->Chunks().contains(heightmap::chunk_at(point.x, point.y)))
			return (rule.added(point.x, point.y) > 0.5) == ofBase;
		return rule.cut(ofBase, point.x, point.y);
	})};
	return 2 * static_cast<std::size_t>(gone) > outline.size();
}

void placePatch(Placement const &placement, heightmap::surface_patch &patch) {
	auto const before{patch};
	placePoints(placement, patch.outline);
	patch.rotation += static_cast<float>(placement.turn);
	// what it was drawn with is in the coordinates it had
	patch.shape.clear();
	for (auto &height : patch.heights)
		height += static_cast<float>(placement.shift.y);
	if (placement.turn == 0.0) {
		patch.origin = placedPoint(placement, patch.origin);
		return;
	}
	if (before.follow || before.columns < 2 || before.rows < 2)
		return;
	// the grid of its heights is along the axes: made anew over the outline turned
	glm::dvec2 low;
	glm::dvec2 high;
	patch.bounds(low, high);
	patch.origin = low;
	patch.columns = static_cast<int>(std::ceil((high.x - low.x) / patch.spacing)) + 1;
	patch.rows = static_cast<int>(std::ceil((high.y - low.y) / patch.spacing)) + 1;
	patch.heights.clear();
	Placement const back{Placed({glm::dvec3{0.0}, -placement.turn}, -placement.shift), -placement.turn};
	auto const last{before.origin + glm::dvec2{before.columns - 1, before.rows - 1} * before.spacing};
	for (int row = 0; row < patch.rows; ++row) {
		for (int column = 0; column < patch.columns; ++column) {
			auto const point{glm::clamp(placedPoint(back, patch.origin + glm::dvec2{column, row} * patch.spacing), before.origin, last - glm::dvec2{1e-6})};
			double height{0.0};
			static_cast<void>(before.height(point.x, point.y, height));
			patch.heights.push_back(static_cast<float>(height + placement.shift.y));
		}
	}
}

// the description of the added terrain put into the one made; returns the numbers its palettes got
Palettes joinDescriptions(manifest &made, manifest const &added, Placement const &placement) {
	Palettes palettes;
	for (auto layer : added.layers) {
		layer.rotation += static_cast<float>(placement.turn);
		auto const found{std::ranges::find_if(made.layers, [&layer](heightmap::layer_def const &held) { return held.material == layer.material && held.size == layer.size && held.rotation == layer.rotation; })};
		palettes.layers.push_back(static_cast<std::uint16_t>(found - made.layers.begin()));
		if (found == made.layers.end())
			made.layers.push_back(layer);
	}
	for (auto const &grass : added.grass) {
		auto const found{std::ranges::find_if(made.grass, [&grass](heightmap::grass_def const &held) { return sameGrass(held, grass); })};
		palettes.grass.push_back(static_cast<std::uint16_t>(found - made.grass.begin()));
		if (found == made.grass.end())
			made.grass.push_back(grass);
	}
	for (auto water : added.water) {
		placePoints(placement, water.outline);
		water.move_to(water.level + placement.shift.y);
		if (water.material.empty())
			water.material = added.water_material;
		made.water.push_back(std::move(water));
	}
	for (auto patch : added.patches) {
		placePatch(placement, patch);
		if (patch.material.empty() && false == added.layers.empty())
			patch.material = added.layers.front().material;
		// the kind of the grass palette grown on it
		if (patch.grass >= 0)
			patch.grass = numberIn(palettes.grass, static_cast<std::uint16_t>(patch.grass)) == heightmap::no_layer ? -2 : static_cast<int>(palettes.grass[static_cast<std::size_t>(patch.grass)]);
		made.patches.push_back(std::move(patch));
	}
	for (auto modifier : added.modifiers) {
		for (auto &point : modifier.points) {
			point.position = placedPoint(placement, point.position);
			point.formation += placement.shift.y;
		}
		made.modifiers.push_back(std::move(modifier));
	}
	return palettes;
}

} // namespace

std::string Ground::Open(std::string const &folder) {
	std::string error;
	std::filesystem::path const root{FileOnDisk(folder)};
	if (false == heightmap::load_manifest(root / "terrain.yaml", m_manifest, &error))
		return std::format(R"(the terrain "{}" can't be read: {})", folder, error);
	std::error_code failure;
	for (std::filesystem::directory_iterator entry{root, failure}, end; false == static_cast<bool>(failure) && entry != end; entry.increment(failure)) {
		if (entry->path().extension() != ".tch")
			continue;
		heightmap::pack_file pack;
		if (false == pack.open(entry->path().string(), &error))
			return std::format(R"(the terrain "{}" can't be read: {})", folder, error);
		for (auto const &key : pack.chunks())
			m_chunks.insert_or_assign(key, m_packs.size());
		m_packs.push_back(std::move(pack));
	}
	return failure ? std::format(R"(the terrain "{}" can't be read: {})", folder, failure.message()) : std::string{};
}

chunk_ptr Ground::Chunk(chunk_key const &key) const {
	auto const place{m_chunks.find(key)};
	if (place == m_chunks.end())
		return nullptr;
	if (auto const found{m_read.find(key)}; found != m_read.end())
		return found->second;
	if (m_read.size() >= keptChunks)
		m_read.clear();
	chunk_ptr chunk{m_packs[place->second].read(key)};
	if (chunk != nullptr && false == chunk->valid())
		chunk = nullptr;
	return m_read.insert_or_assign(key, std::move(chunk)).first->second;
}

namespace {

// the chunks of the terrain made, by the packs they are written in: those of the base, and those the ones of the added terrain lie over
std::map<heightmap::pack_key, std::set<chunk_key>> packsMade(Ground const *base, Ground const *added, ChunkMaking const &making) {
	std::map<heightmap::pack_key, std::set<chunk_key>> packs;
	if (base != nullptr) {
		for (auto const &[key, pack] : base->Chunks())
			packs[heightmap::pack_of(key)].insert(key);
	}
	if (added != nullptr) {
		for (auto const &[key, pack] : added->Chunks()) {
			for (auto const &over : making.Over(key))
				packs[heightmap::pack_of(over)].insert(over);
		}
	}
	return packs;
}

} // namespace

std::string JoinGround(Ground const *base, Ground const *added, Placement const &placement, GroundRule const &rule, std::string const &folder) {
	manifest made{base != nullptr ? base->Description() : added->Description()};
	Palettes palettes;
	if (base == nullptr) {
		made.layers.clear();
		made.grass.clear();
		made.water.clear();
		made.patches.clear();
		made.modifiers.clear();
	}
	else {
		std::erase_if(made.water, [&rule](heightmap::water_body const &water) { return lost(water.outline, true, rule, nullptr); });
		std::erase_if(made.patches, [&rule](heightmap::surface_patch const &patch) { return lost(patch.outline, true, rule, nullptr); });
	}
	auto const [ownWater, ownPatches]{std::pair{made.water.size(), made.patches.size()}};
	if (added != nullptr)
		palettes = joinDescriptions(made, added->Description(), placement);
	// of the added one, those on the land of the base go
	auto const water{std::ranges::remove_if(made.water.begin() + static_cast<std::ptrdiff_t>(ownWater), made.water.end(), [&rule, base](heightmap::water_body const &body) { return lost(body.outline, false, rule, base); })};
	made.water.erase(water.begin(), water.end());
	auto const patches{std::ranges::remove_if(made.patches.begin() + static_cast<std::ptrdiff_t>(ownPatches), made.patches.end(), [&rule, base](heightmap::surface_patch const &patch) { return lost(patch.outline, false, rule, base); })};
	made.patches.erase(patches.begin(), patches.end());
	made.patches_file = made.patches.size() > heightmap::patches_inline ? "patches.txt" : "";

	std::filesystem::path const root{folder};
	std::error_code failure;
	std::filesystem::create_directories(root, failure);
	std::string error;
	if (failure || false == heightmap::save_manifest(root / "terrain.yaml", made, &error))
		return std::format(R"(the terrain "{}" can't be written: {})", folder, failure ? failure.message() : error);
	ChunkMaking making{base, added, placement, rule, palettes};
	for (auto const &[pack, keys] : packsMade(base, added, making)) {
		std::vector<chunk_ptr> chunks;
		for (auto const &key : keys) {
			if (auto chunk{making.Make(key)}; chunk != nullptr)
				chunks.push_back(std::move(chunk));
		}
		if (false == chunks.empty() && false == heightmap::write_pack(root / heightmap::pack_file_name(pack), pack, chunks, made.compress, &error))
			return std::format(R"(the terrain "{}" can't be written: {})", folder, error);
	}
	return {};
}

} // namespace scenery_merge
