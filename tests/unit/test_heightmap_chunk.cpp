// characterisation of a chunk of the heightmap terrain (heightmap::chunk_data) as it is now: how its heights are coded, the grids it
// can have and the change from one to another, the paint, the holes and the grass, and the indices and the vertices of its mesh.
// the expected values are worked out by hand from the rules the header gives, the noise by a separate program

#include "stdafx.h"
#include "doctest.h"

#include "scene/heightmapterrain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace {

using heightmap::chunk_data;
using heightmap::no_layer;
using Bytes = std::vector<std::uint8_t>;

Bytes encoded(std::vector<float> const &Heights) {
	Bytes data;
	heightmap::encode_heights(Heights, data);
	return data;
}

// the point of the grid of a chunk
float &point(chunk_data &Chunk, int const Ix, int const Iz) {
	return Chunk.heights[static_cast<std::size_t>(Iz) * Chunk.side() + Ix];
}

// the samples of one layer of the paint, or of one kind of the grass, all of the same value
void append(Bytes &Samples, int const Side, std::uint8_t const Value) {
	Samples.insert(Samples.end(), static_cast<std::size_t>(Side) * Side, Value);
}

// a chunk of 5 m with every sample of the holes from (X0, Z0) to (X1, Z1), these included, cut
std::shared_ptr<chunk_data> holed(int const X0, int const Z0, int const X1, int const Z1, std::uint8_t const Value = 255) {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	chunk->ensure_holes();
	for (int z = Z0; z <= Z1; ++z)
		for (int x = X0; x <= X1; ++x)
			chunk->hole_mask[static_cast<std::size_t>(z) * (chunk->holes + 1) + x] = Value;
	return chunk;
}

} // namespace

TEST_CASE("terrain heights: kept as steps of 5 mm over the lowest, each less the one before") {
	CHECK(encoded({}).empty());
	// the lowest is a step under 0; 7.4 mm is rounded to a step
	CHECK(encoded({0.f, 0.005f, 0.0074f, -0.005f}) == Bytes{0, 0xff, 0xff, 0xff, 0xff, 1, 0, 1, 0, 0, 0, 0xfe, 0xff});

	std::vector<float> read;
	REQUIRE(heightmap::decode_heights(encoded({0.f, 0.005f, 0.0074f, -0.005f}), 4, read));
	CHECK(read == std::vector<float>{0.f, 0.005f, 0.005f, -0.005f});
}

TEST_CASE("terrain heights: what is there already in the data stays before them") {
	Bytes data{7, 8};
	heightmap::encode_heights({0.f}, data);
	CHECK(data == Bytes{7, 8, 0, 0, 0, 0, 0, 0, 0});
}

TEST_CASE("terrain heights: more than 65535 steps apart are kept as the numbers they are") {
	// a byte of the encoding, 4 of the lowest and 2 a height, or the byte and 4 a height
	CHECK(encoded({0.f, 327.675f}).size() == 9);
	CHECK(encoded({0.f, 327.675f})[0] == 0);
	CHECK(encoded({0.f, 327.68f}) == Bytes{1, 0, 0, 0, 0, 0x0a, 0xd7, 0xa3, 0x43});

	std::vector<float> const heights{-1200.123f, 0.0012f, 4000.4567f};
	std::vector<float> read;
	REQUIRE(heightmap::decode_heights(encoded(heights), heights.size(), read));
	CHECK(read == heights);
}

TEST_CASE("terrain heights: data of another length or of an unknown encoding isn't read") {
	std::vector<float> read;
	CHECK_FALSE(heightmap::decode_heights({}, 0, read));
	CHECK_FALSE(heightmap::decode_heights({2, 0, 0, 0, 0}, 0, read));
	CHECK_FALSE(heightmap::decode_heights({0, 0, 0, 0}, 0, read)); // the lowest cut short
	CHECK(heightmap::decode_heights({0, 0, 0, 0, 0}, 0, read));
	for (auto const &whole : {encoded({1.f, 2.f, 3.f}), encoded({0.f, 1000.f, 3.f})})
	{
		CHECK(heightmap::decode_heights(whole, 3, read));
		CHECK_FALSE(heightmap::decode_heights(whole, 2, read));
		CHECK_FALSE(heightmap::decode_heights(whole, 4, read));
		CHECK_FALSE(heightmap::decode_heights(Bytes(whole.begin(), whole.end() - 1), 3, read));
	}
}

TEST_CASE("terrain grid: the spacing nearest to the one asked for, the finer of two as near") {
	CHECK(heightmap::valid_spacing(0.5f) == 0.5f);
	CHECK(heightmap::valid_spacing(0.75f) == 0.5f);
	CHECK(heightmap::valid_spacing(1.5f) == 1.f);
	CHECK(heightmap::valid_spacing(1.6f) == 2.f);
	CHECK(heightmap::valid_spacing(3.5f) == 2.f);
	CHECK(heightmap::valid_spacing(3.6f) == 5.f);
	CHECK(heightmap::valid_spacing(1000.f) == 5.f);
	CHECK(heightmap::valid_spacing(-1.f) == 0.5f);
	CHECK(heightmap::valid_spacing(std::numeric_limits<float>::quiet_NaN()) == heightmap::default_spacing);

	CHECK(heightmap::cells_for(0.5f) == 500);
	CHECK(heightmap::cells_for(1.f) == 250);
	CHECK(heightmap::cells_for(2.f) == 125);
	CHECK(heightmap::cells_for(5.f) == 50);

	CHECK(heightmap::detail_samples(50) == 250);
	CHECK(heightmap::detail_samples(500) == 500);
}

TEST_CASE("terrain grid: the chunk and the pack of a place, on both sides of the zero") {
	CHECK(heightmap::chunk_at(0.0, 249.99) == heightmap::chunk_key{0, 0});
	CHECK(heightmap::chunk_at(250.0, -0.01) == heightmap::chunk_key{1, -1});
	CHECK(heightmap::chunk_corner({-2, 3}) == glm::dvec2{-500.0, 750.0});
	CHECK(heightmap::pack_of({15, 16}) == heightmap::pack_key{0, 1});
	CHECK(heightmap::pack_of({-1, -16}) == heightmap::pack_key{-1, -1});
	CHECK(heightmap::pack_of({-17, 0}) == heightmap::pack_key{-2, 0});
	CHECK(heightmap::pack_corner({-1, 2}) == glm::dvec2{-4000.0, 8000.0});
	CHECK(heightmap::pack_file_name({-1, 2}) == "-1_2.tch");
}

TEST_CASE("terrain noise: the same at the same place, another one for each channel") {
	CHECK(heightmap::natural_noise(0.0, 0.0, 15.0, 1) == doctest::Approx(0.11212462771426324).epsilon(1e-9));
	CHECK(heightmap::natural_noise(12.5, -7.25, 15.0, 1) == doctest::Approx(-0.11282735740682645).epsilon(1e-9));
	CHECK(heightmap::natural_noise(12.5, -7.25, 15.0, 2) == doctest::Approx(-0.10530264701156221).epsilon(1e-9));
	CHECK(heightmap::natural_noise(12.5, -7.25, 3.0, 3) == doctest::Approx(-0.42127721666688644).epsilon(1e-9));
	CHECK(heightmap::natural_noise(-1234.5, 6789.25, 10.5, 2) == doctest::Approx(-0.2662560774605648).epsilon(1e-9));
	// waves shorter than half a metre aren't made
	CHECK(heightmap::natural_noise(12.5, -7.25, 0.1, 1) == heightmap::natural_noise(12.5, -7.25, 0.5, 1));
}

TEST_CASE("terrain chunk: a flat one is covered with the first material alone") {
	auto const chunk{chunk_data::make_flat({-1, 2}, 1.9f, 12.5f)};
	CHECK(chunk->valid());
	CHECK(chunk->cells == 125);
	CHECK(chunk->spacing() == 2.0);
	CHECK(chunk->heights.size() == 126u * 126u);
	CHECK(std::ranges::all_of(chunk->heights, [](float const Height) { return Height == 12.5f; }));
	CHECK(chunk->layer_count() == 1);
	CHECK(chunk->layers[0] == 0);
	CHECK(chunk->paint == 0);
	CHECK(chunk->weight(0, 5, 5) == 255);
	CHECK(chunk->weight(1, 5, 5) == 0);
	CHECK_FALSE(chunk->has_holes());
	CHECK(chunk->grass_count() == 0);
	CHECK(chunk->contains(-250.0, 750.0));
	CHECK(chunk->contains(0.0, 500.0));
	CHECK_FALSE(chunk->contains(0.01, 500.0));
	CHECK_FALSE(chunk_data{}.valid());
}

TEST_CASE("terrain chunk: a height between the points, on the triangles the ground is drawn with") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	point(*chunk, 0, 0) = 8.f;
	point(*chunk, 1, 1) = 4.f;
	// the diagonal of the cell goes from (0, 5) to (5, 0), both at 0
	CHECK(chunk->height_at(2.5, 2.5) == 0.0);
	CHECK(chunk->height_at(1.25, 1.25) == 4.0);
	CHECK(chunk->height_at(3.75, 3.75) == 2.0);
	CHECK(chunk->height_at(5.0, 5.0) == 4.0);
	// outside of the chunk the height of its edge
	CHECK(chunk->height_at(-100.0, -100.0) == 8.0);
	CHECK(chunk->height_at(-100.0, 2.5) == 4.0);
	CHECK(chunk->height_at(1000.0, 1000.0) == 0.0);
	// heights which aren't those of the grid give none
	CHECK(chunk->height_in({1.f, 2.f, 3.f}, 1.0, 1.0) == 0.0);
	CHECK(chunk_data{}.height_at(1.0, 1.0) == 0.0);
}

TEST_CASE("terrain chunk: a coarser grid takes the ground around its points, its edges the points themselves") {
	auto chunk{chunk_data::make_flat({0, 0}, 1.f, 0.f)};
	point(*chunk, 20, 20) = 16.f; // at a point of the new grid
	point(*chunk, 41, 40) = 16.f; // between two of them
	point(*chunk, 0, 60) = 16.f; // at a point of the edge
	point(*chunk, 0, 81) = 16.f; // between two of them
	auto const coarse{chunk->resampled(2.f)};
	REQUIRE(coarse->cells == 125);
	REQUIRE(coarse->valid());
	CHECK(coarse->height(10, 10) == 4.f);
	CHECK(coarse->height(9, 10) == 0.f);
	CHECK(coarse->height(20, 20) == 2.f);
	CHECK(coarse->height(21, 20) == 2.f);
	CHECK(coarse->height(0, 30) == 16.f);
	CHECK(coarse->height(1, 30) == 0.f);
	CHECK(std::accumulate(coarse->heights.begin(), coarse->heights.end(), 0.0) == 4.0 + 2.0 + 2.0 + 16.0);
	// the chunk itself stays
	CHECK(chunk->cells == 250);
}

TEST_CASE("terrain chunk: a finer grid lies on the ground of the old one") {
	auto chunk{chunk_data::make_flat({0, 0}, 2.f, 0.f)};
	point(*chunk, 10, 10) = 16.f;
	auto const fine{chunk->resampled(1.f)};
	REQUIRE(fine->cells == 250);
	CHECK(fine->height(20, 20) == 16.f);
	CHECK(fine->height(19, 20) == 8.f);
	CHECK(fine->height(20, 21) == 8.f);
	// across the diagonals the ground is folded along, and along them
	CHECK(fine->height(19, 19) == 0.f);
	CHECK(fine->height(21, 21) == 0.f);
	CHECK(fine->height(21, 19) == 8.f);
	CHECK(fine->height(19, 21) == 8.f);
}

TEST_CASE("terrain chunk: the heights before the modifiers and the touch-ups go to the new grid too") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 3.f)};
	chunk->base.assign(chunk->heights.size(), 2.f);
	chunk->adjust.assign(chunk->heights.size(), 1.f);
	auto const fine{chunk->resampled(2.f)};
	CHECK(fine->base == std::vector<float>(126u * 126u, 2.f));
	CHECK(fine->adjust == std::vector<float>(126u * 126u, 1.f));
	auto const same{chunk->resampled(5.f)};
	CHECK(same->base == chunk->base);
	CHECK(same->heights == chunk->heights);
}

TEST_CASE("terrain paint: given the samples of a chunk without them, its first material the only one painted") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	chunk->layers[0] = no_layer;
	chunk->ensure_paint(2);
	CHECK(chunk->layers[0] == 0);
	CHECK(chunk->paint == 2);
	CHECK(chunk->weights == Bytes(9, 255));
	// a chunk with samples keeps them
	chunk->weights[4] = 100;
	chunk->ensure_paint(10);
	CHECK(chunk->paint == 2);
	CHECK(chunk->weights[4] == 100);

	auto two{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	two->layers[1] = 6;
	two->ensure_paint(0);
	CHECK(two->paint == 1);
	CHECK(two->weights == Bytes{255, 255, 255, 255, 0, 0, 0, 0});
	CHECK(two->weight(0, 1, 1) == 255);
	CHECK(two->weight(1, 1, 1) == 0);
	CHECK(two->weight(5, 0, 0) == 0); // a slot without samples
}

TEST_CASE("terrain paint: the slot of a material, and the one covering the most") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	chunk->layers = {4, 9, 2, no_layer, no_layer, no_layer, no_layer, no_layer};
	CHECK(chunk->layer_count() == 3);
	CHECK(chunk->slot_of(9) == 1);
	CHECK(chunk->slot_of(5) == -1);
	CHECK(chunk->slot_of(no_layer) == 3); // the first free one
	CHECK(chunk->dominant_slot() == 0); // no paint
	chunk->paint = 1;
	append(chunk->weights, 2, 50);
	append(chunk->weights, 2, 105);
	append(chunk->weights, 2, 100);
	CHECK(chunk->dominant_slot() == 1);
	std::fill_n(chunk->weights.begin() + 8, 4, std::uint8_t{105});
	CHECK(chunk->dominant_slot() == 1); // the first of two covering as much
}

TEST_CASE("terrain paint: the materials left without paint go") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	chunk->layers = {4, 9, 2, no_layer, no_layer, no_layer, no_layer, no_layer};
	chunk->paint = 1;
	append(chunk->weights, 2, 200);
	append(chunk->weights, 2, 0);
	append(chunk->weights, 2, 55);

	SUBCASE("the others take their slots") {
		chunk->compact_layers();
		CHECK(chunk->paint == 1);
		CHECK(chunk->layers == std::array<std::uint16_t, 8>{4, 2, no_layer, no_layer, no_layer, no_layer, no_layer, no_layer});
		CHECK(chunk->weights == Bytes{200, 200, 200, 200, 55, 55, 55, 55});
	}
	SUBCASE("a single one left needs no samples") {
		std::fill_n(chunk->weights.begin(), 4, std::uint8_t{0});
		chunk->compact_layers();
		CHECK(chunk->paint == 0);
		CHECK(chunk->layers[0] == 2);
		CHECK(chunk->layer_count() == 1);
		CHECK(chunk->weights.empty());
	}
	SUBCASE("with nothing painted at all the first one stays") {
		std::ranges::fill(chunk->weights, std::uint8_t{0});
		chunk->compact_layers();
		CHECK(chunk->paint == 0);
		CHECK(chunk->layers[0] == 4);
		CHECK(chunk->layer_count() == 1);
	}
}

TEST_CASE("terrain paint: another number of samples, every one of them of 255 in all") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	chunk->layers[1] = 1;
	chunk->paint = 1;
	// the first material along x = 0, the second along the other side
	chunk->weights = {255, 0, 255, 0, 0, 255, 0, 255};
	auto const more{chunk->resampled(5.f, 2)};
	CHECK(more->paint == 2);
	// halfway each has 127.5, rounded down, and what is missing goes to the first of the heaviest
	CHECK(more->weights == Bytes{255, 128, 0, 255, 128, 0, 255, 128, 0, 0, 127, 255, 0, 127, 255, 0, 127, 255});
	CHECK(more->heights == chunk->heights);

	// nothing painted: the first material
	std::ranges::fill(chunk->weights, std::uint8_t{0});
	CHECK(chunk->resampled(5.f, 2)->weights == Bytes{255, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0, 0, 0, 0});

	// a chunk without samples gets none
	chunk->paint = 0;
	chunk->weights.clear();
	CHECK(chunk->resampled(5.f, 2)->paint == 0);
}

TEST_CASE("terrain holes: the ground is cut where the value between the samples is over the half") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	CHECK(chunk->hole_value(125.0, 125.0) == 0.f);
	chunk->holes = 2;
	chunk->hole_mask = {0, 0, 0, 255, 255, 0, 0, 0, 0};
	CHECK(chunk->hole_value(125.0, 125.0) == 1.f);
	CHECK(chunk->hole_value(187.5, 125.0) == 0.5f);
	CHECK(chunk->hole_value(187.5, 62.5) == 0.25f);
	CHECK_FALSE(chunk->hole_at(187.5, 125.0));
	CHECK(chunk->hole_at(187.0, 125.0));
	CHECK(chunk->hole_value(-1000.0, 125.0) == 1.f); // as at the edge
	// a mask of another size is none
	chunk->hole_mask.pop_back();
	CHECK_FALSE(chunk->has_holes());
	CHECK(chunk->hole_value(125.0, 125.0) == 0.f);
}

TEST_CASE("terrain holes: a cell is cut when every sample of it is") {
	// 5 samples a cell of 5 m: the cell (2, 3) has those from (10, 15) to (15, 20)
	auto const chunk{holed(10, 15, 15, 20, 128)};
	CHECK(chunk->holes == 250);
	CHECK(chunk->cut_cells(2, 3, 3, 4));
	CHECK_FALSE(chunk->cut_cells(1, 3, 3, 4));
	CHECK_FALSE(chunk->cut_cells(2, 3, 3, 5));
	chunk->hole_mask[20 * 251 + 15] = 127;
	CHECK_FALSE(chunk->cut_cells(2, 3, 3, 4));
	CHECK_FALSE(chunk_data::make_flat({0, 0}, 5.f, 0.f)->cut_cells(0, 0, 1, 1));
}

TEST_CASE("terrain holes: the samples of them come and go") {
	auto chunk{chunk_data::make_flat({0, 0}, 0.5f, 0.f)};
	chunk->ensure_holes();
	CHECK(chunk->holes == 500);
	CHECK(chunk->hole_mask == Bytes(501u * 501u, 0));
	chunk->hole_mask[7] = 1;
	chunk->ensure_holes();
	chunk->compact_holes();
	CHECK(chunk->has_holes()); // kept for a single sample
	CHECK(chunk->hole_mask[7] == 1);
	chunk->hole_mask[7] = 0;
	chunk->compact_holes();
	CHECK(chunk->holes == 0);
	CHECK(chunk->hole_mask.empty());
}

TEST_CASE("terrain grass: the kinds left without any go, and the samples with the last of them") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	CHECK(chunk->grass_slot_of(no_layer) == -1);
	chunk->ensure_grass();
	CHECK(chunk->grass == 250);
	CHECK(chunk->grass_count() == 0);
	CHECK(chunk->grass_density.empty());

	chunk->grass = 1;
	chunk->grass_kinds = {3, 1, 5, no_layer};
	append(chunk->grass_density, 2, 0);
	append(chunk->grass_density, 2, 40);
	append(chunk->grass_density, 1, 90); // cut short: this kind has no samples of its own
	CHECK(chunk->grass_count() == 3);
	CHECK(chunk->grass_slot_of(5) == 2);
	CHECK(chunk->grass_slot_of(7) == -1);
	chunk->ensure_grass();
	CHECK(chunk->grass == 1);
	chunk->compact_grass();
	CHECK(chunk->grass == 1);
	CHECK(chunk->grass_kinds == std::array<std::uint16_t, 4>{1, no_layer, no_layer, no_layer});
	CHECK(chunk->grass_density == Bytes{40, 40, 40, 40});
	std::ranges::fill(chunk->grass_density, std::uint8_t{0});
	chunk->compact_grass();
	CHECK(chunk->grass == 0);
	CHECK(chunk->grass_kinds[0] == no_layer);
	CHECK(chunk->grass_density.empty());
}

TEST_CASE("terrain mesh: the strides of the grids, the longest leaving at least 2 cells to a side") {
	CHECK(heightmap::max_stride(3) == 1);
	CHECK(heightmap::max_stride(4) == 2);
	CHECK(heightmap::max_stride(50) == 16);
	CHECK(heightmap::max_stride(125) == 32);
	CHECK(heightmap::max_stride(250) == 64);
	CHECK(heightmap::max_stride(500) == 128);
	// the points of the grid and of the 4 skirts, the last cell shorter where the stride doesn't divide the side
	CHECK(heightmap::mesh_vertex_count(50, 1) == 51u * 51u + 4u * 51u);
	CHECK(heightmap::mesh_vertex_count(50, 16) == 5u * 5u + 4u * 5u);
	CHECK(heightmap::mesh_vertex_count(5, 2) == 4u * 4u + 4u * 4u);
}

TEST_CASE("terrain mesh: the triangles of the cells, then of the skirts of the four sides") {
	gfx::index_array indices{1, 2, 3};
	heightmap::build_indices(2, 2, indices);
	CHECK(indices == gfx::index_array{
	                     0, 2, 1, 3, 1, 2, // the cell
	                     0, 1, 4, 1, 5, 4, // low z
	                     6, 3, 2, 6, 7, 3, // high z
	                     8, 2, 0, 8, 9, 2, // low x
	                     1, 3, 10, 3, 11, 10, // high x
	                 });

	heightmap::build_indices(5, 2, indices);
	CHECK(indices.size() == 3u * 3u * 6u + 3u * 24u);
	CHECK(std::ranges::max(indices) + 1 == heightmap::mesh_vertex_count(5, 2));
}

TEST_CASE("terrain mesh: the cells cut out and the skirts by them are made of empty triangles") {
	auto const chunk{holed(0, 0, 5, 5)}; // the cell of the corner
	gfx::index_array whole;
	heightmap::build_indices(50, 1, whole);
	auto cut{whole};
	heightmap::cut_indices(*chunk, 1, cut);
	REQUIRE(cut.size() == whole.size());

	auto expected{whole};
	std::size_t const grid{50u * 50u * 6u};
	std::fill_n(expected.begin(), 6, 0u);
	std::fill_n(expected.begin() + grid, 6, 0u); // the skirt of low z starts at the corner
	std::fill_n(expected.begin() + grid + 100u * 6u, 6, 51u * 51u + 2u * 51u); // that of low x at the first point of the skirt
	CHECK(cut == expected);

	// with a stride of 2 the cell is but a quarter cut, and stays
	gfx::index_array coarse;
	heightmap::build_indices(50, 2, coarse);
	auto const before{coarse};
	heightmap::cut_indices(*chunk, 2, coarse);
	CHECK(coarse == before);
	// indices of another grid are left alone, and so are those of a chunk without holes
	heightmap::cut_indices(*chunk, 1, coarse);
	CHECK(coarse == before);
	auto same{whole};
	heightmap::cut_indices(*chunk_data::make_flat({0, 0}, 5.f, 0.f), 1, same);
	CHECK(same == whole);
}

TEST_CASE("terrain mesh: the vertices of a slope") {
	// 1 in 10 up along x, in the second chunk of the pack along x and the last before the zero along z
	auto chunk{chunk_data::make_flat({1, -1}, 5.f, 0.f)};
	for (int z = 0; z <= 50; ++z)
		for (int x = 0; x <= 50; ++x)
			point(*chunk, x, z) = 0.5f * static_cast<float>(x);
	heightmap::mesh mesh;
	heightmap::build_mesh(*chunk, 1, {250.0, 10.0, -250.0}, {}, mesh);

	REQUIRE(mesh.vertices.size() == heightmap::mesh_vertex_count(50, 1));
	CHECK_FALSE(mesh.cut);
	auto const &inside{mesh.vertices[51u * 3u + 2u]};
	CHECK(inside.position == glm::vec3{10.f, -9.f, 15.f});
	// metres from the corner of the pack, (0, -4000); v runs along -z
	CHECK(inside.texture == glm::vec2{260.f, -3765.f});
	auto const normal{glm::normalize(glm::vec3{-0.1f, 1.f, 0.f})};
	CHECK(glm::length(inside.normal - normal) < 1e-6f);
	CHECK(glm::length(glm::vec3{inside.tangent} - glm::normalize(glm::vec3{1.f, 0.1f, 0.f})) < 1e-6f);
	CHECK(inside.tangent.w == 1.f);
	// at the edge with no neighbour known the slope is taken from the half inside, over the whole width
	CHECK(glm::length(mesh.vertices[51u * 3u].normal - glm::normalize(glm::vec3{-0.05f, 1.f, 0.f})) < 1e-6f);

	// the skirt: 0.5 m, and 5 cm a metre of the spacing; the edges are straight
	auto const &skirt{mesh.vertices[51u * 51u + 2u]};
	CHECK(skirt.position.x == 10.f);
	CHECK(skirt.position.y == doctest::Approx(-9.75f));
	CHECK(skirt.position.z == 0.f);
	CHECK(mesh.low.x == 250.0);
	CHECK(mesh.low.y == doctest::Approx(-0.75));
	CHECK(mesh.low.z == -250.0);
	CHECK(mesh.high == glm::dvec3{500.0, 25.0, 0.0});
	CHECK(mesh.centre == glm::dvec3{375.0, 12.5, -125.0});
	CHECK(mesh.radius == doctest::Approx(std::sqrt(125.0 * 125.0 * 2.0 + 12.5 * 12.5) + 0.75));

	// a neighbour going on with the slope
	heightmap::build_mesh(*chunk, 1, {250.0, 10.0, -250.0}, [](double const X, double, double &Height) {
		Height = (X - 250.0) * 0.1;
		return true;
	}, mesh);
	CHECK(glm::length(mesh.vertices[51u * 3u].normal - normal) < 1e-6f);
	CHECK(mesh.vertices.size() == heightmap::mesh_vertex_count(50, 1));
}

TEST_CASE("terrain mesh: a bump of the edge makes the skirts deeper, a stride over the longest is the longest") {
	auto chunk{chunk_data::make_flat({0, 0}, 5.f, 0.f)};
	point(*chunk, 1, 0) = 2.f; // over the chord of the edge of a neighbour drawn 4 times coarser
	heightmap::mesh mesh;
	heightmap::build_mesh(*chunk, 1, {}, {}, mesh);
	CHECK(mesh.low.y == doctest::Approx(-(0.5 + 2.0 * 2.0 + 0.05 * 5.0)));
	CHECK(mesh.vertices[51u * 51u].position.y == doctest::Approx(-4.75f));

	heightmap::build_mesh(*chunk, 1000, {}, {}, mesh);
	CHECK(mesh.vertices.size() == heightmap::mesh_vertex_count(50, 16));
	CHECK(mesh.vertices[4].position == glm::vec3{250.f, 0.f, 0.f}); // the last cell is shorter
	CHECK(mesh.vertices[3].position == glm::vec3{240.f, 0.f, 0.f});
}

TEST_CASE("terrain surface: the height kept on its own grid") {
	heightmap::surface_patch patch;
	double height{-1.0};
	CHECK_FALSE(patch.height(0.0, 0.0, height));
	patch.origin = {100.0, 200.0};
	patch.spacing = 2.0;
	patch.columns = 3;
	patch.rows = 2;
	patch.lift = 0.5f;
	patch.heights = {0.f, 4.f, 8.f, 2.f, 6.f, 10.f};
	CHECK(patch.height(100.0, 200.0, height));
	CHECK(height == 0.5);
	CHECK(patch.height(101.0, 201.0, height));
	CHECK(height == 3.5);
	CHECK(patch.height(104.0, 202.0, height));
	CHECK(height == 10.5);
	height = -1.0;
	CHECK_FALSE(patch.height(104.1, 202.0, height));
	CHECK_FALSE(patch.height(100.0, 199.9, height));
	CHECK(height == -1.0);
	patch.heights.pop_back();
	CHECK_FALSE(patch.height(100.0, 200.0, height));

	patch.outline = {{3.0, 9.0}, {-2.0, 4.0}, {5.0, 6.0}};
	glm::dvec2 low;
	glm::dvec2 high;
	patch.bounds(low, high);
	CHECK(low == glm::dvec2{-2.0, 4.0});
	CHECK(high == glm::dvec2{5.0, 9.0});
}
