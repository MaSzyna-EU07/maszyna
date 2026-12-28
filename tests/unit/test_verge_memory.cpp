#include "stdafx.h"

#include "doctest.h"

#include "editor/editorVergeMemory.hpp"
#include "editor/editorVergeStore.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <string>
#include <utility>
#include <vector>

// what a green strip made of the ground told from what was changed by hand since (editor/editorVergeMemory.cpp), and the files the
// strips are kept in (editor/editorVergeStore.cpp)

namespace
{

int constexpr samples{10};
std::size_t constexpr count{static_cast<std::size_t>(samples + 1) * (samples + 1)};

bool nowhere(glm::dvec2 const &)
{
	return false;
}

// a chunk of the texture 0 alone, with grass of the kind 0 at a half
heightmap::chunk_data ground()
{
	auto chunk{*heightmap::chunk_data::make_flat({0, 0}, 25.0f, 0.0f)};
	chunk.layers[0] = 0;
	chunk.ensure_paint(samples);
	chunk.grass = samples;
	chunk.grass_kinds[0] = 0;
	chunk.grass_density.assign(count, 100);
	return chunk;
}

// the texture painted over the samples fully, whichever slots the chunk has
void paint(heightmap::chunk_data &chunk, std::vector<std::size_t> const &at, std::uint16_t const texture)
{
	chunk.ensure_paint(samples);
	if (chunk.slot_of(texture) < 0)
	{
		chunk.layers[chunk.layer_count()] = texture;
		chunk.weights.resize(chunk.weights.size() + count, 0);
	}
	for (auto const sample : at)
		for (std::size_t slot = 0; slot < chunk.layer_count(); ++slot)
			chunk.weights[slot * count + sample] = chunk.layers[slot] == texture ? 255 : 0;
}

std::uint16_t textureAt(heightmap::chunk_data const &chunk, std::size_t const sample)
{
	auto const sheet{verge::PaintOf(chunk)};
	auto const found{std::ranges::find_if(sheet.of, [sample](auto const &entry) { return entry.second[sample] == 255; })};
	return found != sheet.of.end() ? found->first : heightmap::no_layer;
}

struct Laid
{
	heightmap::chunk_data chunk;
	verge::ChunkMemory memory;
};

// the strip of the texture 1 with its grass cut, over the samples
Laid lay(heightmap::chunk_data const &on, verge::ChunkMemory const &old, std::vector<std::size_t> const &at, bool const keep = true)
{
	auto const start{verge::TakeBack(on, old, nowhere, keep)};
	auto chunk{*start.data};
	std::vector<std::size_t> own;
	std::ranges::copy_if(at, std::back_inserter(own), [&start](std::size_t const sample) { return false == start.paint.At(sample); });
	paint(chunk, own, 1);
	for (auto const sample : at)
		if (chunk.grass > 0 && false == start.grass.At(sample))
			chunk.grass_density[sample] = 0;
	auto memory{verge::Remembered(start, chunk, old, nowhere)};
	return {std::move(chunk), std::move(memory)};
}

// so many textures, from 2 on
std::vector<std::uint16_t> texturesByHand(std::size_t const many)
{
	std::vector<std::uint16_t> textures(many);
	std::iota(textures.begin(), textures.end(), std::uint16_t{2});
	return textures;
}

bool sameGround(heightmap::chunk_data const &one, heightmap::chunk_data const &other)
{
	return verge::PaintOf(one) == verge::PaintOf(other) && verge::GrassOf(one) == verge::GrassOf(other);
}

VergeStrip someStrip()
{
	VergeCover cover;
	cover.shape.width = 4.5;
	cover.shape.density = 2.5;
	cover.material = "grass: \"odd\" # name";
	cover.grass = VergeCover::Grass::grown;
	cover.grassKind = "meadow";
	cover.models = {.source = 2, .set = 7, .group = "Krzaki", .scaleLeast = 0.5f, .scaleMost = 1.5f};
	VergeStrip strip{.id = "verge1", .label = "km 1,2"};
	strip.at = {5.5, -6.25};
	strip.from = {123456.789, -654321.125};
	strip.to = {1.0, 2.0};
	strip.sides = {true, false};
	strip.seed = 4000000000U;
	strip.covers = {cover, VergeCover{}};
	strip.room.signals = false;
	strip.plants = {"fill3", ""};
	return strip;
}

} // namespace

TEST_CASE("verge memory: a strip taken back leaves the ground as it was")
{
	auto const before{ground()};
	auto const laid{lay(before, {}, {5, 6, 7})};
	CHECK(textureAt(laid.chunk, 6) == 1);
	CHECK(laid.memory.paint.made.of.contains(1));
	auto const back{verge::TakeBack(laid.chunk, laid.memory, nowhere, true)};
	CHECK(sameGround(*back.data, before));
	CHECK(back.paint.Count() == 0);
	CHECK(back.grass.Count() == 0);
}

TEST_CASE("verge memory: laid again elsewhere, the strip leaves nothing behind")
{
	auto const before{ground()};
	auto const first{lay(before, {}, {5, 6, 7})};
	auto const second{lay(first.chunk, first.memory, {7, 8})};
	CHECK(sameGround(second.chunk, lay(before, {}, {7, 8}).chunk));
	CHECK(second.memory == lay(before, {}, {7, 8}).memory);
}

TEST_CASE("verge memory: the ground painted by hand stays, however many times the strip is laid again")
{
	auto laid{lay(ground(), {}, {5, 6, 7})};
	paint(laid.chunk, {6}, 2);
	for (int time = 0; time < 3; ++time)
	{
		laid = lay(laid.chunk, laid.memory, {5, 6, 7});
		CHECK(textureAt(laid.chunk, 5) == 1);
		CHECK(textureAt(laid.chunk, 6) == 2);
	}
	auto const kept{verge::TakeBack(laid.chunk, laid.memory, nowhere, true)};
	CHECK(kept.paint.Count() == 1);
	CHECK(kept.paint.ByHand() == 1);
	CHECK(kept.paint.At(6));
	CHECK(textureAt(*kept.data, 5) == 0);
	CHECK(textureAt(*kept.data, 6) == 2);
	SUBCASE("unless it's asked to go")
	{
		auto const all{verge::TakeBack(laid.chunk, laid.memory, nowhere, false)};
		CHECK(sameGround(*all.data, ground()));
	}
	SUBCASE("a field laid there since isn't touched, and isn't told as kept")
	{
		auto const field = [](glm::dvec2 const &) { return true; };
		auto const over{verge::TakeBack(laid.chunk, laid.memory, field, false)};
		CHECK(textureAt(*over.data, 6) == 2);
		CHECK(over.paint.At(6));
		CHECK(over.paint.ByHand() == 0);
		auto const memory{verge::Remembered(over, *over.data, laid.memory, field)};
		CHECK(memory.Empty());
	}
}

TEST_CASE("verge memory: a place painted back by hand is still told as such when nothing else is left on the chunk")
{
	auto laid{lay(ground(), {}, {5, 6, 7})};
	paint(laid.chunk, {6}, 0);
	auto const again{lay(laid.chunk, laid.memory, {5, 6, 7})};
	CHECK(textureAt(again.chunk, 5) == 1);
	CHECK(textureAt(again.chunk, 6) == 0);
	auto const back{verge::TakeBack(again.chunk, again.memory, nowhere, true)};
	CHECK(back.paint.At(6));
	CHECK(back.paint.Count() == 1);
}

TEST_CASE("verge memory: grass grown by hand where the strip cut it stays")
{
	auto laid{lay(ground(), {}, {5, 6})};
	laid.chunk.grass_density[5] = 200;
	auto const again{lay(laid.chunk, laid.memory, {5, 6})};
	CHECK(again.chunk.grass_density[5] == 200);
	CHECK(again.chunk.grass_density[6] == 0);
}

TEST_CASE("verge memory: what is changed by hand where the strip had changed nothing is told as well")
{
	// a strip of the texture there is already, on ground without grass
	auto bare{ground()};
	bare.grass_density.assign(count, 0);
	auto const under = [](glm::dvec2 const &at) { return at.y < 1.0; }; // the first row of the samples
	auto const start{verge::TakeBack(bare, {}, nowhere, true)};
	auto const memory{verge::Remembered(start, bare, {}, nowhere, {under, under})};
	CHECK_FALSE(memory.Empty());
	auto const untouched{verge::TakeBack(bare, memory, nowhere, true)};
	CHECK(untouched.paint.Count() + untouched.grass.Count() == 0);
	CHECK(sameGround(*untouched.data, bare));

	auto changed{bare};
	paint(changed, {4, 50}, 7);
	changed.grass_density[6] = 90;
	auto const back{verge::TakeBack(changed, memory, nowhere, true)};
	CHECK(back.paint.ByHand() == 1);
	CHECK(back.paint.At(4));
	CHECK_FALSE(back.paint.At(50)); // beside the strip
	CHECK(back.grass.ByHand() == 1);
	CHECK(back.grass.At(6));
	CHECK(textureAt(*back.data, 4) == 7);
	// and told so the next time too
	auto const next{verge::Remembered(back, *back.data, memory, nowhere, {under, under})};
	CHECK(verge::TakeBack(changed, next, nowhere, true).paint.At(4));
	auto const all{verge::TakeBack(changed, memory, nowhere, false)};
	CHECK(textureAt(*all.data, 4) == 0);

	verge::Memory whole;
	whole.try_emplace({0, 0}, memory);
	verge::Palette const palette{{"a", "b"}, {"lawn"}};
	auto const read{verge::ReadMemories(verge::WriteMemories({{"verge1", &whole}}, palette), palette)};
	REQUIRE(read.has_value());
	CHECK(read->at("verge1").memory == whole);
}

TEST_CASE("verge memory: with no room for a texture there was before, another one of the chunk stands in for it")
{
	// the strip over two textures, the whole of 0 and a little of 9
	auto before{ground()};
	paint(before, {30, 31}, 9);
	std::vector<std::size_t> all(count);
	std::iota(all.begin(), all.end(), std::size_t{0});
	auto laid{lay(before, {}, all)};
	laid.chunk.compact_layers();
	// by hand since: textures of its own, up to as many as leave room for one
	auto const byHand{texturesByHand(heightmap::max_chunk_layers - 1)};
	for (auto const texture : byHand)
		paint(laid.chunk, {texture}, texture);
	auto const back{verge::TakeBack(laid.chunk, laid.memory, nowhere, true)};
	CHECK(back.full);
	CHECK(back.paint.Count() == byHand.size());
	CHECK_FALSE(back.grassFull);
	auto const sheet{verge::PaintOf(*back.data)};
	CHECK(sheet.of.size() == heightmap::max_chunk_layers);
	CHECK_FALSE(sheet.of.contains(1)); // nothing of the strip is left
	CHECK(textureAt(*back.data, 50) == 0);
	CHECK(textureAt(*back.data, 30) == 0); // in place of 9
	for (auto const texture : byHand)
		CHECK(textureAt(*back.data, texture) == texture);
	for (std::size_t sample = 0; sample < count; ++sample)
	{
		auto const whole{std::accumulate(sheet.of.begin(), sheet.of.end(), 0, [sample](int const sum, auto const &entry) { return sum + entry.second[sample]; })};
		CHECK(whole == 255);
	}
}

TEST_CASE("verge memory: with all the room taken by hand, the ground of the strip goes to one of those textures")
{
	std::vector<std::size_t> all(count);
	std::iota(all.begin(), all.end(), std::size_t{0});
	auto laid{lay(ground(), {}, all)};
	laid.chunk.compact_layers();
	auto const byHand{texturesByHand(heightmap::max_chunk_layers - 1)};
	for (auto const texture : byHand)
		paint(laid.chunk, {texture}, texture);
	// the texture of the strip itself, painted by hand at one more place where the strip had made another
	laid.memory.paint.made.Put(1, 40, 0);
	laid.memory.paint.made.Put(3, 40, 255);
	auto const back{verge::TakeBack(laid.chunk, laid.memory, nowhere, true)};
	CHECK(back.full);
	CHECK(verge::PaintOf(*back.data).of.size() == heightmap::max_chunk_layers);
	CHECK(textureAt(*back.data, 50) != heightmap::no_layer);
	CHECK(textureAt(*back.data, 40) == 1);
}

TEST_CASE("verge memory: of two strips one over the other either can go first, and nothing of them is left")
{
	std::vector<std::size_t> const lower{0, 1, 2, 3, 4, 5};
	std::vector<std::size_t> const upper{4, 5, 6, 7};
	auto const first{lay(ground(), {}, lower)};
	// the second one has a texture of its own and leaves the grass
	auto chunk{first.chunk};
	paint(chunk, upper, 2);
	auto const start{verge::TakeBack(first.chunk, {}, nowhere, true)};
	VergeBook book;
	verge::Memory one;
	verge::Memory two;
	one.try_emplace({0, 0}, first.memory);
	two.try_emplace({0, 0}, verge::Remembered(start, chunk, {}, nowhere));
	book.Put({.id = "one", .memory = std::make_shared<verge::Memory const>(one)});
	book.Put({.id = "two", .memory = std::make_shared<verge::Memory const>(two)});
	for (auto const keep : {true, false})
	{
		CAPTURE(keep);
		for (auto const &[gone, stays] : {std::pair{"one", "two"}, std::pair{"two", "one"}})
		{
			CAPTURE(gone);
			auto left{book};
			auto const known{*left.Find(gone)->memory};
			auto const back{verge::TakeBack(chunk, known.at({0, 0}), nowhere, keep, left.OthersOn(gone, {0, 0}))};
			CHECK(back.paint.ByHand() == 0);
			CHECK(textureAt(*back.data, 5) == (stays == std::string{"two"} ? 2 : 1)); // the other one is whole
			left.HandDown(gone, known, {});
			left.Remove(gone);
			auto const all{verge::TakeBack(*back.data, left.Find(stays)->memory->at({0, 0}), nowhere, keep)};
			CHECK(all.paint.ByHand() == 0);
			CHECK(sameGround(*all.data, ground()));
		}
	}
	// laid again the lower one leaves the upper one, and still knows its own ground under it
	auto again{book};
	again.HandDown("one", one, one);
	CHECK(*again.Find("two")->memory == two);
}

TEST_CASE("verge memory: written and read, with a palette in another order")
{
	verge::Memory memory;
	memory.try_emplace({-3, 4}, lay(ground(), {}, {5, 6}).memory);
	auto const bytes{verge::WriteMemories({{"verge1", &memory}}, {{"old", "new"}, {"lawn"}})};
	REQUIRE_FALSE(bytes.empty());

	auto const same{verge::ReadMemories(bytes, {{"old", "new"}, {"lawn"}})};
	REQUIRE(same.has_value());
	CHECK(same->at("verge1") == verge::MemoryRead{memory, 0});

	auto const turned{verge::ReadMemories(bytes, {{"new", "other", "old"}, {"x", "lawn"}})};
	REQUIRE(turned.has_value());
	auto const &chunk{turned->at("verge1").memory.at({-3, 4})};
	CHECK(chunk.paint.before.of.contains(2));
	CHECK(chunk.paint.made.of.contains(0));
	CHECK(chunk.grass.before.of.contains(1));

	auto const lost{verge::ReadMemories(bytes, {{"old"}, {"lawn"}})};
	REQUIRE(lost.has_value());
	CHECK(lost->at("verge1").memory.empty());
	CHECK(lost->at("verge1").lost == 1);

	// sheets of one chunk with other numbers of samples can only be of a broken file
	auto odd{memory};
	odd.begin()->second.paint.before = {.samples = 2, .of = {{0, std::vector<std::uint8_t>(9, 255)}}};
	auto const uneven{verge::ReadMemories(verge::WriteMemories({{"verge1", &odd}}, {{"old", "new"}, {"lawn"}}), {{"old", "new"}, {"lawn"}})};
	REQUIRE(uneven.has_value());
	CHECK(uneven->at("verge1").lost == 1);

	auto broken{bytes};
	broken.resize(broken.size() / 2);
	CHECK_FALSE(verge::ReadMemories(broken, {{"old", "new"}, {"lawn"}}).has_value());
	CHECK_FALSE(verge::ReadMemories({}, {}).has_value());
	CHECK_FALSE(verge::ReadMemories({'n', 'o'}, {}).has_value());
}

TEST_CASE("verge store: the strips and the recipes come back as they were written")
{
	VergeBook book;
	book.Put(someStrip());
	auto const read{verge::ReadStrips(verge::WriteStrips(book))};
	REQUIRE(read.has_value());
	REQUIRE(read->strips.size() == 1);
	auto const &strip{read->strips.front()};
	auto const wanted{someStrip()};
	CHECK(strip.id == wanted.id);
	CHECK(strip.label == wanted.label);
	CHECK(glm::distance(strip.at, wanted.at) < 0.001);
	CHECK(glm::distance(strip.from, wanted.from) < 0.001);
	CHECK(strip.sides == wanted.sides);
	CHECK(strip.seed == wanted.seed);
	CHECK(strip.covers == wanted.covers);
	CHECK(strip.room == wanted.room);
	CHECK(strip.plants == wanted.plants);

	VergeRecipe const recipe{"mine: #1", wanted.covers, wanted.room};
	auto const text{verge::WriteRecipe(recipe)};
	CHECK(text.find('\n') == std::string::npos);
	CHECK(verge::ReadRecipe(text) == recipe);

	for (auto const *wrong : {"", "strips", "strips: 4", "strips: [{id: a}]", "strips: [{id: a, ends: [1, 2], sides: [true, true]}]", "{"})
	{
		CAPTURE(wrong);
		CHECK_FALSE(verge::ReadStrips(wrong).has_value());
		CHECK_FALSE(verge::ReadRecipe(wrong).has_value());
	}
}

TEST_CASE("verge store: the ids aren't given twice, a strip of the same id is replaced")
{
	VergeBook book;
	CHECK(book.NextId() == "verge1");
	book.Put(someStrip());
	CHECK(book.NextId() == "verge2");
	auto other{someStrip()};
	other.label = "other";
	book.Put(other);
	REQUIRE(book.strips.size() == 1);
	CHECK(book.Find("verge1")->label == "other");
	book.Remove("verge1");
	CHECK(book.Find("verge1") == nullptr);
}

TEST_CASE("verge store: the files of a terrain")
{
	namespace fs = std::filesystem;
	auto const folder{fs::temp_directory_path() / ("eu07_verge_test_" + std::to_string(std::random_device{}()))}; // NOSONAR: a folder of a random name, removed after the test
	fs::create_directories(folder);
	verge::Palette const palette{{"old", "new"}, {"lawn"}};
	std::string trouble;
	CHECK(verge::LoadBook(folder, palette, trouble).strips.empty());
	CHECK(trouble.empty());

	auto strip{someStrip()};
	verge::Memory memory;
	memory.try_emplace({1, 2}, lay(ground(), {}, {5}).memory);
	strip.memory = std::make_shared<verge::Memory const>(memory);
	VergeBook book;
	book.Put(strip);
	CHECK_FALSE(verge::SaveBook(folder, book, palette).has_value());
	auto const read{verge::LoadBook(folder, palette, trouble)};
	CHECK(trouble.empty());
	REQUIRE(read.strips.size() == 1);
	REQUIRE(read.strips.front().memory != nullptr);
	CHECK(*read.strips.front().memory == memory);

	std::ofstream{folder / "verge.mem", std::ios::binary | std::ios::trunc} << "broken";
	CHECK(verge::LoadBook(folder, palette, trouble).strips.size() == 1);
	CHECK_FALSE(trouble.empty());

	SUBCASE("a texture changed in the palette is written with it, and lost only without that")
	{
		verge::Palette const changed{{"old", "new 5.00 0.00"}, {"lawn"}};
		CHECK_FALSE(verge::SaveBook(folder, book, palette).has_value());
		trouble.clear();
		auto const without{verge::LoadBook(folder, changed, trouble)};
		CHECK_FALSE(trouble.empty());
		REQUIRE(without.strips.size() == 1);
		CHECK(without.strips.front().lost == 1);
		trouble.clear();
		CHECK_FALSE(verge::SaveBook(folder, book, changed).has_value());
		auto const with{verge::LoadBook(folder, changed, trouble)};
		CHECK(trouble.empty());
		REQUIRE(with.strips.front().memory != nullptr);
		CHECK(*with.strips.front().memory == memory);
		// what was lost stays known as lost
		CHECK_FALSE(verge::SaveBook(folder, without, changed).has_value());
		CHECK(verge::LoadBook(folder, changed, trouble).strips.front().lost == 1);
	}
	SUBCASE("files which couldn't be read are kept under other names")
	{
		std::ofstream{folder / "verge.yaml", std::ios::binary | std::ios::trunc} << "version: 2\nstrips: []\n";
		trouble.clear();
		CHECK(verge::LoadBook(folder, palette, trouble).strips.empty());
		CHECK_FALSE(trouble.empty());
		CHECK_FALSE(verge::SaveBook(folder, book, palette, true).has_value());
		CHECK_FALSE(verge::SaveBook(folder, book, palette, true).has_value());
		for (auto const *name : {"verge.yaml", "verge.yaml.old", "verge.yaml.old2", "verge.mem", "verge.mem.old", "verge.mem.old2"})
			CHECK(fs::remove(folder / name));
	}

	CHECK_FALSE(verge::SaveBook(folder, {}, palette).has_value());
	CHECK(fs::is_empty(folder));
	CHECK(verge::SaveBook(folder / "none", book, palette).has_value());
	fs::remove_all(folder);
}
