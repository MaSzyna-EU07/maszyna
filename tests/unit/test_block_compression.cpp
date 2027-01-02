#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/blockcompression.h"
#include "rendering/common/bc7encoder.h"
#include "model/ddsfile.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <utility>
#include <vector>

// the tga textures made into bc1 and bc3 for the vulkan renderer: what the gpu decodes of the blocks has to stay close to the
// texels, and the mipmaps have to be those the gpu would make
namespace
{
using gfx::BlockFormat;
using gfx::TexelBlock;
using gfx::TexelOrder;

using Rgb = std::array<int, 3>;

Rgb unpack565(unsigned const Value)
{
	auto const red{(Value >> 11) & 31u};
	auto const green{(Value >> 5) & 63u};
	auto const blue{Value & 31u};
	return {static_cast<int>((red << 3) | (red >> 2)), static_cast<int>((green << 2) | (green >> 4)), static_cast<int>((blue << 3) | (blue >> 2))};
}

// the colours of the texels of a bc1 block, as a decoder gives them (of 4 colours when the first endpoint is the larger one)
std::array<Rgb, 16> decodeBc1(std::uint8_t const *Block)
{
	auto const first{static_cast<unsigned>(Block[0] | (Block[1] << 8))};
	auto const second{static_cast<unsigned>(Block[2] | (Block[3] << 8))};
	auto const a{unpack565(first)};
	auto const b{unpack565(second)};
	std::array<Rgb, 4> palette{a, b, Rgb{}, Rgb{}};
	for (std::size_t channel = 0; channel < 3; ++channel)
	{
		if (first > second)
		{
			palette[2][channel] = (2 * a[channel] + b[channel]) / 3;
			palette[3][channel] = (a[channel] + 2 * b[channel]) / 3;
		}
		else
		{
			palette[2][channel] = (a[channel] + b[channel]) / 2;
		}
	}
	auto const indices{static_cast<std::uint32_t>(Block[4] | (Block[5] << 8) | (Block[6] << 16) | (static_cast<std::uint32_t>(Block[7]) << 24))};
	std::array<Rgb, 16> result{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		result[texel] = palette[(indices >> (2 * texel)) & 3u];
	}
	return result;
}

// the alpha of the texels of a bc3 alpha block
std::array<int, 16> decodeAlpha(std::uint8_t const *Block)
{
	int const first{Block[0]};
	int const second{Block[1]};
	std::array<int, 8> values{first, second};
	for (int index = 2; index < 8; ++index)
	{
		values[static_cast<std::size_t>(index)] = (first > second ? ((8 - index) * first + (index - 1) * second) / 7 : 0);
	}
	if (first <= second)
	{
		for (int index = 2; index < 6; ++index)
		{
			values[static_cast<std::size_t>(index)] = ((6 - index) * first + (index - 1) * second) / 5;
		}
		values[6] = 0;
		values[7] = 255;
	}
	std::uint64_t indices{0};
	for (std::size_t byte = 0; byte < 6; ++byte)
	{
		indices |= static_cast<std::uint64_t>(Block[2 + byte]) << (8 * byte);
	}
	std::array<int, 16> result{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		result[texel] = values[(indices >> (3 * texel)) & 7u];
	}
	return result;
}

int largestError(TexelBlock const &Texels, std::array<Rgb, 16> const &Decoded)
{
	auto largest{0};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		for (std::size_t channel = 0; channel < 3; ++channel)
		{
			largest = std::max(largest, std::abs(Texels[texel][channel] - Decoded[texel][channel]));
		}
	}
	return largest;
}

TexelBlock filled(std::array<std::uint8_t, 4> const &Texel)
{
	TexelBlock block{};
	block.fill(Texel);
	return block;
}
} // namespace

TEST_CASE("bc1: a block of one colour decodes to it, within the precision of the endpoints")
{
	auto const block{filled({200, 100, 50, 255})};
	auto const encoded{gfx::EncodeBc1Block(block)};
	// 5 bits of red and blue, 6 of green
	CHECK(largestError(block, decodeBc1(encoded.data())) <= 4);
}

TEST_CASE("bc1: a block of two colours the endpoints keep exactly decodes without error")
{
	// colours of 5:6:5 bits with nothing lost in the expansion: two materials of a packed map side by side
	TexelBlock block{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		block[texel] = (texel % 3 == 0 ? std::array<std::uint8_t, 4>{255, 0, 0, 255} : std::array<std::uint8_t, 4>{0, 255, 255, 255});
	}
	auto const encoded{gfx::EncodeBc1Block(block)};
	CHECK(largestError(block, decodeBc1(encoded.data())) == 0);
	// a block of 4 colours: the first endpoint is the larger one, so no texel decodes transparent
	CHECK((encoded[0] | (encoded[1] << 8)) > (encoded[2] | (encoded[3] << 8)));
}

TEST_CASE("bc1: two colours which differ at a right angle to the grey axis keep both")
{
	// red against green: the sum of the channels is the same, so the spread isn't along the grey
	TexelBlock block{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		block[texel] = (texel < 8 ? std::array<std::uint8_t, 4>{255, 0, 0, 255} : std::array<std::uint8_t, 4>{0, 255, 0, 255});
	}
	auto const encoded{gfx::EncodeBc1Block(block)};
	CHECK(largestError(block, decodeBc1(encoded.data())) == 0);
}

TEST_CASE("bc1: a gradient along the block stays close to the texels")
{
	TexelBlock block{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		auto const value{static_cast<std::uint8_t>(40 + texel * 10)};
		block[texel] = {value, static_cast<std::uint8_t>(value / 2), static_cast<std::uint8_t>(255 - value), 255};
	}
	auto const encoded{gfx::EncodeBc1Block(block)};
	// 4 colours over a red of 40 to 190: 50 apart, so up to half of that off
	CHECK(largestError(block, decodeBc1(encoded.data())) <= 27);
}

TEST_CASE("bc3: the alpha block keeps its ends exactly and the values between them close")
{
	TexelBlock block{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		block[texel] = {128, 128, 128, static_cast<std::uint8_t>(texel * 17)};
	}
	auto const decoded{decodeAlpha(gfx::EncodeAlphaBlock(block).data())};
	CHECK(decoded[0] == 0);
	CHECK(decoded[15] == 255);
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		CHECK(std::abs(decoded[texel] - static_cast<int>(texel * 17)) <= 19);
	}
	// one alpha for the whole block
	auto const flat{decodeAlpha(gfx::EncodeAlphaBlock(filled({0, 0, 0, 77})).data())};
	CHECK(std::ranges::all_of(flat, [](int const Alpha) { return Alpha == 77; }));
}

TEST_CASE("the opacity of the texels is told by their alpha")
{
	std::vector<std::uint8_t> texels(16, 255);
	CHECK(gfx::TexelsOpaque(texels));
	texels[7] = 254;
	CHECK_FALSE(gfx::TexelsOpaque(texels));
}

TEST_CASE("the compression gives the whole chain of mipmaps, the blocks of each level one after another")
{
	std::vector<std::uint8_t> texels(16 * 8 * 4, 255);
	gfx::CompressionSource source;
	source.texels = texels;
	source.width = 16;
	source.height = 8;
	source.format = BlockFormat::bc1;
	auto const bc1{gfx::CompressWithMipmaps(source)};
	// 16x8, 8x4, 4x2, 2x1, 1x1
	CHECK(bc1.levels == 5);
	CHECK(bc1.data.size() == (8 + 2 + 1 + 1 + 1) * 8);
	source.format = BlockFormat::bc3;
	auto const bc3{gfx::CompressWithMipmaps(source)};
	CHECK(bc3.levels == 5);
	CHECK(bc3.data.size() == (8 + 2 + 1 + 1 + 1) * 16);
}

TEST_CASE("the blocks at the edges of a size not divisible by 4 repeat the last texels")
{
	// 6x3 of one colour: the blocks cut by the edges hold nothing else
	std::vector<std::uint8_t> texels;
	for (int texel = 0; texel < 6 * 3; ++texel)
	{
		texels.insert(texels.end(), {10, 200, 30, 255});
	}
	gfx::CompressionSource source;
	source.texels = texels;
	source.width = 6;
	source.height = 3;
	auto const image{gfx::CompressWithMipmaps(source)};
	REQUIRE(image.data.size() >= 16);
	for (std::size_t block = 0; block < 2; ++block)
	{
		CHECK(largestError(filled({10, 200, 30, 255}), decodeBc1(image.data.data() + block * 8)) <= 4);
	}
}

TEST_CASE("the mipmaps of srgb colours are averaged in linear light, those of values as they are")
{
	// a 2x2 image of black and white texels, in the order of a tga file (bgra)
	std::vector<std::uint8_t> const texels{0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 255};
	gfx::CompressionSource source;
	source.texels = texels;
	source.width = 2;
	source.height = 2;
	source.order = TexelOrder::bgra;
	auto const grey = [&source](bool const Srgb) {
		source.srgb = Srgb;
		auto const image{gfx::CompressWithMipmaps(source)};
		REQUIRE(image.levels == 2);
		// the second level, 1x1, after the block of the first
		return decodeBc1(image.data.data() + 8)[0][1];
	};
	// half of the light is 188 in srgb, half of the value 128; the endpoints keep 6 bits of green
	CHECK(std::abs(grey(true) - 188) <= 3);
	CHECK(std::abs(grey(false) - 128) <= 3);
}

// the values of a bc7 block of the two modes the encoder uses, 5 and 6, as the format says they are decoded
namespace
{
class BitReader
{
  public:
	explicit BitReader(std::array<std::uint8_t, 16> const &Block)
	{
		for (std::size_t index = 0; index < Block.size(); ++index)
		{
			halves[index / 8] |= static_cast<std::uint64_t>(Block[index]) << (index % 8 * 8);
		}
	}
	int Take(int const Bits)
	{
		int value{0};
		for (int bit = 0; bit < Bits; ++bit)
		{
			value |= static_cast<int>((halves[static_cast<std::size_t>(position / 64)] >> (position % 64)) & 1u) << bit;
			++position;
		}
		return value;
	}

  private:
	std::array<std::uint64_t, 2> halves{};
	int position{0};
};

int between(int const First, int const Second, int const Weight)
{
	return ((64 - Weight) * First + Weight * Second + 32) >> 6;
}

using Decoded = std::array<std::array<int, 4>, 16>;

Decoded decodeMode6(BitReader Reader)
{
	constexpr std::array<int, 16> weights{0, 4, 9, 13, 17, 21, 26, 30, 34, 38, 43, 47, 51, 55, 60, 64};
	std::array<std::array<int, 4>, 2> ends{};
	for (std::size_t channel = 0; channel < 4; ++channel)
	{
		ends[0][channel] = Reader.Take(7) * 2;
		ends[1][channel] = Reader.Take(7) * 2;
	}
	for (auto &end : ends)
	{
		auto const shared{Reader.Take(1)};
		for (auto &value : end)
		{
			value += shared;
		}
	}
	Decoded result{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		auto const weight{weights[static_cast<std::size_t>(Reader.Take(texel == 0 ? 3 : 4))]};
		for (std::size_t channel = 0; channel < 4; ++channel)
		{
			result[texel][channel] = between(ends[0][channel], ends[1][channel], weight);
		}
	}
	return result;
}

Decoded decodeMode5(BitReader Reader)
{
	constexpr std::array<int, 4> weights{0, 21, 43, 64};
	auto const rotation{Reader.Take(2)};
	std::array<std::array<int, 4>, 2> ends{};
	for (std::size_t channel = 0; channel < 3; ++channel)
	{
		for (auto &end : ends)
		{
			auto const value{Reader.Take(7)};
			end[channel] = (value << 1) | (value >> 6);
		}
	}
	ends[0][3] = Reader.Take(8);
	ends[1][3] = Reader.Take(8);
	Decoded result{};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		auto const weight{weights[static_cast<std::size_t>(Reader.Take(texel == 0 ? 1 : 2))]};
		for (std::size_t channel = 0; channel < 3; ++channel)
		{
			result[texel][channel] = between(ends[0][channel], ends[1][channel], weight);
		}
	}
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		result[texel][3] = between(ends[0][3], ends[1][3], weights[static_cast<std::size_t>(Reader.Take(texel == 0 ? 1 : 2))]);
		if (rotation != 0)
		{
			std::swap(result[texel][3], result[texel][static_cast<std::size_t>(rotation - 1)]);
		}
	}
	return result;
}

// the largest error of a value of the block encoded and decoded again
int largestBc7Error(TexelBlock const &Texels)
{
	auto const block{gfx::EncodeBc7Block(Texels)};
	BitReader reader{block};
	int mode{0};
	while ((mode < 8) && (reader.Take(1) == 0))
	{
		++mode;
	}
	REQUIRE(((mode == 5) || (mode == 6)));
	auto const decoded{mode == 6 ? decodeMode6(reader) : decodeMode5(reader)};
	int largest{0};
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		for (std::size_t channel = 0; channel < 4; ++channel)
		{
			largest = std::max(largest, std::abs(decoded[texel][channel] - Texels[texel][channel]));
		}
	}
	return largest;
}

std::uint32_t valueAt(std::string const &Header, std::size_t const Offset)
{
	std::uint32_t value{0};
	for (std::size_t byte = 0; byte < 4; ++byte)
	{
		value |= static_cast<std::uint32_t>(static_cast<std::uint8_t>(Header[Offset + byte])) << (8 * byte);
	}
	return value;
}
} // namespace

TEST_CASE("bc7: a block of one value of each channel decodes to it")
{
	for (int value = 0; value < 256; value += 5)
	{
		TexelBlock block{};
		block.fill({static_cast<std::uint8_t>(value), static_cast<std::uint8_t>(255 - value), 128, 255});
		CHECK(largestBc7Error(block) <= 1);
	}
}

TEST_CASE("bc7: a gradient stays close to the values, whichever end comes first")
{
	for (bool const falling : {false, true})
	{
		TexelBlock block{};
		for (std::size_t texel = 0; texel < 16; ++texel)
		{
			auto const step{static_cast<int>(falling ? 15 - texel : texel)};
			block[texel] = {static_cast<std::uint8_t>(40 + 8 * step), static_cast<std::uint8_t>(200 - 6 * step), static_cast<std::uint8_t>(90 + 3 * step), 255};
		}
		CHECK(largestBc7Error(block) <= 3);
	}
}

TEST_CASE("bc7: a channel which changes on its own keeps its values, whichever it is")
{
	// as in the maps of occlusion, roughness and metalness
	for (std::size_t apart = 0; apart < 4; ++apart)
	{
		TexelBlock block{};
		for (std::size_t texel = 0; texel < 16; ++texel)
		{
			auto const common{static_cast<std::uint8_t>(texel % 4 < 2 ? 60 : 180)};
			block[texel] = {common, common, common, common};
			block[texel][apart] = (texel / 4 < 2 ? 20 : 240);
		}
		CHECK(largestBc7Error(block) <= 1);
	}
}

TEST_CASE("bc7: the chain of mipmaps has 16 bytes for each block, and nothing is made when it's cancelled")
{
	std::vector<std::uint8_t> const texels(8 * 8 * 4, 77);
	gfx::CompressionSource source;
	source.texels = texels;
	source.width = 8;
	source.height = 8;
	source.format = BlockFormat::bc7;
	source.srgb = false;
	auto const image{gfx::CompressWithMipmaps(source)};
	CHECK(image.levels == 4);
	CHECK(image.data.size() == (4 + 1 + 1 + 1) * 16);

	std::atomic<bool> const cancelled{true};
	source.cancelled = &cancelled;
	auto const none{gfx::CompressWithMipmaps(source)};
	CHECK(none.levels == 0);
	CHECK(none.data.empty());
}

TEST_CASE("a dds file is known for the one made of a tga file as long as that one hasn't changed")
{
	using enum dds::Origin;
	auto const folder{std::filesystem::temp_directory_path() / ("eu07_test_dds_" + std::to_string(std::random_device{}()))}; // NOSONAR: a folder of a random name, removed after the test
	std::filesystem::create_directories(folder);
	auto const tga{folder / "texture.tga"};
	auto const made{folder / "texture.dds"};
	CHECK_FALSE(dds::Describe(tga).has_value());
	std::ofstream{tga, std::ios::binary} << "tga";
	CHECK(dds::OriginOf(made, tga) == foreign); // none
	auto const source{dds::Describe(tga)};
	REQUIRE(source.has_value());
	CHECK(source->bytes == 3);
	std::ofstream{made, std::ios::binary} << dds::Header(4, 4, 3, true, *source);
	CHECK(dds::OriginOf(made, tga) == current);

	auto const time{std::filesystem::last_write_time(tga)};
	SUBCASE("another date, an earlier one too")
	{
		std::filesystem::last_write_time(tga, time - std::chrono::hours{24});
		CHECK(dds::OriginOf(made, tga) == outdated);
	}
	SUBCASE("another size under the same date")
	{
		std::ofstream{tga, std::ios::binary} << "other";
		std::filesystem::last_write_time(tga, time);
		CHECK(dds::OriginOf(made, tga) == outdated);
	}
	SUBCASE("the tga file is gone")
	{
		std::filesystem::remove(tga);
		CHECK(dds::OriginOf(made, tga) == current);
	}
	SUBCASE("a file of another program, however new it is")
	{
		auto header{dds::Header(4, 4, 3, true, *source)};
		header.replace(32, 11 * 4, 11 * 4, '\0');
		std::ofstream{made, std::ios::binary} << header;
		std::filesystem::last_write_time(made, time + std::chrono::hours{24});
		CHECK(dds::OriginOf(made, tga) == foreign);
	}
	SUBCASE("a file cut short")
	{
		std::ofstream{made, std::ios::binary} << "DDS ";
		CHECK(dds::OriginOf(made, tga) == foreign);
	}
	std::filesystem::remove_all(folder);
}

TEST_CASE("the header of a dds file tells the size, the mipmaps and the format of its blocks")
{
	auto const header{dds::Header(1024, 512, 11, true, {})};
	CHECK(header.size() == 148);
	CHECK(header.starts_with("DDS "));
	CHECK(valueAt(header, 4) == 124);
	CHECK(valueAt(header, 12) == 512);
	CHECK(valueAt(header, 16) == 1024);
	CHECK(valueAt(header, 20) == 1024 * 512);
	CHECK(valueAt(header, 28) == 11);
	CHECK(header.substr(84, 4) == "DX10");
	CHECK(valueAt(header, 128) == 98); // bc7
	CHECK(valueAt(header, 144) == 3); // opaque
	CHECK(valueAt(dds::Header(4, 4, 3, false, {}), 144) == 0);
}
