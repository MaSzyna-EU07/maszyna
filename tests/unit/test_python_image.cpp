#include "stdafx.h"
#include "doctest.h"

#include "scripting/pythonimage.h"

#include <array>
#include <string>
#include <vector>

// the image of a Python screen read from the memory of Pillow: only of the layout expected, and turned bottom row first

namespace {

// a 2x3 image as Pillow shows it, each part of it open to be spoiled by a test
struct ShownImage
{
	std::vector<std::uint8_t> pixels{
	    1, 2, 3, 10, 4, 5, 6, 20,
	    7, 8, 9, 30, 11, 12, 13, 40,
	    14, 15, 16, 50, 17, 18, 19, 60,
	};
	std::array<void const *, 2> byteBuffers{nullptr, pixels.data()};
	std::array<void const *, 1> pixelBuffers{nullptr};
	python_image::ArrowSchema bytesSchema{.format = "C"};
	python_image::ArrowArray bytes{.length = 24, .bufferCount = 2, .buffers = byteBuffers.data()};
	std::array<python_image::ArrowSchema *, 1> schemaChildren{&bytesSchema};
	std::array<python_image::ArrowArray *, 1> arrayChildren{&bytes};
	python_image::ArrowSchema schema{.format = "+w:4", .childCount = 1, .children = schemaChildren.data()};
	python_image::ArrowArray array{.length = 6, .bufferCount = 1, .childCount = 1, .buffers = pixelBuffers.data(), .children = arrayChildren.data()};

	std::uint8_t const *find(int const Width = 2, int const Height = 3) const
	{
		return python_image::FindPixels(schema, array, Width, Height);
	}
};

std::vector<int> flipped(ShownImage const &Image, bool const Opaque)
{
	std::string target(24, '\0');
	python_image::CopyFlipped(Image.pixels.data(), 2, 3, Opaque, target);
	std::vector<int> values;
	for (char const value : target)
		values.emplace_back(static_cast<unsigned char>(value));
	return values;
}

} // namespace

TEST_CASE("python image: the pixels of an image of 4 bytes a pixel are found")
{
	ShownImage const image;
	CHECK(image.find() == image.pixels.data());
}

TEST_CASE("python image: memory laid out in another way is refused")
{
	ShownImage image;
	SUBCASE("another size than the screen says")
	{
		CHECK(image.find(3, 3) == nullptr);
		CHECK(image.find(0, 3) == nullptr);
		CHECK(image.find(-2, -3) == nullptr);
	}
	SUBCASE("one byte a pixel (modes L and P)")
	{
		image.schema.format = "C";
		image.schema.childCount = 0;
		image.array.childCount = 0;
		CHECK(image.find() == nullptr);
	}
	SUBCASE("pixels of another type")
	{
		image.bytesSchema.format = "f";
		CHECK(image.find() == nullptr);
	}
	SUBCASE("no format")
	{
		image.schema.format = nullptr;
		CHECK(image.find() == nullptr);
	}
	SUBCASE("fewer bytes than the pixels take")
	{
		image.bytes.length = 23;
		CHECK(image.find() == nullptr);
	}
	SUBCASE("a part of a larger array")
	{
		image.array.offset = 1;
		CHECK(image.find() == nullptr);
	}
}

TEST_CASE("python image: the rows are copied from the bottom one up")
{
	CHECK(flipped({}, false) == std::vector{
	    14, 15, 16, 50, 17, 18, 19, 60,
	    7, 8, 9, 30, 11, 12, 13, 40,
	    1, 2, 3, 10, 4, 5, 6, 20,
	});
}

TEST_CASE("python image: an image without transparency gets a full fourth byte")
{
	CHECK(flipped({}, true) == std::vector{
	    14, 15, 16, 255, 17, 18, 19, 255,
	    7, 8, 9, 255, 11, 12, 13, 255,
	    1, 2, 3, 255, 4, 5, 6, 255,
	});
}

TEST_CASE("python image: a screen which drew nothing yet has no image to upload")
{
	CHECK_FALSE(python_image::IsImage(0, 0, 0));
	CHECK_FALSE(python_image::IsImage(0, 3, 24));
	CHECK_FALSE(python_image::IsImage(2, 0, 24));
	CHECK_FALSE(python_image::IsImage(-2, -3, 24));
}

TEST_CASE("python image: an image is uploaded only with the memory of all its pixels")
{
	CHECK(python_image::IsImage(2, 3, 24));
	CHECK_FALSE(python_image::IsImage(2, 3, 23));
}

TEST_CASE("python image: copying the same image again changes nothing")
{
	ShownImage image;
	std::vector<char> target(2 * 3 * 4);
	for (bool const opaque : {false, true})
	{
		python_image::CopyFlipped(image.pixels.data(), 2, 3, opaque, target);
		auto const copied{target};
		CHECK_FALSE(python_image::CopyFlipped(image.pixels.data(), 2, 3, opaque, target));
		CHECK(target == copied);
	}
	// one colour of one pixel
	image.pixels[5] = 200;
	CHECK(python_image::CopyFlipped(image.pixels.data(), 2, 3, true, target));
	// what only the unused byte of an opaque image says isn't seen
	image.pixels[3] = 11;
	CHECK_FALSE(python_image::CopyFlipped(image.pixels.data(), 2, 3, true, target));
}
