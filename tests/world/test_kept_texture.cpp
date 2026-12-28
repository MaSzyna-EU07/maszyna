#include "stdafx.h"
#include "doctest.h"

#include "rendering/nullrenderer.h"

namespace
{

// a texture with an object made of it, as those of the renderers which draw
struct MadeTexture : public DescribedTexture
{
	size_t get_id() const override { return 1; }
	bool resident() const override { return true; }
};

} // namespace

// the texture of a cab screen is kept made for as long as the cab, or a task still drawing into it, holds it (ITexture::keep())

TEST_CASE("a texture is kept as long as anyone holds what keep() gave")
{
	DescribedTexture texture;
	CHECK_FALSE(texture.kept());

	auto cab{texture.keep()};
	REQUIRE(cab != nullptr);
	CHECK(texture.kept());

	// the cab is gone, a task it asked for still draws
	auto task{cab};
	cab.reset();
	CHECK(texture.kept());
	task.reset();
	CHECK_FALSE(texture.kept());

	// back in the cab before the texture was released
	cab = texture.keep();
	CHECK(texture.kept());
	cab.reset();
	CHECK_FALSE(texture.kept());
}

TEST_CASE("a texture shown by the cabs of two vehicles is kept until both are gone")
{
	DescribedTexture texture;
	auto first{texture.keep()};
	auto second{texture.keep()};
	first.reset();
	CHECK(texture.kept());
	second.reset();
	CHECK_FALSE(texture.kept());
}

TEST_CASE("a static texture is kept with no one holding it")
{
	DescribedTexture texture;
	texture.is_static = true;
	texture.keep().reset();
	CHECK(texture.kept());
}

TEST_CASE("a texture kept isn't among those let go of for want of memory")
{
	MadeTexture texture;
	texture.type = ".dds";
	CHECK(texture.releasable());

	auto cab{texture.keep()};
	CHECK_FALSE(texture.releasable());
	cab.reset();
	CHECK(texture.releasable());

	texture.is_static = true;
	CHECK_FALSE(texture.releasable());
}

TEST_CASE("a texture with nothing to let go of, or with no file to be read from again, isn't let go of")
{
	DescribedTexture const none;
	CHECK_FALSE(none.releasable());

	MadeTexture target;
	target.is_rendertarget = true;
	CHECK_FALSE(target.releasable());

	MadeTexture generated;
	generated.type = "make:";
	CHECK_FALSE(generated.releasable());
	generated.type = "internalsrc:";
	CHECK_FALSE(generated.releasable());
}
