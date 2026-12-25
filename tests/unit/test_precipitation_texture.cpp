#include "stdafx.h"
#include "doctest.h"

// the texture of the rain and the snow drawn without the particles of the gpu (rendering/common/precipitationtexture.h)

#include "rendering/common/precipitationtexture.h"

TEST_CASE("precipitation texture: the rain which turns to snow under the same clouds takes the texture of the snow")
{
	gfx::precipitation_texture texture;
	CHECK(texture.changed(1.5f, "rain:") == "fx/rain_medium");
	CHECK_FALSE(texture.changed(1.5f, "rain:").has_value());
	CHECK(texture.changed(1.5f, "snow:") == "fx/snow_medium");
	CHECK_FALSE(texture.changed(1.5f, "snow:").has_value());
	CHECK(texture.changed(1.5f, "rain:") == "fx/rain_medium");
}

TEST_CASE("precipitation texture: the density goes with the clouds")
{
	gfx::precipitation_texture texture;
	CHECK(texture.changed(1.1f, "snow:") == "fx/snow_light");
	CHECK(texture.changed(1.35f, "snow:") == "fx/snow_medium");
	CHECK(texture.changed(1.34f, "snow:") == "fx/snow_light");
	// nothing falls: the texture stays as it was
	CHECK_FALSE(texture.changed(1.5f, "overcast:").has_value());
	CHECK(texture.changed(1.5f, "snow:") == "fx/snow_medium");
}
