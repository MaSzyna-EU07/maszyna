#include "stdafx.h"

#include "doctest.h"

#include "application/uifonts.h"

TEST_CASE("ui fonts: only chinese is written with the CJK glyphs")
{
	CHECK(ui_fonts::language_uses_cjk("zh"));
	CHECK(ui_fonts::language_uses_cjk("ZH"));
	CHECK(ui_fonts::language_uses_cjk("zh_CN"));
	CHECK(ui_fonts::language_uses_cjk("zh-TW"));
	for (auto const *language : {"pl", "en", "cz", "hu", "de", "", "z", "zhx", "xzh", "pl_zh"})
		CHECK_FALSE(ui_fonts::language_uses_cjk(language));
}

TEST_CASE("ui fonts: a latin language gets no CJK glyphs, whatever the size")
{
	for (auto const size : {8.f, 13.f, ui_fonts::full_cjk_max_size, 48.f})
	{
		CHECK(ui_fonts::cjk_glyphs_for("pl", size) == ui_fonts::cjk_glyphs::latinOnly);
		CHECK(ui_fonts::cjk_glyphs_for("en", size) == ui_fonts::cjk_glyphs::latinOnly);
	}
}

TEST_CASE("ui fonts: chinese gets the whole set in the fonts of the panels, the common ideographs in a large one")
{
	CHECK(ui_fonts::cjk_glyphs_for("zh", 13.f) == ui_fonts::cjk_glyphs::full);
	CHECK(ui_fonts::cjk_glyphs_for("zh", ui_fonts::full_cjk_max_size) == ui_fonts::cjk_glyphs::full);
	CHECK(ui_fonts::cjk_glyphs_for("zh", ui_fonts::full_cjk_max_size + 1.f) == ui_fonts::cjk_glyphs::common);
	// the font of the loading screen
	CHECK(ui_fonts::cjk_glyphs_for("zh", 48.f) == ui_fonts::cjk_glyphs::common);
}

TEST_CASE("ui fonts: the raster scale is the whole number of pixels to a point, 1 to 2")
{
	CHECK(ui_fonts::RasterScale(1600, 1600) == 1.f);
	CHECK(ui_fonts::RasterScale(1600, 3200) == 2.f);
	// a ratio between two whole numbers is rounded up: imgui truncates the size of a font to whole pixels
	CHECK(ui_fonts::RasterScale(1600, 2000) == 2.f);
	CHECK(ui_fonts::RasterScale(1600, 2400) == 2.f);
	// at most 2
	CHECK(ui_fonts::RasterScale(1000, 3000) == 2.f);
	// a window or a framebuffer without a size (minimized)
	CHECK(ui_fonts::RasterScale(0, 3200) == 1.f);
	CHECK(ui_fonts::RasterScale(1600, 0) == 1.f);
	CHECK(ui_fonts::RasterScale(-1, -1) == 1.f);
}

TEST_CASE("ui fonts: the raster scale never costs a font its CJK glyphs")
{
	// 13 px at 2 is 26 px, the last size with the whole set
	CHECK(ui_fonts::RasterScaleKeepingGlyphs("zh", 13.f, 2.f) == 2.f);
	// 14 px at 2 is 28 px: the common ideographs only, so the font stays at 1
	CHECK(ui_fonts::RasterScaleKeepingGlyphs("zh", 14.f, 2.f) == 1.f);
	CHECK(ui_fonts::RasterScaleKeepingGlyphs("pl", 14.f, 2.f) == 2.f);
	CHECK(ui_fonts::RasterScaleKeepingGlyphs("zh", 14.f, 1.f) == 1.f);
	// a font already past the limit gets the same set at any scale
	CHECK(ui_fonts::RasterScaleKeepingGlyphs("zh", 30.f, 2.f) == 2.f);
}
