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
