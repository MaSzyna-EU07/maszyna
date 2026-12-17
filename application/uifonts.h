/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string_view>

namespace ui_fonts
{

// the chinese, japanese and korean glyphs a font of the interface gets past the latin ones. they come from the CJK fonts in
// fonts/, merged into the latin font, and take most of the font atlas: with the whole set of about 21000 ideographs in the
// two fonts of the panels and in the 48 px one of the loading screen it is 4096x8192 (128 MB) instead of 512x1024, built in
// over a second
enum class cjk_glyphs
{
	latinOnly, // a language written in the latin script: no CJK glyphs
	full, // the whole set the CJK font has, for any text the interface may show
	common, // the 2500 common ideographs and the texts of the translation, for a font too large for the whole set
};

// whether the texts of the language (Global.asLang, the name of its file in lang/) are written with CJK glyphs
bool language_uses_cjk(std::string_view Language);

// the font size above which a font gets the common ideographs only (at the raster scale of a Retina display the 13 px font of the
// panels is rasterized at 26 px, the last size that gets the whole set): the area of the glyphs grows with its square
inline constexpr float full_cjk_max_size{26.f};

// the whole number of pixels of the framebuffer to a point of the window, for the size the glyphs are rasterized at: 1 where a
// point is a pixel, 2 on a Retina display (a ratio between them, as the 1.25 of a Wayland display, is rounded up: imgui truncates
// the size of a font to whole pixels, which at a ratio of 1.5 would show a 13 point font at 12.67). at most 2: the area of the
// glyphs grows with the square of the scale, so with the chinese glyphs the atlas is about four times as large at 2 as at 1 (the
// estimate above is for 1), and it holds only because full_cjk_max_size leaves the 48 px font of the loading screen with the
// common ideographs. a size of 0 or less gives 1
float RasterScale(int windowWidth, int framebufferWidth);

// the raster scale to use for the fonts of the panels of the size in the language: the scale, unless rasterizing at it would give the
// font a smaller set of CJK glyphs than the size itself does (chinese at 14 px and a scale of 2: 28 px is above full_cjk_max_size),
// then 1. the text stays stretched but complete, as it was before the fonts were rasterized at the pixel size
float RasterScaleKeepingGlyphs(std::string_view language, float size, float scale);

// the CJK glyphs a font of the size gets with the language
cjk_glyphs cjk_glyphs_for(std::string_view Language, float Size);

} // namespace ui_fonts
