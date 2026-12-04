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

// the font size above which a font gets the common ideographs only: the area of the glyphs grows with its square
inline constexpr float full_cjk_max_size{26.f};

// the CJK glyphs a font of the size gets with the language
cjk_glyphs cjk_glyphs_for(std::string_view Language, float Size);

} // namespace ui_fonts
