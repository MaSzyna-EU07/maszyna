/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/uifonts.h"

#include <algorithm>
#include <cmath>

namespace ui_fonts
{

bool language_uses_cjk(std::string_view const Language)
{
	// zh, and zh_CN, zh-TW... the ones written so: only chinese has a translation (lang/zh.po) and a font (fonts/NotoSansSC-Regular.ttf)
	if (Language.size() < 2)
		return false;
	if (auto const lower = [](char const c) { return static_cast<char>((c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c); };
	    lower(Language[0]) != 'z' || lower(Language[1]) != 'h')
		return false;
	return Language.size() == 2 || Language[2] == '_' || Language[2] == '-';
}

float RasterScale(int const windowWidth, int const framebufferWidth)
{
	if ((windowWidth <= 0) || (framebufferWidth <= 0))
		return 1.f;
	auto const ratio{static_cast<float>(framebufferWidth) / static_cast<float>(windowWidth)};
	return std::clamp(std::ceil(ratio), 1.f, 2.f);
}

float RasterScaleKeepingGlyphs(std::string_view const language, float const size, float const scale)
{
	return cjk_glyphs_for(language, size * scale) == cjk_glyphs_for(language, size) ? scale : 1.f;
}

cjk_glyphs cjk_glyphs_for(std::string_view const Language, float const Size)
{
	using enum cjk_glyphs;
	if (false == language_uses_cjk(Language))
		return latinOnly;
	return Size <= full_cjk_max_size ? full : common;
}

} // namespace ui_fonts
