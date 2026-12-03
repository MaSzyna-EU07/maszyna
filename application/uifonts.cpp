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

namespace ui_fonts
{

bool language_uses_cjk(std::string_view const Language)
{
	// zh, and zh_CN, zh-TW... the ones written so: only chinese has a translation (lang/zh.po) and a font (fonts/NotoSansSC-Regular.ttf)
	if (Language.size() < 2)
		return false;
	auto const lower = [](char const c) { return static_cast<char>((c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c); };
	if (lower(Language[0]) != 'z' || lower(Language[1]) != 'h')
		return false;
	return Language.size() == 2 || Language[2] == '_' || Language[2] == '-';
}

cjk_glyphs cjk_glyphs_for(std::string_view const Language, float const Size)
{
	if (false == language_uses_cjk(Language))
		return cjk_glyphs::none;
	return Size <= full_cjk_max_size ? cjk_glyphs::full : cjk_glyphs::common;
}

} // namespace ui_fonts
