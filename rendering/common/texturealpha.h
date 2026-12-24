/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <span>

namespace gfx
{

// how the texels of a texture's data are laid out: rgba (or bgra) bytes, or the 4x4 blocks of the compressed formats
enum class alpha_layout
{
	rgba8,
	bc1,
	bc2,
	bc3,
	bc7
};

// the alpha the alpha test of the shadow maps (alphashadowmap.frag) keeps for sure: it discards below a half, and this leaves a
// margin for the decoders and the filtering of the gpus (136/255, the 8/15 of the 4 bit alpha of bc2)
constexpr std::uint8_t alpha_test_kept{136};

// whether every texel of Data (the levels of the texture one after another, whole blocks) decodes to an alpha of at least
// alpha_test_kept. the filtering only mixes texels, so the alpha test then keeps every fragment, and a program without the test
// draws the same depth. the compressed blocks are checked by what they can decode to, so the answer errs on the side of a
// translucent texture
bool texels_pass_alpha_test(alpha_layout Layout, std::span<std::uint8_t const> Data);

// whether the alpha test of the depth prepass of a material of this opacity (depthprepass_alpha.frag: it discards below the opacity
// and 1/255) keeps every texel of a texture which passes the test of the shadow maps: only up to alpha_test_kept. above it the colour
// pass discards texels the prepass would draw the depth of without its test
constexpr bool PrepassKeepsKeptAlpha(float const Opacity)
{
	return Opacity + 1.f / 255.f <= static_cast<float>(alpha_test_kept) / 255.f;
}

} // namespace gfx
