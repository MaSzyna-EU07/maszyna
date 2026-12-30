/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/renderer.h"
#include "utilities/utilities.h"

namespace scene
{

// what the geometry has to know of the diffuse texture of its material
struct DiffuseTexture
{
	bool clampS{false}; // texture coordinates are kept off the edges of the texture
	bool clampT{false};
	// the rest of the old 'problend' system: a texture with '@' in its name and with an alpha channel is translucent, any other opaque
	bool translucent{false};
};

// none of it for no material, and for a material without a diffuse texture
inline DiffuseTexture DiffuseTextureOf(material_handle const Material)
{
	auto const handle{Material != null_handle ? GfxRenderer->Material(Material)->GetTexture(0) : null_handle};
	if (handle == null_handle)
	{
		return {};
	}
	auto const &texture{GfxRenderer->Texture(handle)};
	return {contains(texture.get_traits(), 's'), contains(texture.get_traits(), 't'), contains(texture.get_name(), '@') && texture.get_has_alpha()};
}

} // namespace scene
