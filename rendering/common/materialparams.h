/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "gl/ubo.h"

#include <string_view>

struct lighting_data;
struct opengl_material;
class TSubModel;

namespace gfx
{

// the parameters of Material in the model block, those left to their defaults from Submodel, Lighting (either may be null) and the
// material. Blending: it's drawn blended
void SetMaterialParams(gl::model_ubs &Model, opengl_material const &Material, TSubModel const *Submodel, lighting_data const *Lighting, bool Blending);

// which program of the depth prepass stands for the colour program of a material fetched by Name (mat_<name>.frag): 1 the one without
// the alpha test, for those which never discard a fragment; 2 the one with it, for those which test the alpha of the diffuse texture
// against the opacity (mat_default.frag and the like); 0 none, for any other (parallax, water, clouds, unknown): it's left out and
// writes its depth in the colour pass
int PrepassClass(std::string_view Name);

} // namespace gfx
