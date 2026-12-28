/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/materialparams.h"

#include "model/material.h"
#include "model/Model3d.h"
#include "rendering/common/shadersource.h"
#include "rendering/common/stringmap.h"
#include "scene/scenenode.h"
#include "utilities/color.h"

#include <cstring>

namespace
{

// the colour a parameter of a material defaults to: one of the three, or Other for the parameters which take none of them
glm::vec4 defaultColour(gfx::shader_param_default const Parameter, glm::vec4 const &Ambient, glm::vec4 const &Diffuse, glm::vec4 const &Specular, glm::vec4 const &Other)
{
	switch (Parameter)
	{
	case gfx::shader_param_default::ambient:
		return Ambient;
	case gfx::shader_param_default::diffuse:
		return Diffuse;
	case gfx::shader_param_default::specular:
		return Specular;
	default:
		return Other;
	}
}

} // namespace

void gfx::SetMaterialParams(gl::model_ubs &Model, opengl_material const &Material, TSubModel const *Submodel, lighting_data const *Lighting, bool const Blending)
{
	std::memcpy(&Model.param[0], &Material.params[0], sizeof(Model.param));
	for (auto const &entry : Material.params_state)
	{
		glm::vec4 src(1.0f);
		// submodel-based parameters
		if (Submodel != nullptr)
		{
			src = defaultColour(entry.defaultparam, Submodel->f4Ambient, Submodel->f4Diffuse, Submodel->f4Specular, src);
		}
		if (Lighting != nullptr)
		{
			src = defaultColour(entry.defaultparam, Lighting->ambient, Lighting->diffuse, Lighting->specular, src);
		}
		// material-based parameters
		if (entry.defaultparam == shader_param_default::glossiness)
		{
			src = glm::vec4{Material.glossiness};
		}
		if (entry.size == 1)
		{
			// HACK: convert color to luminosity, if it's passed as single value
			src = glm::vec4{colors::RGBtoHSV(glm::vec3{src}).z};
		}
		for (std::size_t j = 0; j < entry.size; j++)
		{
			Model.param[entry.location][static_cast<glm::length_t>(entry.offset + j)] = src[static_cast<glm::length_t>(j)];
		}
	}
	if (Material.opacity.has_value())
	{
		Model.opacity = (Blending ? -Material.opacity.value() : Material.opacity.value());
	}
	else
	{
		Model.opacity = (Blending ? 0.0f : 0.5f);
	}
	Model.alpha_mult = (Submodel != nullptr ? Submodel->fVisible : 1.0f);
}

int gfx::PrepassClass(std::string_view const Name)
{
	static string_set const alphatested{"default",
	                                    "default_1",
	                                    "default_2",
	                                    "default_detail",
	                                    "default_specgloss",
	                                    "detail_normalmap",
	                                    "detail_normalmap_specgloss",
	                                    "normalmap",
	                                    "normalmap_specgloss",
	                                    "reflmap",
	                                    "reflmap_specgloss",
	                                    "shadowlessnormalmap",
	                                    "shadowlessnormalmap_specgloss",
	                                    "sunlessnormalmap",
	                                    "sunlessnormalmap_specgloss",
	                                    "trackblend",
	                                    "trackblend_normalmap",
	                                    "trackblend_specgloss",
	                                    "pbr",
	                                    "pbr_detail",
	                                    "pbr_coat",
	                                    "leaves"};
	static string_set const solid{"colored", "default_0", "terrain", "water", "water_specgloss", "invalid"};
	if (alphatested.contains(Name))
	{
		return 2;
	}
	return solid.contains(Name) ? 1 : 0;
}
