/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <utility>

#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

#include "model/Model3d.h"
#include "rendering/renderer.h"

// the triangles of the submodels of a model laid out by their texture coordinates: what the maps of the glasses of a cab
// (gfx::windscreen_water) and the masks of the wipers worked out from the rubbers (gfx::wiper_rubber) are laid from
namespace gfx
{

// calls visit for every submodel of the branch, its children and its siblings
template <typename Visit> void VisitSubmodels(TSubModel *submodel, Visit &&visit)
{
	while (submodel != nullptr)
	{
		visit(submodel);
		VisitSubmodels(submodel->ChildGet(), visit);
		submodel = submodel->NextGet();
	}
}

// the vertices of a submodel, wherever they are kept
inline vertex_array const &SubmodelVertices(TSubModel const *submodel)
{
	return (submodel->m_geometry.handle != null_handle ? GfxRenderer->Vertices(submodel->m_geometry.handle) : submodel->Vertices);
}

// the transformation of a submodel to the space of the model, at rest
inline glm::mat4 SubmodelTransform(TSubModel const *submodel)
{
	float4x4 matrix;
	submodel->ParentMatrix(&matrix);
	return glm::make_mat4(matrix.readArray());
}

// calls visit(positions, uvs) for every triangle of a submodel: the places of its corners, put through the matrix transformof() gives, and their
// texture coordinates. nothing for a submodel of other primitives, or with fewer than 3 vertices; a triangle with an index past
// the vertices is skipped
template <typename Transform, typename Visit> void ForEachTriangle(TSubModel const *submodel, Transform &&transformof, Visit &&visit)
{
	if (submodel->eType != GL_TRIANGLES)
	{
		return;
	}
	auto const &vertices{SubmodelVertices(submodel)};
	if (vertices.size() < 3)
	{
		return;
	}
	glm::mat4 const transform{transformof()};
	index_array const *indices{nullptr};
	if ((submodel->m_geometry.handle != null_handle) && (submodel->m_geometry.index_count > 0))
	{
		indices = &GfxRenderer->Indices(submodel->m_geometry.handle);
	}
	else if (false == submodel->Indices.empty())
	{
		indices = &submodel->Indices;
	}
	auto const count{indices != nullptr ? indices->size() : vertices.size()};
	for (std::size_t first = 0; first + 2 < count; first += 3)
	{
		std::array<glm::vec3, 3> positions;
		std::array<glm::vec2, 3> uvs;
		bool valid{true};
		for (std::size_t corner = 0; corner < 3; ++corner)
		{
			auto const index{indices != nullptr ? static_cast<std::size_t>((*indices)[first + corner]) : first + corner};
			if (index >= vertices.size())
			{
				valid = false;
				break;
			}
			positions[corner] = glm::vec3{transform * glm::vec4{vertices[index].position, 1.f}};
			uvs[corner] = vertices[index].texture;
		}
		if (valid)
		{
			visit(positions, uvs);
		}
	}
}

// the same for a submodel drawn with material, in the space of the model; nothing for one of another material
template <typename Visit> void ForEachUvTriangle(TSubModel const *submodel, material_handle const material, Visit &&visit)
{
	if (submodel->m_material == material)
	{
		ForEachTriangle(submodel, [submodel] { return SubmodelTransform(submodel); }, std::forward<Visit>(visit));
	}
}

} // namespace gfx
