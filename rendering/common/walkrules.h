/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "scene/scene.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <limits>
#include <span>
#include <string>
#include <string_view>

// the rules of the walk of the scene (gfx::scene_walk) which need neither the walk nor a renderer, on their own so that they can be
// tested (tests/unit/test_walk_rules.cpp)

namespace gfx
{

// the crossfade of the levels of detail of a tree of TreeGenX (treegenx.lodfade, lod_fade.glsl) as a walk of its model goes
// through it: out, the walk of a band, whose submodels ending at Bound fade out; in, the walk of the instances fading in before
// Bound, drawn by the submodels starting there and only by them. none: the walk draws as it always did
enum class lod_fade_side
{
	none,
	out,
	in
};
struct lod_fade_walk
{
	lod_fade_side side{lod_fade_side::none};
	float bound{0.f}; // squared, as the levels are picked by
};
// the crossfade of the walk of a band of a model split by its sorted lod Bounds into Bounds.size() + 1 bands; the bands from
// Bounds.size() + 1 on are those of the instances fading in before the bound of the band they're in (Band - Bounds.size() - 1).
// none where the model doesn't crossfade (Fades)
inline lod_fade_walk Band_Lod_Fade(std::size_t const Band, std::span<float const> const Bounds, bool const Fades)
{
	if (false == Fades)
		return {};
	if (Band < Bounds.size())
		return {lod_fade_side::out, Bounds[Band]};
	if (auto const faded{Band - Bounds.size() - 1}; (Band > Bounds.size()) && (faded < Bounds.size()))
		return {lod_fade_side::in, Bounds[faded]};
	return {};
}

// the name of a texture or a material the way gfx_lights_hideglow lists it: lower case, with /, without the folder of the textures
// and without the extension
inline std::string GlowName(std::string_view const Name)
{
	auto name{ToLower(std::string{Name})};
	std::ranges::replace(name, '\\', '/');
	if (name.starts_with("textures/"))
	{
		name.erase(0, std::string_view{"textures/"}.size());
	}
	if (auto const dot{name.rfind('.')}; (dot != std::string::npos) && (name.find('/', dot) == std::string::npos))
	{
		name.erase(dot);
	}
	return name;
}

// whether the material named Name is one of the textures separated with | in List: the same name, or the end of it after a /
inline bool IsListedGlow(std::string_view const Name, std::string_view const List)
{
	std::size_t start{0};
	while (start <= List.size())
	{
		auto end{List.find('|', start)};
		if (end == std::string_view::npos)
		{
			end = List.size();
		}
		if (auto const entry{GlowName(List.substr(start, end - start))}; (false == entry.empty()) && ((Name == entry) || Name.ends_with("/" + entry)))
		{
			return true;
		}
		start = end + 1;
	}
	return false;
}

// bounds of the visible instances, for Bucket_Culled(): the centre of the box around their locations, and the spheres
// around it which hold the locations and the instances whole. the gpu leaves out the ones which aren't visible
inline void BoundRecords(scene::basic_cell::instance_bucket_cache &Cache, glm::dvec3 const &Origin)
{
	glm::dvec3 low { std::numeric_limits<double>::max() };
	glm::dvec3 high { std::numeric_limits<double>::lowest() };
	auto radiusmax { 0.f };
	auto keepsmall { false };
	for( auto const &record : Cache.records ) {
		if( ( record.flags & scene::basic_cell::instance_visible ) == 0 ) { continue; }
		keepsmall = keepsmall || ( ( record.flags & scene::basic_cell::instance_keep_small ) != 0 );
		glm::dvec3 const recordPlace { record.position };
		low = glm::min( low, recordPlace );
		high = glm::max( high, recordPlace );
		radiusmax = std::max( radiusmax, record.radius );
	}
	Cache.recordlocationradius = 0.f;
	Cache.recordradius = -1.f;
	Cache.recordradiusmax = radiusmax;
	Cache.recordkeepsmall = keepsmall;
	if( low.x <= high.x ) {
		auto const center { 0.5 * ( low + high ) };
		auto locationradius { 0.0 };
		auto radius { 0.0 };
		for( auto const &record : Cache.records ) {
			if( ( record.flags & scene::basic_cell::instance_visible ) == 0 ) { continue; }
			auto const distance { glm::length( glm::dvec3{ record.position } - center ) };
			locationradius = std::max( locationradius, distance );
			radius = std::max( radius, distance + record.radius );
		}
		Cache.recordcenter = Origin + center;
		Cache.recordlocationradius = static_cast<float>( locationradius );
		Cache.recordradius = static_cast<float>( radius );
	}
	else {
		Cache.recordcenter = Origin;
	}
}

} // namespace gfx
