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
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <limits>
#include <optional>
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

// m of snow on a track from which its rails are buried: the heads stand so high over the sleepers. snow_drift.comp and
// snow_settle.comp have the same number
inline constexpr double RAILS_STAND{0.17};

// whether the rails of a track of Length are drawn as buried in the snow. a train going along the track has cleared a part of it
// (Partly), and the mark is one for the whole track: then the places along it which are Seen decide, all of them buried, and with
// both kinds seen the rails are left as they are. SnowAt: the depth at a distance along the track, m
template <typename Reading, typename Seeing>
bool RailsBuried(double const Length, bool const Partly, Reading const &SnowAt, Seeing const &Seen)
{
	if (false == Partly)
		return SnowAt(0.5 * Length) > RAILS_STAND;
	auto const steps{std::clamp(static_cast<int>(Length / 25.0), 2, 80)};
	auto buried{false};
	for (int step = 0; step <= steps; ++step)
	{
		auto const distance{Length * step / steps};
		if (false == Seen(distance))
			continue;
		if (SnowAt(distance) <= RAILS_STAND)
			return false;
		buried = true;
	}
	return buried;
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

// the reflections draw the simpler shapes of far things, as if everything was this much farther, metres
inline constexpr int reflectionFidelityOffset { 250 };

// which instances of the models a pass draws by their distance and their size. the distances are squared; those the levels of detail go
// by are divided by the squared zoom and by the distance factor, but for the reflections, which ignore both and have a range of their own
struct InstanceLimits
{
	bool reflections { false };
	bool lightpoints { false }; // models with light points are drawn however small they are (scene_walk::Keeps_Light_Points())
	glm::dvec3 viewer { 0.0 }; // the distances are measured from it: the camera of the pass, the real one for the shadows
	float drawrange { 0.f }; // of the pass, metres
	float castersize { 0.f }; // the smaller ones cast no shadow of the sun (scene_walk::Shadow_Caster_Radius())

	// the draw range is in metres: its square times this is the limit to compare the distances with
	double DrawLimitScale() const
	{
		return reflections ? 1.0 : 1.0 / static_cast<double>( Global.fDistanceFactor );
	}
	// the distance an instance at Location is drawn at, none past the range of the reflections
	std::optional<double> SquareDistance( glm::dvec3 const &Location ) const
	{
		if( false == reflections ) {
			return glm::length2( ( Location - viewer ) / (double)Global.ZoomFactor ) / Global.fDistanceFactor;
		}
		auto const distancesquared { glm::length2( Location - viewer ) };
		// NOTE: arbitrary draw range limit
		if( distancesquared > Global.reflectiontune.range_instances * Global.reflectiontune.range_instances ) { return std::nullopt; }
		// TBD, TODO: bind offset value with setting variable?
		return distancesquared + sq( reflectionFidelityOffset );
	}
	// whether an instance seen from Rangemin to Rangemax (squared) is drawn at Distancesquared
	bool InRange( double const Distancesquared, double const Rangemin, double const Rangemax ) const
	{
		if( ( Distancesquared < Rangemin ) || ( Distancesquared >= Rangemax ) ) { return false; }
		// crude way to reject early items too far to affect the output (mostly relevant for shadow passes)
		return false == ( Distancesquared > sq( drawrange + 250 ) * DrawLimitScale() );
	}
	// whether an instance of Radius is large enough to be noticed at Distancesquared, and for a texel or two of the map of a cascade
	// of the sun shadows. Lightpoints: its model has light points, for whose lamps it's kept
	bool LargeEnough( double const Distancesquared, float const Radius, bool const Lightpoints ) const
	{
		if( auto const radiussquared { Radius * Radius }; ( radiussquared * Global.ZoomFactor / Distancesquared < 0.003 * 0.003 ) && ( false == ( Lightpoints && lightpoints ) ) ) { return false; }
		return false == ( Radius < castersize );
	}
	// whether none of the visible instances of a bucket can pass the tests above, by the bounds of their records (BoundRecords()): the
	// tests are made with the nearest location and the largest instance of the bucket, with a margin for the single precision of the
	// records and of the gpu, so they leave out only buckets which would be left out whole
	bool BucketCulled( scene::basic_cell::instance_bucket_cache const &Cache ) const
	{
		auto const slack { 1.001 };
		auto const margin { 0.5 }; // metres
		auto const nearest { std::max( 0.0, glm::length( Cache.recordcenter - viewer ) - ( slack * Cache.recordlocationradius + margin ) ) };
		auto const zoom { static_cast<double>( Global.ZoomFactor ) };
		auto const scaledsquared { nearest * nearest * ( reflections ? 1.0 : 1.0 / ( zoom * zoom * static_cast<double>( Global.fDistanceFactor ) ) ) };
		if( reflections && ( scaledsquared > slack * sq( static_cast<double>( Global.reflectiontune.range_instances ) ) ) ) { return true; }
		auto const distancesquared { scaledsquared + ( reflections ? sq( static_cast<double>( reflectionFidelityOffset ) ) : 0.0 ) };
		if( distancesquared >= slack * Cache.rangesquared ) { return true; }
		if( distancesquared > slack * sq( static_cast<double>( drawrange ) + 250.0 ) * DrawLimitScale() ) { return true; }
		if( Cache.recordkeepsmall ) { return false; }
		// the largest instance at the nearest location takes the largest part of the view
		if( auto const radiusmax { static_cast<double>( Cache.recordradiusmax ) }; ( radiusmax * radiusmax * zoom * slack < 0.003 * 0.003 * distancesquared ) && ( false == ( Cache.recordlightpoints && lightpoints ) ) ) { return true; }
		// all of them too small to cast a sun shadow
		return Cache.recordradiusmax * static_cast<float>( slack ) < castersize;
	}
};

} // namespace gfx
