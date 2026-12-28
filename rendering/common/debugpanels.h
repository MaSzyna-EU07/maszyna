/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/lightblock.h"
#include "rendering/common/shadowfit.h"

#include <cstdint>
#include <string>

// the parts of the debug windows of the renderers (rendering/common/debugwindows.h) which both have alike, and the lines of the
// statistics which both write
namespace gfx
{

void HeadlightsPanel(HeadlightConfig &Config);

struct ClusterStats
{
	std::uint32_t indices{0};
	std::uint32_t overflow{0};
	std::uint32_t overflowpeak{0};
};
// the grid of the light clusters with the headlights in it and those left out; Stats: of the last culling read back, null for none yet
void LightClustersPanel(gl::cluster_ubs const &Grid, std::uint32_t Headlights, std::uint32_t Dropped, ClusterStats const *Stats);
void ContactShadowsPanel();

// the splits of the cascades of the sun shadows, fitted to the depth of the view or fixed; Mapsize: of a map, in texels, 0 for none
void SunShadowsPanel(shadow_fit::fit_state const &Fit, int Mapsize);
// a line for the statistics: where the cascades end and the size of a texel of their maps
std::string SunShadowsInfo(shadow_fit::fit_state const &Fit, int Mapsize);

// Info: the lines of the particles of the gpu, the first one empty
void ParticlesPanel(std::string const &Info);
void SunAndMoonPanel();
// Available: the images of the occlusion are there, made with it on at the start
void AmbientOcclusionPanel(bool Available);

// the culling of the instances; Multidraw: the multi draws can be used
void InstanceCullingPanel(bool Multidraw);
void GrassPanel();

} // namespace gfx
