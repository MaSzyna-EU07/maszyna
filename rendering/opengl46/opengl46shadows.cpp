/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the cascades of the sun shadows: how they are laid out and what the shading reads them with

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/passprojection.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/color.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <array>
#include <iterator>
#include <optional>
#include <tuple>

// puts the empty shadow map in place of the shadow map
void opengl46_renderer::setup_shadow_empty_map()
{
    if( false == Global.gfx_shadowmap_enabled ) { return; }

    m_shadow_empty_tex->bind( gl::SHADOW_TEX );
}

// binds shadow map and updates shadow map uniform data
void opengl46_renderer::setup_shadow_bind_map()
{
    if( false == Global.gfx_shadowmap_enabled ) { return; }

    m_shadow_tex->bind(gl::SHADOW_TEX);

    for( std::size_t idx = 0; idx < m_shadowpass.size(); ++idx ) {
        auto const &camera { m_shadowpass[ idx ].pass_camera };
        scene_ubs.lightview[ idx ] = gfx::ShadowMapMatrix( camera.projection(), glm::mat3{ camera.modelview() }, camera.position(), m_renderpass.pass_camera );
    }
	scene_ubo->update(scene_ubs);
}

void opengl46_renderer::setup_shadow_color( glm::vec4 const &Shadowcolor ) {

    model_ubs.shadow_tone = glm::pow( Shadowcolor.x, 2.2f );
}

std::array<float, gl::MAX_CASCADES + 1> opengl46_renderer::Shadow_Fixed_Splits() const
{
	return gfx::shadow_fit::fixed_splits();
}

char const *opengl46_renderer::Shadow_Fit_Unavailable(viewport_config const &Viewport) const
{
	auto const shadowviews{std::ranges::count_if(m_viewports, [](auto const &View) { return View->shadow; })};
	return gfx::shadow_fit::unavailable((false == Global.gfx_skippipeline) && (Viewport.msaa_fb != nullptr), Viewport.shadow, static_cast<std::size_t>(shadowviews));
}

bool opengl46_renderer::Shadow_Fit(viewport_config const &Viewport, std::array<float, gl::MAX_CASCADES + 1> &Splits,
                                   std::array<std::optional<std::array<glm::vec3, 8>>, gl::MAX_CASCADES> &Areas)
{
	auto const *unavailable{Global.gfx_shadow_sdsm ? Shadow_Fit_Unavailable(Viewport) : nullptr};
	if (Global.gfx_shadow_sdsm && (unavailable == nullptr))
	{
		// takes in what came back
		m_shadowfit.take_newest();
	}
	return m_shadowfit.fit(m_framestamp, m_colorpass.pass_camera, unavailable, Splits, Areas, sunCascades.State());
}

void opengl46_renderer::renderShadowPass(viewport_config &vp)
{
	if (!simulation::is_ready)
		return;

	glDebug("rendermode::shadows");

	glEnable(GL_DEPTH_TEST);
	setup_drawing( false );

	glViewport(0, 0, m_shadowbuffersize, m_shadowbuffersize);
	auto csmstageboundaries { Shadow_Fixed_Splits() };
	gfx::SceneCamera const colorcamera { scene_ubs };
	// the cascades fitted to the depth of the view (gfx.shadow.sdsm) go between the distances of its pixels, each map
	// covering the area of the pixels its cascade takes
	std::array<std::optional<std::array<glm::vec3, 8>>, gl::MAX_CASCADES> fitareas;
	auto const fitted { Shadow_Fit( vp, csmstageboundaries, fitareas ) };
	scene_ubs.shadow_fit = glm::vec4{ fitted ? 1.f : 0.f, 0.f, Global.gfx_shadow_blend, 0.f };
	sunCascades.Begin( csmstageboundaries, m_colorpass.pass_camera.position(), gfx::MovingVehicles() );

	for( auto idx = 0; idx < m_shadowpass.size(); ++idx ) {

		// the pass is drawn for the main view only
		static constexpr std::array<char const *, 3> gpuparts{ "sun shadows 1", "sun shadows 2", "sun shadows 3" };
		static_assert( std::size( gpuparts ) == std::tuple_size_v<decltype( m_shadowpass )> );
		m_gputimeline.next( gpuparts[ idx ] );
		m_cputimeline.next( gpuparts[ idx ] );

		sunCascades.Cover( fitareas[ idx ] ? &( *fitareas[ idx ] ) : nullptr );
		// a far cascade keeps its scenery for a few frames, with the vehicles drawn over it in each (gfx.shadow.cascade.interval)
		auto const inparts { ( false == fitted ) && gfx::SunCascades::InParts( static_cast<std::size_t>( idx ) ) && ( shadowSceneryMap != nullptr ) && ( m_shadowcolor != colors::white ) };
		sunCascades.TakeCastersWithin( inparts ? sunCascades.Reach() : 0.f );
		// the map holds the end of the cascade before it too, which goes over into this one (gfx.shadow.blend)
		auto const blended { idx > 0 ? Global.gfx_shadow_blend : 0.f };
		setup_pass( vp, m_renderpass, rendermode::shadows, csmstageboundaries[ idx ] * ( 1.f - blended ), csmstageboundaries[ idx + 1 ] );
		sunCascades.Cover( nullptr );
		auto const csmstagezfar {
			(csmstageboundaries[ idx + 1 ])
		  + ( m_shadowpass.size() - idx ) }; // we can fairly safely add some extra padding in the early stages
		scene_ubs.cascade_end[ idx ] = csmstagezfar * csmstagezfar; // store squared to allow semi-optimized length2 comparisons in the shader
		// the scenery of an earlier frame stays while it holds the slice of the view: its pass stays the one it was drawn with, which
		// setup_shadow_bind_map() makes the matrix of its map of
		if( inparts && sunCascades.Keeps( static_cast<std::size_t>( idx ), m_framestamp, m_shadowpass[ idx ].pass_camera )
		 && gfx::CascadeVehicles{ sunCascades.MovedOff( static_cast<std::size_t>( idx ) ), m_shadowpass[ idx ].pass_camera, m_shadowbuffersize }.vehicles.empty() ) {
			m_renderpass = m_shadowpass[ idx ];
		}
		else {
			if( inparts ) { m_shadow_fb->attach( *shadowSceneryMap, GL_DEPTH_ATTACHMENT, idx - 1 ); }
			else { m_shadow_fb->attach( *m_shadow_tex, GL_DEPTH_ATTACHMENT, idx ); }
			m_shadow_fb->clear( GL_DEPTH_BUFFER_BIT );
			m_shadowpass[ idx ] = m_renderpass; // store pass config for reference in other stages
			sunCascades.Drawn( static_cast<std::size_t>( idx ), m_framestamp, inparts );

			shadowVehiclesApart = ( inparts ? &sunCascades.Apart( static_cast<std::size_t>( idx ) ) : nullptr );
			drawShadowCascade( idx );
			shadowVehiclesApart = nullptr;
		}
		if( inparts ) { drawCascadeVehicles( idx ); }
	}
	gl::framebuffer::unbind();
	colorcamera.PutBack( scene_ubs );
	scene_ubo->update( scene_ubs );

	glDebug("rendermode::shadows end");
}

// the map of a cascade drawn in parts, made of its kept scenery with the vehicles where they are now
void opengl46_renderer::drawCascadeVehicles( int const idx )
{
	gfx::CascadeVehicles const vehicles { sunCascades.Apart( static_cast<std::size_t>( idx ) ), m_shadowpass[ idx ].pass_camera, m_shadowbuffersize };
	auto const refreshed { sunCascades.Refresh( static_cast<std::size_t>( idx ), vehicles.area, m_shadowbuffersize ) };
	if( refreshed.Empty() ) { return; }

	glCopyImageSubData( shadowSceneryMap->id, GL_TEXTURE_2D_ARRAY, 0, refreshed.corner.x, refreshed.corner.y, idx - 1,
	                    m_shadow_tex->id, GL_TEXTURE_2D_ARRAY, 0, refreshed.corner.x, refreshed.corner.y, idx, refreshed.size.x, refreshed.size.y, 1 );
	m_shadow_fb->attach( *m_shadow_tex, GL_DEPTH_ATTACHMENT, idx );
	setupCascadeDraw();
	for( auto *vehicle : vehicles.vehicles ) {
		Render( vehicle );
	}
}

void opengl46_renderer::setupCascadeDraw()
{
	setup_matrices();
	scene_ubs.projection = OpenGLMatrices.data( GL_PROJECTION );
	// the rotation of the camera of this pass (the sun's): the shaders which put the model in the world (mat_vat.vert, the
	// moment of the animation of every one of the people from its turn) see the same turn as in the color pass
	gfx::SetSceneCamera( scene_ubs, m_renderpass.pass_camera );
	scene_ubo->update( scene_ubs );
}

void opengl46_renderer::drawShadowCascade( int const idx )
{
	setupCascadeDraw();
	if( m_shadowcolor == colors::white ) { return; }

	m_shadowcascade = idx;
	Render( simulation::Region );
	m_shadowcascade = -1;
	if( idx > 0 ) { return; } // render cab only in the closest csm stage
	if( !FreeFlyModeFlag && Global.render_cab && ( simulation::Train != nullptr ) ) {
		Render_cab( simulation::Train->Dynamic(), 0.0f, false );
		Render_cab( simulation::Train->Dynamic(), 0.0f, true );
	}
}
