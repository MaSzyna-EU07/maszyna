/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the instances drawn from the result of the gpu culling (opengl46_instance_cull): their draws recorded and drawn indirectly

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/texturealpha.h"
#include "utilities/Globals.h"

#include <chrono>
#include <cstdint>

texture_handle opengl46_renderer::Indirect_Shadow_Texture( material_handle const Material ) const
{
	auto const texture { gfx::scene_walk::Indirect_Shadow_Texture( Material ) };
	return ( Texture_Passes_Alpha_Test( texture ) ? null_handle : texture );
}

bool opengl46_renderer::setupOcclusion( opengl46_instance_cull::occlusion_setup &Occlusion )
{
	auto const *viewport { m_current_viewport };
	auto const useocclusion {
		Global.gfx_gpucull_occlusion
		&& ( false == Global.gfx_skippipeline )
		&& ( viewport != nullptr )
		&& ( viewport->msaa_fb != nullptr ) };
	if( useocclusion ) {
		m_hiz.build( viewport->msaa_fb->Handle(), viewport->width, viewport->height );
		Occlusion.pyramid = m_hiz.texture();
		Occlusion.size = m_hiz.size();
		Occlusion.levels = m_hiz.levels();
		Occlusion.screen = glm::vec2{ m_hiz.source_size() };
		Occlusion.projection = OpenGLMatrices.data( GL_PROJECTION );
	}
	return useocclusion;
}

double &opengl46_renderer::drawSeenInstances( bool const Depthfirst, indirect_counts &Prepasscounts, indirect_counts &Colourcounts )
{
	if( Depthfirst ) {
		Prepasscounts += Render_Instances_Indirect_Prepass( opengl46_instance_cull::command_set::first, m_prepassfirsttimer );
		return m_cullparts.depth;
	}
	Colourcounts += Render_Instances_Indirect_Colour( opengl46_instance_cull::command_set::first );
	return m_cullparts.colour;
}

void opengl46_renderer::countInstanceDraws( indirect_counts const &Prepasscounts, indirect_counts &Colourcounts, opengl46_instance_cull::command_set const Colourset )
{
	if( m_scenedepthpass ) {
		// the colour pass takes the draws from here, and counts them
		m_indirectcolourpending = true;
		m_indirectcolourset = Colourset;
		m_indirectcoloursleepers = m_sleeperspass;
		m_indirectcolourmodels = m_modelspass;
		if( m_scenerecording ) {
			// where the colour pass, which draws the record, draws them, in the light the walk had here
			auto &marker { m_scenedraws.emplace_back() };
			marker.instances = true;
			marker.header = static_cast<std::uint32_t>( m_sceneheaders.size() - 1 );
		}
		m_renderpass.draw_stats.drawcalls += static_cast<int>( Prepasscounts.calls );
		Colourcounts.draws = static_cast<std::uint32_t>( m_indirectdraws.size() );
	}
	else {
		m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>( Colourcounts.calls );
		m_renderpass.draw_stats.drawcalls += static_cast<int>( Prepasscounts.calls );
		// the count of the frame the gpu reported last
		m_renderpass.draw_stats.instances += static_cast<int>( m_instancecull.last_count() );
		m_renderpass.draw_stats.models += static_cast<int>( m_instancecull.last_count() );
	}
}

// draws the instances queued in the pass from the result of the gpu culling.
// the submodel trees are walked the way Render_Instanced() walks them, once per lod band of each group, but the walk only
// records the draws (draw() and Bind_Material() note what they would do, see m_indirectrecording): the instances of a band
// are known only on the gpu, so each draw becomes an indirect draw command whose instances the gpu fills in.
// bands no instance of the group can fall in, by the distance of the cells which hold them, are left out
void opengl46_renderer::Render_Instances_Indirect()
{
	auto const cpustart { std::chrono::steady_clock::now() };
	auto const *viewport { m_current_viewport };
	// the cpu time of the parts, for the panel
	auto partstart { cpustart };
	auto const part = [ &partstart ]( double &Part ) {
		auto const now { std::chrono::steady_clock::now() };
		Part += std::chrono::duration<double, std::milli>( now - partstart ).count();
		partstart = now; };
	m_cullparts = {};

	if( m_scenerecording ) {
		// the depth of what the recorded walk of the depth pass of the scene went through so far, for the occlusion test
		// and for the depth of the instances to be tested against
		Render_Scene_Prepass();
	}
	part( m_cullparts.scenedepth );
	// occlusion test against the depth drawn so far in the pass: cab, terrain, shapes, tracks, vehicles, other models
	opengl46_instance_cull::occlusion_setup occlusion;
	auto const useocclusion { setupOcclusion( occlusion ) };
	part( m_cullparts.pyramid );
	// in two phases the instances seen in the previous frame are drawn first, and the others are tested against a pyramid
	// made again with their depth in it (not in wireframe, which doesn't draw surfaces)
	m_instancecull.dispatch(
		OpenGLMatrices.data( GL_MODELVIEW ),
		( useocclusion ? &occlusion : nullptr ),
		( Global.gfx_gpucull_occlusion_instances && ( false == Global.bWireFrame ) ) );
	part( m_cullparts.culling );

	// the draws, recorded while the gpu culls
	Record_Indirect_Draws( m_instancecull );
	part( m_cullparts.record );

	using command_set = opengl46_instance_cull::command_set;
	// two phases only with the occlusion test, which needs the viewport
	auto const twophase { useocclusion && m_instancecull.two_phase() };
	auto const draws { false == m_indirectdraws.empty() };
	// the depth comes first in the depth pass of the whole scene, which has its state set and leaves the colour to the colour
	// pass (m_indirectcolourpending), and with the depth prepass of the instances: the colour pass shades only what stays in
	// view. the depth goes a little farther than the surface, so the colour pass, which tests and writes its depth as usual,
	// is sure to pass where it's the same
	auto const depthfirst { m_scenedepthpass || ( Global.gfx_depthprepass && ( false == Global.bWireFrame ) ) };
	indirect_counts prepasscounts;
	indirect_counts colourcounts;
	auto colourset { command_set::first };
	if( twophase ) {
		if( draws ) {
			// the instances seen in the previous frame, then the pyramid again, with them in it
			m_instancecull.bind_draw();
			part( drawSeenInstances( depthfirst, prepasscounts, colourcounts ) );
			m_hiz.build( viewport->msaa_fb->Handle(), viewport->width, viewport->height, true );
			occlusion.pyramid = m_hiz.texture();
			part( m_cullparts.pyramid );
		}
		// the others are tested against it; with no draws the instances are only marked for the next frame
		m_instancecull.dispatch_second( occlusion );
		colourset = ( depthfirst ? command_set::all : command_set::second );
		part( m_cullparts.culling );
	}
	if( draws ) {
		m_instancecull.bind_draw();
		if( depthfirst ) {
			prepasscounts += Render_Instances_Indirect_Prepass( ( twophase ? command_set::second : command_set::first ), m_prepasstimer );
			part( m_cullparts.depth );
		}
		if( false == m_scenedepthpass ) {
			colourcounts += Render_Instances_Indirect_Colour( colourset );
		}
		::glBindBuffer( GL_DRAW_INDIRECT_BUFFER, 0 );
		Bind_Instance_Stream();
		part( m_cullparts.colour );
	}
	countInstanceDraws( prepasscounts, colourcounts, colourset );
	m_instancecull.draw_result(
		colourcounts.draws,
		prepasscounts.draws,
		colourcounts.calls,
		prepasscounts.calls,
		std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - cpustart ).count() );
}

// draws the instances of a pass other than the main view from the result of its gpu culling (m_passcull): the culling of the
// pass with its own camera, no occlusion test, the draws recorded the same way, then drawn once with the programs the pass
// draws with on the cpu
void opengl46_renderer::Render_Instances_Indirect_Pass()
{
	auto const cpustart { std::chrono::steady_clock::now() };
	auto &cull { Pass_Cull() };
	cull.dispatch( OpenGLMatrices.data( GL_MODELVIEW ) );
	Record_Indirect_Draws( cull );

	using command_set = opengl46_instance_cull::command_set;
	indirect_counts counts;
	if( false == m_indirectdraws.empty() ) {
		cull.bind_draw();
		counts = (
			m_renderpass.draw_mode == rendermode::shadows ?
				Render_Instances_Indirect_Shadow( command_set::first ) :
				Render_Instances_Indirect_Colour( command_set::first ) );
		::glBindBuffer( GL_DRAW_INDIRECT_BUFFER, 0 );
		Bind_Instance_Stream();
	}
	m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>( counts.calls );
	// the count of the frame the gpu reported last
	m_renderpass.draw_stats.instances += static_cast<int>( cull.last_count() );
	m_renderpass.draw_stats.models += static_cast<int>( cull.last_count() );
	cull.draw_result( counts.draws, 0, counts.calls, 0, std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - cpustart ).count() );
}

void opengl46_renderer::Record_Indirect_Draws( opengl46_instance_cull &Cull )
{
	m_indirectcull = &Cull;
	// the cascades of the sun shadows share the walks
	auto const cascade {
		( &Cull >= m_shadowcull.data() )
		&& ( &Cull < m_shadowcull.data() + m_shadowcull.size() ) };
	Walk_Indirect_Draws( Cull, cascade );
	auto const orderstart { std::chrono::steady_clock::now() };

	// with multi draws the draws with the same state follow one another, and their model blocks are in a buffer the programs
	// of the multi draws read them from. the order goes into the commands, so it comes first
	m_indirectmultidraw = ( Global.gfx_gpucull_multidraw && ( m_drawblockstream != nullptr ) );
	if( m_indirectmultidraw && ( false == m_indirectdraws.empty() ) ) {
		Order_Indirect_Draws();
		Upload_Indirect_Blocks();
	}

	Cull.fill_commands( m_indirectcommands );
	m_walkcounts.ordertime += std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - orderstart ).count();
}

opengl46_renderer::indirect_counts opengl46_renderer::Render_Instances_Indirect_Prepass( opengl46_instance_cull::command_set const Set, gl::gpu_timer &Timer )
{
	if( m_scenedepthpass ) {
		return Render_Instances_Indirect_Depth( Set );
	}
	Timer.begin();
	setup_drawing( false );
	::glColorMask( GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE );
	::glEnable( GL_POLYGON_OFFSET_FILL );
	::glPolygonOffset( -1.f, -1.f );
	auto const counts { Render_Instances_Indirect_Depth( Set ) };
	::glDisable( GL_POLYGON_OFFSET_FILL );
	::glColorMask( GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE );
	Timer.end();
	return counts;
}

// the class of the prepass program which draws a recorded draw (Prepass_Class()), 0 for none, with the diffuse texture of the alpha
// test for class 2. a texture every texel of which passes the test goes to the program without it (Texture_Passes_Alpha_Test()), where
// the opacity of the material doesn't test above what that keeps (gfx::PrepassKeepsKeptAlpha())
int opengl46_renderer::Prepass_Draw_Class( indirect_draw const &Draw, texture_handle &Texture )
{
	Texture = null_handle;
	if( ( Draw.blending ) || ( Draw.ubs.opacity < 0.f ) ) { return 0; }
	if( ( Draw.type != GL_TRIANGLES ) && ( Draw.type != GL_TRIANGLE_STRIP ) && ( Draw.type != GL_TRIANGLE_FAN ) ) { return 0; }
	if( auto const prepassclass { Prepass_Class( Draw.material ) }; prepassclass != 2 ) { return prepassclass; }
	// the diffuse texture of the colour pass, the same choice as Bind_Material() makes
	auto const &material { m_materials.material( Draw.material ) };
	auto const &textures {
		material.texture_variants.empty() ?
			material.textures :
			material.GetTextures( TSubModel::VariantId( Draw.submodel ) ) };
	if( textures[ 0 ] == null_handle ) { return 0; }
	if( Texture_Passes_Alpha_Test( textures[ 0 ] ) && gfx::PrepassKeepsKeptAlpha( Draw.ubs.opacity ) ) { return 1; }
	Texture = textures[ 0 ];
	return 2;
}

std::size_t opengl46_renderer::indirectDepthRunEnd( std::size_t const First, int const Prepassclass, texture_handle const Texture )
{
	// the draws which follow in the same bank and of the same primitive, with the same texture for the alpha test.
	// the material doesn't matter to the depth
	auto const count { m_indirectdraws.size() };
	auto const &draw { m_indirectdraws[ First ] };
	auto last { First + 1 };
	texture_handle othertexture;
	while( ( last < count )
		&& ( m_indirectdraws[ last ].group == draw.group )
		&& ( m_indirectdraws[ last ].type == draw.type )
		&& ( m_indirectdraws[ last ].twosided == draw.twosided )
		&& ( m_indirectcommands[ last ].indexed == m_indirectcommands[ First ].indexed )
		&& ( Prepass_Draw_Class( m_indirectdraws[ last ], othertexture ) == Prepassclass )
		&& ( othertexture == Texture ) ) {
		++last;
	}
	return last;
}

void opengl46_renderer::drawIndirectRun( opengl46_instance_cull::command_set const Set, std::size_t const First, std::size_t const Last, indirect_counts &Counts )
{
	auto const drawcount { static_cast<std::uint32_t>( Last - First ) };
	Bind_Indirect_Blocks( First, drawcount );
	m_geometry.draw_indirect_multi( m_indirectdraws[ First ].geometry, m_indirectcull->draw_command_offset( Set, First ), drawcount, sizeof( gl::instance_draw_command ) );
	Counts.draws += drawcount;
}

opengl46_renderer::indirect_counts opengl46_renderer::drawIndirectDepthClass( opengl46_instance_cull::command_set const Set, int const Prepassclass )
{
	indirect_counts counts;
	auto const count { m_indirectdraws.size() };
	auto &program { Prepassclass == 1 ? *m_prepass_shader : *m_prepass_alpha_shader };
	auto *const classprogram { Prepassclass == 1 ? m_prepass_multidraw_shader.get() : m_prepass_alpha_multidraw_shader.get() };
	auto *multidrawprogram { m_indirectmultidraw ? classprogram : nullptr };
	auto bound { false };
	for( std::size_t index = 0; index < count; ) {
		auto const &draw { m_indirectdraws[ index ] };
		// whether the prepass of the class draws the draw, and with which diffuse texture (class 2)
		texture_handle texture;
		if( Prepass_Draw_Class( draw, texture ) != Prepassclass ) {
			++index;
			continue;
		}
		// a texture which isn't there (yet) would leave the one bound before to the alpha test. the draw is left to the colour
		// pass, which tests and writes its depth as usual
		if( ( Prepassclass == 2 ) && ( false == m_textures.mark_as_used( texture ).bind( 0 ) ) ) {
			++index;
			continue;
		}
		Two_Sided( draw.twosided );
		if( multidrawprogram != nullptr ) {
			auto const last { indirectDepthRunEnd( index, Prepassclass, texture ) };
			if( false == bound ) {
				multidrawprogram->bind();
				bound = true;
			}
			drawIndirectRun( Set, index, last, counts );
			++counts.calls;
			index = last;
			continue;
		}
		if( false == bound ) {
			program.bind();
			bound = true;
		}
		model_ubs = draw.ubs;
		model_ubo->update( model_ubs );
		m_geometry.draw_indirect( draw.geometry, m_indirectcull->draw_command_offset( Set, index ) );
		++counts.draws;
		++counts.calls;
		++index;
	}
	return counts;
}

opengl46_renderer::indirect_counts opengl46_renderer::Render_Instances_Indirect_Depth( opengl46_instance_cull::command_set const Set )
{
	// the draws were recorded with the seed of scenery models and sleepers, 0 (TAnimModel::RaPrepare()); vehicles drawn since
	// leave their own, which would pick other texture variants than those the draws were recorded and ordered with
	TSubModel::iVariantSeed = 0;
	indirect_counts counts;
	// the walk goes on with its own model block: what a recorded draw leaves in it (the emission of a lit lamp) would light the
	// tracks and the shapes the walk draws next
	auto const walkubs { model_ubs };
	// the draws without the alpha test first, then the ones with it, one program each
	for( auto prepassclass = 1; prepassclass <= 2; ++prepassclass ) {
		counts += drawIndirectDepthClass( Set, prepassclass );
	}
	Two_Sided( false );
	model_ubs = walkubs;
	if( counts.calls > 0 ) {
		model_ubo->update( model_ubs );
	}
	return counts;
}

opengl46_renderer::indirect_counts opengl46_renderer::Render_Instances_Indirect_Colour( opengl46_instance_cull::command_set const Set )
{
	// as in Render_Instances_Indirect_Depth(): the seed the draws were recorded with
	TSubModel::iVariantSeed = 0;
	indirect_counts counts;
	auto const count { m_indirectdraws.size() };
	for( std::size_t index = 0; index < count; ) {
		auto const &draw { m_indirectdraws[ index ] };
		auto const *multidrawprogram { m_indirectmultidraw ? Multidraw_Program( Indirect_Program( draw.material ) ) : nullptr };
		if( draw.blending ) { setup_drawing( true ); }
		Two_Sided( draw.twosided );
		if( multidrawprogram != nullptr ) {
			// the draws which follow with the same state, in one call
			auto last { index + 1 };
			while( ( last < count ) && Indirect_Mergeable( index, last ) ) {
				++last;
			}
			m_bindmultidraw = true;
			Bind_Material( draw.material, draw.submodel );
			m_bindmultidraw = false;
			auto const drawcount { static_cast<std::uint32_t>( last - index ) };
			Bind_Indirect_Blocks( index, drawcount );
			m_geometry.draw_indirect_multi( draw.geometry, m_indirectcull->draw_command_offset( Set, index ), drawcount, sizeof( gl::instance_draw_command ) );
			counts.draws += drawcount;
			index = last;
		}
		else {
			Bind_Material( draw.material, draw.submodel );
			model_ubs = draw.ubs;
			model_ubo->update( model_ubs );
			m_geometry.draw_indirect( draw.geometry, m_indirectcull->draw_command_offset( Set, index ) );
			++counts.draws;
			++index;
		}
		++counts.calls;
		if( draw.blending ) { setup_drawing( false ); }
	}
	Two_Sided( false );
	if( m_indirectmultidraw && ( count > 0 ) ) {
		// the model block the draws made one by one leave behind
		model_ubs = m_indirectdraws.back().ubs;
		model_ubo->update( model_ubs );
	}
	model_ubs.emission = 0.0f;
	return counts;
}

// the materials with a vertex shader of their own are drawn one by one, with it (Bind_Material_Shadow())
bool opengl46_renderer::ownVertexShadow( material_handle const Material )
{
	return ( false == m_cubeshadows ) && ( Material_Shadow_Program( Material, Indirect_Shadow_Texture( Material ) != null_handle ) != nullptr );
}

gl::program *opengl46_renderer::shadowMultidrawProgram( bool const Alphatest )
{
	if( m_cubeshadows ) { return m_localshadows.multidraw_program( Alphatest ); }
	return Alphatest ? m_alpha_shadow_multidraw_shader.get() : m_shadow_multidraw_shader.get();
}

std::size_t opengl46_renderer::indirectShadowRunEnd( std::size_t const First, texture_handle const Texture )
{
	// the draws which follow in the same bank and of the same primitive, with the same texture for the alpha test
	auto const count { m_indirectdraws.size() };
	auto const &draw { m_indirectdraws[ First ] };
	auto last { First + 1 };
	while( ( last < count )
		&& ( m_indirectdraws[ last ].group == draw.group )
		&& ( m_indirectdraws[ last ].type == draw.type )
		&& ( m_indirectdraws[ last ].twosided == draw.twosided )
		&& ( m_indirectcommands[ last ].indexed == m_indirectcommands[ First ].indexed )
		&& ( Indirect_Shadow_Texture( m_indirectdraws[ last ].material ) == Texture )
		&& ( false == ownVertexShadow( m_indirectdraws[ last ].material ) ) ) {
		++last;
	}
	return last;
}

opengl46_renderer::indirect_counts opengl46_renderer::Render_Instances_Indirect_Shadow( opengl46_instance_cull::command_set const Set )
{
	// the walk goes on with its own model block, as after Render_Instances_Indirect_Depth()
	auto const walkubs { model_ubs };
	indirect_counts counts;
	auto const count { m_indirectdraws.size() };
	for( std::size_t index = 0; index < count; ) {
		auto const &draw { m_indirectdraws[ index ] };
		auto const texture { Indirect_Shadow_Texture( draw.material ) };
		if( ( texture != null_handle ) && ( false == m_textures.mark_as_used( texture ).bind( 0 ) ) ) {
			// a texture which isn't there (yet) would leave the one bound before to the alpha test; no shadow until it is
			++index;
			continue;
		}
		Two_Sided( draw.twosided );
		if( auto *multidrawprogram { ( m_indirectmultidraw && ( false == ownVertexShadow( draw.material ) ) ) ? shadowMultidrawProgram( texture != null_handle ) : nullptr };
			multidrawprogram != nullptr ) {
			auto const last { indirectShadowRunEnd( index, texture ) };
			multidrawprogram->bind();
			drawIndirectRun( Set, index, last, counts );
			index = last;
		}
		else {
			// the block of the draw first: Bind_Material_Shadow() puts the params of the material in it, for the materials which
			// read them in their vertex shader
			model_ubs = draw.ubs;
			Bind_Material_Shadow( draw.material );
			model_ubo->update( model_ubs );
			m_geometry.draw_indirect( draw.geometry, m_indirectcull->draw_command_offset( Set, index ) );
			++counts.draws;
			++index;
		}
		++counts.calls;
	}
	Two_Sided( false );
	model_ubs = walkubs;
	if( count > 0 ) {
		model_ubo->update( model_ubs );
	}
	return counts;
}

void opengl46_renderer::Upload_Indirect_Blocks()
{
	m_indirectblocks.clear();
	for( auto const &draw : m_indirectdraws ) {
		m_indirectblocks.push_back( draw.ubs );
	}
	m_indirectblockoffset = m_drawblockstream->push( m_indirectblocks.data(), static_cast<GLsizeiptr>( m_indirectblocks.size() * sizeof( gl::model_ubs ) ) );
	m_indirectblockbuffer = m_drawblockstream->buffer();
	m_indirectblockgeneration = m_drawblockstream->generation();
}

void opengl46_renderer::Bind_Indirect_Blocks( std::size_t const First, std::size_t const Count )
{
	if( m_drawblockstream->generation() != m_indirectblockgeneration ) {
		// the buffer the blocks went to was replaced since (it shouldn't, the draws are recorded once a frame)
		Upload_Indirect_Blocks();
	}
	GLuint const buffer { m_indirectblockbuffer };
	GLintptr const offset { m_indirectblockoffset + static_cast<GLintptr>( First * sizeof( gl::model_ubs ) ) };
	GLsizeiptr const size { static_cast<GLsizeiptr>( Count * sizeof( gl::model_ubs ) ) };
	// the plural form leaves the general GL_SHADER_STORAGE_BUFFER binding alone, as gl::ssbo does
	::glBindBuffersRange( GL_SHADER_STORAGE_BUFFER, gl::MODEL_DRAW_SSBO_BINDING, 1, &buffer, &offset, &size );
}

void opengl46_renderer::Render_Instances_Indirect_Pending()
{
	m_indirectcolourpending = false;
	indirect_counts colourcounts;
	if( false == m_indirectdraws.empty() ) {
		auto const cpustart { std::chrono::steady_clock::now() };
		m_indirectcull = &m_instancecull;
		m_instancecull.bind_draw();
		colourcounts = Render_Instances_Indirect_Colour( m_indirectcolourset );
		::glBindBuffer( GL_DRAW_INDIRECT_BUFFER, 0 );
		Bind_Instance_Stream();
		m_cullparts.colour += std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - cpustart ).count();
		m_instancecull.draw_result(
			colourcounts.draws,
			m_instancecull.prepass_draws(),
			colourcounts.calls,
			m_instancecull.prepass_calls(),
			m_instancecull.cpu_time() + std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - cpustart ).count() );
	}
	m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>( colourcounts.calls );
	m_renderpass.draw_stats.instances += static_cast<int>( m_instancecull.last_count() );
	m_renderpass.draw_stats.models += static_cast<int>( m_instancecull.last_count() );
}
