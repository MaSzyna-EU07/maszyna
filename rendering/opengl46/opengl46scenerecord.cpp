/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the depth pass of the whole scene and the record of the walk it makes for the colour pass (gfx.depthprepass.replay)

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/texturealpha.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <tuple>

// depth of the whole opaque scene of the colour pass, before its colour. the same walk as the colour pass makes (the cab drawn
// early, then the region), so the same things are seen at the same levels of detail; the programs of the depth prepass draw
// them (Bind_Material(), draw()), with the depth a little farther than the surface like the prepass of the instances, so the
// colour pass, which tests and writes its depth as usual, passes where it's the same surface. the gpu culling of the
// instances runs here, against the same depth as without this pass, and the colour pass draws what it recorded
void opengl46_renderer::Render_Scene_Depth( glm::mat4 const &Future, bool const Contactonly )
{
	auto const cpustart { std::chrono::steady_clock::now() };
	m_scenedepthtimer.begin();
	auto const colourstats { m_renderpass.draw_stats };
	m_renderpass.draw_stats = {};

	m_scenedepthpass = true;
	m_scenedepthskip = true;
	setup_drawing( false );
	::glColorMask( GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE );
	::glEnable( GL_POLYGON_OFFSET_FILL );
	::glPolygonOffset( -1.f, -1.f );

	m_scenereplayed = Global.gfx_depthprepass_replay;
	if( m_scenereplayed ) {
		// the walk of the colour pass, recorded: the same steps as in renderOpaqueWalk(), the shadow tone of the cab lamp included
		m_scenerecording = true;
		m_scenedraws.clear();
		m_scenechunks.clear();
		m_scenegeometry.clear();
		m_sceneheaders.clear();
		std::memcpy( m_sceneheaders.emplace_back().data(), &light_data, std::tuple_size_v<light_header> );
		m_sceneflushed = 0;
		m_scenematerial = null_handle;
		m_scenesubmodel = nullptr;
		m_sceneseed = TSubModel::iVariantSeed;
		m_scenevariant = 0;
		m_sceneprepassdraws = 0;
		m_sceneprepasscalls = 0;
		m_scenebeyondreach = 0;
		// the contact shadows alone need the depth only within their reach: a ray of a pixel there runs up to their length
		// towards the light, and a surface counts as in its way up to 0.3 m and 4 pixels behind it (see contact_shadow()).
		// past that the colour pass draws with no depth before it, as without the depth pass. the cursor of the editor reads
		// the depth of the ground anywhere
		m_scenedepthreach = ( Contactonly && ( false == EditorModeFlag ) );
		if( m_scenedepthreach ) {
			auto const reach { Global.gfx_contactshadows_range + Global.gfx_contactshadows_length };
			auto const scale { scene_ubs.projection[ 1 ][ 1 ] };
			auto const height { ( m_current_viewport != nullptr ? m_current_viewport->height : Global.gfx_framebuffer_height ) };
			auto const pixel { ( ( scale > 0.f ) && ( height > 0 ) ) ? 2.f * reach / ( scale * static_cast<float>( height ) ) : reach };
			m_scenedepthlimit = reach + 0.3f + 4.f * pixel + 1.f;
		}

		if( ( false == FreeFlyModeFlag ) && ( Global.Overcast <= 1.0f ) && ( Global.render_cab ) && ( simulation::Train != nullptr ) ) {
			model_ubs.future = m_cabfuture;
			auto const *vehicle { simulation::Train->Dynamic() };
			if( auto const lit { gfx::CabShadowColour( *vehicle, m_shadowcolor, m_cablamplit ) }; lit.has_value() ) {
				setup_shadow_color( *lit );
			}
			Render_cab( vehicle, vehicle->InteriorLightLevel, false );
		}
		setup_shadow_color( m_shadowcolor );
		model_ubs.future = Future;
		Render( simulation::Region );
		// the depth of what's left
		Render_Scene_Prepass();
		m_scenerecording = false;
		m_scenerecorded = true;
		m_scenerecordedparts = static_cast<std::uint32_t>( m_scenechunks.size() );
	}
	else {
		// the cab first, also in the rain: the colour pass draws it after the rain then (the rain inside it hidden), but with its depth
		// here nothing the cab hides is shaded by the opaque pass
		if( ( false == FreeFlyModeFlag ) && ( Global.render_cab ) && ( simulation::Train != nullptr ) ) {
			model_ubs.future = m_cabfuture;
			auto const *vehicle { simulation::Train->Dynamic() };
			Render_cab( vehicle, vehicle->InteriorLightLevel, false );
		}
		model_ubs.future = Future;
		Render( simulation::Region );
	}

	::glDisable( GL_POLYGON_OFFSET_FILL );
	::glColorMask( GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE );
	m_scenedepthpass = false;
	m_scenedepthskip = true;
	m_scenedepthdrawn = true;

	m_scenedepthstats = m_renderpass.draw_stats;
	m_renderpass.draw_stats = colourstats;
	if( m_scenereplayed ) {
		// the walk was the one of the colour pass, which counts it
		m_renderpass.draw_stats += m_scenedepthstats;
	}
	m_scenedepthtimer.end();
	m_scenedepthcputime = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - cpustart ).count();
}

void opengl46_renderer::setSceneDrawClass( scene_draw &Draw )
{
	// what the depth pass leaves out, as Bind_Material() and draw() do without the record (V41): the blended draws, those of
	// negative opacity, of materials the depth programs can't stand for, and the ones with the alpha test without a texture
	Draw.prepassclass = 0;
	Draw.prepasstexture = null_handle;
	if( ( false == m_blendingenabled ) && ( model_ubs.opacity >= 0.f ) ) {
		Draw.prepassclass = Prepass_Class( m_scenematerial );
		if( Draw.prepassclass == 2 ) {
			// the diffuse texture of the colour pass, the same choice as Bind_Material() makes
			auto const &material { m_materials.material( m_scenematerial ) };
			auto const &textures { material.texture_variants.empty() ? material.textures : material.GetTextures( m_scenevariant ) };
			Draw.prepasstexture = textures[ 0 ];
			if( Draw.prepasstexture == null_handle ) {
				Draw.prepassclass = 0;
			}
			else if( Texture_Passes_Alpha_Test( Draw.prepasstexture ) && gfx::PrepassKeepsKeptAlpha( model_ubs.opacity ) ) {
				// the same depth without the test (Prepass_Draw_Class())
				Draw.prepassclass = 1;
				Draw.prepasstexture = null_handle;
			}
		}
	}
}

bool opengl46_renderer::sceneChunkDepth( scene_draw const &Draw, gfx::geometry_handle const &Geometry, float const Scale )
{
	if( Draw.prepassclass == 0 ) { return false; }
	// the program of the prepass doesn't size points, and lines aren't surfaces
	if( auto const type { m_geometry.type( Geometry ) }; ( type != GL_TRIANGLES ) && ( type != GL_TRIANGLE_STRIP ) && ( type != GL_TRIANGLE_FAN ) ) { return false; }
	if( m_scenedepthreach && ( Draw.instancecount == 0 ) ) {
		auto const &sphere { Chunk_Sphere( Geometry ) };
		if( sphere.w >= 0.f ) {
			auto const centre { glm::vec3{ Draw.ubs.modelview * glm::vec4{ glm::vec3{ sphere }, 1.f } } };
			if( glm::length( centre ) - sphere.w * Scale > m_scenedepthlimit ) {
				++m_scenebeyondreach;
				return false;
			}
		}
	}
	return true;
}

void opengl46_renderer::Record_Scene_Draw( std::span<gfx::geometry_handle const> const Chunks, bool const Batch )
{
	auto const index { static_cast<std::uint32_t>( m_scenedraws.size() ) };
	auto &draw { m_scenedraws.emplace_back() };
	draw.ubs = model_ubs;
	draw.material = m_scenematerial;
	draw.submodel = m_scenesubmodel;
	draw.seed = m_sceneseed;
	draw.variant = m_scenevariant;
	draw.chunkfirst = static_cast<std::uint32_t>( m_scenechunks.size() );
	draw.chunkcount = static_cast<std::uint32_t>( Chunks.size() );
	// a batch is drawn without instances, as Draw_Geometry() draws it
	draw.instancecount = ( Batch ? 0 : static_cast<std::uint32_t>( m_current_instance_count ) );
	draw.instancebase = ( draw.instancecount > 0 ? m_current_instance_base : 0 );
	draw.instancebuffer = ( draw.instancecount > 0 ? m_instancestream->buffer() : 0 );
	draw.header = static_cast<std::uint32_t>( m_sceneheaders.size() - 1 );
	draw.blending = m_blendingenabled;
	draw.batch = Batch;
	draw.twosided = m_twosided;
	setSceneDrawClass( draw );
	// the sphere of a chunk of a draw which isn't instanced, in the view: centre and the radius scaled with the model
	glm::mat3 const rotationscale { draw.ubs.modelview };
	auto const scale { std::sqrt( std::max( { glm::length2( rotationscale[ 0 ] ), glm::length2( rotationscale[ 1 ] ), glm::length2( rotationscale[ 2 ] ) } ) ) };
	for( auto const &geometry : Chunks ) {
		m_scenechunks.push_back( { geometry, index, sceneChunkDepth( draw, geometry, scale ) } );
		m_scenegeometry.push_back( geometry );
	}
}

void opengl46_renderer::Render_Scene_Prepass()
{
	auto const end { m_scenechunks.size() };
	if( m_sceneflushed >= end ) { return; }

	gatherScenePrepass();
	m_sceneflushed = end;
	if( m_sceneprepassitems.empty() ) { return; }
	std::ranges::sort(
		m_sceneprepassitems,
		[]( scene_prepass_item const &Left, scene_prepass_item const &Right ) { return Left.tie() < Right.tie(); } );

	auto const multidraw { ( m_drawblockstream != nullptr ) && ( m_scenecommandstream != nullptr ) };
	GLuint const frameinstances { m_instancestream->buffer() };
	GLuint boundinstances { frameinstances };
	if( multidraw ) {
		drawScenePrepassMulti( boundinstances );
	}
	else {
		drawScenePrepass( boundinstances );
	}
	Two_Sided( false );
	if( boundinstances != frameinstances ) {
		Bind_Instance_Stream();
	}
}

// the chunks the depth is drawn for, from those the depth pass didn't go through yet (m_sceneflushed)
void opengl46_renderer::gatherScenePrepass()
{
	// the chunks the depth is drawn for, in runs of the same program, texture of the alpha test, bank, primitive and instance
	// buffer. the depth doesn't depend on the order of the draws; within a bank the chunks keep the order of the walk
	m_sceneprepassitems.clear();
	for( auto chunkindex { m_sceneflushed }; chunkindex < m_scenechunks.size(); ++chunkindex ) {
		auto const &chunk { m_scenechunks[ chunkindex ] };
		if( false == chunk.depth ) { continue; }
		auto const &draw { m_scenedraws[ chunk.draw ] };
		gfx::indirect_source source;
		if( false == m_geometry.indirect_source( chunk.geometry, source ) ) { continue; }
		auto &item { m_sceneprepassitems.emplace_back() };
		item.prepassclass = draw.prepassclass;
		item.texture = ( draw.prepassclass == 2 ? draw.prepasstexture : null_handle );
		// the buffers the geometry lies in, shared by many banks
		item.bank = m_geometry.draw_group( chunk.geometry );
		item.type = source.type;
		item.indexed = ( source.indexed ? 1u : 0u );
		item.instancebuffer = draw.instancebuffer;
		item.twosided = draw.twosided;
		item.chunk = static_cast<std::uint32_t>( chunkindex );
		// count, instances, first, base vertex (the base instance of an array draw), base instance
		auto const instances { std::max<std::uint32_t>( draw.instancecount, 1 ) };
		item.command = {
			source.count,
			instances,
			source.first,
			( source.indexed ? static_cast<std::uint32_t>( source.basevertex ) : draw.instancebase ),
			( source.indexed ? draw.instancebase : 0u ),
			0, item.indexed, 0 };
	}
}

std::size_t opengl46_renderer::scenePrepassRunEnd( std::size_t const First ) const
{
	auto const &item { m_sceneprepassitems[ First ] };
	auto last { First + 1 };
	while( ( last < m_sceneprepassitems.size() ) && item.sameRun( m_sceneprepassitems[ last ] ) ) {
		++last;
	}
	return last;
}

bool opengl46_renderer::bindScenePrepassItem( scene_prepass_item const &item, bool const Multidraw, int &boundclass, GLuint &boundinstances )
{
	if( ( item.prepassclass == 2 ) && ( false == m_textures.mark_as_used( item.texture ).bind( 0 ) ) ) {
		// a texture which isn't there (yet) would leave the one bound before to the alpha test
		return false;
	}
	if( item.prepassclass != boundclass ) {
		auto const &plain { Multidraw ? m_prepass_multidraw_shader : m_prepass_shader };
		auto const &alpha { Multidraw ? m_prepass_alpha_multidraw_shader : m_prepass_alpha_shader };
		( item.prepassclass == 2 ? alpha : plain )->bind();
		boundclass = item.prepassclass;
	}
	// a draw which isn't instanced reads the identity at the start of any of the buffers
	if( ( item.instancebuffer != 0 ) && ( item.instancebuffer != boundinstances ) ) {
		::glBindBuffersBase( GL_SHADER_STORAGE_BUFFER, gl::INSTANCE_SSBO_BINDING, 1, &item.instancebuffer );
		boundinstances = item.instancebuffer;
	}
	Two_Sided( item.twosided );
	return true;
}

void opengl46_renderer::drawScenePrepassMulti( GLuint &boundinstances )
{
	auto const count { m_sceneprepassitems.size() };
	// the model blocks and the commands of all of them go to the buffers of the frame at once, a run is one call
	m_sceneprepassblocks.clear();
	m_sceneprepasscommands.clear();
	for( auto const &item : m_sceneprepassitems ) {
		m_sceneprepassblocks.push_back( m_scenedraws[ m_scenechunks[ item.chunk ].draw ].ubs );
		m_sceneprepasscommands.push_back( item.command );
	}
	auto const blockoffset { m_drawblockstream->push( m_sceneprepassblocks.data(), static_cast<GLsizeiptr>( count * sizeof( gl::model_ubs ) ) ) };
	GLuint const blockbuffer { m_drawblockstream->buffer() };
	auto const commandoffset { m_scenecommandstream->push( m_sceneprepasscommands.data(), static_cast<GLsizeiptr>( count * sizeof( gl::instance_draw_command ) ) ) };
	::glBindBuffer( GL_DRAW_INDIRECT_BUFFER, m_scenecommandstream->buffer() );
	auto boundclass { 0 };
	for( std::size_t first = 0; first < count; ) {
		auto const &item { m_sceneprepassitems[ first ] };
		auto const last { scenePrepassRunEnd( first ) };
		auto const drawcount { last - first };
		auto const run { first };
		first = last;
		if( false == bindScenePrepassItem( item, true, boundclass, boundinstances ) ) { continue; }
		GLintptr const offset { blockoffset + static_cast<GLintptr>( run * sizeof( gl::model_ubs ) ) };
		GLsizeiptr const size { static_cast<GLsizeiptr>( drawcount * sizeof( gl::model_ubs ) ) };
		::glBindBuffersRange( GL_SHADER_STORAGE_BUFFER, gl::MODEL_DRAW_SSBO_BINDING, 1, &blockbuffer, &offset, &size );
		m_geometry.draw_indirect_multi(
			m_scenechunks[ item.chunk ].geometry,
			commandoffset + static_cast<std::intptr_t>( run * sizeof( gl::instance_draw_command ) ),
			static_cast<std::uint32_t>( drawcount ),
			sizeof( gl::instance_draw_command ) );
		m_sceneprepassdraws += static_cast<std::uint32_t>( drawcount );
		++m_sceneprepasscalls;
	}
	::glBindBuffer( GL_DRAW_INDIRECT_BUFFER, 0 );
}

void opengl46_renderer::drawScenePrepass( GLuint &boundinstances )
{
	auto const count { m_sceneprepassitems.size() };
	// one by one, with the model block of each draw, as without the record
	auto const walkubs { model_ubs };
	auto boundclass { 0 };
	auto drawn { false };
	for( std::size_t first = 0; first < count; ) {
		auto const &item { m_sceneprepassitems[ first ] };
		auto const last { scenePrepassRunEnd( first ) };
		auto const run { first };
		first = last;
		if( false == bindScenePrepassItem( item, false, boundclass, boundinstances ) ) { continue; }
		for( auto index { run }; index < last; ++index ) {
			auto const &chunk { m_scenechunks[ m_sceneprepassitems[ index ].chunk ] };
			auto const &draw { m_scenedraws[ chunk.draw ] };
			model_ubs = draw.ubs;
			model_ubo->update( model_ubs );
			if( draw.instancecount > 0 ) {
				m_geometry.draw_instanced( chunk.geometry, draw.instancecount, draw.instancebase );
			}
			else {
				m_geometry.draw( chunk.geometry );
			}
			++m_sceneprepassdraws;
			++m_sceneprepasscalls;
			drawn = true;
		}
	}
	// the walk goes on with its own state
	model_ubs = walkubs;
	if( drawn ) {
		model_ubo->update( model_ubs );
	}
}

void opengl46_renderer::useSceneHeader( std::uint32_t const Header, std::uint32_t &Current )
{
	if( Header != Current ) {
		light_ssbo->update( m_sceneheaders[ Header ].data(), 0, std::tuple_size_v<light_header> );
		Current = Header;
	}
}

void opengl46_renderer::drawSceneGeometry( scene_draw const &Draw, GLuint &Boundinstances )
{
	auto const *chunks { m_scenegeometry.data() + Draw.chunkfirst };
	if( Draw.instancecount > 0 ) {
		if( Draw.instancebuffer != Boundinstances ) {
			::glBindBuffersBase( GL_SHADER_STORAGE_BUFFER, gl::INSTANCE_SSBO_BINDING, 1, &Draw.instancebuffer );
			Boundinstances = Draw.instancebuffer;
		}
		m_geometry.draw_instanced( chunks[ 0 ], Draw.instancecount, Draw.instancebase );
	}
	else if( Draw.batch ) {
		m_geometry.draw_batch( chunks, chunks + Draw.chunkcount );
	}
	else {
		m_geometry.draw( chunks[ 0 ] );
	}
}

void opengl46_renderer::Render_Scene_Colour()
{
	// what the walk left behind, which the passes after this one go on with
	auto const walkubs { model_ubs };
	auto const walkseed { TSubModel::iVariantSeed };

	// the light buffer has the header the walk began with (it uploaded none while recording)
	std::uint32_t header { 0 };
	auto blending { false };
	auto bound { false };
	material_handle boundmaterial { null_handle };
	std::uint32_t boundvariant { 0 };
	GLuint const frameinstances { m_instancestream->buffer() };
	GLuint boundinstances { frameinstances };
	for( auto const &draw : m_scenedraws ) {
		if( draw.instances ) {
			// the instances culled in the walk, where the colour pass would draw them
			if( blending ) {
				setup_drawing( false );
				blending = false;
			}
			useSceneHeader( draw.header, header );
			if( m_indirectcolourpending ) {
				Render_Instances_Indirect_Pending();
			}
			// they bind their own programs, textures and the instance buffer of the frame
			bound = false;
			boundinstances = m_instancestream->buffer();
			continue;
		}
		useSceneHeader( draw.header, header );
		if( draw.blending != blending ) {
			// the transparency hack of submodels faded out
			setup_drawing( draw.blending );
			blending = draw.blending;
		}
		if( ( false == bound ) || ( draw.material != boundmaterial ) || ( draw.variant != boundvariant ) ) {
			// the textures of the variant follow from the seed of the vehicle and the submodel
			TSubModel::iVariantSeed = draw.seed;
			Bind_Material( draw.material, draw.submodel );
			bound = true;
			boundmaterial = draw.material;
			boundvariant = draw.variant;
		}
		model_ubs = draw.ubs;
		model_ubo->update( model_ubs );
		Two_Sided( draw.twosided );
		drawSceneGeometry( draw, boundinstances );
	}
	Two_Sided( false );
	if( blending ) {
		setup_drawing( false );
	}
	if( header + 1 != m_sceneheaders.size() ) {
		// the header the walk ended with
		light_ssbo->update( m_sceneheaders.back().data(), 0, std::tuple_size_v<light_header> );
	}
	if( boundinstances != m_instancestream->buffer() ) {
		Bind_Instance_Stream();
	}
	model_ubs = walkubs;
	TSubModel::iVariantSeed = walkseed;
}

bool opengl46_renderer::Scene_Depth_Draws( gfx::geometry_handle const &Geometry ) const
{
	if( m_scenedepthskip ) { return false; }
	// the program of the prepass doesn't size points, and lines aren't surfaces
	auto const type { m_geometry.type( Geometry ) };
	return ( ( type == GL_TRIANGLES ) || ( type == GL_TRIANGLE_STRIP ) || ( type == GL_TRIANGLE_FAN ) );
}
