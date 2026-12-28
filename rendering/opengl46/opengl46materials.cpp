/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the materials, the textures and the programs of the opengl renderer

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/materialparams.h"
#include "rendering/common/shadersource.h"
#include "rendering/common/texturealpha.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// material methods
material_handle opengl46_renderer::Fetch_Material(std::string const &Filename, bool const Loadnow)
{

	return m_materials.create(Filename, Loadnow);
}

material_handle opengl46_renderer::Matte_Material(material_handle const Material)
{

	return m_materials.create_matte(Material);
}

material_handle opengl46_renderer::Tinted_Material(material_handle const Material, glm::vec3 const &Colour)
{

	return m_materials.create_tinted(Material, Colour);
}

material_handle opengl46_renderer::Blend_Material(material_handle const Material, std::array<material_handle, 3> const &Others)
{
	return m_materials.create_blend(Material, Others);
}

bool opengl46_renderer::Blendable_Material(material_handle const Material)
{
	return m_materials.blendable(Material);
}

std::string opengl46_renderer::Shader_Name(std::shared_ptr<gfx::shader_program> const &Program) const
{
	for (auto const &[name, program] : m_shaders)
		if (program == Program)
			return name;
	return {};
}

std::shared_ptr<gfx::shader_program> opengl46_renderer::Fetch_Shader(const std::string &name)
{
	if (auto it = m_shaders.find(name); it == m_shaders.end())
	{
		gl::shader fragment("mat_" + name + ".frag");
		std::shared_ptr<gl::program> program;
		using shader_list = std::vector<std::reference_wrapper<gl::shader const>>;
		// a material can move its vertices in a vertex shader of its own, mat_<name>.vert (people animated by textures,
		// mat_vat.vert), the others take the common one
		if (std::filesystem::exists(gfx::ShaderSourcePath(gfx::shader_api::opengl46, "mat_" + name + ".vert")))
		{
			gl::shader vertex("mat_" + name + ".vert");
			program = std::make_shared<gl::program>(shader_list{fragment, vertex});
			m_ownvertexprograms.insert(program.get());
		}
		else
		{
			program = std::make_shared<gl::program>(shader_list{fragment, *m_vertex_shader});
		}
		m_shaders.try_emplace(name, program);
		// the variant for the multi draws of the instances, made now rather than when the instances first come into view
		if ((Global.gfx_gpucull == 1) && Global.gfx_gpucull_multidraw)
			Multidraw_Program(program.get());
	}

	return m_shaders[name];
}

void opengl46_renderer::Bind_Material( material_handle const Material, TSubModel const *sm, lighting_data const *lighting )
{
	if (Material == null_handle)
	{
		if (Material != m_invalid_material)
			Bind_Material(m_invalid_material);
		return;
	}

	auto const &material { m_materials.material( Material ) };

	if( false == material.is_good ) {
		// use failure indicator instead
		if( Material != m_invalid_material ) {
			Bind_Material( m_invalid_material );
		}
		return;
	}

	gfx::SetMaterialParams(model_ubs, material, sm, lighting, m_blendingenabled);

	if (m_indirectrecording)
	{
		// the walk of Render_Instances_Indirect() only notes what would be bound, it's bound when the draw is made
		m_indirectmaterial = Material;
		m_indirectsubmodel = sm;
		return;
	}
	if (m_scenerecording)
	{
		// the recorded walk of Render_Scene_Depth(): the draws which follow are made with this material, bound later
		m_scenematerial = Material;
		m_scenesubmodel = sm;
		m_sceneseed = TSubModel::iVariantSeed;
		m_scenevariant = (material.texture_variants.empty() ? 0 : TSubModel::VariantId(sm));
		return;
	}

	// materials which declare texture variants provide a different texture set per model instance,
	// picked from the seed of the rendered instance and the variant group of the submodel
	auto const &textures{
		material.texture_variants.empty() ?
			material.textures :
			material.GetTextures(TSubModel::VariantId(sm))};

	if (m_scenedepthpass || m_cabprobepass)
	{
		bindDepthMaterial(Material, textures);
		return;
	}

	bindMaterialTextures(textures);

	auto *program{static_cast<gl::program *>(material.shader.get())};
	if (m_bindmultidraw)
	{
		// the replay of the instances drawn from the gpu culling with multi draws (Render_Instances_Indirect_Colour())
		if (auto *multidraw{Multidraw_Program(program)})
			program = multidraw;
	}
	program->bind();
}

void opengl46_renderer::bindDepthMaterial(material_handle const Material, opengl_material::texture_set const &textures)
{
	// the depth of the whole scene: the programs of the depth prepass, the same choice as for the instances in
	// Render_Instances_Indirect(). what they can't draw (blended, materials of other programs) is left to the colour pass
	m_scenedepthskip = true;
	if (m_blendingenabled || (model_ubs.opacity < 0.f))
		return;
	auto const prepassclass{Prepass_Class(Material)};
	if (prepassclass == 0)
		return;
	if (m_cabprobepass)
	{
		bindCabProbeMaterial(prepassclass, textures[0]);
		return;
	}
	if ((prepassclass == 2) && (false == (Texture_Passes_Alpha_Test(textures[0]) && gfx::PrepassKeepsKeptAlpha(model_ubs.opacity))))
	{
		// a texture which isn't there (yet) would leave the one bound before to the alpha test
		if ((textures[0] == null_handle) || (false == m_textures.mark_as_used(textures[0]).bind(0)))
			return;
		m_prepass_alpha_shader->bind();
	}
	else
	{
		m_prepass_shader->bind();
	}
	m_scenedepthskip = false;
}

void opengl46_renderer::bindCabProbeMaterial(int const Prepassclass, texture_handle const Texture)
{
	// the probe of the cab: the programs of the probe, of the same materials, the albedo from the diffuse texture (a white
	// one without it), alpha tested as the depth prepass tests it
	auto texturebound{false};
	if (Texture != null_handle)
		texturebound = m_textures.mark_as_used(Texture).bind(0);
	if (false == texturebound)
	{
		if (Prepassclass == 2)
			return;
		::glBindTextureUnit(0, m_cabprobe.white());
		opengl_texture::units[0] = m_cabprobe.white();
	}
	m_cabprobe.program(Prepassclass == 2).bind();
	m_scenedepthskip = false;
}

void opengl46_renderer::bindMaterialTextures(opengl_material::texture_set const &textures)
{
	// the cache may have been marked stale by the python upload thread
	opengl_texture::sync_unit_cache();
	GLuint lastdiff = 0;
	for (size_t i = 0; i < gl::MAX_TEXTURES; i++)
		if (textures[i] != null_handle)
		{
			opengl_texture &tex = m_textures.mark_as_used(textures[i]);
			tex.create();
			if (opengl_texture::units[i] != tex.id)
			{
				opengl_texture::units[i] = tex.id;
				lastdiff = static_cast<GLuint>(i + 1);
			}
		}
		else
			break;

	if (lastdiff)
		glBindTextures(0, lastdiff, &opengl_texture::units[0]);
}

void opengl46_renderer::bindShadowProgram(bool const Alphatest)
{
	if (m_cubeshadows)
		m_localshadows.program(Alphatest).bind();
	else if (Alphatest)
		m_alpha_shadow_shader->bind();
	else
		m_shadow_shader->bind();
}

void opengl46_renderer::Bind_Material_Shadow(material_handle const Material)
{
	if (m_indirectrecording)
	{
		// the walk of Render_Instances_Indirect_Pass() only notes the material, the program and the texture are bound when the
		// draw is made (Render_Instances_Indirect_Shadow())
		m_indirectmaterial = Material;
		m_indirectsubmodel = nullptr;
		return;
	}
	if (Material == null_handle)
	{
		bindShadowProgram(false);
		return;
	}
	auto const &material = m_materials.material(Material);
	auto const alphatest{(material.textures[0] != null_handle) && (false == Texture_Passes_Alpha_Test(material.textures[0]))};

	// a material which moves its vertices itself casts the shadow of where they are: its vertex shader, with the
	// textures and the params it reads them by
	if (auto *program{m_cubeshadows ? nullptr : Material_Shadow_Program(Material, alphatest)}; program != nullptr)
	{
		for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
		{
			if (material.textures[unit] == null_handle)
				break;
			m_textures.bind(unit, material.textures[unit]);
		}
		memcpy(&model_ubs.param[0], &material.params[0], sizeof(model_ubs.param));
		program->bind();
		return;
	}

	if (alphatest)
		m_textures.bind(0, material.textures[0]);
	bindShadowProgram(alphatest);
}

IMaterial const *opengl46_renderer::Material(material_handle const Material) const
{
	return &m_materials.material(Material);
}

material_handle opengl46_renderer::Terrain_Material(material_handle const Reuse, std::vector<gfx::terrain_layer> const &Layers, int const Samples, std::uint8_t const *Weights, glm::vec3 const &Placement,
                                                     int const HoleSamples, std::uint8_t const *Holes)
{
	if (auto const material{m_terrainmaterials.make(Reuse, Layers, Samples, Weights, Placement, HoleSamples, Holes)}; material != null_handle)
		return material;
	// the terrain shader can't be used, the chunk makes do with a plain material
	return gfx_renderer::Terrain_Material(Reuse, Layers, Samples, Weights, Placement, HoleSamples, Holes);
}

void opengl46_renderer::Terrain_Release(material_handle const Material)
{
	m_terrainmaterials.release(Material);
}

void opengl46_renderer::Terrain_Material_Grass(material_handle const Material, gfx::far_grass_paint const &Paint)
{
	m_terrainmaterials.SetGrass(Material, Paint);
}

void opengl46_renderer::Terrain_Grass(std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks)
{
	m_grass.update(Kinds, Chunks);
}

opengl_material &opengl46_renderer::Material(material_handle const Material)
{
	return m_materials.material(Material);
}

opengl_material const & opengl46_renderer::Material( TSubModel const * Submodel ) const {

    return m_materials.material( submodel_material( Submodel ) );
}

texture_handle opengl46_renderer::Fetch_Texture(std::string const &Filename, bool const Loadnow, GLint format_hint)
{
	return m_textures.create(Filename, Loadnow, format_hint);
}

void opengl46_renderer::Bind_Texture( texture_handle const Texture )
{
    return Bind_Texture( 0, Texture );
}

void opengl46_renderer::Bind_Texture(std::size_t const Unit, texture_handle const Texture)
{
	m_textures.bind(Unit, Texture);
}

ITexture &opengl46_renderer::Texture(texture_handle const Texture)
{

	return m_textures.texture(Texture);
}

ITexture const &opengl46_renderer::Texture(texture_handle const Texture) const
{

	return m_textures.texture(Texture);
}

void opengl46_renderer::Unload_Texture(texture_handle const Texture)
{
	m_textures.unload(Texture);
}

void opengl46_renderer::Release_Texture(texture_handle const Texture)
{
	m_textures.unload(Texture, true);
}

// how the depth prepass treats the material. the colour program of the material decides: the ones which test the alpha of the
// diffuse texture against the opacity (mat_default.frag and the like) get the same test, the ones which never discard a
// fragment get none, and any other (parallax, water, clouds, unknown) is left out and writes its depth in the colour pass
int opengl46_renderer::Prepass_Class( material_handle const Material )
{
	if( Material == null_handle ) { return 0; }
	auto const &material { m_materials.material( Material ) };
	if( ( false == material.is_good ) || ( material.shader == nullptr ) ) { return 0; }
	if( auto const lookup { m_prepassclasses.find( static_cast<gl::program const *>( material.shader.get() ) ) }; lookup != m_prepassclasses.end() ) { return lookup->second; }

	// names the programs are fetched by: mat_<name>.frag
	auto prepassclass { 0 };
	for( auto const &[shadername, shaderprogram] : m_shaders ) {
		if( shaderprogram.get() != material.shader.get() ) { continue; }
		prepassclass = gfx::PrepassClass( shadername );
		break;
	}
	m_prepassclasses.emplace( static_cast<gl::program const *>( material.shader.get() ), prepassclass );
	return prepassclass;
}

bool opengl46_renderer::Texture_Passes_Alpha_Test( texture_handle const Texture ) const
{
	if( Texture == null_handle ) { return false; }
	// a texture not read yet keeps the test: what it holds isn't known
	auto const &texture { m_textures.texture( Texture ) };
	return texture.get_is_ready() && texture.data_alphakept.value_or( false );
}

gl::program const *opengl46_renderer::Indirect_Program( material_handle Material ) const
{
	// the same choice as Bind_Material() makes: what can't be drawn is drawn with the material of failures, if that one can
	if( Material == null_handle ) { Material = m_invalid_material; }
	if( Material == null_handle ) { return nullptr; }
	auto const *material { &m_materials.material( Material ) };
	if( false == material->is_good ) {
		if( Material == m_invalid_material ) { return nullptr; }
		material = &m_materials.material( m_invalid_material );
		if( false == material->is_good ) { return nullptr; }
	}
	return static_cast<gl::program const *>( material->shader.get() );
}

gl::program *opengl46_renderer::Multidraw_Program( gl::program const *Program )
{
	if( ( Program == nullptr ) || ( m_vertex_multidraw_shader == nullptr ) || ( m_drawblockstream == nullptr ) ) { return nullptr; }
	if( auto const lookup { m_multidrawprograms.find( Program ) }; lookup != m_multidrawprograms.end() ) { return lookup->second.get(); }

	// the fragment shader of the program by its name, mat_<name>.frag (Fetch_Shader())
	std::unique_ptr<gl::program> variant;
	for( auto const &[shadername, shaderprogram] : m_shaders ) {
		if( shaderprogram.get() != Program ) { continue; }
		try {
			gl::shader fragment( "mat_" + shadername + ".frag", "#define MODEL_DRAWS 1\n" );
			if( m_ownvertexprograms.contains( Program ) ) {
				// the vertex shader of the material itself, in its variant of the multi draws
				gl::shader vertex( "mat_" + shadername + ".vert", "#define MODEL_DRAWS 1\n" );
				variant = std::make_unique<gl::program>( std::vector<std::reference_wrapper<const gl::shader>>{ fragment, vertex } );
			}
			else {
				variant = std::make_unique<gl::program>( std::vector<std::reference_wrapper<const gl::shader>>{ fragment, *m_vertex_multidraw_shader } );
			}
		}
		catch( gl::shader_exception const &e ) {
			ErrorLog( "material " + shadername + " drawn without multi draws: " + std::string( e.what() ) );
		}
		break;
	}
	auto *result { variant.get() };
	m_multidrawprograms.emplace( Program, std::move( variant ) );
	return result;
}

gl::program *opengl46_renderer::Material_Shadow_Program( material_handle const Material, bool const Alphatest )
{
	if( Material == null_handle ) { return nullptr; }
	auto const &material { m_materials.material( Material ) };
	if( ( false == material.is_good ) || ( material.shader == nullptr ) ) { return nullptr; }
	auto const *program { static_cast<gl::program const *>( material.shader.get() ) };
	if( !m_ownvertexprograms.contains( program ) ) { return nullptr; }
	auto &programs { m_materialshadowprograms[ Alphatest ? 1 : 0 ] };
	if( auto const lookup { programs.find( program ) }; lookup != programs.end() ) { return lookup->second.get(); }

	std::unique_ptr<gl::program> shadow;
	for( auto const &[shadername, shaderprogram] : m_shaders ) {
		if( shaderprogram.get() != program ) { continue; }
		try {
			gl::shader vertex( "mat_" + shadername + ".vert", "#define MATERIAL_SHADOW 1\n" );
			gl::shader fragment( Alphatest ? "alphashadowmap.frag" : "shadowmap.frag" );
			shadow = std::make_unique<gl::program>( std::vector<std::reference_wrapper<const gl::shader>>{ vertex, fragment } );
		}
		catch( gl::shader_exception const &e ) {
			ErrorLog( "material " + shadername + " casts its shadow in the pose of the model: " + std::string( e.what() ) );
		}
		break;
	}
	auto *result { shadow.get() };
	programs.emplace( program, std::move( shadow ) );
	return result;
}

void opengl46_renderer::startPrewarm()
{
	auto &prewarm { m_prewarm };
	prewarm.started = true;
	// the programs of the materials and their variants for the multi draws of the instances
	for( auto const &[ name, program ] : m_shaders ) {
		if( program != nullptr ) { prewarm.programs.emplace_back( program.get() ); }
	}
	for( auto const &[ base, variant ] : m_multidrawprograms ) {
		if( variant != nullptr ) { prewarm.programs.emplace_back( variant.get() ); }
	}
	// the formats and the samples of the colour pass (init_viewport()), 4 x 4 pixels
	auto const samples { 1 << Global.iMultisampling };
	prewarm.color = std::make_unique<gl::renderbuffer>();
	prewarm.color->alloc( Global.gfx_format_color, 4, 4, samples );
	prewarm.depth = std::make_unique<gl::renderbuffer>();
	prewarm.depth->alloc( Global.gfx_format_depth, 4, 4, samples );
	prewarm.target = std::make_unique<gl::framebuffer>();
	prewarm.target->attach( *prewarm.color, GL_COLOR_ATTACHMENT0 );
	prewarm.target->attach( *prewarm.depth, GL_DEPTH_ATTACHMENT );
	if( Global.gfx_motion_vectors() ) {
		prewarm.motion = std::make_unique<gl::renderbuffer>();
		prewarm.motion->alloc( Global.gfx_postfx_motionblur_format, 4, 4, samples );
		prewarm.target->attach( *prewarm.motion, GL_COLOR_ATTACHMENT1 );
	}
	// a triangle with no area: drawn, nothing comes of it, but the program is made ready for the state of the draw
	gfx::vertex_array vertices( 3, gfx::basic_vertex( glm::vec3( 0.f ), glm::vec3( 0.f, 1.f, 0.f ), glm::vec2( 0.f ) ) );
	gfx::userdata_array userdata;
	prewarm.bank = Create_Bank();
	prewarm.triangle = Insert( vertices, userdata, prewarm.bank, GL_TRIANGLES );
	if( false == m_multidrawprograms.empty() ) {
		// the variants of the multi draws read the model block of the draw from a storage buffer, which the frames bind for
		// their multi draws only. drawn here with a plain draw, they read the block of the draw 0; without a buffer there
		// the draw would be undefined
		prewarm.draws = std::make_unique<gl::ssbo>( static_cast<GLsizeiptr>( sizeof( gl::model_ubs ) ), gl::MODEL_DRAW_SSBO_BINDING );
		prewarm.draws->update( model_ubs );
	}
	if( false == prewarm.target->is_complete() ) {
		ErrorLog( "the programs of the materials weren't prepared: the target of the drawing can't be made" );
		prewarm.next = prewarm.programs.size();
	}
	WriteLog(std::format("preparing {} programs of the materials before the first frame", prewarm.programs.size()));
}

std::pair<std::size_t, std::size_t> opengl46_renderer::Prewarm_Shaders( double const Milliseconds )
{
	auto &prewarm { m_prewarm };
	if( false == prewarm.started ) {
		startPrewarm();
	}
	auto const total { prewarm.programs.size() + opengl46_windscreen_water::program_count() };
	if( prewarm.next >= prewarm.programs.size() ) {
		// then the programs of the water on the windscreens, one at a time: the longest of all to compile, the first frame of the
		// simulation made them before
		if( ( false == prewarm.water_done ) && m_windscreenwater.prepare_next() ) {
			++prewarm.water;
		}
		else if( false == prewarm.water_done ) {
			prewarm.water_done = true;
			WriteLog( "the programs of the windscreen water prepared" );
		}
		return { prewarm.water_done ? total : prewarm.next + prewarm.water, total };
	}

	auto const until { std::chrono::steady_clock::now() + std::chrono::duration<double, std::milli>( Milliseconds ) };
	prewarm.target->bind();
	prewarm.target->setup_drawing( prewarm.motion ? 2 : 1 );
	::glViewport( 0, 0, 4, 4 );
	::glEnable( GL_DEPTH_TEST );
	model_ubo->update( model_ubs );
	if( prewarm.draws != nullptr ) {
		// every multi draw of a frame binds its own blocks there afterwards (Bind_Indirect_Blocks())
		prewarm.draws->bind_base();
	}
	while( ( prewarm.next < prewarm.programs.size() ) && ( std::chrono::steady_clock::now() < until ) ) {
		prewarm.programs[ prewarm.next ]->bind();
		// as the opaque things are drawn, and as the translucent ones are
		::glDisable( GL_BLEND );
		::glDepthMask( GL_TRUE );
		m_geometry.draw( prewarm.triangle );
		::glEnable( GL_BLEND );
		::glDepthMask( GL_FALSE );
		m_geometry.draw( prewarm.triangle );
		++prewarm.next;
	}
	::glDisable( GL_BLEND );
	::glDepthMask( GL_TRUE );
	gl::program::unbind();
	gl::framebuffer::unbind();
	if( prewarm.next >= prewarm.programs.size() ) {
		WriteLog( "the programs of the materials prepared" );
	}
	return { prewarm.next, total };
}
