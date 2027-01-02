/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "application/application.h"
#include "rendering/common/drawdistance.h"
#include "rendering/geometrystreamer.h"
#include "rendering/opengl46/opengl46loading.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/crashdump.h"
#include "utilities/hardwareinfo.h"

#include <algorithm>
#include <cstring>
#include <format>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

void GLAPIENTRY
ErrorCallback( GLenum, GLenum type, GLuint id, GLenum severity, GLsizei, const GLchar* message, const void* ) {
/*
    auto const typestring {
        type == GL_DEBUG_TYPE_ERROR ? "error" :
        type == GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR ? "deprecated behavior" :
        type == GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR ? "undefined behavior" :
        type == GL_DEBUG_TYPE_PORTABILITY ? "portability" :
        type == GL_DEBUG_TYPE_PERFORMANCE ? "performance" :
        type == GL_DEBUG_TYPE_OTHER ? "other" :
        "unknown" };
*/
    auto const severitystring { [ severity ]() {
        if( severity == GL_DEBUG_SEVERITY_HIGH ) { return "high severity"; }
        if( severity == GL_DEBUG_SEVERITY_MEDIUM ) { return "medium severity"; }
        if( severity == GL_DEBUG_SEVERITY_LOW ) { return "low severity"; }
        if( severity == GL_DEBUG_SEVERITY_NOTIFICATION ) { return "notification"; }
        return "unknown"; }() };

    ErrorLog(
        "bad gfx code: " + std::string( type == GL_DEBUG_TYPE_ERROR ? "** GL ERROR ** " : "" )
        + to_hex_str( id )
        + " (" + severitystring + ") "
        + message );
}

namespace
{

// a shader the scene can't be drawn without failed: logged, and on windows the player is told the way a context which can't
// be made is (opengl46backend.cpp), as the game closes then
void shaders_failed(std::string_view const Reason)
{
	ErrorLog(std::format("invalid shader: {}", Reason));
#ifdef _WIN32
	auto const message{std::format(
		"MaSzyna can't draw the scene: a shader of the OpenGL 4.6 renderer could not be compiled by the graphics driver.\n\n"
		"Details: {}\n\n"
		"Update the graphics driver, or check the shaders folder of the game.",
		Reason)};
	MessageBoxA(nullptr, message.c_str(), "MaSzyna", MB_ICONERROR | MB_OK);
#endif
}

// the most samples a renderbuffer of the format can have; the driver lists the counts from the highest
GLint format_samples(GLenum const Format)
{
	GLint counts{0};
	::glGetInternalformativ(GL_RENDERBUFFER, Format, GL_NUM_SAMPLE_COUNTS, 1, &counts);
	if (counts <= 0)
		return 1;
	std::vector samples(static_cast<std::size_t>(counts), 1);
	::glGetInternalformativ(GL_RENDERBUFFER, Format, GL_SAMPLES, counts, samples.data());
	return std::ranges::max(samples);
}

// multisampling above what the driver gives the targets of the colour pass (init_viewport()) falls back to the most it gives,
// rather than the targets failing to be made
void clamp_multisampling()
{
	if (Global.iMultisampling <= 0)
		return;
	GLint maxsamples{1};
	::glGetIntegerv(GL_MAX_SAMPLES, &maxsamples);
	if (false == Global.gfx_skippipeline)
	{
		maxsamples = std::min({maxsamples, format_samples(Global.gfx_format_color), format_samples(Global.gfx_format_depth)});
		if (Global.gfx_motion_vectors())
			maxsamples = std::min(maxsamples, format_samples(Global.gfx_postfx_motionblur_format));
	}
	auto multisampling{Global.iMultisampling};
	while ((multisampling > 0) && ((1 << multisampling) > maxsamples))
		--multisampling;
	if (multisampling == Global.iMultisampling)
		return;
	WriteLog(std::format("multisampling x{} not supported by the graphics driver (at most x{}), using x{}", 1 << Global.iMultisampling, maxsamples, 1 << multisampling));
	Global.iMultisampling = multisampling;
}

} // namespace

bool opengl46_renderer::Init(GLFWwindow *Window)
{
	if (Global.gfx_gldebug) {
		glEnable( GL_DEBUG_OUTPUT );
		glEnable( GL_DEBUG_OUTPUT_SYNCHRONOUS );
		glDebugMessageControl( GL_DONT_CARE, GL_DONT_CARE, GL_DEBUG_SEVERITY_NOTIFICATION, 0, nullptr, GL_FALSE );
		glDebugMessageControl( GL_DONT_CARE, GL_DEBUG_TYPE_PERFORMANCE, GL_DONT_CARE, 0, nullptr, GL_FALSE );
		glDebugMessageCallback( ErrorCallback, nullptr );
	}

	if (!Init_caps())
		return false;

	if (Global.gfx_antialiasing == global_settings::antialiasing_mode::dlss)
	{
		// dlss is of the vulkan renderer only: the temporal anti-aliasing of this one instead
		WriteLog("gfx.antialiasing dlss isn't available with opengl, using taa");
		Global.gfx_antialiasing = global_settings::antialiasing_mode::taa;
	}
	else if (Global.gfx_antialiasing == global_settings::antialiasing_mode::fsr)
	{
		// so is fsr
		WriteLog("gfx.antialiasing fsr isn't available with opengl, using taa");
		Global.gfx_antialiasing = global_settings::antialiasing_mode::taa;
	}

	WriteLog("preparing renderer..");

	m_window = Window;

	gl::glsl_common_setup();
	m_windscreenwater.set_host({[this](material_handle const Material) { return &m_materials.material(Material); }});
	glassWeather.masks.SetHost([this](std::size_t const Material) { return &m_materials.material(static_cast<material_handle>(Material)); });

	if (true == Global.ScaleSpecularValues)
	{
		m_specularopaquescalefactor = 0.25f;
		m_speculartranslucentscalefactor = 1.5f;
	}

	// rgb value for 5780 kelvin
	Global.DayLight.diffuse[0] = 1.0f;        // 255 / 255
	Global.DayLight.diffuse[1] = 0.9490196f;  // 242 / 255
	Global.DayLight.diffuse[2] = 0.9058824f;  // 231 / 255
	Global.DayLight.is_directional = true;
	m_sunlight.id = opengl46_renderer::sunlight;

	loadCommonData();
	if (!makePrograms())
		return false;
	makeDrawBuffers();
	makeMultidraws();
	initEffects();

	// better initialize with 0 to not crash driver/whole system
	// when we forget
	memset(&light_data, 0, sizeof(light_data));
	memset(&model_ubs, 0, sizeof(model_ubs));
	memset(&scene_ubs, 0, sizeof(scene_ubs));

	light_ssbo->update(light_data);
	light_header_ubo->update( &light_data, static_cast<GLsizeiptr>( gl::LIGHT_HEADER_SIZE ) );
	model_ubo->update(model_ubs);
	scene_ubo->update(scene_ubs);

	Bind_Instance_Stream();

	if (int samples = 1 << Global.iMultisampling; samples > 1)
		glEnable(GL_MULTISAMPLE);

	makePostProcessing();

	m_empty_cubemap = std::make_unique<gl::cubemap>();
	m_empty_cubemap->alloc(Global.gfx_format_color, 16, 16, GL_RGB, GL_FLOAT);

	if (!makeViewports())
		return false;
	if (Global.gfx_shadowmap_enabled && !makeShadowMap())
		return false;
	if (Global.gfx_envmap_enabled)
		makeEnvironmentMap();
	if (!makePickingTargets())
		return false;

	m_timequery.emplace(gl::query::targets::TIME_ELAPSED);
	m_timequery->begin();

	WriteLog("picking objects created");

	if (Global.gfx_threads != 0)
	{
		// the threads of the renderers (gfx.threads) record the command buffers of the vulkan renderer; the opengl renderer walks and
		// draws the scene on the main thread
		WriteLog("Gfx Renderer: gfx.threads without effect with opengl");
	}
	WriteLog("Gfx Renderer: setup complete");

	return true;
}

void opengl46_renderer::loadCommonData()
{
	// preload some common textures
	WriteLog("Loading common gfx data...");
	m_glaretexture = Fetch_Texture("fx/lightglare");
	m_suntexture = Fetch_Texture("fx/sun");
	m_moontexture = Fetch_Texture("fx/moon");
	m_smoketexture = Fetch_Texture("fx/smoke");
	m_headlightstexture = Fetch_Texture("fx/headlights:st");
	WriteLog("...gfx data pre-loading done");

	// prepare basic geometry chunks
	float const size = 2.5f / 2.0f;
	auto const geometrybank = Create_Bank();

	gfx::vertex_array billboard_array{
		{{-size, size, 0.f}, glm::vec3(), {1.f, 1.f}}, {{size, size, 0.f}, glm::vec3(), {0.f, 1.f}}, {{-size, -size, 0.f}, glm::vec3(), {1.f, 0.f}}, {{size, -size, 0.f}, glm::vec3(), {0.f, 0.f}}};
	gfx::userdata_array userdata{};
	m_billboardgeometry = m_geometry.create_chunk(billboard_array, userdata, geometrybank, GL_TRIANGLE_STRIP);
	m_empty_vao = std::make_unique<gl::vao>();
}

bool opengl46_renderer::makePrograms()
{
	try
	{
		m_vertex_shader = std::make_unique<gl::shader>("vertex.vert");
		m_line_shader = make_shader("traction.vert", "traction.frag");
		m_freespot_shader = make_shader("freespot.vert", "freespot.frag");
		m_shadow_shader = make_shader("simpleuv.vert", "shadowmap.frag");
		m_wire_shadow_shader = make_shader("wireshadow.vert", "shadowmap.frag");
		m_alpha_shadow_shader = make_shader("simpleuv.vert", "alphashadowmap.frag");
		m_pick_shader = make_shader("vertexonly.vert", "pick.frag");
		m_pick_surface_shader = make_shader("simpleuv.vert", "pick_surface.frag");
		m_billboard_shader = make_shader("simpleuv.vert", "billboard.frag");
		m_celestial_shader = make_shader("celestial.vert", "celestial.frag");
		m_hiddenarea_shader = make_shader("hiddenarea.vert", "hiddenarea.frag");
		m_copy_shader = make_shader("quad.vert", "copy.frag");
		{
			gl::shader cluster_build("cluster_build.comp");
			m_cluster_build_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{cluster_build});
		}
		{
			gl::shader cluster_cull("cluster_cull.comp");
			m_cluster_cull_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{cluster_cull});
		}
		m_cluster_heatmap_shader = make_shader("quad.vert", "cluster_heatmap.frag");
		m_prepass_shader = make_shader("depthprepass.vert", "depthprepass.frag");
		m_prepass_alpha_shader = make_shader("depthprepass.vert", "depthprepass_alpha.frag");
		m_invalid_material = Fetch_Material("invalid");
	}
	catch (gl::shader_exception const &e)
	{
		// the scene can't be drawn without these
		shaders_failed(e.what());
		return false;
	}
	return true;
}

void opengl46_renderer::makeDrawBuffers()
{
	scene_ubo = std::make_unique<gl::ubo>(sizeof(gl::scene_ubs), gl::SCENE_UBO_BINDING);
	model_ubo = std::make_unique<gl::stream_ubo>(sizeof(gl::model_ubs), gl::MODEL_UBO_BINDING, Global.gfx_bufferstreaming);
	light_ssbo = std::make_unique<gl::ssbo>(sizeof(gl::light_data), gl::LIGHT_SSBO_BINDING);
	light_ssbo->bind_base();
	light_header_ubo = std::make_unique<gl::stream_ubo>(static_cast<GLsizeiptr>(gl::LIGHT_HEADER_SIZE), gl::LIGHT_HEADER_UBO_BINDING, Global.gfx_bufferstreaming);
	{
		// element 0 of the instance buffers is identity. This is the matrix sampled by
		// non-instanced draws, so existing rendering paths
		// continue to multiply effective_modelview = identity * modelview = modelview.
		// the buffers grow when a frame needs more
		glm::mat4 const identity(1.0f);
		m_instancestream = std::make_unique<gl::frame_stream>(
			static_cast<GLsizeiptr>(16384 * sizeof(glm::mat4)), static_cast<GLsizeiptr>(sizeof(glm::mat4)), Global.gfx_bufferstreaming, &identity, static_cast<GLsizeiptr>(sizeof(identity)));
	}
	WriteLog(std::string("Model data streaming: ") + (model_ubo->streamed() ? "persistently mapped buffers" : "glBufferSubData"));
}

void opengl46_renderer::makeMultidraws()
{
	// multi draws of the instances drawn from the gpu culling (Render_Instances_Indirect()): the model blocks of their draws in a
	// storage buffer bound at whole blocks, and the variants of the programs which read them there. without them the draws are
	// made one by one, as before
	try
	{
		GLint alignment{256};
		glGetIntegerv(GL_SHADER_STORAGE_BUFFER_OFFSET_ALIGNMENT, &alignment);
		if ((alignment <= 0) || (sizeof(gl::model_ubs) % static_cast<std::size_t>(alignment) != 0))
			throw gl::shader_exception(std::format("storage buffer offset alignment of {} bytes", alignment));
		std::string const defines{"#define MODEL_DRAWS 1\n"};
		m_vertex_multidraw_shader = std::make_unique<gl::shader>("vertex.vert", defines);
		gl::shader prepassvertex("depthprepass.vert", defines);
		gl::shader prepassfragment("depthprepass.frag", defines);
		gl::shader prepassalphafragment("depthprepass_alpha.frag", defines);
		m_prepass_multidraw_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{prepassvertex, prepassfragment});
		m_prepass_alpha_multidraw_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{prepassvertex, prepassalphafragment});
		gl::shader shadowvertex("simpleuv.vert", defines);
		gl::shader shadowfragment("shadowmap.frag", defines);
		gl::shader alphashadowfragment("alphashadowmap.frag", defines);
		m_shadow_multidraw_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{shadowvertex, shadowfragment});
		m_alpha_shadow_multidraw_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{shadowvertex, alphashadowfragment});
		m_drawblockstream = std::make_unique<gl::frame_stream>(
			static_cast<GLsizeiptr>(4096 * sizeof(gl::model_ubs)), static_cast<GLsizeiptr>(sizeof(gl::model_ubs)), Global.gfx_bufferstreaming);
		// and the commands of the multi draws of the recorded depth pass of the scene (Render_Scene_Prepass())
		m_scenecommandstream = std::make_unique<gl::frame_stream>(
			static_cast<GLsizeiptr>(4096 * sizeof(gl::instance_draw_command)), static_cast<GLsizeiptr>(sizeof(gl::instance_draw_command)), Global.gfx_bufferstreaming);
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog("multi draws of the instances not available: " + std::string(e.what()));
		m_vertex_multidraw_shader.reset();
		m_prepass_multidraw_shader.reset();
		m_prepass_alpha_multidraw_shader.reset();
		m_shadow_multidraw_shader.reset();
		m_alpha_shadow_multidraw_shader.reset();
		m_drawblockstream.reset();
		m_scenecommandstream.reset();
	}
}

void opengl46_renderer::initEffects()
{
	// the effects whose shaders don't compile switch themselves off (logged, and their settings put off); the scene is drawn
	// without them. they come before the viewports, which leave out the targets of what is off
	m_sky.init();
	m_weather.init();
	m_instancecull.init();
	for (auto &shadowcull : m_shadowcull)
		shadowcull.init(&m_instancecull);
	m_hiz.init();
	m_timbers.init();
	m_shadowfit.init();
	m_exposure.init();
	m_ao.init();
	m_localshadows.init();
	m_cabprobe.init();
	m_skyocclusion.init();
	m_snowwake.Init();
	m_snow.init(); // switches itself off when its shaders fail, the snow then lies evenly
}

void opengl46_renderer::makePostProcessing()
{
	m_pfx_motionblur = std::make_unique<gl::postfx>("motionblur");
	if (Global.gfx_taa())
		m_pfx_taa = std::make_unique<gl::postfx>("taa");
	m_pfx_tonemapping = std::make_unique<gl::postfx>("tonemapping");
	m_pfx_chromaticaberration = std::make_unique<gl::postfx>( "chromaticaberration" );

	m_pfx_ssao       = std::make_unique<gl::postfx>("ssao");
	m_pfx_ssao_blur  = std::make_unique<gl::postfx>("ssao_blur");

	std::uniform_real_distribution<float> rnd(0.0f, 1.0f);
	std::default_random_engine gen(42); // NOSONAR fixed seed on purpose, SSAO noise has to be identical every run
	gen.discard(128); // a kernel made here before took them; the noise of the older ssao stays the same without it

	// Generate 4x4 noise texture (random rotation vectors in XY)
	std::vector<glm::vec3> noise_data;
	for (int i = 0; i < 16; i++)
		noise_data.push_back(glm::normalize(glm::vec3(rnd(gen)*2.0f-1.0f, rnd(gen)*2.0f-1.0f, 0.0f)));

	// noise texture (4x4 random rotation vectors in tangent space)
	// noise texture (4x4 random rotation vectors in tangent space)
	m_ssao_noise_tex = std::make_unique<opengl_texture>();
	m_ssao_noise_tex->alloc_rendertarget(GL_RGB32F, GL_RGB, 4, 4, 1, 1, GL_REPEAT);
	m_ssao_noise_tex->bind(0);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 4, 4, GL_RGB, GL_FLOAT, noise_data.data());
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
}

void opengl46_renderer::Shutdown()
{
    // the loads of the streamed geometry end before the banks they're for go
    gfx::geometry_streamer::instance().stop();
    vr.reset();
}

std::unique_ptr<gl::program> opengl46_renderer::make_shader(std::string const &v, std::string const &f)
{
	gl::shader vert(v);
	gl::shader frag(f);
	return std::make_unique<gl::program>(std::vector<std::reference_wrapper<gl::shader const>>{vert, frag});
}

std::unique_ptr<gfx::loading_canvas> opengl46_renderer::Lend_Window()
{
	return gl46::LendWindow(m_window);
}

void opengl46_renderer::Make_Current(GLFWwindow *Window)
{
	gl46::MakeContextCurrent(Window);
}

namespace
{

std::string_view glErrorName(GLenum const Error)
{
	switch (Error)
	{
	case GL_INVALID_ENUM:
		return "GL_INVALID_ENUM";
	case GL_INVALID_VALUE:
		return "GL_INVALID_VALUE";
	case GL_INVALID_OPERATION:
		return "GL_INVALID_OPERATION";
	case GL_OUT_OF_MEMORY:
		return "GL_OUT_OF_MEMORY";
	case GL_INVALID_FRAMEBUFFER_OPERATION:
		return "GL_INVALID_FRAMEBUFFER_OPERATION";
	default:
		return {};
	}
}

// the opengl errors since the last time, the last of them kept in Global.LastGLError. each kind is logged the first time (Logged)
void noteGlErrors(std::vector<GLenum> &Logged)
{
	for (auto glerror{glGetError()}; glerror != GL_NO_ERROR; glerror = glGetError())
	{
		Global.LastGLError = std::format("{} ({})", glerror, glErrorName(glerror));
		if (std::ranges::find(Logged, glerror) == Logged.end())
		{
			Logged.push_back(glerror);
			ErrorLog(std::format("opengl error {}, logged once", Global.LastGLError));
		}
	}
}

} // namespace

void opengl46_renderer::updateEnvironment()
{
    // update resources if there was environmental change
    simulation_state simulationstate {
        Global.Weather,
        Global.Season
    };
    std::swap( m_simulationstate, simulationstate );
    bool changed { false };
    if( ( m_simulationstate.season != simulationstate.season ) && ( false == simulationstate.season.empty() ) ) {
        m_materials.on_season_change();
        changed = true;
    }
    if( ( m_simulationstate.weather != simulationstate.weather ) && ( false == simulationstate.weather.empty() ) ) {
        m_materials.on_weather_change();
        changed = true;
    }
    if( changed ) {
        // the heightmap terrain keeps copies of the textures of its layer materials
        m_terrainmaterials.on_environment_change();
        // the seasonal variants of the models are shown and hidden anew
        m_walkrecords.clear();
    }
}

void opengl46_renderer::Update(double const Deltatime)
{
	Update_Pick_Control();
	Update_Pick_Node();

	// a few cells in every frame, so it goes round the range before the camera gets there
	if ((true == Global.gfx_texture_streaming) && (true == simulation::is_ready) && (simulation::Region != nullptr))
	{
		Update_Texture_Prefetch();
	}
	m_textures.take_dds_files();

	m_updateaccumulator += Deltatime;

	if (m_updateaccumulator < 1.0)
	{
		// too early for any work
		return;
	}

	m_updateaccumulator = 0.0;
	// the frames actually shown, the wait for fpslimit included (eu07/maszyna#416)
	m_framerate = 1000.f / ( Timer::subsystem.mainloop_period.average() );
	// the frames the work alone would allow, so a frame rate held down by fpslimit doesn't cut the draw ranges
	auto const workframerate{1000.f / Timer::subsystem.mainloop_total.average()};

	// adjust draw ranges etc, based on recent performance

	gfx::AdjustDistanceFactor(workframerate);

    if( Global.UpdateMaterials ) {
        updateEnvironment();
    }

	if ((true == Global.ResourceSweep) && (true == simulation::is_ready))
	{
		// garbage collection
		m_geometry.update();
		m_textures.update();
	}

	if ((Global.gfx_texture_releasedistance > 0.f) && (true == simulation::is_ready))
	{
		Update_Texture_Release();
	}

	if ((true == Global.ControlPicking) && (false == FreeFlyModeFlag))
        Pick_Control_Callback([](const TSubModel *, const glm::vec2) { /* nothing to do */ });
	// temporary conditions for testing. eventually will be coupled with editor mode
	if ((true == Global.ControlPicking) && (true == DebugModeFlag) && (true == FreeFlyModeFlag))
        Pick_Node_Callback([](scene::basic_node *) { /* nothing to do */ });

	// dump last opengl error, if any
	noteGlErrors(loggedGlErrors);
}

bool opengl46_renderer::Init_caps()
{
	std::string gl_renderer((char *)glGetString(GL_RENDERER));
	std::string gl_vendor((char *)glGetString(GL_VENDOR));
	std::string gl_version((char *)glGetString(GL_VERSION));

	crashreport_add_info("gl_renderer", gl_renderer);
	crashreport_add_info("gl_vendor", gl_vendor);
	crashreport_add_info("gl_version", gl_version);
	crashreport_add_info("gl_use_vao", gl::vao::use_vao ? "yes" : "no");
	// the card and the driver the crash reports name: the driver's version as Windows lists it, by the vendor of the context
	crashdump::SetGpu({hardware::vendor_from_gl(gl_vendor, gl_renderer), 0, gl_renderer, "opengl", gl_version, {}});
	crashreport_add_info("gfx.skippipeline", Global.gfx_skippipeline ? "yes" : "no");

	WriteLog("MaSzyna OpenGL Renderer");
	WriteLog("Renderer: " + gl_renderer);
	WriteLog("Vendor: " + gl_vendor);
	WriteLog("GL version: " + gl_version);

	WriteLog("--------");

	GLint extCount = 0;
	glGetIntegerv(GL_NUM_EXTENSIONS, &extCount);

	WriteLog("Supported extensions:");
	for (int i = 0; i < extCount; i++)
	{
		const auto *ext = (const char *)glGetStringi(GL_EXTENSIONS, i);
		WriteLog(ext);
	}
	WriteLog("--------");

	crashreport_add_info("gl_family", "desktop");

	if (!GLAD_GL_VERSION_4_6)
	{
		ErrorLog("requires OpenGL >= 4.6!");
		return false;
	}

	if (!GLAD_GL_EXT_texture_sRGB)
		ErrorLog("EXT_texture_sRGB not supported!");

	if (!GLAD_GL_EXT_texture_compression_s3tc)
		ErrorLog("EXT_texture_compression_s3tc not supported!");

	WriteLog("--------");

	// ograniczenie maksymalnego rozmiaru tekstur - parametr dla skalowania tekstur
	{
		GLint texturesize;
		::glGetIntegerv(GL_MAX_TEXTURE_SIZE, &texturesize);
		Global.iMaxTextureSize = std::min(Global.iMaxTextureSize, texturesize);
        Global.iMaxCabTextureSize = std::min( Global.iMaxCabTextureSize, texturesize );
        WriteLog( std::format( "texture sizes capped at {}p ({}p for cab textures)", Global.iMaxTextureSize, Global.iMaxCabTextureSize ) );
        Global.CurrentMaxTextureSize = Global.iMaxTextureSize;
        m_shadowbuffersize = Global.shadowtune.map_size;
		m_shadowbuffersize = std::min(m_shadowbuffersize, texturesize);
		WriteLog(std::format("shadows map size capped at {}p", m_shadowbuffersize));
	}

	// the storage buffer binding points the shaders use (gl::MAX_SSBO_BINDINGS); with fewer, the materials don't compile
	{
		GLint ssbobindings{0};
		::glGetIntegerv(GL_MAX_SHADER_STORAGE_BUFFER_BINDINGS, &ssbobindings);
		WriteLog(std::format("shader storage buffer binding points: {}", ssbobindings));
		if (ssbobindings < static_cast<GLint>(gl::MAX_SSBO_BINDINGS))
			ErrorLog(std::format("the shaders need {} shader storage buffer binding points, the driver offers {}", gl::MAX_SSBO_BINDINGS, ssbobindings));
	}

	clamp_multisampling();
	if (Global.iMultisampling)
	{
		WriteLog(std::format("using multisampling x{}", 1 << Global.iMultisampling));
	}

	// the image of the main window: a part of the window (gfx.buffer.percent), stretched to it
	if ((Global.gfx_framebuffer_width == -1) || (Global.gfx_framebuffer_height == -1))
	{
		auto const size{Global.gfx_buffer_size()};
		Global.gfx_framebuffer_width = size.x;
		Global.gfx_framebuffer_height = size.y;
	}
	sizedByWindow = (glm::ivec2{Global.gfx_framebuffer_width, Global.gfx_framebuffer_height} == Global.gfx_buffer_size());

	WriteLog(std::format("main window size: {}x{}, drawn at {}x{}", Global.fb_size.x, Global.fb_size.y, Global.gfx_framebuffer_width, Global.gfx_framebuffer_height));

	return true;
}

std::unique_ptr<gfx_renderer> opengl46_renderer::create_func()
{
    return std::make_unique<opengl46_renderer>();
}

bool opengl46_renderer::renderer_register = gfx_renderer_factory::get_instance()->register_backend("modern", opengl46_renderer::backend_desc());
