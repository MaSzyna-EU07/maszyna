/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/renderer.h"
#include "rendering/openglcamera.h"
#include "rendering/common/stringmap.h"
#include "rendering/opengl46/opengl46light.h"
#include "rendering/opengl46/opengl46particles.h"
#include "rendering/opengl46/opengl46gpuparticles.h"
#include "rendering/opengl46/opengl46water.h"
#include "rendering/opengl46/opengl46skydome.h"
#include "rendering/opengl46/opengl46precipitation.h"
#include "simulation/simulationenvironment.h"
#include "scene/scene.h"
#include "world/MemCell.h"
#include "world/TrackSleepers.h"
#include "rendering/lightarray.h"
#include "vr/vr_interface.h"
#include "gl/ubo.h"
#include "gl/ssbo.h"
#include "gl/streambuffer.h"
#include "gl/cluster_grid.h"
#include "gl/framebuffer.h"
#include "gl/renderbuffer.h"
#include "gl/postfx.h"
#include "gl/shader.h"
#include "gl/cubemap.h"
#include "gl/glsl_common.h"
#include "gl/pbo.h"
#include "gl/query.h"
#include "rendering/opengl46/opengl46terrain.h"
#include "rendering/opengl46/opengl46grass.h"
#include "rendering/opengl46/opengl46fireworks.h"
#include "rendering/opengl46/opengl46highlight.h"
#include "rendering/opengl46/opengl46sky.h"
#include "rendering/opengl46/opengl46weather.h"
#include "rendering/opengl46/opengl46exposure.h"
#include "rendering/opengl46/opengl46ao.h"
#include "rendering/common/locallights.h"
#include "rendering/opengl46/opengl46localshadows.h"
#include "rendering/opengl46/opengl46cabprobe.h"
#include "rendering/opengl46/opengl46skyocclusion.h"
#include "rendering/opengl46/opengl46snowwake.h"
#include "rendering/opengl46/opengl46snow.h"
#include "rendering/opengl46/opengl46instancecull.h"
#include "rendering/opengl46/opengl46hiz.h"
#include "rendering/opengl46/opengl46timbers.h"
#include "rendering/opengl46/opengl46shadowfit.h"
#include "rendering/common/arcinglines.h"
#include "rendering/common/glassweather.h"
#include "rendering/common/scenewalk.h"
#include "rendering/common/temporalaa.h"
#include "rendering/common/freecameramotion.h"
#include "rendering/common/screenreflections.h"
#include "rendering/common/lightblock.h"
#include "rendering/common/cursorpoint.h"
#include "rendering/common/modeltextures.h"
#include "rendering/common/overlaylines.h"
#include "rendering/common/sceneblock.h"
#include "rendering/common/suncascades.h"
#include "rendering/common/settledsize.h"
#include "utilities/functionref.h"

#include <cstdint>
#include <functional>
#include <span>
#include <unordered_map>

// bare-bones render controller, in lack of anything better yet
class opengl46_renderer : public gfx_renderer, public gfx::scene_walk {
  public:
// constructors
    opengl46_renderer() = default;
// destructor
    ~opengl46_renderer() = default;
// methods
    bool
        Init( GLFWwindow *Window ) override;
    void
        Shutdown() override;
    bool
        AddViewport(const extraviewport_config &conf) override;
    // main draw call. returns false on error
    bool
        Render() override;
    void
        SwapBuffers() override;
    std::unique_ptr<gfx::loading_canvas> Lend_Window() override;
    void Make_Current( GLFWwindow *Window ) override;
    inline
    float
        Framerate() override { return m_framerate; }
    // geometry methods
    // NOTE: hands-on geometry management is exposed as a temporary measure; ultimately all visualization data should be generated/handled automatically by the renderer itself
    // creates a new geometry bank. returns: handle to the bank or NULL
    gfx::geometrybank_handle
        Create_Bank() override;
    // creates a new indexed geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
	gfx::geometry_handle Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
    // creates a new geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
	gfx::geometry_handle Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
	// the compact streams stay as they are: a bank whose chunks are all of them keeps them on the gpu, 28 bytes a vertex
	gfx::geometry_handle Insert_Compact(gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
	// until a program can't be had in its variant for the compact layout (gfx::opengl46_vaogeometrybank::CompactUsable())
	bool Keeps_Compact() const override;
	std::vector<std::string> Memory_Lines() override;
    // the streaming of the geometry (modelstreaming)
	bool Streams_Geometry() const override;
	void Stream_Bank( gfx::geometrybank_handle const &Bank, std::shared_ptr<gfx::geometry_source const> Source ) override;
	gfx::geometry_handle Insert_Streamed( gfx::geometrybank_handle const &Bank, int const Type ) override;
	void Pin_Bank( gfx::geometrybank_handle const &Bank ) override;
	void Touch_Bank( gfx::geometrybank_handle const &Bank, float const Priority ) override;
	bool Streams_Banks() const override;
	bool Bank_Settled( gfx::geometrybank_handle const &Bank, float const Priority ) override;
	bool Supply_Bank( gfx::geometrybank_handle const &Bank, gfx::bank_data &Data ) override;
    // replaces data of specified chunk with the supplied vertex data, starting from specified offset
	bool Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, const std::size_t Offset = 0) override;
	// replaces the index and the vertex data of specified indexed chunk with the supplied data of the same counts
	bool Replace_Indexed(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry) override;
    // adds supplied vertex data at the end of specified chunk
	bool Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type) override;
	void Erase( gfx::geometry_handle const &Geometry ) override;
	void ClearBank( gfx::geometrybank_handle const &Bank ) override;
    // provides direct access to index data of specfied chunk
    gfx::index_array const &
        Indices( gfx::geometry_handle const &Geometry ) const override;
    // provides direct access to vertex data of specfied chunk
    gfx::vertex_array const &
        Vertices( gfx::geometry_handle const &Geometry ) const override;
	// provides direct access to vertex data of specfied chunk
	gfx::userdata_array const &
		UserData( gfx::geometry_handle const &Geometry ) const override;
	int
		Primitive( gfx::geometry_handle const &Geometry ) const override;
	bool
		Draws_Timbers() const override { return true; }
    // material methods
    material_handle
        Fetch_Material( std::string const &Filename, bool const Loadnow = true ) override;
    material_handle
        Matte_Material( material_handle const Material ) override;
    material_handle
        Tinted_Material( material_handle const Material, glm::vec3 const &Colour ) override;
    material_handle
        Blend_Material( material_handle const Material, std::array<material_handle, 3> const &Others ) override;
    bool
        Blendable_Material( material_handle const Material ) override;
    void
        Bind_Material( material_handle const Material, TSubModel const *sm = nullptr, lighting_data const *lighting = nullptr ) override;
    IMaterial const *
        Material( material_handle const Material ) const override;
    material_handle
        Terrain_Material( material_handle const Reuse, std::vector<gfx::terrain_layer> const &Layers, int const Samples, std::uint8_t const *Weights, glm::vec3 const &Placement,
                          int const HoleSamples = 0, std::uint8_t const *Holes = nullptr ) override;
    void
        Terrain_Release( material_handle const Material ) override;
    void
        Terrain_Material_Grass( material_handle const Material, gfx::far_grass_paint const &Paint ) override;
    void
        Terrain_Grass( std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks ) override;
    // shader methods
    auto Fetch_Shader( std::string const &name ) -> std::shared_ptr<gfx::shader_program> override;
    auto Shader_Name( std::shared_ptr<gfx::shader_program> const &Program ) const -> std::string override;
    // texture methods
    texture_handle
        Fetch_Texture( std::string const &Filename, bool const Loadnow = true, GLint format_hint = GL_SRGB_ALPHA ) override;
    void
        Bind_Texture( texture_handle const Texture ) override;
    void
        Bind_Texture( std::size_t const Unit, texture_handle const Texture ) override;
    ITexture &
        Texture( texture_handle const Texture ) override;
    ITexture const &
        Texture( texture_handle const Texture ) const override;
    void
        Unload_Texture( texture_handle const Texture ) override;
    void
        Release_Texture( texture_handle const Texture ) override;
    // utility methods
    void
        Pick_Control_Callback( std::function<void( TSubModel const *, const glm::vec2 )> const & Callback ) override;
    void
        Pick_Node_Callback( std::function<void( scene::basic_node * )> const & Callback ) override;
    TSubModel const *
        Pick_Control() const override { return m_pickcontrolitem; }
    scene::basic_node const *
        Pick_Node() const override { return m_picksceneryitem; }
    void
        Forget_Node( scene::basic_node const *Node ) override;
    glm::dvec3
        Mouse_Position() const override { return m_mouseknown ? m_worldmouseposition - m_colorpass.pass_camera.position() : glm::dvec3 { 0.0 }; }
    bool
        Mouse_Hit() const override { return m_mousehit; }
    glm::mat4
        Camera_View_Matrix() const override { return glm::mat4( glm::mat3( m_colorpass.pass_camera.modelview() ) ); }
    glm::mat4
        Camera_Projection_Matrix() const override { return m_colorpass.pass_camera.projection(); }
    glm::dvec3
        Camera_Position() const override { return m_colorpass.pass_camera.position(); }
    void
        Highlight( gfx::highlight const &Highlight ) override { m_marked = Highlight; }
    // maintenance methods
    void
        Update( double const Deltatime ) override;
    bool
        Debug_Ui_State(std::optional<bool>) override;
    void
        Update_Pick_Control() override;
    void
        Update_Pick_Node() override;
    glm::dvec3
        Update_Mouse_Position() override;
    // debug methods
    std::string const &
        info_times() const override;
    std::string const &
        info_stats() const override;
    std::vector<info_section> const &
        info_sections() const override;
	  void MakeScreenshot() override;
	  std::pair<std::size_t, std::size_t> Prewarm_Shaders( double const Milliseconds ) override;
    bool Render_Preview( TAnimModel *Instance, int const Size, int const Margin, bool const Shadows, std::vector<std::uint8_t> &Image ) override;
    bool Render_Mini( TDynamicObject *Vehicle, int const Height, bool const ToScale, glm::ivec2 &Size, std::vector<std::uint8_t> &Image ) override;



    opengl_material & Material( material_handle const Material );
    opengl_material const & Material( TSubModel const * Submodel ) const;
    // draws supplied geometry handles
    void Draw_Geometry(std::vector<gfx::geometrybank_handle>::iterator begin, std::vector<gfx::geometrybank_handle>::iterator end);
	void Draw_Geometry(const gfx::geometrybank_handle &handle);
	// material methods
    void Bind_Material_Shadow(material_handle const Material);
	// the program of the shadows of the pass under way (the sun, or the maps of the lamps), with the alpha test or without it
	void bindShadowProgram(bool const Alphatest);
	void Update_AnimModel(TAnimModel *model) const;

	// members
    GLenum static const sunlight{0};

    static std::unique_ptr<gfx_renderer> create_func();
    // how the windows of the renderer are made (opengl46backend.cpp)
    static gfx_backend_desc backend_desc();

  private:
	// --- the resources all parts draw with ---
	GLFWwindow *m_window{nullptr}; // main window
	gfx::geometrybank_manager m_geometry;
	material_manager m_materials;
	texture_manager m_textures;
	opengl46_terrain_materials m_terrainmaterials{m_materials, m_textures};
	gfx::string_map<std::shared_ptr<gl::program>> m_shaders;
	std::unique_ptr<gl::shader> m_vertex_shader;
	std::unique_ptr<gl::vao> m_empty_vao;
	std::unique_ptr<gl::cubemap> m_empty_cubemap;
	material_handle m_invalid_material;
	std::unique_ptr<gl::ubo> scene_ubo;
	// the model block of every draw, streamed (Global.gfx_bufferstreaming): each update to its own place in the buffer of
	// the frame instead of glBufferSubData of the one block
	std::unique_ptr<gl::stream_ubo> model_ubo;
	std::unique_ptr<gl::ssbo> light_ssbo;
	// the header of light_data and the sun, which change between the draws of a pass. streamed like the model block: written over
	// with glBufferSubData in the middle of a pass, the drivers of AMD let a part of the pixels read the header of another draw
	std::unique_ptr<gl::stream_ubo> light_header_ubo;
	// per-instance modelview matrices of GPU-instanced draws, one buffer for each of the last frames, used in turn so
	// a frame doesn't write to the buffer the gpu may still read for an earlier one. element 0 of each is identity
	// and never overwritten: draws which aren't instanced (gl_BaseInstance == gl_InstanceID == 0) compute
	// identity*modelview in the vertex shader. Render_Instanced and Render_Sleepers append the camera-space root
	// matrices of their instances past the ones placed earlier in the frame, and draw them from that base instance.
	// persistently mapped with Global.gfx_bufferstreaming
	std::unique_ptr<gl::frame_stream> m_instancestream;
	gl::scene_ubs scene_ubs{};
	gl::light_data light_data;
	bool m_blendingenabled;
	float m_specularopaquescalefactor{1.f};
	float m_speculartranslucentscalefactor{1.f};

	// --- the draws of the shared walk of the scene (opengl46walkers.cpp) ---
	using gfx::scene_walk::Render;
	using gfx::scene_walk::Render_Alpha;
	void walk_material(material_handle const Material, TSubModel const *Submodel = nullptr, lighting_data const *Lighting = nullptr) override;
	void walk_shadow_material(material_handle const Material) override;
	opengl_material const &walk_material_data(material_handle const Material) const override;
	opengl_material const &walk_material_data(TSubModel const *Submodel) const override;
	void walk_program(walk_shader const Program) override;
	void walk_texture(std::size_t const Unit, texture_handle const Texture) override;
	void walk_blending(bool const Alpha) override;
	void walk_sunlight(float const Factor = 1.f) override;
	void walk_environment(TEnvironmentType const Environment = e_flat) override;
	void walk_ambient_save() override;
	void walk_ambient_add(glm::vec3 const &Addition) override;
	void walk_ambient_restore() override;
	glm::vec4 walk_sun_ambient() const override;
	void walk_draw(gfx::geometry_handle const &Geometry) override;
	void walk_draw(std::vector<gfx::geometrybank_handle>::iterator First, std::vector<gfx::geometrybank_handle>::iterator Last) override;
	std::uint32_t walk_instances(glm::mat4 const *Modelviews, std::size_t const Count) override;
	// the instances of the sleepers and timbers of the tracks on the gpu (m_timbers)
	bool walk_timbers_gpu() const override;
	bool walk_timbers_place(std::span<TTrack *const> const Tracks, bool const Restart) override;
	std::uint32_t walk_timbers_first(TTrack const &Track) const override;
	std::uint32_t walk_instances_reserve(std::size_t const Count) override;
	void walk_timbers_expand(std::vector<glm::mat4> const &Origins, std::vector<gl::timber_range> const &Ranges) override;
	void walk_cull_face(bool const Enabled) override;
	void walk_two_sided(bool const Enabled) override;
	void walk_decal(bool const Enabled) override;
	void walk_glare(bool const Enabled) override;
	void walk_additive(bool const Enabled) override;
	void walk_glare_draw(TSubModel *Submodel, gfx::geometry_handle const &Geometry) override;
	void walk_light_query(TSubModel *Submodel, bool const Begin) override;
	// the gpu culling of the instances, models and sleepers, the depth pass of the whole scene
	void walk_region_begin() override;
	void walk_editor_cursor() override;
	bool walkMainView() const override
	{
		return (m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && m_current_viewport->main;
	}
	bool walkSceneView() const override
	{
		return (m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && m_current_viewport->sceneView();
	}
	bool walk_instances_begin() override;
	void walk_instances_end() override;
	gfx::geometrybank_manager &walk_geometry() override;
	bool walk_blending_enabled() const override;

	bool m_twosidedculled { false }; // the culling walk_two_sided() turned off, turned on again with it
	// the ambient light of the light buffer while the cab is lit (walk_ambient_save())
	packed_vec3 m_cabambient { 0.f };

	// the glare of a light point is as bright as the part of its point seen in the main view, counted by a pair of occlusion
	// queries of its own for each light point of each model (the submodel and the instance drawn, TSubModel::iInstance): the
	// samples which passed the depth test and all of them. the results are read once the gpu has them, without waiting, so the
	// glare follows its point a frame or two late
	struct glare_key
	{
		TSubModel const *submodel{nullptr};
		std::uintptr_t instance{0};
		bool operator==(glare_key const &) const = default;
	};
	struct glare_key_hash
	{
		std::size_t operator()(glare_key const &Key) const
		{
			return std::hash<void const *>{}(Key.submodel) ^ (std::hash<std::uintptr_t>{}(Key.instance) * 31u);
		}
	};
	struct glare_visibility
	{
		gl::query seen{gl::query::targets::SAMPLES_PASSED};
		gl::query all{gl::query::targets::SAMPLES_PASSED};
		bool pending{false}; // the queries were issued and their results aren't read yet
		float share{0.f}; // the part of the point seen, by the last results read
		// the part of the glare drawn: the share, followed over time with Global.gfx_lights_glare_fade (gfx::glare_fade()) so that
		// a flake of snow going past the point doesn't blink the glare, the share itself without
		float shown{0.f};
		unsigned int frame{0}; // the frame the point was last drawn in the main view
	};
	// the visibility of the point the walk draws, for the queries around it (walk_light_query())
	glare_visibility *glare_entry(TSubModel const *Submodel, bool Create);
	static void glare_read(glare_visibility &Entry);

	std::unordered_map<glare_key, glare_visibility, glare_key_hash> m_glares;
	glare_visibility *m_glarequery{nullptr}; // the entry whose queries are under way
	unsigned int m_glarepruned{0}; // the frame the entries of points no longer drawn were last dropped

	// --- the start of the renderer, and its updates between the frames (opengl46renderer.cpp) ---
	bool Init_caps();
	// the steps of Init(), in their order; false when the renderer can't work without what they make
	void loadCommonData();
	bool makePrograms();
	void makeDrawBuffers();
	void makeMultidraws();
	void initEffects();
	void makePostProcessing();
	std::unique_ptr<gl::program> make_shader(std::string const &v, std::string const &f);

	double m_updateaccumulator{0.0};
	std::vector<GLenum> loggedGlErrors; // the kinds of opengl errors which are in the log already

	struct simulation_state {
		std::string weather;
		std::string season;
	};

	simulation_state m_simulationstate;

	// the resources updated if there was an environmental change
	void updateEnvironment();

	static bool renderer_register;

	// --- the viewports and what they are drawn to (opengl46targets.cpp) ---
	struct viewport_config {
		int width;
		int height;

		float draw_range;

		bool main = false;

		GLFWwindow *window = nullptr; // ogl window context
		bool real_window = true; // whether we need to blit onto GLFWwindow surface
		bool custom_backbuffer = false; // whether we want to render to our offscreen LDR backbuffer (pipeline required)
		bool shadow = false; // include this viewport area in shadowmap

		enum class vp_type {
			normal,
			custom,
			vr_left,
			vr_right
		};
		vp_type proj_type;
		// of the vr headset
		bool eye() const { return (proj_type == vp_type::vr_left) || (proj_type == vp_type::vr_right); }
		// the viewport draws the scene as the main one does, with the maps the main one makes for the frame (the environment map, the
		// probe of the cab) and the grass: the main viewport and both eyes of the vr headset, which have to look the same
		bool sceneView() const { return main || eye(); }
		// the viewport has the effects worked out from its own image (the clouds and the fog volume of the view, the contact shadows,
		// the ambient occlusion in the light): the main viewport, not an eye of the headset, whose other eye would be drawn without them
		bool screenEffectsView() const { return main && (false == eye()); }
		viewport_proj_config projection;
		// the size, in pixels, of what the finished view is drawn to: its window as it is now, or its own backbuffer
		glm::ivec2 targetSize() const;

		// main msaa render target for pipeline mode
		std::unique_ptr<gl::framebuffer> msaa_fb;
		std::unique_ptr<gl::renderbuffer> msaa_rbc;
		std::unique_ptr<gl::renderbuffer> msaa_rbv;
		std::unique_ptr<gl::renderbuffer> msaa_rbd;

		// msaa resolve buffer (when using motion blur)
		std::unique_ptr<gl::framebuffer> main_fb;
		std::unique_ptr<opengl_texture> main_texv;
		std::unique_ptr<opengl_texture> main_texd;
		std::unique_ptr<opengl_texture> main_tex;

		// final HDR buffer (also serving as msaa resolve buffer when not using motion blur)
		std::unique_ptr<gl::framebuffer> main2_fb;
		std::unique_ptr<opengl_texture> main2_tex;

		// ambient occlusion, half size: raw and smoothed (gtao), or the ssao and its blur (older ssao)
		std::unique_ptr<opengl_texture>  ssao_tex;
		std::unique_ptr<opengl_texture>  ssao_blur_tex;
		std::unique_ptr<opengl_texture>  halfDepth; // the depth the ground truth one reads
		std::unique_ptr<gl::framebuffer> ssao_fb;
		std::unique_ptr<gl::framebuffer> ssao_blur_fb;
		// main_tex alone, for the ambient occlusion to be applied to it before the motion blur (main_fb holds the depth it reads)
		std::unique_ptr<gl::framebuffer> ao_apply_fb;

		// the temporal anti-aliasing (main viewport only): the two images of the history, written in turn
		std::array<std::unique_ptr<opengl_texture>, 2> taa_tex;
		std::array<std::unique_ptr<gl::framebuffer>, 2> taa_fb;

		// the screen space reflections (main viewport only): the finished image of the last frame with its mipmaps, which they take
		// their colour from (Ssr_History_Target()), and the number of its levels. made when it is first needed
		std::unique_ptr<opengl_texture> ssr_tex;
		std::unique_ptr<gl::framebuffer> ssr_fb;
		int ssr_levels { 0 };

		// LDR backbuffer for offscreen rendering
		std::unique_ptr<gl::framebuffer> backbuffer_fb;
		std::unique_ptr<opengl_texture> backbuffer_tex;

		// levels of the bloom of the post processing; null without the pipeline
		std::unique_ptr<opengl46_exposure::bloom_chain> bloom;

		// light cluster grid of the viewport
		std::unique_ptr<gl::cluster_grid> clusters;
		// depth of the scene resolved from the msaa buffer (Resolved_Depth_Target()): of the finished scene for the cluster heatmap,
		// and of the depth pass of the scene for the contact shadows, read while the colour is drawn. made when it is first needed
		std::unique_ptr<gl::framebuffer> clusters_depth_fb;
		std::unique_ptr<opengl_texture> clusters_depth_tex;

		bool initialized = false;
	};

	viewport_config *m_current_viewport = nullptr;
	std::vector<std::unique_ptr<viewport_config>> m_viewports;

	bool makeViewports();
	bool makeEyeViewports();
	bool init_viewport(viewport_config &vp) const;
	// makes what the viewport is drawn to, of its size, with the targets of the ambient occlusion or without them
	bool makeViewportTargets(viewport_config &vp, bool const Occlusion) const;
	static bool makeResolveTargets(viewport_config &vp);
	static bool makeOcclusionTargets(viewport_config &vp);
	static bool makeHistoryTargets(viewport_config &vp); // of the temporal anti-aliasing
	// lets go of them, and of those made when they were first needed
	static void releaseViewportTargets(viewport_config &vp);
	// makes the target of the resolved depth of the viewport if it isn't there yet; false if it can't be made
	bool Resolved_Depth_Target( viewport_config &Viewport ) const;
	// makes the targets of the main view anew once its window has another size. false if there's nothing left to draw to
	bool followWindowSize();

	// the size of the image of the main view follows its window (followWindowSize())
	bool sizedByWindow{false};
	gfx::SettledSize windowSize;
	glm::ivec2 failedSize{0}; // the last one its targets couldn't be made of

	bool makeShadowMap();
	void makeEnvironmentMap();
	bool makePickingTargets();

	std::unique_ptr<vr_interface> vr;

	// the headset shows the eyes; otherwise the window is drawn and worked as without it
	bool headsetRuns() const { return vr && vr->Running(); }

	// --- the frame and its passes (opengl46frame.cpp) ---
	void setup_pass(viewport_config &Viewport, renderpass_config &Config, rendermode const Mode, float const Znear = 0.f, float const Zfar = 1.f, bool const Ignoredebug = false);
	// the view of the camera of a pass, and its parts by the kind of the pass
	struct PassView {
		glm::dmat4 matrix { 1.0 };
		glm::mat4 frustum { 1.f }; // the projection the frustum is made of
		std::vector<glm::vec4> sides; // of a cascade of the sun shadows (cFrustum::sides())
	};
	void setupColourView(viewport_config &Viewport, renderpass_config &Config, float const Znear, float const Zfar, bool const Ignoredebug, PassView &view);
	void setupCascadeView(opengl_camera &camera, float const Znear, float const Zfar, PassView &view);
	void setupPickView(viewport_config const &Viewport, renderpass_config &Config, PassView &view) const;
	void setup_matrices();
	void setup_drawing(bool const Alpha = false);
	void setup_env_map(gl::cubemap const *tex);
	void setup_environment_light(TEnvironmentType const Environment = e_flat);
	void setup_sunlight_intensity( float const Factor = 1.f);
	// sends the header of the light buffer and the sun to the gpu
	void upload_light_header();
	// the steps of Render() before the views are drawn: the light, the weather and the lamps of the frame, or, with no scenery loaded,
	// what was kept of the last one dropped
	void fetchFrameData();
	void updateWeather();
	void forgetScenery();
	// runs jobs needed to generate graphics for specified render pass
	void Render_pass(viewport_config &vp, rendermode const Mode);

	opengl46_light m_sunlight;
	// fog colour of the frame: the one of the simulation, or of the atmosphere (see opengl46_sky::update())
	glm::vec3 m_fogcolor{0.f};
	glm::vec4 m_baseambient{0.0f, 0.0f, 0.0f, 1.0f};
	glm::vec4 m_shadowcolor{colors::shadow};
	unsigned int m_nodestateversion { 0 }; // scene::node_state_version which m_instancerecordsversion was last checked against
	// a vehicle drawn in the colour pass of the last frame moved, and one drawn in this frame did (motion blur, Render_pass())
	bool m_vehiclesmoved { true };
	gfx::HeadlightConfig headlightConfig;
#ifdef EU07_USE_DEBUG_CAMERA
	renderpass_config m_worldcamera; // debug item
#endif

	// --- the environment map, drawn anew now and then (opengl46frame.cpp) ---
	void renderReflectionPass();
	// creates dynamic environment cubemap
	bool Render_reflections(viewport_config &vp);

	std::unique_ptr<gl::framebuffer> m_env_fb;
	std::unique_ptr<gl::renderbuffer> m_env_rb;
	std::unique_ptr<gl::cubemap> m_env_tex;
	// true while the environment map bound for the shading is the real one (not the empty stand-in of the reflection pass)
	bool m_envmap_bound{false};
	int m_environmentcubetextureface{0}; // helper, currently processed cube map face
	int m_environmentupdateface{6}; // cube map face the environment map update in progress draws next; 6: no update in progress
	bool m_environmentready{false}; // the environment map was drawn whole at least once
	double m_environmentupdatetime{0}; // time of the most recent environment map update
	glm::dvec3 m_environmentupdatelocation; // coordinates of most recent environment map update

	// --- the colour pass of a viewport (opengl46colourpass.cpp) ---
	// what the steps of the colour pass of a viewport hand on to the ones after them
	struct ColourPass {
		glm::ivec2 targetSize { 0 }; // of what the finished view is drawn to
		glm::vec3 cameraMovement { 0.f }; // in the frame, of the camera with no vehicle of its own
		glm::mat4 future { 1.f }; // the matrix of the motion vectors of the scenery
		bool taa { false }; // the view has the temporal anti-aliasing
		bool moving { false }; // something in the view moves, and its motion is blurred
		bool motionBlur { false }; // the pass of the motion blur runs, for what moves or for the glasses
	};
	// the colour pass and its steps, in their order (opengl46colourpass.cpp)
	void renderColourPass(viewport_config &vp);
	// a mark of the gpu and cpu time of the parts of the frame. they go through the main view only, in the context they were begun in
	void markPart(viewport_config const &vp, char const *Name);
	void clearView(viewport_config const &vp) const; // with no scene to draw
	void setupTemporalEffects(viewport_config const &vp, ColourPass &pass);
	void setupSceneBlock(viewport_config const &vp);
	void bindSceneMaps();
	void renderFrameMaps(viewport_config &vp); // the maps the main view makes for the frame
	void setupMotion(viewport_config const &vp, ColourPass &pass);
	void clearColourTarget(viewport_config const &vp, ColourPass const &pass) const;
	void drawHiddenArea(viewport_config const &vp); // what the lenses of the headset don't show
	void setupViewLights(viewport_config &vp, ColourPass const &pass);
	void setupViewWeather(viewport_config const &vp, ColourPass const &pass);
	void setupViewScene();
	void renderSky(viewport_config const &vp);
	void setSunShadowColour();
	void setupCabProbe(viewport_config const &vp);
	void renderDepthFirst(viewport_config &vp, ColourPass const &pass);
	void renderOpaque(viewport_config const &vp, ColourPass const &pass);
	void renderOpaqueWalk(ColourPass const &pass); // with no record of the depth pass to draw
	void renderTranslucent(viewport_config &vp);
	void renderCabLast(ColourPass const &pass);
	void forgetViewDepth();
	void renderUi(viewport_config const &vp);
	// the image drawn, on its way to the window: resolved with the effects which need its depth and its motion (aoMode: the ambient
	// occlusion to apply, Global.gfx_postfx_ao or 0), measured, tonemapped (returns: the images the tonemapping reads) and shown
	void finishImage(viewport_config &vp, ColourPass const &pass);
	void resolveWithMotion(viewport_config &vp, ColourPass const &pass, int const aoMode);
	void resolveImage(viewport_config &vp, int const aoMode);
	void measureShadowFit(viewport_config const &vp, ColourPass const &pass, int const aoMode);
	std::vector<opengl_texture *> setupTonemapping(viewport_config const &vp);
	void showBackbuffer(viewport_config const &vp, glm::ivec2 const Size);

	renderpass_config m_colorpass; // parametrs of most recent color pass
	gfx::GlassWeather glassWeather; // the rain, the snow and the insects on the glasses of the vehicle, and what its wipers left of them
	gfx::WindHistory windHistory;
	// the movement of the camera with no vehicle of its own in the main view, for the motion blur
	gfx::free_camera_motion m_freecamera;
	glm::vec3 freeCameraMovement{0.f}; // of the frame, for the other eye of the headset too
	std::unique_ptr<gl::program> m_hiddenarea_shader;
	std::unique_ptr<gl::program> m_copy_shader;
	std::unique_ptr<gl::program> m_vrwindow_shader; // the view of the window with a vr headset
	std::unique_ptr<gl::postfx> m_pfx_motionblur;
	std::unique_ptr<gl::postfx> m_pfx_tonemapping;
	std::unique_ptr<gl::postfx> m_pfx_chromaticaberration;
	// automatic exposure and bloom of the post processing
	opengl46_exposure m_exposure;

	// --- the sun shadows (opengl46shadows.cpp) ---
	void renderShadowPass(viewport_config &vp);
	void drawShadowCascade( int const idx );
	void drawCascadeVehicles( int const idx );
	void setupCascadeDraw();
	void setup_shadow_empty_map();
	void setup_shadow_bind_map();
	void setup_shadow_color( glm::vec4 const &Shadowcolor );
	// the distances the fixed cascades of the sun shadows go from and to (shadowtune)
	std::array<float, gl::MAX_CASCADES + 1> Shadow_Fixed_Splits() const;
	// why the cascades of the sun shadows can't be fitted to the depth of the viewport (gfx.shadow.sdsm), null if they can
	char const *Shadow_Fit_Unavailable( viewport_config const &Viewport ) const;
	// the cascades of the frame fitted to the latest measurement of the depth of the view (gfx.shadow.sdsm): the distances
	// they go from and to, and for each cascade the corners of the area its map is to cover, camera-relative world space
	// (none: the whole slice of the view). false: the fixed cascades. fills the state of sunCascades
	bool Shadow_Fit( viewport_config const &Viewport, std::array<float, gl::MAX_CASCADES + 1> &Splits,
	                 std::array<std::optional<std::array<glm::vec3, 8>>, gl::MAX_CASCADES> &Areas );

	std::array<renderpass_config, 3> m_shadowpass; // parametrs of most recent shadowmap pass for each of csm stages
	// main shadowmap resources
	int m_shadowbuffersize{2048};
	glm::mat4 m_shadowtexturematrix; // conversion from camera-centric world space to light-centric clip space
	std::unique_ptr<gl::framebuffer> m_shadow_fb;
	std::unique_ptr<opengl_texture> m_shadow_tex;
	std::unique_ptr<opengl_texture> shadowSceneryMap; // the scenery alone of the cascades drawn in parts (gfx::SunCascades::InParts()), all but the nearest one
	std::unique_ptr<opengl_texture> m_shadow_empty_tex; // what the shadow sampler reads when there is no shadow map in place
	std::unique_ptr<gl::program> m_shadow_shader;
	std::unique_ptr<gl::program> m_wire_shadow_shader; // the shadows of the wires blown aside by the wind (wireshadow.vert)
	std::unique_ptr<gl::program> m_alpha_shadow_shader;
	int m_shadowcascade { -1 }; // the region is drawn for this cascade of the sun shadows
	// the cascades of the sun shadows fitted to the depth of the main view (Global.gfx_shadow_sdsm)
	opengl46_shadow_fit m_shadowfit;
	gfx::SunCascades sunCascades;

	// --- the lamps, the headlights, the light clusters and the probe of the cab (opengl46lamps.cpp) ---
	// writes the lighting of the pass about to be drawn to the light buffer: the sun, the ambient light and the fog, and the headlights of Lights
	// unless Headlights is false, as in the pass which draws the environment map, where lights of vehicles would only get baked into the map.
	// Clustered tells the shading to take the headlights from the lists of the clusters (see Cull_Lights()) and not to go through the first few.
	// with Headlights and Clustered the cab lamp (first) and the lamps of models and vehicles (after the headlights) are written as well
	void Update_Lights(light_array &Lights, bool const Headlights = true, bool const Clustered = false);
	// brings the light cluster grid of the viewport up to date with the projection of the color pass being drawn.
	// Targetsize is the size in pixels of what the pass draws to, which gl_FragCoord of the shading counts in
	void Update_Clusters(viewport_config &vp, glm::ivec2 const &Targetsize);
	// assigns the lights set up by Update_Lights() to the clusters of the viewport; run after it, before the scene is drawn
	void Cull_Lights(viewport_config &vp);
	// debug view: tints the finished image of the viewport with the cluster of every pixel. Target is the framebuffer
	// holding the image (null for the default one), Targetsize its size
	void Render_cluster_heatmap(viewport_config &vp, gl::framebuffer *Target, glm::ivec2 const &Targetsize);
	// the glow around the part of the cab asked for (Highlight()), drawn over the finished image in the window
	void Render_highlight(viewport_config &Viewport, glm::ivec2 const &Targetsize);
	opengl46_highlight m_highlight;
	// draws the cube shadow maps of the lamps which need it in this frame (the cab lamp: the cab)
	void Render_local_shadows();
	// draws the probe of the occupied cab when it needs it in this frame
	void Render_cab_probe();
	// draws the parts of the cube shadow maps of the scenery lamps which need it in this frame
	void Render_lamp_shadows();
	// one part of the map of a scenery lamp: the scenery, or the vehicles by it (and Cab, the occupied cab) over a copy of it
	void Render_lamp_shadow(std::size_t const Slot, bool const Vehicles, TDynamicObject const *Cab);
	// picks the headlights which get shadow maps in this frame and draws the maps which need it
	void Render_headlight_shadows();
	// the map of the headlights in the slot: the scene within reach ahead of them (and Cab, the occupied cab), without their vehicle
	void Render_headlight_shadow(std::size_t const Slot, light_array::light_record const &Light, TDynamicObject const *Cab);
	// the culling of one of the maps of lamps and headlights (Global.gfx_gpucull_shadows_headlights, _lamps), the one at Index of
	// Culls, made when it's first needed; nullptr when the instances of the map go through the cpu
	opengl46_instance_cull *Light_Shadow_Cull(std::vector<std::unique_ptr<opengl46_instance_cull>> &Culls, std::size_t const Index, bool const Enabled);

	texture_handle m_headlightstexture{-1};
	// headlights placed in the light buffer by the last Update_Lights(), and those which are on but did not fit in it
	uint32_t m_lights_lit = 0;
	uint32_t m_lights_dropped = 0;
	// lights of models and vehicles and the cab lamp, gathered once per frame for the light clusters
	gfx::local_lights m_locallights;
	// cube shadow maps of the lamps
	opengl46_local_shadows m_localshadows;
	// the shadow pass draws to a cube shadow map, with the programs of m_localshadows
	bool m_cubeshadows = false;
	// the cullings of the maps of headlights, by the slot of the map, and of the scenery parts of the maps of lamps, by their order
	// among those drawn in a frame: the passes of a frame don't share the buffers of a culling. made when first needed
	std::vector<std::unique_ptr<opengl46_instance_cull>> m_headlightcull;
	std::vector<std::unique_ptr<opengl46_instance_cull>> m_lampcull;
	opengl46_instance_cull *m_lightshadowcull { nullptr }; // the one of the map of headlights or of a lamp being drawn
	std::size_t m_lampscenerydrawn { 0 }; // scenery parts of the maps of lamps drawn in this frame so far
	// the probe of the occupied cab, and the colour mode draws the cab into it with its programs (Render_cab_probe())
	opengl46_cab_probe m_cabprobe;
	bool m_cabprobepass = false;
	std::unique_ptr<gl::program> m_cluster_build_shader;
	std::unique_ptr<gl::program> m_cluster_cull_shader;
	std::unique_ptr<gl::program> m_cluster_heatmap_shader;
	// gpu time of the light cluster compute passes; the debug panel shows it once a pass measures it
	gl::gpu_timer m_clusterstimer;
	// gpu time of assigning the lights to the clusters, done every frame
	gl::gpu_timer m_cullstimer;

	// --- the sky, the weather and the rest drawn besides the scenery (opengl46effects.cpp) ---
	bool Render(world_environment const *Environment);
	// the grass of the heightmap terrain around the camera of the main view; Future: the matrix of the motion vectors
	void Render_grass(glm::mat4 const &Future);
	void renderInsectPlaces(glm::mat4 const &future);
	void renderMoths(glm::mat4 const &future);
	// the shells of the fireworks in the air (simulation::FireworksShow), among the translucent parts
	void renderFireworks();
	texture_handle butterflyAtlas();
	void modelviewOfDraws(glm::mat4 const &modelview);
	// the surface of the drifts of the snow, over the ground drawn (opengl46_snow)
	void Render_snow(glm::mat4 const &Future);
	void Render_particles();
	// the view of the colour pass being drawn, for the particles of the gpu
	opengl46_gpu_particles::view Particles_View() const;
	// resolves the depth drawn so far in the colour pass of the viewport for the soft particles (gfx.particles.soft) and binds it
	// to gl::SCENE_DEPTH_TEX; false when the viewport has no such depth
	bool Setup_Particles_Depth( viewport_config &Viewport ) const;
	void Render_precipitation();
	void Render_vr_models();
	void Render_editor_overlay();
	// iskrzenie pantografów (catenary_arcing): smugi iskier i rdzeń łuku, dodawane do obrazu, jasne (HDR, łapie je bloom)
	void Render_catenary_arcing();
	// the lines of arcingLines to m_arcing_geometry
	void rebuildArcing();

	// light of the sky: directional ambient light, atmosphere, prefiltered environment map
	opengl46_sky m_sky;
	opengl46_skydome m_skydomerenderer;
	std::unique_ptr<gl::program> m_celestial_shader;
	texture_handle m_suntexture{-1};
	texture_handle m_moontexture{-1};
	// fog, clouds and their shadows, stars
	opengl46_weather m_weather;
	// the occlusion of the sky and of the sun by the scenery around the camera (tunnels, bridges, roofs: the track T)
	opengl46_sky_occlusion m_skyocclusion;
	// the haze of the snow the vehicles throw up (gfx.snow.wake): its map around the camera, for the fog volume
	OpenGL46SnowWake m_snowwake;
	// the snow lying around the camera, from the maps above
	opengl46_snow m_snow;
	opengl46_grass m_grass; // of the heightmap terrain
	OpenGL46Fireworks fireworks;
	// the atlas of the butterflies and the moths (butterflyAtlas()), looked for once they're first drawn
	texture_handle butterflyAtlasHandle{null_handle};
	bool butterflyAtlasTried{false};
	gfx::InsectPlaces insectPlaces; // the places of the insects on the classic terrain (renderInsectPlaces())
	texture_handle m_smoketexture{-1};
	opengl46_particles m_particlerenderer; // particle visualization subsystem
	opengl46_gpu_particles m_gpuparticles; // the smoke, rain and snow of the gpu (gfx.smoke.gpu, gfx.precipitation.gpu)
	bool m_particlesoft{false}; // the depth for the soft particles is bound in the colour pass being drawn
	opengl46_precipitation m_precipitationrenderer;
	double m_precipitationrotation{ 0.0 };
	opengl46_windscreen_water m_windscreenwater; // the water on the windscreens of the cab of the train
	std::unique_ptr<gl::program> m_billboard_shader;
	std::unique_ptr<gl::program> m_line_shader;
	gfx::OverlayLines overlayLines;
	std::unique_ptr<gl::program> m_freespot_shader;
	gfx::geometrybank_handle m_arcing_bank;
	gfx::ArcingLines arcingLines;
	std::array<gfx::geometry_handle, gfx::arcingGroups> m_arcing_geometry; // the lines of each group, none until it first has any
	std::size_t m_arcing_revision{0};

	// --- the effects worked out from the image and the depth of a view (opengl46postfx.cpp) ---
	// whether the colour pass of the viewport gets contact shadows, which need the depth pass of the scene
	bool Contact_Shadows_Wanted( viewport_config const &Viewport ) const;
	// resolves the depth drawn by Render_Scene_Depth() for the contact shadows and sets them up for the colour pass
	void Setup_Contact_Shadows( viewport_config &Viewport );

	// contact shadows: set up for the colour pass under way, and whether the last main view had them
	bool m_contactshadows { false };
	bool m_contactshadowslast { false };
	gl::gpu_timer m_contactshadowstimer; // resolve of the depth

	// whether the colour pass of the viewport takes the ambient occlusion into the light of its surfaces (gfx.postfx.ao.lighting),
	// which needs the depth pass of the scene
	bool Ao_Lighting_Wanted( viewport_config const &Viewport ) const;
	// works out the ambient occlusion of the depth drawn by Render_Scene_Depth() and sets it up for the colour pass
	void Setup_Ao_Lighting( viewport_config &Viewport );
	// ambient occlusion from the resolved depth (vp.main_texd), multiplied into the image of Target. Mode: Global.gfx_postfx_ao
	void Render_ambient_occlusion(viewport_config &vp, gl::framebuffer &Target, int const Mode);

	// screen space ambient occlusion of the post processing
	opengl46_ao m_ao;
	// the ambient occlusion of the colour pass of the main view under way is in the light of its surfaces (gfx.postfx.ao.lighting),
	// not applied to its image
	bool m_aolighting { false };
	// postfx ssao
	std::unique_ptr<gl::postfx>      m_pfx_ssao;
	std::unique_ptr<gl::postfx>      m_pfx_ssao_blur;
	std::unique_ptr<opengl_texture> m_ssao_noise_tex;

	// the temporal anti-aliasing of the main view (gfx.antialiasing taa), and whether the viewport has it
	void Render_taa(viewport_config &vp);
	bool Taa_View(viewport_config const &vp) const;

	std::unique_ptr<gl::postfx> m_pfx_taa;
	gfx::temporal_aa m_taa;

	// the screen space reflections (gfx.ssr): whether the colour pass of the viewport gets them (they need the depth pass of the
	// scene), the depth resolved for them with the history bound and the parameters of the pass set, the finished image of the
	// frame copied to the history (from the colour attachment Attachment of Source), and the target of the history made when it
	// isn't there yet (false if it can't be made)
	bool Ssr_View(viewport_config const &vp) const;
	void Setup_Screen_Reflections(viewport_config &vp, bool const Temporal);
	void Store_Ssr_History(viewport_config &vp, gl::framebuffer const &Source, GLenum const Attachment);
	bool Ssr_History_Target(viewport_config &vp);

	// the screen space reflections of the main view: the matrices and the parameters, set up for the colour pass under way, begun
	// for the frame (the history written at its end), and the copy of the image to the history with its mipmaps
	gfx::screen_reflections m_ssr;
	bool m_ssractive { false };
	bool m_ssrframe { false };
	gl::gpu_timer m_ssrhistorytimer;

	// --- the geometry of the draws (opengl46geometry.cpp) ---
	void draw(const gfx::geometry_handle &handle);
	void draw(std::vector<gfx::geometrybank_handle>::iterator begin, std::vector<gfx::geometrybank_handle>::iterator end);
	// places supplied modelview matrices in the instance buffer of the frame. returns: base instance of the first of them
	std::uint32_t Upload_Instance_Modelviews( glm::mat4 const *Modelviews, std::size_t const Count );
	// the room for Count modelviews in the instance buffer of the frame, for the gpu to write. returns: base instance of the first
	std::uint32_t Reserve_Instance_Modelviews( std::size_t const Count );
	// binds the instance buffer of the frame for the vertex shaders (INSTANCE_SSBO_BINDING)
	void Bind_Instance_Stream() const;
	// the bounding sphere of a geometry chunk in the space of its vertices, w the radius (negative if there's none)
	glm::vec4 const &Chunk_Sphere( gfx::geometry_handle const &Geometry );

	// Chunk_Sphere() of the chunks asked about, dropped when their vertices change (Replace(), Append())
	std::unordered_map<std::uint64_t, glm::vec4> m_chunkspheres;

	// --- the materials and their programs (opengl46materials.cpp) ---
	// the parts of Bind_Material(): the programs of the depth passes, the one of the probe of the cab, the textures of the colour pass
	void bindDepthMaterial( material_handle const Material, opengl_material::texture_set const &textures );
	void bindCabProbeMaterial( int const Prepassclass, texture_handle const Texture );
	void bindMaterialTextures( opengl_material::texture_set const &textures );
	// how the depth prepass treats the material: 0 left out, 1 drawn without alpha test, 2 with the alpha test of the diffuse texture
	int Prepass_Class( material_handle const Material );
	// a texture the worker thread which read it found every texel of passing the alpha test (texture_source::data_alphakept): the
	// sun shadows and the depth prepass draw it with the programs without the test, which give the same depth with the early depth
	// test and without reading the texture
	bool Texture_Passes_Alpha_Test( texture_handle const Texture ) const;
	// the program Bind_Material() binds for the material, nullptr when it binds none
	gl::program const *Indirect_Program( material_handle Material ) const;
	// the variant of a material program for multi draws (built with MODEL_DRAWS), made the first time it's asked for.
	// nullptr if there's none (a program not fetched by Fetch_Shader(), or one which didn't compile)
	gl::program *Multidraw_Program( gl::program const *Program );
	// the program of the sun shadows of a material which moves its vertices in its own vertex shader (mat_<name>.vert, see
	// Fetch_Shader()): that shader with MATERIAL_SHADOW and the shadow fragment shader (Alphatest: alphashadowmap.frag).
	// nullptr for the materials of the common vertex shader, which the shadow programs draw as they are
	gl::program *Material_Shadow_Program( material_handle const Material, bool const Alphatest );

	std::unordered_map<gl::program const *, int> m_prepassclasses;
	std::unordered_map<gl::program const *, std::unique_ptr<gl::program>> m_multidrawprograms;
	// the material programs with a vertex shader of their own (mat_<name>.vert), and their programs of the sun shadows
	std::unordered_set<gl::program const *> m_ownvertexprograms;
	std::array<std::unordered_map<gl::program const *, std::unique_ptr<gl::program>>, 2> m_materialshadowprograms;
	bool m_bindmultidraw { false }; // Bind_Material() binds the variant of the material program for multi draws

	// Prewarm_Shaders(): the programs to draw with, the next one, and a small target of the formats of the colour pass with a
	// triangle of no area to draw
	struct shader_prewarm
	{
		bool started{ false };
		std::vector<gl::program *> programs;
		std::size_t next{ 0 };
		std::size_t water{ 0 }; // programs of the windscreen water made ahead
		bool water_done{ false };
		std::unique_ptr<gl::renderbuffer> color;
		std::unique_ptr<gl::renderbuffer> depth;
		std::unique_ptr<gl::renderbuffer> motion;
		std::unique_ptr<gl::framebuffer> target;
		// one model block for the variants of the multi draws, which read theirs from a storage buffer (MODEL_DRAW_SSBO_BINDING)
		std::unique_ptr<gl::ssbo> draws;
		gfx::geometrybank_handle bank{};
		gfx::geometry_handle triangle{};
	};

	shader_prewarm m_prewarm;

	void startPrewarm(); // the programs gathered and the target made

	// --- the instances culled on the gpu and their indirect draws (opengl46indirect.cpp) ---
	// draws the instances queued in the pass from the result of the gpu culling (Global.gfx_gpucull 1): makes the depth
	// pyramid of the occlusion test, runs the culling, walks the submodel trees of the groups once per lod band to record
	// the draws (m_indirectdraws, m_indirectcommands), has their instances filled in, then draws them with indirect draws,
	// their depth first (Global.gfx_depthprepass). inside the depth pass of the whole scene only their depth is drawn, their
	// colour waits for the colour pass (Render_Instances_Indirect_Colour()). in two phases
	// (Global.gfx_gpucull_occlusion_instances) the instances seen in the previous frame are drawn first (their depth, or
	// their colour without the prepass), the pyramid is made again and the other instances are culled against it
	void Render_Instances_Indirect();
	// the same for the passes culled on the gpu other than the main view (Global.gfx_gpucull_shadows, _reflections,
	// _shadows_headlights, _shadows_lamps): the cascades of the sun shadows and the maps of headlights and lamps, drawn with the
	// shadow programs (the cube ones for the lamps), and the faces of the environment map, drawn with the programs of the
	// materials like the main view. no occlusion test, no depth prepass, one phase
	void Render_Instances_Indirect_Pass();
	// the walk of the submodel trees of the groups culled by Cull, once per lod band, which records their draws
	// (m_indirectdraws, m_indirectcommands; Walk_Indirect_Draws()), puts them in order for multi draws and has Cull fill in their
	// commands
	void Record_Indirect_Draws( opengl46_instance_cull &Cull );
	// the culling the pass under way feeds (Begin_Pass_Cull()), always one of this renderer
	opengl46_instance_cull &Pass_Cull() { return static_cast<opengl46_instance_cull &>( *m_passcull ); }
	// draws of the instances made, and the gl calls which made them
	struct indirect_counts {
		std::uint32_t draws { 0 };
		std::uint32_t calls { 0 };
		indirect_counts &operator+=( indirect_counts const &Other ) {
			draws += Other.draws;
			calls += Other.calls;
			return *this; }
	};
	// the recorded draws of the instances, with the commands of the given set: their depth with the programs of the depth
	// prepass, with the state of the prepass already set, the same with the state set for it and the time measured outside
	// the depth pass of the whole scene, and their colour. the command buffer and the instances are bound by the caller.
	// with multi draws (m_indirectmultidraw) the draws which follow one another with the same state go in one call
	indirect_counts Render_Instances_Indirect_Depth( opengl46_instance_cull::command_set const Set );
	// the ones of a class of the depth prepass (Prepass_Draw_Class()), and the end of the run of them from First which goes in one multi
	// draw with the Texture of the alpha test
	indirect_counts drawIndirectDepthClass( opengl46_instance_cull::command_set const Set, int const Prepassclass );
	std::size_t indirectDepthRunEnd( std::size_t const First, int const Prepassclass, texture_handle const Texture );
	// one multi draw of the recorded draws from First to Last, which have the same state
	void drawIndirectRun( opengl46_instance_cull::command_set const Set, std::size_t const First, std::size_t const Last, indirect_counts &Counts );
	indirect_counts Render_Instances_Indirect_Prepass( opengl46_instance_cull::command_set const Set, gl::gpu_timer &Timer );
	indirect_counts Render_Instances_Indirect_Colour( opengl46_instance_cull::command_set const Set );
	// the recorded draws of a shadow pass with the shadow programs, the way Bind_Material_Shadow() picks them
	indirect_counts Render_Instances_Indirect_Shadow( opengl46_instance_cull::command_set const Set );
	// whether the shadow of a material is drawn with its own vertex shader, the program of the multi draws of the shadows of the pass,
	// and the end of the run of the draws from First which goes in one multi draw with the Texture of the alpha test
	bool ownVertexShadow( material_handle const Material );
	gl::program *shadowMultidrawProgram( bool const Alphatest );
	std::size_t indirectShadowRunEnd( std::size_t const First, texture_handle const Texture );
	// the steps of Render_Instances_Indirect(): the depth pyramid for the occlusion test (false: no test); the instances seen in the
	// previous frame drawn, their depth or their colour (returns: the part of the times it counts to); what was drawn left for the
	// colour pass, or counted
	bool setupOcclusion( opengl46_instance_cull::occlusion_setup &Occlusion );
	double &drawSeenInstances( bool const Depthfirst, indirect_counts &Prepasscounts, indirect_counts &Colourcounts );
	void countInstanceDraws( indirect_counts const &Prepasscounts, indirect_counts &Colourcounts, opengl46_instance_cull::command_set const Colourset );
	// multi draws of the recorded draws (Global.gfx_gpucull_multidraw), put in order by Order_Indirect_Draws(): places their
	// model blocks in the buffer of the frame (m_drawblockstream), in the same order
	void Upload_Indirect_Blocks();
	// binds the model blocks of Count recorded draws from First for the programs of the multi draws (MODEL_DRAW_SSBO_BINDING)
	void Bind_Indirect_Blocks( std::size_t const First, std::size_t const Count );
	// the texture of the alpha test of the sun shadows of a material, none when the test can go (Texture_Passes_Alpha_Test())
	texture_handle Indirect_Shadow_Texture( material_handle const Material ) const override;
	// the class of the prepass program which draws a recorded draw, with the texture of the alpha test (Render_Instances_Indirect_Depth())
	int Prepass_Draw_Class( indirect_draw const &Draw, texture_handle &Texture );
	// the colour of the instances culled and recorded by the depth pass of the whole scene (m_indirectcolourpending)
	void Render_Instances_Indirect_Pending();

	// culling of instances in compute passes, run along the first color pass of the main viewport of a frame
	// when Global.gfx_gpucull is set: the instances of the pass are drawn from its result (1), or the result is compared
	// with the one of the cpu (2)
	opengl46_instance_cull m_instancecull;
	unsigned int m_instancecullframe { ~0u }; // frame it last ran in
	// the cullings of the cascades of the sun shadows (Global.gfx_gpucull_shadows), with records and programs shared with
	// m_instancecull
	std::array<opengl46_instance_cull, 3> m_shadowcull;
	opengl46_instance_cull *m_indirectcull { &m_instancecull }; // the one the recorded draws (m_indirectdraws) were culled by
	// with m_indirectcolourpending: the instances were culled in the depth pass of the scene, the colour pass draws them from the
	// recorded draws
	opengl46_instance_cull::command_set m_indirectcolourset { opengl46_instance_cull::command_set::first }; // with these commands
	// depth pyramid for the occlusion test of the gpu culling
	opengl46_hiz m_hiz;
	opengl46_timbers m_timbers; // the instances of the sleepers and timbers of the tracks on the gpu

	// cpu time of the parts of the culling and the draws of the instances of the main view (Render_Instances_Indirect() and
	// _Pending()), for the panel: the depth of the recorded walk of the scene drawn before the culling, the depth pyramids, the
	// culling passes, the walks with putting the draws in order, the depth and the colour of the instances
	struct cull_parts {
		double scenedepth { 0.0 };
		double pyramid { 0.0 };
		double culling { 0.0 };
		double record { 0.0 };
		double depth { 0.0 };
		double colour { 0.0 };
	};

	cull_parts m_cullparts;
	// multi draws of the recorded draws: whether they were recorded for them (ordered, their model blocks uploaded), and where
	// the blocks are
	bool m_indirectmultidraw { false };
	GLuint m_indirectblockbuffer { 0 };
	GLintptr m_indirectblockoffset { 0 };
	std::uint64_t m_indirectblockgeneration { 0 };
	// working space of Upload_Indirect_Blocks(), kept between frames
	std::vector<gl::model_ubs> m_indirectblocks;
	// the model blocks of the multi draws, one buffer for each of the last frames like model_ubo (nullptr: no multi draws)
	std::unique_ptr<gl::frame_stream> m_drawblockstream;
	// programs of the multi draws: the vertex shader of the materials, variants of the material programs, of the depth prepass
	std::unique_ptr<gl::shader> m_vertex_multidraw_shader;
	std::unique_ptr<gl::program> m_prepass_multidraw_shader;
	std::unique_ptr<gl::program> m_prepass_alpha_multidraw_shader;
	std::unique_ptr<gl::program> m_shadow_multidraw_shader; // and of the sun shadows
	std::unique_ptr<gl::program> m_alpha_shadow_multidraw_shader;
	gl::gpu_timer m_prepasstimer;
	gl::gpu_timer m_prepassfirsttimer; // of the instances drawn first, in two phases

	// --- the depth pass of the whole scene and the record of its walk (opengl46scenerecord.cpp) ---
	// the recorded walk of the colour pass (Global.gfx_depthprepass_replay): a draw with the state it was made with
	struct scene_draw {
		gl::model_ubs ubs;
		material_handle material { null_handle }; // bound last before it (Bind_Material())
		TSubModel const *submodel { nullptr };
		std::uint32_t seed { 0 }; // TSubModel::iVariantSeed then
		std::uint32_t variant { 0 }; // TSubModel::VariantId() then: which textures of the material were bound
		std::uint32_t chunkfirst { 0 }; // in m_scenechunks
		std::uint32_t chunkcount { 0 };
		std::uint32_t instancecount { 0 }; // instanced draw (Render_Instanced(), Render_Sleepers()), 0 if not
		std::uint32_t instancebase { 0 };
		GLuint instancebuffer { 0 }; // the instance buffer of the frame the matrices of the instances went to
		std::uint32_t header { 0 }; // the light header (m_sceneheaders) it is lit with
		texture_handle prepasstexture { null_handle }; // of the alpha test of the depth pass
		int prepassclass { 0 }; // Prepass_Class(), 0 as well for what the depth pass leaves out (blending, opacity < 0)
		bool blending { false };
		bool batch { false }; // drawn with draw_batch() (neighbouring tracks)
		bool twosided { false }; // its faces not culled (walk_two_sided())
		bool instances { false }; // no draw: the colour of the instances culled in the walk goes here
	};
	struct scene_chunk {
		gfx::geometry_handle geometry;
		std::uint32_t draw;
		bool depth; // drawn in the depth pass
	};
	using light_header = std::array<std::uint8_t, gl::LIGHT_HEADER_SIZE>;
	// working space of Render_Scene_Prepass(): a chunk drawn and what its run has in common
	struct scene_prepass_item {
		int prepassclass;
		texture_handle texture;
		std::uint32_t bank;
		unsigned int type;
		std::uint32_t indexed;
		GLuint instancebuffer; // 0 for a draw which isn't instanced, which reads the identity every buffer starts with
		bool twosided;
		std::uint32_t chunk;
		gl::instance_draw_command command;
		auto tie() const {
			return std::tie( prepassclass, texture, bank, type, indexed, instancebuffer, twosided, chunk ); }
		// drawn with the same state as Other
		bool sameRun( scene_prepass_item const &Other ) const {
			return ( prepassclass == Other.prepassclass )
				&& ( texture == Other.texture )
				&& ( bank == Other.bank )
				&& ( type == Other.type )
				&& ( indexed == Other.indexed )
				&& ( instancebuffer == Other.instancebuffer )
				&& ( twosided == Other.twosided ); }
	};
	// depth of the whole opaque scene of the colour pass, before its colour (Global.gfx_depthprepass_scene): the colour pass
	// walks the scene a second time, Bind_Material() binds the programs of the depth prepass and draw() leaves out what they
	// can't draw. with Global.gfx_depthprepass_replay the walk of the colour pass is made here, once: its opaque draws are
	// recorded (Record_Scene_Draw()), their depth is drawn from the record (Render_Scene_Prepass()) and the colour pass draws
	// them from it (Render_Scene_Colour()). Future: the motion matrix the colour pass draws the region with. Contactonly: the
	// depth is drawn only for the contact shadows, which need it within their reach
	void Render_Scene_Depth( glm::mat4 const &Future, bool const Contactonly );
	// notes a draw of the walk recorded by Render_Scene_Depth(): the chunks drawn, with the state the walk left for them
	void Record_Scene_Draw( std::span<gfx::geometry_handle const> const Chunks, bool const Batch );
	// the parts of Record_Scene_Draw(): the class of the prepass program of a draw with the texture of its alpha test, and whether the
	// depth pass draws a chunk of it. Scale: of its model, for the bounding sphere of the chunk
	void setSceneDrawClass( scene_draw &Draw );
	bool sceneChunkDepth( scene_draw const &Draw, gfx::geometry_handle const &Geometry, float const Scale );
	// draws the depth of the recorded draws not drawn yet, in runs of the same program, bank and texture of the alpha test,
	// with multi draws when there are any. the depth pyramid of the occlusion test and the cursor of the editor take the depth
	// drawn so far, and the end of the walk the rest
	void Render_Scene_Prepass();
	void gatherScenePrepass();
	void drawScenePrepassMulti( GLuint &boundinstances ); // a multi draw for each run
	void drawScenePrepass( GLuint &boundinstances ); // one by one, without multi draws
	// the end of the run of m_sceneprepassitems from First which are drawn with the same state, and that state set, where it isn't yet
	// (boundclass, boundinstances); false: the run can't be drawn
	std::size_t scenePrepassRunEnd( std::size_t const First ) const;
	bool bindScenePrepassItem( scene_prepass_item const &item, bool const Multidraw, int &boundclass, GLuint &boundinstances );
	// the colour of the recorded draws, in the order of the walk, with the programs of their materials
	void Render_Scene_Colour();
	// the parts of Render_Scene_Colour(): the light header a draw is lit with put in the light buffer when it's not the Current one, and
	// the chunks of a draw drawn, with the instance buffer it reads
	void useSceneHeader( std::uint32_t const Header, std::uint32_t &Current );
	void drawSceneGeometry( scene_draw const &Draw, GLuint &Boundinstances );
	// whether the depth pass of the whole scene draws the material bound last (Bind_Material()) and the geometry
	bool Scene_Depth_Draws( gfx::geometry_handle const &Geometry ) const;

	// depth prepass: programs and the class of the material programs (see Prepass_Class())
	std::unique_ptr<gl::program> m_prepass_shader;
	std::unique_ptr<gl::program> m_prepass_alpha_shader;
	// depth pass of the whole scene (Render_Scene_Depth())
	bool m_scenedepthpass { false }; // inside it: Bind_Material() and draw() work for the depth
	bool m_scenedepthskip { true }; // the material bound last isn't drawn in it
	bool m_scenedepthdrawn { false }; // it was drawn for the colour pass under way, which skips what was done in it already
	debug_stats m_scenedepthstats; // of its last run
	double m_scenedepthcputime { 0.0 }; // ms
	gl::gpu_timer m_scenedepthtimer;
	bool m_scenerecording { false }; // inside the walk of Render_Scene_Depth(): draw(), Bind_Material(), upload_light_header() record
	bool m_scenerecorded { false }; // the colour pass under way draws the record
	bool m_scenereplayed { false }; // the last depth pass of the scene was drawn from a record
	bool m_scenedepthreach { false }; // the depth pass leaves out the draws lying whole farther than m_scenedepthlimit
	float m_scenedepthlimit { 0.f };
	material_handle m_scenematerial { null_handle }; // what Bind_Material() bound last in the walk
	TSubModel const *m_scenesubmodel { nullptr };
	std::uint32_t m_sceneseed { 0 };
	std::uint32_t m_scenevariant { 0 };
	std::vector<scene_draw> m_scenedraws;
	std::vector<scene_chunk> m_scenechunks;
	std::vector<gfx::geometry_handle> m_scenegeometry; // the chunks of m_scenechunks, for draw_batch()
	std::vector<light_header> m_sceneheaders; // the first one is in the light buffer when the walk begins
	std::size_t m_sceneflushed { 0 }; // chunks Render_Scene_Prepass() went through
	std::vector<scene_prepass_item> m_sceneprepassitems;
	std::vector<gl::model_ubs> m_sceneprepassblocks;
	std::vector<gl::instance_draw_command> m_sceneprepasscommands;
	// the commands of the multi draws of the depth pass, one buffer for each of the last frames (nullptr: no multi draws)
	std::unique_ptr<gl::frame_stream> m_scenecommandstream;
	// of the last recorded walk: parts drawn (chunks of geometry; neighbouring tracks are drawn together), those of them drawn in
	// the depth pass and its gl calls, and those left out of it as farther than the reach of the contact shadows
	std::uint32_t m_scenerecordedparts { 0 };
	std::uint32_t m_sceneprepassdraws { 0 };
	std::uint32_t m_sceneprepasscalls { 0 };
	std::uint32_t m_scenebeyondreach { 0 };

	// --- the release and the read ahead of textures (opengl46textureprefetch.cpp) ---
	// has the data of the textures read ahead of the camera
	void Update_Texture_Prefetch();
	// the parts of the read ahead of textures
	void Prefetch_Material( material_handle const Material, glm::dvec3 const &Camera ) override;
	void Prefetch_Model( TModel3d *Model, glm::dvec3 const &Camera );
	void Prefetch_Cell( scene::basic_section &Section, std::size_t const Cellindex, glm::dvec3 const &Camera, double const Range, double const Margin );
	void Prefetch_Instances( scene::basic_cell::instance_sequence const &Instances, glm::dvec3 const &Camera, double const Margin );
	void Prefetch_Vehicles( glm::dvec3 const &Camera, double const Range );

	gfx::ModelTextures modelTextures; // for the keeping and the read ahead of textures
	// the read ahead of textures (Update_Texture_Prefetch()): the cell it goes on with
	// the texture read ahead, and gathered while the surroundings of a place are (Collect_Start_Textures())
	void Prefetch_Texture( texture_handle const Texture, glm::dvec3 const &Camera );
	void Collect_Start_Textures( bool const Collect ) override;
	std::size_t Make_Start_Textures() override;
	void Prefetch_Surroundings( glm::dvec3 const &Camera ) override;
	std::vector<texture_handle> m_starttextures;
	glm::dvec3 m_startorigin { 0.0 };
	bool m_collectstart { false };
	std::size_t m_prefetchcursor { 0 };
	std::chrono::steady_clock::time_point m_prefetchvehicletime;
	std::chrono::steady_clock::time_point m_prefetchdroptime;

	// --- what is under the cursor (opengl46picking.cpp) ---
	void renderControlPicking();
	void renderSceneryPicking();
	// the parts of Update_Mouse_Position(): the point under the cursor from the depths read back, and the depths of the block asked for
	void readCursorDepths();
	void requestCursorDepths( gfx::CursorBlock const &Block );

	std::vector<std::function<void(TSubModel const *, glm::vec2)>> m_control_pick_requests;
	std::vector<std::function<void(scene::basic_node *)>> m_node_pick_requests;
	TSubModel const *m_pickcontrolitem{nullptr};
	scene::basic_node *m_picksceneryitem{nullptr};
	// the point of the scene under the cursor of the editor, in world space (Update_Mouse_Position())
	glm::dvec3 m_worldmouseposition { 0.0 };
	bool m_mouseknown { false }; // whether the cursor hit anything yet
	bool m_mousehit { false };
	gfx::CursorBlock cursorBlock; // the depths around the cursor asked of the gpu
	std::unique_ptr<gl::framebuffer> m_pick_fb;
	std::unique_ptr<opengl_texture> m_pick_tex;
	std::unique_ptr<gl::renderbuffer> m_pick_rb;
	std::unique_ptr<gl::program> m_pick_surface_shader;
	std::unique_ptr<gl::program> m_pick_shader;
	std::unique_ptr<gl::pbo> m_picking_pbo;
	std::unique_ptr<gl::pbo> m_picking_node_pbo;
	std::unique_ptr<gl::pbo> m_depth_pointer_pbo;
	std::unique_ptr<gl::framebuffer> m_depth_pointer_fb;
	std::unique_ptr<gl::renderbuffer> m_depth_pointer_rb;

	// --- model previews (opengl46preview.cpp) ---
	struct PreviewView;
	struct PreviewCrop;
	// extends provided bounds with the geometry of the submodel and its siblings and children visible in a preview
	void Preview_Bounds( TSubModel const *Submodel, glm::dmat4 const &Transform, glm::dvec3 &Min, glm::dvec3 &Max ) const;
	// prepares the offscreen targets of model previews for images of specified size
	bool Preview_Targets( glm::ivec2 const Size );
	// draws the instance on its own with the current render pass settings
	void Preview_Model( TAnimModel *Instance, float const Squaredistance, bool const Alpha );
	// what a preview shows: draws it with the current render pass settings, the opaque or the translucent parts
	using preview_draw = std::function<void( bool const Alpha )>;
	// the camera of a preview, and what it sees where there's no model
	struct preview_view
	{
		glm::ivec2 size { 0 };
		glm::dvec3 eye { 0.0 };
		glm::mat4 view { 1.f };
		glm::mat4 projection { 1.f };
		float background { 0.f };
	};
	// draws the lit model into the hdr preview target, marking in its stencil the pixels covered by the model
	void Preview_Color( function_ref<void( bool )> Draw, preview_view const &View, bool const Shadows );
	// draws the shadow map of the model within Extent metres of Centre, seen from the sun by a camera at Eye
	void Preview_Shadows( function_ref<void( bool )> Draw, glm::dvec3 const &Centre, float const Extent, glm::dvec3 const &Eye );
	// the light of a preview: the sun shining towards the model from Tosun
	void Preview_Light( glm::dvec3 const &Tosun );
	// the hdr preview target through the tonemapping, into the ldr one
	void Preview_Tonemap( glm::ivec2 const Size );
	// the steps of Render_Preview(): the camera placed to see the whole model (false: there's nothing of it), the light, what it
	// shows, the part of the view the model covers (false: it covers nothing)
	bool placePreviewCamera( PreviewView &view ) const;
	void setPreviewSunlight( PreviewView const &view );
	preview_draw previewDraw( PreviewView const &view );
	bool fitPreviewCrop( PreviewView const &view, int const targetSize, PreviewCrop &crop );
	// offscreen targets of model previews
	struct preview_targets
	{
		glm::ivec2 size { 0 };
		std::unique_ptr<opengl_texture> hdr_tex;
		std::unique_ptr<gl::renderbuffer> hdr_rbds; // depth and stencil, the stencil marks pixels covered by the model
		std::unique_ptr<gl::framebuffer> hdr_fb;
		std::unique_ptr<opengl_texture> ldr_tex;
		std::unique_ptr<gl::framebuffer> ldr_fb;
	};

	preview_targets m_preview;

	// --- the debug windows and their data (opengl46debug.cpp) ---
	void draw_debug_ui();
	// the contents of its larger windows, and the window with the image of the picking
	void drawLightClusters();
	void drawSkyAndExposure();
	void drawInstanceCulling();
	void drawPickBuffer() const;

	bool debug_ui_active = false;

	// the debug data of the frame, in sections for the panel (m_debugsections). info_times() and info_stats() hold the same, joined
	void updateDebugInfo();
	std::string framePartTimes();
	std::string gpuStepTimes();
	std::string sceneStatistics();
	std::string sceneDepthStatistics() const;
	std::string contactShadowStatistics() const;
	std::string cullStatistics();
	// the rows of these cullings for the debug panel: their timings (Times) or their counts
	std::string Light_Shadow_Cull_Info(bool const Times);
	// what the process and its parts keep in memory, for the debug panel, gathered every 2 s; whether the card tells its memory
	// (GL_NVX_gpu_memory_info), -1 not asked yet
	void Update_Memory_Info();
	memory_report Memory_Report() const override;

	float m_framerate;
	std::string m_debugtimestext;
	std::string m_pickdebuginfo;
	std::string m_debugstatstext;
	std::vector<info_section> m_debugsections; // the same data in sections, for the debug panel
	std::string m_memorytext;
	std::chrono::steady_clock::time_point m_memorytime {};
	int m_nvxmemory { -1 };
	std::optional<gl::query> m_timequery;
	GLuint64 m_gllasttime = 0;
	// gpu time of the parts of the frame, marks put one after another through the main view (the context of m_window)
	gl::gpu_timeline m_gputimeline;

	// cpu time of the same parts, marked at the same places: a part lasts from its mark to the next one, the parts of the same
	// name are added up in a frame and averaged over the frames the way Timer::stopwatch averages
	struct cpu_timeline {
		struct part {
			char const *name;
			float time { 0.f }; // average, ms
			float frame { 0.f }; // in the frame under way, ms
		};
		std::vector<part> parts; // in the order they came first
		std::size_t current { 0 };
		std::chrono::steady_clock::time_point mark;
		bool active { false };
		// starts the frame with its first part. the names are kept as pointers: string literals
		void begin( char const *Name );
		// ends the part under way and starts the next one
		void next( char const *Name );
		void end();
		// average of the part of the name, or none
		std::optional<float> time( char const *Name ) const;
	};

	cpu_timeline m_cputimeline;

	// --- the opengl side of imgui (opengl46imgui.cpp) ---
	class opengl46_imgui_renderer : public imgui_renderer
	{
		bool Init() override;
		void Shutdown() override;
		void BeginFrame() override;
		void Render() override;
		using imgui_renderer::Create_Image;
		std::uint64_t Create_Image(std::uint8_t const *Rgba, int const Width, int const Height, image_options const &Options) override;
		std::uint64_t Update_Image(std::uint64_t const Image, std::uint8_t const *Rgba, int const Width, int const Height, image_options const &Options) override;
		void Release_Image(std::uint64_t const Image) override;
	};

	opengl46_imgui_renderer m_imgui_renderer;

	imgui_renderer* GetImguiRenderer() override {
	  return &m_imgui_renderer;
	}
};

//---------------------------------------------------------------------------
