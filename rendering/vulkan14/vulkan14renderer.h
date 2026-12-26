/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vulkan 1.4 renderer, picked with gfxrenderer vulkan: the gpu, the windows with their
// swapchains, the frames in flight, the memory and the uploads, the shaders and the pipelines, the pushed descriptors, the passes
// with their barriers and gpu times, the textures and the user interface (imgui) with the launcher (the track R of the plan), and
// the scene (the track D): the geometry, the materials, the passes of the colour of the scene with the sun shadows, the
// environment map and the post-processing, the picking, the screenshots, the extra viewports and the light clusters. the scene
// is walked by the walk shared with the opengl renderer (gfx::scene_walk), whose draws this renderer records.
//
// the vulkan headers stay in the files of rendering/vulkan14: the objects of the api live in vulkan14_renderer::context

#pragma once

#include "rendering/renderer.h"
#include "rendering/geometrybank.h"
#include "rendering/light.h"
#include "rendering/lightarray.h"
#include "utilities/Globals.h"
#include "rendering/common/wiperrubber.h"
#include "rendering/common/glassinsects.h"
#include "rendering/common/scenewalk.h"
#include "rendering/common/locallights.h"
#include "rendering/common/skylight.h"
#include "rendering/common/weatherstate.h"
#include "rendering/common/precipitationtexture.h"
#include "rendering/common/shadowfit.h"
#include "rendering/common/gpuparticles.h"
#include "rendering/common/settledsize.h"
#include "rendering/common/temporalaa.h"
#include "rendering/common/freecameramotion.h"
#include "rendering/common/screenreflections.h"
#include "rendering/common/fieldinsects.h"
#include "rendering/common/moths.h"
#include "rendering/particles.h"
#include "model/material.h"
#include "vehicle/Camera.h"
#include "gl/ubo.h"
#include "vr/vr_interface.h"
#ifdef __APPLE__
#include "rendering/vulkan14/vulkan14metalfx.h"
#endif

#include <array>
#include <chrono>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <string_view>

class world_environment;
class cSun;
class cMoon;
class CSkyDome;
struct texture_source;
struct VkExtent2D;
struct VkRenderingInfo;
struct VkDescriptorImageInfo;
namespace vk14
{
struct scene_program;
struct target_formats;
class image;
class compute_kernel;
struct draw_constants;
enum class blend_mode;
enum class pass_set_kind;
class instance_cull;
struct image_use;
struct ray_draw;
struct chunk_source;
struct skin_state;
class command_stream;
struct glare_point;
class swapchain;
} // namespace vk14

class vulkan14_renderer : public gfx_renderer, public gfx::scene_walk
{
  public:
	vulkan14_renderer();
	// a walker (the stage M2): walks the passes the main renderer gives it on a thread of its own, drawing with what the main renderer
	// draws with (the objects of the api, the geometry, the materials, the textures). it isn't a renderer of the application
	explicit vulkan14_renderer(vulkan14_renderer &Main);
	~vulkan14_renderer() override;

	// lifecycle
	bool Init(GLFWwindow *Window) override;
	bool AddViewport(extraviewport_config const &conf) override;
	bool AddTextureWindow(GLFWwindow *Window, ITexture const *Texture, glm::vec2 const &Offset, glm::vec2 const &Scale) override;
	void RemoveTextureWindow(GLFWwindow const *Window) override;
	void Shutdown() override;
	bool Render() override;
	std::pair<std::size_t, std::size_t> Prewarm_Shaders(double const Milliseconds) override;
	void SwapBuffers() override;
	std::unique_ptr<gfx::loading_canvas> Lend_Window() override; // vulkan14loading.cpp
	float Framerate() override;
	// geometry
	gfx::geometrybank_handle Create_Bank() override;
	// the vertex buffers of its bank are storage buffers too, written by skin.comp (vulkan14skinning.cpp)
	gfx::geometrybank_handle Create_Skinning_Bank() override;
	gfx::geometry_handle Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
	gfx::geometry_handle Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
	// the compact streams stay as they are: the bank of an EU07M model keeps them on the gpu, 28 bytes a vertex
	gfx::geometry_handle Insert_Compact(gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override;
	// until a compact variant of a program fails to compile (vk14::compact_layout_usable())
	bool Keeps_Compact() const override;
	std::vector<std::string> Memory_Lines() override;
	// the streaming of the geometry (modelstreaming)
	bool Streams_Geometry() const override;
	void Stream_Bank(gfx::geometrybank_handle const &Bank, std::shared_ptr<gfx::geometry_source const> Source) override;
	gfx::geometry_handle Insert_Streamed(gfx::geometrybank_handle const &Bank, int const Type) override;
	void Pin_Bank(gfx::geometrybank_handle const &Bank) override;
	void Touch_Bank(gfx::geometrybank_handle const &Bank, float const Priority) override;
	bool Streams_Banks() const override;
	bool Bank_Settled(gfx::geometrybank_handle const &Bank, float const Priority) override;
	bool Supply_Bank(gfx::geometrybank_handle const &Bank, gfx::bank_data &Data) override;
	// the streaming of the textures (gfx.textures.streaming): read ahead by the prefetch of the models
	bool Prefetches_Textures() const override;
	void Prefetch_Textures(TModel3d *Model, material_data const *Skins, glm::dvec3 const &Origin) override;
	std::size_t Textures_Being_Read() const override;
	void Collect_Start_Textures(bool const Collect) override;
	std::size_t Make_Start_Textures() override;
	void Prefetch_Material(material_handle const Material, glm::dvec3 const &Origin) override;
	bool Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, std::size_t const Offset = 0) override;
	bool Replace_Indexed(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry) override;
	bool Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type) override;
	void Erase(gfx::geometry_handle const &Geometry) override;
	void ClearBank(gfx::geometrybank_handle const &Bank) override;
	bool Skin_Geometry(gfx::geometry_handle const &Geometry, std::shared_ptr<skinning::skinned_geometry const> const &Source, std::span<glm::mat4 const> Palette) override;
	gfx::index_array const &Indices(gfx::geometry_handle const &Geometry) const override;
	gfx::vertex_array const &Vertices(gfx::geometry_handle const &Geometry) const override;
	gfx::position_array Positions(gfx::geometry_handle const &Geometry) const override;
	gfx::userdata_array const &UserData(gfx::geometry_handle const &Geometry) const override;
	int Primitive(gfx::geometry_handle const &Geometry) const override;
	// the sleepers and timbers are drawn by the walk of the scene (gfx::scene_walk), as in the opengl renderer
	bool Draws_Timbers() const override { return true; }
	// materials
	material_handle Fetch_Material(std::string const &Filename, bool const Loadnow = true) override;
	material_handle Matte_Material(material_handle const Material) override;
	material_handle Tinted_Material(material_handle const Material, glm::vec3 const &Colour) override;
	material_handle Blend_Material(material_handle const Material, std::array<material_handle, 3> const &Others) override;
	bool Blendable_Material(material_handle const Material) override;
	void Bind_Material(material_handle const Material, TSubModel const *sm = nullptr, lighting_data const *lighting = nullptr) override;
	IMaterial const *Material(material_handle const Material) const override;
	material_handle Terrain_Material(material_handle const Reuse, std::vector<gfx::terrain_layer> const &Layers, int const Samples, std::uint8_t const *Weights, glm::vec3 const &Placement,
	                                 int const HoleSamples = 0, std::uint8_t const *Holes = nullptr) override;
	void Terrain_Release(material_handle const Material) override;
	void Terrain_Material_Grass(material_handle const Material, gfx::far_grass_paint const &Paint) override;
	void Terrain_Grass(std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks) override;
	// shaders
	std::shared_ptr<gfx::shader_program> Fetch_Shader(std::string const &name) override;
	std::string Shader_Name(std::shared_ptr<gfx::shader_program> const &Program) const override;
	// textures
	texture_handle Fetch_Texture(std::string const &Filename, bool const Loadnow = true, GLint format_hint = GL_SRGB_ALPHA) override;
	void Bind_Texture(texture_handle const Texture) override;
	void Bind_Texture(std::size_t const Unit, texture_handle const Texture) override;
	ITexture &Texture(texture_handle const Texture) override;
	ITexture const &Texture(texture_handle const Texture) const override;
	void Unload_Texture(texture_handle const Texture) override;
	// picking
	void Pick_Control_Callback(std::function<void(TSubModel const *, glm::vec2 const)> const &Callback) override;
	void Pick_Node_Callback(std::function<void(scene::basic_node *)> const &Callback) override;
	TSubModel const *Pick_Control() const override;
	scene::basic_node const *Pick_Node() const override;
	void Forget_Node(scene::basic_node const *Node) override;
	glm::dvec3 Mouse_Position() const override;
	bool Mouse_Hit() const override;
	glm::mat4 Camera_View_Matrix() const override;
	glm::mat4 Camera_Projection_Matrix() const override;
	glm::dvec3 Camera_Position() const override;
	// maintenance
	void Update(double const Deltatime) override;
	// reflex (gfx.reflex): the sleep of the driver before the simulation of the frame
	void Frame_Start() override;
	void Update_Pick_Control() override;
	void Update_Pick_Node() override;
	glm::dvec3 Update_Mouse_Position() override;
	bool Debug_Ui_State(std::optional<bool> State) override;
	// debug
	std::string const &info_times() const override;
	std::string const &info_stats() const override;
	// ui
	imgui_renderer *GetImguiRenderer() override;
	void MakeScreenshot() override;
	void MakeInterfaceScreenshot() override;
	bool Render_Preview(TAnimModel *Instance, int const Size, int const Margin, bool const Shadows, std::vector<std::uint8_t> &Image) override;

	static std::unique_ptr<gfx_renderer> create_func();
	// how the application makes the windows of the renderer, and whether it can run on the machine
	static gfx_backend_desc backend_desc();

  private:
	// the objects of the vulkan api (vulkan14context.h)
	struct context;

	// a new geometry bank; Skinned: its plain vertex buffer is written by the skinning too (Create_Skinning_Bank())
	gfx::geometrybank_handle makeBank(bool const Skinned);

	// a viewport the scene is drawn to: the main window, an extra viewport (a window of its own or the main window drawn with
	// another projection)
	struct viewport_config
	{
		// the size the scene is drawn at
		int width{0};
		int height{0};
		// the size of the image after the upscaling of dlss (the window); 0: the size above
		int output_width{0};
		int output_height{0};
		float draw_range{1.f};
		bool main{false};
		bool shadow{false}; // its view is taken into the sun shadows
		std::size_t window{0}; // the swapchain it goes to (vulkan14_renderer::context::windows)
		enum class vp_type
		{
			normal,
			custom,
			// the eyes of the vr headset: the left one is the main viewport, the right one has no window
			vr_left,
			vr_right
		};
		vp_type proj_type{vp_type::normal};
		viewport_proj_config projection{};
		bool eye() const
		{
			return (proj_type == vp_type::vr_left) || (proj_type == vp_type::vr_right);
		}
		vr_interface::eye_e vrEye() const
		{
			return proj_type == vp_type::vr_right ? vr_interface::eye_right : vr_interface::eye_left;
		}
		// the window of a viewport which has none (the right eye)
		static constexpr std::size_t noWindow{static_cast<std::size_t>(-1)};
	};
	// the viewport draws the scene as the main one does, with the maps the main one makes for the frame (the sun shadows, the
	// environment map) and the grass: the main viewport and both eyes of the vr headset, which have to look the same
	static bool sceneView(viewport_config const &Viewport)
	{
		return Viewport.main || Viewport.eye();
	}
	// the viewport has the effects of the main one worked out from its own image and its past frames (the temporal anti-aliasing,
	// the screen space and ray traced reflections, the contact shadows, the fog volume and the clouds of the view): the main
	// viewport, not an eye of the headset, whose other eye would be drawn without them
	static bool screenEffectsView(viewport_config const &Viewport)
	{
		return Viewport.main && (false == Viewport.eye());
	}
	// the sun of the frame, with the factor of the place drawn (tunnels)
	struct sun_light : public basic_light
	{
		float factor{1.f};
	};
	// a window of python.displaywindows (AddTextureWindow()): the texture shown in it, with a swapchain of context::windows
	struct TextureWindow
	{
		GLFWwindow const *window{nullptr};
		vk14::swapchain const *swapchain{nullptr};
		ITexture const *texture{nullptr};
		glm::vec2 offset{0.f};
		glm::vec2 scale{1.f};
	};

	using gfx::scene_walk::Render;
	using gfx::scene_walk::Render_Alpha;

	// the draws of the shared walk of the scene, recorded
	void walk_material(material_handle const Material, TSubModel const *Submodel = nullptr, lighting_data const *Lighting = nullptr) override;
	// its parts: the failure indicator, the parameters, the programs of the probe of the cab and of the depth prepass
	void walkInvalidMaterial(material_handle const Material);
	void setMaterialParams(opengl_material const &material, TSubModel const *walked, lighting_data const *Lighting);
	bool alphaTextureReady(texture_handle const Texture);
	void walkProbeMaterial(opengl_material::texture_set const &materialtextures, int const prepassclass);
	void walkDepthMaterial(material_handle const Material, opengl_material::texture_set const &materialtextures);
	void walk_shadow_material(material_handle const Material) override;
	// none for a texture made from a file of which every texel passes the alpha test (vk14::vulkan14_texture::passes_alpha_test()):
	// the program without the test draws the same depth, without reading the texture and with the early depth test
	texture_handle Indirect_Shadow_Texture(material_handle const Material) const override;
	// a made texture of which every texel passes the alpha test: its shadows and its depth prepass go without the test
	// (m_shadowskipalphatest)
	bool texture_passes_alpha_test(texture_handle const Texture) const;
	opengl_material const &walk_material_data(material_handle const Material) const override;
	opengl_material const &walk_material_data(TSubModel const *Submodel) const override;
	void walk_program(walk_shader const Program) override;
	void walk_texture(std::size_t const Unit, texture_handle const Texture) override;
	// the texture bound for the draws which follow, without what walk_texture() notes for the record of the walk
	void bindTexture(std::size_t const Unit, texture_handle const Texture);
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
	void walk_cull_face(bool const Enabled) override;
	void walk_two_sided(bool const Enabled) override;
	void walk_decal(bool const Enabled) override;
	void walk_glare(bool const Enabled) override;
	void walk_additive(bool const Enabled) override;
	void walk_glare_draw(TSubModel *Submodel, gfx::geometry_handle const &Geometry) override;
	void walk_light_query(TSubModel *Submodel, bool const Begin) override;
	// takes the results of the occlusion queries of the points of light of a frame the gpu is done with
	void read_glare_results(std::vector<vk14::glare_point> const &Points, std::vector<std::uint32_t> const &Results);
	// the points of light the last frame had no queries left for keep their glare whole; and the points nothing was heard of
	// for long are dropped, now and then
	void settle_glares();
	void walk_editor_cursor() override;
	bool walkMainView() const override
	{
		return (m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && m_current_viewport->main;
	}
	bool walkSceneView() const override
	{
		return (m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && sceneView(*m_current_viewport);
	}
	gfx::geometrybank_manager &walk_geometry() override;
	bool walk_indirect_source(gfx::geometry_handle const &Geometry, gfx::indirect_source &Source) override;
	// the walks of the groups of a culling split among the helpers (vulkan14walkers.cpp, the stage M3, gfx.vulkan.parallelmodels)
	bool walk_groups_parallel(std::size_t const Groups) override;
	void walk_groups_run(std::size_t const Tasks, std::function<void(gfx::scene_walk &Helper, std::size_t const Task)> const &Work) override;
	// the Work of a task by its helper; what it threw, if it did, goes to Failure, guarded by Mutex
	void runHelper(std::size_t const Task, std::function<void(gfx::scene_walk &Helper, std::size_t const Task)> const &Work, std::mutex &Mutex, std::exception_ptr &Failure);
	// the chunk with its data on the gpu (vk14::vulkan14_geometrybank::source()), its bank marked as used
	bool chunk_of(gfx::geometry_handle const &Geometry, vk14::chunk_source &Chunk);
	bool walk_blending_enabled() const override;
	void walk_region_begin() override;
	bool walk_instances_begin() override;
	void walk_instances_end() override;

	// the gpu culling of the instances (vulkan14indirect.cpp, the stage P5; opengl46_renderer::Render_Instances_Indirect() and the
	// rest): the cullings of the passes and the depth pyramid, made when the renderer starts
	bool init_cull();
	void destroy_cull();
	void ensure_cull();
	// the rendering of the pass under way, kept to be begun again where it was: it's ended for the compute passes of the culling
	// in the middle of the walk, and begun again with what it drew loaded, with the state of the draws as it was
	void remember_rendering(VkRenderingInfo const &Info, std::vector<vk14::image_use> const &Uses);
	void suspend_rendering();
	void resume_rendering();
	// the pass sets with the output of the culling as the instance buffer, made when the pass sets or the output changed; bound by
	// the draws until they're dropped (nullptr)
	void use_cull_pass_sets(vk14::instance_cull *Cull);
	// writes the pass sets (Cull null) or those of the culling
	void write_pass_sets(vk14::instance_cull *Cull);
	// draws of the instances made, and the calls which made them
	struct indirect_counts
	{
		std::uint32_t draws{0};
		std::uint32_t calls{0};
		indirect_counts &operator+=(indirect_counts const &Other)
		{
			draws += Other.draws;
			calls += Other.calls;
			return *this;
		}
	};
	using command_set = gfx::instance_cull::command_set;
	// the instances of the main view drawn from its culling: the depth pyramid, the culling, the walks, the depth and the colour,
	// in two phases with the occlusion test of the instances drawn first; inside the depth pass of the scene the depth alone,
	// the colour waits for the colour pass (render_instances_indirect_pending())
	void render_instances_indirect();
	// the same for the passes other than the main view: no occlusion test, no depth prepass, one phase
	void render_instances_indirect_pass();
	void render_instances_indirect_pending();
	// the walks of the culled groups (gfx::scene_walk::Walk_Indirect_Draws()), the draws put in order for the multi draws, and the
	// commands filled in by the culling
	void record_indirect_draws(vk14::instance_cull &Cull, bool const Cascade);
	// the recorded draws with the commands of the set: their colour with the programs of their materials, their depth with the
	// programs of the depth prepass, the shadows with the programs of the shadows
	indirect_counts draw_indirect_colour(vk14::instance_cull const &Cull, command_set const Set);
	indirect_counts draw_indirect_depth(vk14::instance_cull const &Cull, command_set const Set);
	indirect_counts draw_indirect_shadow(vk14::instance_cull const &Cull, command_set const Set);
	// Count recorded draws from First with the program (a multi draw with more than one) and the state of the draws
	bool draw_indirect(vk14::instance_cull const &Cull, command_set const Set, std::size_t const First, std::uint32_t const Count, vk14::scene_program &Program, vk14::blend_mode const Blend);
	// the variant of a program for the multi draws, nullptr when there's none
	// Pending: its shaders are being compiled by the background threads, the draws it's for are left out till they're there
	vk14::scene_program *multidraw_program(vk14::scene_program &Program, bool &Pending);
	// the variant of a program for the chunks of the compact layout (vertex_kind::scene_compact), nullptr when there's none
	vk14::scene_program *compact_program(vk14::scene_program &Program, bool &Pending);
	vk14::scene_program *program_variant(vk14::scene_program &Program, bool &Pending, bool Compact);
	// the program a chunk is drawn with: the one given, or its compact variant for a chunk of the compact layout. nullptr: the
	// chunk isn't drawn now (no variant, or its shaders are being made)
	vk14::scene_program *program_for(vk14::scene_program &Program, vk14::chunk_source const &Chunk);
	// the vertex buffers of the chunk bound, unless they are already
	void bind_chunk_buffers(vk14::chunk_source const &Chunk);
	vk14::instance_cull &pass_cull();
	// the shadow maps of the lamps (vulkan14lamps.cpp, the stage P4; opengl46_renderer::Render_local_shadows() and the rest): the cab
	// lamp, the scenery lamps, one of them, the headlights, one set of them; the culling of a map (nullptr when its instances go
	// through the cpu); the rendering of the map set up by the maps; the maps put in the layout the shading reads them in
	void render_local_shadows();
	void render_lamp_shadows();
	void render_lamp_shadow(std::size_t const Slot, bool const Vehicles, TDynamicObject const *Cab);
	void render_headlight_shadows();
	void render_headlight_shadow(std::size_t const Slot, light_array::light_record const &Light, TDynamicObject const *Cab);
	vk14::instance_cull *light_shadow_cull(std::vector<std::unique_ptr<vk14::instance_cull>> &Culls, std::size_t const Index, bool const Enabled);
	void begin_local_shadow_rendering();
	void begin_local_shadow_target();
	void end_local_shadow_rendering();
	void ready_lamp_maps();
	bool m_cubeshadows{false}; // the shadow pass draws to a cube map, with the programs of the cube maps
	vk14::instance_cull *m_lightshadowcull{nullptr}; // the culling of the map of headlights or of a lamp being drawn
	std::size_t m_lampscenerydrawn{0}; // scenery parts of the maps of lamps drawn in this frame so far
	unsigned int m_instancecullframe{~0u}; // the frame the culling of the main view ran in last
	int m_shadowcascade{-1}; // the cascade of the sun shadows being drawn
	bool m_indirectmultidraw{false}; // the recorded draws are in order for the multi draws
	vk14::instance_cull *m_indirectcull{nullptr}; // the culling the recorded draws were made for
	command_set m_indirectcolourset{command_set::first}; // the commands the colour pass draws the pending instances with
	// the cascades of the sun shadows fitted to the depth of the main view (gfx.shadow.sdsm): the cascades of the frame fitted to the
	// latest measurement (opengl46_renderer::Shadow_Fit()), the measurement of the depth of the finished view, the state for the panel,
	// the area of the cascade being set up and the sizes setup_pass() found for it
	bool shadow_fit(viewport_config const &Viewport, std::array<float, gl::MAX_CASCADES + 1> &Splits, gfx::shadow_fit::areas &Areas);
	char const *shadow_fit_unavailable(viewport_config const &Viewport) const;
	void measure_shadow_fit(std::size_t const Viewport);
	gfx::shadow_fit::fit_state m_shadowfitstate;
	std::array<glm::vec3, 8> const *m_shadowfitarea{nullptr};
	float m_shadowslicesize{0.f};
	float m_shadowdrawnsize{0.f};
	// the corners of the slice of the view of the last shadow pass (setup_pass(), around m_shadowslicecamera in world axes), and
	// the frames the maps of the cascades were drawn in, none for a map which holds nothing to keep (gfx::shadow_fit::keep_cascade())
	std::vector<glm::vec4> m_shadowslice;
	glm::dvec3 m_shadowslicecamera{0.0};
	// the corners of the view up to the far end of the cascade of the last shadow pass (around m_shadowslicecamera), and how far out
	// of their outline the sides its casters are left out by lie (gfx::shadow_fit::caster_sides())
	std::vector<glm::vec4> m_shadowreceivers;
	float m_shadowsidemargin{0.f};
	std::array<std::optional<unsigned int>, 3> m_shadowcascadeframes;
	std::array<glm::dvec3, 3> shadowCascadeCameras{}; // the view the far cascades were drawn for last (keep_cascade())

	// the passes of the sky and the weather of this frame go to the compute queue (the async compute, M6, gfx.vulkan.asynccompute): the
	// frame is split before the first pass which reads what they make
	bool m_asyncframe{false};
	void split_frame();

	// the passes walked by the walkers (vulkan14walkers.cpp, the stage M2, gfx.vulkan.parallelpasses): the sun cascades and the shadow
	// maps of the lamps and the headlights, walked at the same time as the main thread walks the colour pass, each recorded to a stream
	// of its own spliced into the commands of the frame where it would have been recorded (vk14::command_stream::splice()). the main
	// thread sets up a pass as it would for itself, hands the state of the frame over to a walker and goes on (gfx::walk_sync); the
	// walkers are joined once the colour pass of the main view is recorded
	// whether the passes of the main view of this frame go to the walkers
	bool walks_wanted() const;
	// what a pass of a walker is, for what the main renderer counts of it once it's done
	enum class walk_kind
	{
		other,
		lamp,
		headlight,
		raytracing
	};
	// a walker given the pass Job, with the state of the frame of this renderer, recorded to a stream spliced here
	void fork_walk(std::function<void(vulkan14_renderer &)> Job, walk_kind const Kind = walk_kind::other);
	// waits for the walkers, takes what they did over
	void join_walks();
	// the state of the frame a walker takes from the main renderer, before it walks a pass; and a helper from the walk it works for
	void take_state(vulkan14_renderer const &Main);
	// the records of a walker of what it didn't draw for a while let go of; the frame that was done in last
	void expireWalkerRecords();
	unsigned int recordsExpired{0};
	void take_helper_state(vulkan14_renderer const &Walk);
	// a walker of a pass or a helper of the walk of groups takes the state of the thread of the main renderer that was copied to it
	void adopt_fork_state() const;
	void walk_forked(std::function<void(vulkan14_renderer &)> const &Job, vk14::command_stream &Stream);
	// the helpers of the walks of this renderer (M3)
	std::vector<std::unique_ptr<vulkan14_renderer>> m_helpers;
	// for the panel: the groups the helpers walked in the last frame; the groups of the walk under way
	std::size_t m_helpedgroups{0};
	std::size_t m_helpgroups{0};
	// the passes the walkers walk, as the main renderer walked them (render_shadows(), render_lamp_shadow(), render_headlight_shadow())
	void walk_cascade(std::size_t const Index);
	void walk_lamp(bool const Vehicles, std::vector<TDynamicObject *> const &Dynamics, TDynamicObject const *Cab, TAnimModel const *Owner, vk14::instance_cull *Cull, float const Near);
	void walk_headlight(TDynamicObject const *Owner, TDynamicObject const *Cab, vk14::instance_cull *Cull);
	// the walk lock taken by the main thread for the frame (walk_sync::open()) and the walkers given passes in it
	bool m_walkwindow{false};
	std::size_t m_walkjobs{0};
	std::vector<std::unique_ptr<vulkan14_renderer>> m_walkers;
	// the streams of the passes of the walkers, one each, kept by the frames in flight
	std::vector<std::vector<std::unique_ptr<vk14::command_stream>>> m_walkstreams;
	// for the panel: the passes the walkers walked in the last frame, the time the main thread waited for them, averaged
	std::size_t m_walkpasses{0};
	double m_walkwait{0.0};
	// a pass the walker failed to walk (its stream is dropped, the pass left out of the frame)
	bool m_walkfailed{false};
	// of a walker: what its pass is, and the state of the thread of the main renderer it takes when it begins (the matrix stack, the
	// state of the walk of the submodels, both per thread)
	walk_kind m_walkkind{walk_kind::other};
	opengl_matrices m_forkmatrices;
	struct submodel_state
	{
		std::size_t instance{0};
		std::uint32_t variantseed{0};
		material_handle const *skins{nullptr};
		int alpha{0};
		float squaredistance{0.f};
		TModel3d *root{nullptr};
		std::string *text{nullptr};
	};
	submodel_state m_forksubmodels;

	// the scene (vulkan14scene.cpp)
	bool init_scene(std::string &Reason);
	// its steps. returns: false with the Reason when the renderer can't go on without what one of them makes
	static bool makePassLayout(context &ctx, std::string &Reason);
	static bool makeMaterialLayout(context &ctx, std::string &Reason);
	static bool makeSceneLayout(context &ctx, std::string &Reason);
	static bool makePostLayout(context &ctx, std::string &Reason);
	static bool makeClusterLayout(context &ctx, std::string &Reason);
	static bool makeDrawRings(context &ctx, std::string &Reason);
	static bool makeWhite(context &ctx, std::string &Reason);
	static bool makeSunShadowMaps(context &ctx, std::string &Reason);
	static bool makeEnvironmentMaps(context &ctx, std::string &Reason);
	static bool makePickImages(context &ctx, std::string &Reason);
	static bool makeStandins(context &ctx, std::string &Reason);
	static void chooseFormats(context &ctx);
	static bool makeClusterBuffers(context &ctx, std::string &Reason);
	static bool makeOcclusionQueries(context &ctx, std::string &Reason);
	static void makePostFragments(context &ctx, bool const Headset);
	static bool makePrograms(context &ctx, bool const Headset, std::string &Reason);
	static bool initSkyMaps(context &ctx, std::string &Reason);
	struct scene_callbacks;
	void initParticles();
	bool initWindscreenWater(std::string &Reason);
	static void startThreads(context &ctx);
	// what the renderer prepares for the frames once it's there: the viewport of the main window, the common textures and geometry
	void init_frame_data();
	// the vr headset (vulkan14vr.cpp): the backend with what the renderer gives up for it (startVr()), the eyes as the viewports,
	// the area of an eye the headset doesn't show drawn over first, and the images of the eyes copied to those of the headset at the
	// end of the frame
	void startVr();
	// the game goes on without the headset, with what it gave up for it
	void dropVr();
	// the headset shows the eyes; otherwise the window is drawn and worked as without it
	bool headsetRuns() const
	{
		return vrBackend && vrBackend->Running();
	}
	void setupVrViewports();
	// the projection of an eye from the headset, the camera kept level (as opengl46_renderer::setup_pass() does)
	void setupVrEye(viewport_config &Viewport) const;
	void renderVrMask(viewport_config const &Viewport);
	void copyVrImages();
	// the view of an eye in the window of Extent, for vrwindow.frag; false for the other viewports
	bool vrWindowView(viewport_config const &Viewport, VkExtent2D const &Extent, vk14::draw_constants &Constants) const;
	void destroy_scene();
	// the scene of the frame: the passes of the viewports
	void render_scene();
	// a walk of the region (Render() or Render_Alpha()) whose draws may wait for their pipelines and textures (the stage M5)
	void walk_region(scene::basic_region *Region, bool const Alpha);
	void setup_pass(viewport_config &Viewport, renderpass_config &Config, rendermode const Mode, float const Znear = 0.f, float const Zfar = 1.f, bool const Ignoredebug = false);
	// its parts: the camera and the projection of the kinds of passes
	static float passRange(rendermode const Mode, float const Viewrange);
	struct pass_view;
	static void orthoProjection(viewport_config const &Viewport, float const Zfar, glm::mat4 &Projection, glm::mat4 &Frustum);
	void setupColourView(viewport_config &Viewport, renderpass_config &Config, pass_view &View, float const Znear, float const Zfar, bool const Ignoredebug) const;
	void setupShadowView(renderpass_config &Config, pass_view &View, float const Znear, float const Zfar);
	void setupPickView(viewport_config const &Viewport, renderpass_config &Config, pass_view &View, rendermode const Mode) const;
	void setupReflectionView(renderpass_config &Config, pass_view &View) const;
	void setup_matrices();
	// the colour of a viewport, with the passes it needs first: the sun shadows, the environment map, the light clusters
	void render_viewport(std::size_t const Viewport);
	void render_shadows(viewport_config &Viewport);
	bool render_reflections(viewport_config &Viewport);
	void render_reflection_face(viewport_config &Viewport);
	// the ray traced reflections (gfx.raytracing, vulkan14raytracing.h): whether the colour pass of the viewport gets them, and the
	// scenery around the camera gathered by the walk in its reflection mode (the draws noted instead of made) and built into the
	// acceleration structures of the frame; a draw noted, with the state of the walk
	bool raytracing_wanted(viewport_config const &Viewport) const;
	void render_ray_scene(viewport_config &Viewport);
	// the walk of the scenery noted for the rays and the build of its structures, by the main renderer or by a walker
	// (gfx.vulkan.parallelpasses) at the same time as the colour pass, recorded to the stream spliced where they'd have been; a build
	// which doesn't reach the gpu (the walker failed, the frame didn't get to its end) is dropped
	void walk_ray_scene();
	void build_ray_scene(vk14::command_stream &Commands, std::uint64_t const Value);
	void drop_ray_scene();
	void gather_ray_draw(gfx::geometry_handle const &Geometry);
	// the textures of the material of the draw put in Ray, and the id of one of them in the image table
	void setRayTextures(vk14::ray_draw &Ray);
	std::uint64_t rayImage(texture_handle const Texture);
	std::vector<std::unique_ptr<vk14::command_stream>> m_rtbuildstreams; // one for each of the frames in flight
	vk14::command_stream *m_rtbuild{nullptr};
	std::uint64_t m_rtbuildvalue{0};
	// the time of the last walk and build, which the main renderer averages
	double m_rtwalklast{0.0};
	double m_rtbuildlast{0.0};
	bool m_rtgather{false};
	bool m_raytracingon{true}; // switched off in the debug window
	bool m_rtfoliage{true}; // the alpha tested geometry in the traced reflections, switched off in the debug window
	// the wind of the trees of TreeGenX (gl::scene_ubs::tree_wind) of the last frame of the main view, for the velocities of the sway
	glm::vec4 m_treewindlast{0.f};
	glm::vec4 windGustLast{-1.f};
	std::array<vk14::scene_program const *, 2> m_rtterrain{nullptr, nullptr}; // the programs of the heightmap terrain, the draws of it noted as such
	double m_rtwalkms{0.0}; // the processor time of the walk and of the build of the ray tracing, averaged
	double m_rtbuildms{0.0};
	std::vector<vk14::ray_draw> m_rtdraws;
	std::vector<glm::mat4> m_rtinstances; // the modelviews of the instanced draws noted (walk_instances())
	// the diffuse colour of the material of the last draw noted and its linear value, worked out again only when it changes
	glm::vec3 m_rtcolourof{-1.f};
	glm::vec3 m_rtcolour{0.f};
	void render_picking(rendermode const Mode);
	void want_hover_pick(double Deltatime);
	// the sky dome and the sun and the moon
	void render_environment(world_environment const *Environment);
	struct body_view;
	void bindDrawState();
	void drawSkydome(CSkyDome const &skydome, vk14::scene_program &Program);
	void drawBody(std::array<glm::vec4, 3> const &Body);
	void renderSun(cSun const &Sun, body_view const &View, glm::vec3 const &Suncolour, std::array<glm::vec4, 3> &Body);
	void renderMoon(cSun const &Sun, cMoon const &Moon, body_view const &View, std::array<glm::vec4, 3> &Body);
	void setupShadowTone(cSun const &Sun, cMoon const &Moon);
	void render_particles();
	void render_precipitation();
	// its parts on the cpu: the texture for the weather, the cone turned by the wind and the motion of the camera, its draw
	void fetchPrecipitationTexture();
	void turnPrecipitation();
	void drawPrecipitation();
	void render_editor_overlay();
	// the post-processing of a viewport: the motion blur, the tonemapping, the chromatic aberration
	void render_post(std::size_t const Viewport, bool const Motionblur);
	// its passes, the first three return the image with the result: the upscaler in use (dlss, metalfx or fsr), the temporal
	// anti-aliasing, the motion blur of Source, the tonemapping of Hdr to the output (Bloom: null without it)
	vk14::image *renderUpscaled(std::size_t const Viewport);
	vk14::image *blendTemporal(std::size_t const Viewport);
	vk14::image *blurMotion(std::size_t const Viewport, vk14::image &Source, bool const Motionblur);
	void tonemapViewport(std::size_t const Viewport, vk14::image *Hdr, vk14::image *Bloom);
	void render_dlss(std::size_t const Viewport);
	// the velocities and the exposure dlss, metalfx and fsr take; the exposure image, or null where it isn't made
	vk14::image *renderUpscalerInputs(std::size_t const index, bool const exposure);
	// the pass of an upscaler begun: its inputs read and its output written, whichever stages the upscaler uses
	void beginUpscalerPass(char const *name, std::size_t const index, vk14::image *const exposure);
#ifdef __APPLE__
	void renderMetalfx(std::size_t const index);
#endif
	void renderFsr(std::size_t const index);
	// the output of a viewport to its window (inside its rendering), or to Target (the images of the frame generation); Source in the
	// place of the output (the frame interpolated by metalfx)
	void present_viewport(std::size_t const Viewport, vk14::image const *Target = nullptr, vk14::image const *Source = nullptr);
	// the texture of a window of python.displaywindows to its swapchain (inside its rendering)
	void presentTextureWindow(TextureWindow const &Window);
	// the frame generation of dlss for the main window (gfx.framegeneration): its images ready for the size and the format of the
	// window, the depth and the velocities of the scene turned over for it; the frames generated, then the frames of the window
	// copied to its images
	bool prepare_generation(std::size_t const Viewport);
	void flip_generation_inputs(std::size_t const Viewport);
	void render_generation(std::size_t const Viewport);
	// the frame of the main window, from Source (the output of the viewport where null) with the user interface, to its image of the
	// generated frame Image, or to the image of the frame drawn where Image is the count of the generated ones
	void drawGenerationImage(std::size_t const Viewport, std::uint32_t const Image, vk14::image const *Source);
	// the images of the main window to be presented
	void presentGenerationImages(std::size_t const Viewport);
#ifdef __APPLE__
	// the frame generation of metalfx: its images for the output of the main viewport, then the frame interpolated on the metal queue at
	// the second split of the frame and drawn to the window before the frame drawn
	bool prepareMetalfxGeneration(std::size_t const index);
	void renderMetalfxGeneration(std::size_t const index);
	// the output of the viewport copied for the frame interpolation of the next frame, in every frame drawn while it's on (nothing
	// while it's off)
	void keepMetalfxOutput(std::size_t const index);
#endif
	// the light buffer of the pass: the sun, the ambient light, the fog, the headlights, the lamps (the clustered lights)
	void update_lights(light_array &Lights, bool const Headlights = true, bool const Clustered = false);
	void write_local_light(gl::light_element &Light, gfx::local_lights::light const &Source, glm::dvec3 const &Camera, glm::mat4 const &View) const;
	void headlight_projector(light_array::light_record const &Light, glm::dvec3 &Position, glm::mat3 &Rotation, glm::mat4 &Projection, float &Near, float &Fieldofview) const;
	// the light buffer and its header written for the draws which follow
	void upload_light_header();
	void upload_scene_block();
	void setup_sunlight_intensity(float const Factor = 1.f);
	void setup_shadow_color(glm::vec4 const &Shadowcolor);
	void setup_shadow_matrices();
	// the light clusters of the pass: the grid and the lists of the lights
	void update_clusters(glm::ivec2 const &Targetsize);
	// which program of the depth prepass stands for the program of the material: 0 none, 1 without the alpha test, 2 with it
	int prepass_class(material_handle const Material);
	// the class of the prepass program which draws a recorded draw, with the texture of the alpha test (draw_indirect_depth())
	int prepass_draw_class(indirect_draw const &Entry, texture_handle &Texture);
	// the program of the sun shadows of a material with a vertex shader of its own (mat_<name>.vert), nullptr for the others
	vk14::scene_program *own_shadow_program(material_handle const Material) const;
	// the depth of the whole opaque scene of the colour pass of the main viewport before its colour, for the contact shadows
	// (Contactonly: with them alone) or for itself (gfx.depthprepass.scene), and the contact shadows set up to read it
	void render_scene_depth(std::size_t const Viewport, glm::mat4 const &Future);
	// the walk of the opaque region made once: the depth pass of the scene records the colour draws its walk would make (the state of
	// the colour pass, the model block, the chunks, the instances placed, the light), and the colour pass draws them in the order of the
	// walk instead of walking the scene again (opengl46_renderer::Render_Scene_Colour())
	struct RecordedState
	{
		// what the walk set since the record began (RecordedState::program...); the rest is left as the colour pass has it
		std::uint32_t known{0};
		vk14::scene_program *program{nullptr};
		std::array<texture_handle, gl::MAX_TEXTURES> textures{};
		// the prepass may have drawn the depth of the material with the alpha test of this texture (prepassed_alpha()): whether it
		// found the texture loaded is known once its walk is done
		bool prepassable{false};
		texture_handle prepassTexture{null_handle};
		bool decal{false};
		static std::uint32_t constexpr knownProgram{1u};
		static std::uint32_t constexpr knownMaterial{2u};
		static std::uint32_t constexpr knownDecal{4u};
		static std::uint32_t constexpr knownTextures{8u}; // << the unit
	};
	struct RecordedDraw
	{
		gl::model_ubs ubs;
		std::uint32_t state{0};
		std::uint32_t chunkFirst{0};
		// none: the colour of the instances culled on the gpu goes here (render_instances_indirect_pending())
		std::uint32_t chunkCount{0};
		std::size_t instanceCount{0};
		std::uint32_t instanceBase{0};
		std::uint64_t instanceWindow{0};
		bool instanceWindowOpen{false};
		std::uint32_t lightOffset{0};
		bool blending{false};
		bool cullface{true};
		bool twosided{false};
		bool glare{false};
		bool additive{false};
	};
	bool recordsScene() const
	{
		return sceneRecording && (false == m_indirectrecording);
	}
	void recordMaterial(material_handle const Material, std::array<texture_handle, gl::MAX_TEXTURES> const &Textures, vk14::scene_program *Program);
	void recordDraw(gfx::geometry_handle const *First, std::size_t const Count);
	void recordInstances();
	void beginRecording();
	void endRecording();
	// the recorded draws drawn by the colour pass, with the state of the walk left as the walk left it
	void replayScene();
	void replayState(RecordedState const &State);
	void replayFaces(RecordedDraw const &Entry);
	void replayDraw(RecordedDraw const &Entry, float const ShadowTone);
	void replayLight(std::uint32_t const Offset);
	// the colour pass draws the walk recorded in its depth pass; off in the debug window, to compare
	bool sceneReplay{true};
	bool sceneRecording{false};
	bool sceneRecorded{false};
	RecordedState recordState;
	bool recordStateDirty{true};
	std::vector<RecordedState> recordStates;
	std::vector<RecordedDraw> recordDraws;
	std::vector<gfx::geometry_handle> recordChunks;
	// what the walk counted (the colour pass counts it as its own), the state it left
	debug_stats recordStats;
	gl::model_ubs recordEndUbs;
	RecordedDraw recordEnd;
	void build_weather_pyramid(std::size_t const Viewport);
	// the pyramid of build_weather_pyramid() was tried to be made ready once
	bool m_weatherpyramidtried{false};
	// the colour pass doesn't write the depth the prepass of the scene drew with the alpha test (draw_state::keepdepth); off in the debug
	// window, to compare. what the prepass of the frame left out: a draw it had no pipeline or geometry for yet (the colour pass writes
	// all of its depth then), the textures of the alpha test it found not loaded yet (their draws write it)
	bool m_keepprepassdepth{true};
	// the shadows and the depth prepass of the textures which pass the alpha test everywhere drawn without it
	// (texture_passes_alpha_test()), read from the main renderer by the walkers
	bool m_shadowskipalphatest{true};
	bool m_prepassincomplete{false};
	std::vector<texture_handle> m_prepassunready;
	// whether the prepass drew the depth of the draw of the material of the colour pass with the alpha test (walk_material())
	bool prepassed_alpha(material_handle const Material, texture_handle const Texture);
	bool contact_shadows_wanted(viewport_config const &Viewport) const;
	void setup_contact_shadows(std::size_t const Viewport);
	bool m_contactshadows{false};
	// the screen space reflections (gfx.ssr) of the main viewport: whether its colour pass gets them (they need the depth of the
	// scene drawn before the colour), the parameters of the pass set for them, the finished image of the frame (before the motion
	// blur) copied to the history with its mipmaps; the matrices and the state, begun for the frame and set up for its colour pass
	bool ssr_wanted(viewport_config const &Viewport) const;
	void setup_screen_reflections(std::size_t const Viewport, bool const Temporal, bool const Raytracing);
	void store_ssr_history(std::size_t const Viewport, vk14::image &Source);
	gfx::screen_reflections m_ssr;
	bool m_ssrframe{false};
	bool m_ssractive{false};
	// the materials
	material_handle invalid_material() const
	{
		return m_invalid_material;
	}
	// the draws: the pipeline of the program for the state of the walk, made when it's first needed
	void draw_chunk(gfx::geometry_handle const &Geometry, bool const Newblock);
	// a pass of the scene recorded with the walk: its targets, its size, its pass set (vk14::scene_state::pass_sets)
	void start_draws(vk14::target_formats const &Targets, int const Width, int const Height, vk14::pass_set_kind const Set, bool const Shadows);
	void end_draws();
	// the rendering of the colour of a viewport, begun with the images cleared or again where it was
	void begin_colour_rendering(std::size_t const Viewport, bool const Clear);
	void resolve_colour(std::size_t const Viewport);
	void push_constants(void const *Constants);
	// a pipeline of the post-processing (a VkPipeline), nullptr when the shader isn't there. Encode: the colour is encoded by the
	// shader (OUTPUT_GAMMA), -1: as gfx.shadergamma says
	void *post_pipeline(char const *Fragment, int const Format, int const Encode = -1);
	// the screenshot copied with a frame the gpu is done with, saved
	void update_screenshot();
	void bind_pass_set();
	void update_pass_sets();
	// the pass set of the colour of the main view bound for the compute kernels, before the dispatches of Kernel (the kernels share
	// the layout of set 0 and the push constants, so the set stays bound for the ones which follow)
	void bind_compute_set(vk14::compute_kernel const &Kernel);
	// the light of the sky (vulkan14sky.cpp): the resources, their first state, the light of the frame worked out before its
	// passes, the environment map prefiltered with the GGX lobe, the stars of the sky pass
	bool init_sky(std::string &Reason);
	void destroy_sky();
	void clear_sky_images();
	void update_sky();
	void prefilter_environment();
	void render_stars(glm::mat4 const &View);
	// the automatic exposure of the image of the main view, and its bloom chain; the result of the chain, null without it
	void measure_exposure(vk14::image &Image);
	vk14::image *render_bloom(std::size_t const Viewport, vk14::image &Image);
	// the weather (vulkan14weather.cpp): the resources, the noises of the clouds, the block of the pass, what the weather is for the
	// frame (before its passes), the clouds and the fog volume of the colour pass of the main view, the clouds and the fog over the sky
	bool init_weather(std::string &Reason);
	void destroy_weather();
	void make_cloud_noise();
	void upload_weather_block();
	void update_weather();
	void render_weather_view(glm::mat4 const &Projection, glm::mat4 const &View, glm::dvec3 const &Camera, glm::ivec2 const &Size, int const Cablamps);
	void render_sky_weather(glm::mat4 const &Projection, bool const Mainview);
	// the ambient occlusion (vulkan14ao.cpp): the resources, and the occlusion of a viewport multiplied into its colour
	bool init_ao(std::string &Reason);
	void destroy_ao();
	void render_ao(std::size_t const Viewport, int const Mode);
	// the ambient occlusion in the light of the surfaces (gfx.postfx.ao.lighting, the stage A3): whether the colour pass of the
	// viewport takes it, the occlusion worked out from the depth of the scene drawn before the colour (outside a rendering; false: it
	// couldn't be), and the block of the scene set up for the colour pass to read it
	bool ao_lighting_wanted(viewport_config const &Viewport) const;
	bool compute_ao_lighting(std::size_t const Viewport);
	void setup_ao_lighting();
	bool m_aolighting{false};
	// the probe of the occupied cab (vulkan14cabprobe.cpp, the stage A4; opengl46_renderer::Render_cab_probe()): the resources, the
	// occupied vehicle whose cab is drawn (nullptr: none), the drawing of the probe when it needs it in this frame
	bool init_cab_probe(std::string &Reason);
	void destroy_cab_probe();
	// the skinning of the skinned parts of EU07M models in a compute shader (vulkan14skinning.cpp): the kernel and the bind poses with
	// their weights on the gpu, made the first time a part is skinned
	std::shared_ptr<vk14::skin_state> m_skinning;
	void destroy_skinning();
	TDynamicObject *cab_probe_vehicle() const;
	void render_cab_probe();
	// the particles of the gpu: what the colour pass under way draws them with, and the depth of the scene drawn so far copied for
	// the soft particles (false: they aren't soft)
	gfx::gpu_particles::view particles_view() const;
	bool setup_particles_depth(std::size_t const Viewport);
	bool m_particlesoft{false};
	// the grass of the heightmap terrain seen from the main view, over the opaque scene (opengl46_renderer::Render_grass())
	void render_grass(glm::mat4 const &Future);
	vk14::scene_program *grassProgram();
	// the snow lying around the camera (vulkan14snow.cpp; opengl46_snow): the kernels of its drifts (without them the snow lies
	// evenly), the rows of the drifts worked out in the frame from the maps of the occlusion of the sky (outside a rendering), and the
	// surface of the drifts seen from the main view, over the opaque scene (opengl46_renderer::Render_snow())
	void initSnow();
	void destroySnow();
	void updateSnow();
	void renderSnow(glm::mat4 const &Future);
	// the ranges of the vertices of the blocks of the surface of the drifts drawn in a frame
	std::vector<int> snowFirsts;
	std::vector<int> snowCounts;
	// the butterflies and the flies over the grass of the tiles render_grass() drew (gfx::FieldInsects)
	void renderInsects(gfx::FieldInsects const &insects);
	// the butterflies and the flies at the places of the classic terrain near the camera (gfx::InsectPlaces)
	void renderInsectPlaces(glm::mat4 const &future);
	// the swarms of moths at the lit lamps (gfx::moths), worked out by moths.vert, the pictures of the atlas of the butterflies
	void renderMoths(glm::mat4 const &future);
	// a program of the insects or the moths, made the first time; nullptr when it can't be
	vk14::scene_program *insectProgram(std::shared_ptr<vk14::scene_program> &program, bool &tried, std::string_view vertex);
	// the atlas of the butterflies, looked for the first time: whether it's made (Atlas its image, white till then)
	bool butterflyAtlas(VkDescriptorImageInfo &atlas);
	// the draws of the insects of a chunk of the grass which follow: its textures and constants. returns: false when no draw is left
	bool bindInsectChunk(glm::mat4 const &modelview, glm::vec4 const &camera, VkDescriptorImageInfo const *descriptors, vk14::draw_constants &constants);
	// a pass of the post-processing: the fragment shader drawn over the whole of the target, reading the images (Pass: a pass of
	// its own, for the gpu times). Repeated: a bit for each input read texel by texel and repeated (the noise of the ssao)
	void post_pass(char const *Fragment, vk14::image &Target, std::vector<vk14::image *> const &Inputs, vk14::draw_constants const &Constants, char const *Pass = nullptr, unsigned const Repeated = 0);
	bool bind_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend, int const Topology);
	// the images of a viewport for its size and the settings, made anew when they changed (render_scene(), Prewarm_Shaders())
	bool make_viewport_targets(std::size_t const Index);
	// the scene of the main window drawn at another size once the window has another one for good
	void followWindowSize();
	// the upscaler of the main window (dlss, metalfx or fsr) planned anew for a window of the size Output. false: it can't upscale to it
	bool planUpscaler(glm::ivec2 const &Output, glm::ivec2 &Render);
	// one of them is there and didn't fail, whether it's switched on now or not
	bool upscalerUsable() const;
	bool sizedByWindow{false}; // the size of the scene follows the window, it isn't one of its own
	glm::ivec2 followedWindow{0}; // the size of the window it was last taken from
	gfx::SettledSize windowSize;
	// Prewarm_Shaders(): the pipelines the scene loaded will draw with, listed the first time
	void list_prewarm_pipelines();
	// Triangles: the draw is of triangles, which the prepass draws (keepdepth)
	void apply_draw_state(bool const Triangles = false);
	void push_textures();
	bool texture_ready(texture_source &Texture);
	texture_source &used_texture(texture_handle const Texture);
	std::uint32_t push_draw_block();
	void open_instance_window();
	void update_texture_release();
	// the textures of a model, and of a replaceable skin with its variants, marked as needed or not
	void markModelTextures(TModel3d *Model, bool const Needed);
	void markSkinTextures(material_handle const Skin, bool const Needed);

	// the objects of the vulkan api: made by the main renderer, taken from it by a walker
	std::unique_ptr<context> m_contextstore;
	context *m_context{nullptr};
	// the main renderer, for a walker
	vulkan14_renderer *m_main{nullptr};
	// what this renderer records to: the commands of the frame, or the pass given to a walker
	vk14::command_stream *m_commands{nullptr};
	// the light of the sky and the weather of the frame, shared with the opengl renderer
	gfx::sky_light m_skylight;
	gfx::weather_state m_weatherstate;
	// the environment map prefiltered with the GGX lobe is bound for the pass (light_data.env_ggx)
	bool m_envmap_bound{false};
	// the data of the geometry, which the simulation reads back, and the banks with it on the gpu; the materials. a walker has those
	// of the main renderer
	gfx::geometrybank_manager m_geometrystore;
	gfx::geometrybank_manager &m_geometry{m_geometrystore};
	std::vector<gfx::geometry_bank *> m_bankstore;
	std::vector<gfx::geometry_bank *> &m_banks{m_bankstore};
	// the textures read ahead around the start, made before the simulation starts (Collect_Start_Textures())
	bool m_collectstart{false};
	std::vector<texture_handle> m_starttextures;
	material_manager m_materialstore;
	material_manager &m_materials{m_materialstore};
	material_handle m_invalid_material{null_handle};
	std::vector<viewport_config> m_viewports;
	std::vector<TextureWindow> textureWindows;
	viewport_config *m_current_viewport{nullptr};
	// the vr headset (Global.vr): the backend, made before the vulkan instance for the extensions it needs
	std::unique_ptr<vr_interface> vrBackend;
	// the settings startVr() changed, as they were
	struct settingsBeforeVr
	{
		bool renderthread;
		global_settings::antialiasing_mode antialiasing;
		bool shadergamma;
	};
	std::optional<settingsBeforeVr> beforeVr;
	renderpass_config m_colorpass; // of the latest colour pass
	std::array<renderpass_config, 3> m_shadowpass; // of the latest cascades of the sun shadows
	sun_light m_sunlight;
	glm::vec3 m_fogcolor{0.f};
	glm::vec4 m_shadowcolor{colors::shadow};
	gl::scene_ubs scene_ubs{};
	// the vehicle whose wipers the timers of the blades in scene_ubs (wiper_timer_out / wiper_timer_return) follow
	TDynamicObject const *m_wipervehicle{nullptr};
	// the insects the glasses of that vehicle met and the memory of the blades of each of its cabs
	gfx::GlassInsects m_glassinsects;
	gfx::wiper_rubber::Masks m_wipermasks; // the masks of the wipers of the glasses of the cab from the rubbers of the blades
	// the rain the glass met so far and how wet it is (scene_ubs::rain_state)
	double m_wiperrain{0.0};
	double m_glasswet{0.0};
	double m_glasssteptime{-1.0}; // the time of the frame the glass last met the insects and the rain in
	gl::light_data light_data{};
	std::uint32_t m_lightcount{1}; // lights written to light_data
	// the copies of the light buffer in the ring of the frame since the lights were last written, by the header and the sun
	std::vector<std::pair<std::array<std::uint8_t, offsetof(gl::light_data, lights) + sizeof(gl::light_element)>, std::uint32_t>> m_lightheaders;
	packed_vec3 m_cabambient{0.f};
	gfx::local_lights m_locallights;
	std::uint32_t m_lights_lit{0};
	std::uint32_t m_lights_dropped{0};
	// the reflections: the face drawn, and the place and the time of the last update
	int m_environmentcubetextureface{0};
	int m_environmentupdateface{6};
	bool m_environmentready{false};
	// the pipelines made when the pipeline cache was last written to the disk in the session, and when that was (save_pipeline_cache())
	std::size_t m_pipelinessaved{0};
	std::chrono::steady_clock::time_point m_pipelinessavedat{};
	double m_environmentupdatetime{0.0};
	glm::dvec3 m_environmentupdatelocation{0.0};
	bool m_vehiclesmoved{true};
	// the temporal anti-aliasing of the main viewport (gfx.antialiasing taa), whose jitter and history dlss takes too
	gfx::temporal_aa m_taa;
	// the movement of the camera with no vehicle of its own in the main view, for the motion blur
	gfx::free_camera_motion m_freecamera;
	glm::vec3 freeCameraMovement{0.f}; // of the frame, for both eyes of a headset
	// dlss, metalfx or fsr of the main viewport (gfx.antialiasing dlss, metalfx or fsr): the size the scene is drawn at and the window it's
	// upscaled to, planned at the start (0: off); the next frame starts its history anew
	glm::ivec2 m_dlssrender{0};
	glm::ivec2 m_dlssoutput{0};
	bool m_dlssreset{true};
	// the frame generation of dlss: the frames generated for each frame drawn as set at the start (0: off), and the frames of the
	// frame being made (fewer, or none, where the window has no room for them or isn't ready); the matrices of the main view it takes
	std::uint32_t m_generated{0};
	std::uint32_t m_generatedframe{0};
	bool m_generationinputs{false}; // the depth and the velocities of the frame are turned over for it
	std::uint64_t m_generationframe{0}; // the last frame it made frames for
	struct generation_camera
	{
		glm::mat4 projection{1.f};
		glm::vec3 position{0.f};
		glm::mat3 view{1.f};
	};
	generation_camera m_generationcamera;
	void start_dlss();
	// the frames dlss generates for each one drawn (gfx.framegeneration), as far as the gpu goes
	void planGeneration();
	// dlss is used for the main viewport this frame
	bool dlss_active() const;
	// metalfx is used for the main viewport this frame (always false off macOS)
	bool metalfxActive() const;
	// fsr is used for the main viewport this frame
	bool fsrActive() const;
	// either of the two upscales the main viewport this frame
	bool upscalerActive() const
	{
		return dlss_active() || metalfxActive() || fsrActive();
	}
	// the offsets of the jitter the one of them which is active goes through
	std::uint32_t upscalerJitterPhases() const;
#ifdef __APPLE__
	void startMetalfx();
	void startMetalfxGeneration();
	// the scaler of the frame recorded (renderMetalfx()), for its submit; its frame interpolation (renderMetalfxGeneration())
	bool metalfxFrame{false};
	vk14::MetalFx::FrameInputs metalfxInputs;
	bool metalfxInterpolationFrame{false};
	vk14::MetalFx::InterpolationInputs metalfxInterpolation;
#endif
	// the frame generation of dlss, or of metalfx, can be used this frame
	bool generationActive() const;
	void startFsr();
	texture_handle m_suntexture{-1};
	texture_handle m_moontexture{-1};
	texture_handle m_smoketexture{-1};
	// the atlas of the butterflies and the moths (butterflyAtlas()), looked for once they're first drawn
	texture_handle butterflyAtlasHandle{null_handle};
	bool butterflyAtlasTried{false};
	gfx::InsectPlaces insectPlaces; // the places of the insects on the classic terrain (renderInsectPlaces())
	texture_handle m_headlightstexture{-1};
	texture_handle m_precipitationtexture{-1};
	gfx::precipitation_texture m_precipitationchoice; // the clouds and the weather it was taken for
	double m_precipitationrotation{0.0};
	// the editor overlay
	gfx::geometrybank_handle m_editor_overlay_bank{};
	std::vector<gfx::geometry_handle> m_editor_overlay_geometry;
	unsigned int m_editor_overlay_revision{0};
	unsigned int m_nodestateversion{0};
	// picking
	std::vector<std::function<void(TSubModel const *, glm::vec2)>> m_control_pick_requests;
	// the requests the pick in flight answers: those made before it started, at the cursor as it was then
	std::vector<std::function<void(TSubModel const *, glm::vec2)>> m_control_pick_answering;
	// the control under the cursor for the tooltip of the cab, asked for apart from the requests so a click never takes its answer
	bool m_pickhoverwanted{false};
	glm::ivec2 m_pickhoverposition{-1};
	double m_pickhoversince{0.0};
	std::vector<std::function<void(scene::basic_node *)>> m_node_pick_requests;
	TSubModel const *m_pickcontrolitem{nullptr};
	scene::basic_node *m_picksceneryitem{nullptr};
	bool m_pickcontrolswanted{false};
	bool m_picknodewanted{false};
	glm::ivec2 m_pickposition{0};
	// the point of the scene under the cursor of the editor, in world space (Update_Mouse_Position())
	glm::dvec3 m_worldmouseposition{0.0};
	bool m_mouseknown{false}; // whether the cursor hit anything yet
	bool m_mousehit{false};
	// the depths read around the cursor of the editor (walk_editor_cursor()): where they lie in the image, and whether the depth pass of
	// the scene drew them, with its bias
	glm::ivec2 m_cursorblockcorner{0};
	glm::ivec2 m_cursorblocksize{1};
	bool m_cursorbiased{false};
	// the view they were drawn in: the camera may have moved on by the time they're read back
	struct CursorView
	{
		glm::mat4 view{1.f};
		glm::mat4 projection{1.f};
		glm::vec4 viewport{0.f};
		glm::dvec3 camera{0.0};
	};
	CursorView cursorView;
	// the point under the cursor from the depths read back, once the gpu is done with them (Update_Mouse_Position())
	void readCursorDepths();
	// the state of the draws of the walk being recorded
	struct draw_state;
	std::unique_ptr<draw_state> m_draw;
	// textures used by vehicle models, for the release of far textures
	std::unordered_map<TModel3d const *, std::vector<texture_handle>> m_modeltextures;
	std::vector<texture_handle> const &Model_Textures(TModel3d *Model);

	// the season and the weather the materials were last given
	struct simulation_state
	{
		std::string weather;
		std::string season;
	};
	simulation_state m_simulationstate;
	// the resources updated if there was an environmental change
	void updateEnvironment();

	float m_framerate{0.f};
	double m_updateaccumulator{0.0};
	bool m_debug_ui_active{false};
	std::string m_infotimes;
	std::string m_infostats;
	debug_stats m_laststats;

	void update_info();
	void save_pipeline_cache();
	// the lines of the debug panel about the threads of the renderer other than the recording ones (the stages M2, M3, M5, M6)
	std::string background_info() const;
	// the debug windows (vulkan14debug.cpp, opengl46_renderer::draw_debug_ui()), the lines of the cullings and of the scene for them
	// and for the statistics, the counters of the light clusters read back, and the heatmap of the clusters over the output of a
	// viewport (opengl46_renderer::Render_cluster_heatmap())
	void draw_debug_ui();
	void draw_debug_headlights();
	void draw_debug_light_clusters();
	void draw_debug_sun_shadows();
	void draw_debug_particles() const;
	void draw_debug_sky();
	void draw_debug_instance_culling();
	void draw_debug_ao() const;
	std::string draw_debug_raytracing();
	std::string cull_info();
	std::string cascades_info() const;
	std::string scene_info();
	void collect_cluster_stats();
	void render_cluster_heatmap(std::size_t const Viewport);
	// the headlights (opengl46_renderer::headlight_config_s), set by the debug window
	struct headlight_config
	{
		float in_cutoff{1.005f};
		float out_cutoff{0.993f};
		float falloff_linear{0.15f};
		float falloff_quadratic{0.15f};
		float intensity{1.0f};
		float ambient{0.0f};
	};
	headlight_config m_headlightconfig;
	// the device was lost: what was on the gpu goes to the log
	void report_device_lost(char const *Where);
	// the parts of a frame (Render()), of a view of it (render_viewport()) and of the lights of a pass (update_lights())
	void sync_upscalers();
	bool reuse_frame(std::uint32_t slot);
	void collect_lamp_queries(std::uint32_t slot);
	void take_ready_textures();
	bool acquire_windows(std::uint32_t slot, bool generating);
	void clear_standins();
	void take_simulation(std::uint32_t slot);
	void forget_scenery();
	void pick_scene();
	std::size_t viewport_of(vk14::swapchain const &Window) const;
	void render_window(vk14::swapchain &Window, std::size_t viewport, bool drawscene, std::uint64_t value);
	void render_windows(bool drawscene, std::uint64_t value);
	void copy_viewport_screenshot(std::uint64_t value);
	bool submit_frame(std::uint32_t slot, std::uint64_t value);
	void update_scene_records();
	void begin_scene_frame(std::uint32_t slot, std::uint64_t value);
	void begin_temporal(viewport_config const &vp, bool dlss);
	void begin_reflections(std::size_t Index);
	void set_scene_wind(viewport_config const &vp, bool taa);
	void set_glass_weather();
	void render_view_maps(viewport_config &vp);
	glm::mat4 world_future(bool taa, glm::vec3 const &freecameramovement) const;
	void render_view_weather(viewport_config const &vp, bool clustered);
	bool prepare_scene_depth(std::size_t Index, glm::mat4 const &future, bool taa, bool raytracing);
	void render_view_sky(viewport_config const &vp);
	void render_early_cab();
	void render_cab_last(bool taa);
	void render_ground_cover(viewport_config const &vp, glm::mat4 const &future);
	void forget_view_depth();
	void add_cab_lamps(std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv);
	void add_headlights(light_array const &Lights, std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv);
	void add_local_lights(std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv);
	void cull_lights();

	static bool renderer_register;
};
