/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>

#include "rendering/common/loadingcanvas.h"
#include "rendering/common/stringmap.h"
#include "rendering/geometrybank.h"
#include "simulation/memoryreport.h"
#include "interfaces/IMaterial.h"
#include "interfaces/ITexture.h"
#include "rendering/grasskind.h"
#include "utilities/Classes.h"

struct lighting_data;
struct extraviewport_config;

namespace skinning
{
struct skinned_geometry;
}

namespace gfx
{
class shader_program;
struct far_grass_paint;
struct highlight;
}

namespace script_screens
{
class post_processor;
}

namespace gfx
{
// material painted over the heightmap terrain, and the size (metres) its textures are repeated at; 0: the size given by the material, or 8 m
struct terrain_layer
{
	material_handle material{null_handle};
	float size{0.f};
	float rotation{0.f}; // degrees the textures are turned by
};

// a chunk of the heightmap terrain the grass grows on, see gfx_renderer::Terrain_Grass()
struct grass_chunk
{
	std::uint64_t id{0}; // the same for the same chunk, as long as it's in memory
	std::uint64_t version{0}; // changes with every change of what the grass is made of
	glm::dvec2 corner{0.0}; // x, z
	float size{0.f}; // metres along a side
	// the lowest and the highest point
	float low{0.f};
	float high{0.f};
	int cells{0}; // quads of the grid along a side
	float const *heights{nullptr}; // (cells + 1)^2, rows of growing z
	int samples{0}; // grass samples along a side less one
	std::uint8_t const *density{nullptr}; // (samples + 1)^2 per kind, planar
	std::array<int, 4> kinds{-1, -1, -1, -1}; // indices of the kinds of the samples, -1 unused
	int holes{0}; // hole samples along a side less one, 0: none
	std::uint8_t const *hole_mask{nullptr}; // (holes + 1)^2, 255: cut
	// a chunk of a scenery put onto a body (world.planet): where the point of its corner at the height 0 is in the world, and the
	// frame turning the axes of the scenery there into the world's. Otherwise the chunk is in the world's axes as it is
	bool placed{false};
	glm::dvec3 origin{0.0};
	glm::dmat3 frame{1.0};
};
} // namespace gfx

class gfx_renderer {

public:
// types
// constructors
// destructor
    virtual ~gfx_renderer() = default;
// methods
    virtual auto Init( GLFWwindow *Window ) -> bool = 0;
    virtual bool AddViewport(const extraviewport_config &conf) = 0;
    // a window of python.displaywindows, made without an opengl context, which the renderer shows the texture in with each frame:
    // at the texture coordinates (uv + Offset) / Scale, uv from the bottom left corner of the window. false: the renderer doesn't
    // draw such windows (the opengl one: the window draws it with its own context)
    virtual bool AddTextureWindow( GLFWwindow * /*Window*/, ITexture const * /*Texture*/, glm::vec2 const & /*Offset*/, glm::vec2 const & /*Scale*/ ) { return false; }
    // the window of AddTextureWindow() isn't drawn any more, before it's destroyed
    virtual void RemoveTextureWindow( GLFWwindow const * /*Window*/ ) { /* no windows of its own to forget */ }
    virtual void Shutdown() = 0;
    // main draw call. returns false on error
    virtual auto Render() -> bool = 0;
    // after the scenery is loaded, while the loading screen is shown: the programs of the materials drawn with once each, for
    // about Milliseconds, so the driver compiles them now and not in the first frame of the simulation (a black window that
    // doesn't answer for half a minute at the first start of a new version). returns how many are done and how many there are;
    // a renderer which needs none of it says it's all done
    virtual std::pair<std::size_t, std::size_t> Prewarm_Shaders( double const Milliseconds ) { return { 0, 0 }; }
    // what the renderer keeps in memory, for the memory report (simulation/memoryreport.h): nothing where it doesn't count it
    virtual memory_report Memory_Report() const { return {}; }
    virtual void SwapBuffers() = 0;
    // the main window lent to a thread which draws the loading screen in it (gfx::loading_canvas), until the canvas goes: the
    // frames of the renderer aren't shown meanwhile. main thread, between two frames. returns: nothing where it can't be
    virtual auto Lend_Window() -> std::unique_ptr<gfx::loading_canvas> { return nullptr; }
    // glfwMakeContextCurrent(), for a window of the renderer which may be lent
    virtual void Make_Current( GLFWwindow * /*Window*/ ) { /* no contexts by default */ }
    virtual auto Framerate() -> float = 0;
    // geometry methods
    // NOTE: hands-on geometry management is exposed as a temporary measure; ultimately all visualization data should be generated/handled automatically by the renderer itself
    // creates a new geometry bank. returns: handle to the bank or NULL
    virtual auto Create_Bank() -> gfx::geometrybank_handle = 0;
    // creates a new geometry bank whose vertices the gpu may write over (Skin_Geometry()); a renderer which doesn't skin on the gpu
    // makes a plain one. returns: handle to the bank or NULL
    virtual auto Create_Skinning_Bank() -> gfx::geometrybank_handle { return Create_Bank(); }
    // creates a new indexed geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
    virtual auto Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) -> gfx::geometry_handle = 0;
    // creates a new geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
    virtual auto Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) -> gfx::geometry_handle = 0;
    // creates a new chunk from the compact streams of an EU07M model (positions, tangent frames as quaternions and texture
    // coordinates), with indices or without, in specified bank. a renderer which draws basic_vertex only gets them as such
    virtual auto Insert_Compact(gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) -> gfx::geometry_handle {
        auto vertices { gfx::decode_compact( Positions, Attributes ) };
        gfx::position_array().swap( Positions );
        gfx::compact_array().swap( Attributes );
        return Indices.empty() ? Insert( vertices, Userdata, Geometry, Type ) : Insert( Indices, vertices, Userdata, Geometry, Type ); }
    // whether Insert_Compact() keeps the compact streams on the card as they are, rather than getting them as basic_vertex
    virtual auto Keeps_Compact() const -> bool { return false; }
    // what the process and its parts keep in memory, in lines of text (rendering/common/memoryreport.h), for the self-test
    virtual auto Memory_Lines() -> std::vector<std::string> { return {}; }
    // the streaming of the geometry of the scenery models (modelstreaming, rendering/geometrystreamer.h). whether the renderer streams
    virtual auto Streams_Geometry() const -> bool { return false; }
    // the chunks of the bank take their data from Source when they're drawn or read, and let go of it when unused for a while. made
    // before the chunks of the bank (Insert_Streamed())
    virtual void Stream_Bank( gfx::geometrybank_handle const & /*Bank*/, std::shared_ptr<gfx::geometry_source const> /*Source*/ ) { /* nothing to do by default */ }
    // an empty chunk of a streamed bank, filled with the data of the bank. returns: handle to the chunk or NULL
    virtual auto Insert_Streamed( gfx::geometrybank_handle const & /*Bank*/, int const /*Type*/ ) -> gfx::geometry_handle { return {}; }
    // the data of a streamed bank loaded now and kept for good (a model of a vehicle which was streamed for the scenery)
    virtual void Pin_Bank( gfx::geometrybank_handle const & /*Bank*/ ) { /* nothing to do by default */ }
    // a streamed bank asked for ahead of its drawing (the prefetch), and kept meanwhile; the lower the Priority, the sooner
    virtual void Touch_Bank( gfx::geometrybank_handle const & /*Bank*/, float const /*Priority*/ ) { /* nothing to do by default */ }
    // whether the renderer can stream banks (the geometry streamer, which it updates each frame), whatever modelstreaming says: the
    // shapes of the sections are streamed with world.streaming (docs/world-streaming.md)
    virtual auto Streams_Banks() const -> bool { return false; }
    // whether what is drawn with the bank needn't wait for it: its data is there, or its last load failed (gfx::geometry_bank::settled()).
    // a streamed one is noted as used, and asked of the streamer when its data isn't there; the lower the Priority, the sooner
    virtual auto Bank_Settled( gfx::geometrybank_handle const & /*Bank*/, float const /*Priority*/ ) -> bool { return true; }
    // the data of a streamed bank given by the thread which read it as the bank was made (world.streaming). returns: whether it was taken
    virtual auto Supply_Bank( gfx::geometrybank_handle const & /*Bank*/, gfx::bank_data & /*Data*/ ) -> bool { return false; }
    // the streaming of the textures: whether the renderer reads the textures of the models ahead through
    // Prefetch_Textures(), which the prefetch of the models calls (rendering/common/modelprefetch.h). the opengl renderer goes through
    // the cells for them itself
    virtual auto Prefetches_Textures() const -> bool { return false; }
    // the data of the textures of the instance, its replaceable skins too, read ahead of their drawing, by the workers of the textures. Origin, the
    // camera, comes closer by Approach at most till it's asked for again. returns: false when it isn't known yet how much of them it needs
    virtual auto Prefetch_Textures( TAnimModel & /*Instance*/, glm::dvec3 const & /*Origin*/, double const /*Approach*/ ) -> bool { return true; }
    // the data of the textures of the material read ahead of its drawing (the shapes and the tracks of the scenery)
    virtual void Prefetch_Material( material_handle const /*Material*/, glm::dvec3 const & /*Origin*/ ) { /* nothing to do by default */ }
    // the textures whose data the workers are reading now, for the loading screen
    virtual auto Textures_Being_Read() const -> std::size_t { return 0; }
    // the textures read ahead around the start made on the gpu before the simulation starts (the loading screen): Collect, while the
    // prefetch goes through the area, gathers them; Make_Start_Textures() has them made and returns how many aren't made yet. once the simulation runs (jump_loading)
    // they are only read, for a part of the frame: what of them is seen is made as it's drawn, and the rest takes no memory of the gpu
    virtual void Collect_Start_Textures( bool const /*Collect*/ ) { /* nothing to do by default */ }
    virtual auto Make_Start_Textures() -> std::size_t { return 0; }
    // how many times so far something was drawn without its texture, which was still being made
    virtual auto Textures_Drawn_Late() const -> std::size_t { return 0; }
    // the textures of all there's within reach of the place read ahead at once, where the renderer goes through the cells for them itself
    virtual void Prefetch_Surroundings( glm::dvec3 const & /*Camera*/ ) { /* nothing to do by default */ }
    // replaces data of specified chunk with the supplied vertex data, starting from specified offset
    virtual auto Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, const std::size_t Offset = 0) -> bool = 0;
    // replaces the index and the vertex data of specified indexed chunk with the supplied data of the same counts.
    // returns: false if it wasn't replaced (the counts differ, or the backend can't)
    virtual auto Replace_Indexed( gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry ) -> bool { return false; }
    // adds supplied vertex data at the end of specified chunk
    virtual auto Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type) -> bool = 0;
    // moves the vertices of the chunk Geometry, made from the bind pose of Source, by Palette (skinning::palette()) on the gpu, with the
    // commands of the frame being made. returns: false when the renderer doesn't (the caller moves them on the cpu)
    virtual auto Skin_Geometry( gfx::geometry_handle const & /*Geometry*/, std::shared_ptr<skinning::skinned_geometry const> const & /*Source*/, std::span<glm::mat4 const> /*Palette*/ ) -> bool {
        return false; }
    // empties specified chunk, its handle stays valid to be filled again
    virtual void Erase( gfx::geometry_handle const & /*Geometry*/ ) {
        // a renderer which keeps no chunks of its own has none to empty
    }
    // lets go of every chunk of specified bank, each of them emptied (Erase()), for the bank to be filled anew: the handles to them are
    // no longer valid
    virtual void ClearBank( gfx::geometrybank_handle const & /*Bank*/ ) {
        // a renderer which keeps no chunks of its own has none to let go of
    }
    // provides direct access to index data of specfied chunk
    virtual auto Indices( gfx::geometry_handle const &Geometry ) const->gfx::index_array const & = 0;
	// provides direct access to vertex data of specfied chunk
	virtual auto Vertices( gfx::geometry_handle const &Geometry ) const ->gfx::vertex_array const & = 0;
	// the positions of the vertices of specified chunk, for what needs no more of them (the bounds of a model as it loads): a renderer
	// keeping the compact streams of an EU07M model gives them without making and keeping the basic_vertex Vertices() would
	virtual auto Positions( gfx::geometry_handle const &Geometry ) const -> gfx::position_array {
		auto const &vertices { Vertices( Geometry ) };
		gfx::position_array positions;
		positions.reserve( vertices.size() );
		for( auto const &vertex : vertices ) {
			positions.push_back( vertex.position ); }
		return positions; }
	// provides direct access to vertex user data of specfied chunk
	virtual auto UserData( gfx::geometry_handle const &Geometry ) const ->gfx::userdata_array const & = 0;
	// kind of geometry of specified chunk, -1 when the renderer doesn't tell
	virtual auto Primitive( gfx::geometry_handle const &Geometry ) const -> int { return -1; }
	// whether the 3D sleepers and switch timbers are drawn; where they aren't, the tracks keep their ballast as without them
	virtual auto Draws_Timbers() const -> bool { return false; }
    // material methods
    virtual auto Fetch_Material( std::string const &Filename, bool const Loadnow = true ) -> material_handle = 0;
    virtual void Bind_Material( material_handle const Material, TSubModel const *sm = nullptr, lighting_data const *lighting = nullptr ) = 0;
    virtual auto Material( material_handle const Material ) const -> IMaterial const * = 0;
    // the same material with its highlights damped, for faces which aren't polished like the surfaces they are cut from. backends which can't make one give back the material itself
    virtual auto Matte_Material( material_handle const Material ) -> material_handle { return Material; }
    // the same material with its texture tinted by the colour, as far as the userdata of the vertices says. backends which can't make one give back the material itself
    virtual auto Tinted_Material( material_handle const Material, glm::vec3 const &Colour ) -> material_handle { return Material; }
    // the material of a track blending its texture with those of up to three others (null: none) by the weights in y, z and w of the user data
    // of the vertices (world/TrackBlend.h). backends which can't make one give back the material itself
    virtual auto Blend_Material( material_handle const Material, std::array<material_handle, 3> const &Others ) -> material_handle { return Material; }
    // whether a material can be blended so
    virtual auto Blendable_Material( material_handle const Material ) -> bool { return false; }
    // heightmap terrain: material of a chunk blending the materials of up to 8 layers by their weights.
    // Weights: (Samples + 1)^2 values per layer, planar, rows of growing z, the weights of a sample adding up to 255; null with a single layer.
    // Placement: corner of the chunk (x, z) in the texture coordinates of its mesh, and the size of the chunk.
    // Reuse: a material made by this call before, to be filled anew, or null_handle.
    // Holes: (HoleSamples + 1)^2 values (255: the ground is cut there), rows like the weights; null without holes. the cells
    // cut out entirely are left out of the geometry, the material cuts the rest of the openings.
    // returns: the material. backends which can't blend give back the material of the layer covering the most
    virtual auto Terrain_Material( material_handle const Reuse, std::vector<gfx::terrain_layer> const &Layers, int const Samples, std::uint8_t const *Weights, glm::vec3 const &Placement,
                                   int const HoleSamples = 0, std::uint8_t const *Holes = nullptr ) -> material_handle;
    // gives back a material made by Terrain_Material, once its chunk is gone
    virtual void Terrain_Release( material_handle const Material ) { /* nothing to do by default */ }
    // the grass painted on the chunk of a material made by Terrain_Material, for the ground beyond the reach of the blades
    // (gfx.grass.far); an empty paint: none. Terrain_Material forgets it, the chunk gives it again after. backends which can't
    // draw it ignore it
    virtual void Terrain_Material_Grass( material_handle const Material, gfx::far_grass_paint const &Paint ) { /* nothing to do by default */ }
    // heightmap terrain: the grass to draw, the kinds of the grass palette and the chunks near the camera which have grass.
    // the data of the chunks is read during the call only; a chunk the renderer has with the same id and version isn't read
    // again. chunks left out are dropped. backends which can't draw grass ignore it
    virtual void Terrain_Grass( std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks ) { /* nothing to do by default */ }
    // shader methods
    virtual auto Fetch_Shader( std::string const &name ) -> std::shared_ptr<gfx::shader_program> = 0;
    // the name the program was fetched by, empty where it wasn't fetched by Fetch_Shader()
    virtual auto Shader_Name( std::shared_ptr<gfx::shader_program> const &Program ) const -> std::string { return {}; }
    // texture methods
    virtual auto Fetch_Texture( std::string const &Filename, bool const Loadnow = true, GLint format_hint = GL_SRGB_ALPHA ) -> texture_handle = 0;
    virtual void Bind_Texture( texture_handle const Texture ) = 0;
    virtual void Bind_Texture( std::size_t const Unit, texture_handle const Texture ) = 0;
    virtual auto Texture( texture_handle const Texture ) -> ITexture & = 0;
    virtual auto Texture( texture_handle const Texture ) const -> ITexture const & = 0;
    // a texture the scene has never drawn taken out of the gfx card and the memory, read again when it's used: the image of a
    // texture picker scrolled past. backends which keep their textures otherwise leave it
    virtual void Unload_Texture( texture_handle const Texture ) { /* nothing to do by default */ }
    // the same for a texture which was drawn, by a tool which draws one thing after another and doesn't come back to them
    virtual void Release_Texture( texture_handle const Texture ) { /* nothing to do by default */ }
    // as Unload_Texture() for all the textures of a material, those of its variants with them
    void Unload_Material( material_handle const Material );
    // as Release_Texture() for all the textures of a material; one of the replaceable skins or none is left alone
    void Release_Material( material_handle const Material );
    // utility methods
    virtual void Pick_Control_Callback( std::function<void( TSubModel const *, const glm::vec2 )> const & Callback ) = 0;
    virtual void Pick_Node_Callback( std::function<void( scene::basic_node * )> const & Callback ) = 0;
    virtual auto Pick_Control() const -> TSubModel const * = 0;
    virtual auto Pick_Node() const -> scene::basic_node const * = 0;
    // a node deleted from the scene is no longer given as picked
    virtual void Forget_Node( scene::basic_node const * /*Node*/ ) {
        // a renderer which keeps no node picked has none to forget
    }

    virtual auto Mouse_Position() const -> glm::dvec3 = 0;
    // whether the cursor was over something drawn when Mouse_Position() was read; a renderer which doesn't read it says no,
    // so a caller never takes a stale or empty position for a hit
    virtual auto Mouse_Hit() const -> bool { return false; }
    // editor helpers: matrices/position of the most recent color pass camera.
    // the view matrix is camera-relative (rotation only, camera at origin), matching the
    // camera-relative rendering used by the engine; build object matrices relative to Camera_Position().
    // default implementations return identity so backends without a usable camera still compile.
    virtual auto Camera_View_Matrix() const -> glm::mat4 { return glm::mat4( 1.f ); }
    virtual auto Camera_Projection_Matrix() const -> glm::mat4 { return glm::mat4( 1.f ); }
    virtual auto Camera_Position() const -> glm::dvec3 { return glm::dvec3( 0.0 ); }
    // makes a part of the cab glow in the next frame (rendering/common/highlight.h); by default it doesn't
    virtual void Highlight( gfx::highlight const &Highlight ) { /* nothing to do by default */ }
    // maintenance methods
    virtual void Update( double const Deltatime ) = 0;
    // the main loop begins a frame, before it reads the input: a renderer keeping the latency low waits here (reflex of vulkan)
    virtual void Frame_Start() { /* nothing to do by default */ }
    virtual void Update_Pick_Control() = 0;
    virtual void Update_Pick_Node() = 0;
    virtual auto Update_Mouse_Position() -> glm::dvec3 = 0;
    virtual bool Debug_Ui_State(std::optional<bool>) = 0;
    // debug methods
    virtual auto info_times() const -> std::string const & = 0;
    virtual auto info_stats() const -> std::string const & = 0;
    // the same data in sections, for the debug panel to show each under a header of its own, the ones marked open unfolded at
    // first. none: the panel shows info_times() and info_stats() as they are
    struct info_section {
        std::string title;
        std::string text;
        bool open { false };
    };
    virtual auto info_sections() const -> std::vector<info_section> const & {
        static std::vector<info_section> const none;
        return none; }
    // imgui renderer
	  virtual class imgui_renderer *GetImguiRenderer() = 0;
	  virtual void MakeScreenshot() = 0;
	  // the window as shown, the user interface included; a renderer that reads the window back has it in MakeScreenshot()
	  virtual void MakeInterfaceScreenshot() { MakeScreenshot(); }
    // draws the model of a scenery instance on its own into a square image of Size pixels on white background, the model
    // seen in perspective from the front, side and above and filling the image less Margin pixels at each edge.
    // Image receives rgb rows, top row first. returns false if the backend can't make previews or there's nothing to draw
    virtual auto Render_Preview( TAnimModel *Instance, int const Size, int const Margin, bool const Shadows, std::vector<std::uint8_t> &Image ) -> bool { return false; }
    // draws a vehicle standing on a level track from its left side, its front to the left, into an image Height pixels high and as
    // wide as the vehicle is long (vehicle_mini::MakeFrame()), on a transparent background. ToScale: in the common scale of the
    // miniatures of rail vehicles. Image receives rgba rows, bottom row first. returns false if the backend can't make them or
    // there's nothing to draw
    virtual auto Render_Mini( TDynamicObject *Vehicle, int const Height, bool const ToScale, glm::ivec2 &Size, std::vector<std::uint8_t> &Image ) -> bool { return false; }
    // runs the post-processing of the script screens (image:led_post, image:resize) on the gpu. nullptr when the backend
    // can't; the screens then do it on the cpu
    virtual auto Screen_post_processor() -> script_screens::post_processor * { return nullptr; }
};

// what the application has to know about a backend before its renderer exists: whether it can run here at all, and how its
// windows are made. a window made for opengl can't be drawn to with vulkan and the other way round, so the application asks
// the backend picked by gfxrenderer before the main window is made, and falls back to opengl when it can't run
struct gfx_backend_desc
{
    using create_method = std::unique_ptr<gfx_renderer>(*)();

    std::string name; // for the log
    create_method create { nullptr };
    // whether the backend can run on this machine. false: Reason tells why. null: it always can
    bool (*probe)( std::string &Reason ) { nullptr };
    // before glfwInit(), whichever backend is used: what glfw has to be told before it starts
    void (*beforeGlfwInit)() { nullptr };
    // glfw hints of the windows of the backend, set over the defaults before the main window is made. they stay in effect for
    // the windows made after it
    void (*window_hints)() { nullptr };
    // after the main window was made, before the renderer is. false: the backend can't use the window
    bool (*after_window)( GLFWwindow *Window ) { nullptr };
    // the main window couldn't be made; Reason is the error of glfw. tells the user what is missing
    void (*window_failed)( std::string const &Reason ) { nullptr };
    // the windows have an opengl context, which the windows made later can share
    bool gl_context { true };
};

class gfx_renderer_factory
{
public:
    bool register_backend(const std::string &backend, gfx_backend_desc const &desc);
    // the description of the backend registered by the name, null if there's none (e.g. not built in)
    gfx_backend_desc const *backend(const std::string &name) const;
    std::unique_ptr<gfx_renderer> create(const std::string &name);

    static gfx_renderer_factory* get_instance();

private:
    gfx::string_map<gfx_backend_desc> backends;
};

class imgui_renderer
{
  public:
	virtual ~imgui_renderer() = default;

	// how an image of the user interface is sampled
	struct image_options
	{
		bool srgb{true}; // the colours are srgb, made linear by the sampling; plain values otherwise
		bool nearest{false}; // the nearest texel instead of the linear filtering
		bool mipmaps{false}; // mipmaps made of the image, for an image drawn smaller than it is
	};

	virtual bool Init() = 0;
	virtual void Shutdown() = 0;
	virtual void BeginFrame() = 0;
	virtual void Render() = 0;
	// images of the user interface itself (e.g. the previews of the node bank), apart from the textures of the scene: rgba, rows
	// from the top. returns: id for ImGui::Image, 0 if the renderer can't make them
	virtual std::uint64_t Create_Image(std::uint8_t const *Rgba, int const Width, int const Height, image_options const &Options)
	{
		return 0;
	}
	std::uint64_t Create_Image(std::uint8_t const *Rgba, int const Width, int const Height)
	{
		return Create_Image(Rgba, Width, Height, image_options{});
	}
	// the image given other content, of the same or another size (Image 0: a new one). returns: its id, which can be a new one
	virtual std::uint64_t Update_Image(std::uint64_t const Image, std::uint8_t const *Rgba, int const Width, int const Height, image_options const &Options)
	{
		Release_Image(Image);
		return Create_Image(Rgba, Width, Height, Options);
	}
	virtual void Release_Image(std::uint64_t const Image) { /* nothing to do by default */ }
};

extern std::unique_ptr<gfx_renderer> GfxRenderer;

//---------------------------------------------------------------------------
