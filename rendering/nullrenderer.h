/* This Source Code Form is subject to the terms of the Mozilla Public
* License, v. 2.0. If a copy of the MPL was not distributed with this
* file, You can obtain one at http://mozilla.org/MPL/2.0/. */

#pragma once

#include "model/Texture.h"
#include "rendering/geometrybank.h"
#include "model/material.h"
#include "rendering/renderer.h"
#include "stdafx.h"
#include <glm/fwd.hpp>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <functional>
#include <unordered_map>

class null_geometrybank : public gfx::geometry_bank {
public:
// constructors:
    null_geometrybank() = default;
// destructor
    ~null_geometrybank() = default;

private:
// methods:
    // create() subclass details
    void
        create_( gfx::geometry_handle const &Geometry ) override { /* null implementation, nothing to do */ }
    // replace() subclass details
    void
        replace_( gfx::geometry_handle const &Geometry ) override { /* null implementation, nothing to do */ }
    // draw() subclass details
    auto
        draw_( gfx::geometry_handle const &Geometry, gfx::stream_units const &Units, unsigned int const Streams ) -> std::size_t override { return 0; }
    // release() subclass details
    void
        release_() override { /* null implementation, nothing to do */ }
};

// a texture of the null renderer of the game: what its file says of it (its size, whether it has alpha), read as the renderers
// drawing it read it, with no object made of it and no copy of its data kept. of a dds or ktx2 file only the header is read (and of
// bc7 the level of up to 256x256 texels its alpha is checked on)
struct DescribedTexture : public texture_source {
    DescribedTexture() { describedOnly = true; }
    bool create( bool ) override { return false; }
    size_t get_id() const override { return 0; }
    void release() override { data = std::vector<unsigned char>(); }
    void update_from_memory( size_t, size_t, const uint8_t * ) override { /* nothing is drawn with it */ }
    bool resident() const override { return false; }
    void destroy() override { /* no object was made of it */ }
};

// user interface backend which draws nothing: imgui still builds its frames, so the ui code runs as usual
class null_imgui_renderer final : public imgui_renderer {
public:
    bool Init() override { return true; }
    void Shutdown() override { /* null implementation, nothing to do */ }
    // imgui wants its font atlas built before a frame starts; that's done on the cpu, no texture is made of it
    void BeginFrame() override;
    void Render() override { /* null implementation, nothing to do */ }
};

// bare-bones render controller, in lack of anything better yet
// it's the renderer of the test mode (--test) and of --build-caches: models are loaded for the physics. started for the game (Init()),
// it reads the materials and the descriptions of their textures as the renderers drawing them do, with no texture made, so that what
// the scenery makes of them is what it makes with those (the cache of the shapes, world.terrain). the model converters make it
// without Init() and keep the names of the materials as they're given
class null_renderer : public gfx_renderer {

public:
// types
// constructors
    null_renderer() = default;
// destructor
    ~null_renderer() = default;
// methods
    bool
        Init( GLFWwindow *Window ) override;
    // main draw call. returns false on error
    bool
        Render() override;
    void
        SwapBuffers() override { /* null implementation, nothing to do */ }
    inline
    float
        Framerate() override { return 10.0f; }

    bool AddViewport(const global_settings::extraviewport_config &conf) override { return false; }
    bool Debug_Ui_State(std::optional<bool>) override { return false; }
    void Shutdown() override { /* null implementation, nothing to do */ }

    // geometry methods
    // NOTE: hands-on geometry management is exposed as a temporary measure; ultimately all visualization data should be generated/handled automatically by the renderer itself
    // creates a new geometry bank. returns: handle to the bank or NULL
    gfx::geometrybank_handle
        Create_Bank() override { return m_geometry.register_bank(std::make_unique<null_geometrybank>()); }
    // creates a new indexed geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
	gfx::geometry_handle Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override {
		return m_geometry.create_chunk( Indices, Vertices, Userdata, Geometry, Type ); }
    // creates a new geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
	gfx::geometry_handle Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type) override {
                gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

                return m_geometry.create_chunk(Vertices, Userdata, Geometry, Type);
            }
    // replaces data of specified chunk with the supplied vertex data, starting from specified offset
	        bool Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, const std::size_t Offset = 0) override {
            gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

            return m_geometry.replace(Vertices, Userdata, Geometry, Offset);
        }
    // adds supplied vertex data at the end of specified chunk
	    void ClearBank(gfx::geometrybank_handle const &Bank) override {
            m_geometry.clear(Bank);
        }
	    bool Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type) override {
            gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

            return m_geometry.append(Vertices, Userdata, Geometry);
        }
    // provides direct access to index data of specfied chunk
    gfx::index_array const &
        Indices( gfx::geometry_handle const &Geometry ) const override { return m_geometry.indices(Geometry); }
    // provides direct access to vertex data of specfied chunk
    gfx::vertex_array const &
        Vertices( gfx::geometry_handle const &Geometry ) const override { return m_geometry.vertices(Geometry); }
	// provides direct access to vertex data of specfied chunk
	gfx::userdata_array const &
		UserData( gfx::geometry_handle const &Geometry ) const override { return m_geometry.userdata(Geometry); }
    // material methods
    material_handle
        Fetch_Material( std::string const &Filename, bool const Loadnow = true ) override;
    void
        Bind_Material( material_handle const Material, TSubModel const *sm = nullptr, lighting_data const *lighting = nullptr ) override { /* null implementation, nothing to do */ }
    IMaterial const *
        Material( material_handle const Material ) const override;
    // shader methods
    // the textures and the parameters of the program, of the sources of the vulkan renderer (gfx::MaterialShaderDirectives())
    auto Fetch_Shader( std::string const &name ) -> std::shared_ptr<gfx::shader_program> override;
    // texture methods
    // without Init() no textures are loaded; whoever asks gets the null texture
    texture_handle
        Fetch_Texture( std::string const &Filename, bool const Loadnow = true, GLint format_hint = GL_SRGB_ALPHA ) override;
    void
        Bind_Texture( texture_handle const Texture ) override { /* null implementation, nothing to do */ }
    void
        Bind_Texture( std::size_t const Unit, texture_handle const Texture ) override { /* null implementation, nothing to do */ }
    ITexture &
        Texture( texture_handle const Texture ) override;
    ITexture const &
        Texture( texture_handle const Texture ) const override;
    // utility methods
    void
        Pick_Control_Callback( std::function<void( TSubModel const *, const glm::vec2  )> Callback ) override { /* null implementation, nothing to do */ }
    void
        Pick_Node_Callback( std::function<void( scene::basic_node * )> Callback ) override { /* null implementation, nothing to do */ }
    TSubModel const *
        Pick_Control() const override { return nullptr; }
    scene::basic_node const *
        Pick_Node() const override { return nullptr; }
    glm::dvec3
        Mouse_Position() const override { return glm::dvec3(); }
    // maintenance methods
    void
        Update( double const Deltatime ) override { /* null implementation, nothing to do */ }
    void
        Update_Pick_Control() override { /* null implementation, nothing to do */ }
    void
        Update_Pick_Node() override { /* null implementation, nothing to do */ }
    glm::dvec3
        Update_Mouse_Position() override { return glm::dvec3(); }
    // debug methods
    std::string const &
        info_times() const override { return empty_str; }
    std::string const &
        info_stats() const override { return empty_str; }
	  void MakeScreenshot() override { /* null implementation, nothing to do */ }

    static std::unique_ptr<gfx_renderer> create_func();

    static bool renderer_register;

    imgui_renderer *GetImguiRenderer() override
	{
		return &m_imgui;
	}

  private:
    std::string empty_str;
    null_imgui_renderer m_imgui;
    gfx::geometrybank_manager m_geometry;
    std::vector<std::shared_ptr<opengl_material>> m_materials;
    // started for the game (Init()): the materials read from their files, their textures described, the programs of the materials
    std::optional<material_manager> materialBank;
    std::unique_ptr<texture_bank> textureBank;
    // transparent hasher, so the names can be looked up without a temporary std::string
    struct StringHash {
        using is_transparent = void;
        std::size_t operator()( std::string_view const Text ) const noexcept { return std::hash<std::string_view> {}( Text ); }
    };
    std::unordered_map<std::string, std::shared_ptr<gfx::shader_program>, StringHash, std::equal_to<>> shaders;
};
