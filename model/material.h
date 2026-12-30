/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "interfaces/IMaterial.h"
#include "utilities/Classes.h"
#include "utilities/transparenthash.h"
#include "model/Texture.h"
#include "rendering/common/shadersource.h"
#include "gl/ubo.h"

// a collection of parameters for the rendering setup.
// for modern opengl this translates to set of attributes for shaders
struct opengl_material : public IMaterial {
    using texture_set = std::array<texture_handle, gl::MAX_TEXTURES>;

    texture_set textures = { null_handle };
    // alternative texture sets, defined with "textureN_variants:" key.
    // one of them is picked per rendered model instance, empty when the material declares no variants.
    // NOTE: all variants share the remaining material properties, opacity and translucency included
    std::vector<texture_set> texture_variants;
    std::array<glm::vec4, gl::MAX_PARAMS> params;
    std::vector<gfx::shader_param_entry> params_state;

    std::shared_ptr<gfx::shader_program> shader;
    std::optional<float> opacity;
    std::optional<float> selfillum;
    float glossiness { 10.f };
    int shadow_rank { 0 }; // priority as shadow caster; higher = more likely to be skipped

    std::string name;
    glm::vec2 size { -1.f, -1.f }; // 'physical' size of bound texture, in meters

// constructors
    opengl_material();

// methods
    bool deserialize(cParser &Input, bool const Loadnow);
	  void finalize(bool Loadnow) override;
	  bool update() override;
	  float get_or_guess_opacity() const override;
	  bool is_translucent() const override;
	  glm::vec2 GetSize() const override
	  {
		  return size;
	  }
	  std::string GetName() const override
	  {
		  return name;
	  }
	  std::optional<float> GetSelfillum() const override
	  {
		  return selfillum;
	  }
	  int GetShadowRank() const override
	  {
		  return shadow_rank;
	  }
	  texture_handle GetTexture(int slot) const override
	  {
		  return textures[slot];
	  }
	  std::vector<texture_handle> GetAllTextures() const override
	  {
		  std::vector<texture_handle> all(textures.begin(), textures.end());
		  for (auto const &variant : texture_variants)
			  all.insert(all.end(), variant.begin(), variant.end());
		  return all;
	  }
	  // returns texture set to use for model instance identified by provided variant id
	  texture_set const &GetTextures(std::uint32_t const Variant) const
	  {
		  return (
			  texture_variants.empty() ?
				  textures :
				  texture_variants[Variant % texture_variants.size()]);
	  }
	// members
    struct path_data {
        std::unordered_map<std::string, int, transparent_string_hash, std::equal_to<>> index_map;
        std::vector<std::string> data;
    };
    static path_data paths;
    bool is_good { false }; // indicates material was compiled without failure
    int path{ -1 }; // index to material path
    bool update_on_weather_change{ false };
    bool update_on_season_change{ false };
    bool bareField{ false }; // shows the soil of a ploughed or a harrowed field (BareField()), with puddles in a downpour

private:
// types
    // texture binding which comes with a pool of alternatives: slot the binding fills, and the pool itself
    using variant_binding = std::pair<std::size_t, std::vector<std::string> const *>;

// methods
    // imports member data pair from the config file
    bool
        deserialize_mapping( cParser &Input, int const Priority, bool const Loadnow );
    // imports texture binding, potentially carrying a pool of alternatives, from the config file
    void
        deserialize_texture_mapping( cParser &Input, std::string const &Key, int const Priority );
    // returns texture slot provided binding key resolves to, or -1 if it doesn't resolve to any
    int
        texture_slot( std::string const &Key );
    // fills the alternative texture sets from provided pools, one set per entry of the longest pool
    void
        build_texture_variants( std::vector<variant_binding> const &Bindings, bool const Loadnow );
    // steps of finalize(): the textures and the shader named in the file, the parameters given in it, the defaults of the shader
    // for the parameters and the textures left out
    void
        bind_textures( bool const Loadnow );
    void
        assume_shader();
    void
        assign_param( std::string const &Binding, glm::vec4 const &Value );
    void
        default_param( std::string const &Name, gfx::shader_param_entry const &Entry );
    void
        check_texture( std::string const &Name, gfx::shader_texture_entry const &Entry );
    void
        check_legacy_textures();
    // the pairs of a block up to its end. past the limit the block isn't read as one, what is in it goes with the block around it
    void
        deserialize_pairs( cParser &Input, int const Priority, bool const Loadnow );
    // steps of deserialize_mapping(): the rest of a block, a value with the block it may open, and the attributes
    void
        deserialize_block( cParser &Input, int const Priority, bool const Loadnow );
    void
        discard_value( cParser &Input, bool const Loadnow );
    void
        deserialize_attribute( cParser &Input, std::string_view Key, int const Priority, bool const Loadnow );
    void
        deserialize_param( cParser &Input, std::string const &Key, int const Priority );
    void
        deserialize_shader( cParser &Input, int const Priority );
        void log_error(const std::string &str) const;

// members
    // priorities for textures, shader, opacity
    int m_shader_priority = -1;
    int m_opacity_priority = -1;
    int m_selfillum_priority = -1;
    int m_glossiness_priority = -1;

    struct parse_info_s
    {
        struct tex_def
        {
            std::string name;
            int priority;
            // optional pool of alternative textures for the same binding, one picked per model instance.
            // empty for regular, single texture bindings
            std::vector<std::string> variants;
        };
        struct param_def
        {
            glm::vec4 data;
            int priority;
        };
        std::unordered_map<std::string, tex_def, transparent_string_hash, std::equal_to<>> tex_mapping;
        std::unordered_map<std::string, param_def, transparent_string_hash, std::equal_to<>> param_mapping;
        int open_blocks { 0 }; // the blocks being read, one inside another
        bool blocks_told { false }; // whether the log tells of those past the limit
    };
    std::unique_ptr<parse_info_s> parse_info;
};

class material_manager {

public:
    material_manager() { m_materials.emplace_back(); } // empty bindings for null material

    material_handle
        create( std::string const &Filename, bool const Loadnow );
    // material described by provided text (the content of a .mat file), not kept in a file. returns: handle to the material or null_handle
    material_handle
        create_from_text( std::string_view const Name, std::string const &Definition );
    // copy of provided material with its specular highlights and reflections damped. returns: handle to the copy, made once per material
    material_handle
        create_matte( material_handle const Material );
    // copy of provided material with its texture tinted to the colour as far as the userdata of the vertices says. returns: handle to
    // the copy, made once per material and colour; the material itself when its shader can't tint it
    material_handle
        create_tinted( material_handle const Material, glm::vec3 const &Colour );
    // the material of a track blending its texture with those of up to three others (null: none) by the weights in y, z and w of
    // the user data of the vertices (mat_trackblend). returns: handle to it, made once, or the material itself where it can't be blended
    material_handle
        create_blend( material_handle const Material, std::array<material_handle, 3> const &Others );
    // whether the material can be blended so: a diffuse texture lit as mat_default, or with a normal map (and a specgloss map)
    // lit as normalmap, sunlessnormalmap or shadowlessnormalmap (and their _specgloss), or parallax, or pbr_parallax without an
    // emissive texture; not tinted. the blending materials take the
    // textures of another season or weather with the materials they blend
    bool
        blendable( material_handle const Material );
    opengl_material const &
        material( material_handle const Material ) const { return m_materials[ Material ]; }
    opengl_material &
        material( material_handle const Material ) { return m_materials[ Material ]; }
    // the number of the materials, the null one included: a valid handle is below it
    std::size_t
        size() const { return m_materials.size(); }
    // material updates executed when environment changes
    // GE#692: registerable callbacks in environment manager
    void
        on_weather_change();
    void
        on_season_change();

private:
// types
    using material_sequence = std::vector<opengl_material>;
    // a blending material: the material of the track, those it blends into at the ends
    using blend_key = std::tuple<material_handle, material_handle, material_handle, material_handle>;
// methods:
    // checks whether specified material is in the material bank, asked for with these traits. returns its handle, or null_handle.
    material_handle
        find_in_databank( std::string const &Materialname, std::string_view const Traits ) const;
    // the matte and tinted copies of the materials changed with the weather or the season made again from them, under their handles
    void
        update_variants( bool const Weather );
    // how the material is lit, of the materials a track blends: 0 as mat_default, 1 normalmap, 2 sunlessnormalmap,
    // 3 shadowlessnormalmap, 4 more for their _specgloss, 9 parallax, 16 pbr_parallax; -1 where it can't be blended
    int
        blend_lighting( material_handle const Material );
    // the blending material made of the current textures of the materials. returns: false when they can't be blended
    bool
        build_blend( blend_key const &Key, opengl_material &Blend );
    // the shader, the textures and the parameters of the blending material of a pbr_parallax one
    void
        fill_pbr_blend( opengl_material &Blend, material_handle const Material, std::array<material_handle, 3> const &Others );
    // the texture of the material by its name in the shader, null where it can't be blended or has none
    texture_handle
        blend_texture( material_handle const Material, char const *Name );
    // the blending materials made again in their places, after the materials changed their textures
    void
        rebuild_blends();
    public:
    // checks whether specified file exists. returns name of the located file, or empty string.
    static std::pair<std::string, std::string>
        find_on_disk( std::string const &Materialname );

	private:
	  // members:
    material_sequence m_materials;
    resource_index m_materialmappings;
    std::unordered_map<material_handle, material_handle> m_mattes;
    std::map<std::tuple<material_handle, float, float, float>, material_handle> m_tints;
    std::map<blend_key, material_handle> m_blends;
    std::vector<std::pair<material_handle, blend_key>> m_blendsources;
    std::unordered_map<material_handle, int> m_blendables;
};

//---------------------------------------------------------------------------
