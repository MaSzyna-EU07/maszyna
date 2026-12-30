#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>
#include <functional>
#include <unordered_map>

#include "object.h"
#include "bindable.h"
#include "rendering/common/shadersource.h"
#include "utilities/detachedcache.h"

namespace gl
{
    using shader_exception = gfx::shader_exception;

    // the settings of the game the shaders take (shaders/ogl46/settings.glsl): the ids of the specialization constants of the
    // SPIR-V binaries; compiled from the source, the shaders get them as constants (gl::glsl_settings_defines())
    enum class shader_setting : GLuint
    {
        shadowmap = 0,
        envmap = 1,
        motionblur = 2,
        postfx = 3,
        extraeffects = 4,
        output_gamma = 5,
        simpleShading = 6,
        count = 7
    };

    // a shader of shaders/ogl46/: the SPIR-V binary of shaders/ogl46bin/ when there's an up to date one (gfx.shaders.binaries),
    // compiled from the source otherwise
    class shader : public object
    {
    public:
        // Defines: lines put before the source (after the version), e.g. "#define MODEL_DRAWS 1\n" for a variant of the shader
        explicit shader(const std::string &filename, const std::string &defines = {});
        ~shader();

        using components_e = gfx::shader_components;
        using texture_entry = gfx::shader_texture_entry;
        using defaultparam_e = gfx::shader_param_default;
        using param_entry = gfx::shader_param_entry;

        // the textures and the parameters the materials give it (#pragma texture, #pragma param of its source)
        gfx::shader_texture_conf const &texture_conf() const
        {
            return m_texture_conf;
        }
        gfx::shader_param_conf const &param_conf() const
        {
            return m_param_conf;
        }
        // its file
        std::string const &name() const
        {
            return m_name;
        }
        // whether the shader was loaded from a SPIR-V binary
        bool is_binary() const
        {
            return m_binary;
        }
        // the shader compiled from the source: the shader itself, or for a binary one the same shader compiled from the source
        // (a program can't be linked from binaries and sources together). throws shader_exception
        GLuint source_object() const;
        // the lines put before the source (the Defines of the constructor)
        std::string const &defines() const
        {
            return m_defines;
        }
        bool is_vertex() const
        {
            return m_type == GL_VERTEX_SHADER;
        }

    private:
        bool load_binary(gfx::shader_source const &Source);
        GLuint compile_source(gfx::shader_source const &Source) const;

        gfx::shader_texture_conf m_texture_conf;
        gfx::shader_param_conf m_param_conf;
        std::string m_name;
        GLenum m_type{0};
        std::string m_defines;
        bool m_binary{false};
        // compiled by source_object() for a binary shader, through a const shader (gl::program::link()). made and used by the
        // thread of the opengl context alone
        detached_cache<GLuint> m_source_object;
    };

    class program : public gfx::shader_program, public object, public bindable<program>
    {
    public:
        program();
        explicit program(std::vector<std::reference_wrapper<const gl::shader>> const &);
        ~program();

        using bindable::bind;
        static void bind(GLuint i);

        // the shaders are linked by link(), which has to come while they are there
        void attach(const shader &);
        void link();

        // for a program linked from a compute shader only: binds it and runs the given number of work groups
        void dispatch(GLuint groups_x, GLuint groups_y = 1, GLuint groups_z = 1);

        // whether the program was linked from SPIR-V binaries
        bool is_binary() const
        {
            return m_binary;
        }

        // the program bound now (bind()), nullptr when none
        static program *bound()
        {
            return static_cast<program *>(active);
        }
        // the program drawing the compact vertex layout of the EU07M models (gfx::opengl46_vaogeometrybank) in place of this one:
        // this one when its vertex shader reads only what that layout gives, otherwise its variant with COMPACT_VERTEX defined for
        // the vertex shader, made the first time it's asked for. nullptr with the Reason when the variant can't be made or reads
        // what the layout doesn't give (a vertex shader without a COMPACT_VERTEX path). the variant belongs to this program
        program *CompactLayout(std::string &Reason);
        // the program this one is the compact variant of (CompactLayout()), nullptr for one which isn't
        program *FullLayout() const
        {
            return m_fulllayout;
        }

	private:
        // a shader the program was linked from, for its variants
        struct source_entry
        {
            std::string filename;
            std::string defines;
            bool vertex{false};
        };

        void init();
        // whether the active inputs of the program are all at locations the compact layout gives
        bool ReadsCompactLayout() const;

        std::vector<shader const *> m_attached;
        bool m_binary{false};
        std::vector<source_entry> m_sources;
        // CompactLayout(): asked for already, the program it gave, the variant made for it; of a variant, the program it is of
        bool m_compacttried{false};
        program *m_compactlayout{nullptr};
        std::unique_ptr<program> m_compactvariant;
        program *m_fulllayout{nullptr};
	};

    // whether the shaders are loaded from the SPIR-V binaries where there are some: gfx.shaders.binaries, an opengl 4.6 driver,
    // and the constants of the game the same as those the binaries were compiled with (gl::glsl_common_matches())
    bool shader_binaries_enabled();
}
