#include "stdafx.h"
#include "rendering/nullrenderer.h"

#include "application/application.h"
#include "rendering/common/shadersource.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <format>

namespace
{

// what the null renderer is asked for and doesn't do
class not_implemented : public std::runtime_error
{
  public:
    using std::runtime_error::runtime_error;
};

// the null renderer draws nothing, but parts of the ui make textures with gl calls of their own. the window has no hints,
// so any context will do for them: a machine without a graphics driver (a test runner) has only the basic one of the system
bool null_after_window(GLFWwindow *Window)
{
    glfwMakeContextCurrent(Window);
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
    {
        ErrorLog("Bad init: failed to initialize glad");
        return false;
    }
    return true;
}

gfx_backend_desc null_backend_desc()
{
    gfx_backend_desc desc;
    desc.name = "null";
    desc.create = &null_renderer::create_func;
    desc.after_window = &null_after_window;
    desc.gl_context = true;
    return desc;
}

} // namespace

void null_imgui_renderer::BeginFrame()
{
    auto &io { ImGui::GetIO() };
    if( false == io.Fonts->IsBuilt() ) {
        unsigned char *pixels { nullptr };
        int width { 0 };
        int height { 0 };
        io.Fonts->GetTexDataAsAlpha8( &pixels, &width, &height );
    }
}

bool null_renderer::Render()
{
    // the ui frame begun by the application has to be ended, or imgui won't start the next one
    Application.render_ui();
    return true;
}

bool null_renderer::Init( GLFWwindow *Window )
{
    if( true == Global.test.skip_assets() ) {
        // a test run without the assets (test.noassets) reads no material nor texture file: the names are kept as they're given
        return true;
    }
    try {
        // the programs of the materials say which of their textures the shapes follow. without them every material would come out
        // as none, and so would the cache of the shapes, which a drawing renderer takes for its own
        gfx::MaterialShaderDirectives( gfx::shader_api::vulkan14, "default_1" );
    }
    catch( gfx::shader_exception const &error ) {
        ErrorLog( std::format( "Bad init: the null renderer reads the materials with the shaders of the vulkan renderer, and can't: {}", error.what() ) );
        return false;
    }
    // the textures are cut down to the size the renderers drawing them take before what's known of them is read (load_DDS())
    // (they cap it at the device's limit too, which can't lower it: maxtexturesize is clamped to 8192 when it's parsed, and gl 4.6 and
    // vulkan 1.4 give at least that)
    Global.CurrentMaxTextureSize = Global.iMaxTextureSize;
    // texture_bank owns the textures its factory makes, which it takes as raw pointers, as with the vulkan renderer
    textureBank = std::make_unique<texture_bank>( []() -> texture_source * { return new DescribedTexture(); } ); // NOSONAR: texture_bank owns it
    materialBank.emplace();
    return true;
}

material_handle null_renderer::Fetch_Material( std::string const &Filename, bool const Loadnow )
{
    if( materialBank.has_value() ) {
        // a set of values in a material file ([a b c]) picks one with the engine of the simulation (deserialize_random_set()). the
        // null renderer read no material file before, so it puts the engine back: a test run draws what it drew, whatever its materials
        auto const engine { Global.random_engine }; // NOSONAR: a copy of the simulation's reproducible engine, which nothing secure uses
        auto const material { materialBank->create( Filename, Loadnow ) };
        Global.random_engine = engine;
        return material;
    }
    m_materials.push_back( std::make_shared<opengl_material>() );
    m_materials.back()->name = Filename;
    return static_cast<material_handle>( m_materials.size() );
}

IMaterial const *null_renderer::Material( material_handle const Material ) const
{
    if( materialBank.has_value() ) {
        return &materialBank->material( Material );
    }
    return ( Material > 0 && static_cast<std::size_t>( Material ) <= m_materials.size() ? m_materials[ Material - 1 ].get() : IMaterial::null_material() );
}

std::shared_ptr<gfx::shader_program> null_renderer::Fetch_Shader( std::string const &name )
{
    if( false == materialBank.has_value() ) {
        throw not_implemented( "not impl" );
    }
    if( auto const lookup { shaders.find( name ) }; lookup != shaders.end() ) {
        return lookup->second;
    }
    auto program { std::make_shared<gfx::shader_program>( gfx::MaterialShaderDirectives( gfx::shader_api::vulkan14, name ) ) };
    shaders.try_emplace( name, program );
    return program;
}

texture_handle null_renderer::Fetch_Texture( std::string const &Filename, bool const Loadnow, GLint const format_hint )
{
    if( nullptr == textureBank ) {
        return null_handle;
    }
    auto const texture { textureBank->create( Filename, Loadnow, format_hint ) };
    if( texture != null_handle ) {
        // what was read of the texture is all there is to know of it here
        textureBank->texture( texture ).release();
    }
    return texture;
}

ITexture &null_renderer::Texture( texture_handle const Texture )
{
    if( ( Texture == null_handle ) || ( nullptr == textureBank ) ) {
        return *ITexture::null_texture();
    }
    return textureBank->texture( Texture );
}

ITexture const &null_renderer::Texture( texture_handle const Texture ) const
{
    if( ( Texture == null_handle ) || ( nullptr == textureBank ) ) {
        return *ITexture::null_texture();
    }
    return textureBank->texture( Texture );
}

std::unique_ptr<gfx_renderer> null_renderer::create_func()
{
    return std::make_unique<null_renderer>();
}

bool null_renderer::renderer_register = gfx_renderer_factory::get_instance()->register_backend("null", null_backend_desc());
