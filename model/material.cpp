/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/modelview.h"

#include "model/material.h"
#include "model/materialkeys.h"
#include "rendering/renderer.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "utilities/Logs.h"
#include "environment/fieldpuddles.h"
#include "scene/sn_utils.h"
#include "utilities/globalgraphics.h"
#include "world/worldsourcelimits.h"
#include "world/trees/treepool.h"

#include <algorithm>
#include <array>
#include <format>
#include <string_view>
#include <utility>

opengl_material::path_data opengl_material::paths;

opengl_material::opengl_material()
{
    params.fill(glm::vec4(std::numeric_limits<float>::quiet_NaN()));
}

bool
opengl_material::deserialize( cParser &Input, bool const Loadnow ) {
    parse_info = std::make_unique<parse_info_s>();

    bool result { false };
    while( true == deserialize_mapping( Input, 0, Loadnow ) ) {
        result = true; // once would suffice but, eh
    }

    if( path == -1
     && ( update_on_weather_change || update_on_season_change ) ) {
        // record current texture path in the material, potentially needed when material is reloaded on environment change
        // NOTE: we're storing this only for textures that can actually change, to keep the size of path database modest
        auto const lookup{ paths.index_map.find( Global.asCurrentTexturePath ) };
        if( lookup != paths.index_map.end() ) {
            path = lookup->second;
        }
        else {
            path = static_cast<int>( paths.data.size() );
            paths.data.emplace_back( Global.asCurrentTexturePath );
            paths.index_map.try_emplace( Global.asCurrentTexturePath, path );
        }
    }

    return result;
}

void opengl_material::log_error(const std::string &str) const
{
    ErrorLog("bad material: " + name + ": " + str, logtype::material);
}

std::map<std::string, int, std::less<>> const texture_bindings {

    { "diffuse", 0 },
    { "normals", 1 },
    { "normalmap", 1 }
};

int opengl_material::texture_slot( std::string const &Key )
{
    auto key { Key };

    if( ( key.size() > 0 ) && ( key[ 0 ] != '_' ) )
    {
        // numbered binding, "textureN:" fills the slot N-1
        if( auto const slot { material_keys::slot_of( key, gl::MAX_TEXTURES ) }; slot.has_value() ) {
            return static_cast<int>( *slot );
        }
        log_error( "invalid texture binding: " + key );
        is_good = false;
        return -1;
    }

    if( key.size() > 2 )
    {
        // named binding, the slot it fills is up to the shader
        key.erase( 0, 1 );
        key.pop_back();
        if( shader && shader->texture_conf.contains( key ) ) {
            return static_cast<int>( shader->texture_conf[ key ].id );
        }
        if( auto const lookup { texture_bindings.find( key ) };
            ( shader == nullptr ) && ( lookup != texture_bindings.end() ) ) {
            return lookup->second;
        }
        // ignore unrecognized texture bindings in legacy render mode, it's most likely data for more advanced shaders
        if( ( Global.GfxRenderer == "default" ) || ( Global.GfxRenderer == "vulkan" ) ) {
            log_error( "unknown texture binding: " + key );
            is_good = false;
        }
        return -1;
    }

    log_error( "unrecognized texture binding: " + key );
    is_good = false;
    return -1;
}

namespace {

// the texture of a single texel which a unit of a material shows when its shader can do without the texture and the material
// gives none (the fourth argument of #pragma texture). made once for each colour, shared by all the materials
texture_handle
default_texture( gfx::shader_texture_default const Default ) {

    struct texel_source {
        char const *name;
        std::array<std::uint8_t, 4> texel;
    };
    using enum gfx::shader_texture_default;
    texel_source source { "internal_src:material/default_black", { 0, 0, 0, 255 } };
    if( Default == white ) { source = { "internal_src:material/default_white", { 255, 255, 255, 255 } }; }
    else if( Default == red ) { source = { "internal_src:material/default_red", { 255, 0, 0, 255 } }; }
    else if( Default == yellow ) { source = { "internal_src:material/default_yellow", { 255, 255, 0, 255 } }; }

    auto const handle { GfxRenderer->Fetch_Texture( source.name, true ) };
    if( handle == null_handle ) { return null_handle; }
    // a texture just made is the stub of the generated textures, larger than the texel it gets here
    if( auto &texture { GfxRenderer->Texture( handle ) };
        ( texture.get_width() != 1 ) || ( texture.get_height() != 1 ) ) {
        texture.update_from_memory( 1, 1, source.texel.data() );
    }
    return handle;
}

} // namespace

void opengl_material::build_texture_variants( std::vector<variant_binding> const &Bindings, bool const Loadnow )
{
    if( true == Bindings.empty() ) { return; }

    // build a texture set for each entry of the largest of the declared pools.
    // pools of different size can be combined, shorter ones simply repeat from the start
    std::size_t variantcount { 0 };
    for( auto const &[ slot, pool ] : Bindings ) {
        variantcount = std::max( variantcount, pool->size() );
    }
    texture_variants.resize( variantcount, textures );

    for( auto const &[ slot, pool ] : Bindings ) {
        for( std::size_t variantindex = 0; variantindex < variantcount; ++variantindex ) {
            auto const &texturename { ( *pool )[ variantindex % pool->size() ] };
            auto const texturehandle { GfxRenderer->Fetch_Texture( texturename, Loadnow ) };
            if( texturehandle == null_handle ) {
                // a single bad entry shouldn't take down the whole material, fall back to the basic texture
                log_error( "missing texture variant: " + texturename );
                continue;
            }
            texture_variants[ variantindex ][ slot ] = texturehandle;
        }
    }
}

void opengl_material::bind_textures( bool const Loadnow ) {

    // texture bindings which come with a pool of alternatives, gathered while resolving regular bindings
    std::vector<variant_binding> variantbindings;

    for( auto const &[ bindingkey, binding ] : parse_info->tex_mapping )
    {
        auto const slot { texture_slot( bindingkey ) };
        if( slot < 0 ) { continue; }

        textures[ slot ] = GfxRenderer->Fetch_Texture( binding.name, Loadnow );
        if( binding.variants.size() > 1 ) {
            variantbindings.emplace_back( static_cast<std::size_t>( slot ), &( binding.variants ) );
        }
    }

    build_texture_variants( variantbindings, Loadnow );
}

// the shader of a material which doesn't name one, by the textures it has
void opengl_material::assume_shader() {

// GE#675: add error severity to logging, re-enable these errors as low severity messages
    if (textures[0] == null_handle)
    {
//        log_error("shader not specified, assuming \"default_0\"");
        shader = GfxRenderer->Fetch_Shader("default_0");
    }
    else if (textures[1] == null_handle)
    {
//        log_error("shader not specified, assuming \"default_1\"");
        shader = GfxRenderer->Fetch_Shader("default_1");
    }
    else if (textures[2] == null_handle)
    {
//        log_error("shader not specified, assuming \"default_2\"");
        shader = GfxRenderer->Fetch_Shader("default_2");
    }
}

// Binding: the number of the parameter, or the name the shader has for it, as _name:
void opengl_material::assign_param( std::string const &Binding, glm::vec4 const &Value ) {

    if (Binding.size() > 1 && Binding[0] != '_')
    {
        if (auto const slot { material_keys::slot_of(Binding, gl::MAX_PARAMS) }; slot.has_value()) {
            params[*slot] = Value;
        }
        else {
            log_error("invalid param binding: " + Binding);
            is_good = false;
        }
        return;
    }
    if (Binding.size() <= 2)
    {
        log_error("unrecognized param binding: " + Binding);
        is_good = false;
        return;
    }
    auto const key { Binding.substr( 1, Binding.size() - 2 ) };
    auto const lookup { shader->param_conf.find( key ) };
    if (lookup == shader->param_conf.end())
    {
        log_error("unknown param binding: " + key);
        is_good = false;
        return;
    }
    auto const &entry { lookup->second };
    for (size_t i = 0; i < entry.size; i++)
        params[entry.location][static_cast<glm::length_t>(entry.offset + i)] = Value[static_cast<glm::length_t>(i)];
}

void opengl_material::default_param( std::string const &Name, gfx::shader_param_entry const &Entry ) {

    if (false == std::isnan(params[Entry.location][static_cast<glm::length_t>(Entry.offset)]))
        return;

    float value = std::numeric_limits<float>::quiet_NaN();
    if (Entry.defaultparam == gfx::shader_param_default::one)
        value = 1.0f;
    else if (Entry.defaultparam == gfx::shader_param_default::zero)
        value = 0.0f;
    else if (Entry.defaultparam == gfx::shader_param_default::required)
        log_error("unspecified required param: " + Name);
    else if (Entry.defaultparam != gfx::shader_param_default::nan)
    {
        params_state.push_back(Entry);
        return;
    }

    for (size_t i = 0; i < Entry.size; i++)
        params[Entry.location][static_cast<glm::length_t>(Entry.offset + i)] = value;
}

void opengl_material::check_texture( std::string const &Name, gfx::shader_texture_entry const &Entry ) {

    // a texture the shader can do without: its unit shows a single texel, in the sets of the variants too
    auto const replaced { ( textures[ Entry.id ] == null_handle ) && ( Entry.fallback != gfx::shader_texture_default::none ) };
    if( texture_handle const fallback { replaced ? default_texture( Entry.fallback ) : null_handle }; fallback != null_handle ) {
        textures[ Entry.id ] = fallback;
        for( auto &variant : texture_variants ) {
            if( variant[ Entry.id ] == null_handle ) { variant[ Entry.id ] = fallback; }
        }
        return;
    }
    texture_handle handle = textures[Entry.id];
    // NOTE: texture validation at this stage relies on forced texture load behaviour during its create() call
    // GE#675: move texture id validation to later stage if/when deferred texture loading is implemented
    if( handle
     && GfxRenderer->Texture(handle).get_id() > 0 ) {
        GfxRenderer->Texture(handle).set_components_hint((GLint)Entry.components);
    }
    else {
        log_error("missing texture: " + Name);
        is_good = false;
    }
}

// basic texture validation for legacy branch
void opengl_material::check_legacy_textures() {

    for( auto texturehandle : textures ) {
        if( texturehandle == null_handle ) {
            break;
        }
        if( GfxRenderer->Texture( texturehandle ).get_id() <= 0 ) {
            is_good = false;
        }
    }
}

void opengl_material::finalize(bool Loadnow)
{
    is_good = true;
    // TBD, GE#675: move material validation to renderer, to eliminate branching?
    auto const legacy { ( Global.GfxRenderer != "default" ) && ( Global.GfxRenderer != "vulkan" ) };

    if (parse_info)
    {
        bind_textures( Loadnow );

        if (!shader)
        {
            assume_shader();
        }

        if( false == legacy ) {

            if( !shader ) {
                is_good = false;
                return;
            }

            for (auto const &[binding, definition] : parse_info->param_mapping)
            {
                assign_param( binding, definition.data );
            }
        }
        parse_info.reset();
    }

    if( legacy ) {
        check_legacy_textures();
        return;
    }

    if( !shader ) {
        is_good = false;
        return;
    }

    for (auto const &[paramname, entry] : shader->param_conf)
    {
        default_param( paramname, entry );
    }
    bareField = ( textures[ 0 ] != null_handle ) && BareField( GfxRenderer->Texture( textures[ 0 ] ).get_name() );
    // the shaders which lay the puddles on a material by its param (FIELD_SOIL) read it where a tint would have its colour. the others
    // have a value of their own there, or don't look at it
    if( auto const weathering { shader->param_conf.find( "weathering" ) };
        bareField && ( weathering != shader->param_conf.end() ) && ( weathering->second.offset == 3 )
     && std::isnan( params[ weathering->second.location ].x ) ) {
        params[ weathering->second.location ].x = FIELD_MARK;
    }

    for (auto const &[texturename, entry] : shader->texture_conf)
    {
        check_texture( texturename, entry );
    }
}

bool opengl_material::update() {

    auto const texturepathbackup { Global.asCurrentTexturePath };
    auto const namebackup { name };
    auto const pathbackup { path };
    cParser materialparser( name + ".mat", cParser::buffer_FILE ); // fairly safe to presume .mat is present for branching materials

    // temporarily set texture path to state recorded in the material
    Global.asCurrentTexturePath = paths.data[ path ];

    // clean material slate, restore relevant members
    *this = opengl_material();
    name = namebackup;
    path = pathbackup;

    auto result { false };

    if( true == deserialize( materialparser, true ) ) {
        try {
            finalize( true );
            result = true;
        }
        catch( gfx::shader_exception const &e ) {
            ErrorLog( "invalid shader: " + std::string( e.what() ) );
        }
    }
    // restore texture path
    Global.asCurrentTexturePath = texturepathbackup;

    return result;
}

std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> const seasons = {
    "winter:", "spring:", "summer:", "autumn:"
};

bool is_season( std::string const &String ) {

    return seasons.contains(String);
}

std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> const weather = {
    "clear:", "cloudy:", "rain:", "snow:" };

bool is_weather( std::string const &String ) {

    return weather.contains(String);
}

namespace {

// the number an attribute of a material is given. one which can't be read is logged and gives nothing, so the attribute stays as it was
std::optional<float> attribute_number( cParser &Input, std::string_view const Key ) {

    auto const text { deserialize_random_set( Input ) };
    auto const number { data_number::to_float( text ) };
    if( false == number.has_value() ) {
        ErrorLog( std::format( R"(bad material: "{}" given for {} in {} isn't a number)", text, Key, data_number::where( Input ) ), logtype::material );
    }
    return number;
}

} // namespace

// imports member data pair from the config file
void opengl_material::deserialize_texture_mapping( cParser &Input, std::string const &Key, int const Priority ) {

    // a texture binding can be provided as a pool of alternatives, "textureN_variants: [ a b c ]".
    // unlike a regular random set, which is resolved once when the material is loaded and thus shared
    // by everything using it, such pool is preserved whole and one entry is picked per model instance
    auto key { Key };
    auto const variantmarker { key.find( "_variants" ) };
    auto const isvariantset { variantmarker != std::string::npos };
    if( true == isvariantset ) {
        // reduce the key to its plain form, "N_variants:" becomes "N:"
        key.erase( variantmarker, std::string( "_variants" ).size() );
    }

    std::vector<std::string> variants;
    std::string value;
    if( false == isvariantset ) {
        value = deserialize_random_set( Input );
        replace_slashes( value );
    }
    else {
        variants = deserialize_set( Input );
        for( auto &variant : variants ) {
            replace_slashes( variant );
        }
        if( true == variants.empty() ) {
            log_error( "empty texture variant pool: " + key );
            return;
        }
        // first entry doubles as the regular, variant-agnostic texture of the material
        value = variants.front();
    }

    auto const [ it, inserted ] { parse_info->tex_mapping.try_emplace( key, value, Priority, variants ) };
    if( ( false == inserted ) && ( Priority > it->second.priority ) ) {
        it->second = parse_info_s::tex_def{ value, Priority, variants };
    }
}

void
opengl_material::deserialize_pairs( cParser &Input, int const Priority, bool const Loadnow ) {

    if( parse_info->open_blocks >= world_source_limits::most_open_blocks ) {
        if( false == std::exchange( parse_info->blocks_told, true ) ) {
            log_error( std::format( "more than {} blocks inside one another", world_source_limits::most_open_blocks ) );
        }
        return;
    }
    ++parse_info->open_blocks;
    auto more { true };
    while( more ) {
        more = deserialize_mapping( Input, Priority, Loadnow );
    }
    --parse_info->open_blocks;
}

// reads what's in a block, its opening bracket included
void
opengl_material::deserialize_block( cParser &Input, int const Priority, bool const Loadnow ) {

    // skip the opening bracket
    static_cast<void>( Input.getToken<std::string>( true, "\n\r\t ;" ) );
    deserialize_pairs( Input, Priority, Loadnow );
}

// unrecognized or ignored token, which can come with attribute block and potential further nesting
void
opengl_material::discard_value( cParser &Input, bool const Loadnow ) {

    if( auto const value { Input.getToken<std::string>( true, "\n\r\t ;" ) }; value != "{" ) { return; }
    // go through the block and discard the content
    deserialize_pairs( Input, -1, Loadnow );
}

void
opengl_material::deserialize_param( cParser &Input, std::string const &Key, int const Priority ) {

    std::string value = Input.getToken<std::string>( true, "\n\r\t;" );
    std::istringstream stream(value);
    glm::vec4 data;
    stream >> data.r;
    stream >> data.g;
    stream >> data.b;
    stream >> data.a;

    auto const [ it, inserted ] { parse_info->param_mapping.try_emplace( Key, parse_info_s::param_def{ data, Priority } ) };
    if( ( false == inserted ) && ( Priority > it->second.priority ) ) {
        it->second = parse_info_s::param_def{ data, Priority };
    }
}

void
opengl_material::deserialize_shader( cParser &Input, int const Priority ) {

    try
    {
        std::string value = deserialize_random_set( Input );
        shader = GfxRenderer->Fetch_Shader(value);
        m_shader_priority = Priority;
    }
    catch (gfx::shader_exception const &e)
    {
        log_error("invalid shader: " + std::string(e.what()));
    }
}

void
opengl_material::deserialize_attribute( cParser &Input, std::string_view const Key, int const Priority, bool const Loadnow ) {

    if (Key.starts_with("texture")) {
        deserialize_texture_mapping( Input, std::string{ Key.substr( 7 ) }, Priority );
    }
    else if (Key.starts_with("param")) {
        deserialize_param( Input, std::string{ Key.substr( 5 ) }, Priority );
    }
    else if (Key == "shader:" &&
            (!shader || Priority > m_shader_priority))
    {
        deserialize_shader( Input, Priority );
    }
    else if (Key == "opacity:" &&
            Priority > m_opacity_priority)
    {
        if( auto const number { attribute_number( Input, Key ) }; number.has_value() ) {
            opacity = number;
            m_opacity_priority = Priority;
        }
    }
    else if (Key == "selfillum:" &&
            Priority > m_selfillum_priority)
    {
        if( auto const number { attribute_number( Input, Key ) }; number.has_value() ) {
            selfillum = number;
            m_selfillum_priority = Priority;
        }
    }
    else if (Key == "glossiness:" &&
            Priority > m_glossiness_priority)
    {
        if( auto const number { attribute_number( Input, Key ) }; number.has_value() ) {
            glossiness = *number;
            m_glossiness_priority = Priority;
        }
    }
    else if (Key == "shadow_rank:")
    {
        if( auto const number { attribute_number( Input, Key ) }; number.has_value() ) {
            shadow_rank = static_cast<int>( *number );
        }
    }
    else if( Key == "size:" ) {
        Input.getTokens( 2 );
        Input
            >> size.x
            >> size.y;
    }
    else {
        discard_value( Input, Loadnow );
    }
}

bool
opengl_material::deserialize_mapping( cParser &Input, int const Priority, bool const Loadnow ) {

    // NOTE: comma can be part of legacy file names, so we don't treat it as a separator here
    auto const key { Input.getToken<std::string>( true, "\n\r\t  ;[]" ) };
    // key can be an actual key or block end
    if( true == key.empty() || key == "}" ) { return false; }

    if( Priority == -1 ) {
        // discard mode; ignores all retrieved tokens
        // ignored tokens can come with their own blocks, ignore these recursively
        discard_value( Input, Loadnow );
        return true;
    }

    // regular attribute processing mode

    // mark potential material change
    update_on_weather_change |= is_weather( key );
    update_on_season_change  |= is_season( key );

    // without the winter textures (seasons.wintertextures no) the snow lies as the weather has it, not as a texture of the
    // snowfall: a snow: block is skipped like any other which doesn't apply
    // nor in the summer of the editor
    if( auto const weatherapplies { ( key == Global.Weather ) && ( ( Global.WinterTextures && false == Global.EditorSummerShown() ) || ( key != "snow:" ) ) }; weatherapplies ) {
        // weather textures override generic (pri 0) and seasonal (pri 1) textures
        // seasonal weather textures (pri 1+2=3) override generic weather (pri 2) textures
        deserialize_block( Input, Priority + 2, Loadnow );
    }
    else if( key == Global.SeasonShown() ) {
        // seasonal textures override generic textures
        deserialize_block( Input, Priority + 1, Loadnow );
    }
    else {
        deserialize_attribute( Input, key, Priority, Loadnow );
    }

    return true; // return value marks a key: value pair was extracted, nothing about whether it's recognized
}

float opengl_material::get_or_guess_opacity() const {

    if( opacity.has_value() ) {
        return opacity.value();
    }
    if (textures[0] != null_handle)
    {
        auto const &tex = GfxRenderer->Texture(textures[0]);
        if (tex.get_has_alpha())
            return 0.0f;
        else
            return 0.5f;
    }

    return 0.5f;
}

bool
opengl_material::is_translucent() const {

    return textures[0] != null_handle ? GfxRenderer->Texture(textures[0]).get_has_alpha() : false;
}

// create material object from data stored in specified file.
// NOTE: the deferred load parameter is passed to textures defined by material, the material itself is always loaded immediately
material_handle
material_manager::create( std::string const &Filename, bool const Loadnow ) {

    auto filename { Filename };

    if( contains( filename, '|' ) ) {
        filename.erase( filename.find( '|' ) ); // po | może być nazwa kolejnej tekstury
    }

    // discern references to textures generated by a script
    // TBD: support file: for file resources?
    auto const isgenerated { filename.find( "make:" ) == 0 || filename.find( "internal_src:" ) == 0 };

    // of a texture named in place of a material (name:traits). the material wrapped around it is found again by its name and these
    std::string traits;

    // process supplied resource name
    if( isgenerated ) {
        // generated resource
        // scheme:(user@)path?query

        // remove scheme indicator
        filename.erase( 0, filename.find(':') + 1 );
        // TBD, GE#675: allow shader specification as part of the query?
        erase_leading_slashes( filename );
    }
    else {
        // regular file resource
        // (filepath/)filename.extension(:traits)

        traits = resource_index::traits( filename );
        erase_extension( filename );
        replace_slashes( filename );
        erase_leading_slashes( filename );
    }

    // the name with no traits in it, where the extension didn't take them along
    auto const name { false == traits.empty() && filename.ends_with( ':' + traits ) ? filename.substr( 0, filename.size() - traits.size() - 1 ) : filename };

    if(auto const databanklookup { find_in_databank( name, traits ) }; databanklookup != null_handle ) {
        return databanklookup;
    }

    opengl_material material;
    material_handle materialhandle { null_handle };

    if( auto const [ locatedname, locatedtype ] {
            isgenerated ?
                std::make_pair( filename, "make:" ) :
                find_on_disk( filename ) };
        false == isgenerated
     && false == locatedname.empty() ) {
        // try to parse located file resource
        cParser materialparser(
            locatedname + locatedtype,
            cParser::buffer_FILE );
        if( true == material.deserialize( materialparser, Loadnow ) ) {
            material.name = locatedname;
        }
    }
    else {
        // if there's no .mat file, this can be either autogenerated texture,
        // or legacy method of referring just to diffuse texture directly.
        // wrap basic material around it in either case
        auto const texturehandle { GfxRenderer->Fetch_Texture( Filename, Loadnow ) };
		if( texturehandle != null_handle ) {
			// use texture path and name to tell the newly created materials apart
			material.name = GfxRenderer->Texture( texturehandle ).get_name();
            // HACK: create parse info for material finalize() method
            // the leaves of a tree of TreeGenX let the sun through (treegenx.translucency); told by the path the texture was
            // found at, as a model names it relative to its own folder
            auto const leaves { Global.treegenx_translucency && trees::translucent_leaves( material.name ) };
            cParser materialparser(
                "texture1: \"" + Filename + "\"" + ( leaves ? " shader: leaves" : "" ),
                cParser::buffer_TEXT );
            material.deserialize( materialparser, Loadnow );
        }
    }

	if( false == material.name.empty() ) {
		// if we have material name and shader it means resource was processed successfully.
		//
		// IMPORTANT: capture the handle ONLY after emplace_back succeeds. The
		// previous version pre-assigned `materialhandle = m_materials.size()`
		// and then ran `finalize(Loadnow)` (which can throw shader_exception
		// when a shader fails to compile) and `emplace_back` together inside
		// the try. If finalize() threw, emplace_back never ran, but the
		// handle was already set to size() -- pointing one past the actual
		// last element. Subsequent `m_materials[handle]` lookups would then
		// read garbage past end-of-vector, producing the classic 0x30-offset
		// access violation seen in TSubModel::BinInit (vtable read on a
		// bogus IMaterial pointer). Now we leave materialhandle as
		// null_handle if anything throws, and the caller treats it as a
		// failed-to-load material.
        try {
			material.finalize(Loadnow);
			materialhandle = static_cast<material_handle>( m_materials.size() );
			m_materials.emplace_back( std::move(material) );
			m_materialmappings.add( m_materials.back().name, traits, materialhandle );
		} catch (gfx::shader_exception const &e) {
			ErrorLog("invalid shader: " + std::string(e.what()));
			// record the failure so subsequent Fetch_Material(filename) calls
			// short-circuit without re-running the failing compile.
			m_materialmappings.add( material.name, traits, null_handle );
		}
    }
    else {
        // otherwise record our failure to process the resource, to speed up subsequent attempts
        m_materialmappings.add( name, traits, materialhandle );
    }

    return materialhandle;
};

material_handle
material_manager::create_from_text( std::string_view const Name, std::string const &Definition ) {

    opengl_material material;
    if(cParser materialparser( Definition, cParser::buffer_TEXT ); false == material.deserialize( materialparser, true ) ) {
        return null_handle;
    }
    material.name = Name;
    try {
        material.finalize( true );
    }
    catch( gfx::shader_exception const &e ) {
        ErrorLog( "invalid shader: " + std::string( e.what() ) );
        return null_handle;
    }
    auto const materialhandle { static_cast<material_handle>( m_materials.size() ) };
    m_materials.emplace_back( std::move( material ) );
    // not listed under its name: the name isn't a file which could be asked for
    return materialhandle;
}

namespace {

opengl_material
variant_of( opengl_material const &Source, std::string const &Suffix ) {

    opengl_material variant;
    variant.textures = Source.textures;
    variant.texture_variants = Source.texture_variants;
    variant.params = Source.params;
    variant.params_state = Source.params_state;
    variant.shader = Source.shader;
    variant.opacity = Source.opacity;
    variant.selfillum = Source.selfillum;
    variant.shadow_rank = Source.shadow_rank;
    variant.glossiness = Source.glossiness;
    variant.name = Source.name + Suffix;
    variant.size = Source.size;
    variant.is_good = Source.is_good;
    variant.path = Source.path;
    return variant;
}

// the params of a shader, as the shader keeps them
using param_confs = gfx::shader_param_conf;

// whether another param of the shader lies on a component of the named one, which a value set for that one would change too
bool
shares_slot( param_confs const &Conf, std::string const &Name ) {

    auto const own { Conf.find( Name ) };
    if( own == Conf.end() ) {
        return false;
    }
    return std::ranges::any_of(
        Conf,
        [ &Name, &own ]( auto const &Entry ) {
            return Entry.first != Name
                && Entry.second.location == own->second.location
                && Entry.second.offset < own->second.offset + own->second.size
                && own->second.offset < Entry.second.offset + Entry.second.size; } );
}

// the highlights of a copy of a material damped and its weathering on
void
make_matte( opengl_material &Variant ) {

    Variant.glossiness = 0.1f;
    if( !Variant.shader ) {
        return;
    }
    for( auto const &[ key, value ] : std::vector<std::pair<std::string, glm::vec4>>{ { "weathering", glm::vec4{ 1.f } } } ) {
        auto const entry { Variant.shader->param_conf.find( key ) };
        if( entry == Variant.shader->param_conf.end()
         || shares_slot( Variant.shader->param_conf, key ) ) {
            continue;
        }
        auto &slot { Variant.params[ entry->second.location ] };
        auto const offset { static_cast<glm::length_t>( entry->second.offset ) };
        auto const size { static_cast<glm::length_t>( entry->second.size ) };
        for( glm::length_t i = 0; i < size; ++i ) {
            slot[ offset + i ] = value[ i ];
        }
        std::erase_if(
            Variant.params_state,
            [ &entry ]( gfx::shader_param_entry const &State ) {
                return State.location == entry->second.location && State.offset == entry->second.offset; } );
    }
}

// the colour in the rgb of the slot of the weathering of a copy of a material, which tells the shader to tint by its sign. returns:
// whether the shader can tint it, the weathering and the tint alone in that slot
bool
make_tinted( opengl_material &Variant, glm::vec3 const &Colour ) {

    if( !Variant.shader ) {
        return false;
    }
    auto const &conf { Variant.shader->param_conf };
    auto const weathering { conf.find( "weathering" ) };
    if( weathering == conf.end()
     || weathering->second.offset != 3 ) {
        return false;
    }
    // the shaders that declare the tint keep it in the rgb of the slot; those that don't, take it from there all the same
    if(auto const tint { conf.find( "tint" ) }; tint != conf.end()
     && ( tint->second.location != weathering->second.location
       || tint->second.offset != 0 ) ) {
        return false;
    }
    if( std::ranges::any_of(
            conf,
            [ &weathering ]( auto const &Entry ) {
                return Entry.first != weathering->first && Entry.first != "tint" && Entry.second.location == weathering->second.location; } ) ) {
        return false;
    }
    auto const location { weathering->second.location };
    Variant.params[ location ] = glm::vec4{ Colour, -1.f };
    std::erase_if(
        Variant.params_state,
        [ location ]( gfx::shader_param_entry const &State ) {
            return State.location == location; } );
    return true;
}

} // namespace

material_handle
material_manager::create_matte( material_handle const Material ) {

    if( Material == null_handle || Material >= m_materials.size() ) {
        return Material;
    }
    if( auto const lookup { m_mattes.find( Material ) }; lookup != m_mattes.end() ) {
        return lookup->second;
    }
    auto matte { variant_of( m_materials[ Material ], ":matte" ) };
    make_matte( matte );
    auto const mattehandle { static_cast<material_handle>( m_materials.size() ) };
    m_materials.emplace_back( std::move( matte ) );
    m_mattes.emplace( Material, mattehandle );
    return mattehandle;
}

material_handle
material_manager::create_tinted( material_handle const Material, glm::vec3 const &Colour ) {

    if( Material == null_handle || Material >= m_materials.size() || !m_materials[ Material ].shader ) {
        return Material;
    }
    auto const key { std::make_tuple( Material, Colour.r, Colour.g, Colour.b ) };
    if( auto const lookup { m_tints.find( key ) }; lookup != m_tints.end() ) {
        return lookup->second;
    }
    auto tinted { variant_of( m_materials[ Material ], ":tinted" ) };
    if( false == make_tinted( tinted, Colour ) ) {
        return Material;
    }
    auto const tintedhandle { static_cast<material_handle>( m_materials.size() ) };
    m_materials.emplace_back( std::move( tinted ) );
    m_tints.emplace( key, tintedhandle );
    return tintedhandle;
}

void
material_manager::update_variants( bool const Weather ) {

    // the copies don't update themselves, their names aren't files to read again
    auto const changed = [&]( material_handle const Source ) {
        auto const &source { m_materials[ Source ] };
        return Weather ? source.update_on_weather_change : source.update_on_season_change; };
    for( auto const &[ source, matte ] : m_mattes ) {
        if( changed( source ) ) {
            auto variant { variant_of( m_materials[ source ], ":matte" ) };
            make_matte( variant );
            m_materials[ matte ] = std::move( variant );
        }
    }
    for( auto const &[ key, tinted ] : m_tints ) {
        auto const source { std::get<0>( key ) };
        if( changed( source ) ) {
            auto variant { variant_of( m_materials[ source ], ":tinted" ) };
            make_tinted( variant, glm::vec3 { std::get<1>( key ), std::get<2>( key ), std::get<3>( key ) } );
            m_materials[ tinted ] = std::move( variant );
        }
    }
}

namespace {

// the shaders a material is lit by which the blending shaders can light the same way, by the names they're fetched by, in the
// order of the lighting they stand for (1 normalmap, 2 sunless, 3 shadowless)
constexpr std::array blend_normal_shaders { "normalmap", "sunlessnormalmap", "shadowlessnormalmap" };
constexpr std::array blend_specgloss_shaders { "normalmap_specgloss", "sunlessnormalmap_specgloss", "shadowlessnormalmap_specgloss" };
int constexpr blend_specgloss { 4 }; // added to the lighting for a material with a specgloss map
int constexpr blend_parallax { 8 }; // added to the lighting (1, normalmap) of a parallax material
int constexpr blend_pbr { 16 }; // the lighting of a pbr_parallax material

std::string
blend_shader( int const Lighting ) {

    std::string name { "trackblend" };
    if( Lighting == blend_pbr ) { return name + "_pbr_parallax"; }
    if( Lighting & blend_specgloss ) { name += "_specgloss"; }
    else if( Lighting & blend_parallax ) { name += "_parallax"; }
    else if( Lighting > 0 ) { name += "_normalmap"; }
    return name;
}

// whether the shader of the material takes the texture of the given name, and the material has it
bool
has_texture( opengl_material const &Material, char const *Name ) {

    auto const &conf { Material.shader->texture_conf };
    auto const found { conf.find( Name ) };
    return found != conf.end() && Material.textures[ found->second.id ] != null_handle;
}

// the lighting of the material if its shader is one of those given, with Extra added; -1 otherwise
int
lit_as( opengl_material const &Material, std::array<char const *, 3> const &Shaders, int const Extra ) {

    auto lighting { -1 };
    for( int index = 0; index < 3; ++index ) {
        if( Material.shader == GfxRenderer->Fetch_Shader( Shaders[ index ] ) ) {
            lighting = index + 1 + Extra;
        }
    }
    return lighting;
}

// the lighting the blending shaders have for the shader of the material and its textures; -1 for none
int
lighting_of( opengl_material const &Material ) {

    auto const &conf { Material.shader->texture_conf };
    if( conf.size() == 1 ) {
        return 0;
    }
    if( conf.size() == 2 && has_texture( Material, "normalmap" ) ) {
        auto const lighting { lit_as( Material, blend_normal_shaders, 0 ) };
        return Material.shader == GfxRenderer->Fetch_Shader( "parallax" ) ? 1 + blend_parallax : lighting;
    }
    if( conf.size() == 3 && has_texture( Material, "normalmap" ) && has_texture( Material, "specgloss" ) ) {
        return lit_as( Material, blend_specgloss_shaders, blend_specgloss );
    }
    if( conf.size() == 5 && has_texture( Material, "normalmap" ) && has_texture( Material, "orm" ) && has_texture( Material, "heightmap" ) && has_texture( Material, "emissive" )
     && Material.shader == GfxRenderer->Fetch_Shader( "pbr_parallax" )
     // no room for the light it emits
     && Material.textures[ conf.find( "emissive" )->second.id ] == default_texture( gfx::shader_texture_default::black ) ) {
        return blend_pbr;
    }
    return -1;
}

// the lighting the material can be blended with; -1 when it can't be
int
blended_lighting( opengl_material const &Material ) {

    try {
        auto const lighting { lighting_of( Material ) };
        if( lighting < 0 ) { return -1; }
        // the parameters of the material go to the blending one as they are, so they have to be in the same places in both
        auto const blend { GfxRenderer->Fetch_Shader( blend_shader( lighting ) ) };
        auto const fits { std::ranges::all_of(
            Material.shader->param_conf,
            [&blend]( auto const &Entry ) {
                auto const found { blend->param_conf.find( Entry.first ) };
                return found != blend->param_conf.end()
                    && found->second.location == Entry.second.location
                    && found->second.offset == Entry.second.offset
                    && found->second.size == Entry.second.size; } ) };
        return fits ? lighting : -1;
    }
    catch( gfx::shader_exception const &e ) {
        ErrorLog( "invalid shader: " + std::string( e.what() ) );
    }
    return -1;
}

// logs which of the conditions of the blending the material fails
void
log_unblended( opengl_material const &Material ) {

    std::string textures;
    if( Material.shader ) {
        for( auto const &[ texturename, entry ] : Material.shader->texture_conf ) {
            textures += ( textures.empty() ? "" : ", " ) + texturename;
        }
    }
    WriteLog(
        "track blend: material \"" + Material.name + "\" isn't blended:"
        + ( Material.is_good ? "" : " not good;" )
        + ( Material.shader ? " shader \"" + GfxRenderer->Shader_Name( Material.shader ) + "\" with the textures " + textures + ";" : " no shader;" )
        + ( Material.texture_variants.empty() ? "" : " texture variants;" )
        + ( Material.params[ 2 ].w < 0.f ? " tinted;" : "" ) );
}

} // namespace

int
material_manager::blend_lighting( material_handle const Material ) {

    if( Material == null_handle || Material >= m_materials.size() ) {
        return -1;
    }
    if( auto const lookup { m_blendables.find( Material ) }; lookup != m_blendables.end() ) {
        return lookup->second;
    }
    auto result { -1 };
    auto const &material { m_materials[ Material ] };
    if( material.is_good
     && material.shader
     && material.texture_variants.empty()
     // a tint takes the parameters the blending shader keeps its lighting in
     && false == ( material.params[ 2 ].w < 0.f )
     && has_texture( material, "diffuse" ) ) {
        result = blended_lighting( material );
    }
    if( result < 0 ) {
        // once for each material a track would blend
        log_unblended( material );
    }
    m_blendables.emplace( Material, result );
    return result;
}

bool
material_manager::blendable( material_handle const Material ) {

    return blend_lighting( Material ) >= 0;
}

texture_handle
material_manager::blend_texture( material_handle const Material, char const *Name ) {

    if( false == blendable( Material ) ) {
        return null_handle;
    }
    auto const &material { m_materials[ Material ] };
    auto const found { material.shader->texture_conf.find( Name ) };
    return ( found != material.shader->texture_conf.end() ? material.textures[ found->second.id ] : null_handle );
}

// there's room for the four textures of the track and those of one more material. where the track is joined to one other material
// of the kind, whichever ends it's at, all of its textures are blended in; otherwise the colours of up to three alone, over the
// relief of the track
void
material_manager::fill_pbr_blend( opengl_material &Blend, material_handle const Material, std::array<material_handle, 3> const &Others ) {

    auto joined { null_handle };
    auto single { true };
    for( auto const other : Others ) {
        if( other == null_handle ) { continue; }
        single = single && ( joined == null_handle || joined == other );
        joined = other;
    }
    single = single && blend_lighting( joined ) == blend_pbr;
    Blend.shader = GfxRenderer->Fetch_Shader( blend_shader( blend_pbr ) + ( single ? "" : "_colour" ) );
    // the slots of the textures in mat_trackblend_pbr_parallax*.frag
    std::array<char const *, 4> const names { "diffuse", "normalmap", "orm", "heightmap" };
    for( std::size_t index = 0; index < names.size(); ++index ) {
        Blend.textures[ index ] = blend_texture( Material, names[ index ] );
        if( single ) {
            Blend.textures[ names.size() + index ] = blend_texture( joined, names[ index ] );
        }
        else if( index < Others.size() ) {
            // the slots of the ends nothing is blended at take the own colour
            auto const colour { blend_texture( Others[ index ], "diffuse" ) };
            Blend.textures[ names.size() + index ] = ( colour != null_handle ? colour : Blend.textures[ 0 ] );
        }
    }
    // the roughness and the height scale of the other one, in the places the shader has no use for otherwise
    auto const &source { m_materials[ single ? joined : Material ] };
    Blend.params[ 1 ].w = source.params[ 2 ].x;
    Blend.params[ 2 ].z = source.params[ 2 ].y;
}

bool
material_manager::build_blend( blend_key const &Key, opengl_material &Blend ) {

    auto const material { std::get<0>( Key ) };
    std::array<material_handle, 3> const others { std::get<1>( Key ), std::get<2>( Key ), std::get<3>( Key ) };
    auto const lighting { blend_lighting( material ) };
    if( lighting < 0 ) {
        return false;
    }
    // the slots of the textures in the blending shaders (mat_trackblend*.frag), parallax as normalmap: with a specgloss map there's room for the textures
    // of two ends alone, p1 and p2, which is all the rails of a plain track have
    auto const normals { lighting > 0 };
    auto const specgloss { ( lighting & blend_specgloss ) != 0 };
    constexpr std::array diffuseslots { 0, 1, 2, 3 };
    std::array const normalslots { ( specgloss ? 3 : 4 ), ( specgloss ? 4 : 5 ), ( specgloss ? 5 : 6 ), 7 };
    auto const ends { specgloss ? 2 : 3 };
    try {
        Blend = variant_of( m_materials[ material ], ":blend" );
        Blend.texture_variants.clear();
        Blend.textures.fill( null_handle );
        if( lighting == blend_pbr ) {
            fill_pbr_blend( Blend, material, others );
            Blend.params_state.clear();
            Blend.finalize( true );
            return Blend.is_good;
        }
        Blend.shader = GfxRenderer->Fetch_Shader( blend_shader( lighting ) );
        auto const owndiffuse { blend_texture( material, "diffuse" ) };
        auto const ownnormal { blend_texture( material, "normalmap" ) };
        Blend.textures[ diffuseslots[ 0 ] ] = owndiffuse;
        if( normals ) {
            Blend.textures[ normalslots[ 0 ] ] = ownnormal;
        }
        if( specgloss ) {
            Blend.textures[ 6 ] = blend_texture( material, "specgloss" );
        }
        for( int end = 0; end < ends; ++end ) {
            // the slots of the ends nothing is blended at take the own textures, the shader samples them only with a weight; a
            // material without a normal map blended into one with it takes its normal map
            auto const diffuse { blend_texture( others[ end ], "diffuse" ) };
            Blend.textures[ diffuseslots[ 1 + end ] ] = ( diffuse != null_handle ? diffuse : owndiffuse );
            if( normals ) {
                // the normal map of a pbr material holds neither reflections nor heights
                auto const normal { blend_lighting( others[ end ] ) != blend_pbr ? blend_texture( others[ end ], "normalmap" ) : null_handle };
                Blend.textures[ normalslots[ 1 + end ] ] = ( normal != null_handle ? normal : ownnormal );
            }
        }
        // lit as the shader of the material: 0 mat_default, 1 normalmap, 2 sunless, 3 shadowless
        Blend.params[ 2 ].x = static_cast<float>( lighting & 3 );
        // the parameters taken from the bindings again, by the shader
        Blend.params_state.clear();
        Blend.finalize( true );
        return Blend.is_good;
    }
    catch( gfx::shader_exception const &e ) {
        ErrorLog( "invalid shader: " + std::string( e.what() ) );
    }
    return false;
}

material_handle
material_manager::create_blend( material_handle const Material, std::array<material_handle, 3> const &Others ) {

    if( false == blendable( Material ) ) {
        return Material;
    }
    blend_key const key { Material, Others[ 0 ], Others[ 1 ], Others[ 2 ] };
    if( auto const lookup { m_blends.find( key ) }; lookup != m_blends.end() ) {
        return lookup->second;
    }
    auto result { Material };
    if(opengl_material blend; build_blend( key, blend ) ) {
        result = static_cast<material_handle>( m_materials.size() );
        m_materials.emplace_back( std::move( blend ) );
        m_blendsources.emplace_back( result, key );
    }
    m_blends.emplace( key, result );
    return result;
}

void
material_manager::rebuild_blends() {

    if( m_blendsources.empty() ) {
        return;
    }
    // the materials blended took the textures of another season or weather, the blending ones take them anew in their places
    m_blendables.clear();
    for( auto const &[ handle, key ] : m_blendsources ) {
        opengl_material blend;
        if( build_blend( key, blend ) ) {
            m_materials[ handle ] = std::move( blend );
        }
        else {
            // can't be blended any more: drawn as the material of the track itself, the weights of its vertices unused
            m_materials[ handle ] = variant_of( m_materials[ std::get<0>( key ) ], ":blend" );
        }
    }
}

void
material_manager::on_weather_change() {

    for( auto &material : m_materials ) {
        if( material.update_on_weather_change ) { material.update(); }
    }
    update_variants( true );
    rebuild_blends();
}

void
material_manager::on_season_change() {

    for( auto &material : m_materials ) {
        if( material.update_on_season_change ) { material.update(); }
    }
    update_variants( false );
    rebuild_blends();
}

// checks whether specified material is in the material bank. returns handle to the material, or a null handle
material_handle
material_manager::find_in_databank( std::string const &Materialname, std::string_view const Traits ) const {

    std::vector<std::string> filenames {
        Global.asCurrentTexturePath + Materialname,
        Materialname,
        paths::textures + Materialname };
    // of a model opened by itself (eu07 -model), its own data first
    auto const own { model_view::OwnPaths( Materialname ) };
    filenames.insert( filenames.begin(), own.begin(), own.end() );

    for( auto const &filename : filenames ) {
        if( auto const lookup { m_materialmappings.find( filename, Traits ) }; lookup.has_value() ) {
            return static_cast<material_handle>( *lookup );
        }
    }
    // all lookups failed
    return null_handle;
}

// checks whether specified file exists.
// NOTE: technically could be static, but we might want to switch from global texture path to instance-specific at some point
std::pair<std::string, std::string>
material_manager::find_on_disk( std::string const &Materialname ) {

    // of a model opened by itself (eu07 -model), the folders of the user first
    if( auto own { model_view::OwnFile( ToLower( Materialname ), { ".mat" } ) }; false == own.first.empty() ) {
        return own;
    }

    auto const materialname { ToLower( Materialname ) };
    // the name comes from the data: a path leading out of the folder of the simulator isn't looked for
    return DataFileExists({Global.asCurrentTexturePath + materialname, materialname, paths::textures + materialname}, {".mat"});
}

//---------------------------------------------------------------------------
