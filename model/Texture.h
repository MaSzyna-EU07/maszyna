/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <istream>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>
#include "utilities/winheaders.h"
#include "utilities/memorystats.h"
#include <string>
#include <string_view>
#include <functional>
#include "model/ResourceManager.h"
#include "model/resourceindex.h"
#include "gl/ubo.h"
#include "interfaces/ITexture.h"
#include "rendering/common/texturelevels.h"

// BC7, core since GL 4.2 (ARB_texture_compression_bptc), the bundled glad is generated for 3.3. data_format of BC7 dds files,
// which the vulkan renderer maps too
#ifndef GL_COMPRESSED_RGBA_BPTC_UNORM
#define GL_COMPRESSED_RGBA_BPTC_UNORM 0x8E8C
#endif
#ifndef GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM
#define GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM 0x8E8D
#endif
// BC6H, of the same extension: data_format of BC6H ktx2 files
#ifndef GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT
#define GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT 0x8E8E
#endif
#ifndef GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT
#define GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT 0x8E8F
#endif

struct texture_request; // texture data read by a worker thread

// a texture as its file gives it, whichever api draws it: read and decoded (dds, ktx2, tga, png, bmp, jpg, tex), with the
// mipmaps the file has, kept within maxtexturesize; the data of a dds or ktx2 file is read (and the
// levels of a ktx2 file packed with zstd unpacked) by worker threads. the
// data is laid out as opengl takes it (the bottom row first) and its formats are the values of opengl (GL_RGBA,
// GL_COMPRESSED_RGBA_S3TC_DXT1_EXT ...), which the renderers take as they are. a renderer makes its own object of the texture
// from the data (create())
struct texture_source : public ITexture {
    static DDSURFACEDESC2 deserialize_ddsd(std::istream&);
    static DDCOLORKEY deserialize_ddck(std::istream&);
    static DDPIXELFORMAT deserialize_ddpf(std::istream&);
    static DDSCAPS2 deserialize_ddscaps(std::istream&);

// constructors
    texture_source() = default;
// methods
    void
        load();
    void
        make_stub() override;
    void
        set_components_hint( GLint hint ) override;
    int
        get_width() const override {
            return data_width; }
    int
        get_height() const override {
            return data_height; }
    bool
        is_stub() const override {
            return is_texstub; }
    bool
        get_has_alpha() const override {
            return has_alpha; }
    bool
        get_is_ready() const override {
            return is_ready; }
    std::string_view
        get_traits() const override {
            return traits; }
    std::string_view
        get_name() const override {
            return name; }
	    std::string_view
	    get_type() const override {
		return type; }

    void make_from_memory(size_t width, size_t height, const uint8_t *data) override;

    // whether the texture has its object made by the renderer (it may be the failed one, with the id 0)
    virtual bool
        resident() const = 0;
    // the object of the renderer goes, with the bank of the textures
    virtual void
        destroy() = 0;
    // the object of the renderer let go of with no copy of its data kept, the texture read from its file again when it's used
    // (texture_bank::unload())
    virtual void
        unload_object() {
            release(); }
    std::shared_ptr<void>
        keep() override {
            auto held { keeper.lock() };
            if( held == nullptr ) {
                held = std::make_shared<char>();
                keeper = held;
            }
            // the generated ones have no file to be read from again
            drawninto = ( ( type != "make:" ) && ( type != "internalsrc:" ) );
            return held; }
    // not to be released as unused: static, or kept by someone (keep())
    bool
        kept() const {
            return ( is_static || ( false == keeper.expired() ) ); }
    // whether a release lets go of an object which can be made again from the file of the texture
    bool
        releasable() const {
            return ( ( true == resident() )
                  && ( get_id() != 0 ) // failed to load
                  && ( false == kept() )
                  && ( false == is_rendertarget )
                  && ( type != "make:" )
                  && ( type != "internalsrc:" ) ); }
    // whether the data is to be read from the file again after the release now made, instead of kept: the texture is streamed, or was
    // drawn into, and the size and the format it has now aren't those of the data read from the file
    bool
        read_again();
    // another thread of the renderer works on the texture (makes its object from the data, which it reads too): what it holds isn't for
    // the other threads to read until it's done
    virtual bool
        busy() const {
            return false; }
    // the renderer takes the texels of a tga file compressed (bc1, bc3) with their mipmaps, made by the worker thread which reads
    // them
    virtual bool
        CompressesTga() const {
            return false; }

    // a tga file without a dds one beside it gets one, made in the background and used as soon as it's there (compresstex)
    virtual bool
        WritesDds() const {
            return false; }
    // the texture takes the dds file made of its tga one, the object it has drawn until the one of the dds file is there. called
    // again until it's true: nothing more to do
    virtual bool
        TakeDds() {
            return true; }
    // TakeDds() of a texture with no object of its own yet, or the description of the one which comes in its place
    void describe_dds();
    // the largest Levels of the texture are left out from now on (texture_bank::fit_levels()): one made already stays drawn until the
    // one of other levels is there. returns: false when it can't be begun now
    virtual bool
        ChangeLevels( int const /*Levels*/ ) {
            return false; }
    // the width of the texture as it's made, 0 when the renderer can't change its levels
    virtual int
        made_width() const {
            return 0; }
    // is the texture as it's made without some of the largest levels, or is one with more of them on its way
    bool
        lacks_levels() const {
            return ( made_width() > 0 ) && ( made_width() < full_width ); }
    // the file described anew, and read for the object which comes in the place of the one it has
    void describe_again();

// members
    bool has_alpha{ false }; // indicates the texture has alpha channel
    bool is_ready{ false }; // indicates the texture was processed and is ready for use
    std::string traits; // requested texture attributes: wrapping modes etc
    std::string name; // name of the texture source file
    std::string type; // type of the texture source file
    std::size_t size{ 0 }; // size of the texture data, in kb
    GLint components_hint = 0; // components that material wants
    // the size downsize() and load_TGA() keep to; 0 for maxtexturesize as it is when they run. A worker thread decoding a
    // texture gets the limit of the main thread when it asked, as the cab changes it for the length of its own load
    int maxsize { 0 };
    int max_size() const;
    int leftout { 0 }; // the largest levels of the file, of those within maxtexturesize, which aren't read (ChangeLevels())
    // the size of the texture with none of them left out, 0 until the file was described and for one which is always made whole
    int full_width { 0 };
    int full_height { 0 };

// methods
    void make_request();
    // reads the file by the loader of its type. returns: false for a type no loader reads
    bool load_file();
    void warn_of_size() const;
    void load_DDS();
    void load_KTX2();
    void load_TEX();
    void load_STBI();
    void describe_TGA();
    void load_TGA( std::string const &Path );
    void downsize( GLuint const Format );
    void flip_vertical();

    // takes over the data read by a worker thread, waiting for it if needed. Compress: a tga file may be compressed (CompressesTga())
    // when no worker read it yet, which takes longer than reading it: not for the thread of the renderer
    void complete_data( bool const Compress = false );
    // asks for the dds file of a tga one just read (WritesDds())
    void convert_to_dds( texture_request const &Read ) const;
    // has a worker thread read the data of the texture, if it's waiting for that. Origin: the camera,
    // for data read ahead of it
    void prefetch( glm::dvec3 const *Origin = nullptr );
    // a worker thread hasn't read the data asked for yet
    bool being_read() const;
    // the data is read from the file when it's needed and not kept after the upload
    bool streamed() const;

// members
    std::shared_ptr<texture_request> request; // data being read by a worker thread
    bool reload_on_use = false; // the data was dropped along with the gl texture of a far texture, it's read again when the texture is needed
    bool is_static = false; // is excluded from garbage collection
    std::weak_ptr<void> keeper; // held by those who keep the texture made (keep())
    bool drawninto = false; // was kept for an image drawn into it since it was read from its file
    bool is_rendertarget = false; // is used as postfx rendertarget, without loaded data
    bool is_texstub = false; // for make_from_memory internal_src: functionality
    // only what the file says of the texture is read (its size, format and alpha), not its data: the null renderer makes no texture.
    // done for the dds and ktx2 files, whose headers say it; the other files are read whole
    bool describedOnly = false;
    std::vector<unsigned char> data; // texture data (stored GL-style, bottom-left origin)
    // whether every texel of the data passes the alpha test of the shadow maps (gfx::texels_pass_alpha_test()), when the worker
    // thread which read it checked that; unknown otherwise
    std::optional<bool> data_alphakept;
    resource_state data_state{ resource_state::none }; // current state of texture data
    unsigned int data_width{ 0 };
    unsigned int data_height{ 0 };
    unsigned int data_mapcount{ 0 };
    GLint data_format{ 0 };
    GLint data_components{ 0 };
    GLint data_type = GL_UNSIGNED_BYTE;
    // the compressed formats the files give, with the bytes of their blocks of 4x4 texels
    static std::unordered_map<GLint, int> precompressed_formats;

protected:
    // the data of the texture couldn't be read (load(), complete_data())
    virtual void
        on_failed() { /* nothing to do by default */ }
};

// an image uploaded by another thread into a texture of its own, waiting for the drawing thread to put it in place
struct texture_thread_upload {
    GLuint id { 0 };
    GLsync fence { nullptr }; // set after the upload in the uploading context; none where the driver has no sync objects
    size_t width { 0 };
    size_t height { 0 };
};

// the textures a script screen no longer shows, or never did, for its next images. with a new texture for each image, deleted by
// another context than the one which made it, a crash dump (Intel 27.20.100.9079) held 618 blocks of the size of a timetable
// screen, 4 GB in all
class texture_thread_spares {
public:
    void Add( texture_thread_upload const &Texture ) { m_textures.push_back( Texture ); }
    // the oldest texture, once a newer one was put away after it: a window drawing in a context of its own may show the last one
    // put away for a frame yet
    std::optional<texture_thread_upload> Take() {
        if( m_textures.size() < 2 ) {
            return std::nullopt;
        }
        auto const oldest { m_textures.front() };
        m_textures.erase( m_textures.begin() );
        return oldest;
    }
    // all of them, for the caller to delete
    std::vector<texture_thread_upload> TakeAll() { return std::exchange( m_textures, {} ); }

private:
    std::vector<texture_thread_upload> m_textures; // the oldest first
};

// a texture of the opengl renderer
struct opengl_texture : public texture_source {
// constructors
    opengl_texture() = default;
// methods
    bool
        bind( size_t unit );
    static void
        unbind( size_t unit );
    bool
        create( bool const Static = false ) override;
    bool
        WritesDds() const override {
            return true; }
    bool
        TakeDds() override;
    // releases resources allocated on the opengl end, storing local copy if requested
    void
        release() override;
    void
        alloc_rendertarget( GLint format, GLint components, int width, int height, int layers = 1, int samples = 1, GLint wrap = GL_CLAMP_TO_EDGE );
    static void
        reset_unit_cache();
    // marks the unit cache as not to be trusted. safe to call from any thread: the cache itself is
    // cleared by the thread drawing with it, the next time it binds textures (sync_unit_cache)
    static void
        invalidate_unit_cache();
    // clears the unit cache if a thread marked it as not to be trusted since. called before the cache is read
    static void
        sync_unit_cache();
    size_t
        get_id() const override {
            return id; }
	void update_from_memory(size_t width, size_t height, const uint8_t *data) override;
	// the image goes into a texture of its own, and the drawing thread swaps it in after the gpu has it (commit_thread_upload).
	// the texture drawn from is never written by the uploading thread
	void upload_from_thread(size_t width, size_t height, const uint8_t *data) override;
	bool commit_thread_upload() override;
    bool
        resident() const override {
            return id != invalid_id; }
    void
        destroy() override;
    void
        unload_object() override;

// members
    static constexpr GLuint invalid_id { std::numeric_limits<GLuint>::max() }; // id value of texture without GL resource
    GLuint id{ invalid_id }; // associated GL resource

    GLenum target = GL_TEXTURE_2D;
    static std::array<GLuint, gl::MAX_TEXTURES + gl::HELPER_TEXTURES> units;
    static GLint m_activeunit;
    // set by invalidate_unit_cache(), from the python upload thread too; the units themselves are touched only by the drawing thread
    static std::atomic<bool> m_unitcachestale;

    std::mutex m_threaduploadmutex;
    std::optional<texture_thread_upload> m_threadupload; // guarded by m_threaduploadmutex
    texture_thread_spares m_threadspares; // guarded by m_threaduploadmutex
    bool m_idfromthread { false }; // the id was made by upload_from_thread(). used by the drawing thread only

// methods
    // sends a part of the data of the dds file to the texture which takes the place of the one shown
    void send_dds();
    // ends TakeDds(), whether it's done or not
    void drop_dds();
    bool m_takingdds{ false };
    GLuint m_ddsid{ 0 }; // the texture being filled
    int m_ddslevel{ 0 }; // and where: the level, the row of its blocks and the place in the data
    int m_ddsrow{ 0 };
    std::size_t m_ddsoffset{ 0 };
    // deletes the textures of upload_from_thread() which aren't shown
    void delete_thread_textures();
    void set_filtering() const;
    void set_wrapping() const;
    // the gl object bound, without an image, for the renderer to draw to
    void make_rendertarget();
    // the data uploaded to the gl object bound
    void upload_data();
    // the format opengl keeps the data in, from the one it's given in and the one the material wants
    GLint upload_format();

// members
    int samples = 1;
    int layers = 1;
    GLint wrap_mode_s = GL_REPEAT;
    GLint wrap_mode_t = GL_REPEAT;

    static std::unordered_map<GLint, GLint> drivercompressed_formats;
    static std::unordered_map<GLint, std::unordered_map<GLint, GLint>> mapping;

protected:
    void
        on_failed() override;
};

// the textures of a renderer: made from their files the first time they are asked for, given back by their handles, released
// when nothing used them for a while, and sooner when what they're for is out of reach of the camera (update()).
// the objects of the textures come from the renderer (the function given to the constructor)
class texture_bank {

public:
    // makes an empty texture of the renderer, which the bank owns
    using texture_maker = std::function<std::unique_ptr<texture_source>()>;

    explicit texture_bank( texture_maker Make );
    texture_bank( texture_bank const & ) = delete;
    texture_bank &operator=( texture_bank const & ) = delete;
    virtual ~texture_bank();

    // creates texture object out of data stored in specified file
    texture_handle
        create( std::string Filename, bool const Loadnow = true, GLint Formathint = GL_SRGB_ALPHA );
    texture_source &
        mark_as_used( texture_handle const Texture );
    // provides direct access to specified texture object
    texture_source &
        texture( texture_handle const Texture ) const { return *m_textures[Texture].first; }
    // performs a resource sweep: lets go of the textures of the scenery and the vehicles neither within reach of the camera
    // (mark_as_needed()) nor drawn for a minute, and of the others not drawn for ten. to be called about once a second
    void
        update();
    // has the textures take the dds files made of their tga ones since, one after another. to be called once a frame
    void
        take_dds_files();
    // the texture is of something within reach of the camera, whether the camera looks at it or not: it stays, and if it was let go
    // of its data is read again before it's drawn. to be repeated every needed_interval at least
    void
        mark_as_needed( texture_handle const Texture, glm::dvec3 const &Origin );
    static constexpr std::chrono::seconds needed_interval { 10 };
    // what draws the texture within reach of the camera needs of it: a repeat of it takes Span, in metres per metre of the distance to
    // the camera. without Span it needs the whole texture. to be repeated every needed_interval at least. a texture which something
    // else draws, which doesn't tell of it here, has to be told of without Span
    void
        mark_levels( texture_handle const Texture, std::optional<gfx::TextureSpan> const &Span );
    // the largest levels of the textures which nothing within reach of the camera can show let go of, and read again once it comes closer.
    // Pixels: on the screen, of a metre a metre away. to be called once a frame
    void
        fit_levels( float const Pixels );
    // releases the textures unused the longest, of Bytes together, those used within the last Idle left alone. to be called about once
    // a second whether there's something to release (0: nothing) or not: the times of the uses are told apart by these calls.
    // returns: the count and the bytes of what went
    memory_count
        release_longest_unused( std::uint64_t const Bytes, std::chrono::steady_clock::duration const Idle );
    // takes a texture the scene has never drawn out of both the gfx card and the memory, e.g. the image of a picker scrolled
    // past, or one read and not made yet; it's read again when it's used. textures the scene draws are left to the resource sweep,
    // unless Drawn is set
    void
        unload( texture_handle const Texture, bool const Drawn = false );
    // debug performance string
    std::string
        info() const;
    // what the textures keep in memory, for the debug panel: copies of the data kept in the process (count, bytes), and the
    // textures made on the gpu with the size of their data (count, bytes)
    // and the data read for textures not made yet (count, bytes), the textures which wait for a
    // worker to read it, and the ones which wait to be asked for it
    struct memory_data {
        memory_count cpu;
        memory_count gpu;
        memory_count readahead;
        std::uint64_t reading { 0 };
        std::uint64_t waiting { 0 };
    };
    memory_data
        memory() const;
    // has the data of a texture within reach of the camera read, if it's waiting for that, and marks it as needed
    void
        prefetch( texture_handle const Texture, glm::dvec3 const &Origin );
    // gives back the data read for textures which nothing drew within the specified time since it was asked for, or read ahead of
    // the camera which went farther than the specified distance from there since
    std::size_t
        drop_read_ahead( std::chrono::steady_clock::duration const Age, glm::dvec3 const &Camera, double const Distance ) const;

protected:
    // objects of textures were released, the renderer can't trust what it knew of their names
    virtual void
        released() { /* nothing to do by default */ }

private:
// types:
    using texturetimepoint_pair = std::pair<
        std::unique_ptr<texture_source>,
        resource_timestamp >;

    using texturetimepointpair_sequence = std::vector< texturetimepoint_pair >;

// methods:
    // has the textures of a name take the dds file made of their tga one (texture_source::TakeDds()); false when one of them has to
    // be asked again
    bool
        take_dds_file( std::string_view Name ) const;
    // what of a texture is needed, of the last two spans of time (mark_levels()): the levels go once nothing needed them for a whole one
    struct level_need {
        gfx::TextureSpan now;
        gfx::TextureSpan before;
        bool told { false }; // in this span of time
        bool toldbefore { false };
        bool whole { false };
        bool wholebefore { false };
        resource_timestamp changed; // the levels were changed last
    };
    // the largest levels of the texture which aren't needed; nothing when it isn't known
    static std::optional<int>
        spare_levels( texture_source const &Texture, level_need const &Need, float const Pixels );
    void
        turn_needs();
    // the levels a texture about to be read begins with
    void
        fit_first_levels( texture_handle const Texture );
    float m_pixels { 0.f }; // fit_levels() was told of last
    std::vector<level_need> m_needs;
    resource_timestamp m_needsturned; // the span of time of m_needs began
    resource_timestamp m_levelsfitted;
    std::vector<std::string> m_ddsmade; // the names of the textures to take their dds files
    // checks whether specified texture is in the texture bank, made with these traits. returns texture id, or npos.
    texture_handle
        find_in_databank( std::string const &Texturename, std::string_view const Traits ) const;

  public:
    // checks whether specified file exists. returns name of the located file, or empty string.
    static std::pair<std::string, std::string>
        find_on_disk( std::string const &Texturename );

  private:
    void
        delete_textures();

// members:
    texture_maker m_make;
    texture_handle const npos { 0 }; // should be -1, but the rest of the code uses -1 for something else
    texturetimepointpair_sequence m_textures;
    resource_index m_texturemappings;
    std::vector<resource_timestamp> m_neededtimes; // last time the texture was within reach (mark_as_needed()), blank for one which never was
    resource_timestamp m_usetime; // of the last call of release_longest_unused(), not later than the times given to the textures used since
    garbage_collector<texturetimepointpair_sequence> m_garbagecollector { m_textures, 600, 60, "texture" };
};

// the textures of the opengl renderer
class texture_manager : public texture_bank {

public:
    texture_manager();

    // activates specified texture unit
    void
        unit( GLint const Textureunit ) const;
    // binds specified texture to specified texture unit
    void
        bind( std::size_t const Unit, texture_handle const Texture );
    opengl_texture &
        mark_as_used( texture_handle const Texture ) {
            return static_cast<opengl_texture &>( texture_bank::mark_as_used( Texture ) ); }
    // provides direct access to specified texture object
    opengl_texture &
        texture( texture_handle const Texture ) const {
            return static_cast<opengl_texture &>( texture_bank::texture( Texture ) ); }

protected:
    void
        released() override;
};

// reduces provided data image to half of original size, using basic 2x2 average. Width and Height: the even part of the image which is
// reduced; Rowlength: the texels of a whole row of the data, one more than Width for an image of an odd width
template <typename Colortype_>
void
downsample( std::size_t const Width, std::size_t const Height, std::size_t const Rowlength, unsigned char *Imagedata ) {

    auto *destination = reinterpret_cast<Colortype_*>( Imagedata );
    auto *sampler = reinterpret_cast<Colortype_*>( Imagedata );

    Colortype_ accumulator;
    Colortype_ color;
    for( std::size_t row = 0; row < Height; row += 2 ) {
        for( std::size_t column = 0; column < Width; column += 2 ) {
            // summing the four texels before the division won't work with byte data, so each one is divided by 4 first;
            // this drops colour resolution to 6 bits, a per-component sum would keep the full 8 bits
            accumulator = *sampler;
            accumulator /= 4;
            color = accumulator;
            accumulator = *(sampler + 1);
            accumulator /= 4;
            color += accumulator;
            accumulator = *(sampler + Rowlength);
            accumulator /= 4;
            color += accumulator;
            accumulator = *(sampler + Rowlength + 1);
            accumulator /= 4;
            color += accumulator;

            *destination++ = color;
            sampler += 2;
        }
        sampler += 2 * Rowlength - Width; // the rest of this row and the whole next one, averaged already
    }
}

//---------------------------------------------------------------------------
