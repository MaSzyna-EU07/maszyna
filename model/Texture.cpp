/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak and others

*/

#include "stdafx.h"
#include "application/modelview.h"
#include "model/Texture.h"

#include "application/application.h"
#include "utilities/dictionary.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/crashdump_format.h"
#include "utilities/filesopenedahead.h"
#include "utilities/utilities.h"
#include "scene/sn_utils.h"
#include "model/ktx2.h"
#include "model/tga.h"
#include "model/ddsfile.h"
#include "rendering/flip-s3tc.h"
#include "rendering/common/texturealpha.h"
#include "rendering/common/blockcompression.h"
#include "rendering/common/memorypressure.h"
#include "stb/stb_image.h"
#include "utilities/winheaders.h"

#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <set>
#include <span>
#include <string_view>
#include <utility>

#define EU07_DEFERRED_TEXTURE_UPLOAD

#ifndef FOURCC_DX10
#define FOURCC_DX10 (MAKEFOURCC('D','X','1','0'))
#endif

// texture data read by a worker thread. the texture itself is only touched by the main thread,
// which takes the data over when the texture is created on the gl side
struct texture_request {
    std::string file;
    std::size_t offset { 0 }; // start of the texture data in the file
    std::size_t size { 0 }; // size of the texture data
    // dds data with top-left origin is flipped by the worker
    bool flip { false };
    std::uint32_t fourcc { 0 };
    int width { 0 };
    int height { 0 };
    int mapcount { 0 };
    int blocksize { 0 };
    // of a ktx2 file: its image, of which the worker reads mapcount levels from firstlevel on (and unpacks them), flipped if flip
    // is set; width and height are those of the first level read
    std::optional<ktx2::Description> ktx2image;
    std::size_t firstlevel { 0 };
    // of a tga file: decoded whole by the worker (texture_source::load_TGA()), with the traits of the texture
    struct tga_source {
        bool decoded { false };
        std::string traits;
        int maxsize { 0 }; // maxtexturesize when the texture was described
    };
    tga_source tga;
    // of a tga file the renderer wants compressed (texture_source::CompressesTga()): its texels are made into bc1 (opaque, or
    // the alpha not used) or bc3 with the whole chain of mipmaps, the colour averaged in linear light for srgb; format is the
    // format of the data then, and mapcount the count of its levels. set by the main thread before the request is submitted
    bool compress { false };
    bool srgb { true };
    bool alphaIgnored { false };
    GLint format { 0 };
    // a thread which can't wait for the compression reads the data (texture_source::complete_data())
    bool uncompressed { false };
    // handed to the workers (texture_source::prefetch()), and when: the main thread only
    struct submission {
        bool submitted { false };
        std::chrono::steady_clock::time_point time;
        bool ahead { false }; // read ahead of the camera, which was at the origin then
        glm::dvec3 origin { 0.0 };
        // nothing drew it for so long that the data was given back: it isn't read ahead again, only when it's drawn
        bool undrawn { false };
    };
    submission submit;
    // results, written by the thread reading the data
    std::vector<unsigned char> data;
    // every texel passes the alpha test of the shadow maps: checked by the worker threads, not by a thread waiting for the data
    std::optional<bool> alphakept;
    bool failed { false };
    std::string error; // why the data couldn't be read, when the reader knows
    std::vector<RecordedLog> logs; // what the reading logged, logged when the data is taken (texture_source::complete_data())
    bool done { false }; // guarded by the mutex of the loader
};

namespace {

// what the texture takes of a format of the ktx2 files: the format of its data, and the components it has
struct ktx2_layout {
    GLint format;
    GLint components;
};

ktx2_layout ktx2_layout_of( ktx2::Format const Format ) {
    using enum ktx2::Format;
    switch( Format ) {
        case bc1Rgb:     { return { GL_COMPRESSED_RGB_S3TC_DXT1_EXT, GL_RGB }; }
        // the 1 bit alpha is cut out by the alpha test, the texture isn't a translucent one: as with the dxt1 dds files
        case bc1Rgba:    { return { GL_COMPRESSED_RGBA_S3TC_DXT1_EXT, GL_RGB }; }
        case bc2:        { return { GL_COMPRESSED_RGBA_S3TC_DXT3_EXT, GL_RGBA }; }
        case bc3:        { return { GL_COMPRESSED_RGBA_S3TC_DXT5_EXT, GL_RGBA }; }
        case bc4:        { return { GL_COMPRESSED_RED_RGTC1, GL_RED }; }
        case bc4Signed:  { return { GL_COMPRESSED_SIGNED_RED_RGTC1, GL_RED }; }
        case bc5:        { return { GL_COMPRESSED_RG_RGTC2, GL_RG }; }
        case bc5Signed:  { return { GL_COMPRESSED_SIGNED_RG_RGTC2, GL_RG }; }
        case bc6h:       { return { GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT, GL_RGB }; }
        case bc6hSigned: { return { GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT, GL_RGB }; }
        // whether the texels use the alpha is checked on the data (bc7_components())
        case bc7:        { return { GL_COMPRESSED_RGBA_BPTC_UNORM, GL_RGBA }; }
        case bgra8:      { return { GL_BGRA, GL_RGBA }; }
        default:         { return { GL_RGBA, GL_RGBA }; }
    } }

// the alpha test of the shadow maps checked on the data of a ktx2 file. the formats without alpha are known to pass it by their
// format alone
std::optional<bool> ktx2_alpha_kept( ktx2::Format const Format, std::span<std::uint8_t const> const Data ) {
    using enum ktx2::Format;
    switch( Format ) {
        case bc1Rgba: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc1, Data ); }
        case bc2:     { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc2, Data ); }
        case bc3:     { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc3, Data ); }
        case bc7:     { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc7, Data ); }
        case rgba8:
        case bgra8:   { return gfx::texels_pass_alpha_test( gfx::alpha_layout::rgba8, Data ); }
        default:      { return std::nullopt; }
    } }

// reads the levels of a ktx2 file a request asks for, unpacks and flips them. Check: the alpha of the texels checked too
void read_ktx2( texture_request &Request, bool const Check ) {
    auto const &image { *Request.ktx2image };
    Request.data.clear();
    std::ifstream file( Request.file, std::ios::binary );
    if( false == file.is_open() ) {
        Request.failed = true;
        return;
    }
    if( false == ktx2::ReadLevels( file, image, Request.firstlevel, static_cast<std::size_t>( Request.mapcount ), Request.data, Request.error ) ) {
        Request.data = std::vector<unsigned char>();
        Request.failed = true;
        return;
    }
    if( Request.flip ) {
        ktx2::FlipLevels( image.format, Request.data, static_cast<std::uint32_t>( Request.width ), static_cast<std::uint32_t>( Request.height ), static_cast<std::size_t>( Request.mapcount ) );
    }
    Request.alphakept.reset();
    if( Check ) {
        Request.alphakept = ktx2_alpha_kept( image.format, Request.data );
    } }

// a texture of which a worker thread only decodes the data of its file
struct decoded_texture : texture_source {
    bool create( bool const ) override { return false; }
    size_t get_id() const override { return 0; }
    void release() override { /* it has no gpu side to release */ }
    void update_from_memory( size_t const, size_t const, uint8_t const * ) override { /* nor one to update */ }
    bool resident() const override { return false; }
    void destroy() override { /* nor one to destroy */ }
};

// makes the texels a worker read of a tga file into bc1 or bc3 with their mipmaps
void compressTga( texture_request &Request, unsigned int const Width, unsigned int const Height ) {
    auto const opaque { Request.alphaIgnored || gfx::TexelsOpaque( Request.data ) };
    gfx::CompressionSource source;
    source.texels = Request.data;
    source.width = Width;
    source.height = Height;
    source.order = gfx::TexelOrder::bgra;
    source.format = ( opaque ? gfx::BlockFormat::bc1 : gfx::BlockFormat::bc3 );
    source.srgb = Request.srgb;
    auto compressed { gfx::CompressWithMipmaps( source ) };
    if( compressed.levels == 0 ) {
        // nothing to compress: the texels go as they are
        return;
    }
    Request.data = std::move( compressed.data );
    Request.format = ( opaque ? GL_COMPRESSED_RGB_S3TC_DXT1_EXT : GL_COMPRESSED_RGBA_S3TC_DXT5_EXT );
    Request.mapcount = static_cast<int>( compressed.levels );
}

// a tga file to make a dds one of, and how
struct dds_conversion {
    std::string name; // of the texture
    std::string tga;
    std::string dds;
    std::string traits;
    bool colour { true }; // or values: normals, specular and the like
};

// makes the dds file of a tga one, of its full size whatever maxtexturesize is, unless there is one already. one the game made of the
// tga file before it changed is made anew, one put there by hand never is. nothing is made where it can't be written. returns:
// whether it was made
bool convertToDds( dds_conversion const &Conversion, std::atomic<bool> const &Cancelled ) {
    if( std::error_code error; ( std::filesystem::exists( Conversion.dds, error ) || error )
     && ( dds::OriginOf( Conversion.dds, Conversion.tga ) != dds::Origin::outdated ) ) {
        return false;
    }
    // before the file is read: should it change meanwhile, the dds one is outdated
    auto const tga { dds::Describe( Conversion.tga ) };
    if( false == tga.has_value() ) {
        return false;
    }
    decoded_texture texture;
    texture.traits = Conversion.traits;
    texture.maxsize = std::numeric_limits<int>::max();
    texture.load_TGA( Conversion.tga );
    if( texture.data_state != resource_state::good ) {
        return false;
    }
    auto const opaque { gfx::TexelsOpaque( texture.data ) };
    gfx::CompressionSource source;
    source.texels = texture.data;
    source.width = texture.data_width;
    source.height = texture.data_height;
    source.order = gfx::TexelOrder::bgra;
    // the colours too: bc1 shows as stains on dark, even paint
    source.format = gfx::BlockFormat::bc7;
    source.srgb = Conversion.colour;
    source.cancelled = &Cancelled;
    auto const compressed { gfx::CompressWithMipmaps( source ) };
    if( compressed.levels == 0 ) {
        return false;
    }
    auto content { dds::Header( source.width, source.height, compressed.levels, opaque, *tga ) };
    content.append( reinterpret_cast<char const *>( compressed.data.data() ), compressed.data.size() );
    if( false == WriteFileWhole( Conversion.dds, content, std::ios::binary ) ) {
        return false;
    }
    WriteLog( std::format( "Textures: \"{}\" made of the tga file", Conversion.dds ), logtype::texture );
    return true; }

// decodes the tga file a request asks for
void read_tga( texture_request &Request ) {
    decoded_texture texture;
    texture.traits = Request.tga.traits;
    texture.maxsize = Request.tga.maxsize;
    texture.load_TGA( Request.file );
    Request.data = std::move( texture.data );
    // the texture is described by the size its header gave (texture_source::describe_TGA()): data of another can't be used
    Request.failed = ( texture.data_state != resource_state::good )
                  || ( static_cast<int>( texture.data_width ) != Request.width ) || ( static_cast<int>( texture.data_height ) != Request.height );
    Request.alphakept.reset();
    // read before, and given back unused (texture_bank::drop_read_ahead())
    Request.format = 0;
    if( Request.compress && ( false == Request.failed ) ) {
        compressTga( Request, texture.data_width, texture.data_height );
    } }

// the alpha test of the shadow maps checked on the data of a dds file, block by block of its format
std::optional<bool> dds_alpha_kept( texture_request const &Request ) {
    using enum gfx::alpha_layout;
    switch( Request.fourcc ) {
        case FOURCC_DXT1: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc1, Request.data ); }
        case FOURCC_DXT3: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc2, Request.data ); }
        case FOURCC_DXT5: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc3, Request.data ); }
        // the only one load_DDS() takes of the dx10 formats
        case FOURCC_DX10: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc7, Request.data ); }
        default: { return std::nullopt; }
    } }

// worker threads reading texture data from disk
class texture_loader {

public:
    static texture_loader &instance() {
        static texture_loader loader;
        return loader; }

    void submit( std::shared_ptr<texture_request> Request ) {
        {
            std::scoped_lock lock( m_mutex );
            if( m_workers.empty() ) {
                // the textures of a scenery are read while it loads, on all the processors but the one which loads it
                auto const count { std::max( std::thread::hardware_concurrency(), 2u ) - 1 };
                for( unsigned int idx = 0; idx < count; ++idx ) {
                    m_workers.emplace_back( [ this ]() { work(); } );
                }
            }
            if( m_queue.empty() && ( m_busy == 0 ) ) {
                m_batch = {};
            }
            m_queue.emplace_back( std::move( Request ) );
        }
        m_queued.notify_one(); }

    // waits until data of the specified request is read. a request no worker has taken yet is carried out right away, a tga file
    // left as it is unless Compress
    void wait( std::shared_ptr<texture_request> const &Request, bool const Compress ) {
        std::unique_lock lock( m_mutex );
        if( Request->done ) {
            return;
        }
        if(auto const lookup { std::ranges::find( m_queue, Request ) }; lookup != std::end( m_queue ) ) {
            m_queue.erase( lookup );
            lock.unlock();
            Request->compress = ( Request->compress && Compress );
            // the thread waiting for the data doesn't check its alpha: the one which makes the texture does it, if it can wait
            read_or_fail( *Request, false );
            lock.lock();
            Request->done = true;
            return;
        }
        m_read.wait( lock, [ &Request ]() { return Request->done; } ); }

    // has the dds file of a tga one made once nothing is to be read, a few at a time
    void convert( dds_conversion Conversion ) {
        {
            std::scoped_lock lock( m_mutex );
            if( false == m_converted.insert( Conversion.dds ).second ) {
                // asked for before: two materials may use the file, and a texture let go of is read again
                return;
            }
            m_conversions.emplace_back( std::move( Conversion ) );
        }
        m_queued.notify_one(); }

    // the names of the textures whose dds files were made since the last call
    std::vector<std::string> converted() {
        std::scoped_lock lock( m_mutex );
        return std::exchange( m_ddsmade, {} ); }

    // whether the data of a request is there, or couldn't be read
    bool is_read( texture_request const &Request ) {
        std::scoped_lock lock( m_mutex );
        return Request.done; }

    // bytes of the data read for a request, 0 while it isn't there yet
    std::size_t read_size( texture_request const &Request ) {
        std::scoped_lock lock( m_mutex );
        return ( Request.done ? Request.data.capacity() : 0 ); }

    // gives back the data read for a request, once it's there. the request can be submitted again then
    bool drop( texture_request &Request ) {
        std::scoped_lock lock( m_mutex );
        if( false == Request.done ) {
            return false;
        }
        Request.data = std::vector<unsigned char>();
        Request.alphakept.reset();
        // read again, the request logs what that reading logs, not this one's lines too
        Request.logs.clear();
        Request.done = false;
        Request.failed = false;
        return true; }

    ~texture_loader() {
        {
            std::scoped_lock lock( m_mutex );
            m_stop = true;
        }
        m_cancelled = true;
        m_queued.notify_all();
        for( auto &worker : m_workers ) {
            worker.join();
        } }

private:
    void work() {
        std::unique_lock lock( m_mutex );
        while( true ) {
            m_queued.wait( lock, [ this ]() { return m_stop || ( false == m_queue.empty() ) || canConvert(); } );
            if( m_stop ) {
                return;
            }
            if( m_queue.empty() ) {
                convertNext( lock );
                continue;
            }
            auto request { m_queue.front() };
            m_queue.pop_front();
            ++m_busy;
            lock.unlock();
            read_or_fail( *request, true );
            lock.lock();
            --m_busy;
            noteRead( *request );
            request->done = true;
            m_read.notify_all();
            if( m_queue.empty() && ( m_busy == 0 ) && ( m_batch.files >= reportedBatch ) && ( m_batch.compressed > 0 ) ) {
                auto const text { m_batch.text() };
                m_batch = {};
                lock.unlock();
                WriteLog( text );
                lock.lock();
            }
        } }

    // the making of the dds files leaves most of the processors to the game
    bool canConvert() const {
        return ( false == m_conversions.empty() ) && ( m_converting < std::max<std::size_t>( m_workers.size() / 4, 1 ) ); }

    void convertNext( std::unique_lock<std::mutex> &Lock ) {
        auto const conversion { std::move( m_conversions.front() ) };
        m_conversions.pop_front();
        ++m_converting;
        Lock.unlock();
        auto made { false };
        try {
            made = convertToDds( conversion, m_cancelled );
        }
        catch( std::exception const & ) { // NOSONAR: without the memory or the disk for it the texture stays a tga one
        }
        Lock.lock();
        --m_converting;
        if( made ) {
            m_ddsmade.emplace_back( conversion.name );
        }
        // another may begin now
        m_queued.notify_one(); }

    // what the workers read since they had nothing to do, logged when it was the textures of a scenery rather than a few of them:
    // the time tells what the compression of the tga files costs (compresstex)
    struct batch {
        std::chrono::steady_clock::time_point start { std::chrono::steady_clock::now() };
        std::size_t files { 0 };
        std::size_t compressed { 0 };
        std::uint64_t texelBytes { 0 }; // of the compressed ones, before
        std::uint64_t blockBytes { 0 }; // and after

        std::string text() const {
            auto const seconds { std::chrono::duration<double>( std::chrono::steady_clock::now() - start ).count() };
            return std::format( "Textures: the data of {} files read in {:.1f} s, {} tga files compressed from {} to {} MiB", files, seconds, compressed, texelBytes >> 20, blockBytes >> 20 ); }
    };
    static constexpr std::size_t reportedBatch { 64 };

    void noteRead( texture_request const &Request ) {
        ++m_batch.files;
        if( Request.format != 0 ) {
            ++m_batch.compressed;
            m_batch.texelBytes += static_cast<std::uint64_t>( Request.width ) * Request.height * 4;
            m_batch.blockBytes += Request.data.size();
        } }

    // a request whose reading throws (no memory for its data, a ktx2 its transcoder refuses) fails, rather than ending the game
    // from a worker thread, or leaving the request never done for those waiting for it
    static void read_or_fail( texture_request &Request, bool const Check ) noexcept {
        LogRecording const recording { &Request.logs };
        try {
            read( Request, Check );
        }
        catch( std::exception const & ) {
            Request.data = std::vector<unsigned char>();
            Request.alphakept.reset();
            Request.failed = true;
        } }

    // same as the reading part of texture_source::load_DDS(). Check: the alpha of the texels checked too (on a worker thread)
    static void read( texture_request &Request, bool const Check ) {
        if( Request.ktx2image.has_value() ) {
            read_ktx2( Request, Check );
            return;
        }
        if( Request.tga.decoded ) {
            read_tga( Request );
            return;
        }
        std::ifstream file( Request.file, std::ios::binary );
        if( false == file.is_open() ) {
            Request.failed = true;
            return;
        }
        file.seekg( Request.offset );
        Request.data.resize( Request.size );
        file.read( reinterpret_cast<char *>( Request.data.data() ), Request.size );

        if( Request.flip ) {
            auto *mipmap = (char *)&Request.data[ 0 ];
            int mapcount = Request.mapcount;
            int width = Request.width;
            int height = Request.height;
            while( mapcount ) {
                if( Request.fourcc == FOURCC_DXT1 )
                    flip_s3tc::flip_dxt1_image( mipmap, width, height );
                else if( Request.fourcc == FOURCC_DXT3 )
                    flip_s3tc::flip_dxt23_image( mipmap, width, height );
                else if( Request.fourcc == FOURCC_DXT5 )
                    flip_s3tc::flip_dxt45_image( mipmap, width, height );

                mipmap += ( width + 3 ) / 4 * ( ( height + 3 ) / 4 ) * Request.blocksize;
                width = std::max( width / 2, 4 );
                height = std::max( height / 2, 4 );
                --mapcount;
            }
        }
        Request.alphakept.reset();
        if( Check && file.good() ) {
            Request.alphakept = dds_alpha_kept( Request );
        } }

    std::mutex m_mutex;
    std::condition_variable m_queued; // wakes workers when requests are added
    std::condition_variable m_read; // wakes the main thread waiting for a request
    std::deque<std::shared_ptr<texture_request>> m_queue;
    std::vector<std::jthread> m_workers;
    std::size_t m_busy { 0 }; // the workers reading
    std::deque<dds_conversion> m_conversions;
    std::set<std::string, std::less<>> m_converted; // the dds files asked for
    std::vector<std::string> m_ddsmade; // the names of the textures, for converted()
    std::size_t m_converting { 0 }; // the workers making dds files
    std::atomic<bool> m_cancelled { false }; // the making of them, with the game closing
    batch m_batch;
    bool m_stop { false };
};

// dxgi formats and alpha modes of the dds dx10 extended header
constexpr std::uint32_t dxgi_format_bc7_typeless { 97 };
constexpr std::uint32_t dxgi_format_bc7_unorm { 98 };
constexpr std::uint32_t dxgi_format_bc7_unorm_srgb { 99 };
constexpr std::uint32_t dds_alpha_mode_unknown { 0 };
constexpr std::uint32_t dds_alpha_mode_opaque { 3 };

// returns Count bits starting at bit Offset of a 128-bit BC7 block
std::uint32_t bc7_bits( unsigned char const *Block, int const Offset, int const Count ) {
    std::uint32_t result { 0 };
    for( int bit = 0; bit < Count; ++bit ) {
        auto const idx { Offset + bit };
        result |= std::to_integer<std::uint32_t>( ( std::byte { Block[ idx >> 3 ] } >> ( idx & 7 ) ) & std::byte { 1 } ) << bit;
    }
    return result; }

// expands a BC7 endpoint of given precision to 8 bits
std::uint32_t bc7_expand( std::uint32_t const Value, int const Bits ) {
    return ( Value << ( 8 - Bits ) ) | ( Value >> ( 2 * Bits - 8 ) ); }

// encoders sharing p-bits between colour and alpha (modes 6 and 7) can leave opaque alpha at 254 or 251
constexpr std::uint32_t bc7_opaque { 250 };

// the same for a block of the mode 4 or 5: a single subset with separate alpha endpoints
bool bc7_separate_alpha( unsigned char const *Block, int const Mode ) {
    // rotation swaps alpha with one of the colour channels
    auto const rotation { static_cast<int>( bc7_bits( Block, Mode + 1, 2 ) ) };
    auto const colourbits { Mode == 4 ? 5 : 7 };
    auto const alphabits { Mode == 4 ? 6 : 8 };
    auto const bits { rotation == 0 ? alphabits : colourbits };
    auto const start { rotation == 0 ? 8 + 6 * colourbits : 8 + 2 * colourbits * ( rotation - 1 ) };
    for( int endpoint = 0; endpoint < 2; ++endpoint ) {
        if( bc7_expand( bc7_bits( Block, start + endpoint * bits, bits ), bits ) < bc7_opaque ) {
            return true;
        }
    }
    return false;
}

// checks whether any texel of a BC7 block can come out noticeably translucent.
// it looks at the endpoints the alpha is interpolated between, so a translucent block is never reported as opaque
bool bc7_block_has_alpha( unsigned char const *Block ) {
    if( Block[ 0 ] == 0 ) {
        // reserved mode, decodes to transparent black
        return true;
    }
    // the number of the mode is that of the lowest bit set
    auto const mode { std::countr_zero( Block[ 0 ] ) };
    switch( mode ) {
        case 4:
        case 5: {
            return bc7_separate_alpha( Block, mode );
        }
        case 6: {
            // 7-bit alpha endpoints, each extended with its own p-bit
            for( int endpoint = 0; endpoint < 2; ++endpoint ) {
                auto const alpha { ( bc7_bits( Block, 49 + endpoint * 7, 7 ) << 1 ) | bc7_bits( Block, 63 + endpoint, 1 ) };
                if( alpha < bc7_opaque ) {
                    return true;
                }
            }
            return false;
        }
        case 7: {
            // two subsets, 5-bit alpha endpoints extended with their p-bits to 6 bits
            for( int endpoint = 0; endpoint < 4; ++endpoint ) {
                auto const alpha { ( bc7_bits( Block, 74 + endpoint * 5, 5 ) << 1 ) | bc7_bits( Block, 94 + endpoint, 1 ) };
                if( bc7_expand( alpha, 6 ) < bc7_opaque ) {
                    return true;
                }
            }
            return false;
        }
        default: {
            // modes 0-3 don't store alpha
            return false;
        }
    } }

// picks data components of a BC7 texture. a BC7 file doesn't tell whether alpha is used the way DXT1/DXT5 do,
// so unless the dx10 header states the alpha mode, a small mipmap is checked for translucent texels.
// the mipmap is always read from the file, so the result doesn't depend on whether the texture data is streamed
GLint bc7_components( std::istream &File, std::streamoff const Start, std::size_t const Datasize, unsigned int Width, unsigned int Height, unsigned int const Mapcount, std::uint32_t const Alphamode ) {

    if( Alphamode == dds_alpha_mode_opaque ) { return GL_RGB; }
    if( Alphamode != dds_alpha_mode_unknown ) { return GL_RGBA; }

    // up to 256x256, small enough to read quickly while translucent areas a few texels wide still show in it
    auto const blocks = [ & ]() { return static_cast<std::size_t>( ( Width + 3 ) / 4 ) * ( ( Height + 3 ) / 4 ); };
    std::size_t offset { 0 };
    unsigned int level { 1 };
    while( ( level < Mapcount ) && ( std::max( Width, Height ) > 256 ) ) {
        offset += blocks() * 16;
        Width = std::max( Width / 2, 1u );
        Height = std::max( Height / 2, 1u );
        ++level;
    }
    std::vector<unsigned char> probe( blocks() * 16 );
    if( offset + probe.size() > Datasize ) {
        // malformed file, err on the side of translucency like DXT5 does
        return GL_RGBA;
    }
    auto const position { File.tellg() };
    File.seekg( Start + static_cast<std::streamoff>( offset ) );
    File.read( reinterpret_cast<char *>( probe.data() ), probe.size() );
    auto const readok { File.good() };
    File.clear();
    File.seekg( position );
    if( false == readok ) {
        return GL_RGBA;
    }
    for( std::size_t block = 0; block < probe.size(); block += 16 ) {
        if( bc7_block_has_alpha( &probe[ block ] ) ) {
            return GL_RGBA;
        }
    }
    return GL_RGB; }

// the components of BC7 data held in memory (a level of a ktx2 file), checked as bc7_components() checks a dds file
GLint bc7_components( std::span<std::uint8_t const> const Data ) {
    for( std::size_t block = 0; block + 16 <= Data.size(); block += 16 ) {
        if( bc7_block_has_alpha( &Data[ block ] ) ) {
            return GL_RGBA;
        }
    }
    return GL_RGB; }

// the components of a bc7 ktx2 image: a level of up to 256x256 texels (or the smallest one) checked for translucent texels, as for
// the dds files. the level is read from the file whether the data is streamed or not, so the result doesn't depend on it
GLint ktx2_bc7_components( std::istream &File, ktx2::Description const &Image, std::size_t Level ) {
    while( ( Level + 1 < Image.levels.size() )
        && ( std::max( ktx2::LevelExtent( Image.width, Level ), ktx2::LevelExtent( Image.height, Level ) ) > 256 ) ) {
        ++Level;
    }
    std::vector<std::uint8_t> probe;
    if(std::string error; false == ktx2::ReadLevels( File, Image, Level, 1, probe, error ) ) {
        // a broken file, erring on the side of translucency like DXT5 does
        return GL_RGBA;
    }
    return bc7_components( probe ); }

// the first level of a ktx2 image within maxtexturesize, or the count of the levels when none is
std::size_t ktx2_first_level( ktx2::Description const &Image ) {
    auto const limit { static_cast<std::uint32_t>( std::max( Global.CurrentMaxTextureSize, 1 ) ) };
    std::size_t level { 0 };
    while( ( level < Image.levels.size() )
        && ( std::max( ktx2::LevelExtent( Image.width, level ), ktx2::LevelExtent( Image.height, level ) ) > limit ) ) {
        ++level;
    }
    return level; }

// the formats of the bptc extension, BC6H and BC7
bool is_bptc( GLint const Format ) {
    return ( Format == GL_COMPRESSED_RGBA_BPTC_UNORM )
        || ( Format == GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT )
        || ( Format == GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT ); }

// BC7 is core since GL 4.2, older contexts need the extension. requires current gl context
bool bptc_supported() {
    static bool const supported = []() {
        if( ( GLVersion.major > 4 ) || ( ( GLVersion.major == 4 ) && ( GLVersion.minor >= 2 ) ) ) {
            return true;
        }
        GLint count { 0 };
        ::glGetIntegerv( GL_NUM_EXTENSIONS, &count );
        for( GLint idx = 0; idx < count; ++idx ) {
            auto const *extension { reinterpret_cast<char const *>( ::glGetStringi( GL_EXTENSIONS, idx ) ) };
            if( extension == nullptr ) {
                continue;
            }
            std::string_view const name { extension };
            if( ( name == "GL_ARB_texture_compression_bptc" )
             || ( name == "GL_EXT_texture_compression_bptc" ) ) {
                return true;
            }
        }
        return false;
    }();
    return supported; }

} // namespace

std::array<GLuint, gl::MAX_TEXTURES + gl::HELPER_TEXTURES> opengl_texture::units = { 0 };
GLint opengl_texture::m_activeunit = -1;
std::atomic<bool> opengl_texture::m_unitcachestale { false };

std::unordered_map<GLint, int> texture_source::precompressed_formats =
{
    { GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT, 8 },
    { GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT, 16 },
    { GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT, 16 },
    { GL_COMPRESSED_RGBA_S3TC_DXT1_EXT, 8 },
    { GL_COMPRESSED_RGBA_S3TC_DXT3_EXT, 16 },
    { GL_COMPRESSED_RGBA_S3TC_DXT5_EXT, 16 },
    { GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM, 16 },
    { GL_COMPRESSED_RGBA_BPTC_UNORM, 16 },
    // of the ktx2 files only
    { GL_COMPRESSED_RGB_S3TC_DXT1_EXT, 8 },
    { GL_COMPRESSED_SRGB_S3TC_DXT1_EXT, 8 },
    { GL_COMPRESSED_RED_RGTC1, 8 },
    { GL_COMPRESSED_SIGNED_RED_RGTC1, 8 },
    { GL_COMPRESSED_RG_RGTC2, 16 },
    { GL_COMPRESSED_SIGNED_RG_RGTC2, 16 },
    { GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT, 16 },
    { GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT, 16 },
};

std::unordered_map<GLint, GLint> opengl_texture::drivercompressed_formats =
{
    { GL_SRGB8_ALPHA8, GL_COMPRESSED_SRGB_ALPHA },
    { GL_SRGB8, GL_COMPRESSED_SRGB },
    { GL_RGBA8, GL_COMPRESSED_RGBA },
    { GL_RGB8, GL_COMPRESSED_RGB },
    { GL_RG8, GL_COMPRESSED_RG },
    { GL_R8, GL_COMPRESSED_RED },
};

std::unordered_map<GLint, std::unordered_map<GLint, GLint>> opengl_texture::mapping =
{
    // image have,                         material wants, gl internalformat
    { GL_COMPRESSED_RGBA_S3TC_DXT1_EXT, { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT },
                                          { GL_RGBA,       GL_COMPRESSED_RGBA_S3TC_DXT1_EXT },
                                          { GL_RGB,        GL_COMPRESSED_RGBA_S3TC_DXT1_EXT },
                                          { GL_RG,         GL_COMPRESSED_RGBA_S3TC_DXT1_EXT },
                                          { GL_RED,        GL_COMPRESSED_RGBA_S3TC_DXT1_EXT } } },
    { GL_COMPRESSED_RGBA_S3TC_DXT3_EXT, { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT },
                                          { GL_RGBA,       GL_COMPRESSED_RGBA_S3TC_DXT3_EXT },
                                          { GL_RGB,        GL_COMPRESSED_RGBA_S3TC_DXT3_EXT },
                                          { GL_RG,         GL_COMPRESSED_RGBA_S3TC_DXT3_EXT },
                                          { GL_RED,        GL_COMPRESSED_RGBA_S3TC_DXT3_EXT } } },
    { GL_COMPRESSED_RGBA_S3TC_DXT5_EXT, { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT },
                                          { GL_RGBA,       GL_COMPRESSED_RGBA_S3TC_DXT5_EXT },
                                          { GL_RGB,        GL_COMPRESSED_RGBA_S3TC_DXT5_EXT },
                                          { GL_RG,         GL_COMPRESSED_RGBA_S3TC_DXT5_EXT },
                                          { GL_RED,        GL_COMPRESSED_RGBA_S3TC_DXT5_EXT } } },
    { GL_COMPRESSED_RGBA_BPTC_UNORM,    { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM },
                                          { GL_RGBA,       GL_COMPRESSED_RGBA_BPTC_UNORM },
                                          { GL_RGB,        GL_COMPRESSED_RGBA_BPTC_UNORM },
                                          { GL_RG,         GL_COMPRESSED_RGBA_BPTC_UNORM },
                                          { GL_RED,        GL_COMPRESSED_RGBA_BPTC_UNORM } } },
    // of the ktx2 files only. bc4, bc5 and bc6h have no srgb variants: their values are taken as they are, whatever the material wants
    { GL_COMPRESSED_RGB_S3TC_DXT1_EXT,  { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB_S3TC_DXT1_EXT },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB_S3TC_DXT1_EXT },
                                          { GL_RGBA,       GL_COMPRESSED_RGB_S3TC_DXT1_EXT },
                                          { GL_RGB,        GL_COMPRESSED_RGB_S3TC_DXT1_EXT },
                                          { GL_RG,         GL_COMPRESSED_RGB_S3TC_DXT1_EXT },
                                          { GL_RED,        GL_COMPRESSED_RGB_S3TC_DXT1_EXT } } },
    { GL_COMPRESSED_RED_RGTC1,          { { GL_SRGB_ALPHA, GL_COMPRESSED_RED_RGTC1 },
                                          { GL_SRGB,       GL_COMPRESSED_RED_RGTC1 },
                                          { GL_RGBA,       GL_COMPRESSED_RED_RGTC1 },
                                          { GL_RGB,        GL_COMPRESSED_RED_RGTC1 },
                                          { GL_RG,         GL_COMPRESSED_RED_RGTC1 },
                                          { GL_RED,        GL_COMPRESSED_RED_RGTC1 } } },
    { GL_COMPRESSED_SIGNED_RED_RGTC1,   { { GL_SRGB_ALPHA, GL_COMPRESSED_SIGNED_RED_RGTC1 },
                                          { GL_SRGB,       GL_COMPRESSED_SIGNED_RED_RGTC1 },
                                          { GL_RGBA,       GL_COMPRESSED_SIGNED_RED_RGTC1 },
                                          { GL_RGB,        GL_COMPRESSED_SIGNED_RED_RGTC1 },
                                          { GL_RG,         GL_COMPRESSED_SIGNED_RED_RGTC1 },
                                          { GL_RED,        GL_COMPRESSED_SIGNED_RED_RGTC1 } } },
    { GL_COMPRESSED_RG_RGTC2,           { { GL_SRGB_ALPHA, GL_COMPRESSED_RG_RGTC2 },
                                          { GL_SRGB,       GL_COMPRESSED_RG_RGTC2 },
                                          { GL_RGBA,       GL_COMPRESSED_RG_RGTC2 },
                                          { GL_RGB,        GL_COMPRESSED_RG_RGTC2 },
                                          { GL_RG,         GL_COMPRESSED_RG_RGTC2 },
                                          { GL_RED,        GL_COMPRESSED_RG_RGTC2 } } },
    { GL_COMPRESSED_SIGNED_RG_RGTC2,    { { GL_SRGB_ALPHA, GL_COMPRESSED_SIGNED_RG_RGTC2 },
                                          { GL_SRGB,       GL_COMPRESSED_SIGNED_RG_RGTC2 },
                                          { GL_RGBA,       GL_COMPRESSED_SIGNED_RG_RGTC2 },
                                          { GL_RGB,        GL_COMPRESSED_SIGNED_RG_RGTC2 },
                                          { GL_RG,         GL_COMPRESSED_SIGNED_RG_RGTC2 },
                                          { GL_RED,        GL_COMPRESSED_SIGNED_RG_RGTC2 } } },
    { GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT, { { GL_SRGB_ALPHA, GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT },
                                          { GL_SRGB,       GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT },
                                          { GL_RGBA,       GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT },
                                          { GL_RGB,        GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT },
                                          { GL_RG,         GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT },
                                          { GL_RED,        GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT } } },
    { GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT, { { GL_SRGB_ALPHA, GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT },
                                          { GL_SRGB,       GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT },
                                          { GL_RGBA,       GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT },
                                          { GL_RGB,        GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT },
                                          { GL_RG,         GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT },
                                          { GL_RED,        GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT } } },
    { GL_RGBA,                         { { GL_SRGB_ALPHA, GL_SRGB8_ALPHA8 },
                                          { GL_SRGB,       GL_SRGB8 },
                                          { GL_RGBA,       GL_RGBA8 },
                                          { GL_RGB,        GL_RGB8 },
                                          { GL_RG,         GL_RG8 },
                                          { GL_RED,        GL_R8 } } },
    { GL_RGB,                           { { GL_SRGB_ALPHA, GL_SRGB8 }, // bad
                                          { GL_SRGB,       GL_SRGB8 },
                                          { GL_RGBA,       GL_RGB8 }, // bad
                                          { GL_RGB,        GL_RGB8 },
                                          { GL_RG,         GL_RG8 },
                                          { GL_RED,        GL_R8 } } },
    { GL_RG,                            { { GL_SRGB_ALPHA, GL_SRGB8 }, // bad
                                          { GL_SRGB,       GL_SRGB8 }, // bad
                                          { GL_RGBA,       GL_RG8 }, // bad
                                          { GL_RGB,        GL_RG8 }, // bad
                                          { GL_RG,         GL_RG8 },
                                          { GL_RED,        GL_R8 } } },
    { GL_RED,                           { { GL_SRGB_ALPHA, GL_SRGB8 }, // bad
                                          { GL_SRGB,       GL_SRGB8 }, // bad
                                          { GL_RGBA,       GL_R8 }, // bad
                                          { GL_RGB,        GL_R8 },  // bad
                                          { GL_RG,         GL_R8 }, // bad
                                          { GL_RED,        GL_R8 } } },
};

texture_bank::texture_bank( texture_maker Make ) :
    m_make( std::move( Make ) ) {

    // since index 0 is used to indicate no texture, we put a blank entry in the first texture slot
    m_textures.emplace_back( m_make(), std::chrono::steady_clock::time_point() );
}

texture_bank::~texture_bank() {

    delete_textures();
}

texture_manager::texture_manager() :
    texture_bank( []() { return std::make_unique<opengl_texture>(); } ) {}

bool
texture_source::load_file() {

         if( type == ".dds" ) { load_DDS(); }
    else if( type == ".tga" ) { describe_TGA(); }
    else if( ( type == ".png" ) || ( type == ".bmp" ) || ( type == ".jpg" ) ) { load_STBI(); }
    else if( type == ".ktx2" ) { load_KTX2(); }
    else if( type == ".tex" ) { load_TEX(); }
    else { return false; }

    return true;
}

// logs a size which isn't a power of two, or a multiple of four
void
texture_source::warn_of_size() const {

    // the textures the engine makes itself are only stubs here, their size is no fault of the data
    if( type == "internalsrc:" ) { return; }

    if( name != "logo" && ( clamp_power_of_two(data_width) != data_width || clamp_power_of_two(data_height) != data_height ) ) {
        WriteLog( "Warning: dimensions of texture \"" + name + "\" aren't powers of 2", logtype::texture );
    }
    if( quantize(data_width, 4u) != data_width || quantize(data_height, 4u) != data_height ) {
        WriteLog( "Warning: dimensions of texture \"" + name + "\" aren't multiples of 4", logtype::texture );
    }
}

// loads texture data from specified file
// GE#663: wrap it in a workitem class, for the job system deferred loading
void
texture_source::load() {
	if (data_state == resource_state::good)
		return;
	// the texture a crash in the loading happened on, for the crash report
	crashdump::ActivityScope const loading{crashdump::Activity::texture, name};

    auto known { true };
    if( type == "make:" || type == "internalsrc:" ) {
        // for generated texture we delay data creation until texture is bound
        // this ensures the script will receive all simulation data it might potentially want
        // as any binding will happen after simulation is loaded, initialized and running
        // until then we supply data for a tiny 2x2 grey stub
        make_stub();
    }
    else {

        WriteLog( "Loading texture data from \"" + name + "\"", logtype::texture );

        data_state = resource_state::loading;
        // known only of the data a worker thread reads (complete_data())
        data_alphakept.reset();
        files_opened_ahead::Opened( name + type );

        known = load_file();
    }

    // data state will be set by called loader, so we're all done here
    // (a streamed texture has its description ready while the data is still being read)
    if( known
     && ( ( data_state == resource_state::good )
       || ( ( data_state == resource_state::loading ) && ( request != nullptr ) ) ) ) {

        warn_of_size();

        has_alpha = data_components == GL_RGBA ? true : false;

        size = data.size() / 1024;

        return;
    }

    data_state = resource_state::failed;
    ErrorLog( "Bad texture: failed to load texture \"" + name + "\"" );
    // NOTE: temporary workaround for texture assignment errors
    on_failed();
}

void texture_source::load_STBI()
{
	int x;
	int y;
	int n;
	stbi_set_flip_vertically_on_load(1);
	uint8_t *image = stbi_load(FileOnDisk(name + type).c_str(), &x, &y, &n, 4);

	if (!image) {
		data_state = resource_state::failed;
		ErrorLog(std::string(stbi_failure_reason()));
		return;
	}

	data.resize(x * y * 4);
	memcpy(&data[0], image, data.size());
    stbi_image_free(image);

	data_format = GL_RGBA;
	data_components = n == 4 ? GL_RGBA : GL_RGB;
	data_width = x;
	data_height = y;
	data_mapcount = 1;
	data_state = resource_state::good;
}

void
texture_source::make_stub()
{
    data_width = 2;
    data_height = 2;
    data.resize( data_width * data_height * 3 );
    std::ranges::fill( data, static_cast<char>( 0xc0 ) );
    data_mapcount = 1;
    data_format = GL_RGB;
    data_components = GL_RGB;
    data_state = resource_state::good;

    is_texstub = true;
}

void
texture_source::make_from_memory(size_t width, size_t height, const uint8_t *raw)
{
    release();

    data_width = static_cast<unsigned int>(width);
    data_height = static_cast<unsigned int>(height);
    data.resize(data_width * data_height * 4);
    memcpy(data.data(), raw, data.size());

    data_format = GL_RGBA;
    data_components = GL_RGBA;
    data_mapcount = 1;
    data_state = resource_state::good;

    is_texstub = false;
}

void opengl_texture::update_from_memory(size_t width, size_t height, const uint8_t *raw)
{
	if (id != invalid_id && (width != data_width || height != data_height || GL_SRGB8_ALPHA8 != data_format || GL_RGBA != data_components))
	{
		glDeleteTextures(1, &id);
		id = invalid_id;
	}
	if (id == invalid_id) // NOSONAR
	{
		data_width = static_cast<unsigned int>(width);
		data_height = static_cast<unsigned int>(height);
		data_format = GL_SRGB8_ALPHA8;
		data_components = GL_RGBA;
		glGenTextures(1, &id);
		glBindTexture(target, id);
		set_filtering();
		glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap_mode_s);
		glTexParameteri(target, GL_TEXTURE_WRAP_T, wrap_mode_t);
	}
	else
	{
		glBindTexture(target, id);
	}
	glTexImage2D(target, 0, data_format, data_width, data_height, 0, data_components, GL_UNSIGNED_BYTE, raw);
	if (glGenerateMipmap)
		glGenerateMipmap(target);
	glFlush();
	// the content given straight to the gpu can't be read again: released by the garbage sweep, the texture would come back as
	// the grey stub
	if (type == "internalsrc:")
	{
		is_static = true;
		is_ready = true;
	}
	// the name may be a new one, and the unit active took the texture past the unit cache. this runs on the python upload
	// thread too (python.threadedupload), so the cache is only marked here: clearing it outright raced the drawing thread
	// filling it for a multi-bind, and an object got the texture of the one drawn before it for a frame
	invalidate_unit_cache();
}

namespace
{
// gl objects of an image uploaded by another thread that was never put in place
void delete_thread_upload(GLuint const Texture, GLsync const Fence)
{
	if (Fence != nullptr)
		glDeleteSync(Fence);
	glDeleteTextures(1, &Texture);
}
} // namespace

void opengl_texture::delete_thread_textures()
{
	std::scoped_lock lock{m_threaduploadmutex};
	for (auto const &spare : m_threadspares.TakeAll())
		delete_thread_upload(spare.id, spare.fence);
	if (m_threadupload.has_value())
		delete_thread_upload(m_threadupload->id, m_threadupload->fence);
	m_threadupload.reset();
	m_idfromthread = false;
}

void opengl_texture::upload_from_thread(size_t width, size_t height, const uint8_t *raw)
{
	// never the texture drawn from: it may be in use by the gpu for the drawing context, and writing it from here, with nothing
	// to order the two contexts, could leave it incomplete or half written for a frame
	std::optional<texture_thread_upload> spare;
	{
		std::scoped_lock lock{m_threaduploadmutex};
		spare = m_threadspares.Take();
	}
	if (spare.has_value() && spare->fence != nullptr)
	{
		// what the drawing context drew with it comes first
		glWaitSync(spare->fence, 0, GL_TIMEOUT_IGNORED);
		glDeleteSync(spare->fence);
		spare->fence = nullptr;
	}
	if (spare.has_value() && (spare->width != width || spare->height != height))
	{
		glDeleteTextures(1, &spare->id);
		spare.reset();
	}

	texture_thread_upload upload;
	upload.width = width;
	upload.height = height;
	if (spare.has_value())
	{
		upload.id = spare->id;
		glBindTexture(target, upload.id);
		glTexSubImage2D(target, 0, 0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height), GL_RGBA, GL_UNSIGNED_BYTE, raw);
	}
	else
	{
		glGenTextures(1, &upload.id);
		glBindTexture(target, upload.id);
		set_filtering();
		glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap_mode_s);
		glTexParameteri(target, GL_TEXTURE_WRAP_T, wrap_mode_t);
		glTexImage2D(target, 0, GL_SRGB8_ALPHA8, static_cast<GLsizei>(width), static_cast<GLsizei>(height), 0, GL_RGBA, GL_UNSIGNED_BYTE, raw);
	}
	if (glGenerateMipmap)
		glGenerateMipmap(target);
	glBindTexture(target, 0);
	if (glFenceSync)
	{
		upload.fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
	}
	if (upload.fence == nullptr)
	{
		// no sync objects, or no fence made: the drawing context can only be sure of the image once the upload is done
		glFinish();
	}
	else
	{
		// the drawing context asks for the fence, which signals only once it is on its way to the gpu
		glFlush();
	}

	std::scoped_lock lock{m_threaduploadmutex};
	if (auto const superseded{std::exchange(m_threadupload, upload)}; superseded.has_value())
	{
		// the drawing thread didn't take it, so nothing drew from it: for a next image as well
		m_threadspares.Add(*superseded);
	}
}

bool opengl_texture::commit_thread_upload()
{
	texture_thread_upload upload;
	{
		std::scoped_lock lock{m_threaduploadmutex};
		if (false == m_threadupload.has_value())
			return true;
		// asked without waiting. the image goes in place only once the upload is done, so every context binding it after
		// has it whole: the extra viewports and the windows of python.displaywindows draw in contexts of their own
		if (m_threadupload->fence != nullptr)
		{
			// a failed query (GL_WAIT_FAILED) isn't asked again: the image would never go in place
			if (glClientWaitSync(m_threadupload->fence, 0, 0) == GL_TIMEOUT_EXPIRED)
				return false;
			glDeleteSync(m_threadupload->fence);
		}
		upload = *m_threadupload;
		m_threadupload.reset();
	}

	if (id != invalid_id && m_idfromthread)
	{
		// kept for a next image, once the gpu is done with what was drawn with it
		texture_thread_upload shown;
		shown.id = id;
		shown.width = data_width;
		shown.height = data_height;
		if (glFenceSync)
		{
			shown.fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
			// the worker waits for the fence in its own context, which can't send it to the gpu for this one (OpenGL 4.6, 4.1.2)
			glFlush();
		}
		std::scoped_lock lock{m_threaduploadmutex};
		m_threadspares.Add(shown);
	}
	else if (id != invalid_id)
	{
		glDeleteTextures(1, &id);
	}
	id = upload.id;
	m_idfromthread = true;
	data_width = static_cast<unsigned int>(upload.width);
	data_height = static_cast<unsigned int>(upload.height);
	data_format = GL_SRGB8_ALPHA8;
	data_components = GL_RGBA;
	if (type == "internalsrc:")
	{
		is_static = true;
		is_ready = true;
	}
	// the name deleted may come back for another texture, and a deleted texture isn't bound any more
	for (auto &unit : units)
		unit = -1;
	return true;
}

void
texture_source::make_request() {

    auto const components { Split( name, '?' ) };
    if( components.front().ends_with( ".lua" ) || components.front().ends_with( ".wasm" ) ) {
        // script destination signs are drawn by the vehicles showing them (script_screen_queue)
        return;
    }

	auto dictionary = std::make_shared<dictionary_source>( components.back() );

	auto rt = std::make_shared<python_rt>();
	rt->shared_tex = this;

	Application.request( { ToLower( components.front() ), dictionary, rt } );
}

DDCOLORKEY texture_source::deserialize_ddck(std::istream &s)
{
	DDCOLORKEY ddck;

	ddck.dwColorSpaceLowValue = sn_utils::ld_uint32(s);
	ddck.dwColorSpaceHighValue = sn_utils::ld_uint32(s);

	return ddck;
}

DDPIXELFORMAT texture_source::deserialize_ddpf(std::istream &s)
{
	DDPIXELFORMAT ddpf;

	ddpf.dwSize = sn_utils::ld_uint32(s);
	ddpf.dwFlags = sn_utils::ld_uint32(s);
	ddpf.dwFourCC = sn_utils::ld_uint32(s);
	ddpf.dwRGBBitCount = sn_utils::ld_uint32(s);
	ddpf.dwRBitMask = sn_utils::ld_uint32(s);
	ddpf.dwGBitMask = sn_utils::ld_uint32(s);
	ddpf.dwBBitMask = sn_utils::ld_uint32(s);
	ddpf.dwRGBAlphaBitMask = sn_utils::ld_uint32(s);

	return ddpf;
}

DDSCAPS2 texture_source::deserialize_ddscaps(std::istream &s)
{
	DDSCAPS2 ddsc;

	ddsc.dwCaps = sn_utils::ld_uint32(s);
	ddsc.dwCaps2 = sn_utils::ld_uint32(s);
	ddsc.dwCaps3 = sn_utils::ld_uint32(s);
	ddsc.dwCaps4 = sn_utils::ld_uint32(s);

	return ddsc;
}

DDSURFACEDESC2 texture_source::deserialize_ddsd(std::istream &s)
{
	DDSURFACEDESC2 ddsd;

	ddsd.dwSize = sn_utils::ld_uint32(s);
	ddsd.dwFlags = sn_utils::ld_uint32(s);
	ddsd.dwHeight = sn_utils::ld_uint32(s);
	ddsd.dwWidth = sn_utils::ld_uint32(s);
	ddsd.lPitch = sn_utils::ld_uint32(s);
	ddsd.dwBackBufferCount = sn_utils::ld_uint32(s);
	ddsd.dwMipMapCount = sn_utils::ld_uint32(s);
	ddsd.dwAlphaBitDepth = sn_utils::ld_uint32(s);
	ddsd.dwReserved = sn_utils::ld_uint32(s);
	sn_utils::ld_uint32(s);
	ddsd.lpSurface = nullptr;
	ddsd.ddckCKDestOverlay = deserialize_ddck(s);
	ddsd.ddckCKDestBlt = deserialize_ddck(s);
	ddsd.ddckCKSrcOverlay = deserialize_ddck(s);
	ddsd.ddckCKSrcBlt = deserialize_ddck(s);
	ddsd.ddpfPixelFormat = deserialize_ddpf(s);
	ddsd.ddsCaps = deserialize_ddscaps(s);
	ddsd.dwTextureStage = sn_utils::ld_uint32(s);

	return ddsd;
}

namespace {

// the number of mipmap levels of a block compressed texture the given data holds whole, from its largest level on
unsigned int dds_levels_held( std::size_t const Datasize, unsigned int Width, unsigned int Height, int const Blocksize ) {
    std::size_t used { 0 };
    unsigned int levels { 0 };
    while( levels < 32 ) {
        auto const level { std::size_t( ( std::max( Width, 4u ) + 3 ) / 4 ) * ( ( std::max( Height, 4u ) + 3 ) / 4 ) * Blocksize };
        if( used + level > Datasize ) { break; }
        used += level;
        ++levels;
        Width = std::max( Width / 2, 1u );
        Height = std::max( Height / 2, 1u );
    }
    return levels;
}

// the compressed format of a dds file by the code of its header, and that of the dx10 one; 0 for one not supported.
// the loader supports the compressed formats DXT1, DXT3, DXT5 and BC7
GLint dds_format( std::uint32_t const Fourcc, std::uint32_t const Dxgiformat ) {

    switch( Fourcc ) {
        case FOURCC_DXT1: {
            // DXT1's compression ratio is 8:1
            return GL_COMPRESSED_RGBA_S3TC_DXT1_EXT;
        }
        case FOURCC_DXT3: {
            // DXT3's compression ratio is 4:1
            return GL_COMPRESSED_RGBA_S3TC_DXT3_EXT;
        }
        case FOURCC_DXT5: {
            // DXT5's compression ratio is 4:1
            return GL_COMPRESSED_RGBA_S3TC_DXT5_EXT;
        }
        case FOURCC_DX10: {
            // BC7's compression ratio is 4:1. srgb is picked by the material, same as for DXTn
            auto const bc7 {
                ( Dxgiformat == dxgi_format_bc7_typeless )
             || ( Dxgiformat == dxgi_format_bc7_unorm )
             || ( Dxgiformat == dxgi_format_bc7_unorm_srgb ) };
            return bc7 ? GL_COMPRESSED_RGBA_BPTC_UNORM : 0;
        }
        default: {
            return 0;
        }
    }
}

} // namespace

void
texture_source::load_DDS() {

    std::ifstream file( FileOnDisk( name + type ), std::ios::binary | std::ios::ate ); file.unsetf( std::ios::skipws );
    auto filesize = static_cast<size_t>(file.tellg());   // ios::ate already positioned us at the end of the file
    file.seekg( 0, std::ios::beg ); // rewind the caret afterwards

    std::array<char, 4> filecode {};
    file.read(filecode.data(), filecode.size());
    filesize -= 4;

    if( std::string_view( filecode.data(), filecode.size() ) != "DDS " )
    {
        data_state = resource_state::failed;
        return;
    }

	DDSURFACEDESC2 ddsd = deserialize_ddsd(file);
	filesize -= 124;
    if( !file ) {
        // a file shorter than its header: what's left of the size is no size
        WriteLog( "Bad texture: file \"" + name + "\" is malformed and holds no texture data.", logtype::texture );
        data_state = resource_state::failed;
        return;
    }

    // formats without a legacy fourcc code (BC7) are described by the dx10 extended header
    std::uint32_t dxgiformat { 0 };
    std::uint32_t alphamode { dds_alpha_mode_unknown };
    if( ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DX10 ) {
        dxgiformat = sn_utils::ld_uint32( file );
        sn_utils::ld_uint32( file ); // resource dimension
        sn_utils::ld_uint32( file ); // misc flags
        auto const arraysize { sn_utils::ld_uint32( file ) };
        alphamode = sn_utils::ld_uint32( file ) & 0x7; // misc flags 2, the lowest bits hold the alpha mode
        filesize -= 20;
        if( !file ) {
            WriteLog( "Bad texture: file \"" + name + "\" is malformed and holds no texture data.", logtype::texture );
            data_state = resource_state::failed;
            return;
        }
        if( arraysize > 1 ) {
            WriteLog( "Bad texture: texture arrays aren't supported, in file \"" + name + "\"", logtype::texture );
            data_state = resource_state::failed;
            return;
        }
    }

    auto const format { dds_format( ddsd.ddpfPixelFormat.dwFourCC, dxgiformat ) };
    if( format == 0 ) {
        data_state = resource_state::failed;
        return;
    }
    data_format = format;

    data_width = ddsd.dwWidth;
    data_height = ddsd.dwHeight;
    data_mapcount = ddsd.dwMipMapCount;

    int blockSize = data_format == GL_COMPRESSED_RGBA_S3TC_DXT1_EXT ? 8 : 16;
    std::size_t offset = 0;

    while( data_width > Global.CurrentMaxTextureSize || data_height > Global.CurrentMaxTextureSize ) {
        // pomijanie zbyt dużych mipmap, jeśli wymagane jest ograniczenie rozmiaru
        offset += std::size_t( ( data_width + 3 ) / 4 ) * ( ( data_height + 3 ) / 4 ) * blockSize;
        data_width /= 2;
        data_height /= 2;
        --data_mapcount;
        WriteLog( "Texture pixelcount exceeds specified limits, skipping mipmap level" );
    }

    full_width = 0;
    full_height = 0;
    if( data_mapcount > 1 ) {
        full_width = static_cast<int>( data_width );
        full_height = static_cast<int>( data_height );
    }
    for( auto level = 0; ( level < leftout ) && ( data_mapcount > 1 ); ++level ) {
        offset += std::size_t( ( data_width + 3 ) / 4 ) * ( ( data_height + 3 ) / 4 ) * blockSize;
        data_width = std::max( data_width / 2, 1u );
        data_height = std::max( data_height / 2, 1u );
        --data_mapcount;
    }

    if( data_mapcount <= 0 ) {
        // there's a chance we've discarded the provided mipmap(s) as too large
        WriteLog( "Texture \"" + name + "\" has no mipmaps which can fit currently set texture pixelcount limits." );
        data_state = resource_state::failed;
        return;
    }

    size_t datasize = ( offset < filesize ? filesize - offset : 0 );
    // the levels are read as many as the header says: those past the data of the file (one cut short, a header which lies)
    // would be read from past it
    data_mapcount = std::min( data_mapcount, dds_levels_held( datasize, data_width, data_height, blockSize ) );

    if( ( datasize == 0 ) || ( data_mapcount == 0 ) ) {
        // catch malformed .dds files
        WriteLog( "Bad texture: file \"" + name + "\" is malformed and holds no texture data.", logtype::texture );
        data_state = resource_state::failed;
        return;
    }
    // dds data with top-left origin is flipped block by block. BC7 blocks can't be flipped that way,
    // BC7 textures have to be stored with bottom-left origin regardless of the setting
    bool const flip { Global.dds_upper_origin && ( data_format != GL_COMPRESSED_RGBA_BPTC_UNORM ) };
    if( Global.dds_upper_origin && ( false == flip ) ) {
        WriteLog( "Warning: BC7 texture \"" + name + "\" can't be flipped for ddsupperorigin, it's loaded as stored", logtype::texture );
    }
    GLint const dxtcomponents { ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DXT1 ? GL_RGB : GL_RGBA };
    GLint const components { (
        data_format == GL_COMPRESSED_RGBA_BPTC_UNORM ?
            bc7_components( file, static_cast<std::streamoff>( file.tellg() ) + offset, datasize, data_width, data_height, data_mapcount, alphamode ) :
            dxtcomponents ) };

    if( true == describedOnly ) {
        data_components = components;
        data_state = resource_state::good;
        return;
    }
    // the data is read by a worker thread, everything else about the texture is known already
    request = std::make_shared<texture_request>();
    request->file = FileOnDisk( name + type );
    request->offset = static_cast<std::size_t>( file.tellg() ) + offset;
    request->size = datasize;
    request->flip = flip;
    request->fourcc = ddsd.ddpfPixelFormat.dwFourCC;
    request->width = data_width;
    request->height = data_height;
    request->mapcount = data_mapcount;
    request->blocksize = blockSize;
    data_components = components;
    data_state = resource_state::loading;
    // the data is read when it's going to be needed (prefetch()), or the first time the texture is
    // made: the data of textures nothing draws yet would take the memory for nothing. for the pictures of single models
    // it's read now, alongside the rest of the load, and taken over when the texture is made
    if( false == Global.gfx_texture_streaming ) {
        prefetch();
    }
}

// a khronos texture 2.0 file: the levels within maxtexturesize, unpacked (zstd) and with the bottom row first. the material
// decides between srgb and linear colour, as it does for the dds files
void
texture_source::load_KTX2() {

    auto const path { FileOnDisk( name + type ) };
    std::ifstream file( path, std::ios::binary );
    std::string error;
    auto image { ktx2::Parse( file, error ) };
    if( false == image.has_value() ) {
        ErrorLog( std::format( "Bad texture: \"{}{}\" can't be read: {}", name, type, error ), logtype::texture );
        data_state = resource_state::failed;
        return;
    }

    auto first { ktx2_first_level( *image ) };
    if( first == image->levels.size() ) {
        WriteLog( std::format( "Texture \"{}\" has no mipmaps which can fit currently set texture pixelcount limits.", name ) );
        data_state = resource_state::failed;
        return;
    }
    if( first > 0 ) {
        WriteLog( std::format( "Texture pixelcount exceeds specified limits, skipping {} mipmap level(s) of \"{}\"", first, name ), logtype::texture );
    }

    full_width = 0;
    full_height = 0;
    if( ktx2::IsCompressed( image->format ) && ( first + 1 < image->levels.size() ) ) {
        // of plain texels the largest level is the one the others are made of
        full_width = static_cast<int>( ktx2::LevelExtent( image->width, first ) );
        full_height = static_cast<int>( ktx2::LevelExtent( image->height, first ) );
        first = std::min( first + static_cast<std::size_t>( leftout ), image->levels.size() - 1 );
    }

    auto const layout { ktx2_layout_of( image->format ) };
    data_format = layout.format;
    data_width = ktx2::LevelExtent( image->width, first );
    data_height = ktx2::LevelExtent( image->height, first );
    // of plain texels only the largest level is taken, the gpu makes the rest as it does for the other image files
    auto const count { ktx2::IsCompressed( image->format ) ? image->levels.size() - first : std::size_t { 1 } };
    data_mapcount = static_cast<unsigned int>( count );
    data_components = (
        image->format == ktx2::Format::bc7 ?
            ktx2_bc7_components( file, *image, first ) :
            layout.components );

    // the data is kept with the bottom row first. the file states where its first row is, and one which doesn't is taken the way
    // the dds files are (ddsupperorigin)
    auto const topfirst { ( image->origin == ktx2::Origin::top ) || ( ( image->origin == ktx2::Origin::unstated ) && Global.dds_upper_origin ) };
    auto const flip { topfirst && ktx2::CanFlip( image->format ) };
    if( topfirst && ( false == flip ) ) {
        WriteLog( std::format( "Warning: BC6H/BC7 texture \"{}\" has its first row at the top and can't be flipped, it's loaded as stored", name ), logtype::texture );
    }

    if( true == describedOnly ) {
        data_state = resource_state::good;
        return;
    }
    // the levels are read and unpacked by a worker thread, everything else about the texture is known already: now, or when
    // they're needed (as the data of a dds file)
    request = std::make_shared<texture_request>();
    request->file = path;
    request->flip = flip;
    request->width = static_cast<int>( data_width );
    request->height = static_cast<int>( data_height );
    request->mapcount = static_cast<int>( count );
    request->firstlevel = first;
    request->ktx2image = std::move( image );
    data_state = resource_state::loading;
    if( false == Global.gfx_texture_streaming ) {
        prefetch();
    }
}

void
texture_source::load_TEX() {

    std::ifstream file( FileOnDisk( name + type ), std::ios::binary ); file.unsetf( std::ios::skipws );

    std::array<char, 5> head {}; // null-terminated
    file.read( head.data(), 4 );

    bool hasalpha;
    if( std::string_view( "RGB " ) == head.data() ) {
        hasalpha = false;
    }
    else if( std::string_view( "RGBA" ) == head.data() ) {
        hasalpha = true;
    }
    else {
        ErrorLog( "Bad texture: unrecognized TEX texture sub-format: " + std::string(head.data()), logtype::texture );
        data_state = resource_state::failed;
        return;
    }

    file.read( (char *)&data_width, sizeof( int ) );
    file.read( (char *)&data_height, sizeof( int ) );

    std::size_t datasize = data_width * data_height * ( hasalpha ? 4 : 3 );

    data.resize( datasize );
    file.read( reinterpret_cast<char *>( &data[0] ), datasize );

    // fill remaining data info
    if( true == hasalpha ) {

        data_format = GL_RGBA;
        data_components = GL_RGBA;
    }
    else {

        data_format = GL_RGB;
        data_components = GL_RGB;
    }
    data_mapcount = 1;
    data_state = resource_state::good;

    return;
}

// what the header of a tga file says of the texture, whose data a worker thread decodes (load_TGA()) alongside the rest of the load
void
texture_source::describe_TGA() {

    auto const path { FileOnDisk( name + type ) };
    if( true == describedOnly ) {
        // read whole, as the other files which aren't dds or ktx2
        load_TGA( path );
        return;
    }
    std::ifstream file( path, std::ios::binary );
    auto const header { tga::ReadHeader( file ) };
    if( false == header.has_value() ) {
        data_state = resource_state::failed;
        return;
    }
    auto width { header->width };
    auto height { header->height };
    // the size downsize() leaves, and the textures load_TGA() turns down
    auto const limit { static_cast<unsigned int>( max_size() ) };
    if( false == contains( traits, 'r' ) ) {
        while( ( width > limit || height > limit ) && ( width >= 2 ) && ( height >= 2 ) ) {
            width = ( width - width % 2 ) / 2;
            height = ( height - height % 2 ) / 2;
        }
        if( width > limit || height > limit ) {
            data_state = resource_state::failed;
            return;
        }
    }
    data_width = width;
    data_height = height;
    data_mapcount = 1;
    data_format = GL_BGRA;
    data_components = ( header->bytesPerPixel == 4 ? GL_RGBA : GL_RGB );

    request = std::make_shared<texture_request>();
    request->tga.decoded = true;
    request->file = path;
    request->tga.traits = traits;
    request->width = static_cast<int>( width );
    request->height = static_cast<int>( height );
    request->tga.maxsize = static_cast<int>( limit );
    data_state = resource_state::loading;
    if( false == CompressesTga() ) {
        prefetch();
    }
    // otherwise once it's known what the material takes of the texture (set_components_hint()), or when it's drawn or read ahead
}

void
texture_source::load_TGA( std::string const &Path ) {

    std::ifstream file( Path, std::ios::binary );
    auto const header { tga::ReadHeader( file ) };
    if( false == header.has_value() ) {
        data_state = resource_state::failed;
        return;
    }
    data_width = header->width;
    data_height = header->height;
    tga::ReadTexels( file, *header, data );

    if( header->topFirst ) {
        // normally origin is bottom-left
        // if byte 17 bit 5 is set, it is top-left and needs flip
        flip_vertical();
    }

    downsize( GL_BGRA );
    if( ( false == contains( traits, 'r' ) )
     && ( data_width > max_size() || data_height > max_size() ) ) {
        // for non-square textures there's currently possibility the scaling routine will have to abort
        // before it gets all work done
        data_state = resource_state::failed;
        return;
    }

    // TODO: add horizontal/vertical data flip, based on the descriptor (18th) header byte

    // fill remaining data info
    data_mapcount = 1;
    data_format = GL_BGRA;
    data_components =
        header->bytesPerPixel == 4 ? GL_RGBA : GL_RGB;
    data_state = resource_state::good;

    return;
}

bool
opengl_texture::bind(size_t unit) {

    if( false == is_ready
     && false == create() ) {
        return false;
    }

    sync_unit_cache();
    if (units[unit] == id)
        return true;
    glBindTextureUnit(unit, id);
    units[unit] = id;

    return true;
}

void
opengl_texture::unbind(size_t unit)
{
    glBindTextureUnit(unit, 0);
    units[unit] = 0;
}

void
opengl_texture::set_wrapping() const {

    ::glTexParameteri( target, GL_TEXTURE_WRAP_S, wrap_mode_s );
    ::glTexParameteri( target, GL_TEXTURE_WRAP_T, wrap_mode_t );
}

void
opengl_texture::make_rendertarget() {

    if( data_components == GL_DEPTH_COMPONENT ) {
        wrap_mode_s = GL_CLAMP_TO_BORDER;
        wrap_mode_t = GL_CLAMP_TO_BORDER;
        std::array<float, 4> const borderColor { 0.0f, 0.0f, 0.0f, 0.0f };
        glTexParameterfv( target, GL_TEXTURE_BORDER_COLOR, borderColor.data() );
    }
    glTexParameteri( target, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
    glTexParameteri( target, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
    set_wrapping();

    if( target == GL_TEXTURE_2D )
        glTexImage2D( target, 0, data_format, data_width, data_height, 0, data_components, GL_UNSIGNED_SHORT, nullptr );
    else if( target == GL_TEXTURE_2D_MULTISAMPLE )
        glTexImage2DMultisample( target, samples, data_format, data_width, data_height, GL_FALSE );
    else if( target == GL_TEXTURE_2D_ARRAY )
        glTexImage3D( target, 0, data_format, data_width, data_height, layers, 0, data_components, GL_UNSIGNED_SHORT, nullptr );
    else if( target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY )
        glTexImage3DMultisample( target, samples, data_format, data_width, data_height, layers, GL_FALSE );
}

GLint
opengl_texture::upload_format() {

    // data_format and data_type specifies how image is laid out in memory
    // data_components specifies what useful channels image contains
    // components_hint specifies what format we want to load

    // now map that mess into opengl internal format

    auto const precompressed { precompressed_formats.contains( data_format ) };

    if( !components_hint ) {
        components_hint = GL_SRGB_ALPHA;
    }

    auto const format { mapping[ precompressed ? data_format : data_components ][ components_hint ] };
    // a format the mapping doesn't start from goes as it is
    return ( ( format == 0 ) && precompressed ) ? data_format : format;
}

void
opengl_texture::upload_data() {

    set_wrapping();
    set_filtering();

    auto const internal_format { upload_format() };
    auto const blocksize_it { precompressed_formats.find( internal_format ) };

    int dataoffset = 0;
    int datawidth = data_width;
    int dataheight = data_height;
    for( int maplevel = 0; maplevel < data_mapcount; ++maplevel ) {

        if( blocksize_it != precompressed_formats.end() ) {
            // compressed dds formats
            const int datablocksize = blocksize_it->second;

            auto const datasize { (std::max(datawidth, 4) + 3) / 4 * ( ( std::max( dataheight, 4 ) + 3 ) / 4 ) * datablocksize };

            ::glCompressedTexImage2D(
                target, maplevel, internal_format,
                datawidth, dataheight, 0,
                datasize, (GLubyte *)&data[ dataoffset ] );

            dataoffset += datasize;
            datawidth = std::max( datawidth / 2, 1 );
            dataheight = std::max( dataheight / 2, 1 );
        }
        else {
            GLint compressed_format = drivercompressed_formats[internal_format];

            // uncompressed texture data. have the gfx card do the compression as it sees fit
            ::glTexImage2D(
                target, 0,
                ( Global.compress_tex && ( false == contains( traits, 'r' ) ) ) ? compressed_format : internal_format,
                data_width, data_height, 0,
                data_format, data_type, (GLubyte *)&data[ 0 ] );
        }
    }

    if( data_mapcount == 1 && glGenerateMipmap ) {
        glGenerateMipmap( target );
    }

    if( true == streamed() ) {
        // read from the file again when it's needed after a release
        data = std::vector<unsigned char>();
        data_state = resource_state::none;
    }
}

bool
opengl_texture::create( bool const Static ) {

    if( ( data_state == resource_state::none )
     && ( true == reload_on_use ) ) {
        // the data was dropped along with the gl texture when the texture was far away
        reload_on_use = false;
        load();
    }
    if( ( data_state == resource_state::loading )
     && ( request != nullptr ) ) {
        complete_data();
    }

    if( data_state != resource_state::good && !is_rendertarget ) {
        // don't bother until we have useful texture data
        // and it isn't rendertarget texture without loaded data
        return false;
    }

    if( is_bptc( data_format )
     && ( false == bptc_supported() ) ) {
        ErrorLog( std::format( "Bad texture: \"{}\" uses {} compression, which the graphics driver doesn't support", name, ( data_format == GL_COMPRESSED_RGBA_BPTC_UNORM ? "BC7" : "BC6H" ) ), logtype::texture );
        data = std::vector<unsigned char>();
        data_state = resource_state::failed;
        // NOTE: temporary workaround for texture assignment errors, same as in load()
        id = 0;
        return false;
    }

    // GE#663: consider creating and storing low-res version of the texture if it's ever unloaded from the gfx card,
    // as a placeholder until it can be loaded again
    if( id == -1 ) {

        ::glGenTextures( 1, &id );
        ::glBindTexture( target, id );

        // analyze specified texture traits
        for( auto const &trait : traits ) {

            switch( trait ) {

			    case 's': { wrap_mode_s = GL_CLAMP_TO_EDGE; break; }
			    case 't': { wrap_mode_t = GL_CLAMP_TO_EDGE; break; }
			    default: { break; } // the other traits aren't about the wrapping
            }
        }

        if( is_rendertarget ) {
            make_rendertarget();
        }
        else {
            upload_data();
        }

        if( type == "make:" ) {
            // for generated textures send a request to have the actual content of the texture generated
            make_request();
        }

        is_static = Static;

        is_ready = true;
    }

    return true;
}

// takes over the data read by a worker thread, waiting for it if needed
void
texture_source::complete_data( bool const Compress ) {

    if( request == nullptr ) { return; }

    // read right away if nothing asked for the data before
    if( false == request->submit.submitted ) {
        request->uncompressed = ( false == Compress );
    }
    prefetch();
    texture_loader::instance().wait( request, Compress );
    auto const completed { std::move( request ) };
    // in the order the textures are made, not the order the workers read them in
    LogRecorded( completed->logs );

    if( true == completed->failed ) {
        data_state = resource_state::failed;
        if( false == completed->error.empty() ) {
            ErrorLog( std::format( "Bad texture: \"{}{}\": {}", name, type, completed->error ), logtype::texture );
        }
        ErrorLog( "Bad texture: failed to load texture \"" + name + "\"" );
        // NOTE: temporary workaround for texture assignment errors, same as in load()
        on_failed();
        return;
    }
    if( completed->tga.decoded ) {
        convert_to_dds( *completed );
    }
    data.swap( completed->data );
    data_alphakept = completed->alphakept;
    if( completed->format != 0 ) {
        // the texels of a tga file made into a compressed format, with the mipmaps
        data_format = completed->format;
        data_mapcount = static_cast<unsigned int>( completed->mapcount );
    }
    data_state = resource_state::good;
    size = data.size() / 1024;
}

void
texture_source::convert_to_dds( texture_request const &Read ) const {

    // the rows of a dds file are read upside down with ddsupperorigin, which bc7 can't be
    if( ( false == WritesDds() ) || ( false == Global.compress_tex ) || Global.dds_upper_origin || contains( traits, 'r' ) ) { return; }

    auto const hint { ( components_hint != 0 ? components_hint : GL_SRGB_ALPHA ) };
    dds_conversion conversion;
    conversion.name = name;
    conversion.tga = Read.file;
    conversion.dds = Read.file.substr( 0, Read.file.size() - type.size() ) + ".dds";
    conversion.traits = traits;
    conversion.colour = ( hint == GL_SRGB_ALPHA ) || ( hint == GL_SRGB );
    texture_loader::instance().convert( std::move( conversion ) );
}

void
texture_source::describe_dds() {

    type = ".dds";
    describe_again();
}

void
texture_source::describe_again() {

    request.reset();
    data = std::vector<unsigned char>();
    data_state = resource_state::none;
    if( resident() ) {
        load();
        prefetch();
    }
    else {
        // read when it's needed
        reload_on_use = true;
    }
}

// has a worker thread read the data of the texture, if it's waiting for that. Origin: the camera, for data read ahead of it
void
texture_source::prefetch( glm::dvec3 const *Origin ) {

    if( ( request == nullptr )
     && ( false == resident() )
     && ( data_state == resource_state::none )
     && ( true == reload_on_use )
     && ( true == streamed() ) ) {
        // the data went with the gl texture, it's read from the file again
        reload_on_use = false;
        load();
    }
    if( ( request == nullptr ) || ( true == request->submit.submitted ) ) { return; }
    if( ( Origin != nullptr ) && ( true == request->submit.undrawn ) ) { return; }

    if( request->tga.decoded ) {
        // what the material takes of the texture is known by now. only the colours are compressed: the blocks show on normal maps
        // and the other maps of values
        auto const hint { ( components_hint != 0 ? components_hint : GL_SRGB_ALPHA ) };
        auto const colour { ( hint == GL_SRGB_ALPHA ) || ( hint == GL_SRGB ) };
        request->compress = ( ( false == contains( traits, 'r' ) ) && colour && CompressesTga() && ( false == request->uncompressed ) );
        request->srgb = colour;
        request->alphaIgnored = ( hint == GL_SRGB );
    }
    request->submit.submitted = true;
    request->submit.time = std::chrono::steady_clock::now();
    request->submit.ahead = ( Origin != nullptr );
    if( Origin != nullptr ) {
        request->submit.origin = *Origin;
    }
    texture_loader::instance().submit( request );
}

bool
texture_source::being_read() const {

    return ( ( request != nullptr ) && request->submit.submitted && ( false == texture_loader::instance().is_read( *request ) ) );
}

// the data of the texture is read from its file by worker threads when it's needed, and not kept
// after the upload: it can be read again
bool
texture_source::streamed() const {

    return ( ( true == Global.gfx_texture_streaming )
          && ( ( type == ".dds" ) || ( type == ".ktx2" ) )
          && ( false == is_rendertarget ) );
}

bool
texture_source::read_again() {

    return ( std::exchange( drawninto, false ) || streamed() );
}

bool
opengl_texture::TakeDds() {

    if( false == resident() ) {
        // let go of since: read from the dds file when it's needed
        drop_dds();
        return true;
    }
    if( false == m_takingdds ) {
        if( type == ".dds" ) { return true; }
        m_takingdds = true;
        describe_dds();
    }
    if( data_state == resource_state::loading ) {
        // asks again if the data was given back meanwhile
        prefetch();
        if( ( request != nullptr ) && ( false == texture_loader::instance().is_read( *request ) ) ) { return false; }
        complete_data();
    }
    if( data_state != resource_state::good ) {
        // the file can't be used after all
        drop_dds();
        return true;
    }
    send_dds();
    if( m_ddslevel < static_cast<int>( data_mapcount ) ) { return false; }

    ::glDeleteTextures( 1, &id );
    id = std::exchange( m_ddsid, 0 );
    drop_dds();
    if( true == streamed() ) {
        // read from the file again when it's needed after a release
        data = std::vector<unsigned char>();
        data_state = resource_state::none;
    }
    return true;
}

void
opengl_texture::send_dds() {

    auto const format { upload_format() };
    if( m_ddsid == 0 ) {
        ::glGenTextures( 1, &m_ddsid );
        ::glBindTexture( target, m_ddsid );
        set_wrapping();
        set_filtering();
        ::glTexStorage2D( target, static_cast<GLsizei>( data_mapcount ), format, static_cast<GLsizei>( data_width ), static_cast<GLsizei>( data_height ) );
    }
    else {
        ::glBindTexture( target, m_ddsid );
    }
    // what a frame sends of it: a large texture sent at once would hold the frame back
    int left { 1024 * 1024 };
    auto const blocksize { precompressed_formats[ format ] };
    while( ( left > 0 ) && ( m_ddslevel < static_cast<int>( data_mapcount ) ) ) {
        auto const width { std::max( static_cast<int>( data_width ) >> m_ddslevel, 1 ) };
        auto const height { std::max( static_cast<int>( data_height ) >> m_ddslevel, 1 ) };
        auto const rowsize { ( width + 3 ) / 4 * blocksize };
        auto const rows { ( height + 3 ) / 4 };
        auto const count { std::clamp( left / rowsize, 1, rows - m_ddsrow ) };
        auto const top { m_ddsrow * 4 };
        ::glCompressedTexSubImage2D(
            target, m_ddslevel,
            0, top, width, std::min( count * 4, height - top ),
            format, count * rowsize, &data[ m_ddsoffset ] );
        left -= count * rowsize;
        m_ddsoffset += static_cast<std::size_t>( count ) * rowsize;
        m_ddsrow += count;
        if( m_ddsrow == rows ) {
            m_ddsrow = 0;
            ++m_ddslevel;
        }
    }
}

void
opengl_texture::drop_dds() {

    if( m_ddsid != 0 ) {
        ::glDeleteTextures( 1, &m_ddsid );
    }
    m_ddsid = 0;
    m_ddslevel = 0;
    m_ddsrow = 0;
    m_ddsoffset = 0;
    m_takingdds = false;
}

// releases resources allocated on the opengl end
void
opengl_texture::release() {

    if( id == -1 ) { return; }
    if( kept() ) { return; }

    if( true == read_again() ) {
        // no copy of the data is kept, it's read from the file again when the texture is needed (prefetch(), create())
        data = std::vector<unsigned char>();
        data_state = resource_state::none;
        reload_on_use = true;
    }
    // release opengl resources
    drop_dds();
    ::glDeleteTextures( 1, &id );
    id = -1;
    is_ready = false;

    return;
}

void
opengl_texture::alloc_rendertarget( GLint format, GLint components, int width, int height, int l, int s, GLint wrap ) {

    data_width = width;
    data_height = height;
    data_format = format;
    data_components = components;
    data_mapcount = 1;
    is_rendertarget = true;
    wrap_mode_s = wrap;
    wrap_mode_t = wrap;
    samples = s;
    layers = l;
    if( layers > 1 ) {
        target = samples > 1 ? GL_TEXTURE_2D_MULTISAMPLE_ARRAY : GL_TEXTURE_2D_ARRAY;
    }
    else {
        target = samples > 1 ? GL_TEXTURE_2D_MULTISAMPLE : GL_TEXTURE_2D;
    }
    create();
}

void
texture_source::set_components_hint( GLint hint ) {

    components_hint = hint;
    if( CompressesTga() && ( false == busy() ) && ( request != nullptr ) && request->tga.decoded ) {
        // the data waited for the hint (describe_TGA()). a thread making the texture has asked for it already, and takes the request over
        prefetch();
    }
}

void
opengl_texture::reset_unit_cache() {

    for( auto &unit : units ) {
        unit = 0;
    }
    m_activeunit = -1;
}

void
opengl_texture::invalidate_unit_cache() {

    m_unitcachestale.store( true );
}

void
opengl_texture::sync_unit_cache() {

    // a plain load first: bind() calls this for every texture, and a read-modify-write each time would cost more
    if( ( false == m_unitcachestale.load() )
     || ( false == m_unitcachestale.exchange( false ) ) ) {
        return;
    }
    for( auto &unit : units ) {
        unit = -1;
    }
}

void
opengl_texture::set_filtering() const
{
    // default texture mode
    ::glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
    ::glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR );

    if (Global.AnisotropicFiltering >= 0) {
        // anisotropic filtering
        ::glTexParameterf( GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY, Global.AnisotropicFiltering );
    }
}

int
texture_source::max_size() const {
    return maxsize > 0 ? maxsize : Global.CurrentMaxTextureSize;
}

void
texture_source::downsize( GLuint const Format ) {

    if( contains( traits, 'r' ) ) {
        // raw data (trait r: the frames of the animations baked into textures, mat_vat): never scaled down
        return;
    }
    while( data_width > max_size() || data_height > max_size() ) {
        // scale down the base texture, if it's larger than allowed maximum
        // NOTE: scaling is uniform along both axes, meaning non-square textures can drop below the maximum
        // GE#663: replace with proper scaling function once we have image middleware in place
        if( data_width < 2 || data_height < 2 ) {
            // can't go any smaller
            break;
        }

        WriteLog( "Texture pixelcount exceeds specified limits, downsampling data" );
        // trim potential odd texture sizes; the rows of the data keep their length
        std::size_t const rowlength { data_width };
        data_width  -= data_width % 2;
        data_height -= data_height % 2;
        switch( Format ) {

            case GL_RGB:  { downsample< glm::tvec3<std::uint8_t> >( data_width, data_height, rowlength, data.data() ); break; }
            case GL_BGRA:
            case GL_RGBA: { downsample< glm::tvec4<std::uint8_t> >( data_width, data_height, rowlength, data.data() ); break; }
            default:      { break; }
        }
        data_width /= 2;
        data_height /= 2;
        data.resize( data.size() / 4 ); // not strictly needed, but, eh
    }
}

void
texture_source::flip_vertical() {

    auto const swapsize { data_width * 4 };
    auto destination { data.begin() + ( data_height - 1 ) * swapsize };
    auto sampler { data.begin() };

    for( auto row = 0; row < data_height / 2; ++row ) {

        std::swap_ranges( sampler, sampler + swapsize, destination );
        sampler += swapsize;
        destination -= swapsize;
    }
}

void
texture_manager::unit( GLint const Textureunit ) const {

    if( opengl_texture::m_activeunit == Textureunit ) { return; }

    opengl_texture::m_activeunit = Textureunit;
    ::glActiveTexture( GL_TEXTURE0 + Textureunit );
}

// ustalenie numeru tekstury, wczytanie jeśli jeszcze takiej nie było
texture_handle
texture_bank::create( std::string Filename, bool const Loadnow, GLint Formathint ) {

    if( contains( Filename, '|' ) ) {
        Filename.erase( Filename.find( '|' ) ); // po | może być nazwa kolejnej tekstury
    }

    std::pair<std::string, std::string> locator; // resource name, resource type
    std::string traits;

    // discern textures generated by a script
    // TBD: support file: for file resources?
    auto const isgenerated { Filename.find( "make:" ) == 0 };
    auto const isinternalsrc { Filename.find( "internal_src:" ) == 0 };
    // process supplied resource name
    if( isgenerated || isinternalsrc ) {
        // generated resource
        // scheme:(user@)path?query

        // remove scheme indicator
        Filename.erase( 0, Filename.find( ':' ) + 1 );
        // GE#663: extract traits specification from the query
        // clean up slashes
        erase_leading_slashes( Filename );
    }
    else {
        // regular file resource
        // (filepath/)(#)filename.extension(:traits)

        // extract trait specifications
        if(auto const traitpos = Filename.rfind( ':' ); traitpos != std::string::npos ) {
            // po dwukropku mogą być podane dodatkowe informacje niebędące nazwą tekstury
            if( Filename.size() > traitpos + 1 ) {
                traits = Filename.substr( traitpos + 1 );
            }
            Filename.erase( traitpos );
        }
        // potentially trim file type indicator since we check for multiple types
        erase_extension( Filename );
        // clean up slashes
        erase_leading_slashes( Filename );
        Filename = ToLower( Filename );
        // temporary code for legacy assets -- textures with names beginning with # are to be sharpened
        if( Filename.starts_with("#") || contains( Filename, "/#" ) ) {
            traits += '#';
        }
    }
    // try to locate requested texture in the databank
    if(auto const lookup { find_in_databank( Filename, traits ) }; lookup != npos ) {
        return lookup;
    }
    // if the lookup fails...
    if( isgenerated ) {
        // GE#663: verify presence of the generator script
        locator.first = Filename;
        locator.second = "make:";
    }
    else if ( isinternalsrc ) {
        locator.first = Filename;
        locator.second = "internalsrc:";
    }
    else {
        // ...for file resources check if it's on disk
        locator = find_on_disk( Filename );
        if( true == locator.first.empty() ) {
            // there's nothing matching in the databank nor on the disk, report failure
            ErrorLog( "Bad file: failed to locate texture file \"" + Filename + "\"", logtype::file );
            return npos;
        }
    }

    auto texture = m_make();
    texture->name = locator.first;
    texture->type = locator.second;
    texture->traits = traits;
    texture->components_hint = Formathint;
    auto const textureindex = (texture_handle)m_textures.size();
    m_textures.emplace_back( std::move( texture ), std::chrono::steady_clock::time_point() );
    m_texturemappings.add( locator.first, traits, textureindex );

    WriteLog( "Created texture object for \"" + locator.first + "\"", logtype::texture );

    if( true == Loadnow ) {

        texture_bank::texture( textureindex ).load();
#ifndef EU07_DEFERRED_TEXTURE_UPLOAD
        texture_bank::texture( textureindex ).create();
        // texture creation binds a different texture, force a re-bind on next use
        m_activetexture = -1;
#endif
    }

    return textureindex;
};

void
texture_manager::bind( std::size_t const Unit, texture_handle const Texture ) {

    if( Unit == -1 ) { return; } // no texture unit, nothing to bind the texture to

    if (Texture != null_handle)
        mark_as_used(Texture).bind(Unit);
    else
        opengl_texture::unbind(Unit);
}

texture_source &
texture_bank::mark_as_used(const texture_handle Texture) {

    auto &[ texture, timestamp ] = m_textures[ Texture ];
    timestamp = m_garbagecollector.timestamp();
    return *texture;
}

void
texture_bank::delete_textures() {
    for( auto const &[ texture, timestamp ] : m_textures ) {
        // usunięcie wszyskich tekstur (bez usuwania struktury)
        texture->destroy();
    }
    m_textures.clear();
}

void
opengl_texture::destroy() {

    drop_dds();
    delete_thread_textures();
    if( id > 0
     && id != -1 ) {
        ::glDeleteTextures( 1, &id );
    }
}

void
opengl_texture::unload_object() {

    drop_dds();
    delete_thread_textures();
    if( ( id != invalid_id ) && ( id != 0 ) ) {
        ::glDeleteTextures( 1, &id );
    }
    id = invalid_id;
    is_ready = false;
}

void
opengl_texture::on_failed() {

    // the texture shown stays when it's only the dds file to take its place which can't be read
    if( m_takingdds ) { return; }
    // NOTE: temporary workaround for texture assignment errors: the texture counts as made, with no gl texture
    id = 0;
}

// keeps a texture of something within reach of the camera
void
texture_bank::mark_as_needed( texture_handle const Texture, glm::dvec3 const &Origin ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_textures.size() ) ) ) {
        return;
    }
    if( m_neededtimes.size() < m_textures.size() ) {
        m_neededtimes.resize( m_textures.size() );
    }
    m_neededtimes[ Texture ] = resource_timestamp::clock::now();
    // one made by another thread of the renderer is past waiting for its data, which that thread takes over
    if( auto &texture { *m_textures[ Texture ].first }; ( false == texture.busy() )
     && ( true == texture.reload_on_use ) ) {
        // what was let go of is within reach again: read before it's drawn
        texture.prefetch( &Origin );
    }
}

void
texture_bank::unload( texture_handle const Texture, bool const Drawn ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_textures.size() ) ) ) {
        return;
    }
    auto const &[ source, timestamp ] { m_textures[ Texture ] };
    auto &texture { *source };
    if( ( ( false == Drawn ) && ( timestamp != resource_timestamp() ) )
     || ( true == texture.busy() ) // another thread of the renderer makes it
     || ( ( true == texture.resident() ) && ( texture.get_id() == 0 ) ) // failed to load
     || ( true == texture.kept() )
     || ( true == texture.is_rendertarget )
     || ( texture.type == "make:" )
     || ( texture.type == "internalsrc:" ) ) {
        return;
    }
    if( ( texture.data_state == resource_state::loading )
     && ( texture.request != nullptr ) ) {
        // read by a worker thread: taken over first, to be dropped with the rest
        texture.complete_data();
        if( texture.data_state == resource_state::failed ) {
            return;
        }
    }
    auto const created { texture.resident() };
    if( ( false == created )
     && ( texture.data_state != resource_state::good ) ) {
        // nothing read nor made, e.g. the textures of a material asked for without loading
        return;
    }
    if( true == created ) {
        texture.unload_object();
        // the released names can be given to new textures, the unit cache can't trust them
        released();
    }
    texture.data = std::vector<unsigned char>();
    texture.data_state = resource_state::none;
    texture.reload_on_use = true;
}

// releases the textures unused the longest
memory_count
texture_bank::release_longest_unused( std::uint64_t const Bytes, std::chrono::steady_clock::duration const Idle ) {

    // the textures used since the last call have the time it left, or a later one, however long ago that was: they are in use
    auto const now { std::exchange( m_usetime, resource_timestamp::clock::now() ) };
    m_garbagecollector.refresh();
    memory_count result;
    if( Bytes == 0 ) {
        return result;
    }
    std::vector<gfx::UnusedResource> unused;
    for( std::size_t index = 1; index < m_textures.size(); ++index ) {
        auto const &[ source, timestamp ] { m_textures[ index ] };
        if( auto const ofscene { ( index < m_neededtimes.size() ) && ( m_neededtimes[ index ] != resource_timestamp() ) };
            ( ( timestamp == resource_timestamp() ) && ( false == ofscene ) ) // drawn by nothing which marks it
         || ( true == source->busy() )
         || ( false == source->releasable() ) ) {
            continue;
        }
        // within reach or not: what isn't in view goes before what is
        if( timestamp >= now ) { continue; }
        unused.emplace_back( index, static_cast<std::uint64_t>( source->size ) * 1024, now - timestamp );
    }
    for( auto const index : gfx::LongestUnused( std::move( unused ), Bytes, Idle ) ) {
        auto &texture { *m_textures[ index ].first };
        texture.release();
        // without a copy of the data kept it has to be read again
        texture.reload_on_use = ( texture.data_state == resource_state::none );
        ++result.count;
        result.bytes += static_cast<std::uint64_t>( texture.size ) * 1024;
    }
    if( result.count > 0 ) {
        released();
    }
    return result;
}

// performs a resource sweep
void
texture_bank::update() {

    auto releasecount { m_garbagecollector.sweep() };
    // what the camera left behind goes much sooner. one within reach which the camera doesn't look at stays, or it would be drawn
    // white for a moment when the camera turns to it
    auto const now { resource_timestamp::clock::now() };
    for( std::size_t index = 1; index < m_neededtimes.size(); ++index ) {
        auto const &[ source, timestamp ] { m_textures[ index ] };
        if( ( false == gfx::LeftBehind( m_neededtimes[ index ], timestamp, now ) )
         || ( true == source->busy() )
         || ( false == source->releasable() ) ) {
            continue;
        }
        source->release();
        source->reload_on_use = ( source->data_state == resource_state::none );
        ++releasecount;
    }
    if( releasecount > 0 ) {
        released();
    }
}

void
texture_bank::mark_levels( texture_handle const Texture, std::optional<gfx::TextureSpan> const &Span ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_textures.size() ) ) ) {
        return;
    }
    if( m_needs.size() < m_textures.size() ) {
        m_needs.resize( m_textures.size() );
    }
    auto &need { m_needs[ Texture ] };
    need.told = true;
    if( false == Span.has_value() ) {
        need.whole = true;
        return;
    }
    need.now.Widen( *Span );
}

std::optional<int>
texture_bank::spare_levels( texture_source const &Texture, level_need const &Need, float const Pixels ) {

    if( Need.whole || Need.wholebefore ) { return 0; }
    if( ( false == Need.told ) && ( false == Need.toldbefore ) ) { return std::nullopt; }
    auto span { Need.now };
    span.Widen( Need.before );
    return gfx::SpareTextureLevels( Texture.full_width, Texture.full_height, span.Scaled( Pixels ) );
}

// the needs told of so far become those before, and the new ones are gathered from nothing
void
texture_bank::turn_needs() {

    for( auto &need : m_needs ) {
        need.before = std::exchange( need.now, {} );
        need.toldbefore = std::exchange( need.told, false );
        need.wholebefore = std::exchange( need.whole, false );
    }
}

void
texture_bank::fit_first_levels( texture_handle const Texture ) {

    auto &texture { *m_textures[ Texture ].first };
    if( ( m_pixels <= 0.f )
     || ( static_cast<std::size_t>( Texture ) >= m_needs.size() )
     || ( true == texture.resident() )
     || ( false == texture.streamed() )
     || ( ( texture.request != nullptr ) && texture.request->submit.submitted ) ) {
        return;
    }
    auto const spare { spare_levels( texture, m_needs[ Texture ], m_pixels ) };
    if( ( false == spare.has_value() ) || ( *spare == texture.leftout ) ) { return; }
    texture.leftout = *spare;
    if( texture.request != nullptr ) {
        texture.describe_again();
    }
}

void
texture_bank::fit_levels( float const Pixels ) {

    // longer than needed_interval, so that what is within reach told of its needs in it
    auto constexpr spanoftime { std::chrono::seconds { 15 } };
    auto constexpr interval { std::chrono::milliseconds { 50 } };
    auto constexpr patience { std::chrono::seconds { 2 } }; // before one which didn't get its levels is tried again
    std::size_t constexpr atonce { 16 };
    auto const now { resource_timestamp::clock::now() };
    m_pixels = Pixels;
    if( now - m_levelsfitted < interval ) { return; }
    m_levelsfitted = now;
    std::vector<std::pair<texture_handle, int>> larger;
    std::vector<std::pair<texture_handle, int>> smaller;
    std::size_t changing { 0 };
    for( std::size_t index = 1; index < m_needs.size(); ++index ) {
        auto const &source { *m_textures[ index ].first };
        auto const &need { m_needs[ index ] };
        if( source.busy() ) {
            changing += ( now - need.changed < patience ? 1 : 0 );
            continue;
        }
        if( ( false == source.resident() ) || ( false == source.streamed() ) || ( source.made_width() == 0 ) || source.drawninto || ( false == source.keeper.expired() )
         || ( now - need.changed < patience ) ) {
            continue;
        }
        auto const spare { spare_levels( source, need, Pixels ) };
        if( false == spare.has_value() ) { continue; }
        auto const width { std::max( source.full_width >> *spare, 1 ) };
        if( width > source.made_width() ) {
            larger.emplace_back( static_cast<texture_handle>( index ), *spare );
        }
        else if( ( width < source.made_width() ) && ( *spare > source.leftout ) && need.toldbefore ) {
            smaller.emplace_back( static_cast<texture_handle>( index ), *spare );
        }
    }
    // those which are short of detail go before those which have too much, and the ones which are the most short of it first
    std::ranges::sort( larger, std::ranges::greater {}, [ this ]( auto const &Change ) { return m_textures[ Change.first ].first->leftout - Change.second; } );
    larger.insert( larger.end(), smaller.begin(), smaller.end() );
    for( auto const &[ texture, levels ] : larger ) {
        if( changing >= atonce ) { break; }
        m_needs[ texture ].changed = now;
        changing += ( m_textures[ texture ].first->ChangeLevels( levels ) ? 1 : 0 );
    }
    if( now - m_needsturned >= spanoftime ) {
        m_needsturned = now;
        turn_needs();
    }
}

void
texture_bank::take_dds_files() {

    std::ranges::move( texture_loader::instance().converted(), std::back_inserter( m_ddsmade ) );
    if( m_ddsmade.empty() ) { return; }
    if( take_dds_file( m_ddsmade.front() ) ) {
        m_ddsmade.erase( m_ddsmade.begin() );
    }
    released();
}

bool
texture_bank::take_dds_file( std::string_view const Name ) const {

    auto taken { true };
    for( auto const &[ source, timestamp ] : m_textures ) {
        if( ( source == nullptr ) || ( source->name != Name ) ) { continue; }
        if( source->busy() ) {
            taken = false;
            continue;
        }
        auto const tga { source->type == ".tga" };
        if( ( false == tga ) && ( source->type != ".dds" ) ) { continue; }
        if( source->resident() ) {
            // one drawn into, or kept for that, holds more than its file does; one which failed has nothing to replace
            if( ( source->get_id() != 0 ) && ( false == source->drawninto ) && source->keeper.expired() ) {
                taken = source->TakeDds() && taken;
            }
        }
        else if( tga && ( source->data_state != resource_state::failed ) ) {
            source->describe_dds();
        }
    }
    return taken;
}

void
texture_manager::released() {

    for( auto &unit : opengl_texture::units ) {
        unit = -1;
    }
}

// what the textures keep in memory, for the debug panel
texture_bank::memory_data
texture_bank::memory() const {

    memory_data result;
    for( auto const &[ texture, timestamp ] : m_textures ) {
        if( texture == nullptr ) { continue; }
        // made by another thread at the moment
        if( texture->busy() ) { continue; }
        if( false == texture->data.empty() ) {
            ++result.cpu.count;
            result.cpu.bytes += memory_of( texture->data );
        }
        if( true == texture->resident() ) {
            ++result.gpu.count;
            result.gpu.bytes += static_cast<std::uint64_t>( texture->size ) * 1024;
        }
        if( texture->request != nullptr ) {
            auto const &request { *texture->request };
            if( false == request.submit.submitted ) {
                ++result.waiting;
            }
            else if( auto const size { texture_loader::instance().read_size( request ) }; size > 0 ) {
                ++result.readahead.count;
                result.readahead.bytes += size;
            }
            else {
                ++result.reading;
            }
        }
    }
    return result;
}

// has the data of a texture read, if it's waiting for that
void
texture_bank::prefetch( texture_handle const Texture, glm::dvec3 const &Origin ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_textures.size() ) ) ) {
        return;
    }
    mark_as_needed( Texture, Origin );
    if( auto &texture { *m_textures[ Texture ].first }; false == texture.busy() ) {
        fit_first_levels( Texture );
        texture.prefetch( &Origin );
    }
}

// gives back the data read for textures which nothing drew within the specified time since it was asked for, or read ahead of the
// camera which went farther than the specified distance from there since. it's read again when a texture is needed
std::size_t
texture_bank::drop_read_ahead( std::chrono::steady_clock::duration const Age, glm::dvec3 const &Camera, double const Distance ) const {

    auto const now { std::chrono::steady_clock::now() };
    std::size_t count { 0 };
    for( auto const &[ texture, timestamp ] : m_textures ) {
        if( ( texture == nullptr )
         || ( true == texture->busy() ) // another thread of the renderer takes the data over (complete_data())
         || ( texture->request == nullptr ) ) {
            continue;
        }
        auto &request { *texture->request };
        if( false == request.submit.submitted ) {
            continue;
        }
        auto const undrawn { now - request.submit.time >= Age };
        if( ( false == undrawn )
         && ( ( false == request.submit.ahead ) || ( glm::length2( Camera - request.submit.origin ) <= Distance * Distance ) ) ) {
            continue;
        }
        if( true == texture_loader::instance().drop( request ) ) {
            request.submit.submitted = false;
            request.submit.undrawn = undrawn;
            ++count;
        }
    }
    return count;
}

// debug performance string
std::string
texture_bank::info() const {

    // GE#663: cache this data and update only during resource sweep
    std::size_t totaltexturecount{ m_textures.size() - 1 };
    std::size_t totaltexturesize{ 0 };
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD
    std::size_t readytexturecount{ 0 };
    std::size_t readytexturesize{ 0 };
#endif

    for( auto const &[ texture, timestamp ] : m_textures ) {

        if( texture->busy() ) {
            // made by another thread at the moment, counted once it's done
            continue;
        }
        totaltexturesize += texture->size;
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD

        if( texture->is_ready ) {

            ++readytexturecount;
            readytexturesize += texture->size;
        }
#endif
    }

    std::string invram;
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD
    invram = std::format( "{} ({:.2f} mb) in vram, ", readytexturecount, static_cast<float>( readytexturesize ) / 1024.0f );
#endif
    return std::format( "textures: {}{} ({:.2f} mb) total", invram, totaltexturecount, static_cast<float>( totaltexturesize ) / 1024.0f );
}

// checks whether specified texture is in the texture bank. returns texture id, or npos.
texture_handle
texture_bank::find_in_databank( std::string const &Texturename, std::string_view const Traits ) const {

    std::vector<std::string> filenames {
        Global.asCurrentTexturePath + Texturename,
        Texturename,
        paths::textures + Texturename };
    // of a model opened by itself (eu07 -model), its own data first
    auto const own { model_view::OwnPaths( Texturename ) };
    filenames.insert( filenames.begin(), own.begin(), own.end() );

    for( auto const &filename : filenames ) {
        if( auto const lookup { m_texturemappings.find( filename, Traits ) }; lookup.has_value() ) {
            return static_cast<texture_handle>( *lookup );
        }
    }
    // all lookups failed
    return npos;
}

namespace {

// of a dds and a tga file of the same texture, the one to read. Found: the file by the order of the extensions. a dds file the game made
// of the tga one (texture_source::convert_to_dds()) is taken for it as long as the tga one hasn't changed, and no longer
std::pair<std::string, std::string> dds_or_tga( std::pair<std::string, std::string> Found ) {

    using enum dds::Origin;
    auto const beside { [ &Found ]() {
        return dds::OriginOf( FileOnDiskQuiet( Found.first + ".dds" ), FileOnDiskQuiet( Found.first + ".tga" ) ); } };
    if( Found.second == ".tga" ) {
        if( Global.compress_tex && ( false == Global.dds_upper_origin ) && ( beside() == current ) ) {
            Found.second = ".dds";
        }
    }
    else if( ( Found.second == ".dds" ) && ( beside() == outdated ) ) {
        Found.second = ".tga";
    }
    return Found;
}

} // namespace

// checks whether specified file exists.
std::pair<std::string, std::string>
texture_bank::find_on_disk( std::string const &Texturename ) {

    // of a model opened by itself (eu07 -model), the folders of the user first
    if( auto own { model_view::OwnFile( Texturename, { Global.szDefaultExt, ".dds", ".ktx2", ".tga", ".png", ".bmp", ".jpg", ".tex" } ) }; false == own.first.empty() ) {
        return dds_or_tga( std::move( own ) );
    }

    std::vector<std::string> const filenames {
        Global.asCurrentTexturePath + Texturename,
        Texturename,
        paths::textures + Texturename };

    // the name comes from the data: a path leading out of the folder of the simulator isn't looked for
    if( auto lookup { DataFileExists( filenames, { Global.szDefaultExt } ) }; false == lookup.first.empty() ) {
        return dds_or_tga( std::move( lookup ) );
    }

    // if the first attempt fails, try entire extension list
    // NOTE: slightly wasteful as it means preferred extension is tested twice, but, eh
    return dds_or_tga( DataFileExists(filenames, {".dds", ".ktx2", ".tga", ".png", ".bmp", ".jpg", ".tex"}) );
}

//---------------------------------------------------------------------------
