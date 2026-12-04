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
#include "model/Texture.h"

#include "application/application.h"
#include "utilities/dictionary.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "scene/sn_utils.h"
#include "model/ktx2.h"
#include "rendering/flip-s3tc.h"
#include "rendering/common/texturealpha.h"
#include "rendering/common/blockcompression.h"
#include "stb/stb_image.h"
//#include <png.h>
#include "dds-ktx/dds-ktx.h"
#include "winheaders.h"

#include <array>
#include <bit>
#include <cstring>
#include <format>
#include <optional>
#include <span>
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
    // of a tga file: its texels are decoded and scaled down to maxSize (unless raw, trait r) by the worker; width and height are
    // those the data comes out at
    bool tga { false };
    unsigned int maxSize { 0 };
    bool raw { false };
    // of a tga file the renderer wants compressed (texture_source::CompressesTga()): its texels are made into bc1 (opaque, or
    // the alpha not used) or bc3 with the whole chain of mipmaps, the colour averaged in linear light for srgb; format is the
    // format of the data then, and mapcount the count of its levels. set by the main thread before the request is submitted
    bool compress { false };
    bool srgb { true };
    bool alphaIgnored { false };
    GLint format { 0 };
    // handed to the workers (texture_source::prefetch()), and when: the main thread only
    bool submitted { false };
    std::chrono::steady_clock::time_point submittime;
    bool ahead { false }; // read ahead of the camera, which was at the origin then
    glm::dvec3 origin { 0.0 };
    // results, written by the thread reading the data
    std::vector<unsigned char> data;
    // every texel passes the alpha test of the shadow maps: checked by the worker threads, not by a thread waiting for the data
    std::optional<bool> alphakept;
    // the alpha of a tga file cuts out shapes (texture_source::alphaCutout); none for the files not looked at
    std::optional<bool> cutout;
    bool failed { false };
    std::string error; // why the data couldn't be read, when the reader knows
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

// the alpha test of the shadow maps checked on the data of a dds file, block by block of its format
std::optional<bool> dds_alpha_kept( texture_request const &Request ) {
    switch( Request.fourcc ) {
        case FOURCC_DXT1: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc1, Request.data ); }
        case FOURCC_DXT3: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc2, Request.data ); }
        case FOURCC_DXT5: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc3, Request.data ); }
        // the only one load_DDS() takes of the dx10 formats
        case FOURCC_DX10: { return gfx::texels_pass_alpha_test( gfx::alpha_layout::bc7, Request.data ); }
        default: { return std::nullopt; }
    } }

// what the header of a tga file tells of its image
struct TgaHeader {
    unsigned int width { 0 };
    unsigned int height { 0 };
    int bytesPerPixel { 0 };
    int imageType { 0 }; // 2: uncompressed, 10: run length encoded
    bool topFirst { false }; // the first row is the top one (bit 5 of the descriptor)
};

// reads the header of a tga file and skips its id, leaving the stream at the texels. none for an image the game can't read
std::optional<TgaHeader> readTgaHeader( std::istream &File ) {
    std::array<unsigned char, 18> header {};
    File.read( reinterpret_cast<char *>( header.data() ), header.size() );
    if( false == File.good() ) {
        return std::nullopt;
    }
    File.ignore( header[ 0 ] );
    TgaHeader result;
    result.width = header[ 13 ] * 256u + header[ 12 ];
    result.height = header[ 15 ] * 256u + header[ 14 ];
    result.bytesPerPixel = header[ 16 ] / 8;
    result.imageType = header[ 2 ];
    result.topFirst = ( ( header[ 17 ] & 0x20 ) != 0 );
    if( ( result.width == 0 )
     || ( result.height == 0 )
     || ( result.bytesPerPixel != 1 && result.bytesPerPixel != 3 && result.bytesPerPixel != 4 ) ) {
        return std::nullopt;
    }
    return result;
}

// reads the texels of a tga file into Data, 4 bytes (bgra) each: grey ones copied to the colour, those without alpha opaque.
// false for an unknown type of the image
bool readTgaTexels( std::istream &File, TgaHeader const &Header, std::vector<unsigned char> &Data ) {

    auto const pixelCount { static_cast<std::size_t>( Header.width ) * Header.height };
    Data.resize( pixelCount * 4 );
    // the alpha stays opaque for the images without it
    std::array<unsigned char, 4> texel { 255, 255, 255, 255 };
    auto const readTexel = [ &File, &texel, &Header ]() {
        File.read( reinterpret_cast<char *>( texel.data() ), Header.bytesPerPixel );
        if( Header.bytesPerPixel == 1 ) {
            // expand greyscale data
            texel[ 1 ] = texel[ 0 ];
            texel[ 2 ] = texel[ 0 ];
        } };

    if( Header.imageType == 2 ) {
        if( Header.bytesPerPixel == 4 ) {
            File.read( reinterpret_cast<char *>( Data.data() ), static_cast<std::streamsize>( Data.size() ) );
            return true;
        }
        for( std::size_t pixel = 0; pixel < pixelCount; ++pixel ) {
            readTexel();
            std::memcpy( &Data[ pixel * 4 ], texel.data(), texel.size() );
        }
        return true;
    }
    if( Header.imageType != 10 ) {
        return false;
    }
    std::size_t pixel { 0 };
    while( pixel < pixelCount ) {
        unsigned char chunkHeader { 0 };
        File.read( reinterpret_cast<char *>( &chunkHeader ), 1 );
        if( false == File.good() ) {
            // a file cut short: the rest stays as it is
            break;
        }
        auto const count { std::min<std::size_t>( ( chunkHeader & 0x7f ) + 1u, pixelCount - pixel ) };
        if( ( chunkHeader & 0x80 ) == 0 ) {
            // the count of raw colour packets, plus 1
            for( std::size_t i = 0; i < count; ++i, ++pixel ) {
                readTexel();
                std::memcpy( &Data[ pixel * 4 ], texel.data(), texel.size() );
            }
        }
        else {
            // run length chunk, the colour after it repeated the count plus 1 times
            readTexel();
            for( std::size_t i = 0; i < count; ++i, ++pixel ) {
                std::memcpy( &Data[ pixel * 4 ], texel.data(), texel.size() );
            }
        }
    }
    return true;
}

// the size an image comes out at when scaled down to the specified size (scaleDownTexels()), with both of its sides halved
// each time
void scaledSize( unsigned int &Width, unsigned int &Height, unsigned int const Maxsize ) {
    while( Width > Maxsize || Height > Maxsize ) {
        if( Width < 2 || Height < 2 ) {
            // can't go any smaller
            break;
        }
        Width = ( Width - Width % 2 ) / 2;
        Height = ( Height - Height % 2 ) / 2;
    }
}

// scales the texels of an image down to the specified size, halving both of its sides each time. the memory of the larger data
// is given back
void scaleDownTexels( std::vector<unsigned char> &Data, unsigned int &Width, unsigned int &Height, GLuint const Format, unsigned int const Maxsize ) {
    auto scaled { false };
    while( Width > Maxsize || Height > Maxsize ) {
        // scale down the base texture, if it's larger than allowed maximum
        // NOTE: scaling is uniform along both axes, meaning non-square textures can drop below the maximum
        if( Width < 2 || Height < 2 ) {
            // can't go any smaller
            break;
        }

        WriteLog( "Texture pixelcount exceeds specified limits, downsampling data" );
        // trim potential odd texture sizes
        Width -= Width % 2;
        Height -= Height % 2;
        switch( Format ) {

            case GL_RGB:  { downsample< glm::tvec3<std::uint8_t> >( Width, Height, Data.data() ); break; }
            case GL_BGRA:
            case GL_RGBA: { downsample< glm::tvec4<std::uint8_t> >( Width, Height, Data.data() ); break; }
            default:      { break; }
        }
        Width /= 2;
        Height /= 2;
        Data.resize( Data.size() / 4 );
        scaled = true;
    }
    if( scaled ) {
        // resize() keeps the memory of the data at its full size
        Data.shrink_to_fit();
    }
}

// swaps the rows of an image of 4 bytes per texel, the top one with the bottom one
void flipRows( std::vector<unsigned char> &Data, unsigned int const Width, unsigned int const Height ) {
    auto const rowSize { static_cast<std::size_t>( Width ) * 4 };
    for( std::size_t row = 0; row < Height / 2; ++row ) {
        auto const top { Data.begin() + static_cast<std::ptrdiff_t>( row * rowSize ) };
        auto const bottom { Data.begin() + static_cast<std::ptrdiff_t>( ( Height - 1 - row ) * rowSize ) };
        std::swap_ranges( top, top + static_cast<std::ptrdiff_t>( rowSize ), bottom );
    }
}

// whether the alpha of texels of 4 bytes each (the alpha last) cuts out shapes, as the leaves, the fences and the decals do: at least a
// tenth of the texels clear, and of those not opaque at most a quarter between clear and opaque (their soft edges). glass, which is
// translucent all over, isn't
bool alphaCutsOut( std::span<std::uint8_t const> const Texels ) {
    std::size_t total { 0 };
    std::size_t clear { 0 };
    std::size_t between { 0 };
    for( std::size_t offset = 3; offset < Texels.size(); offset += 4 ) {
        auto const alpha { Texels[ offset ] };
        ++total;
        if( alpha < 24 ) {
            ++clear;
        }
        else if( alpha <= 232 ) {
            ++between;
        }
    }
    return ( clear * 10 >= total ) && ( clear > 0 ) && ( between * 3 <= clear );
}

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

// reads the texels of the tga file a request asks for, flips them to the bottom row first and scales them down. Check: the alpha
// of the texels checked too
void readTga( texture_request &Request, bool const Check ) {
    Request.data.clear();
    std::ifstream file( Request.file, std::ios::binary );
    auto const header { readTgaHeader( file ) };
    if( false == header.has_value() ) {
        Request.failed = true;
        return;
    }
    if( false == readTgaTexels( file, *header, Request.data ) ) {
        Request.data = std::vector<unsigned char>();
        Request.failed = true;
        return;
    }
    auto width { header->width };
    auto height { header->height };
    if( header->topFirst ) {
        // normally origin is bottom-left
        flipRows( Request.data, width, height );
    }
    if( false == Request.raw ) {
        scaleDownTexels( Request.data, width, height, GL_BGRA, Request.maxSize );
    }
    if( ( width != static_cast<unsigned int>( Request.width ) ) || ( height != static_cast<unsigned int>( Request.height ) ) ) {
        // the file changed since its header was read
        Request.data = std::vector<unsigned char>();
        Request.error = "the size of the image changed while it was read";
        Request.failed = true;
        return;
    }
    Request.alphakept.reset();
    if( Check ) {
        Request.alphakept = gfx::texels_pass_alpha_test( gfx::alpha_layout::rgba8, Request.data );
    }
    // looked at by the thread waiting for the data too: what the renderer draws with the alpha test doesn't depend on who read it
    Request.cutout = ( header->bytesPerPixel == 4 ? alphaCutsOut( Request.data ) : false );
    if( Request.compress ) {
        compressTga( Request, width, height );
    }
}

// worker threads reading texture data from disk
class texture_loader {

public:
    static texture_loader &instance() {
        static texture_loader loader;
        return loader; }

    void submit( std::shared_ptr<texture_request> Request ) {
        {
            std::lock_guard<std::mutex> lock( m_mutex );
            if( m_workers.empty() ) {
                // reading a dds or ktx2 file is mostly waiting for the disk, but the tga files are decoded and scaled down, and made
                // into bc1 or bc3 for the vulkan renderer: half of the threads of the cpu, at least 4 as before (or 1 less than the
                // cpu has), at most 8
                auto const threads { std::max( std::thread::hardware_concurrency(), 2u ) };
                auto const count { std::clamp( threads / 2, std::min( threads - 1, 4u ), 8u ) };
                for( unsigned int idx = 0; idx < count; ++idx ) {
                    m_workers.emplace_back( [ this ]() { work(); } );
                }
            }
            m_queue.emplace_back( std::move( Request ) );
        }
        m_queued.notify_one(); }

    // waits until data of the specified request is read. a request no worker has taken yet is carried out right away
    void wait( std::shared_ptr<texture_request> const &Request ) {
        std::unique_lock<std::mutex> lock( m_mutex );
        if( Request->done ) {
            return;
        }
        auto const lookup { std::find( std::begin( m_queue ), std::end( m_queue ), Request ) };
        if( lookup != std::end( m_queue ) ) {
            m_queue.erase( lookup );
            lock.unlock();
            // the thread waiting for the data doesn't check its alpha: the one which makes the texture does it, if it can wait
            read( *Request, false );
            lock.lock();
            Request->done = true;
            return;
        }
        m_read.wait( lock, [ &Request ]() { return Request->done; } ); }

    // bytes of the data read for a request, 0 while it isn't there yet
    std::size_t read_size( texture_request const &Request ) {
        std::lock_guard<std::mutex> lock( m_mutex );
        return ( Request.done ? Request.data.capacity() : 0 ); }

    // gives back the data read for a request, once it's there. the request can be submitted again then
    bool drop( texture_request &Request ) {
        std::lock_guard<std::mutex> lock( m_mutex );
        if( false == Request.done ) {
            return false;
        }
        Request.data = std::vector<unsigned char>();
        Request.alphakept.reset();
        Request.done = false;
        Request.failed = false;
        return true; }

    ~texture_loader() {
        {
            std::lock_guard<std::mutex> lock( m_mutex );
            m_stop = true;
        }
        m_queued.notify_all();
        for( auto &worker : m_workers ) {
            worker.join();
        } }

private:
    void work() {
        std::unique_lock<std::mutex> lock( m_mutex );
        while( true ) {
            m_queued.wait( lock, [ this ]() { return m_stop || ( false == m_queue.empty() ); } );
            if( m_stop ) {
                return;
            }
            auto request { m_queue.front() };
            m_queue.pop_front();
            lock.unlock();
            read( *request, true );
            lock.lock();
            request->done = true;
            m_read.notify_all();
        } }

    // same as the reading part of texture_source::load_DDS(). Check: the alpha of the texels checked too (on a worker thread)
    static void read( texture_request &Request, bool const Check ) {
        if( Request.ktx2image.has_value() ) {
            read_ktx2( Request, Check );
            return;
        }
        if( Request.tga ) {
            readTga( Request, Check );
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
            char *mipmap = (char *)&Request.data[ 0 ];
            int mapcount = Request.mapcount,
                width = Request.width,
                height = Request.height;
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
    std::vector<std::thread> m_workers;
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
        result |= ( ( Block[ idx >> 3 ] >> ( idx & 7 ) ) & 1u ) << bit;
    }
    return result; }

// expands a BC7 endpoint of given precision to 8 bits
std::uint32_t bc7_expand( std::uint32_t const Value, int const Bits ) {
    return ( Value << ( 8 - Bits ) ) | ( Value >> ( 2 * Bits - 8 ) ); }

// checks whether any texel of a BC7 block can come out noticeably translucent.
// it looks at the endpoints the alpha is interpolated between, so a translucent block is never reported as opaque
bool bc7_block_has_alpha( unsigned char const *Block ) {
    // encoders sharing p-bits between colour and alpha (modes 6 and 7) can leave opaque alpha at 254 or 251
    constexpr std::uint32_t opaque { 250 };
    if( Block[ 0 ] == 0 ) {
        // reserved mode, decodes to transparent black
        return true;
    }
    int mode { 0 };
    while( ( Block[ 0 ] & ( 1 << mode ) ) == 0 ) {
        ++mode;
    }
    switch( mode ) {
        case 4:
        case 5: {
            // single subset with separate alpha endpoints. rotation swaps alpha with one of the colour channels
            auto const rotation { static_cast<int>( bc7_bits( Block, mode + 1, 2 ) ) };
            auto const colourbits { mode == 4 ? 5 : 7 };
            auto const alphabits { mode == 4 ? 6 : 8 };
            auto const bits { rotation == 0 ? alphabits : colourbits };
            auto const start { rotation == 0 ? 8 + 6 * colourbits : 8 + 2 * colourbits * ( rotation - 1 ) };
            for( int endpoint = 0; endpoint < 2; ++endpoint ) {
                if( bc7_expand( bc7_bits( Block, start + endpoint * bits, bits ), bits ) < opaque ) {
                    return true;
                }
            }
            return false;
        }
        case 6: {
            // 7-bit alpha endpoints, each extended with its own p-bit
            for( int endpoint = 0; endpoint < 2; ++endpoint ) {
                auto const alpha { ( bc7_bits( Block, 49 + endpoint * 7, 7 ) << 1 ) | bc7_bits( Block, 63 + endpoint, 1 ) };
                if( alpha < opaque ) {
                    return true;
                }
            }
            return false;
        }
        case 7: {
            // two subsets, 5-bit alpha endpoints extended with their p-bits to 6 bits
            for( int endpoint = 0; endpoint < 4; ++endpoint ) {
                auto const alpha { ( bc7_bits( Block, 74 + endpoint * 5, 5 ) << 1 ) | bc7_bits( Block, 94 + endpoint, 1 ) };
                if( bc7_expand( alpha, 6 ) < opaque ) {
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
    for( unsigned int level = 1; ( level < Mapcount ) && ( std::max( Width, Height ) > 256 ); ++level ) {
        offset += blocks() * 16;
        Width = std::max( Width / 2, 1u );
        Height = std::max( Height / 2, 1u );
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
    std::string error;
    if( false == ktx2::ReadLevels( File, Image, Level, 1, probe, error ) ) {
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

// format of a compressed texture read back from the gpu, given as the image would have it: the driver tells the srgb variant
// of the format, which the mapping doesn't take. with the components hint of the texture the linear one gives the same gl
// format again on the next upload
GLint readback_format( GLint const Internalformat ) {
    switch( Internalformat ) {
        case GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:    { return GL_COMPRESSED_RGBA8_ETC2_EAC; }
        case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT: { return GL_COMPRESSED_RGBA_S3TC_DXT1_EXT; }
        case GL_COMPRESSED_SRGB_S3TC_DXT1_EXT:       { return GL_COMPRESSED_RGB_S3TC_DXT1_EXT; }
        case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT: { return GL_COMPRESSED_RGBA_S3TC_DXT3_EXT; }
        case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT: { return GL_COMPRESSED_RGBA_S3TC_DXT5_EXT; }
        case GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM:    { return GL_COMPRESSED_RGBA_BPTC_UNORM; }
        default:                                     { return Internalformat; }
    }
}

} // namespace

std::array<GLuint, gl::MAX_TEXTURES + gl::HELPER_TEXTURES> opengl_texture::units = { 0 };
GLint opengl_texture::m_activeunit = -1;
std::atomic<bool> opengl_texture::m_unitcachestale { false };

std::unordered_map<GLint, int> texture_source::precompressed_formats =
{
    { GL_COMPRESSED_RGBA8_ETC2_EAC, 16 },
    { GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC, 16 },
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
    { GL_COMPRESSED_RGBA8_ETC2_EAC    , { { GL_SRGB_ALPHA, GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC },
                                          { GL_SRGB,       GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC },
                                          { GL_RGBA,       GL_COMPRESSED_RGBA8_ETC2_EAC },
                                          { GL_RGB,        GL_COMPRESSED_RGBA8_ETC2_EAC },
                                          { GL_RG,         GL_COMPRESSED_RGBA8_ETC2_EAC },
                                          { GL_RED,        GL_COMPRESSED_RGBA8_ETC2_EAC } } },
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

texture_bank::texture_bank( std::function<texture_source *()> Make ) :
    m_make( std::move( Make ) ) {

    // since index 0 is used to indicate no texture, we put a blank entry in the first texture slot
    m_textures.emplace_back( m_make(), std::chrono::steady_clock::time_point() );
}

texture_bank::~texture_bank() {

    delete_textures();
}

texture_manager::texture_manager() :
    texture_bank( []() -> texture_source * { return new opengl_texture(); } ) {}

// loads texture data from specified file
// TODO: wrap it in a workitem class, for the job system deferred loading
void
texture_source::load() {
	if (data_state == resource_state::good)
		return;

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

             if( type == ".dds" ) { load_DDS(); }
        else if( type == ".tga" ) { load_TGA(); }
        else if( type == ".png" ) { load_STBI(); }
        else if( type == ".ktx" ) { load_KTX(); }
        else if( type == ".ktx2" ) { load_KTX2(); }
		else if( type == ".bmp" ) { load_STBI(); }
		else if( type == ".jpg" ) { load_STBI(); }
        else if( type == ".tex" ) { load_TEX(); }
        else { goto fail; }
    }

    // data state will be set by called loader, so we're all done here
    // (a streamed texture has its description ready while the data is still being read)
    if( ( data_state == resource_state::good )
     || ( ( data_state == resource_state::loading ) && ( request != nullptr ) ) ) {

        // verify texture size
        if( clamp_power_of_two(data_width) != data_width || clamp_power_of_two(data_height) != data_height ) {
            if( name != "logo" ) {
                WriteLog( "Warning: dimensions of texture \"" + name + "\" aren't powers of 2", logtype::texture );
            }
        }
        if( quantize(data_width, 4u) != data_width || quantize(data_height, 4u) != data_height ) {
            WriteLog( "Warning: dimensions of texture \"" + name + "\" aren't multiples of 4", logtype::texture );
        }

        has_alpha = data_components == GL_RGBA ? true : false;

        size = data.size() / 1024;

        return;
    }

fail:
    data_state = resource_state::failed;
    ErrorLog( "Bad texture: failed to load texture \"" + name + "\"" );
    // NOTE: temporary workaround for texture assignment errors
    on_failed();
    return;
}

void texture_source::load_PNG()
{
	//png_image png;
	//memset(&png, 0, sizeof(png_image));
	//png.version = PNG_IMAGE_VERSION;
//
	//png_image_begin_read_from_file(&png, (name + type).c_str());
	//if (png.warning_or_error)
	//{
	//	data_state = resource_state::failed;
	//	ErrorLog(name + " error: " + std::string(png.message));
	//	return;
	//}
//
	//if (png.format & PNG_FORMAT_FLAG_ALPHA)
	//{
	//	data_format = GL_RGBA;
	//	data_components = GL_RGBA;
	//	png.format = PNG_FORMAT_RGBA;
	//}
	//else
	//{
	//	data_format = GL_RGB;
	//	data_components = GL_RGB;
	//	png.format = PNG_FORMAT_RGB;
	//}
	//data_width = png.width;
	//data_height = png.height;
//
	//data.resize(PNG_IMAGE_SIZE(png));
//
    //png_image_finish_read(&png, nullptr,
    //    (void*)&data[0], -data_width * PNG_IMAGE_PIXEL_SIZE(png.format), nullptr);
	//// we're storing texture data internally with bottom-left origin
	//// so use negative stride
//
    //if (png.warning_or_error)
    //{
    //    data_state = resource_state::failed;
    //    ErrorLog(name + " error: " + std::string(png.message));
    //    return;
    //}
//
    //data_mapcount = 1;
    //data_state = resource_state::good;
}

void texture_source::load_STBI()
{
	int x, y, n;
	stbi_set_flip_vertically_on_load(1);
	uint8_t *image = stbi_load(FileOnDisk(name + type).c_str(), &x, &y, &n, 4);

	if (!image) {
		data_state = resource_state::failed;
		ErrorLog(std::string(stbi_failure_reason()));
		return;
	}

	data.resize(x * y * 4);
	memcpy(&data[0], image, data.size());
    free(image);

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
    std::fill( std::begin( data ), std::end( data ), static_cast<char>( 0xc0 ) );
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

    data_width = width;
    data_height = height;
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
		data_width = width;
		data_height = height;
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

void opengl_texture::upload_from_thread(size_t width, size_t height, const uint8_t *raw)
{
	// a texture of its own each time: the one drawn from may be in use by the gpu for the drawing context, and writing it from
	// here, with nothing to order the two contexts, could leave it incomplete or half written for a frame
	texture_thread_upload upload;
	upload.width = width;
	upload.height = height;
	glGenTextures(1, &upload.id);
	glBindTexture(target, upload.id);
	set_filtering();
	glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap_mode_s);
	glTexParameteri(target, GL_TEXTURE_WRAP_T, wrap_mode_t);
	glTexImage2D(target, 0, GL_SRGB8_ALPHA8, static_cast<GLsizei>(width), static_cast<GLsizei>(height), 0, GL_RGBA, GL_UNSIGNED_BYTE, raw);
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

	std::optional<texture_thread_upload> superseded;
	{
		std::scoped_lock lock{m_threaduploadmutex};
		superseded = std::exchange(m_threadupload, upload);
	}
	if (superseded.has_value())
	{
		// the drawing thread didn't take it, so nothing drew from it
		delete_thread_upload(superseded->id, superseded->fence);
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

	if (id != invalid_id)
		glDeleteTextures(1, &id);
	id = upload.id;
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

void
texture_source::load_DDS() {

    std::ifstream file( FileOnDisk( name + type ), std::ios::binary | std::ios::ate ); file.unsetf( std::ios::skipws );
    std::size_t filesize = static_cast<size_t>(file.tellg());   // ios::ate already positioned us at the end of the file
    file.seekg( 0, std::ios::beg ); // rewind the caret afterwards

    char filecode[5];
    file.read(filecode, 4);
    filesize -= 4;
    filecode[4] = 0;

    if( filecode != std::string( "DDS " ) )
    {
        data_state = resource_state::failed;
        return;
    }

	DDSURFACEDESC2 ddsd = deserialize_ddsd(file);
	filesize -= 124;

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
        if( arraysize > 1 ) {
            WriteLog( "Bad texture: texture arrays aren't supported, in file \"" + name + "\"", logtype::texture );
            data_state = resource_state::failed;
            return;
        }
    }

    //
    // This .dds loader supports the loading of compressed formats DXT1, DXT3,
    // DXT5 and BC7.
    //

    switch (ddsd.ddpfPixelFormat.dwFourCC)
    {
    case FOURCC_DXT1:
        // DXT1's compression ratio is 8:1
        data_format = GL_COMPRESSED_RGBA_S3TC_DXT1_EXT;
        break;

    case FOURCC_DXT3:
        // DXT3's compression ratio is 4:1
        data_format = GL_COMPRESSED_RGBA_S3TC_DXT3_EXT;
        break;

    case FOURCC_DXT5:
        // DXT5's compression ratio is 4:1
        data_format = GL_COMPRESSED_RGBA_S3TC_DXT5_EXT;
        break;

    case FOURCC_DX10:
        if( ( dxgiformat != dxgi_format_bc7_typeless )
         && ( dxgiformat != dxgi_format_bc7_unorm )
         && ( dxgiformat != dxgi_format_bc7_unorm_srgb ) ) {
            data_state = resource_state::failed;
            return;
        }
        // BC7's compression ratio is 4:1. srgb is picked by the material, same as for DXTn
        data_format = GL_COMPRESSED_RGBA_BPTC_UNORM;
        break;

    default:
        data_state = resource_state::failed;
        return;
    }

    data_width = ddsd.dwWidth;
    data_height = ddsd.dwHeight;
    data_mapcount = ddsd.dwMipMapCount;

    int blockSize = data_format == GL_COMPRESSED_RGBA_S3TC_DXT1_EXT ? 8 : 16;
    int offset = 0;

    while( data_width > Global.CurrentMaxTextureSize || data_height > Global.CurrentMaxTextureSize ) {
        // pomijanie zbyt dużych mipmap, jeśli wymagane jest ograniczenie rozmiaru
        offset += (data_width + 3) / 4 * ( ( data_height + 3 ) / 4 ) * blockSize;
        data_width /= 2;
        data_height /= 2;
        --data_mapcount;
        WriteLog( "Texture pixelcount exceeds specified limits, skipping mipmap level" );
    };

    if( data_mapcount <= 0 ) {
        // there's a chance we've discarded the provided mipmap(s) as too large
        WriteLog( "Texture \"" + name + "\" has no mipmaps which can fit currently set texture pixelcount limits." );
        data_state = resource_state::failed;
        return;
    }

    size_t datasize = filesize - offset;

    if( datasize == 0 ) {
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
    GLint const components { (
        data_format == GL_COMPRESSED_RGBA_BPTC_UNORM ?
            bc7_components( file, static_cast<std::streamoff>( file.tellg() ) + offset, datasize, data_width, data_height, data_mapcount, alphamode ) :
        ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DXT1 ?
            GL_RGB :
            GL_RGBA ) };

    if( true == Global.gfx_texture_streaming ) {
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
        // the data is read when it's going to be needed (prefetch()), or the first time the texture is made: the data of textures
        // nothing draws yet would take the memory for nothing

        data_components = components;

        data_state = resource_state::loading;

        return;
    }

    // reserve space and load texture data
    data.resize( datasize );

    if( offset != 0 ) {
        // skip data for mipmaps we don't need
        file.seekg( offset, std::ios_base::cur );
        filesize -= offset;
    }
    file.read((char *)&data[0], datasize);
    filesize -= datasize;

	// we're storing texture data internally with bottom-left origin,
	// while DDS stores it with top-left origin. we need to flip it.
	if (flip)
	{
        char *mipmap = (char*)&data[0];
        int mapcount = data_mapcount,
            width = data_width,
            height = data_height;
        while (mapcount)
		{
			if (ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DXT1)
				flip_s3tc::flip_dxt1_image(mipmap, width, height);
			else if (ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DXT3)
				flip_s3tc::flip_dxt23_image(mipmap, width, height);
			else if (ddsd.ddpfPixelFormat.dwFourCC == FOURCC_DXT5)
				flip_s3tc::flip_dxt45_image(mipmap, width, height);

            mipmap += (width + 3) / 4 * ( ( height + 3 ) / 4 ) * blockSize;
            width = std::max( width / 2, 4 );
            height = std::max( height / 2, 4 );
            --mapcount;
        }
	}

    data_components = components;

    data_state = resource_state::good;

    return;
}

void
texture_source::load_KTX() {
    std::ifstream file( FileOnDisk( name + type ), std::ios::binary | std::ios::ate ); file.unsetf( std::ios::skipws );
    std::size_t filesize = static_cast<size_t>(file.tellg());   // ios::ate already positioned us at the end of the file
    file.seekg( 0, std::ios::beg ); // rewind the caret afterwards

    std::vector<char> filecontent;
    filecontent.resize(filesize);
    file.read(filecontent.data(), filecontent.size());

    ddsktx_texture_info info;
    if (!ddsktx_parse(&info, filecontent.data(), filecontent.size(), nullptr)) {
        ErrorLog("Bad texture: KTX parsing failed", logtype::texture);
        data_state = resource_state::failed;
        return;
    }

    if (info.format != DDSKTX_FORMAT_ETC2A) {
        ErrorLog("Bad texture: currently unsupported KTX type", logtype::texture);
        data_state = resource_state::failed;
        return;
    }

    data_format = GL_COMPRESSED_RGBA8_ETC2_EAC;
    data_components = GL_RGBA;
    data_mapcount = info.num_mips;

    bool started = false;

    for (int level = 0; level < info.num_mips; level++) {
        ddsktx_sub_data sub_data;
        ddsktx_get_sub(&info, &sub_data, filecontent.data(), filecontent.size(), 0, 0, level);

        if (!started) {
            data_width = sub_data.width;
            data_height = sub_data.height;

            if( data_width > Global.CurrentMaxTextureSize || data_height > Global.CurrentMaxTextureSize ) {
                data_mapcount--;
                continue;
            }

            started = true;
        }

        size_t data_offset = data.size();
        data.resize(data.size() + sub_data.size_bytes);
        memcpy(data.data() + data_offset, sub_data.buff, sub_data.size_bytes);
    }

    if (!data_mapcount) {
        // there's a chance we've discarded the provided mipmap(s) as too large
        WriteLog( "Texture \"" + name + "\" has no mipmaps which can fit currently set texture pixelcount limits." );
        data_state = resource_state::failed;
        return;
    }

    data_state = resource_state::good;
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

    auto const first { ktx2_first_level( *image ) };
    if( first == image->levels.size() ) {
        WriteLog( std::format( "Texture \"{}\" has no mipmaps which can fit currently set texture pixelcount limits.", name ) );
        data_state = resource_state::failed;
        return;
    }
    if( first > 0 ) {
        WriteLog( std::format( "Texture pixelcount exceeds specified limits, skipping {} mipmap level(s) of \"{}\"", first, name ), logtype::texture );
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

    if( true == Global.gfx_texture_streaming ) {
        // the levels are read and unpacked by a worker thread, everything else about the texture is known already
        request = std::make_shared<texture_request>();
        request->file = path;
        request->flip = flip;
        request->width = static_cast<int>( data_width );
        request->height = static_cast<int>( data_height );
        request->mapcount = static_cast<int>( count );
        request->firstlevel = first;
        request->ktx2image = std::move( image );
        data_state = resource_state::loading;
        return;
    }

    data.clear();
    if( false == ktx2::ReadLevels( file, *image, first, count, data, error ) ) {
        data = std::vector<unsigned char>();
        ErrorLog( std::format( "Bad texture: \"{}{}\": {}", name, type, error ), logtype::texture );
        data_state = resource_state::failed;
        return;
    }
    if( flip ) {
        ktx2::FlipLevels( image->format, data, data_width, data_height, count );
    }
    data_state = resource_state::good;
}

void
texture_source::load_TEX() {

    std::ifstream file( FileOnDisk( name + type ), std::ios::binary ); file.unsetf( std::ios::skipws );

    char head[ 5 ];
    file.read( head, 4 );
    head[ 4 ] = 0;

    bool hasalpha;
    if( std::string( "RGB " ) == head ) {
        hasalpha = false;
    }
    else if( std::string( "RGBA" ) == head ) {
        hasalpha = true;
    }
    else {
        ErrorLog( "Bad texture: unrecognized TEX texture sub-format: " + std::string(head), logtype::texture );
        data_state = resource_state::failed;
        return;
    };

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

void
texture_source::load_TGA() {

    std::ifstream file( FileOnDisk( name + type ), std::ios::binary );
    auto const header { readTgaHeader( file ) };
    if( false == header.has_value() ) {
        // width, height and bits per pixel not valid
        data_state = resource_state::failed;
        return;
    }
    if( ( header->imageType != 2 ) && ( header->imageType != 10 ) ) {
        // unrecognized TGA sub-type
        data_state = resource_state::failed;
        return;
    }
    auto const raw { contains( traits, 'r' ) };

    if( true == Global.gfx_texture_streaming ) {
        // the texels are read, flipped and scaled down by a worker thread, everything else about the texture is known already.
        // the limit of the size is the one of the first load: a texture of the cab is read again with the limit of the cab
        if( sizeLimit == 0 ) {
            sizeLimit = static_cast<unsigned int>( std::max( Global.CurrentMaxTextureSize, 1 ) );
        }
        auto width { header->width };
        auto height { header->height };
        if( false == raw ) {
            scaledSize( width, height, sizeLimit );
            if( width > sizeLimit || height > sizeLimit ) {
                // for non-square textures there's currently possibility the scaling routine will have to abort
                // before it gets all work done
                data_state = resource_state::failed;
                return;
            }
        }
        request = std::make_shared<texture_request>();
        request->file = FileOnDisk( name + type );
        request->tga = true;
        request->maxSize = sizeLimit;
        request->raw = raw;
        request->width = static_cast<int>( width );
        request->height = static_cast<int>( height );
        request->mapcount = 1;
        data_width = width;
        data_height = height;
        data_mapcount = 1;
        data_format = GL_BGRA;
        data_components = ( header->bytesPerPixel == 4 ? GL_RGBA : GL_RGB );
        // the data is read when it's going to be needed (prefetch()), or the first time the texture is made
        data_state = resource_state::loading;
        return;
    }

    data_width = header->width;
    data_height = header->height;
    readTgaTexels( file, *header, data );
    if( header->topFirst ) {
        // normally origin is bottom-left
        // if byte 17 bit 5 is set, it is top-left and needs flip
        flip_vertical();
    }

    alphaCutout.store( ( header->bytesPerPixel == 4 ) && alphaCutsOut( data ) ? 1 : 0, std::memory_order_relaxed );
    downsize( GL_BGRA );
    if( ( false == raw )
     && ( data_width > Global.CurrentMaxTextureSize || data_height > Global.CurrentMaxTextureSize ) ) {
        // for non-square textures there's currently possibility the scaling routine will have to abort
        // before it gets all work done
        data_state = resource_state::failed;
        return;
    }

    // fill remaining data info
    data_mapcount = 1;
    data_format = GL_BGRA;
    data_components =
        header->bytesPerPixel == 4 ? GL_RGBA : GL_RGB;
    data_state = resource_state::good;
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

    // TODO: consider creating and storing low-res version of the texture if it's ever unloaded from the gfx card,
    // as a placeholder until it can be loaded again
    if( id == -1 ) {

        ::glGenTextures( 1, &id );
        ::glBindTexture( target, id );

        // analyze specified texture traits
        for( auto const &trait : traits ) {

            switch( trait ) {

			    case 's': { wrap_mode_s = GL_CLAMP_TO_EDGE; break; }
			    case 't': { wrap_mode_t = GL_CLAMP_TO_EDGE; break; }
            }
        }

        // upload texture data
        int dataoffset = 0,
            datasize = 0,
            datawidth = data_width,
            dataheight = data_height;
        if (is_rendertarget)
        {
            if (data_components == GL_DEPTH_COMPONENT)
            {
                wrap_mode_s = GL_CLAMP_TO_BORDER;
                wrap_mode_t = GL_CLAMP_TO_BORDER;
                float borderColor[] = { 0.0f, 0.0f, 0.0f, 0.0f };
                glTexParameterfv(target, GL_TEXTURE_BORDER_COLOR, borderColor);
			}
            glTexParameteri( target, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
            glTexParameteri( target, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
            glTexParameteri( target, GL_TEXTURE_WRAP_S, wrap_mode_s );
            glTexParameteri( target, GL_TEXTURE_WRAP_T, wrap_mode_t );

            if( target == GL_TEXTURE_2D )
                glTexImage2D( target, 0, data_format, data_width, data_height, 0, data_components, GL_UNSIGNED_SHORT, nullptr );
            else if( target == GL_TEXTURE_2D_MULTISAMPLE )
                glTexImage2DMultisample( target, samples, data_format, data_width, data_height, GL_FALSE );
            else if( target == GL_TEXTURE_2D_ARRAY )
                glTexImage3D( target, 0, data_format, data_width, data_height, layers, 0, data_components, GL_UNSIGNED_SHORT, nullptr );
            else if( target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY )
                glTexImage3DMultisample( target, samples, data_format, data_width, data_height, layers, GL_FALSE );
        }
        else
        {
			::glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap_mode_s);
			::glTexParameteri(target, GL_TEXTURE_WRAP_T, wrap_mode_t);
            set_filtering();

            // data_format and data_type specifies how image is laid out in memory
            // data_components specifies what useful channels image contains
            // components_hint specifies what format we want to load

            // now map that mess into opengl internal format

            GLint components = data_components;
            auto f_it = precompressed_formats.find(data_format);
            if (f_it != precompressed_formats.end())
                components = data_format;

            if (!components_hint)
                components_hint = GL_SRGB_ALPHA;

            GLint internal_format = mapping[components][components_hint];
            if( ( internal_format == 0 )
             && ( f_it != precompressed_formats.end() ) ) {
                // data read back from the card (Global.ResourceMove) is in the format it was made in, which can be one the
                // mapping doesn't start from (srgb)
                internal_format = data_format;
            }

            auto blocksize_it = precompressed_formats.find(internal_format);

            for( int maplevel = 0; maplevel < data_mapcount; ++maplevel ) {

                if (blocksize_it != precompressed_formats.end())
                {
                    // compressed dds formats
                    const int datablocksize = blocksize_it->second;

                    datasize = (std::max(datawidth, 4) + 3) / 4 * ( ( std::max( dataheight, 4 ) + 3 ) / 4 ) * datablocksize;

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

            if ( data_mapcount == 1 && glGenerateMipmap ) {
                glGenerateMipmap(target);
            }

            if( true == Global.ResourceMove
             || false == Global.ResourceSweep
             || true == streamed() ) {
                // if garbage collection is disabled we don't expect having to upload the texture more than once
                data = std::vector<unsigned char>();
                data_state = resource_state::none;
            }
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
texture_source::complete_data() {

    if( request == nullptr ) { return; }

    // read right away if nothing asked for the data before
    prefetch();
    texture_loader::instance().wait( request );
    auto const completed { std::move( request ) };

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
    data.swap( completed->data );
    data_alphakept = completed->alphakept;
    if( completed->cutout.has_value() ) {
        alphaCutout.store( *completed->cutout ? 1 : 0, std::memory_order_relaxed );
    }
    if( completed->format != 0 ) {
        // the texels of a tga file made into a compressed format, with the mipmaps
        data_format = completed->format;
        data_mapcount = static_cast<unsigned int>( completed->mapcount );
    }
    data_state = resource_state::good;
    size = data.size() / 1024;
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
    if( ( request == nullptr ) || ( true == request->submitted ) ) { return; }

    if( request->tga ) {
        // what the material takes of the texture is known by now
        auto const hint { ( components_hint != 0 ? components_hint : GL_SRGB_ALPHA ) };
        auto const colour { ( hint == GL_SRGB_ALPHA ) || ( hint == GL_SRGB ) || ( hint == GL_RGBA ) || ( hint == GL_RGB ) };
        request->compress = ( ( false == request->raw ) && colour && CompressesTga() );
        request->srgb = ( ( hint == GL_SRGB_ALPHA ) || ( hint == GL_SRGB ) );
        request->alphaIgnored = ( ( hint == GL_SRGB ) || ( hint == GL_RGB ) );
    }
    request->submitted = true;
    request->submittime = std::chrono::steady_clock::now();
    request->ahead = ( Origin != nullptr );
    if( Origin != nullptr ) {
        request->origin = *Origin;
    }
    texture_loader::instance().submit( request );
}

// the data of the texture is read from its file (dds, ktx2; tga decoded and scaled down) by worker threads when it's needed
// (gfx.textures.streaming), and not kept
// after the upload: it can be read again
bool
texture_source::streamed() const {

    return ( ( true == Global.gfx_texture_streaming )
          && ( ( type == ".dds" ) || ( type == ".ktx2" ) || ( type == ".tga" ) )
          && ( false == is_rendertarget ) );
}

// releases resources allocated on the opengl end, storing local copy if requested
void
opengl_texture::release() {

    if( id == -1 ) { return; }
    if( is_static ) { return; }

    if( true == streamed() ) {
        // no copy of the data is kept, it's read from the file again when the texture is needed (prefetch(), create())
        data = std::vector<unsigned char>();
        data_state = resource_state::none;
        reload_on_use = true;
    }
    else if( true == Global.ResourceMove && !is_rendertarget ) {
        // if resource move is enabled we don't keep a cpu side copy after upload
        // so need to re-acquire the data before release
        // TBD, TODO: instead of vram-ram transfer fetch the data 'normally' from the disk using worker thread
        if( type == "make:" ) {
            // auto generated textures only store a stub
            make_stub();
        }
        else {
	        ::glBindTexture(target, id );
	        GLint iscompressed {};
	        ::glGetTexLevelParameteriv(target, 0, GL_TEXTURE_COMPRESSED, &iscompressed );
	        if( ( iscompressed != GL_TRUE )
	         || ( false == read_back_compressed() ) ) {
	            // the texture didn't get compressed during upload, or got a format the upload doesn't take
	            read_back_uncompressed();
	        }
	        data_state = resource_state::good;
        }
    }
    // release opengl resources
    ::glDeleteTextures( 1, &id );
    id = -1;
    is_ready = false;

    return;
}

// copies all mipmaps of the compressed gl texture into the data, in the layout of a dds file. returns false, leaving the data as
// it was, when the format can't be uploaded again as it is. all levels are kept since the driver may not generate mipmaps
// of a compressed format; without them the texture would be incomplete and drawn black
bool
opengl_texture::read_back_compressed() {

    GLint internalformat {};
    ::glGetTexLevelParameteriv( target, 0, GL_TEXTURE_INTERNAL_FORMAT, &internalformat );
    auto const format { readback_format( internalformat ) };
    if( ( false == precompressed_formats.contains( format ) )
     || ( false == mapping.contains( format ) ) ) {
        return false;
    }
    auto const levelcount { static_cast<int>( std::bit_width( std::max( data_width, data_height ) ) ) };
    std::vector<unsigned char> leveldata;
    auto mapcount { 0 };
    while( mapcount < levelcount ) {
        GLint levelwidth {};
        GLint levelsize {};
        ::glGetTexLevelParameteriv( target, mapcount, GL_TEXTURE_WIDTH, &levelwidth );
        ::glGetTexLevelParameteriv( target, mapcount, GL_TEXTURE_COMPRESSED_IMAGE_SIZE, &levelsize );
        if( ( levelwidth <= 0 ) || ( levelsize <= 0 ) ) {
            // the levels past the last one present weren't made
            break;
        }
        auto const offset { leveldata.size() };
        leveldata.resize( offset + static_cast<std::size_t>( levelsize ) );
        ::glGetCompressedTexImage( target, mapcount, &leveldata[ offset ] );
        ++mapcount;
    }
    if( mapcount == 0 ) {
        return false;
    }
    data.swap( leveldata );
    data_format = format;
    data_mapcount = static_cast<unsigned int>( mapcount );
    return true;
}

// copies the top level of the gl texture into the data as plain rgba, the mipmaps are generated again on upload
void
opengl_texture::read_back_uncompressed() {

    data_format = GL_RGBA;
    data_type = GL_UNSIGNED_BYTE;
    data.resize( data_width * data_height * 4 );
    ::glGetTexImage( target, 0, data_format, GL_UNSIGNED_BYTE, &data[ 0 ] );
    data_mapcount = 1;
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

void
texture_source::downsize( GLuint const Format ) {

    if( contains( traits, 'r' ) ) {
        // raw data (trait r: the frames of the animations baked into textures, mat_vat): never scaled down
        return;
    }
    scaleDownTexels( data, data_width, data_height, Format, static_cast<unsigned int>( std::max( Global.CurrentMaxTextureSize, 1 ) ) );
}

void
texture_source::flip_vertical() {

    flipRows( data, data_width, data_height );
}

void
texture_manager::unit( GLint const Textureunit ) {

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
        // TODO: extract traits specification from the query
        // clean up slashes
        erase_leading_slashes( Filename );
    }
    else {
        // regular file resource
        // (filepath/)(#)filename.extension(:traits)

        // extract trait specifications
        auto const traitpos = Filename.rfind( ':' );
        if( traitpos != std::string::npos ) {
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
    // TBD, TODO: include trait specification in the resource id in the databank?
    auto const lookup { find_in_databank( Filename ) };
    if( lookup != npos ) {
        return lookup;
    }
    // if the lookup fails...
    if( isgenerated ) {
        // TODO: verify presence of the generator script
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
    m_textures.emplace_back( texture, std::chrono::steady_clock::time_point() );
    m_texturemappings.emplace( locator.first, textureindex );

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

    auto &pair = m_textures[ Texture ];
    pair.second = m_garbagecollector.timestamp();
    return *pair.first;
}

void
texture_bank::delete_textures() {
    for( auto const &texture : m_textures ) {
        // usunięcie wszyskich tekstur (bez usuwania struktury)
        texture.first->destroy();
        delete texture.first;
    }
    m_textures.clear();
}

void
opengl_texture::destroy() {

    if( id > 0
     && id != -1 ) {
        ::glDeleteTextures( 1, &id );
    }
}

void
opengl_texture::unload_object() {

    // deleted outright: release() would read the texture back from the card with gfx.resource.move, only for it to be dropped
    if( ( id != invalid_id ) && ( id != 0 ) ) {
        ::glDeleteTextures( 1, &id );
    }
    id = invalid_id;
    is_ready = false;
}

void
opengl_texture::on_failed() {

    // NOTE: temporary workaround for texture assignment errors: the texture counts as made, with no gl texture
    id = 0;
}

// starts a scan for gl textures used only by vehicles far away
void
texture_bank::begin_release_scan() {

    m_releasescantime = std::chrono::steady_clock::now();
    // textures bound from now on are stamped with the time of this scan, the sweep may not be running
    m_garbagecollector.refresh();
    if( m_neededtimes.size() < m_textures.size() ) {
        m_neededtimes.resize( m_textures.size() );
    }
}

// marks texture of a vehicle as needed if the vehicle is near, otherwise only as one used by vehicles
void
texture_bank::mark_as_needed( texture_handle const Texture, bool const Near ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_neededtimes.size() ) ) ) {
        return;
    }
    auto &needed { m_neededtimes[ Texture ] };
    if( true == Near ) {
        needed = m_releasescantime;
        auto &texture { *m_textures[ Texture ].first };
        if( ( true == texture.reload_on_use )
         && ( texture.data_state == resource_state::none ) ) {
            // the vehicle came back, the texture is read again before it's drawn (in the background with gfx.textures.streaming)
            texture.reload_on_use = false;
            texture.load();
            texture.prefetch();
        }
    }
    else if( needed == resource_timestamp() ) {
        // from now on the texture can be released, if no vehicle near enough needs it for a while
        needed = m_releasescantime;
    }
}

void
texture_bank::unload( texture_handle const Texture ) {

    if( ( Texture <= 0 )
     || ( Texture >= static_cast<texture_handle>( m_textures.size() ) ) ) {
        return;
    }
    auto const &record { m_textures[ Texture ] };
    auto &texture { *record.first };
    if( ( record.second != resource_timestamp() )
     || ( true == texture.busy() ) // another thread of the renderer makes it
     || ( ( true == texture.resident() ) && ( texture.get_id() == 0 ) ) // failed to load
     || ( true == texture.is_static )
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

// releases gl textures of vehicles not needed nor drawn for a while
void
texture_bank::release_unneeded() {

    // the delay keeps textures of a vehicle moving back and forth around the release distance from going in and out
    auto const delay { std::chrono::seconds{ 10 } };

    auto releasecount { 0 };
    for( std::size_t index = 1; index < m_neededtimes.size(); ++index ) {
        auto const needed { m_neededtimes[ index ] };
        if( ( needed == resource_timestamp() )
         || ( m_releasescantime - needed < delay ) ) {
            continue;
        }
        auto &record { m_textures[ index ] };
        auto &texture { *record.first };
        if( ( false == texture.resident() )
         || ( texture.get_id() == 0 )
         || ( true == texture.is_static )
         || ( true == texture.is_rendertarget )
         || ( texture.type == "make:" )
         || ( texture.type == "internalsrc:" ) ) {
            continue;
        }
        if( m_releasescantime - record.second < delay ) {
            // drawn lately, the texture is also used by something else than far vehicles
            continue;
        }
        texture.release();
        // without the resource sweep the data isn't kept after upload, it'll have to be read again
        texture.reload_on_use = ( texture.data_state == resource_state::none );
        ++releasecount;
    }
    if( releasecount > 0 ) {
        // released gl names can be given to new textures, the unit cache can't trust them
        released();
    }
}

// performs a resource sweep
void
texture_bank::update() {

    if( m_garbagecollector.sweep() > 0 ) {
        released();
    }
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
    for( auto const &texture : m_textures ) {
        if( texture.first == nullptr ) { continue; }
        // made by another thread at the moment
        if( texture.first->busy() ) { continue; }
        if( false == texture.first->data.empty() ) {
            ++result.cpu.count;
            result.cpu.bytes += memory_of( texture.first->data );
        }
        if( true == texture.first->resident() ) {
            ++result.gpu.count;
            result.gpu.bytes += static_cast<std::uint64_t>( texture.first->size ) * 1024;
        }
        if( texture.first->request != nullptr ) {
            auto const &request { *texture.first->request };
            if( false == request.submitted ) {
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
    m_textures[ Texture ].first->prefetch( &Origin );
}

// gives back the data read for textures which nothing drew within the specified time since it was asked for, or read ahead of the
// camera which went farther than the specified distance from there since. it's read again when a texture is needed
std::size_t
texture_bank::drop_read_ahead( std::chrono::steady_clock::duration const Age, glm::dvec3 const &Camera, double const Distance ) {

    auto const now { std::chrono::steady_clock::now() };
    std::size_t count { 0 };
    for( auto const &texture : m_textures ) {
        if( ( texture.first == nullptr )
         || ( texture.first->request == nullptr ) ) {
            continue;
        }
        auto &request { *texture.first->request };
        if( false == request.submitted ) {
            continue;
        }
        if( ( now - request.submittime < Age )
         && ( ( false == request.ahead ) || ( glm::length2( Camera - request.origin ) <= Distance * Distance ) ) ) {
            continue;
        }
        if( true == texture_loader::instance().drop( request ) ) {
            request.submitted = false;
            ++count;
        }
    }
    return count;
}

// debug performance string
std::string
texture_bank::info() const {

    // TODO: cache this data and update only during resource sweep
    std::size_t totaltexturecount{ m_textures.size() - 1 };
    std::size_t totaltexturesize{ 0 };
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD
    std::size_t readytexturecount{ 0 };
    std::size_t readytexturesize{ 0 };
#endif

    for( auto const& texture : m_textures ) {

        if( texture.first->busy() ) {
            // made by another thread at the moment, counted once it's done
            continue;
        }
        totaltexturesize += texture.first->size;
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD

        if( texture.first->is_ready ) {

            ++readytexturecount;
            readytexturesize += texture.first->size;
        }
#endif
    }

    return
        "textures: "
#ifdef EU07_DEFERRED_TEXTURE_UPLOAD
        + std::to_string( readytexturecount )
        + " ("
        + to_string( readytexturesize / 1024.0f, 2 ) + " mb)"
        + " in vram, "
#endif
        + std::to_string( totaltexturecount )
        + " ("
        + to_string( totaltexturesize / 1024.0f, 2 ) + " mb)"
        + " total";
}

// checks whether specified texture is in the texture bank. returns texture id, or npos.
texture_handle
texture_bank::find_in_databank( std::string const &Texturename ) const {

    std::vector<std::string> const filenames {
        Global.asCurrentTexturePath + Texturename,
        Texturename,
        paths::textures + Texturename };

    for( auto const &filename : filenames ) {
        auto const lookup { m_texturemappings.find( filename ) };
        if( lookup != m_texturemappings.end() ) {
            return lookup->second;
        }
    }
    // all lookups failed
    return npos;
}

// checks whether specified file exists.
std::pair<std::string, std::string>
texture_bank::find_on_disk( std::string const &Texturename ) {

    std::vector<std::string> const filenames {
        Global.asCurrentTexturePath + Texturename,
        Texturename,
        paths::textures + Texturename };

    auto lookup =
        FileExists(
            filenames,
            { Global.szDefaultExt } );

    if( false == lookup.first.empty() ) {
        return lookup;
    }

    // if the first attempt fails, try entire extension list
    // NOTE: slightly wasteful as it means preferred extension is tested twice, but, eh
    return FileExists(filenames, {".dds", ".ktx2", ".tga", ".ktx", ".png", ".bmp", ".jpg", ".tex"});
}

//---------------------------------------------------------------------------
