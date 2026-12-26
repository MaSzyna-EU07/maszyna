#include "stdafx.h"
#include "pbo.h"

void gl::pbo::request_read(int x, int y, int lx, int ly, int pixsize, GLenum format, GLenum type)
{
    using enum targets;
    int s = lx * ly * pixsize;
    if (s != size)
        allocate(PIXEL_PACK_BUFFER, s, GL_STREAM_DRAW);
    size = s;

    data_ready = false;
    sync.reset();

    bind(PIXEL_PACK_BUFFER);
    glReadPixels(x, y, lx, ly, format, type, nullptr);
    unbind(PIXEL_PACK_BUFFER);

    sync.emplace();
}

bool gl::pbo::read_bytes(std::span<std::byte> data)
{
    is_busy();

    if (!data_ready)
        return false;

    if (std::ssize(data) != size)
        return false;

    download(targets::PIXEL_PACK_BUFFER, data.data(), 0, size);
    unbind(targets::PIXEL_PACK_BUFFER);
    data_ready = false;

    return true;
}

bool gl::pbo::is_busy()
{
    if (!sync)
        return false;

    if (sync->is_signalled())
    {
        data_ready = true;
        sync.reset();
        return false;
    }

    return true;
}
