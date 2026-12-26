#pragma once

#include "buffer.h"
#include "fence.h"
#include "utilities/bytes.h"
#include <optional>

namespace gl {
    class pbo : public buffer
    {
        std::optional<fence> sync;
        int size = 0;
        bool data_ready;

    public:
        void request_read(int x, int y, int lx, int ly, int pixsize = 4, GLenum format = GL_RGBA, GLenum type = GL_UNSIGNED_BYTE);
        template <typename T> bool read_data(int lx, int ly, T *data, int pixsize = 4)
        {
            return read_bytes(writable_bytes_of(data, static_cast<std::size_t>(lx * ly * pixsize)));
        }
        bool is_busy();

    private:
        bool read_bytes(std::span<std::byte> data);
    };
}
