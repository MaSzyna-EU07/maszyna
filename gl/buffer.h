#pragma once

#include <array>
#include <cstddef>
#include <span>

#include "object.h"
#include "bindable.h"
#include "utilities/bytes.h"

namespace gl
{
    class buffer : public object
    {
		thread_local static std::array<GLuint, 13> binding_points;

    public:
        enum class targets
        {
            ARRAY_BUFFER = 0,
            ATOMIC_COUNTER_BUFFER,
            COPY_READ_BUFFER,
            COPY_WRITE_BUFFER,
            DISPATCH_INDIRECT_BUFFER,
            DRAW_INDIRECT_BUFFER,
            ELEMENT_ARRAY_BUFFER, // ELEMENT_ARRAY_BUFFER is part of VAO and therefore shouldn't be managed by global tracker!
            PIXEL_PACK_BUFFER,
            PIXEL_UNPACK_BUFFER,
            SHADER_STORAGE_BUFFER,
            TEXTURE_BUFFER,
            TRANSFORM_FEEDBACK_BUFFER,
            UNIFORM_BUFFER
        };

	protected:
        static GLenum glenum_target(targets target);

    public:
        buffer();
        ~buffer();

        void bind(targets target) const;
        void bind_base(targets target, GLuint index) const;
        static void unbind(targets target);
		static void unbind();

        void allocate(targets target, GLsizeiptr size, GLenum hint) const;
        // size: in bytes
        template <typename T> void upload(targets target, const T *data, int offset, GLsizeiptr size) const
        {
            upload_bytes(target, bytes_of(data, static_cast<std::size_t>(size)), offset);
        }
        template <typename T> void download(targets target, T *data, int offset, GLsizeiptr size) const
        {
            download_bytes(target, writable_bytes_of(data, static_cast<std::size_t>(size)), offset);
        }

    private:
        void upload_bytes(targets target, std::span<std::byte const> data, int offset) const;
        void download_bytes(targets target, std::span<std::byte> data, int offset) const;
    };
}
