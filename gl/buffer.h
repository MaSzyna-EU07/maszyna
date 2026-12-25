#pragma once

#include <array>

#include "object.h"
#include "bindable.h"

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
	    void upload(targets target, const void *data, int offset, GLsizeiptr size) const;
	    void download(targets target, void *data, int offset, GLsizeiptr size) const;
    };
}
