#include "stdafx.h"
#include "buffer.h"

GLenum gl::buffer::glenum_target(gl::buffer::targets target)
{
	static std::array<GLenum, 13> const mapping =
    {
        GL_ARRAY_BUFFER,
        GL_ATOMIC_COUNTER_BUFFER,
        GL_COPY_READ_BUFFER,
        GL_COPY_WRITE_BUFFER,
        GL_DISPATCH_INDIRECT_BUFFER,
        GL_DRAW_INDIRECT_BUFFER,
        GL_ELEMENT_ARRAY_BUFFER,
        GL_PIXEL_PACK_BUFFER,
        GL_PIXEL_UNPACK_BUFFER,
        GL_SHADER_STORAGE_BUFFER,
        GL_TEXTURE_BUFFER,
        GL_TRANSFORM_FEEDBACK_BUFFER,
        GL_UNIFORM_BUFFER
    };
    return mapping[static_cast<std::size_t>(target)];
}

void gl::buffer::bind(targets target) const
{
    if (binding_points[static_cast<std::size_t>(target)] == Handle())
        return;

    glBindBuffer(glenum_target(target), Handle());
    binding_points[static_cast<std::size_t>(target)] = Handle();
}

void gl::buffer::bind_base(targets target, GLuint index) const
{
    glBindBufferBase(glenum_target(target), index, Handle());
    binding_points[static_cast<std::size_t>(target)] = Handle();
}

void gl::buffer::unbind(targets target)
{
    if( binding_points[ static_cast<std::size_t>(target) ] == 0 ) { return; }

    glBindBuffer(glenum_target(target), 0);
    binding_points[static_cast<std::size_t>(target)] = 0;
}

void gl::buffer::unbind()
{
	for (size_t i = 0; i < std::size(binding_points); i++)
		unbind(static_cast<targets>(i));
}

gl::buffer::buffer()
{
    glGenBuffers(1, HandleAddress());
}

gl::buffer::~buffer()
{
    // forget the bindings of this buffer; gl can hand its name to a new buffer,
    // which the tracker would then treat as already bound and skip the bind
    for (auto &point : binding_points)
        if (point == Handle())
            point = 0;
    glDeleteBuffers(1, HandleAddress());
}

void gl::buffer::allocate(targets target, GLsizeiptr size, GLenum hint) const
{
    bind(target);
    glBufferData(glenum_target(target), size, nullptr, hint);
}

void gl::buffer::upload_bytes(targets target, std::span<std::byte const> data, int offset) const
{
    bind(target);
    glBufferSubData(glenum_target(target), offset, static_cast<GLsizeiptr>(data.size()), data.data());
}

void gl::buffer::download_bytes(targets target, std::span<std::byte> data, int offset) const
{
    bind(target);
    glGetBufferSubData(glenum_target(target), offset, static_cast<GLsizeiptr>(data.size()), data.data());
}

thread_local std::array<GLuint, 13> gl::buffer::binding_points;
