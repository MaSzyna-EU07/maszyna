#include "stdafx.h"
#include "ubo.h"

gl::ubo::ubo(size_t size, int idx, GLenum hint) : index(idx)
{
    allocate(buffer::UNIFORM_BUFFER, size, hint);
    bind_uniform();
}

void gl::ubo::bind_uniform() const
{
    bind_base(buffer::UNIFORM_BUFFER, index);
}

void gl::ubo::update(const uint8_t *data, int offset, GLsizeiptr size) const
{
    upload(buffer::UNIFORM_BUFFER, data, offset, size);
}

void gl::ubo::update(std::span<std::byte const> Data, int const Offset) const
{
    upload(buffer::UNIFORM_BUFFER, Data.data(), Offset, static_cast<GLsizeiptr>(Data.size()));
}
