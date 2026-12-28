#include "stdafx.h"
#include "vao.h"

bool gl::vao::use_vao = true;

namespace
{
// the attributes of all the layouts: 0-3 of basic_vertex, 4 the user data, 5 the tangent frame of the compact layout
constexpr GLuint ATTRIBUTES{6};
} // namespace

gl::vao::vao()
{
	if (!use_vao)
		return;

	glGenVertexArrays(1, HandleAddress());
}

gl::vao::~vao()
{
	if (!use_vao)
		return;

	unbind();
	glDeleteVertexArrays(1, HandleAddress());
}

void gl::vao::setup_attrib(gl::buffer &buffer, int attrib, int size, int type, int stride, int offset, bool normalized)
{
	if (use_vao) {
		bind();
		buffer.bind(buffer::targets::ARRAY_BUFFER);
		glVertexAttribPointer(attrib, size, type, normalized ? GL_TRUE : GL_FALSE, stride, reinterpret_cast<void*>(static_cast<std::intptr_t>(offset)));
		glEnableVertexAttribArray(attrib);
	}
	else {
        if (attrib == 0)
            params.clear();
		params.emplace_back(buffer, attrib, size, type, stride, offset, normalized);
		active = nullptr;
	}
}

void gl::vao::setup_ebo(buffer &e)
{
	if (use_vao) {
		bind();
        // ELEMENT_ARRAY_BUFFER is part of VAO and therefore shouldn't be managed by gl::buffer global tracker!
        // but it is needed by it for buffer data management, so eh
		e.bind(buffer::targets::ELEMENT_ARRAY_BUFFER);
	}
	else {
		ebo = &e;
		active = nullptr;
	}
}

void gl::vao::bind()
{
	using enum gl::buffer::targets;
	if (active == this)
		return;
	active = this;

	if (use_vao) {
		glBindVertexArray(Handle());
	}
	else {
		unsigned int used{0};
		for (attrib_params const &param : params) {
			used |= 1u << static_cast<unsigned int>(param.attrib);
			param.buffer.bind(ARRAY_BUFFER);
			glVertexAttribPointer(param.attrib, param.size, param.type, param.normalized ? GL_TRUE : GL_FALSE, param.stride, reinterpret_cast<void*>(static_cast<std::intptr_t>(param.offset)));
			glEnableVertexAttribArray(param.attrib);
		}

		// by their numbers: the compact layout leaves gaps, and an attribute left on would read the buffer of an earlier one
		for (GLuint i = 0; i < ATTRIBUTES; i++)
			if ((used & (1u << i)) == 0)
				glDisableVertexAttribArray(i);

		if (ebo)
			ebo->bind(ELEMENT_ARRAY_BUFFER);
		else
			gl::buffer::unbind(ELEMENT_ARRAY_BUFFER);
	}
}

void gl::vao::unbind()
{
	active = nullptr;
	if (use_vao) {
		glBindVertexArray(0);
	}
	else {
		for (GLuint i = 0; i < ATTRIBUTES; i++)
			glDisableVertexAttribArray(i);
	}
}
