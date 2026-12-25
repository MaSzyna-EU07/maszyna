#include "stdafx.h"
#include "vao.h"

bool gl::vao::use_vao = true;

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
	if (active == this)
		return;
	active = this;

	if (use_vao) {
		glBindVertexArray(Handle());
	}
	else {
		for (attrib_params const &param : params) {
			param.buffer.bind(gl::buffer::targets::ARRAY_BUFFER);
			glVertexAttribPointer(param.attrib, param.size, param.type, param.normalized ? GL_TRUE : GL_FALSE, param.stride, reinterpret_cast<void*>(static_cast<std::intptr_t>(param.offset)));
			glEnableVertexAttribArray(param.attrib);
		}

		for (size_t i = params.size(); i < 5; i++)
			glDisableVertexAttribArray(static_cast<GLuint>(i));

		if (ebo)
			ebo->bind(gl::buffer::targets::ELEMENT_ARRAY_BUFFER);
		else
			gl::buffer::unbind(gl::buffer::targets::ELEMENT_ARRAY_BUFFER);
	}
}

void gl::vao::unbind()
{
	active = nullptr;
	if (use_vao) {
		glBindVertexArray(0);
	}
	else {
		for (size_t i = 0; i < 4; i++)
			glDisableVertexAttribArray(static_cast<GLuint>(i));
	}
}
