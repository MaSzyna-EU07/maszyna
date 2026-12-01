/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46snowwake.h"

#include "gl/ubo.h"

namespace
{

// read between its texels, nothing past its edge (the haze fades out before it)
GLuint makeMap(int const Side)
{
	GLuint texture{0};
	glCreateTextures(GL_TEXTURE_2D, 1, &texture);
	glTextureStorage2D(texture, 1, GL_RGBA16F, Side, Side);
	glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTextureParameteri(texture, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTextureParameteri(texture, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	std::array<float, 4> const none{0.f, 0.f, 0.f, 0.f};
	glClearTexImage(texture, 0, GL_RGBA, GL_FLOAT, none.data());
	return texture;
}

} // namespace

OpenGL46SnowWake::~OpenGL46SnowWake()
{
	if (m_map != 0)
		glDeleteTextures(1, &m_map);
	if (m_empty != 0)
		glDeleteTextures(1, &m_empty);
}

void OpenGL46SnowWake::Init()
{
	// a sampler with no texture to read from is undefined, also where the fog doesn't read it
	m_empty = makeMap(1);
	Bind();
}

void OpenGL46SnowWake::Bind() const
{
	glBindTextureUnit(static_cast<GLuint>(gl::SNOW_WAKE_TEX), (m_map != 0) ? m_map : m_empty);
}

bool OpenGL46SnowWake::gpuAllocate(int const Side)
{
	gpuRelease();
	m_map = makeMap(Side);
	Bind();
	return m_map != 0;
}

void OpenGL46SnowWake::gpuRelease()
{
	if (m_map != 0)
		glDeleteTextures(1, &m_map);
	m_map = 0;
	if (m_empty != 0)
		Bind();
}

void OpenGL46SnowWake::gpuUpload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels)
{
	if (m_map == 0)
		return;
	// from the memory of the process: the buffer the texture streaming may have bound and the alignment are put back after
	GLint unpack{0};
	GLint alignment{4};
	glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &unpack);
	glGetIntegerv(GL_UNPACK_ALIGNMENT, &alignment);
	glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
	glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
	glTextureSubImage2D(m_map, 0, X, Y, Width, Height, GL_RGBA, GL_HALF_FLOAT, Texels);
	glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(unpack));
	glPixelStorei(GL_UNPACK_ALIGNMENT, alignment);
}
