/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46fireworks.h"

#include <format>
#include <functional>

#include "rendering/common/moths.h"
#include "utilities/Logs.h"

bool OpenGL46Fireworks::init()
{
	if (tried)
	{
		return program != nullptr;
	}
	tried = true;
	try
	{
		gl::shader const vertex("fireworks.vert");
		gl::shader const fragment("fireworks.frag");
		program = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog(std::format("can't use the shader of the fireworks: {}", e.what()));
		return false;
	}
	vao = std::make_unique<gl::vao>();
	return true;
}

std::size_t OpenGL46Fireworks::Render(glm::mat4 const &View, glm::dvec3 const &Camera, float const Pixel, function_ref<void(glm::mat4 const &)> const Modelview, std::vector<simulation::FireworksShow::Shell> const &Shells)
{
	if (Shells.empty() || (false == init()))
	{
		return 0;
	}
	// the uniforms of fireworks.vert
	GLint constexpr seed{0};
	GLint constexpr kind{1};
	GLint constexpr shape{2};
	GLint constexpr pixel{3};
	program->bind();
	vao->bind();
	::glDisable(GL_CULL_FACE);
	::glBlendFunc(GL_SRC_ALPHA, GL_ONE);
	::glUniform1f(pixel, Pixel);
	std::size_t triangles{0};
	for (auto const &shell : Shells)
	{
		// up along +y in the local axes of the body at the shell
		Modelview(gfx::LocalAxesView(glm::translate(View, glm::vec3{shell.origin - Camera}), shell.origin));
		auto const values{shell.Shape()};
		::glUniform1ui(seed, shell.seed);
		::glUniform1ui(kind, static_cast<GLuint>(shell.kind));
		::glUniform4f(shape, values.x, values.y, values.z, values.w);
		::glDrawArrays(GL_TRIANGLES, 0, shell.Vertices());
		triangles += static_cast<std::size_t>(shell.Vertices()) / 3;
	}
	::glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	::glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	return triangles;
}
