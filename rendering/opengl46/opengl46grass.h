/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <functional>
#include <memory>
#include <unordered_map>
#include <glm/glm.hpp>

#include "rendering/common/grassfield.h"
#include "rendering/common/fieldinsects.h"
#include "rendering/common/moths.h"
#include "gl/shader.h"
#include "gl/vao.h"

class opengl_camera;

// grass of the heightmap terrain for the opengl 4.6 renderer (gfx::grass_field): the textures of the chunks, and the draws of
// the tiles seen, instances of a blade made up by grass.vert
class opengl46_grass : public gfx::grass_field
{
  public:
	opengl46_grass() = default;
	~opengl46_grass() override;

	// draws the grass seen by the camera. View: the modelview of the pass with the camera at its origin; Modelview: hands a
	// modelview to the model block of the draws which follow. returns: triangles drawn
	std::size_t render(opengl_camera const &Camera, glm::mat4 const &View, std::function<void(glm::mat4 const &)> const &Modelview);
	// draws the butterflies and the flies over the grass of the tiles the last render() drew (insects.vert), as many as Insects
	// says. Atlas: the atlas of the butterflies is bound at unit 4 (without it only the flies). returns: triangles drawn
	std::size_t RenderInsects(glm::mat4 const &View, std::function<void(glm::mat4 const &)> const &Modelview, gfx::FieldInsects const &Insects, bool Atlas);
	// draws the butterflies and the flies at the places of the classic terrain near the camera (gfx::InsectPlaces), the atlas of the
	// butterflies bound at unit 4 when the places have them. returns: triangles drawn
	std::size_t RenderInsectPlaces(glm::mat4 const &View, std::function<void(glm::mat4 const &)> const &Modelview, std::vector<gfx::InsectPlace> const &Places, gfx::FieldInsects const &Insects);
	// draws the swarms of moths at the lamps (gfx::moths, moths.vert): Camera the place of the camera in the world, the atlas of
	// the butterflies bound at unit 4 (the pictures of the moths). returns: triangles drawn
	std::size_t RenderMoths(glm::mat4 const &View, glm::dvec3 const &Camera, std::function<void(glm::mat4 const &)> const &Modelview, std::vector<gfx::moths::DrawnSwarm> const &Swarms);

  protected:
	void gpu_upload(std::uint64_t const Id, gfx::grass_chunk const &Source) override;
	void gpu_release(std::uint64_t const Id) override;

  private:
	struct chunk_textures
	{
		GLuint heights{0}; // R32F, the grid points
		GLuint density{0}; // RGBA8, the densities of the kinds
		GLuint holes{0}; // R8, a single texel of 0 without holes
	};

	bool init();
	bool initInsects();
	bool initMoths();

	int m_state{0}; // 0: not set up yet, 1: ready, -1: can't be used
	std::unique_ptr<gl::program> m_program;
	std::unique_ptr<gl::vao> m_vao; // without attributes, the blades are made of the numbers of their vertices
	int insectState{0}; // as m_state, for the program of the insects
	std::unique_ptr<gl::program> insectProgram;
	int mothState{0}; // as m_state, for the program of the moths
	std::unique_ptr<gl::program> mothProgram;
	std::unordered_map<std::uint64_t, chunk_textures> m_textures;
	// locations of the uniforms of the program
	struct locations
	{
		GLint tile{-1};
		GLint part{-1};
		GLint chunk{-1};
		GLint camera{-1};
		GLint lod{-1};
		GLint wind{-1};
		GLint base{-1};
		GLint tip{-1};
		GLint shape{-1};
		GLint share{-1};
		GLint dry{-1};
		GLint season{-1};
		GLint head{-1};
		GLint headshape{-1};
		GLint light{-1};
		GLint lods{-1};
	};
	locations m_uniforms;
};
