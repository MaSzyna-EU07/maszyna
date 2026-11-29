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
	std::size_t render_insects(glm::mat4 const &View, std::function<void(glm::mat4 const &)> const &Modelview, gfx::field_insects const &Insects, bool Atlas);
	// draws the butterflies and the flies at the places of the classic terrain near the camera (gfx::insect_places), the atlas of the
	// butterflies bound at unit 4 when the places have them. returns: triangles drawn
	std::size_t render_insect_places(glm::mat4 const &View, std::function<void(glm::mat4 const &)> const &Modelview, std::vector<gfx::insect_place> const &Places, gfx::field_insects const &Insects);
	// draws the swarms of moths at the lamps (gfx::moths, moths.vert): Camera the place of the camera in the world, the textures of
	// the material animals/cmy bound at units 1 .. 3 (the animation) and 4 (the picture). returns: triangles drawn
	std::size_t render_moths(glm::mat4 const &View, glm::dvec3 const &Camera, std::function<void(glm::mat4 const &)> const &Modelview, std::vector<gfx::moths::drawn> const &Swarms);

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
	bool init_insects();
	bool init_moths();

	int m_state{0}; // 0: not set up yet, 1: ready, -1: can't be used
	std::unique_ptr<gl::program> m_program;
	std::unique_ptr<gl::vao> m_vao; // without attributes, the blades are made of the numbers of their vertices
	int m_insectstate{0}; // as m_state, for the program of the insects
	std::unique_ptr<gl::program> m_insectprogram;
	int m_mothstate{0}; // as m_state, for the program of the moths
	std::unique_ptr<gl::program> m_mothprogram;
	std::unordered_map<std::uint64_t, chunk_textures> m_textures;
	// locations of the uniforms of the program
	struct locations
	{
		GLint tile{-1}, part{-1}, chunk{-1}, camera{-1}, lod{-1}, wind{-1};
		GLint base{-1}, tip{-1}, shape{-1}, share{-1}, dry{-1}, season{-1};
	} m_uniforms;
};
