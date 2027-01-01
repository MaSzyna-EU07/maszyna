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
#include <unordered_map>
#include <vector>
#include <glm/glm.hpp>

#include "rendering/renderer.h"
#include "scene/scenenode.h"
#include "utilities/functionref.h"

namespace gfx
{

// grass of the heightmap terrain, whichever api draws it: blades made up by the vertex shader (grass.vert) where the grass is
// painted, in the chunks near the camera.
//
// a chunk is cut into tiles; each tile visible within the reach of the grass is drawn as instances of a blade, as many as
// its densest kind and its distance ask for. a blade finds its place, its kind and its shape from its number, so the same
// blades stand at the same places in every frame. further away the blades thin out and grow wider, and fade out at the end
// of the reach. the heights, the densities and the holes of a chunk are kept in textures, made by the renderer (the gpu_
// functions) when the chunk comes near; what is drawn in a frame is worked out here (prepare())
class grass_field
{
  public:
	virtual ~grass_field() = default;

	// see gfx_renderer::Terrain_Grass()
	void update(std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks);
	// drops everything made on the gpu, e.g. when the context goes
	void clear();
	bool empty() const
	{
		return m_chunks.empty();
	}

	static int constexpr tiles{16}; // along a side of a chunk

	// what a frame draws (the uniforms of grass.vert): the same for all draws
	struct frame_draw
	{
		glm::vec4 lod{0.f}; // grass_lod
		glm::vec4 season{0.f}; // grass_season
		glm::vec4 wind{0.f}; // grass_wind
	};
	// a chunk with tiles seen, drawn relative to its corner
	struct chunk_draw
	{
		std::uint64_t id{0}; // of the chunk, as the renderer got it in gpu_upload()
		glm::dvec3 offset{0.0}; // of the corner from the camera, the heights as they are
		glm::vec4 chunk{0.f}; // grass_chunk
		glm::vec4 camera{0.f}; // grass_camera
		std::array<glm::vec4, 4> base{};
		std::array<glm::vec4, 4> tip{};
		std::array<glm::vec4, 4> shape{};
		std::array<glm::vec4, 4> dry{};
		// the plants of the kinds: the colour of the head and the archetype; the length, width, droop and awns of the head; the
		// translucency and the sheen; the distances of the kind (as frame_draw::lod) and how much wider its blades grow as they thin out
		std::array<glm::vec4, 4> head{};
		std::array<glm::vec4, 4> headshape{};
		std::array<glm::vec4, 4> light{};
		std::array<glm::vec4, 4> lods{};
		glm::vec4 share{0.f};
		std::size_t first{0}; // tiles drawn, in tile_draws()
		std::size_t count{0};
		float nearest{0.f}; // distance to the nearest of its tiles; the chunks are drawn from the nearest one
		bool placed{false}; // of a scenery put onto a body: turned by its frame
		glm::mat4 turn{1.f};
		// the modelview of the chunk under View: moved to its corner, and turned into the world when it's placed
		glm::mat4 modelview(glm::mat4 const &View) const;
		// the table of the kinds given to another draw
		void kindsInto(chunk_draw &Draw) const;
	};
	// a tile drawn: Count instances of a strip of Vertices vertices, the plant with the most of them of the kinds of the tile (see
	// plant_vertices()); the plants of the others repeat their last vertex
	struct tile_draw
	{
		glm::vec4 tile{0.f}; // grass_tile
		glm::vec4 part{0.f}; // grass_part
		int count{0};
		int segments{0};
		float distance{0.f}; // to the box of the tile; the tiles of a chunk are drawn from the nearest one
		int vertices{0};
		bool hosts{true}; // the insects of the tile go by this draw: one of the draws of the tile
	};
	// the vertices of the strip of a plant of the archetype (heightmap::grass_archetype) made of Segments segments of its stalk; the
	// same as plant_vertices() of grass.vert
	static int plant_vertices(int const Archetype, int const Segments);
	// gfx.grass.natural: what a draw of a tile holds, in the segments of tile_draw::part as grass_natural.glsl reads it
	enum class Layer
	{
		plants, // the crops, and all the grass without the setting
		blades,
		stems
	};
	static int constexpr layerStep{16};
	static int constexpr swardParts{4}; // the sward is drawn by the squares a tile is cut into, so many along its side
	// the spikelets of a stem of so many segments, and the vertices of the strip of a blade or a stem; as natural_plant() has them
	static int Spikelets(int Segments);
	static int SwardVertices(Layer Kind, int Segments);
	// the draws of the grass seen from Camera: false when there is nothing to draw (grass off, no chunks or kinds), the draws of
	// the last call are left then. Visible: whether the bounds of a tile are seen
	bool prepare(glm::dvec3 const &Camera, std::function<bool(scene::bounding_area const &)> const &Visible);
	frame_draw const &frame() const
	{
		return m_frame;
	}
	std::vector<chunk_draw> const &chunk_draws() const
	{
		return m_chunkdraws;
	}
	std::vector<tile_draw> const &tile_draws() const
	{
		return m_tiledraws;
	}
	// the triangles of the draws prepared
	std::size_t triangles() const
	{
		return m_triangles;
	}

  protected:
	// the textures of the chunk Id made of Source: heights (R32F, the grid points, cells + 1 along a side), densities (RGBA8, the
	// densities of the kinds side by side, samples + 1 along a side), holes (R8, a single texel of 0 without holes)
	virtual void gpu_upload(std::uint64_t const Id, gfx::grass_chunk const &Source) = 0;
	// the textures of the chunk go; nothing when it has none
	virtual void gpu_release(std::uint64_t const Id) = 0;

  private:
	struct tile
	{
		// of the ground
		float low{0.f};
		float high{0.f};
		std::array<float, 4> most{}; // the highest density of each kind of the chunk within the tile, 0..1
	};
	struct chunk
	{
		std::uint64_t version{0};
		glm::dvec2 corner{0.0};
		float size{0.f};
		int cells{0};
		int samples{0};
		std::array<int, 4> kinds{-1, -1, -1, -1};
		std::array<tile, tiles * tiles> parts;
		bool uploaded{false}; // has its textures
		bool listed{false}; // in the last list given
		bool placed{false}; // see gfx::grass_chunk
		glm::dvec3 origin{0.0};
		glm::dmat3 frame{1.0};
		// a point of the world in the axes of the chunk (the scenery's), and back: the same point unless the chunk is placed
		glm::dvec3 to_chunk(glm::dvec3 const &World) const;
		glm::dvec3 to_world(glm::dvec3 const &Point) const;
	};

	// what prepare() works out the draws of every chunk of a frame with
	struct prepare_pass
	{
		glm::dvec3 camera{0.0};
		float reach{0.f}; // where the grass of the frame ends
		float multiplier{0.f}; // of the density
	};
	// adds the draw of a chunk, relative to its corner, the heights as they are; the table of its kinds is left to be filled in.
	// Nearest: the distance of its first tile seen
	chunk_draw &begin_chunk(std::uint64_t Id, chunk const &Chunk, prepare_pass const &Pass, float Nearest);
	// the draws of the tiles of a chunk seen, added to those of prepare()
	void prepare_chunk(std::uint64_t const Id, chunk const &Chunk, prepare_pass const &Pass, function_ref<bool(scene::bounding_area const &)> const Visible);
	// a layer of the sward as the kinds of a chunk give it
	struct SwardLayer
	{
		Layer layer{Layer::blades};
		glm::vec4 share{0.f}; // of each kind against the densest
		float densest{0.f}; // plants per square metre
		float whole{0.f}; // metres it is drawn whole up to
	};
	// a square of a tile the sward is drawn by
	struct SwardSquare
	{
		glm::vec4 most{0.f}; // the densest place of each kind in the tile
		glm::vec4 place{0.f}; // x, y: the corner in the chunk; z, w: the number of the square in the world
		float side{0.f};
		float distance{0.f};
	};
	// a chunk whose sward is drawn
	struct ChunkSeen
	{
		std::uint64_t id{0};
		chunk const &source;
		glm::dvec3 camera{0.0}; // in the axes of the chunk
		float tallest{0.f}; // of its plants
		bool drawn{false}; // it has a draw in this frame already
		std::array<bool, tiles * tiles> const &planted; // the tiles whose crops are drawn, which have the insects of the tile already
	};
	// the draw of a layer of the sward in the square, after the others; false when nothing of it is drawn there
	bool addSward(SwardSquare const &Square, SwardLayer const &Sward, prepare_pass const &Pass, bool Hosts);
	// the draws of the sward of a chunk seen, after those of its crops
	void prepareSward(ChunkSeen const &Seen, chunk_draw const &Table, std::array<SwardLayer, 2> const &Sward, prepare_pass const &Pass, function_ref<bool(scene::bounding_area const &)> const Visible);
	void upload(std::uint64_t const Id, chunk &Chunk, gfx::grass_chunk const &Source);
	void release(std::uint64_t const Id, chunk &Chunk);

	std::vector<gfx::grass_kind> m_kinds;
	std::unordered_map<std::uint64_t, chunk> m_chunks;
	frame_draw m_frame;
	std::vector<chunk_draw> m_chunkdraws;
	std::vector<tile_draw> m_tiledraws;
	std::size_t m_triangles{0};
};

} // namespace gfx
