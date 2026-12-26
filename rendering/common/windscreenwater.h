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
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "gl/ubo.h"
#include "interfaces/ITexture.h"
#include "utilities/Classes.h"

struct opengl_material;
class TModel3d;
class TSubModel;
class TDynamicObject;

namespace gfx
{

// the water on the windscreens of the cab of the train, simulated on the gpu, whichever api runs it.
//
// a glass is a material of mat_rain_windscreen (one with a mask of the wipers) in the model of the cab of the train, up to
// gl::WATER_SLOTS of them; the material is told its slot in its param water_slot (1 + the slot, the drawing of the glass reads
// the water of the slot where it's there, mat_rain_windscreen.frag). the water lies in the coordinates of the texture of the glass
// (uv), as the mask does. the map of a glass is made here from the triangles of the model with its material: for the texels of
// the uv on the glass, the step along the glass (metres, the space of the model of the cab) for a step of u and of v, and which
// way is out of the cab; the passes of the gpu bake the mask of the wipers into it. once a frame the step of the simulation is
// worked out here (the time, the rain or snow, gravity and the air against the cab in the space of its model, the blades) and
// the passes run it (water_*.comp: the landing drops, the drops moving and carried by the blades, the grids, the drops flowing
// together); what they keep and the glasses read is the storage of the water (water.glsl, gl::WATER_*_OFFSET)
class windscreen_water
{
  public:
	// what the renderer gives: the materials of its manager, which get their slots
	struct host
	{
		std::function<opengl_material *(material_handle)> material;
	};

	windscreen_water() = default;
	virtual ~windscreen_water() = default;
	windscreen_water(windscreen_water const &) = delete;
	windscreen_water &operator=(windscreen_water const &) = delete;

	void set_host(host Host)
	{
		m_host = std::move(Host);
	}
	// whether the passes could be made
	bool available();
	// once a frame, before the colour passes: the cab of the train followed, the step of the simulation run. Seconds: of the
	// simulation since the frame before (0 when it's paused)
	void update(double Seconds);
	// whether the glasses need the cells of the rain worked out: the cab of the train has a glass with drops, not of the snow (or
	// the simulation isn't used, the cab not looked at)
	bool wants_rain_cells();
	// whether a glass in the view may ask the post-processing for its drops and haze in the velocity target (mat_rain_windscreen,
	// mat_bugs_windscreen, mat_snow_windscreen): the cab seen from inside has such a glass, or the view is not from the cab
	// (the glasses of any vehicle may be seen then), or the cab isn't looked at
	bool wants_glass_requests();
	// the materials let go of their slots, the glasses forgotten (the storage stays as it is, unused)
	void release();
	// the textures of the masks of the wipers of the glasses changed (gfx::wiper_rubber::Masks put a mask worked out from the
	// rubbers of the blades in, or gave the materials their textures back): the masks the materials have now baked again
	void masks_changed();
	std::string info() const;

  protected:
	// the glasses forgotten and the programs taken as not made yet (the renderer let go of them), made again when next needed
	void reset();
	// the programs and the storage; false: the simulation can't be used, the glasses make their water up
	virtual bool gpu_init() = 0;
	// the slot set up for a glass: its drops, its grid and its paths cleared, its header saying it isn't simulated (until the
	// first step), the axes of its map (two vec4 a texel, gl::WATER_MAP x WATER_MAP texels, see water.glsl) put in the storage
	virtual void gpu_setup(std::size_t Slot, std::vector<glm::vec4> const &Axes) = 0;
	// the mask of the wipers of a glass (a texture of the renderer) baked into its map; false when the texture isn't ready yet
	// (tried again with the next frame)
	virtual bool gpu_bake(std::size_t Slot, texture_handle Mask, gl::water_ubs const &Block) = 0;
	// the step of the simulation of the glasses Block says are simulated; Tries: the most landings tried on a glass
	virtual void gpu_step(gl::water_ubs const &Block, std::uint32_t Tries) = 0;
	// the snow of a glass of the snow laid together from the sprites of its atlas into its layer, after the step
	// (water_snowlayer.comp; Block.counts: z the glass, w the step); Atlas, Normal: the atlas of the snow and its normal map (textures
	// of the renderer); false when they aren't ready yet
	virtual bool gpu_snow_layer(std::size_t Slot, texture_handle Atlas, texture_handle Normal, gl::water_ubs const &Block) = 0;

  private:
	struct glass
	{
		material_handle material{null_handle};
		TSubModel *submodel{nullptr}; // the first piece of the glass in the cab, for the material it has now
		texture_handle mask{null_handle};
		float densest{0.f}; // the most metres squared a unit of the uv holds
		float area{0.f}; // metres squared of the glass
		double landings{0.0}; // the share of a landing left over from the steps before
		bool baked{false};
		bool snow{false}; // a glass of the snow (mat_snow_windscreen), else of the water
	};

	// the glasses of the model of a cab found and set up
	void build(TModel3d &Cab);
	// the triangles of a glass laid into its map; Inside: a point inside the cab
	void rasterize(TSubModel const *Submodel, material_handle Material, glm::vec3 const &Inside, std::vector<glm::vec4> &Axes) const;
	// the steps of build(): the material of a submodel of the cab noted, a glass made
	void noteMaterial(TSubModel const *Submodel, std::vector<material_handle> &materials);
	void buildGlass(TSubModel *root, material_handle const material, glm::vec3 const &inside);
	// the steps of update(): the glasses made anew for another cab or other materials, the masks of the wipers baked into the maps
	// once the textures are there, the landings of the step tried on a glass (returned; Pace: the drops coming in a second to a
	// square metre facing them) and the state of the glass in the log
	void follow_cab(TDynamicObject const *Vehicle);
	void bake_masks(gl::water_ubs &Block);
	std::uint32_t land_on_glass(std::size_t const Slot, float const Pace, double const Seconds, gl::water_ubs &Block);
	void log_glass(std::size_t const Slot, int const Kind, bool const Snowed);
	// the slots given to the materials of the glasses (every frame: a material made anew takes its default params)
	void assign(bool Assigned);
	// the snow of the glasses of the snow Block says are simulated laid together, after the step
	void lay_snow(gl::water_ubs const &Block);

  protected:
	// where the layer of the snow of a glass lies (water.glsl): the rectangle of the uv its map holds the glass in (the corner and
	// the size, the bits of floats) and the texels of the layer across and down, as the glass is wide and high in metres (0 when
	// the map holds no glass or the glass has no layer)
	// the eight uint the renderer puts at gl::WATER_LAYER_INFO_OFFSET for the glass of Slot (set up with its map Axes): the cab has
	// one layer, for its first glass of the snow, the others get none (zeros)
	std::array<std::uint32_t, 8> layer_info(std::size_t Slot, std::vector<glm::vec4> const &Axes);

  private:

	host m_host;
	int m_state{0}; // 0: not set up yet, 1: ready, -1: can't be used
	TDynamicObject const *m_vehicle{nullptr};
	TModel3d const *m_cab{nullptr};
	std::vector<material_handle> m_cabmaterials; // the materials of the cab (for the glasses with rain it has, wants_rain_cells())
	std::vector<std::pair<material_handle, int>> m_kinds; // the materials of the cab with a mask of the wipers, what kind of glass they were
	std::array<glass, gl::WATER_SLOTS> m_glasses{};
	std::size_t m_glasscount{0};
	int m_layerslot{-1}; // the glass with the layer of the snow, -1 none
	std::array<int, gl::WATER_SLOTS> m_logged{-1, -1, -1, -1}; // what the log last said of each glass (baked, snow, the shader, simulated)
	int m_layerlogged{-1}; // what the log last said of the layer of the snow
	glm::vec4 m_bladesbefore{-1.f};
	double m_time{0.0}; // seconds the simulation runs
	std::uint32_t m_step{0};
	std::uint32_t m_tries{0}; // landings tried in the last step, all glasses
	int m_snowmap{0}; // the map of the snow of the glasses the next step reads (0, 1)
};

} // namespace gfx
