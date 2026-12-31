/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the walk of the scene shared by the renderers: the decisions of
// what is drawn in a pass (the sections, cells, tracks, shapes, models, instances, vehicles, the cab, the translucent parts),
// in which order, with which material, transform and level of detail. a renderer derives from it and gets the draws through
// the walk_* methods: the opengl renderer makes them at once (the same gl calls in the same order as before the walk was
// shared), the vulkan renderer records them. what the backend may draw itself (the gpu culling of the opengl renderer) is
// asked about with the walk_* methods which do nothing by default.
//
// the walk keeps the state of the draw in model_ubs (the block of the model of the shaders) and the transform on the matrix
// stack of OpenGLMatrices (a cpu stack, despite the name)

#pragma once

#include "physics/vehicletypes.h"
#include "rendering/common/highlight.h"
#include "rendering/geometrybank.h"
#include "rendering/openglcamera.h"
#include "scene/scene.h"
#include "world/Track.h"
#include "world/TrackSleepers.h"
#include "model/material.h"
#include "gl/ubo.h"
#include "rendering/common/instancecull.h"
#include "rendering/common/walkrules.h"
#include "world/Traction.h"

#include <array>
#include <functional>
#include <optional>
#include <span>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

class TAnimModel;
class TDynamicObject;
class TModel3d;
class TSubModel;
class TTraction;
class TMemCell;
struct material_data;
struct catenary_solid;
struct lighting_data;

namespace gfx
{

// the material a submodel is drawn with: its own, or for one of the replacable skins (below zero) that skin of the set, if there's any
inline material_handle drawnMaterial(material_handle const Material, material_handle const *Skins)
{
	if (Material >= 0)
	{
		return Material;
	}
	return (Skins != nullptr ? Skins[-Material] : null_handle);
}

class scene_walk
{
  public:
	virtual ~scene_walk() = default;

  protected:
	// types
	enum class rendermode
	{
		none,
		color,
		shadows,
		reflections,
		pickcontrols,
		pickscenery
	};

	struct debug_stats
	{
		int dynamics{0};
		int models{0};
		int submodels{0};
		int paths{0};
		int traction{0};
		int shapes{0};
		int lines{0};
		int particles{0};
		int drawcalls{0};
		int instanced_drawcalls{0}; // drawcalls issued via instanced render path (one per TModel3d batch)
		int instances{0}; // total instances drawn via instanced render path
		int triangles{0};

		debug_stats &operator+=(const debug_stats &Right)
		{
			dynamics += Right.dynamics;
			models += Right.models;
			submodels += Right.submodels;
			paths += Right.paths;
			traction += Right.traction;
			shapes += Right.shapes;
			lines += Right.lines;
			particles += Right.particles;
			drawcalls += Right.drawcalls;
			instanced_drawcalls += Right.instanced_drawcalls;
			instances += Right.instances;
			return *this;
		}
	};

	using section_sequence = std::vector<scene::basic_section *>;
	using distancecell_pair = std::pair<double, scene::basic_cell *>;
	using cell_sequence = std::vector<distancecell_pair>;

	struct renderpass_config
	{
		opengl_camera pass_camera;
		opengl_camera viewport_camera;
		rendermode draw_mode{rendermode::none};
		float draw_range{0.0f};
		// depth range of the projection of a color pass; the far plane is only the end of the range which is drawn,
		// as the projection matrix itself has none
		float znear{0.0f};
		float zfar{0.0f};
		debug_stats draw_stats;
	};

	// an instance of a bucket of a scene cell, queued to be drawn by Render_Instanced()
	struct queued_instance
	{
		scene::basic_cell::instance_bucket const *bucket;
		std::size_t index; // of the instance and its record in the bucket
	};

	// the programs of the draws which aren't drawn with the programs of their materials
	enum class walk_shader
	{
		pick, // a colour for the picking of the scenery or the controls
		pick_surface, // the gradient of a touch screen for the picking of the controls
		pick_alpha, // pick with the alpha test of the texture
		line, // the wires of the traction and the lines
		line_shadow, // the shadows of the wires of the traction, blown aside by the wind as the wires are drawn (wire_sway.glsl)
		billboard, // the glare of a lamp
		freespot // the point of light of a lamp
	};

	// how far the reflection pass draws the simplified versions of things, as if they were farther away
	static int constexpr EU07_REFLECTIONFIDELITYOFFSET{reflectionFidelityOffset};

	// the walk
	void Render(scene::basic_region *Region);
	void Render(section_sequence::iterator First, section_sequence::iterator Last);
	// the large shapes of a section drawn, and its visible cells put in the queue
	void renderSectionShapes(scene::basic_section const &Section);
	void queueCells(scene::basic_section &Section);
	void Render(cell_sequence::iterator First, cell_sequence::iterator Last);
	// the parts of a cell: what lies in the banks of the section (the tracks alone with Tracksonly), then what has its own buffers: the
	// opaque models and vehicles, what the reflections show of them, and the models as they're picked
	void renderCellBanks(scene::basic_cell const &Cell, bool const Tracksonly);
	void renderCellModels(scene::basic_cell const &Cell);
	void renderCellVehicles(scene::basic_cell const &Cell);
	void renderCellReflections(scene::basic_cell const &Cell);
	void renderCellPicking(scene::basic_cell const &Cell);
	// draws the instances gathered from the cells of the pass
	void flushInstances();
	void Render(scene::shape_node const &Shape, bool const Ignorerange);
	// the far terrain (gfx.terrain.far, scene/farterrain.h) beyond the grid of the sections drawn within Range, seen by the side planes of
	// the view, not cut off by its far plane
	void renderFarTerrain(scene::basic_region const &Region, float const Range);
	void Render(TAnimModel *Instance);
	// which instances the pass draws by their distance and their size
	InstanceLimits instanceLimits() const;
	// the steps of Render(TAnimModel *): the square of the distance the instance is drawn at in the pass, scaled as the pass does it,
	// or none past the range of the reflections; whether it's drawn at that distance, neither out of range nor too small; the draw of
	// its model at the place, angles and scale of the instance
	std::optional<double> instanceSquareDistance(TAnimModel const &Instance) const;
	bool instanceInRange(TAnimModel *Instance, double const distancesquared) const;
	void drawInstanceModel(TAnimModel const *Instance, float const distancesquared);
	// the place, the axes, the angles and the scale of the instance put on the matrix stack
	void placeInstance(TAnimModel const &Instance) const;
	// batched render path for many TAnimModel instances that share the same TModel3d.
	// Caller guarantees every instance was instanceable when bucketed (no per-instance lights,
	// no submodel animation, same replacable skins); the records of the instances tell which
	// ones still are. Instances are individually frustum/distance culled by their records, the
	// TAnimModel itself is read only for the first instance drawn. Each lod band drawn counts as
	// one instanced_drawcall in draw_stats; the instances drawn are added to the instances counter.
	// Bandcounts, when given, gets the number of instances drawn in each lod band.
	void Render_Instanced(TModel3d *Model, std::vector<queued_instance> const &Instances, std::vector<std::uint32_t> *Bandcounts = nullptr);
	// the steps of Render_Instanced(): the bounds of the levels of detail of the model (returns whether any piece of it is drawn in the
	// pass), an instance culled and placed (visibleInstanceDistance() none: culled), the instances ordered by the bands, a band drawn
	struct instanced_batch;
	bool collectInstanceLodBounds(TModel3d const *Model, material_handle const *Skins);
	std::optional<double> visibleInstanceDistance(scene::basic_cell::instance_record const &record, glm::dvec3 const &location, InstanceLimits const &limits) const;
	void prepareInstancedBatch(instanced_batch &Batch, TAnimModel *instance);
	glm::mat4 instancedModelview(instanced_batch const &Batch, scene::basic_cell::instance_record const &record, glm::dvec3 const &location, std::uint32_t const lightbits) const;
	void addInstanceSurvivor(instanced_batch &Batch, queued_instance const &queued);
	void sortInstanceSurvivors(instanced_batch const &Batch, std::size_t const walkcount);
	void drawInstanceBand(instanced_batch const &Batch, std::size_t const band, std::uint32_t const baseinstance, int const alpha);
	// draws the model for instances placed in the instance buffer from Base on, at the level of detail of the squared distance
	void drawInstancedModel(TModel3d *Model, material_handle const *Skins, int const Alpha, float const Squaredistance, std::size_t const Count, std::uint32_t const Base);
	// adds the bucketed instances of a scene cell to the frame-level buckets drawn by Render_Instanced(),
	// less the ones their records show to be out of sight in the current render pass
	void Queue_Instances(scene::basic_cell const *Cell);
	struct queue_limits;
	void refreshBucketRecords(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket, glm::dvec3 const &Origin);
	bool recordOutOfSight(scene::basic_cell::instance_record const &Record, scene::basic_cell::instance_bucket_cache const &Cache, queue_limits const &Limits) const;
	// makes the records of the instances held by a bucket of a scene cell, with locations relative to Origin
	void Update_Instance_Records(TModel3d const *Model, scene::basic_cell::instance_bucket const &Bucket, glm::dvec3 const &Origin);
	// the opaque instances of a scene cell which aren't drawn with the others of their model, made anew with the instance records
	std::span<TAnimModel *const> Single_Instances(scene::basic_cell const &Cell) const;
	// whether none of the instances of a bucket can pass the culling of the current pass, by the bounds of their records
	bool Bucket_Culled(scene::basic_cell::instance_bucket const &Bucket) const;
	// whether the current pass draws an instance whose model has light points (Lightpoints) however small it is in the view,
	// so that its lamps are seen from afar (Global.gfx_lights_freespot_far)
	bool Keeps_Light_Points(bool const Lightpoints) const;
	// the radius a model of a pass of the sun shadows casts no shadow under (gfx.shadow.smallcasters, texels of the map of the
	// cascade, which the orthographic projection of the pass gives the size of); 0 in the other passes
	float Shadow_Caster_Radius() const;
	// the sphere around the locations of the visible instances of a bucket, with a margin for the precision of the records
	static scene::bounding_area Bucket_Area(scene::basic_cell::instance_bucket const &Bucket);
	bool Render(TDynamicObject *Dynamic);
	// the square of the distance the vehicle is drawn at in the pass, none past the range of the reflections; Originoffset: the vehicle
	// from the camera. then its models in the colour passes and in the shadows
	std::optional<float> vehicleSquareDistance(TDynamicObject const &Dynamic, glm::dvec3 const &Originoffset) const;
	void renderVehicleColour(TDynamicObject *Dynamic, float const Squaredistance);
	void renderVehicleShadow(TDynamicObject *Dynamic, float const Squaredistance);
	bool Render(TModel3d *Model, material_data const *Material, float const Squaredistance, glm::dvec3 const &Position, glm::vec3 const &Angle);
	bool Render(TModel3d *Model, material_data const *Material, float const Squaredistance);
	// the models of the vr backend (the controllers): placed around the head, in the axes of the camera rather than the world
	void Render_vr_models(std::vector<TModel3d *> const &Models);
	// the square of the distance the levels of detail of the submodel walked are picked by: TSubModel::fSquareDist, but in the shadows
	// of a tree of TreeGenX with treegenx.shadowlod no nearer than the end of its nearest level (trees::shadow_square_distance())
	float Level_Square_Distance() const;
	// whether the submodel walked is drawn at that distance
	bool Drawn_At_Distance(TSubModel const *Submodel) const;
	// the crossfade of the levels of the tree walked (m_lodfade): whether the submodel is drawn in the walk, with the part it takes
	// in the fade given to the shaders by the swaying of the model block (2: fading out, 3: fading in, lod_fade.glsl)
	bool Lod_Fade(TSubModel const *Submodel);
	lod_fade_walk m_lodfade;
	void Render(TSubModel *Submodel);
	// the matrix of the submodel put on the stack, returns whether an animation has a part in it
	bool placeSubmodel(TSubModel *Submodel);
	void bindSubmodelMaterial(TSubModel const *Submodel);
	// the draw of the submodel alone, without the ones under it: an opaque one in each of the passes, a translucent one, points of
	// colour, a free spotlight with its glare and its point (Lightcenter: in the space of the camera, Pointlight: seen all around)
	void drawOpaque(TSubModel *Submodel);
	void drawOpaqueColour(TSubModel *Submodel);
	void drawShadowCaster(TSubModel *Submodel);
	void drawPickedControl(TSubModel *Submodel);
	// the mask of a part of the cab which is to glow (gfx::highlight), in the pass and with the matrices of the colour pass. the area:
	// what of the image the glow reaches, none for a part of a cab which isn't drawn any more
	std::optional<glm::vec4> marked_area(gfx::highlight const &Highlight, float const Aspect) const;
	void draw_marked(gfx::highlight const &Highlight);
	void draw_marked(TSubModel *Submodel);
	gfx::highlight m_marked; // asked for since the last frame
	void drawStars(TSubModel *Submodel);
	void drawTranslucent(TSubModel *Submodel);
	void drawFreeSpotlight(TSubModel *Submodel);
	void drawLightGlare(TSubModel *Submodel, glm::vec4 const &Lightcenter, bool const Pointlight);
	void drawLightPoint(TSubModel *Submodel, glm::vec4 const &Lightcenter, bool const Pointlight);
	// the geometry a submodel is drawn with: its own, or for a skinned one that of the instance drawn (gfx::skin_cache)
	gfx::geometry_handle submodel_geometry(TSubModel *Submodel);
	// the simplified level of the mesh of a submodel for the distance it is drawn at, or its own mesh (gfx.models.simplify)
	static gfx::geometry_handle Level_Geometry(TSubModel const &Submodel);
	void Render_children(TSubModel *Submodel); // opaque sub-models under the given one
	void Render_text(TSubModel *Submodel); // opaque characters of a text display
	void Render(TTrack *Track);
	void Render(scene::basic_cell::path_sequence::const_iterator First, scene::basic_cell::path_sequence::const_iterator Last);
	// the steps of the walk of the tracks: the geometry gathered drawn, a material begun (true: it starts a new batch, false: it
	// continues the current one), a track in each of the passes of the materials, the sleeper models of the tracks
	void flushPathBatch(material_handle &Batchmaterial);
	bool beginPathBatch(material_handle &Batchmaterial, material_handle const Material);
	bool farTrack(TTrack const &track) const;
	// the bed of a plain track or a switch and the ground over its rails: of a sunk one as fine as its distance asks for
	void gatherBed(TTrack const &Track, std::vector<gfx::geometrybank_handle> &Into) const;
	void gatherFringes(TTrack const &Track, std::vector<gfx::geometrybank_handle> &Into) const;
	bool farBed(TTrack const &Track) const;
	std::size_t bedLevel(glm::dvec3 const &Middle, double Radius) const; // how fine a stretch of the bed is drawn (track_bed::BedLevel)
	void markBuriedRails( TTrack const &track, bool const rails, material_handle &Batchmaterial );
	bool railsBuried( TTrack const &track ) const;
	void renderPathFirst(TTrack *track, material_handle &Batchmaterial);
	void renderPathSecond(TTrack *track, material_handle &Batchmaterial);
	void renderPathThird(TTrack const *track, material_handle &Batchmaterial);
	void renderPathCuts(TTrack *track, material_handle &Batchmaterial);
	void renderPathSleepers(scene::basic_cell::path_sequence::const_iterator First, scene::basic_cell::path_sequence::const_iterator Last);
	// renders the per-track sleeper instances (TTrack::m_sleeper_local_transforms) via GPU instancing.
	// caller must already have the camera-relative world-space transform set on the matrix stack.
	// no-op if the track has no sleepermodel, Global.SleeperDistance is 0, or the camera is beyond
	// Global.SleeperDistance from the track origin.
	void Render_Sleepers(TTrack *Track);
	std::vector<std::pair<float, glm::mat4>> visibleSleepers(TTrack const &Track, glm::dvec3 const &camerapos) const;
	// gathers the sleepers and switch timbers of the tracks in range (TTrack::m_sleepers3d), laying them first where they're out of
	// date. the parts of the model are drawn in instanced batches for all the cells of the pass, the runs of beams out of sight left out
	void Render_Timbers(scene::basic_cell::path_sequence::const_iterator First, scene::basic_cell::path_sequence::const_iterator Last);
	// draws what Render_Timbers() gathered in the pass since the last time
	void Flush_Timbers();
	bool Render_cab(TDynamicObject const *Dynamic, float const Lightlevel, bool const Alpha = false);
	// the model of the cab with the light of the colour pass, and its opaque or translucent parts alone
	void renderCabColour(TDynamicObject const *Dynamic, float const Lightlevel, bool const Alpha);
	void renderCabParts(TDynamicObject const *Dynamic, bool const Alpha);
	bool Render_interior(bool const Alpha = false);
	bool Render_lowpoly(TDynamicObject *Dynamic, float const Squaredistance, bool const Setup, bool const Alpha = false);
	bool Render_coupler_adapter(TDynamicObject *Dynamic, float const Squaredistance, VehicleEnd const End, bool const Alpha = false);
	void Render(TMemCell *Memcell);
	void Render_Alpha(scene::basic_region *Region);
	void Render_Alpha(cell_sequence::reverse_iterator First, cell_sequence::reverse_iterator Last);
	void renderCellTranslucentShapes(scene::basic_cell const &Cell);
	void renderPathFringes(TTrack const &Track); // the edges of its bed
	void renderCellTranslucentNodes(scene::basic_cell const &Cell); // the models and vehicles
	void renderCellWires(scene::basic_cell const &Cell);
	void Render_Alpha(TAnimModel *Instance);
	void Render_Alpha(TTraction *Traction);
	// the wires, ropes and fittings of a span near the camera, drawn as solids
	void drawSpanSolids(TTraction const &Traction, catenary_solid const &Solid);
	void Render_Alpha(scene::lines_node const &Lines);
	bool Render_Alpha(TDynamicObject *Dynamic);
	// the flashes of the arcs at the pantographs of a vehicle (physics.weather.arcs), where gfx::local_lights puts their light
	void Render_arcs(TDynamicObject const *Dynamic);
	bool Render_Alpha(TModel3d *Model, material_data const *Material, float const Squaredistance, glm::dvec3 const &Position, glm::vec3 const &Angle);
	bool Render_Alpha(TModel3d *Model, material_data const *Material, float const Squaredistance);
	void Render_Alpha(TSubModel *Submodel);
	void Render_Alpha_text(TSubModel *Submodel); // characters of a text display

	// TDynamicObject::renderme as the walk sets and reads it: the walk keeps its own while the passes are walked by several threads at
	// once (walk_sync), which the main thread puts in the vehicles once they're done (Keep) or drops
	void set_renderme(TDynamicObject *Dynamic, bool const Value);
	bool renderme(TDynamicObject const *Dynamic) const;
	void Settle_Renderme(bool const Keep);
	// what the walks put off while the passes are walked by several threads at once, done by the main thread once they're done: the
	// beams of the far tracks let go, the sleepers of the tracks coming near worked out ahead (Render_Timbers())
	void Release_Deferred();

	// the colour of the picking of the item of the index, and the index of a colour read back
	static glm::vec3 pick_color(std::size_t const Index);
	static std::size_t pick_index(glm::ivec3 const &Color);
	// the range the top view of the editor draws the tracks to, and the parts of the scenery it leaves out
	static float editor_track_view_range(float const Range, bool const Apply);
	static bool editor_ballast_hidden(TTrack const *Track, bool const Colour);
	static bool editor_sleepers_hidden();
	static bool editor_far_tracks_only(bool const Apply, scene::bounding_area const &Area, glm::dvec3 const &Camera, double const SceneryLimit);
	// material assigned to the submodel, resolving replacable skins. null_handle if no skin set is bound
	static material_handle submodel_material(TSubModel const *Submodel);

	// what the backend does with the draws of the walk
	// binds the material for the colour passes: its program, its textures and its parameters in model_ubs (opacity, alpha_mult,
	// the params of the submodel or of the lighting of a shape)
	virtual void walk_material(material_handle const Material, TSubModel const *Submodel = nullptr, lighting_data const *Lighting = nullptr) = 0;
	// the same for the shadow passes: the program of the shadows, with the alpha test of the diffuse texture when there is one
	virtual void walk_shadow_material(material_handle const Material) = 0;
	virtual opengl_material const &walk_material_data(material_handle const Material) const = 0;
	virtual opengl_material const &walk_material_data(TSubModel const *Submodel) const = 0;
	virtual void walk_program(walk_shader const Program) = 0;
	virtual void walk_texture(std::size_t const Unit, texture_handle const Texture) = 0;
	// what follows is translucent (blended, without the depth written) or opaque, culled as the pass culls
	virtual void walk_blending(bool const Alpha) = 0;
	// the strength of the sun and the ambient light, for things in the shade (tunnels, vehicles in them), 1: the full light
	virtual void walk_sunlight(float const Factor = 1.f) = 0;
	virtual void walk_environment(TEnvironmentType const Environment = e_flat) = 0;
	// the ambient light of the cab: kept, added to (the lamp of the cab), put back
	virtual void walk_ambient_save() = 0;
	virtual void walk_ambient_add(glm::vec3 const &Addition) = 0;
	virtual void walk_ambient_restore() = 0;
	// the ambient light of the sun, which lights the lines
	virtual glm::vec4 walk_sun_ambient() const = 0;
	// a draw of the chunk with the state of the walk: model_ubs with the modelview of OpenGLMatrices, and the instances of
	// m_current_instance_count / m_current_instance_base when there are any. the second draws the chunks together
	virtual void walk_draw(gfx::geometry_handle const &Geometry) = 0;
	virtual void walk_draw(std::vector<gfx::geometrybank_handle>::iterator First, std::vector<gfx::geometrybank_handle>::iterator Last) = 0;
	// places the modelview matrices of instances in the instance buffer of the frame. returns: base instance of the first of them
	virtual std::uint32_t walk_instances(glm::mat4 const *Modelviews, std::size_t const Count) = 0;
	// the instances of the sleepers and timbers of the tracks kept by the backend on the gpu, and the runs of them drawn made into the
	// modelviews of the instance buffer of the frame there (the opengl renderer, opengl46_timbers); by default the walk turns them on
	// the cpu and places them with walk_instances()
	virtual bool walk_timbers_gpu() const
	{
		return false;
	}
	// the instances of the tracks placed on the gpu; false when they don't fit and Restart is false: the runs gathered before are to
	// be drawn first
	virtual bool walk_timbers_place(std::span<TTrack *const> const Tracks, bool const Restart)
	{
		return true;
	}
	// where the instances of a placed track lie on the gpu: the first of the parts in turn, then of the whole timbers, then of the
	// plain sleepers
	virtual std::uint32_t walk_timbers_first(TTrack const &Track) const
	{
		return 0;
	}
	// the room for Count modelviews in the instance buffer of the frame, for the gpu to write. returns: base instance of the first
	virtual std::uint32_t walk_instances_reserve(std::size_t const Count)
	{
		return 0;
	}
	// the runs written to the instance buffer of the frame, each as the modelview of its origin times its transforms
	virtual void walk_timbers_expand(std::vector<glm::mat4> const &Origins, std::vector<gl::timber_range> const &Ranges) { /* nothing to do by default */ }
	virtual void walk_cull_face(bool const Enabled) = 0;
	// the draws of a submodel seen from both sides (TSubModel::two_sided()) between true and false: their faces aren't culled, in
	// whatever way the pass culls them. at false the culling is as it was before
	virtual void walk_two_sided(bool const Enabled) { /* nothing to change for a backend whose passes cull no faces */ }
	// a decal (shapenode_data::decal) drawn pulled towards the camera in the depth buffer, over the surface it lies on; on top of the
	// bias the pass draws everything with. not in the shadows, which it casts none of
	virtual void walk_decal(bool const Enabled) { /* nothing to do by default */ }
	// the glare of a lamp: drawn without the depth test, added to what is there; drawn only where the point of the light was
	// seen (walk_light_query() of the last frame, when the backend has it)
	virtual void walk_glare(bool const Enabled) = 0;
	// added to what is there like the glare, but with the depth test (the flash of an arc, hidden by what stands in front of it)
	virtual void walk_additive(bool const Enabled) = 0;
	virtual void walk_glare_draw(TSubModel *Submodel, gfx::geometry_handle const &Geometry) = 0;
	virtual void walk_light_query(TSubModel *Submodel, bool const Begin) = 0;
	// what the backend may draw itself (the gpu culling of the opengl renderer); by default the walk draws everything
	// the start of the walk of a region
	virtual void walk_region_begin() { /* nothing to do by default */ }
	// the opaque ground of the colour pass is drawn, the editor takes the position of the cursor from the depth
	virtual void walk_editor_cursor() { /* nothing to do by default */ }
	// the pass is the colour pass of the main view
	virtual bool walkMainView() const
	{
		return false;
	}
	// the pass is the colour pass of the main view or of an eye of the vr headset, the only ones the far terrain is drawn in
	// (renderFarTerrain())
	virtual bool walkSceneView() const
	{
		return false;
	}
	// a bucket of instances of a cell: false when the gpu culling took the instances (the walk leaves them out); Area is the cell's
	bool walk_bucket(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket, bool const Bucketrange, scene::bounding_area const &Area);
	// a bucket left out of the pass as wholly out of sight
	void walk_bucket_culled(scene::basic_cell::instance_bucket const &Bucket);
	// a model drawn on its own: true when the gpu culling took it. Inrange: the cell of the instance lies within the range of the pass
	bool walk_queue_model(TAnimModel *Instance, bool const Inrange);
	// the sleepers of a track: true when the gpu culling took them
	bool walk_queue_sleepers(TTrack *Track);
	// the sleepers the walk drew for a track, by their squared distances, and the lod bounds of their model
	void walk_sleepers_drawn(TTrack const &Track, std::vector<float> const &Lodbounds, std::vector<std::pair<float, glm::mat4>> const &Drawn);
	// the instances of the cells are about to be drawn: whether the walk reports what it drew of each bucket (walk_instances_compare())
	virtual bool walk_instances_begin()
	{
		return false;
	}
	void walk_instances_compare(scene::basic_cell::instance_bucket_key const &Key, std::vector<std::uint32_t> const &Bandcounts);
	virtual void walk_instances_end() { /* nothing to do by default */ }
	// the geometry of the backend and whether it draws blended now, for the draws recorded for the gpu culling
	virtual gfx::geometrybank_manager &walk_geometry() = 0;
	// the walks of the groups of a culling split among several threads: whether the
	// backend does it for this many groups (by default not), and the tasks run, each by a helper given the state of this walk (its
	// pass, its model block and blending, its recording of the draws), which Work walks a part of the groups with; returns once all of
	// them are done
	virtual bool walk_groups_parallel(std::size_t const Groups)
	{
		return false;
	}
	virtual void walk_groups_run(std::size_t const Tasks, std::function<void(scene_walk &Helper, std::size_t const Task)> const &Work) { /* nothing to do by default */ }
	// where the chunk is in its bank, for a draw recorded for the gpu culling (by default geometrybank_manager::indirect_source(), which
	// marks the bank as used)
	virtual bool walk_indirect_source(gfx::geometry_handle const &Geometry, gfx::indirect_source &Source)
	{
		return walk_geometry().indirect_source(Geometry, Source);
	}
	virtual bool walk_blending_enabled() const = 0;

	// the gpu culling of the instances (Global.gfx_gpucull, stage N6c): what the walk queues in the culling of the pass and the
	// draws it records for the indirect draws made from its result. the backend picks the culling of the pass, runs it and
	// makes the draws
	// starts the culling of the pass, or none (nullptr). Mainview: the culling of the main view, which takes the sleepers
	void Begin_Pass_Cull(gfx::instance_cull *Cull, bool const Mainview);
	// with the cpu drawing (Global.gfx_gpucull 2): what it drew of the sleepers and of the models drawn on their own, for the
	// comparison with the culling dispatched already
	void Compare_Pass_Cull();
	// ends the culling of the pass
	void End_Pass_Cull();
	// queues the sleepers of a track in the gpu culling of the pass (Global.gfx_gpucull_sleepers), with the gates of
	// Render_Sleepers(), making their records first when they're missing or out of date
	void Queue_Sleepers(TTrack *Track);
	// queues a model instance drawn on its own in the gpu culling of the pass (Global.gfx_gpucull_models), as a bucket of
	// its own, making its record first when it's missing or out of date. Inrange: the cell of the instance lies within the
	// range of the pass. returns true when the instance isn't drawn by the cpu in the pass: it's drawn from the result of the
	// culling, or it was culled and recorded by the depth pass of the whole scene, or it lies out of range
	bool Queue_Model(TAnimModel *Instance, bool const Inrange);
	// whether a model with its skins has any part the sun shadows draw: the same test Render_Instanced() makes. the answer
	// is kept for the rest of the pass
	bool Instances_Cast_Shadow(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket);
	// the walk of the submodel trees of the groups culled by Cull, once per lod band, which records their draws
	// (m_indirectdraws, m_indirectcommands). Cascade: the pass is one of the cascades of the sun shadows, which share the walks
	void Walk_Indirect_Draws(gfx::instance_cull const &Cull, bool const Cascade);
	// the walks of the groups split among the helpers of the backend (walk_groups_run()): what they share made first, the groups walked
	// by them, their draws put in the order of the groups as Walk_Indirect_Draws() would record them
	void Walk_Groups_Parallel(gfx::instance_cull const &Cull, bool const Cascade, bool const Walkcache, bool const Shadows);
	// a draw of the walk of Walk_Indirect_Draws(), with the state the walk left for it (model_ubs with the modelview set)
	void Record_Indirect_Draw(gfx::geometry_handle const &Geometry);
	// multi draws of the recorded draws (Global.gfx_gpucull_multidraw): puts the draws in an order in which the ones with the
	// same state follow one another, the draws of one entry kept in the order of the walk
	void Order_Indirect_Draws();
	// whether two recorded draws can go in one multi draw of the colour pass: the same material and texture variant, geometry
	// bank, primitive and blending
	bool Indirect_Mergeable(std::size_t const First, std::size_t const Other) const;
	// the texture the shadow material binds for the alpha test of a material, or null_handle (no test). a renderer which knows a
	// texture passes the test everywhere draws its shadows without one
	virtual texture_handle Indirect_Shadow_Texture(material_handle const Material) const;
	// the records of the sleepers and of the models drawn on their own not queued for a while are let go
	void Expire_Indirect_Records();
	// a scenery is being loaded: the tracks and the models the records were made for may be gone
	void Clear_Indirect_Records();
	// the node is about to be deleted: the records of the model drawn on its own let go of it, so that an instance made later at
	// its address doesn't get them
	void Forget_Indirect_Records(scene::basic_node const *Node);

	// members
	renderpass_config m_renderpass; // parameters for current render pass
	section_sequence m_sectionqueue; // list of sections in current render pass
	// those of them left out as their shapes aren't there yet (world.streaming, scene::basic_section::ShapesReady())
	section_sequence m_sectionswaiting;
	cell_sequence m_cellqueue;
	std::vector<scene::shape_node const *> farTerrain; // the pieces of the far terrain drawn in the pass
	// frame-level accumulation of per-cell opaque instance buckets. Each visited
	// cell's buckets are merged here keyed by (TModel3d*, skins), so that
	// Render_Instanced() runs once per unique model across the whole pass instead
	// of once per cell -- collapsing many tiny instanced draws into a few large
	// batches. Reused every pass; the vectors are emptied (not freed) at the top of Render(scene::basic_region*).
	std::unordered_map<scene::basic_cell::instance_bucket_key, std::vector<queued_instance>, scene::basic_cell::instance_bucket_key_hash> m_frame_instance_buckets;
	// geometry of neighbouring tracks of a cell which share the material, gathered to be drawn together. reused by each Render(path_sequence)
	std::vector<gfx::geometrybank_handle> m_pathbatch;
	// instance records kept by the buckets of scene cells are good as long as they carry this number.
	// it changes with each frame drawn with the scenery editor active, as the editor moves and resizes instances in place,
	// and whenever scene::node_state_version does, as instances are shown, hidden or drawn on their own
	unsigned int m_instancerecordsversion{1};
	// the model block of the draw being made
	gl::model_ubs model_ubs{};
	unsigned int m_framestamp{0}; // id of currently rendered gfx frame
	unsigned int m_timbersweepframe{0}; // the frame the beams of the tracks far away were last let go in
	unsigned int m_timberlayframe{0}; // the frame the time spent laying the beams is counted for
	double m_timberlaying{0.0}; // in ms
	float m_fogrange{2000.0f};
	// when > 0, the walk is inside a Render_Instanced() call: the draws are made for this many instances from
	// m_current_instance_base onwards. The vertex shader reads per-instance modelview from the instance buffer
	std::size_t m_current_instance_count{0};
	// the instanced walk of a model with numbered lights (gfx.instancedlights): the submodels of the parts of its lights and
	// their values of gl::model_ubs::light_part, and the value of the subtree walked now
	std::vector<std::pair<TSubModel const *, float>> m_lightparts;
	float m_lightpart{0.f};
	// fills m_lightparts for the model, from the instance which prepares it
	void light_parts_of(TModel3d &Model);
	// m_lightparts emptied after the walk of a model, and the part of the model block reset
	void end_light_parts();
	// the instance which prepares the model of a group of the gpu culling, for the walk of Walk: of the instances of a bucket
	// (Instanced) of a model with lights, with the parts of its lights walked for all the instances; otherwise as for itself
	static void prepare_group_instance(scene_walk &Walk, TAnimModel *Instance, bool Instanced, TModel3d &Model);
	// whether the instances of the bucket are of a model with numbered lights
	static bool bucket_has_lights(scene::basic_cell::instance_bucket const &Bucket);
	// the light states of the instances of the bucket put in their records, for the culling of the gpu (once a frame)
	void Refresh_Light_Records(scene::basic_cell::instance_bucket const &Bucket) const;
	std::uint32_t m_current_instance_base{0};
	// the sleepers and timbers drawn by Render_Timbers, by the model and its part or its level of detail: their camera-space
	// transforms, or with walk_timbers_gpu() the runs of their instances on the gpu; kept from frame to frame to reuse their allocations
	struct timber_bucket
	{
		track_sleepers::beam_model const *model{nullptr};
		int part{-1}; // of a model put together from parts; -1: the whole model
		float band{0.f}; // the squared distance the level of detail of the whole model is seen from
		std::vector<glm::mat4> instances;
		std::vector<gl::timber_range> runs;
		std::uint32_t count{0}; // instances of the runs
		std::uint32_t first{0}; // base instance of their modelviews in the instance buffer of the frame
	};
	// the steps of Render_Timbers() and Flush_Timbers()
	struct timber_gather;
	timber_bucket &timberBucket(track_sleepers::beam_model const *Model, int const Part, float const Band);
	void addTimberRun(timber_gather const &Gather, timber_bucket &Bucket, std::vector<glm::mat4> const &Transforms, std::uint32_t const From, std::uint32_t const Source, std::uint32_t const Count) const;
	void startTimberFrame(timber_gather const &Gather);
	bool prepareTimbers(timber_gather const &Gather, TTrack *track);
	void gatherTimbers(timber_gather const &Gather, TTrack const *track);
	void gatherTimberParts(timber_gather const &Gather, track_sleepers::laid const &laid, track_sleepers::chunk const &chunk, std::array<std::uint32_t, track_sleepers::part_count> const &partfirst, double const distance);
	void placeTimbers(std::size_t const total);
	void drawTimberBucket(timber_bucket const &bucket);
	std::vector<timber_bucket> m_timberbuckets;
	std::vector<TTrack *> m_timbertracks; // the tracks of a cell with beams to draw
	std::vector<gl::timber_range> m_timberranges; // the runs of all the buckets, as they're expanded
	std::vector<glm::mat4> m_timberorigins; // the modelviews of the cells of the runs
	// persistent scratch buffer for Render_Instanced(): holds the per-instance
	// camera-space root modelview matrices for the batch currently being built.
	// Kept as a member rather than a function-local so its heap allocation is
	// reused across calls -- clear() retains capacity, so once it has grown to
	// the largest batch seen, steady-state frames perform no allocation here.
	std::vector<glm::mat4> m_instance_modelviews;
	// further persistent scratch buffers for Render_Instanced(): culled instances paired with their
	// squared distance, and the lod bounds of the drawn model which split them into lod bands
	struct instance_survivor
	{
		glm::mat4 modelview;
		float distancesquared;
		std::uint32_t band;
	};
	std::vector<instance_survivor> m_instance_survivors;
	std::vector<float> m_instance_lodbounds;
	std::vector<TSubModel const *> m_instance_lodpending;
	// per sort key (lod band and distance slot): first index in m_instance_modelviews (with end sentinel)
	// and fill cursor; per lod band: nearest distance
	std::vector<std::size_t> m_instance_bandstarts;
	std::vector<std::size_t> m_instance_bandcursors;
	std::vector<float> m_instance_banddistances;
	std::vector<std::uint32_t> m_instance_bandcounts; // reported by Render_Instanced() for the comparison
	// comparison of the gpu culling: the key of the model Render( TAnimModel * ) is called for, and the models it drew in
	// the pass with their scaled squared distances
	scene::basic_cell::instance_bucket_key const *m_modelcomparekey{nullptr};
	std::vector<std::pair<scene::basic_cell::instance_bucket_key, float>> m_modelcpudistances;
	bool m_indirectchanging{false}; // the walk under way met a submodel which may look different in the next frame
	// the gpu culling of the pass under way (Begin_Pass_Cull()), and whether there's one
	gfx::instance_cull *m_passcull{nullptr};
	bool m_instancecullpass{false};
	bool m_modelspass{false}; // the models drawn on their own of the pass under way go to its gpu culling
	bool m_indirectcolourmodels{false}; // with m_indirectcolourpending: the depth pass culled and recorded them too
	bool m_sleeperspass{false}; // the sleepers of the pass under way go to its gpu culling (the one of the main view)
	bool m_indirectcoloursleepers{false}; // with m_indirectcolourpending: the depth pass culled and recorded the sleepers too
	// the instances were culled in the depth pass of the whole scene, the colour pass draws them from the recorded draws
	bool m_indirectcolourpending{false};
	// Instances_Cast_Shadow() of the groups of the shadow pass under way
	std::unordered_map<scene::basic_cell::instance_bucket_key, bool, scene::basic_cell::instance_bucket_key_hash> m_shadowcasters;
	// the sleepers of tracks culled on the gpu with the instances of the main view (Global.gfx_gpucull_sleepers): records made
	// from TTrack::m_sleeper_local_transforms when the track is queued first, and again when they or the instance records
	// (editor, m_instancerecordsversion) went out of date. the records of tracks not queued for a while are let go
	struct sleeper_records
	{
		scene::basic_cell::instance_bucket bucket; // the records only, no instances
		scene::basic_cell::instance_bucket_key key; // the model, and the skin in the slot Render_Sleepers() sets it in
		scene::bounding_area area; // of the locations of the sleepers
		TModel3d const *model{nullptr}; // what the records were made from
		material_handle skin{null_handle};
		glm::mat4 const *transforms{nullptr};
		std::size_t count{0};
		unsigned int frame{0}; // queued last
	};
	std::unordered_map<TTrack const *, sleeper_records> m_sleeperrecords;
	// the model instances drawn on their own culled on the gpu (Global.gfx_gpucull_models), each one a bucket of its own with
	// a group of its own: the record made when the instance is queued first, and again when the instance records went out of
	// date (editor, events: m_instancerecordsversion). the records of instances not queued for a while are let go
	struct model_records
	{
		scene::basic_cell::instance_bucket bucket; // the instance alone
		scene::basic_cell::instance_bucket_key key; // the model, the skins and the instance
		scene::bounding_area area; // the location of the instance
		unsigned int frame{0}; // queued last
	};
	std::unordered_map<TAnimModel const *, model_records> m_modelrecords;
	// counts per lod band of the sleepers Render_Sleepers() drew in the pass, by model and skin, for the comparison (they're
	// drawn before the culling runs)
	std::unordered_map<scene::basic_cell::instance_bucket_key, std::vector<std::uint32_t>, scene::basic_cell::instance_bucket_key_hash> m_sleeperbandcounts;
	// a draw recorded from the walk of the submodel tree of a group in one lod band (Walk_Indirect_Draws()), to be replayed once
	// the instances of its command are known: the state the walk left for it and what it bound
	struct indirect_draw
	{
		gl::model_ubs ubs;
		material_handle material;
		TSubModel const *submodel;
		gfx::geometry_handle geometry;
		unsigned int type; // primitive
		bool blending; // drawn with the transparency hack of submodels faded out
		std::uint32_t group{0}; // the buffers of the geometry, which the draws of a multi draw share (geometrybank_manager::draw_group())
		bool twosided{false}; // its faces not culled (walk_two_sided())
	};
	std::vector<indirect_draw> m_indirectdraws;
	std::vector<gl::instance_draw_command> m_indirectcommands; // in the order of m_indirectdraws
	bool m_indirectrecording{false}; // the draws and the material binds of the backend record instead of drawing
	std::uint32_t m_indirectentry{0}; // entry (group and lod band) recorded
	material_handle m_indirectmaterial{null_handle}; // what the last material bind noted while recording
	TSubModel const *m_indirectsubmodel{nullptr};
	bool m_twosided{false}; // the submodel drawn is seen from both sides (walk_two_sided()), which the draws recorded keep
	void Two_Sided(bool Enabled); // walk_two_sided() where it changes
	// the walks Walk_Indirect_Draws() made for the cascades of the sun shadows in the frame, for the other cascades to copy: the
	// draws and commands recorded for a group (model and skins) in each of its lod bands, first none where no cascade walked it
	struct cascade_band
	{
		std::uint32_t first;
		std::uint32_t count;
	};
	struct cascade_record
	{
		unsigned int frame{0};
		std::vector<cascade_band> bands;
	};
	std::unordered_map<scene::basic_cell::instance_bucket_key, cascade_record, scene::basic_cell::instance_bucket_key_hash> m_cascaderecords;
	std::vector<indirect_draw> m_cascadedraws;
	std::vector<gl::instance_draw_command> m_cascadecommands;
	unsigned int m_cascaderecordframe{0};
	// the walks Walk_Indirect_Draws() made in earlier frames (Global.gfx_gpucull_walkcache). what the walk of a group of instances
	// in a lod band records depends on the model with its skins, the band and whether the pass draws shadows, not on the camera,
	// so it's kept while the shared state of the model stays the same (TModel3d::state_version()) and used instead of walking the
	// tree again. a walk meeting an animated submodel, one lit by the luminance or the stars isn't kept. the models drawn on their
	// own (with an instance in the key) are walked every time
	struct walk_band
	{
		std::vector<indirect_draw> draws; // as recorded
		float bandmin{0.f};
		std::uint32_t modelversion{0};
		bool blending{false}; // the state the walk began in
		bool valid{false};
	};
	struct walk_record
	{
		unsigned int frame{0}; // used last
		std::array<std::vector<walk_band>, 2> bands; // of the colour passes (the main view, the environment map) and of the shadows
	};
	std::unordered_map<scene::basic_cell::instance_bucket_key, walk_record, scene::basic_cell::instance_bucket_key_hash> m_walkrecords;
	int m_walkrankcutoff{0}; // Global.gfx_shadow_rank_cutoff the walks were made with
	// how many times the streamer had given banks their data when the walks were made (gfx::geometry_streamer::adoptions())
	std::uint64_t m_streamadoptions{0};
	// what the walks of the frame did, for the panel: walks made, of them not kept, walks taken from earlier frames, and the cpu time
	// of the walks and of putting the draws in order with their blocks uploaded
	struct walk_counts
	{
		std::uint32_t walked{0};
		std::uint32_t changing{0};
		std::uint32_t reused{0};
		double walktime{0.0};
		double ordertime{0.0};
	};
	walk_counts m_walkcounts;
	walk_counts m_lastwalkcounts;
	unsigned int m_walkcountsframe{0};
	// the working space of Walk_Groups_Parallel(): for each group what its walks share, and for each task of the helpers the draws it
	// recorded with the bands they're of
	struct group_plan
	{
		walk_record *kept{nullptr};
		cascade_record *walks{nullptr};
		bool skip{true};
	};
	struct group_span
	{
		std::uint32_t group;
		std::uint32_t band;
		std::uint32_t first;
		std::uint32_t count;
	};
	struct group_task
	{
		std::vector<indirect_draw> draws;
		std::vector<gl::instance_draw_command> commands;
		std::vector<group_span> spans;
		walk_counts counts;
		int submodels{0};
		int drawcalls{0};
	};
	std::vector<group_plan> m_groupplans;
	std::vector<group_task> m_grouptasks;
	// appends the draws of a walk kept from an earlier frame to the recorded draws, with the commands of the entry under way
	void Replay_Walk(walk_band const &Walk, bool const Shadows);
	// the steps of Walk_Indirect_Draws() and Walk_Groups_Parallel(): the records of the walks started for the frame, let go of and made
	// for a group; the walks of a cascade copied and kept for the others; the walks of a group and of one of its bands, made by the
	// walk itself or by a helper; the groups planned, walked by a task and their draws put together
	struct group_walk;
	void startWalkFrame(bool const cascade);
	void expireWalks(bool const walkcache);
	walk_record *keptWalks(gfx::instance_cull::draw_group const &group, bool const shadows);
	cascade_record *cascadeWalks(gfx::instance_cull::draw_group const &group);
	void copyCascadeWalk(cascade_band const &walk);
	cascade_band keepCascadeWalk(std::size_t const walkfirst);
	void prepareGroupWalk(group_walk &Walk);
	void makeGroupWalk(group_walk &Walk, std::uint32_t const band, float const bandmin, walk_band *keptwalk, walk_counts &Counts);
	void walkGroupBand(group_walk &Walk, std::uint32_t const band, float const bandmin, walk_counts &Counts);
	void walkGroup(gfx::instance_cull::draw_group const &group, std::vector<float> const &lodbounds, bool const cascade, bool const walkcache);
	void planGroups(std::vector<gfx::instance_cull::draw_group> const &groups, bool const Cascade, bool const Walkcache, bool const Shadows);
	void walkPlannedGroup(scene_walk &Helper, group_task &result, gfx::instance_cull const &Cull, std::size_t const index, bool const Shadows);
	void walkGroupsTask(scene_walk &Helper, std::size_t const Task, std::size_t const tasks, gfx::instance_cull const &Cull, bool const Shadows);
	void mergeGroupWalks(gfx::instance_cull const &Cull, std::size_t const index, group_task const &result, std::size_t &cursor);
	// working space of Order_Indirect_Draws(), kept between frames
	struct indirect_queue
	{
		std::uint32_t next; // draw
		std::uint32_t end;
		std::uint32_t link; // next queue waiting for the same state
	};
	struct indirect_state
	{
		std::uint32_t head;
		std::uint32_t tail;
	};
	// what a multi draw has in common, and the draw which has it
	struct indirect_state_key
	{
		material_handle material;
		std::uint32_t variant; // of the textures of the material
		std::uint32_t bank;
		unsigned int type;
		std::uint32_t indexed;
		bool blending;
		bool twosided;
		std::uint32_t draw;
		auto tie() const
		{
			return std::tie(material, variant, bank, type, indexed, blending, twosided);
		}
	};
	std::vector<indirect_state_key> m_indirectstatekeys;
	std::vector<std::uint32_t> m_indirectdrawstates;
	std::vector<indirect_queue> m_indirectqueues;
	std::vector<indirect_state> m_indirectstates;
	std::vector<std::uint32_t> m_indirectstateorder;
	std::vector<std::uint32_t> m_indirectorder;
	std::vector<indirect_draw> m_indirectdrawsordered;
	std::vector<gl::instance_draw_command> m_indirectcommandsordered;
	// the steps of Order_Indirect_Draws(): the variant of the textures of the material a draw takes, a number for the state of each of
	// the draws (returns how many there are), the draws of each entry made into a queue, a queue put behind those waiting for the state
	// of its next draw, and the draws taken off the queues state by state
	std::uint32_t indirectTextureVariant(indirect_draw const &Draw) const;
	std::uint32_t numberIndirectStates(std::size_t const Count);
	void queueIndirectDraws(std::size_t const Count);
	void enqueueIndirect(std::uint32_t const Queue);
	void takeIndirectQueues();
	// a vehicle drawn in the colour pass of this frame moved (motion blur)
	bool m_vehiclesmoving{false};
	// the velocities point to the last frame (the temporal anti-aliasing, gfx::temporal_aa) instead of the next one (the motion
	// blur alone): the moving vehicles and the turning wheels add their motion to the future of the draws backwards
	bool m_motionhistory{false};
	// the future of the draws of the cab and the interiors of its vehicle: the identity (they move with the camera), or the matrix
	// of their view of the last frame (gfx::temporal_aa::cab_future())
	glm::mat4 m_cabfuture{1.f};
	// set while a preview is drawn: submodels faded out entirely are skipped, instead of being drawn invisible over the stencil
	bool m_previewing{false};
	// the last lighting of the pass placed the cab lamp among the lights: the cab is lit by it, not by an addition to the ambient light
	bool m_cablamplit{false};
	// and the number of the lights of the cab it placed, the first ones of the light buffer after the sun
	int m_cablamps{0};
	// the colour pass reads the probe of the cab (gfx::cab_probe): the light of the cab lamp the cab reflects lights it again from the
	// probe, so the ambient light keeps no share of the lamp
	bool m_cabprobelit{false};
	// the shadow pass draws the kept scenery part of the map of a lamp: no vehicles, and not the model of the lamp itself
	bool m_cubescenery{false};
	// the vehicles the shadow pass leaves out, drawn over the kept scenery of a cascade of the sun; in the order of their addresses
	std::vector<TDynamicObject *> const *shadowVehiclesApart{nullptr};
	TAnimModel const *m_cubeskipinstance{nullptr};
	// the shadow pass leaves this vehicle out (the one the headlights of the map being drawn belong to), and so does the walk of the
	// reflection mode (the vehicle of the cab, for the ray traced reflections of the vulkan renderer)
	TDynamicObject const *m_shadowskipvehicle{nullptr};
	// what the picking passes drew, by the index of their colours
	std::vector<TSubModel const *> m_pickcontrolsitems;
	std::vector<TSubModel const *> m_picksurfaceitems;
	std::vector<scene::basic_node *> m_picksceneryitems;
	// the quad of the glare of lamps and its texture
	gfx::geometry_handle m_billboardgeometry{0, 0};
	texture_handle m_glaretexture{-1};
	// the walk's own TDynamicObject::renderme, and what it put off (set_renderme(), Release_Deferred())
	std::unordered_map<TDynamicObject const *, bool> m_renderme;
	std::optional<std::pair<glm::dvec3, double>> m_deferredrelease;
	std::vector<TTrack *> m_deferredprefetch;

  private:
	static float editor_ortho_reach();
	// a plane faking the light of a lamp (its texture is one of gfx_lights_hideglow), left out while the lamps of the scenery
	// light their surroundings
	bool is_fake_glow(TSubModel const *Submodel);
	// whether the submodel is drawn in the phase of the mask (0x2F translucent): it has a part of it, and isn't a fake glow (the
	// glow planes are translucent)
	bool drawn_in_phase(TSubModel const *Submodel, int Mask);

	std::unordered_map<material_handle, bool> m_fakeglows; // whether the material is one of gfx_lights_hideglow
};

} // namespace gfx
