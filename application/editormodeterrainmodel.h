/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include "application/editorterrainhost.h"
#include "application/editorterrainmodelhost.h"
#include "application/editortool.h"
#include "editor/editorGeoMap.hpp"
#include "editor/editorNmt.hpp"
#include "editor/editorTerrain.hpp"
#include "editor/editorTerrainStreamer.hpp"
#include "scene/heightmapterrain.h"
#include "utilities/uuid.hpp"

#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TTrack;
class editor_orthophoto;

// the heightmap terrain from the digital terrain model (NMT): where the scenery lies, the chunks made from the model, the terrain ahead
// of the track laid and the formations of the tracks led into it. The tracks put onto the model are the editor's (editormodetrackfit.cpp)
class TerrainModelTool final : public editor_tool
{
  public:
	TerrainModelTool(editor_services &Services, editor_terrain_host &Terrain, editor_terrain_model_host &Host, editor_orthophoto &Photos);
	void draw_overlay() const override;
	void render_options() override;
	editor_nmt &Model() { return nmt; }
	editor_nmt const &Model() const { return nmt; }
	void Locate();
	std::vector<nmt_place> TrackPlaces(double const Step) const;
	// the places of one path alone; usual: the bed of a track with none of its own
	double UsualBed() const;
	void PathPlaces(TTrack *track, std::size_t const path, double const Step, double const usual, double const shallower, double const shoulder, std::vector<nmt_place> &result) const;
	// m, the shoulder the formation of the places goes on past the foot of the ballast
	double Shoulder() const;
	// the height the ground will have where the terrain is made ahead of the track laid, else the height of the model with the offset of the scenery where its square is in: the ground where there's no
	// terrain made yet, as under the base map of the top view
	bool Ground(double const X, double const Z, double &Height) const;
	// the squares of the model under the rectangle are in, none of them waiting to be asked for again
	bool IsReady(glm::dvec2 const &Min, glm::dvec2 const &Max);
	bool IsBusy() const;
	void Update();
	void Fit();
	// the terrain under the tracks, the tracks left as they are: the model drawn to each of them, its relief kept
	void StartUnder();
	std::vector<heightmap::chunk_key> KeysAround() const;
	std::vector<heightmap::chunk_key> KeysAlongTracks() const;
	// only the chunks there are none of yet: a chunk there is, made from the model or by hand, edited or not, is never made anew.
	// Reshape: the formations of the tracks laid anew as the tracks lie now, as when they moved
	void Make(std::vector<heightmap::chunk_key> const &Keys, bool const Reshape = false);
	// Only: the paths of these tracks are shaped anew, the modifiers of those removed taken away; null: all of them. the number
	// of the modifiers laid
	std::size_t ShapeTracks(std::vector<TTrack *> const *Only = nullptr);
	bool HasFormation(TTrack const &Track) const;
	// the terrain beside the formation of the track is the one made from the model; Waiting: its squares of the model aren't in yet
	// the tracks changed by hand are told to the terrain: their formations laid anew, of the tracks removed taken away, a
	// track laid onto the terrain of the model given its own, once the mouse lets go; in the step of the history of the change
	void TracksChanged(std::vector<TTrack *> const &Tracks);
	void TrackGone(TTrack const &Track);
	// a track about to be changed: where it lies, when it has no name, is what its formation is found by
	void TrackCaptured(TTrack const &Track);
	// the formations of the tracks led into the terrain, down or up to it, or taken out of it; one step of the history each
	void PullTerrain(std::vector<TTrack *> const &Tracks);
	void RestoreTerrain(std::span<TTrack *const> const Tracks);
	// the tracks laid since the step of the history hidden in the ground, told over the 3d view with the way to fit the ground to them
	void CheckBuried(std::vector<TTrack const *> const &Laid);
	// a scenery begun from nothing, with no tracks nor terrain, has the terrain loaded in the background as the first track is laid,
	// where it lies on the map, with no question in the way: a line of the panel of the laying tells it, with the button to go without
	void StartOffer();
	void AcceptOffer();
	// the answer without terrain: the tracks lie on the plane, nothing of the terrain model is loaded by itself any more, under the
	// tracks laid nor around the camera, in the scenery open; the settings stay as they are for the other sceneries
	void DeclineOffer();
	bool IsDeclined() const { return state.declined; }
	void SetDeclined(bool const Declined)
	{
		state.declined = Declined;
		state.accepted = false;
	}
	// the terrain of the download area made around the camera by itself: as the settings have it, unless the offer was taken or
	// declined for this scenery
	bool IsAreaOn() const;
	// the real terrain is to be taken from the internet: the switch of the external data, and no answer without terrain in this scenery
	bool IsWanted() const;
	void SetWanted(bool const Wanted);
	// the place picked in the terrain window: the terrain model and the orthophoto take it
	void PlaceScenery(glm::dvec2 const &Point);
	// the work under way: what's left of it and the button to stop it; Compact: one line, for the 3d view
	void RenderProgress(bool const Compact);
	// over the 3d view while the terrain panel isn't seen
	void RenderBanner();
	void RenderBuried();
	// the line of the offer in the panel of the laying
	void RenderOfferLine();
	// the switch of the formations following the tracks, in the panel of the tracks
	void RenderFollowSwitch();
	// what's added to the heights of the model; fitted: they meet the tracks so
	double Offset() const { return state.offset; }
	bool IsFitted() const { return state.fitted; }
	void SetOffset(double Metres, bool ToTracks);
	// how it's loaded and laid, kept with the settings of the editor
	double Band() const { return state.band; }
	void SetBand(double const Metres) { state.band = Metres; }
	bool ShapesTracks() const { return state.shape; }
	void SetShapesTracks(bool const Shape) { state.shape = Shape; }
	bool FollowsTracks() const { return state.follow; }
	void SetFollowsTracks(bool const Follow) { state.follow = Follow; }
	bool GrowsWhileLaying() const { return state.grow; }
	void SetGrowsWhileLaying(bool const Grow) { state.grow = Grow; }
	// what's told in its panel
	std::string const &Status() const { return state.status; }
	void Tell(std::string Text) { state.status = std::move(Text); }
	std::string const &Error() const { return state.error; }
	void TellError(std::string Text) { state.error = std::move(Text); }
	// the tracks are to be put onto the model: the terrain no longer drawn under them, the progress and the error from the start
	void BeginTrackFit();
	bool IsFitting() const { return state.fitting; }
	bool IsUnder() const { return state.under; }
	bool IsGrown() const { return state.grown; }
	std::vector<heightmap::chunk_key> const &Pending() const { return state.pending; }
	std::size_t MadeCount() const { return state.made; }
	// the terrain is being offered to the new scenery
	bool IsOffering() const { return state.prompt; }
	bool IsOfferLoading() const { return state.offer_loading; }
	bool IsGivenUp(heightmap::chunk_key const &Key) const { return state.given_up.contains(Key); }
	// the self-test holds the terrain back till it lets go
	void Hold(bool const Held) { state.held = Held; }
	bool IsHeld() const { return state.held; }
	// where the scenery lies: the place with the button to change it, or the map to pick it on
	void RenderLocation();
	// what the terrain is made of (application/editormodeterrainyears.cpp): the years the model can be had of, as the index of the
	// sheets has them for the area, the one chosen for the scenery, and the one pointed at in the list, whose sheets are shown
	struct YearsOfModel
	{
		editor_sheets::index index;
		std::vector<glm::dvec2> area;
		std::vector<editor_sheets::survey> surveys;
		bool taken{true}; // what the index gave is in the surveys
		std::string chosen; // empty: the model of the service
		std::string scenery;
		int pointed{-1};
		double retry_at{0.0}; // the index which couldn't be read is asked for again
	};
	YearsOfModel const &Years() const { return years; }
	void ChooseYear(std::string const &Name);
	// the year in use: the one chosen, none without an area, for which there are no sheets to look for
	std::string YearInUse() const;
	void RenderYears();
	void RenderYearState();
	// how far the model of the download area got, and what holds it
	editor_download::report Download() const;
	// the terrain there is already made anew of the model chosen, the chunks changed by hand only when asked for
	struct RemakeList
	{
		std::vector<heightmap::chunk_key> keys; // of the area, looked at a few a frame
		std::size_t next{0};
		std::vector<heightmap::chunk_key> plain; // as the model made them
		std::vector<heightmap::chunk_key> by_hand; // changed since, or nobody knows
		bool all{false};
	};
	RemakeList &Remake() { return remake; }
	void BeginRemake();
	void LookForRemake();
	void StartRemake();
	void RenderRemake();
	// what the terrain under the camera is of; empty: there's none
	std::string OriginText() const;
	// the terrain grown around the track laid now, not waiting for its time
	void GrowNow();
	// the terrain of the download area: the chunks made, its squares asked for again, turned on or off for this run only
	std::size_t AreaMade() const { return areaTerrain.made; }
	void RetryArea() { nmt.prefetch_retry(); }
	void SetAreaForRun(bool const On) { areaTerrain.run_only = On; }

  private:
	struct State
	{
		double offset{0.0}; // added to the heights of the model, so they meet the tracks of the scenery
		bool fitted{false};
		bool fitting{false}; // waiting for the model under the places of the tracks the offset is worked out from
		std::vector<nmt_place> fit;
		double spread{0.0}; // how much the tracks differ from the model about the offset, m
		std::size_t samples{0};
		double band{300.0}; // m from the tracks the chunks made along them reach
		bool shape{true}; // the formation and the slopes of the tracks as modifiers of the terrain
		bool local{false}; // the terrain under the tracks is made anew only around the camera
		// the model from the sheets downloaded by hand (.asc) in a folder, where they lie; kept per scenery
		std::string sheetscenery; // the scenery the settings below were read for
		bool sheets{false};
		std::array<char, 512> sheetfolder{};
		float correction{0.0f}; // m added to the heights of the sheets
		bool grow{true}; // while a track is laid, the terrain is made around the cursor where there's none
		// the answer Without terrain for the scenery open: nothing of the model is made around the camera by itself, whatever the
		// settings, which stay as they were for the other sceneries
		bool declined{false};
		bool accepted{false}; // the terrain of the offer taken for this scenery, whatever the settings say
		bool follow{true}; // a track with its formation edited takes it along, the formation led anew
		bool grown{false}; // the chunks waiting were all asked for by growing: the formations aren't made anew after them
		bool reshape{false}; // the formations of the tracks laid anew once the chunks waiting are made, as the tracks are put onto the terrain
		double grow_time{-10.0};
		double slope{1.5};
		double reach{60.0};
		std::vector<heightmap::chunk_key> pending; // chunks to make once their model is in
		// the self-test holds the terrain back: the chunks waiting aren't made, the model isn't read for the ground, till it lets go
		bool held{false};
		// of the chunks waiting, those there already with flat ground, made without the model: the model fills their ground
		std::set<heightmap::chunk_key> refill;
		std::set<heightmap::chunk_key> given_up; // chunks the growing gave up, next to terrain not from the model: not asked for again
		std::size_t made{0};
		std::size_t empty{0}; // chunks not made: the model has no data there
		std::size_t foreign{0}; // chunks not made ahead: the terrain beside isn't of the model
		std::optional<double> ahead; // how much the terrain made ahead lies over the model
		std::set<TTrack *> changed; // tracks whose formations are to follow them
		std::set<std::string, std::less<>> gone; // names of the tracks removed, whose formations go with them
		// of the tracks with no name changed, whose formations go by where they lie, the place each lay at before
		// the uuid tells whether it's the track still: one of a region let go of may leave its address to another
		struct FormationKept
		{
			std::string name;
			UID uuid;
		};
		std::unordered_map<TTrack const *, FormationKept> formations_kept;
		double changed_time{0.0};
		std::size_t shaped{0};
		std::string status;
		std::string error;
		bool camera_check{false}; // chunks were made: the 3d camera may be under them now
		std::vector<std::string> buried; // the tracks just laid, when a part of them is hidden in the ground
		double buried_length{0.0}; // m of them hidden
		std::size_t fetch_most{0}; // the most squares of the model waited for since the loading began, for its progress
		// the terrain made under the tracks as they are: the model drawn to them by the difference found at the places along them,
		// fading out away from them into the offset of the whole scenery
		bool under{false};
		std::vector<glm::dvec3> anchors; // x, z of a place of the tracks, the formation there less the model
		std::map<std::pair<int, int>, std::vector<std::size_t>> anchor_cells; // the anchors in squares of the plan
		bool offered{false}; // the terrain was offered to the scenery begun without it
		bool prompt{false}; // the line of the offer is shown in the panel of the laying
		bool offer_loading{false}; // and the terrain of the offer is being loaded
		bool moving{false}; // the place being picked again
		bool chosen{false}; // a place was clicked on the map or typed in this panel, not just the old one shown
		std::array<char, 96> place{}; // typed: degrees or PUWG 1992
		int shown{-1}; // the frame the terrain panel showed how far the work got
	};
	enum class ChunkResult
	{
		waiting, // for its squares of the model
		made,
		empty // the model has no data there
	};
	// the terrain made around the camera within the area: the chunks there, nearest first, the next one looked at, when the next one
	// may be made, those made (or left: the model has no data there, or the chunk is outside the region) since the scenery opened
	struct AreaTerrain
	{
		std::vector<heightmap::chunk_key> keys;
		std::size_t next{0};
		heightmap::chunk_key centre{0, 0};
		bool listed{false};
		double resume{0.0};
		std::size_t made{0};
		std::size_t square_made{0}; // of them, in the square around the camera now
		bool refit{false};     // chunks made since the photos were last laid onto the ground
		bool passed_over{false}; // a chunk was left as its model didn't come in time: looked at again after a while
		double waiting{-1.0};  // since when the next chunk waits for its model; -1: it doesn't
		std::string held{"-"}; // what held it last, as logged; empty: nothing
		double took{0.0};      // s the chunks of the square around the camera took, all and the longest
		double took_most{0.0};
		std::set<heightmap::chunk_key> empty;
		std::optional<bool> run_only; // the selftest turned it on or off for its run, the setting left as it is
	};
	struct PendingSketch; // what draw_overlay() draws with
	// Offset: the heights of the model go up or down by it in the whole chunk, in place of the offsets of the fit
	ChunkResult addChunk(heightmap::chunk_key const &Key, std::optional<double> const Offset = std::nullopt);
	// the height the ground will have where the terrain is made ahead of the track laid and isn't there yet
	bool groundAhead(double const X, double const Z, double &Height) const;
	void areaChunk(heightmap::chunk_key const &key, double const now);
	void areaHeld(char const *Reason);
	void areaDone(double const now);
	void areaList(heightmap::chunk_key const &centre);
	char const *areaReason() const;
	// the terrain of the scenery made from the model around the camera within the download area, a chunk at a time while nothing
	// else is done with the model and the frames are quick: edited chunks wait in memory to be saved, so not the whole area at once
	void makeAreaTerrain();
	void beginFormation(heightmap::modifier &modifier, nmt_place const &place, int const piece) const;
	void carryFormations(std::vector<TTrack *> const *Only);
	std::vector<TTrack *> changedShaped(std::vector<std::string> const &Dropped) const;
	// the offset a chunk made from the model where there's no terrain gets: of the terrain made from the model beside it, empty
	// (the offset of the scenery) beside terrain made by hand or none
	std::optional<double> chunkOffset(heightmap::chunk_key const &Key) const;
	void chunksMade(std::vector<heightmap::chunk_key> const &changed);
	void dropSame(std::vector<TTrack *> const &Only, std::vector<heightmap::modifier> &laid);
	void finishFit();
	// a chunk there with its ground level all over, as made where there was no ground and no model: none of the shape of the land
	bool flatChunk(heightmap::chunk_key const &Key) const;
	void followTracks();
	// the name the formation of the track is under in the terrain, until it's laid anew
	std::string formationKept(TTrack const &Track) const;
	std::map<std::tuple<TTrack *, int, int>, heightmap::modifier> formations(std::vector<TTrack *> const *Only, std::vector<nmt_place> &over) const;
	std::vector<std::string> formationsGone() const;
	void growTerrain();
	int makePending(std::vector<heightmap::chunk_key> &changed);
	bool makePendingChunk(heightmap::chunk_key const key, bool const refilled, std::vector<heightmap::chunk_key> &changed);
	void markOver(std::vector<nmt_place> &result) const;
	// StartOffer() once, as the first track of such a scenery is laid
	void offerTerrain();
	// added to the height of the model at the place: the offset of the scenery, drawn to the tracks near them
	double offsetAt(double const X, double const Z) const;
	double pendingLevel(glm::dvec2 const &camera) const;
	// the same along the edges the chunk shares with the chunks beside it in memory
	std::optional<double> seamOffset(heightmap::chunk_key const &Key, bool &Foreign) const;
	// the terrain made so far stays, what's waiting is dropped, the grade lines not fitted yet are left
	void stopWork();
	// how much the terrain lies over the model at the points: none where there's too little terrain at them, nor where it
	// doesn't follow the model (Foreign), as one made by hand
	std::optional<double> terrainOffset(std::vector<glm::dvec2> const &Points, bool &Foreign) const;
	void underAnchors();
	void renderBand(bool const busy);
	void renderFormation(bool const busy);
	void renderMessages(bool const busy);
	// where the scenery lies: the map to click on, the place typed; true once it's placed
	bool renderPlacePicker(bool const Moving);
	void renderPlaced(bool const busy);
	void changePlace();
	void renderSettings(bool const busy);
	void renderSheets();
	// the name the settings of the scenery are kept under
	static std::string sceneryName();
	// what's picked in the list of the years: one of them, or the sheets of the folder
	struct YearPick
	{
		std::string name;
		bool folder{false};
	};
	// what's downloaded in the background as the settings and the area have it now, each frame
	void updateDownload();
	void updateYears();
	void reloadArea();
	void keepSheets();
	void pickYear(YearPick const &Pick);
	std::string yearLabel() const;
	void renderYearRows(std::optional<YearPick> &Picked);
	void renderYearsMissing();
	void renderRemakeQuestion();
	std::string originOf(heightmap::chunk_key const &Key) const;
	bool isPlain(heightmap::chunk_data const &Chunk) const;

	editor_services &services;
	editor_terrain_host &terrain;
	editor_terrain_model_host &host;
	editor_orthophoto &photos;
	terrain_streamer &streamer{EditorTerrain};
	editor_nmt nmt;
	editor_map placeMap;
	State state;
	std::vector<glm::dvec2> prefetched; // the download area the terrain model was given
	AreaTerrain areaTerrain;
	YearsOfModel years;
	RemakeList remake;
};
