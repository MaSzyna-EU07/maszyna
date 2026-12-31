/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TTrack;

// how far the tracks being put onto the terrain model are
enum class TrackFitStage
{
	idle,
	fetching, // the model under the tracks
	grading // the grade lines fitted, a few each frame
};

// what the terrain model asks of the editor besides the services of the tools: the photos of the download area, the laying of the
// tracks, and the tracks put onto the model
class editor_terrain_model_host
{
  public:
	struct FileOrigin
	{
		glm::dvec2 origin{0.0}; // northing, easting
		std::string line; // of the file
	};
	struct LayingCursor
	{
		glm::dvec3 at{0.0};
		bool begun{false}; // its first point is placed, or a track is dragged from a free end
		bool tool{false}; // the laying tool, not the dragging of an end
	};
	struct TrackFit
	{
		TrackFitStage stage{TrackFitStage::idle};
		std::size_t lines{0}; // fitted
		std::size_t left{0}; // tracks to be fitted yet
		std::size_t tracks{0}; // in all
		bool run{false}; // under way, the chunks after the grade lines too
	};

	virtual void show_photos() = 0; // unless the user turned them off
	virtual void refit_photos() = 0; // laid onto the ground anew
	virtual void place_photos(glm::dvec2 const &Point) = 0; // the middle of the scenery there: easting, northing
	virtual bool in_download_area(glm::dvec2 const &Low, glm::dvec2 const &High) const = 0;
	virtual bool downloads_paused() const = 0;
	virtual void open_external_data() = 0; // the page of what comes from the internet: the place, the area, the downloads
	virtual bool external_data_open() const = 0;
	virtual bool scenery_named() const = 0;
	virtual bool brushing_terrain() const = 0; // a stroke of the terrain brush is under way
	virtual void camera_above_ground() const = 0;
	virtual std::optional<FileOrigin> file_georeference() = 0; // the place of the scenery its file gives
	virtual std::optional<LayingCursor> laying_cursor() const = 0; // nothing: no track is being laid
	virtual bool laying_shown() const = 0; // the work at hand is still the laying or the shape of the tracks
	// the change of the terrain in the step of the history of the change of the tracks before it
	virtual void terrain_after_tracks(std::function<void()> const &Change) = 0;
	virtual bool own_bed(TTrack const &Track) const = 0;
	virtual std::pair<double, double> ballast_of(TTrack const &Track) const = 0; // its depth, and from the axis to its foot
	virtual TrackFit track_fit() const = 0;
	virtual bool step_track_fit() = 0; // false: there's nothing to do
	virtual bool stop_track_fit() = 0; // true: grade lines were fitted, they stay
	virtual void end_track_fit() = 0; // the chunks after it are made
	virtual void forget_track_fit() = 0; // what the last one found
	virtual void render_tracks_onto_terrain() = 0;
	// the points of the lines over a bridge or a viaduct, in squares of the plan: no formation is laid there
	virtual std::map<std::pair<int, int>, std::vector<glm::dvec3>> const &bridged() const = 0;

  protected:
	~editor_terrain_model_host() = default;
};
