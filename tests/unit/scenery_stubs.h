#pragma once

#include "model/Model3d.h"
#include "scene/scene.h"
#include "world/Track.h"
#include "world/powerline_entry.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace test
{

// what a memory cell was asked by TMemCell::Compare(), in the order it was asked
struct memcell_question
{
	std::string text;
	double value1{0.0};
	double value2{0.0};
	int mask{0};
};
std::vector<memcell_question> &memcellQuestions();

// the models TModelsManager::GetModel() gives by their names; a test puts its own in. a model of another name there isn't
std::map<std::string, TModel3d *, std::less<>> &models();

// the lines and the poles of the power lines PowerlineEntries() gives the save of the scenery; a test puts its own in
std::vector<std::unique_ptr<powerline_entry>> &powerlineEntries();

// the time Timer::GetDeltaTime() says went by, none unless a test sets it
double &delta_time();

// the simulation with a region and tracks of its own in place of the empty one, for the life of the object
class scenery_scope
{
  public:
	explicit scenery_scope(bool const Region = true);
	~scenery_scope();
	scenery_scope(scenery_scope const &) = delete;
	scenery_scope &operator=(scenery_scope const &) = delete;

	// a track of the paths in the table of the tracks, and in the cells of the ends of its paths
	TTrack &track(std::vector<segment_data> const &Paths, TTrackType const Type = tt_Normal);
	// a place in the table and in the cell of the point which holds no track any more
	void no_track(glm::dvec3 const &Point);

  private:
	std::unique_ptr<scene::basic_region> m_region;
	std::vector<std::unique_ptr<TTrack>> m_tracks;
};

} // namespace test
