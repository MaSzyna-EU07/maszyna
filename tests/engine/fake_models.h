#pragma once

#include "model/Model3d.h"
#include "world/Event.h"

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace test {

// a model the scenery finds under its Name, with the parts of those names (Light_On00, winter_variant and the like, or any other): the
// classes are the game's, with no geometry. it's there as long as the object is
class Model
{
  public:
	Model(std::string_view Name, std::vector<std::string> const &Parts);
	~Model();
	Model(Model const &) = delete;
	Model &operator=(Model const &) = delete;

	TModel3d &model() { return m_model; }
	// what its parts show, a line each
	std::string shown() const;
	TSubModel *part(std::string_view Name) const;

  private:
	TModel3d m_model;
	std::vector<std::unique_ptr<TSubModel>> m_parts;
};

// an event which is only ever told of, never run
basic_event *someEvent();

} // namespace test
