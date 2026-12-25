#pragma once

#include <string>
#include <vector>

namespace test {

// the renderer of the game for the life of the object: it draws nothing, and its materials are those of the names given, from 1 on
class Renderer
{
  public:
	explicit Renderer(std::vector<std::string> const &Materials);
	~Renderer();
	Renderer(Renderer const &) = delete;
	Renderer &operator=(Renderer const &) = delete;
};

} // namespace test
