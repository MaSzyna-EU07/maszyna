#pragma once

#include "world/powerline_entry.h"

#include <memory>
#include <vector>

namespace test
{

// the lines and the poles of the power lines PowerlineEntries() gives the save of the scenery; a test puts its own in
std::vector<std::unique_ptr<powerline_entry>> &powerlineEntries();

} // namespace test
