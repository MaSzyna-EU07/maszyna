/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the game's own reading of the statements of the types of the records of the world source (world/worldsourcerecord.h): an event by
// make_event() and basic_event::deserialize(), a memory cell by ReadMemCellWords(), which TMemCell::Load() reads it with, as the loader reads them. built with the objects of the
// scenery, into the game and into eu07-package, so a record is made and checked by the very code which reads its statement
namespace world_source_checks {

// sets the checker of each type (world_source_record::SetChecker()); again, it changes nothing
void Register();

} // namespace world_source_checks
