/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/worldload.h"

#include <cstdint>
#include <memory>

// the readers of the records of the statements of a scenario (world/worldsourcescenario.h) for the load from records (world/worldload.h):
// atmo, camera, sky, time, lua, FirstInit, the sections of old (light, description, test), a trainset whole, an endtrainset alone and a
// vehicle alone. their values (simulation/scenariovalues.h) go to the functions the text way calls after it has read the words
namespace world_load {

std::unique_ptr<Statement> ReadAtmoRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadCameraRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadSkyRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadTimeRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadLuaRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadFirstInitRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
// config ... endconfig: the settings read as the config block of a scenery reads them (global_settings::ConfigParseScenery())
std::unique_ptr<Statement> ReadConfigRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadOldRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadTrainsetRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadTrainsetEndRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);
std::unique_ptr<Statement> ReadVehicleRecord(std::uint32_t Form, std::uint32_t Version, Fields &Values, Origin const &Where);

} // namespace world_load
