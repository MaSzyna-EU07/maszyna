/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include "utilities/Classes.h"
#include "utilities/functionref.h"
#include "utilities/memorystats.h"
#include "utilities/transparenthash.h"

#include <functional>

class TMdlContainer {
    friend class TModelsManager;
    TModel3d *LoadModel( std::string const &Name, bool const Dynamic, bool const Streamable );
    std::shared_ptr<TModel3d> Model { nullptr };
    std::string m_name;
};

// static class, there is no object of it
class TModelsManager {
public:
	// Streamable: a scenery model, whose geometry may be streamed (modelstreaming). a streamed model asked for by anything else has its
	// geometry loaded and kept for good
	static TModel3d *GetModel(std::string const &Name, bool const dynamic = false, bool const Logerrors = true , int uid = 0, bool const Streamable = false);
	// the loaded models which something else than the instances of the scenery and the vehicles draws too, or may: those asked for with
	// neither Streamable nor dynamic
	static std::vector<TModel3d *> DrawnElsewhere();
	// a model made by the code: what MakeText gives, in the text format of the models, asked for and read the first time under Name (lower case, no extension), which
	// GetModel() finds it by from then on. nullptr if it couldn't be read
	static TModel3d *KeepGenerated(std::string const &Name, function_ref<std::string()> MakeText);
    // what the loaded models keep in memory, for the debug panel: models, submodels with the bytes of their own copies of the
    // geometry (vertices, user data, indices; the gpu gets theirs from the geometry banks)
    struct memory_data {
        std::uint64_t models { 0 };
        memory_count submodels;
    };
    static memory_data memory();
    // lets go of the geometry of every model and of the textures of their materials, for a tool which draws one vehicle after another:
    // a model asked for again is loaded anew. nothing which uses a model may be left. what remains of the models are their submodels,
    // as the renderer knows the models it has seen by their addresses
    static void release();
    // checks whether specified file exists. returns name of the located file, or empty string.
    static std::string find_on_disk( std::string const &Name );
    // the same, with modelformat given (Ng3d), for a thread which mustn't read the settings while the load may change them
    static std::string find_on_disk( std::string const &Name, bool Ng3d );

private:
// types:
    using modelcontainer_sequence = std::deque<TMdlContainer>;
    using stringmodelcontainerindex_map = std::unordered_map<std::string, modelcontainer_sequence::size_type, transparent_string_hash, std::equal_to<>>;
// members:
    static modelcontainer_sequence m_models;
    static stringmodelcontainerindex_map m_modelsmap;
// methods:
	static TModel3d *LoadModel(std::string const &Name, const std::string &virtualName, bool const Dynamic, bool const Streamable );
    static std::pair<bool, TModel3d *> find_in_databank( std::string const &Name );

};

//---------------------------------------------------------------------------
