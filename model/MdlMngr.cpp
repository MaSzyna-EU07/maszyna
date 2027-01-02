/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak and others

*/

#include "stdafx.h"
#include "model/MdlMngr.h"

#include "model/Model3d.h"
#include "model/TreeGenXModels.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include <format>
#include "utilities/crashdump_format.h"
#include "utilities/utilities.h"
#include "application/modelview.h"

// loads a model into the container
TModel3d *
TMdlContainer::LoadModel(std::string const &Name, bool const Dynamic, bool const Streamable) { 

    Model = std::make_shared<TModel3d>();
    Model->m_streamable = Streamable;
    Model->m_drawnelsewhere = ( false == Streamable ) && ( false == Dynamic );
    if( true == Model->LoadFromFile( Name, Dynamic ) ) {
        m_name = Name;
        return Model.get();
    }
    else {
        m_name.clear();
        Model = nullptr;
        return nullptr;
    }
};

TModelsManager::modelcontainer_sequence TModelsManager::m_models { 1, TMdlContainer{} };
TModelsManager::stringmodelcontainerindex_map TModelsManager::m_modelsmap;

// the loaded models which not only the instances of the scenery draw
std::vector<TModel3d *>
TModelsManager::DrawnElsewhere() {

    std::vector<TModel3d *> models;
    for( auto const &container : m_models ) {
        if( ( container.Model != nullptr ) && container.Model->m_drawnelsewhere ) {
            models.push_back( container.Model.get() );
        }
    }
    return models;
}

// what the loaded models keep in memory, for the debug panel
TModelsManager::memory_data
TModelsManager::memory() {

    memory_data result;
    std::vector<TSubModel const *> pending;
    for( auto const &container : m_models ) {
        if( container.Model == nullptr ) { continue; }
        ++result.models;
        pending.assign( 1, container.Model->Root );
        while( false == pending.empty() ) {
            auto const *submodel { pending.back() };
            pending.pop_back();
            if( submodel == nullptr ) { continue; }
            ++result.submodels.count;
            result.submodels.bytes += memory_of( submodel->Vertices ) + memory_of( submodel->Userdata ) + memory_of( submodel->Indices );
            pending.push_back( submodel->Child );
            pending.push_back( submodel->Next );
        }
    }
    return result;
}

void
TModelsManager::release() {

    std::vector<TSubModel *> pending;
    for( auto const &[ name, index ] : m_modelsmap ) {
        auto const *model { m_models[ index ].Model.get() };
        if( model == nullptr ) { continue; }
        pending.assign( 1, model->Root );
        while( false == pending.empty() ) {
            auto *submodel { pending.back() };
            pending.pop_back();
            if( submodel == nullptr ) { continue; }
            GfxRenderer->Release_Material( submodel->GetMaterial() );
            pending.push_back( submodel->ChildGet() );
            pending.push_back( submodel->NextGet() );
        }
        GfxRenderer->ClearBank( model->m_geometrybank );
    }
    m_modelsmap.clear();
}

// loads a model into the table
TModel3d *
TModelsManager::LoadModel(std::string const &Name, std::string const &virtualName, bool dynamic, bool const Streamable) {
    // the model a crash in the loading happened on, for the crash report
    crashdump::ActivityScope const loading{crashdump::Activity::model, Name};
    m_models.emplace_back();
    auto model = m_models.back().LoadModel( Name, dynamic, Streamable );
    if( model != nullptr ) {
		m_modelsmap.try_emplace( virtualName, m_models.size() - 1 );
    }
    else {
        m_models.pop_back();
		m_modelsmap.try_emplace( virtualName, null_handle );
    }
    return model;
}

TModel3d *
TModelsManager::KeepGenerated(std::string const &Name, function_ref<std::string()> const MakeText) {
    if( auto const [found, model] { find_in_databank( Name ) }; found ) {
        return model;
    }
    m_models.emplace_back();
    auto &container { m_models.back() };
    container.Model = std::make_shared<TModel3d>();
    if( false == container.Model->LoadFromText( Name, MakeText() ) ) {
        m_models.pop_back();
        return nullptr;
    }
    container.m_name = Name;
    m_modelsmap.try_emplace( Name, m_models.size() - 1 );
    return container.Model.get();
}

TModel3d *
TModelsManager::GetModel(std::string const &Name, bool const Dynamic, bool const Logerrors, int uid, bool const Streamable )
{ // the model can be in an entry "node...model" or "node...dynamic", or be an additional one of a dynamic
    // (cab, interior, load)
    // "node...dynamic" gives the path in "\dynamic\", with at least 1 level, usually
    // there are 2
    // "node...model" can be a typical static model with a path, by default in "\scenery\" or
    // "\models"
    // or a model from "\dynamic\", to put a car or a coach which doesn't move
    // - with the path it is called from, e.g. dir="scenery\bud\" or dir="dynamic\pkp\st44_v1\"
    // plus name="model.t3d"
    // - with the default path of the models, e.g. "scenery\" or "models\" plus name="bud\dombale.t3d"
    // (dir="")
    // - with an exact path, e.g. name="\scenery\bud\dombale.t3d" (dir="")
    // calls:
    // - conversion of everything to E3D, exact path, textures where the file is
    // - cab, exact path, textures from the folder of the model
    // - load, exact path, textures from the folder of the model
    // - model, exact path, textures from the folder of the model
    // - gangways, exact path, textures from the folder of the model
    // - simplified interior, exact path, textures from the folder of the model
    // - animated sky, path from the entry, textures not defined
    // - animated model - Init() - to be checked
    std::string const buftp { Global.asCurrentTexturePath }; // remember the present path of the textures,
    std::string filename { Name };
    if( false == Dynamic
     && contains(Name, '/') ) {
        // take the textures from the folder of the model
        // when loading vehicles the path is set by the calling routine, so we can skip it here
        if( model_view::Opened( Name ) ) {
            // the model opened from Explorer (eu07 -model), named whole: the textures of its own data first
            Global.asCurrentTexturePath = model_view::TextureFolder( Global.model_view );
        }
        else {
            Global.asCurrentTexturePath += Name;
            Global.asCurrentTexturePath.erase( Global.asCurrentTexturePath.rfind( '/' ) + 1 );
        }
    }
    erase_extension( filename );
    filename = ToLower( filename );
    // a tree of TreeGenX: the model of its variant for the time of the year, made the first time
    auto tree { false };
    if( auto const resolved { treegenx::resolve( filename ) }; resolved != filename ) {
        // its textures are made beside the model, in the folder of the time of the year
        Global.asCurrentTexturePath = std::string{ paths::models } + resolved.substr( 0, resolved.rfind( '/' ) + 1 );
        filename = resolved;
        tree = true;
    }
	std::string postfix;
	if (uid != 0)
		postfix = std::format("^^{}", uid);

	// see if we have it in the databank
	auto [banklookupfound, banklookupmodel]{ find_in_databank( filename + postfix ) };
    TModel3d *model { banklookupmodel };
    if( true == banklookupfound ) {
        Global.asCurrentTexturePath = buftp;
        // a model streamed for the scenery, wanted now by something which reads its vertices (a vehicle): its geometry kept for good
        if( ( model != nullptr ) && ( false == Streamable ) ) {
            model->m_drawnelsewhere = ( model->m_drawnelsewhere || ( false == Dynamic ) );
            model->pin_geometry();
        }
        return model;
    }

    // first load attempt, check if it's on disk

    if( std::string disklookup { find_on_disk( filename ) }; false == disklookup.empty() ) {
		model = LoadModel( disklookup, disklookup + postfix, Dynamic, Streamable ); // model not found, so load it
        if( tree && ( model != nullptr ) ) {
            // the wind takes the crown beyond the bounds of the model: its instances are culled with as much to spare
            model->sway_reach( treegenx::sway_reach( *model ) );
        }
    }
    else {
        // there's nothing matching in the databank nor on the disk, report failure...
        if( Logerrors ) {
            ErrorLog( "Bad file: failed to locate 3d model file \"" + filename + "\"", logtype::file );
        }
        // ...and link it with the error model slot
		m_modelsmap.try_emplace( filename + postfix, null_handle );
    }
    Global.asCurrentTexturePath = buftp; // bring the path of the textures back
    return model; // null after an error
};

std::pair<bool, TModel3d *>
TModelsManager::find_in_databank( std::string const &Name ) {

    std::vector<std::string> filenames {
        Name,
        paths::models + Name };

    for( auto const &filename : filenames ) {
        auto const lookup { m_modelsmap.find( filename ) };
        if( lookup != m_modelsmap.end() ) {
            return { true, m_models[ lookup->second ].Model.get() };
        }
    }

    return { false, nullptr };
}

// checks whether specified file exists. returns name of the located file, or empty string.
// the file is found in any case, as the scenery made on Windows names it, but the name is given back as asked for: it's the key of
// the bank, and TModel3d::LoadFromFile() opens the file as it's named on the disk
std::string
TModelsManager::find_on_disk( std::string const &Name ) {

    // the model opened from Explorer (eu07 -model): the very file opened
    if( auto const opened { model_view::OpenedAs( Name ) }; false == opened.empty() ) {
        return FileCased( Name + opened ).empty() ? std::string{} : Name;
    }
    return find_on_disk( Name, Global.modelformat_eu07m );
}

std::string
TModelsManager::find_on_disk( std::string const &Name, bool const Ng3d ) {

    std::vector<std::string> extensions { { ".e3d" }, { ".t3d" } };
    if( Ng3d ) {
        // a model may come as an .ng3d alone
        extensions.emplace_back( ".ng3d" );
    }
    // the name comes from the data: a path leading out of the folder of the simulator isn't looked for. a name with a leading
    // separator is found among the models only
    auto const named { data_path_safe( Name ) };
    auto const inmodels { DataPathAllowed( paths::models + Name ) };
    if( ( false == named ) && ( false == inmodels ) ) {
        return {};
    }
    for( auto const &extension : extensions ) {

        if( named && ( false == FileCased( Name + extension ).empty() ) ) {
            return Name;
        }
        if( inmodels && ( false == FileCased( paths::models + Name + extension ).empty() ) ) {
            return paths::models + Name;
        }
    }

    return {};
}

//---------------------------------------------------------------------------
