// stand-ins for what the load of a vehicle (vehicle/dynamic/load.cpp) asks of the models and of the rest of the vehicle

#include "stdafx.h"
#include "fake_load.h"

#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/DynObj.h"
#include "vehicle/dynamic/internal.h"

int &test::loadPieces()
{
	static int count{0};
	return count;
}

int TSubModel::count_children() { return test::loadPieces(); } // NOSONAR(cpp:S5817) signature from model/Model3d.h
void TSubModel::SetSelfIllum(float, bool, bool) { /* no lights here */ } // NOSONAR(cpp:S5817) signature from model/Model3d.h
void TModel3d::Init() { /* nothing to prepare */ } // NOSONAR(cpp:S5817) signature from model/Model3d.h

TSubModel *GetSubmodelFromName(TModel3d const *const Model, std::string const &Name) { return Model != nullptr ? Model->GetFromName(Name) : nullptr; }

// the load is of the model of its name, a test::Model
TModel3d *TDynamicObject::LoadMMediaFile_mdload(std::string const &Name) const { return TModelsManager::GetModel(Name); } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
// a vehicle of these tests stands alone
TDynamicObject *TDynamicObject::NextConnected() const { return nullptr; } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
TDynamicObject *TDynamicObject::PrevConnected() const { return nullptr; } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
