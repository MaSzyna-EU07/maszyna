#pragma once

#include "utilities/fileassociation.h"

#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

// eu07 -model <file>: a model opened from Explorer, shown alone in the editor, in an empty, lit scene
namespace model_view
{

// -model is among the arguments
bool Asked(std::span<char *const> Arguments);
// the folder of the data the model lies in: the one which holds the models or dynamic folder it is in; none when it is in neither
std::optional<std::filesystem::path> DataRoot(std::filesystem::path const &Model);
// where the textures of the model are looked for first, with a / at the end: for one in models/<folder>, textures/<folder> of its
// data; for any other, the folder of the model
std::string TextureFolder(std::filesystem::path const &Model);
// the exe, whole; empty when it can't be told
std::filesystem::path Program();
// the folder of the game: the one of the exe, whatever the folder the game was started in
std::filesystem::path GameFolder();
// .t3d, .e3d and .ng3d opened with the program (-model) by a double click
file_association::association ModelAssociation(std::filesystem::path const &Program);
// eu07 -register-models / -unregister-models: that association made for the user who runs it, or taken back; Classes: the key of
// the classes under HKEY_CURRENT_USER (Software\Classes), another one for a test. the exit code, what was done said on the console
int RegisterModels(std::wstring const &Classes, bool Register);
// the name the sceneries of its data give the model: its path from the models or dynamic folder, with / and without the
// extension, in lower case; the file name alone when it is in neither
std::string SceneryName(std::filesystem::path const &Model);
// the skins the sceneries of the data under Root put on the model of the name (SceneryName()): the word after its name in a node,
// and the first parameter of the uses of an include which gives it (p1); each once, in the order found. reads every scenery file
// of the data, so it is run on a thread of its own
std::vector<std::string> SceneSkins(std::filesystem::path const &Root, std::string const &Name);
// the skins of a vehicle's model: the materials <name>,1.mat of the folder of its textures (TextureFolder()), each as its <name>
// from there
std::vector<std::string> VehicleSkins(std::filesystem::path const &Model);
// the skin a scenery model most likely wears, from the names of the textures beside it (default_skin::Guess()): from textures for
// one in models, as a scenery names it, from the folder of its textures for any other. never whole: the game takes what follows a
// colon in the name of a texture for its traits. empty when none is guessed
std::string GuessedSkin(std::filesystem::path const &Model);
// the extension (.t3d, .e3d, .ng3d) of the file opened (Global.model_view), when Name (whole, without the extension) is that
// model: it's loaded from that very file, not from another one beside it. empty for any other model
std::string OpenedAs(std::string const &Name);
// whether Name (whole, with the extension or without) is the model opened (Global.model_view)
bool Opened(std::string const &Name);
// the data the model shown lies in (DataRoot()), whose files are looked for before those of the game: the textures, the
// materials and the files included; none but for eu07 -model, and with an empty Root
void SetOwnData(std::filesystem::path const &Root);
// what follows is the one place which says which whole paths come from the user, who opened the model, and not from the data: the
// model itself (Opened()), and the paths a name found in the data (a texture, a material) has in the folders the model stands for,
// that of its textures while it is loaded (Global.asCurrentTexturePath) and the textures of its data. only a relative Name which
// stays in the data of the model, or in its folder when it lies in none, has any. none but for eu07 -model
std::vector<std::string> OwnPaths(std::string const &Name);
// the first of those there is with one of the extensions, as FileExists() gives it
std::pair<std::string, std::string> OwnFile(std::string const &Name, std::vector<std::string> const &Extensions);
// the file of the name (from the folder of the game) in that data, whole, when it is there; empty when it isn't. only of its
// models, dynamic and textures: the settings and the rest are the game's own, as is a name which leads out of the data
std::string InOwnData(std::string const &Name);
// the scenery the model is shown in, empty and lit at noon, written into Folder; false when it can't be
bool WriteScenery(std::filesystem::path const &Folder, std::string const &Name);

} // namespace model_view
