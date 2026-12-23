#pragma once

#include "utilities/fileassociation.h"

#include <filesystem>
#include <optional>
#include <span>
#include <string>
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
// the file of a skin named as a scenery names it (relative to textures, without the extension), whole when the data under Root
// has it, else as it is given, for the game to look it up in its own data
std::string SkinFile(std::filesystem::path const &Root, std::string const &Skin);
// the data the model shown lies in (DataRoot()), whose files are looked for before those of the game: the textures, the
// materials and the files included; none but for eu07 -model
void SetOwnData(std::filesystem::path const &Root);
// its folder of textures, whole, with a / at the end; empty when there is none
std::string const &OwnTextures();
// the file of the name (from the folder of the game) in that data, whole, when it is there; empty when it isn't
std::string InOwnData(std::string const &Name);
// the scenery the model is shown in, empty and lit at noon, written into Folder; false when it can't be
bool WriteScenery(std::filesystem::path const &Folder, std::string const &Name);

} // namespace model_view
