#include "stdafx.h"
#include "application/modelview.h"
#include "model/defaultskin.h"
#include "utilities/globalsession.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <exception>
#include <format>
#include <fstream>
#include <iostream>
#include <iterator>
#include <system_error>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace model_view
{
namespace
{

// the path as text, empty for one the code page can't hold: string() throws on it on Windows
std::string textOf(std::filesystem::path const &Path)
{
	try
	{
		return Path.generic_string();
	}
	catch (std::system_error const &)
	{
		return {};
	}
}

// the names of the files of the folder, those the code page can't hold left out: the game couldn't open them by their names
std::vector<std::string> fileNames(std::filesystem::path const &Folder)
{
	std::vector<std::string> names;
	std::error_code error;
	for (std::filesystem::directory_iterator entry{Folder, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error))
	{
		if (auto name{textOf(entry->path().filename())}; false == name.empty())
			names.push_back(std::move(name));
	}
	return names;
}

// the folder as text, with a / at the end
std::string folderText(std::filesystem::path const &Folder)
{
	auto text{Folder.generic_string()};
	if (false == text.empty() && text.back() != '/')
		text += '/';
	return text;
}

// whether the Name found in the data, looked for in the Folder (from the root of the data of the user), stays under that root:
// relative, without a colon (a drive, a stream) and with no more steps up than the folders before them
bool staysInside(std::string_view const Folder, std::string_view const Name)
{
	if (Name.empty() || Name.front() == '/' || Name.front() == '\\' || Name.find(':') != std::string_view::npos || Name.find('\0') != std::string_view::npos)
		return false;
	auto const path{std::string{Folder} + std::string{Name}};
	int depth{0};
	for (std::size_t start{0}; start < path.size();)
	{
		auto const end{std::min(path.find_first_of("/\\", start), path.size())};
		// Windows drops the dots and the spaces at the end of a name: ".. " is a step up there as well
		if (auto const part{std::string_view{path}.substr(start, end - start)}; part.find_first_not_of(". ") != std::string_view::npos)
			++depth;
		else if (std::ranges::count(part, '.') >= 2)
		{
			--depth;
			if (depth < 0)
				return false;
		}
		start = end + 1;
	}
	return true;
}

bool sameName(std::filesystem::path const &Folder, std::string_view const Name)
{
	auto const name{Folder.filename().generic_string()};
	return std::ranges::equal(name, Name, [](char const Left, char const Right) { return std::tolower(static_cast<unsigned char>(Left)) == std::tolower(static_cast<unsigned char>(Right)); });
}

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](char const Letter) { return static_cast<char>(std::tolower(static_cast<unsigned char>(Letter))); });
	return Text;
}

bool separator(char const Letter)
{
	return Letter == ' ' || Letter == '\t' || Letter == '\r' || Letter == '\n' || Letter == ';';
}

// the word of the text from At on, the separators before it skipped
std::string_view wordAt(std::string_view const Text, std::size_t At)
{
	while (At < Text.size() && separator(Text[At]))
		++At;
	auto end{At};
	while (end < Text.size() && false == separator(Text[end]))
		++end;
	return Text.substr(At, end - At);
}

bool sceneryFile(std::filesystem::path const &File)
{
	auto const extension{lowered(textOf(File.extension()))};
	return extension == ".inc" || extension == ".scm" || extension == ".scn" || extension == ".ctr";
}

std::string readFile(std::filesystem::path const &File)
{
	std::ifstream input{File, std::ios::binary};
	return lowered(std::string{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}});
}

// the words after each place of the name in the text (the name followed by a separator or by an extension and a separator)
void wordsAfter(std::string_view const Text, std::string_view const Name, std::vector<std::string> &Words)
{
	for (auto at{Text.find(Name)}; at != std::string_view::npos; at = Text.find(Name, at + 1))
	{
		if (at > 0 && false == separator(Text[at - 1]) && Text[at - 1] != '/' && Text[at - 1] != '\\')
			continue;
		auto end{at + Name.size()};
		if (auto const extension{Text.substr(end, 4)}; extension == ".t3d" || extension == ".e3d" || extension == ".inc")
			end += 4;
		if (end < Text.size() && false == separator(Text[end]))
			continue;
		if (auto const word{wordAt(Text, end)}; false == word.empty())
			Words.emplace_back(word);
	}
}

void addOnce(std::vector<std::string> &Skins, std::string const &Skin)
{
	if (Skin.empty() || Skin == "none" || Skin.front() == '(' || Skin.front() == '*' || std::ranges::find(Skins, Skin) != Skins.end())
		return;
	Skins.push_back(Skin);
}

} // namespace

bool Asked(std::span<char *const> const Arguments)
{
	return std::ranges::any_of(Arguments, [](char const *Argument) { return Argument != nullptr && std::string_view{Argument} == "-model"; });
}

std::optional<std::filesystem::path> DataRoot(std::filesystem::path const &Model)
{
	for (auto folder{Model.parent_path()}; folder.has_relative_path(); folder = folder.parent_path())
	{
		if (sameName(folder, "models") || sameName(folder, "dynamic"))
			return folder.parent_path();
	}
	return std::nullopt;
}

namespace
{

// the files of the sceneries under the folder, each with its path and its text, till the folder can't be read on
template <typename Read_> void forSceneryFiles(std::filesystem::path const &Scenery, Read_ const &Read)
{
	std::error_code error;
	std::filesystem::recursive_directory_iterator entry{Scenery, std::filesystem::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{})
	{
		if (entry->is_regular_file(error) && sceneryFile(entry->path()))
			Read(entry->path(), readFile(entry->path()));
		entry.increment(error);
	}
}

} // namespace

std::string TextureFolder(std::filesystem::path const &Model)
{
	auto const folder{Model.parent_path()};
	auto const root{DataRoot(Model)};
	if (false == root.has_value())
		return folder.generic_string() + '/';
	// models/<folder>/<model> has its textures in textures/<folder>
	auto const relative{folder.lexically_relative(*root)};
	if (auto part{relative.begin()}; part != relative.end() && sameName(*part, "models"))
	{
		auto textures{*root / "textures"};
		for (++part; part != relative.end(); ++part)
			textures /= *part;
		return textures.generic_string() + '/';
	}
	// dynamic/<group>/<vehicle>/...: the folder of the vehicle, as the game sets it for the models of a vehicle
	if (auto part{relative.begin()}; part != relative.end() && sameName(*part, "dynamic"))
	{
		auto vehicle{*root / *part};
		++part;
		for (int depth = 0; depth < 2; ++depth)
		{
			if (part == relative.end())
				break;
			vehicle /= *part;
			++part;
		}
		return vehicle.generic_string() + '/';
	}
	return folder.generic_string() + '/';
}

std::string SceneryName(std::filesystem::path const &Model)
{
	auto name{Model.filename()};
	if (auto const root{DataRoot(Model)}; root.has_value())
	{
		auto const relative{Model.lexically_relative(*root)};
		name.clear();
		for (auto part{std::next(relative.begin())}; part != relative.end(); ++part)
			name /= *part;
	}
	name.replace_extension();
	return lowered(name.generic_string());
}

std::vector<std::string> SceneSkins(std::filesystem::path const &Root, std::string const &Name)
{
	std::vector<std::string> skins;
	std::vector<std::string> includes;
	auto const scenery{Root / "scenery"};
	// the nodes which name the model with a skin, and the includes which give it the skin of a parameter
	forSceneryFiles(scenery, [&skins, &includes, &scenery, &Name](std::filesystem::path const &File, std::string const &Text) {
		std::vector<std::string> words;
		wordsAfter(Text, Name, words);
		for (auto const &word : words)
		{
			if (word != "(p1)")
				addOnce(skins, word);
			else if (auto include{lowered(textOf(File.lexically_relative(scenery).replace_extension()))}; false == include.empty())
				includes.push_back(std::move(include));
		}
	});
	if (includes.empty())
		return skins;
	// the first parameter of each use of those includes
	forSceneryFiles(scenery, [&skins, &includes](std::filesystem::path const &, std::string const &Text) {
		std::vector<std::string> words;
		for (auto const &include : includes)
			wordsAfter(Text, include, words);
		for (auto const &word : words)
			addOnce(skins, word);
	});
	return skins;
}

std::vector<std::string> VehicleSkins(std::filesystem::path const &Model)
{
	constexpr std::string_view first{",1.mat"};
	std::vector<std::string> skins;
	for (auto const &name : fileNames(TextureFolder(Model)))
	{
		if (name.size() > first.size() && name.ends_with(first))
			skins.push_back(name.substr(0, name.size() - first.size()));
	}
	std::ranges::sort(skins);
	return skins;
}

std::string GuessedSkin(std::filesystem::path const &Model)
{
	auto const folder{TextureFolder(Model)};
	auto const skin{default_skin::Guess(SceneryName(Model) + ".t3d", fileNames(folder))};
	if (auto const root{DataRoot(Model)}; root.has_value() && folder.starts_with((*root / "textures").generic_string() + '/'))
		return skin;
	return std::filesystem::path{skin}.filename().generic_string();
}

std::string OpenedAs(std::string const &Name)
{
	if (Global.model_view.empty())
		return {};
	auto const file{lowered(Global.model_view)};
	for (std::string_view const extension : {".t3d", ".e3d", ".ng3d"})
	{
		if (file.ends_with(extension) && lowered(Name) == file.substr(0, file.size() - extension.size()))
			return std::string{extension};
	}
	return {};
}

bool Opened(std::string const &Name)
{
	return false == Global.model_view.empty() && (lowered(Name) == lowered(Global.model_view) || false == OpenedAs(Name).empty());
}

namespace
{
std::string &ownData()
{
	static std::string root; // NOSONAR: set once at the start (eu07 -model), read by the lookups of the files after it
	return root;
}
std::string &ownTextures()
{
	static std::string textures; // NOSONAR: as ownData()
	return textures;
}
} // namespace

void SetOwnData(std::filesystem::path const &Root)
{
	ownData() = folderText(Root);
	ownTextures() = Root.empty() ? std::string{} : folderText(Root / "textures");
}

std::vector<std::string> OwnPaths(std::string const &Name)
{
	std::vector<std::string> paths;
	if (Global.model_view.empty())
		return paths;
	std::filesystem::path const model{Global.model_view};
	auto const root{folderText(DataRoot(model).value_or(model.parent_path()))};
	for (std::string const &folder : {Global.asCurrentTexturePath, ownTextures()})
	{
		// the folder of the textures is the game's own while anything but the model opened is loaded
		if (folder.starts_with(root) && staysInside(std::string_view{folder}.substr(root.size()), Name))
			paths.push_back(folder + Name);
	}
	return paths;
}

std::pair<std::string, std::string> OwnFile(std::string const &Name, std::vector<std::string> const &Extensions)
{
	return FileExists(OwnPaths(Name), Extensions);
}

std::string InOwnData(std::string const &Name)
{
	if (ownData().empty() || false == staysInside({}, Name))
		return {};
	std::string file{Name};
	std::ranges::replace(file, '\\', '/');
	constexpr std::array<std::string_view, 3> folders{"models", "dynamic", "textures"};
	// where the name leads, its steps up taken
	auto const led{std::filesystem::path{file}.lexically_normal().generic_string()};
	if (auto const slash{led.find('/')}; slash == std::string::npos || std::ranges::find(folders, lowered(led.substr(0, slash))) == folders.end())
		return {};
	file.insert(0, ownData());
	std::error_code error;
	return std::filesystem::is_regular_file(file, error) ? file : std::string{};
}

std::filesystem::path Program()
{
#ifdef _WIN32
	std::vector<wchar_t> path(MAX_PATH);
	while (true)
	{
		auto const length{::GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()))};
		if (length == 0)
			return {};
		if (length < path.size())
			return std::filesystem::path{std::wstring{path.data(), length}};
		path.resize(path.size() * 2);
	}
#else
	std::error_code error;
	auto exe{std::filesystem::read_symlink("/proc/self/exe", error)};
	return error ? std::filesystem::path{} : exe;
#endif
}

std::filesystem::path GameFolder()
{
	auto const program{Program()};
	return program.empty() ? std::filesystem::current_path() : program.parent_path();
}

file_association::association ModelAssociation(std::filesystem::path const &Program)
{
	auto const quoted{std::format(L"\"{}\"", Program.wstring())};
	return {L"MaSzyna.Model", L"MaSzyna model", {L".t3d", L".e3d", L".ng3d"}, std::format(L"{} -model \"%1\"", quoted), std::format(L"{},0", quoted)};
}

int RegisterModels(std::wstring const &Classes, bool const Register)
{
	auto const association{ModelAssociation(Program())};
	// the program which opened the files before stays on their menu as Edytuj, the name Explorer gives that verb in Polish
	if (auto const error{Register ? file_association::Register(Classes, association, L"Edytuj") : file_association::Unregister(Classes, association)};
	    false == error.empty())
	{
		std::cerr << error << '\n';
		return 1;
	}
	std::cout << (Register ? "the models (.t3d, .e3d, .ng3d) open in MaSzyna with a double click\n" : "the models open as they did before\n");
	return 0;
}

bool WriteScenery(std::filesystem::path const &Folder, std::string const &Name)
{
	// no folder of the caches (no LOCALAPPDATA, HOME): nowhere to write it
	if (Folder.empty())
		return false;
	std::error_code error;
	std::filesystem::create_directories(Folder, error);
	std::ofstream file{Folder / Name, std::ios::binary | std::ios::trunc};
	file << "// the scene of eu07 -model: empty, lit at noon\r\n"
	     << "atmo 0.423 0.702 1.0 25000 25000 0.70 0.80 0.9 0 endatmo\r\n"
	     << "time 12:00 5:00 20:00 endtime\r\n"
	     << "FirstInit\r\n";
	return file.good();
}

} // namespace model_view
