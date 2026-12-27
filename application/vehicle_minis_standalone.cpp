#include "stdafx.h"

#include "application/offscreen_standalone.h"
#include "launcher/textures_scanner.h"
#include "model/MdlMngr.h"
#include "physics/vehicle.h"
#include "rendering/common/vehiclemini.h"
#include "rendering/renderer.h"
#include "scene/scenenode.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"

#include <format>
#include <fstream>
#include <set>

// standalone generation of the miniatures of the vehicles, which the launcher, the editor and the starter show:
// -generate-vehicle-minis [-consist <file>] [-folder <folder>] [-force] [-height <pixels>] [-output <folder>] [-no-shadows] [-software]
// without -consist: every vehicle the textures.txt files of the dynamic folder give a miniature to, or the ones under -folder (such as
// pkp/303e_v1). -consist: the vehicles of the file, "node ... dynamic <folder> <skin> <model> ..." entries as in a scenery, the ones
// textures.txt doesn't know yet too. an image which is there already is left alone unless -force is given.
// each image is a 32-bit .bmp with a transparent background, saved in textures/mini or in the -output folder

namespace
{

struct mini_settings
{
	std::string consist; // file with the vehicles to draw. all of them if empty
	std::string folder; // draws only the vehicles under it
	std::string output{"textures/mini"};
	int height{120};
	bool force{false};
	bool shadows{true};
	bool software{false};
};

// a miniature to make
struct mini_job
{
	std::string folder; // of the vehicle, under dynamic
	std::string model; // the .fiz and the .mmd
	std::string skin;
	std::string name; // of the image, without the extension
};

bool parse_arguments(int const Argc, char *Argv[], mini_settings &Settings)
{
	std::map<std::string_view, bool *, std::less<>> const switches{{"-force", &Settings.force}, {"-software", &Settings.software}};
	std::map<std::string_view, std::string *, std::less<>> const texts{{"-consist", &Settings.consist}, {"-folder", &Settings.folder}, {"-output", &Settings.output}};
	int i{2};
	while (i < Argc)
	{
		std::string_view const token{Argv[i++]};
		if (auto const flag{switches.find(token)}; flag != switches.end())
		{
			*flag->second = true;
			continue;
		}
		if (token == "-no-shadows")
		{
			Settings.shadows = false;
			continue;
		}
		if (i >= Argc)
		{
			offscreen::Report(std::format("unknown option {}, or one without its value", token), true);
			return false;
		}
		char const *value{Argv[i++]};
		if (auto const text{texts.find(token)}; text != texts.end())
		{
			*text->second = value;
		}
		else if (token != "-height")
		{
			offscreen::Report(std::format("unknown option {}", token), true);
			return false;
		}
		else if (false == offscreen::ParseNumber(value, Settings.height) || Settings.height < 16 || Settings.height > 1024)
		{
			offscreen::Report("-height needs a number of pixels, 16 to 1024", true);
			return false;
		}
	}
	return true;
}

// path of a folder or a vehicle the way the bank has it: lower case, with slashes, none at the ends
std::string bank_path(std::string Path)
{
	replace_slashes(Path);
	erase_leading_slashes(Path);
	while (false == Path.empty() && Path.back() == '/')
		Path.pop_back();
	return ToLower(Path);
}

mini_job make_job(ui::vehicle_desc const &Vehicle, ui::skin_set const &Skin)
{
	return {Vehicle.path.parent_path().generic_string(), Vehicle.path.filename().generic_string(), Skin.skin, Skin.mini_name};
}

// every miniature textures.txt files name, once: skins sharing one get the first of them
std::vector<mini_job> bank_jobs(ui::vehicles_bank const &Bank, std::string const &Folder)
{
	auto const wanted{bank_path(Folder)};
	std::vector<mini_job> jobs;
	std::set<std::string, std::less<>> names;
	for (auto const &[path, vehicle] : Bank.vehicles)
	{
		if (auto const folder{ToLower(path.parent_path().generic_string())}; false == wanted.empty() && folder != wanted && false == folder.starts_with(wanted + "/"))
			continue;
		for (auto const &skin : vehicle->matching_skinsets)
		{
			if (false == skin->mini_name.empty() && names.insert(skin->mini_name).second)
				jobs.push_back(make_job(*vehicle, *skin));
		}
	}
	return jobs;
}

// the miniature of a vehicle of a consist: named by textures.txt or, for a skin it doesn't know yet, as the file of the skin, by
// which the starter looks for it then
mini_job consist_job(ui::vehicles_bank const &Bank, std::string const &Folder, std::string const &Skin, std::string const &Model)
{
	mini_job job{Folder, Model, Skin, {}};
	auto skinname{bank_path(Skin)};
	erase_extension(skinname);
	auto const folder{bank_path(Folder)};
	auto const model{ToLower(Model)};
	for (auto const &[path, vehicle] : Bank.vehicles)
	{
		if (ToLower(path.parent_path().generic_string()) != folder || path.filename().generic_string() != model)
			continue;
		if (auto const known{std::ranges::find_if(vehicle->matching_skinsets, [&skinname](auto const &Set) { return Set->skin == skinname; })}; known != vehicle->matching_skinsets.end())
			job.name = (*known)->mini_name;
	}
	if (job.name.empty())
		job.name = skinname.substr(skinname.rfind('/') + 1);
	return job;
}

std::vector<mini_job> consist_jobs(ui::vehicles_bank const &Bank, std::string const &File)
{
	std::vector<mini_job> jobs;
	std::ifstream input(File, std::ios_base::in | std::ios_base::binary);
	std::string const text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	cParser parser(text, cParser::buffer_TEXT);
	std::set<std::string, std::less<>> names;
	std::string token;
	while (false == (token = parser.getToken<std::string>()).empty()) // NOSONAR: the usual loop over the tokens
	{
		if (token != "node")
			continue;
		parser.getTokens(3, false); // the ranges and the name
		if (parser.getToken<std::string>() != "dynamic")
			continue;
		auto const folder{parser.getToken<std::string>(false)};
		auto const skin{parser.getToken<std::string>(false)};
		auto const model{parser.getToken<std::string>(false)};
		if (auto job{consist_job(Bank, folder, skin, model)}; names.insert(job.name).second)
			jobs.push_back(std::move(job));
	}
	return jobs;
}

// a straight, level track with nothing on it, for the vehicles to stand on
TTrack *make_track()
{
	scene::node_data nodedata;
	nodedata.name = "minis";
	nodedata.type = "track";
	auto *track{new TTrack(nodedata)}; // NOSONAR: kept until the exit, as the tracks of a scenery
	cParser parser("normal 400.0 1.435 0.25 0.0 20 0 flat unvis 0.0 0.0 200.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 -200.0 0.0 0.0 endtrack", cParser::buffer_TEXT);
	track->Load(&parser, glm::dvec3{0.0});
	return track;
}

// lets go of the textures of the skin: with thousands of vehicles drawn they wouldn't fit in the memory
void release_skin(TDynamicObject const &Vehicle)
{
	for (auto const material : Vehicle.Material()->replacable_skins)
		GfxRenderer->Release_Material(material);
}

// the rail vehicles have a common scale; the men, the animals, the draisines and what's carried by hand would be too small in it
bool to_scale(TDynamicObject const &Vehicle)
{
	return (Vehicle.physics->CategoryFlag & 1) != 0 && Vehicle.Dimensions().L >= 5.0;
}

bool save_mini(std::string const &Path, std::vector<std::uint8_t> const &Image, glm::ivec2 const Size)
{
	auto const file{vehicle_mini::EncodeBmp(Image, Size)};
	std::ofstream output(Path, std::ios_base::out | std::ios_base::binary | std::ios_base::trunc);
	output.write(reinterpret_cast<char const *>(file.data()), static_cast<std::streamsize>(file.size()));
	output.close();
	return false == output.fail();
}

// draws a single miniature. returns: true on success
bool generate_mini(mini_job const &Job, mini_settings const &Settings, TTrack *Track, std::string &Outcome)
{
	// the name comes from the data: no path leading out of the folder of the images
	if (Job.name.find_first_of(R"(/\:*?"<>|)") != std::string::npos)
	{
		Outcome = "\"" + Job.name + "\" can't be the name of a file";
		return false;
	}
	auto vehicle{std::make_unique<TDynamicObject>()};
	auto const length{vehicle->Init(Job.skin, Job.folder, Job.skin, Job.model, Track, 200.0, "nobody", 0.0, "", 0.f, "", false, "")};
	auto drawn{false};
	std::vector<std::uint8_t> image;
	glm::ivec2 size{0};
	if (length > 0.0)
	{
		drawn = GfxRenderer->Render_Mini(vehicle.get(), Settings.height, to_scale(*vehicle), size, image);
		release_skin(*vehicle);
	}
	if (vehicle->MyTrack != nullptr)
		vehicle->MyTrack->RemoveDynamicObject(vehicle.get());
	if (false == drawn)
	{
		Outcome = length > 0.0 ? "nothing to draw" : "failed to load the vehicle";
		return false;
	}
	Outcome = Settings.output + "/" + Job.name + ".bmp";
	if (false == save_mini(Outcome, image, size))
	{
		Outcome = "failed to save " + Outcome;
		return false;
	}
	return true;
}

// draws the miniatures one by one. returns: how many failed
std::size_t generate_minis(std::vector<mini_job> const &Jobs, mini_settings const &Settings)
{
	auto *track{make_track()};
	std::size_t failures{0};
	for (std::size_t idx = 0; idx < Jobs.size(); ++idx)
	{
		auto const &job{Jobs[idx]};
		std::string outcome;
		auto success{false};
		try
		{
			success = generate_mini(job, Settings, track, outcome);
		}
		catch (std::exception const &Error)
		{
			// a broken vehicle shouldn't stop the others
			outcome = Error.what();
		}
		// the models of the whole pack don't fit in the memory either. the next vehicle often has the same one, in another skin
		if (idx + 1 < Jobs.size() && (Jobs[idx + 1].model != job.model || Jobs[idx + 1].folder != job.folder))
			TModelsManager::release();
		if (false == success)
			++failures;
		offscreen::Report(std::format("[{}/{}] {}/{} {}{}{}", idx + 1, Jobs.size(), job.folder, job.model, job.skin, success ? " -> " : ": ", outcome), false == success);
	}
	return failures;
}

int run(int const Argc, char *Argv[])
{
	mini_settings settings;
	if (false == parse_arguments(Argc, Argv, settings))
	{
		offscreen::Report("usage: " + std::string(Argv[0]) + " -generate-vehicle-minis [-consist <file>] [-folder <folder>] [-force] [-height <pixels>] [-output <folder>] [-no-shadows] [-software]", true);
		return 1;
	}
	if (false == settings.consist.empty() && false == std::filesystem::exists(settings.consist))
	{
		offscreen::Report("no file " + settings.consist, true);
		return 1;
	}
	ui::vehicles_bank bank;
	bank.scan_textures();
	auto jobs{settings.consist.empty() ? bank_jobs(bank, settings.folder) : consist_jobs(bank, settings.consist)};
	auto const found{jobs.size()};
	if (false == settings.force)
		std::erase_if(jobs, [&settings](mini_job const &Job) { return FileExists(settings.output + "/" + Job.name + ".bmp"); });
	auto const kept{found - jobs.size()};
	offscreen::Report(std::format("{} miniatures to make, {} there already{}", jobs.size(), kept, kept > 0 ? " (-force makes them anew)" : ""));
	if (found == 0)
	{
		offscreen::Report("no vehicles to draw", true);
		return 1;
	}
	if (jobs.empty())
		return 0;

	std::error_code error;
	std::filesystem::create_directories(settings.output, error);
	// nothing is heard, the vehicle doesn't stand in the light of a scenery, and it's looked at from the outside
	Global.bSoundEnabled = false;
	Global.gfx_ambient_sh = false;
	FreeFlyModeFlag = true;
	if (false == offscreen::StartRenderer(settings.software, settings.shadows))
		return 1;
	auto const failures{generate_minis(jobs, settings)};
	offscreen::Report(std::format("{} miniatures saved in {}{}", jobs.size() - failures, settings.output, failures > 0 ? std::format(", {} failed", failures) : std::string{}));
	return failures > 0 ? 1 : 0;
}

} // namespace

int generate_vehicle_minis(int Argc, char *Argv[])
{
	offscreen::Prepare();
	std::jthread logservice(LogService);
	auto const result{run(Argc, Argv)};
	// the log service writes out what's left before it stops
	Global.applicationQuitOrder = true;
	StopLogService();
	logservice.join();
	return result;
}
