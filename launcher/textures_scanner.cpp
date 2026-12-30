#include "stdafx.h"
#include "textures_scanner.h"
#include "utilities/utilities.h"

namespace
{

using ui::coupling_rule;
using ui::skin_meta;
using ui::skin_set;
using ui::texture_rule;
using ui::vehicle_desc;
using ui::vehicle_type;
using ui::vehicles_bank;

// puts what the textures.txt files tell of the vehicles into the bank
class textures_reader {
public:
	explicit textures_reader(vehicles_bank &Bank) : m_bank{Bank} {}

	// the folder of the file read next
	void folder(std::filesystem::path const &Path) { m_path = Path; }
	void parse_entry(const std::string &line);

private:
	void parse_category_entry(const std::string &param);
	void parse_controllable_entry(const std::string &target, const std::string &param);
	void parse_coupling_rule(const std::string &target, const std::string &param);
	void parse_texture_rule(const std::string &target, const std::string &param);
	void parse_texture_info(const std::string &target, const std::string &param, std::shared_ptr<skin_meta> meta);

	std::shared_ptr<skin_meta> parse_meta(const std::string &str) const;
	std::shared_ptr<vehicle_desc> get_vehicle(const std::string &name);

	vehicles_bank &m_bank;
	// of the last category entry, for the vehicles named after it, in the files read later as well
	vehicle_type m_type{vehicle_type::unknown};
	std::filesystem::path m_path;
};

void textures_reader::parse_entry(const std::string &line)
{
	std::string content;
	std::shared_ptr<skin_meta> meta;

	size_t pos = line.find("//");
	if (pos != -1)
		meta = parse_meta(line.substr(pos));
	content = line.substr(0, pos);

	std::istringstream stream(content);

	std::string target;
	std::getline(stream, target, '=');

	std::string param;
	while (std::getline(stream, param, '=')) {
		if (param.back() == ' ')
			param.pop_back();

		if (line[0] == '!')
			parse_category_entry(param);
		else if (line.starts_with("**"))
			parse_texture_rule(target.substr(2), param);
		else if (line[0] == '*')
			parse_coupling_rule(target.substr(1), param);
		else if (line[0] == '@')
			parse_controllable_entry(target.substr(1), param);
		else
			parse_texture_info(target, param, meta);
	}
}

void textures_reader::parse_category_entry(const std::string &param)
{
	using enum ui::vehicle_type;
	static std::unordered_map<char, vehicle_type> type_map = {
	    { 'e', electric_loco },
	    { 's', diesel_loco },
	    { 'p', steam_loco },
	    { 'a', railcar },
	    { 'z', emu },
	    { 'r', utility },
	    { 'd', draisine },
	    { 't', tram },
	    { 'c', truck },
	    { 'b', bus },
	    { 'o', car },
	    { 'h', man },
	    { 'f', animal },
	};

	m_type = unknown;

	std::istringstream stream(param);

	std::string tok;
	std::getline(stream, tok, ',');

	if (tok.size() < 1)
		return;

	if (auto it = type_map.find(tok[0]); it != type_map.end())
		m_type = it->second;
	else if (tok[0] >= 'A' && tok[0] <= 'Z')
		m_type = carriage;

	std::string mini;
	std::getline(stream, mini, ',');

	m_bank.category_icons.try_emplace(m_type, "textures/mini/" + ToLower(mini) + ".bmp");
}

void textures_reader::parse_controllable_entry(const std::string &target, const std::string &param)
{
	get_vehicle(target)->controllable =
	        param.size() >= 1 && param[0] == '1';
}

void textures_reader::parse_texture_info(const std::string &target, const std::string &param, std::shared_ptr<skin_meta> meta)
{
	std::istringstream stream(param);

	std::string model;
	std::string mini;
	std::string miniplus;

	std::getline(stream, model, ',');
	std::getline(stream, mini, ',');
	std::getline(stream, miniplus, ',');

	auto vehicle = get_vehicle(model);

	skin_set set;
	set.vehicle = vehicle;
	set.group = mini;
	set.meta = meta;

	if (!mini.empty())
		m_bank.group_icons.try_emplace(mini, "textures/mini/" + ToLower(mini) + ".bmp");

	set.mini_name = ToLower(miniplus.empty() ? mini : miniplus);
	if (!set.mini_name.empty())
		set.mini = deferred_image("textures/mini/" + set.mini_name + ".bmp");

	set.skin = ToLower(target);
	erase_extension(set.skin);

	m_bank.group_map[set.group].insert(vehicle);
	vehicle->matching_skinsets.push_back(std::make_shared<skin_set>(std::move(set)));
}

std::shared_ptr<ui::skin_meta> textures_reader::parse_meta(const std::string &str) const
{
	std::istringstream stream(str);

	auto meta = std::make_shared<skin_meta>();

	std::string version;
	std::getline(stream, version, ',');
	std::getline(stream, meta->name, ',');
	std::getline(stream, meta->short_id, ',');
	std::getline(stream, meta->location, ',');
	std::getline(stream, meta->rev_date, ',');
	std::getline(stream, meta->rev_company, ',');
	std::getline(stream, meta->texture_author, ',');
	std::getline(stream, meta->photo_author, ',');

	meta->name = data_text_to_utf8(meta->name);
	meta->short_id = data_text_to_utf8(meta->short_id);
	meta->location = data_text_to_utf8(meta->location);
	meta->rev_date = data_text_to_utf8(meta->rev_date);
	meta->rev_company = data_text_to_utf8(meta->rev_company);
	meta->texture_author = data_text_to_utf8(meta->texture_author);
	meta->photo_author = data_text_to_utf8(meta->photo_author);

	meta->search_lowered +=
	        ToLower("n:" + meta->name + ":i:" + meta->short_id + ":d:" + meta->location +
	                ":r:" + meta->rev_date + ":c:" + meta->rev_company + ":t:" + meta->texture_author + ":p:" + meta->photo_author);

	std::ranges::replace(meta->location, '_', ' ');
	std::ranges::replace(meta->rev_company, '_', ' ');
	std::ranges::replace(meta->texture_author, '_', ' ');
	std::ranges::replace(meta->photo_author, '_', ' ');

	if (!meta->rev_date.empty() && meta->rev_date != "?") {
		std::istringstream datestream(meta->rev_date);
		std::string day;
		std::string month;

		std::getline(datestream, day, '.');
		std::getline(datestream, month, '.');

		datestream >> meta->rev_year;
	}

	return meta;
}

void textures_reader::parse_coupling_rule(const std::string &target, const std::string &param)
{
	auto target_vehicle = get_vehicle(target);

	if (param == "?")
		return;

	std::istringstream stream(param);

	int coupling_flag;
	stream >> coupling_flag;
	stream.ignore(1000, ',');

	std::string connected;
	std::getline(stream, connected, ',');

	std::string param1;
	std::string param2;
	std::getline(stream, param1, ',');
	std::getline(stream, param2, ',');

	coupling_rule rule;
	rule.coupled_vehicle = target_vehicle;
	rule.coupling_flag = coupling_flag;

	get_vehicle(connected)->coupling_rules.push_back(rule);
}

void textures_reader::parse_texture_rule(const std::string &target, const std::string &param)
{
	auto target_vehicle = get_vehicle(target);

	std::istringstream stream(param);

	std::string prev;
	std::getline(stream, prev, ',');

	std::string replace_rule;
	while (std::getline(stream, replace_rule, ',')) {
		if (replace_rule == "-")
			break;

		std::istringstream rule_stream(replace_rule);

		std::string src;
		std::string dst;
		std::getline(rule_stream, src, '-');
		std::getline(rule_stream, dst, '-');

		texture_rule rule;
		rule.previous_vehicle = get_vehicle(prev);
		rule.replace_rules.emplace_back(src, dst);

		target_vehicle->texture_rules.push_back(rule);
	}
}

std::shared_ptr<ui::vehicle_desc> textures_reader::get_vehicle(const std::string &name)
{
	auto path = m_path / ToLower(name);
	path = std::filesystem::path(path.generic_string());

	auto it = m_bank.vehicles.find(path);
	if (it != m_bank.vehicles.end()) {
		return it->second;
	}
	else {
		auto desc = std::make_shared<vehicle_desc>();
		desc->type = m_type;
		desc->path = path;
		m_bank.vehicles.try_emplace(path, desc);
		return desc;
	}
}

} // namespace

void ui::vehicles_bank::scan_textures()
{
	textures_reader reader{*this};
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator f{"dynamic", std::filesystem::directory_options::skip_permission_denied, error}, end; f != end; f.increment(error)) {
		if (f->path().filename() != "textures.txt")
			continue;

		auto const folder{std::filesystem::relative(f->path().parent_path(), "dynamic/", error)};
		try {
			// the vehicles are kept by narrow names. on Windows a folder named with a character the code page lacks
			// can't be given one and would throw at the first vehicle; the game couldn't load it by that name anyway
			[[maybe_unused]] auto const name{folder.generic_string()};
		}
		catch (std::system_error const &) {
			continue;
		}
		reader.folder(folder);

		std::fstream stream(f->path(), std::ios_base::binary | std::ios_base::in);

		std::string line;
		while (std::getline(stream, line))
		{
			if (line.size() < 3)
				continue;

			if (line.back() == '\r')
				line.pop_back();

			reader.parse_entry(line);
		}
	}
}
