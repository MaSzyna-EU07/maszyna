#include "stdafx.h"
#include "fiz.h"

#include <algorithm>
#include <array>
#include <format>

#include "utilities/parser.h"

namespace test::fiz {

namespace {

// the lists of LoadFIZ_Parse(), as bits of the set of the ones reading a row
constexpr std::uint64_t brake_table{1ull << 0}; // startBPT
constexpr std::uint64_t motor_table{1ull << 1}; // startMPT
constexpr std::uint64_t motor_table0{1ull << 2}; // startMPT0
constexpr std::uint64_t resistors{1ull << 3}; // startRLIST
constexpr std::uint64_t universal{1ull << 4}; // startUCLIST
constexpr std::uint64_t diesel{1ull << 5}; // startDLIST
constexpr std::uint64_t diesel_momentum{1ull << 6}; // startDIZELMOMENTUMLIST
constexpr std::uint64_t diesel_v2n{1ull << 7}; // startDIZELV2NMAXLIST
constexpr std::uint64_t hydro{1ull << 8}; // startHYDROTCLIST
constexpr std::uint64_t diesel_pmax{1ull << 9}; // startPMAXLIST
constexpr std::uint64_t field{1ull << 10}; // startFFLIST
constexpr std::uint64_t field_brake{1ull << 11}; // startFFEDLIST
constexpr std::uint64_t generator{1ull << 12}; // startWWLIST
constexpr std::uint64_t generator_ui{1ull << 13}; // startDEGENUI
constexpr std::uint64_t wipers{1ull << 14}; // startWiperList
constexpr std::uint64_t dimmer{1ull << 15}; // startDimmerList
constexpr std::uint64_t lights{1ull << 16}; // startLIGHTSLIST
constexpr std::uint64_t compressors{1ull << 17}; // startCOMPRESSORLIST
constexpr std::uint64_t generator_emergency{1ull << 18}; // startWWLISTEMERGENCY
constexpr std::uint64_t generator_ui_emergency{1ull << 19}; // startDEGENUIEMERGENCY
constexpr std::uint64_t diesel_full_load{1ull << 20}; // startDIESELFULLLOAD
constexpr std::uint64_t field_rheostat{1ull << 21}; // startFIELDRHEOSTAT
constexpr std::uint64_t load_schedule{1ull << 22}; // startLOADSCHEDULE
constexpr std::uint64_t alternator_limit{1ull << 23}; // startALTERNATORLIMIT
// the lists of the SM41's main circuit (startCIRCUITLIST) and the tables of its governor (governorTable), one read at a time
constexpr std::uint64_t exciter_magnetisation{1ull << 24};
constexpr std::uint64_t tacho_generator{1ull << 25};
constexpr std::uint64_t excitation_steps{1ull << 26};
constexpr std::uint64_t generator_magnetisation{1ull << 27};
constexpr std::uint64_t generator_iron_loss{1ull << 28};
constexpr std::uint64_t diesel_part_load{1ull << 29};
constexpr std::uint64_t diesel_fill_steps{1ull << 30};
constexpr std::uint64_t generator_ui_shunt{1ull << 31}; // startDEGENUISHUNT
constexpr std::uint64_t drive_curve{1ull << 32}; // driveCurve

// the issection() calls of LoadFIZ_Parse()
std::array const sections{
    section{"Param", '.'},
    section{"Load", ':'},
    section{"Dimensions", ':'},
    section{"Wheels", ':'},
    section{"Polach", ':'},
    section{"DEMotor", ':'},
    section{"MainGenerator", ':'},
    section{"Alternator", ':'},
    section{"TractionMotor", ':'},
    section{"MotorGroups", ':'},
    section{"FieldRegulator", ':'},
    section{"FieldWeakening", ':'},
    section{"EmergencyContactor", ':'},
    section{"Exciter", ':'},
    section{"PileRegulator", ':'},
    section{"FieldShunting", ':'},
    section{"Brake", ':'},
    section{"Doors", ':'},
    section{"BuffCoupl", '.'},
    section{"BuffCoupl1", '.'},
    section{"BuffCoupl2", '.'},
    section{"TurboPos", ':'},
    section{"Cntrl", '.', brake_table, ""},
    section{"Headlights", ':'},
    section{"Blending", ':'},
    section{"DCEMUED", ':'},
    section{"EimEDLevel", ':'},
    section{"SupplySystem1", ':'},
    section{"SupplySystem2", ':'},
    section{"SupplySystem3", ':'},
    section{"SupplySystem4", ':'},
    section{"SpringBrake", ':'},
    section{"Light", ':'},
    section{"Security", ':'},
    section{"Clima", ':'},
    section{"Power", ':'},
    section{"SpeedControl", ':'},
    section{"Engine", ':'},
    section{"Switches", ':'},
    section{"MotorParamTable", ':', motor_table, "END-MPT"},
    section{"MotorParamTable0", ':', motor_table0, "END-MPT"},
    section{"Circuit", ':'},
    section{"AI", ':'},
    section{"RList", ':', resistors, "END-RL"},
    section{"UCList", ':', universal, "END-UCL"},
    section{"DList", ':', diesel, "END-DL"},
    section{"DMList", ':', diesel_momentum, "END-DML"},
    section{"HTCList", ':', hydro, "END-HTCL"},
    section{"PmaxList", ':', diesel_pmax, "END-PML"},
    section{"PvsU", ':', drive_curve, "END-PVU"},
    section{"EDFList", ':', drive_curve, "END-EDF"},
    section{"V2NList", ':', diesel_v2n, "END-V2NL"},
    section{"ffList", ':', field, "endff"},
    section{"ffBrakeList", ':', field_brake, "endff"},
    section{"WWList", ':', generator, "END-WWL"},
    section{"WWListEmergency", ':', generator_emergency, "END-WWLE"},
    section{"DEGenUI", ':', generator_ui, "END-DGU"},
    section{"DEGenUIEmergency", ':', generator_ui_emergency, "END-DGUE"},
    section{"DEGenUIShunt", ':', generator_ui_shunt, "END-DGUS"},
    section{"DieselFullLoad", ':', diesel_full_load, "END-DFL"},
    section{"FieldRheostat", ':', field_rheostat, "END-FRH"},
    section{"LoadSchedule", ':', load_schedule, "END-LSCH"},
    section{"AlternatorLimit", ':', alternator_limit, "END-ALT"},
    section{"ExciterMagnetisation", ':', exciter_magnetisation, "END-EXM"},
    section{"TachoGenerator", ':', tacho_generator, "END-TG"},
    section{"ExcitationSteps", ':', excitation_steps, "END-EXS"},
    section{"GeneratorMagnetisation", ':', generator_magnetisation, "END-GM"},
    section{"GeneratorIronLoss", ':', generator_iron_loss, "END-GIL"},
    section{"DieselPartLoad", ':', diesel_part_load, "END-DPL"},
    section{"DieselFillSteps", ':', diesel_fill_steps, "END-DFS"},
    section{"WiperList", ':', wipers, "endwl"},
    section{"DimmerList", ':', dimmer, "endDimmerList"},
    section{"LightsList", ':', lights, "endL"},
    section{"CompressorList", ':', compressors, "endCL"},
};

// the lines closing lists, checked by the loader before the sections in this order, each closing the brake table too
struct closing {
	std::string_view line;
	std::uint64_t lists;
};
std::array const closings{
    closing{"END-MPT", motor_table | motor_table0},
    closing{"END-RL", resistors},
    closing{"END-UCL", universal},
    closing{"END-DL", diesel},
    closing{"END-DML", diesel_momentum},
    closing{"END-V2NL", diesel_v2n},
    closing{"END-HTCL", hydro},
    closing{"END-PML", diesel_pmax},
    closing{"END-EDF", drive_curve},
    closing{"END-PVU", drive_curve},
    closing{"endff", field | field_brake},
    closing{"endwl", wipers},
    closing{"endDimmerList", dimmer},
    closing{"END-WWLE", generator_emergency}, // before END-WWL, which it begins with
    closing{"END-WWL", generator},
    closing{"END-DGUE", generator_ui_emergency}, // before END-DGU, which it begins with
    closing{"END-DGUS", generator_ui_shunt}, // and this one too
    closing{"END-DGU", generator_ui},
    closing{"END-DFL", diesel_full_load},
    closing{"END-FRH", field_rheostat},
    closing{"END-LSCH", load_schedule},
    closing{"END-ALT", alternator_limit},
    closing{"END-EXM", exciter_magnetisation},
    closing{"END-TG", tacho_generator},
    closing{"END-EXS", excitation_steps},
    closing{"END-GM", generator_magnetisation},
    closing{"END-GIL", generator_iron_loss},
    closing{"END-DPL", diesel_part_load},
    closing{"END-DFS", diesel_fill_steps},
    closing{"endL", lights},
    closing{"endCL", compressors},
};

} // namespace

std::string value(std::string const &Key, std::string const &Line) {
	std::string const input{" " + Line};
	auto const lookup{input.find(" " + Key + "=")};
	if (lookup == std::string::npos) {
		return {};
	}
	auto const start{input.find_first_not_of(' ', lookup + Key.size() + 2)};
	if (start == std::string::npos) {
		return {};
	}
	auto const end{input.find(' ', start)};
	return input.substr(start, end == std::string::npos ? std::string::npos : end - start);
}

std::vector<std::string> words(std::string_view const Line) {
	std::vector<std::string> result;
	std::size_t start{0};
	while ((start = Line.find_first_not_of(" \t;", start)) != std::string_view::npos) {
		auto const end{Line.find_first_of(" \t;", start)};
		result.emplace_back(Line.substr(start, end == std::string_view::npos ? std::string_view::npos : end - start));
		start = end;
	}
	return result;
}

section const *named(std::string_view Name) {
	auto const lookup{std::ranges::find(sections, Name, &section::name)};
	return lookup == sections.end() ? nullptr : std::to_address(lookup);
}

section const *opened_by(std::string_view Line) {
	auto const lookup{std::ranges::find_if(sections, [&](section const &Section) { return Line.starts_with(Section.name) && Line.size() > Section.name.size() && Line[Section.name.size()] == Section.separator; })};
	return lookup == sections.end() ? nullptr : std::to_address(lookup);
}

std::vector<std::string> lines(cParser &Parser) {
	std::vector<std::string> result;
	while (Parser.ok()) {
		auto line{Parser.getToken<std::string>(false, "\n\r")};
		if (line.starts_with("//") || line.find('#') != std::string::npos) {
			continue;
		}
		line.erase(0, line.find_first_not_of(' '));
		if (false == line.empty() && line.back() == '\r') {
			line.pop_back();
		}
		result.push_back(line);
	}
	return result;
}

std::vector<std::string> keys(std::string const &Line) {
	std::vector<std::string> result;
	std::string const input{" " + Line};
	for (auto equals{input.find('=')}; equals != std::string::npos; equals = input.find('=', equals + 1)) {
		auto const start{input.rfind(' ', equals) + 1};
		auto key{input.substr(start, equals - start)};
		// a=b=c gives a, not a=b
		if (false == key.empty() && key.find('=') == std::string::npos && std::ranges::find(result, key) == result.end()) {
			result.push_back(std::move(key));
		}
	}
	return result;
}

// the values the section gives, as the loader asks for them by their keys
std::string section_values(section const &Section, std::string const &Line) {
	auto keys{fiz::keys(Line)};
	std::ranges::sort(keys);
	std::string values{Section.name};
	for (auto const &key : keys) {
		if (auto const value{fiz::value(key, Line)}; false == value.empty()) {
			values += " " + key + "=" + value;
		}
	}
	return values;
}

// the lists reading a row: the first one open, in the order of the loader's checks, which carries on past the dimmer list
std::uint64_t row_readers(std::uint64_t const Active) {
	std::uint64_t readers{0};
	for (std::uint64_t list = brake_table; list <= compressors; list <<= 1) {
		if ((Active & list) == 0) {
			continue;
		}
		readers |= list;
		if (list != dimmer) {
			break;
		}
	}
	return readers;
}

std::vector<std::string> reading(std::vector<std::string> const &Lines) {
	std::vector<std::string> result;
	std::uint64_t active{0};
	for (auto const &line : Lines) {
		if (line.empty()) {
			active &= ~brake_table;
			continue;
		}
		if (auto const close{std::ranges::find_if(closings, [&](closing const &Closing) { return line.starts_with(Closing.line); })}; close != closings.end()) {
			active &= ~(close->lists | brake_table);
			continue;
		}
		if (auto const opened{opened_by(line)}; opened != nullptr) {
			active = (active & ~brake_table) | opened->list;
			result.push_back(section_values(*opened, line));
			continue;
		}
		if (auto const readers{row_readers(active)}; readers != 0) {
			std::string row{std::format("row of {:x}:", readers)};
			for (auto const &word : words(line)) {
				row += " " + word;
			}
			result.push_back(std::move(row));
		}
	}
	return result;
}

} // namespace test::fiz
