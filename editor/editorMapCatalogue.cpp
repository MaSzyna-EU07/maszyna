/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorMapCatalogue.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

// the msgids are marked for the translations (STRN) and looked up where they're shown
#ifndef STRN
#define STRN(x) x
#endif

namespace map_catalogue
{

namespace
{

constexpr char const *bdot{"https://mapy.geoportal.gov.pl/wss/service/pub/guest/kompozycja_BDOT10k_WMS/MapServer/WMSServer"};
constexpr char const *parcels{"https://integracja.gugik.gov.pl/cgi-bin/KrajowaIntegracjaEwidencjiGruntow"};
constexpr char const *utilities{"https://integracja.gugik.gov.pl/cgi-bin/KrajowaIntegracjaUzbrojeniaTerenu"};
constexpr char const *addresses{"https://mapy.geoportal.gov.pl/wss/ext/KrajowaIntegracjaNumeracjiAdresowej"};
constexpr char const *plans{"https://mapy.geoportal.gov.pl/wss/ext/KrajowaIntegracjaMiejscowychPlanowZagospodarowaniaPrzestrzennego"};
constexpr char const *forests{"https://mapserver.bdl.lasy.gov.pl/ArcGIS/services/WMS_BDL/MapServer/WMSServer"};
constexpr char const *relief{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/NMT/GRID1/WMS/ShadedRelief"};
constexpr char const *heights{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/NMT/GRID1/WMS/Hypsometry"};
constexpr char const *topographic{"https://mapy.geoportal.gov.pl/wss/service/img/guest/TOPO/MapServer/WMSServer"};
constexpr char const *street{"https://mapy.geoportal.gov.pl/wss/ext/OSM/BaseMap/service"};

constexpr std::array services{
    Service{STRN("Topographic objects (BDOT10k)"), bdot},
    Service{STRN("Parcels and buildings (EGiB)"), parcels},
    Service{STRN("Underground and overhead networks (GESUT)"), utilities},
    Service{STRN("Addresses and streets"), addresses},
    Service{STRN("Local development plans"), plans},
    Service{STRN("Forest data bank (BDL)"), forests},
    Service{STRN("Shaded relief"), relief},
    Service{STRN("Heights in colours"), heights},
    Service{STRN("Topographic map, scanned"), topographic},
    Service{STRN("OpenStreetMap"), street},
};

constexpr char const *grounds{STRN("Whole maps")};
constexpr char const *land{STRN("Land and water")};
constexpr char const *railway{STRN("Railway")};
constexpr char const *roads{STRN("Roads")};
constexpr char const *built{STRN("Buildings and parcels")};
constexpr char const *networks{STRN("Networks")};

constexpr std::array sets{
    Set{grounds, STRN("Shaded relief"), STRN("The shape of the ground from the laser scan: embankments, cuttings, ditches, old formations of tracks taken up"), relief, "Raster"},
    Set{grounds, STRN("Heights in colours"), STRN("The ground coloured by its height"), heights, "Raster"},
    Set{grounds, STRN("Topographic map, scanned"), STRN("The paper maps: sidings and buildings which are gone now"), topographic, "Raster"},
    Set{grounds, STRN("OpenStreetMap"), STRN("The map of OpenStreetMap, as the minimap has it"), street, "osm"},
    Set{land, STRN("Fields, meadows and wasteland"), STRN("What covers the ground outside the forests and the buildings"), bdot, "RTr,TPrz,SOd2,SOd1,GNu2,GNu1,TKa2,TKa1,TPi2,TPi1,Mo"},
    Set{land, STRN("Forests, bushes and orchards"), STRN("The outlines of the forests, the bushes and the orchards"), bdot, "RZab,UTrw,TLes,RKr"},
    Set{land, STRN("Forest divisions"), STRN("The divisions of the state forests and their parts, from the forest data bank"), forests, "1,3"},
    Set{land, STRN("Water and ditches"), STRN("Rivers, streams, ditches, ponds and lakes"), bdot, "WPow,Szu,LBrzN,LBrz,kanOkr,rzOk,row,kan,rz"},
    Set{land, STRN("Embankments and cuttings"), STRN("The earthworks: embankments, dikes, cuttings"), bdot, "wyk,wa6,wa5,wa4,wa3,wa2,wa1"},
    Set{railway, STRN("Tracks"), STRN("The tracks of the lines and of the stations, the narrow gauge ones, the closed ones, the trams"), bdot, "LTra,LKNc,LKBu,LKWs,TSt,LKNelJ,LKNelD,LKNelW,LKZelJ,LKZelD,LKZelW"},
    Set{railway, STRN("Platforms and ramps"), STRN("The platforms and the loading ramps of the stations"), bdot, "PerA,PerL"},
    Set{railway, STRN("Bridges, tunnels and culverts"), STRN("Of the tracks and of the roads"), bdot, "Prze,TunK,TunD,Klad,MosK,MosD"},
    Set{roads, STRN("Squares and car parks"), STRN("The paved areas beside the roads"), bdot, "Pl3,Pl2,Pl1"},
    Set{roads, STRN("Roads"), STRN("The roads, from the tracks between the fields to the motorways"), bdot, "DrDGr,DrLGr,JDrLNUt,JDLNTw,JDrZTw,JDrG,DrEk,JDrEk,AuBud,JAu"},
    Set{roads, STRN("Paths and stairs"), STRN("Paths, alleys and stairs"), bdot, "Scz,Al,Sch2,Sch1"},
    Set{roads, STRN("Road numbers and street names"), STRN("The numbers of the roads and the names of the streets"), bdot, "NrDr,NazUl"},
    Set{built, STRN("Buildings by what they are"), STRN("The buildings coloured by their use: houses, blocks of flats, factories, churches, barns"), bdot, "Szkl,Kap,SwNch,SwCh,BudZr,BudGo,BudPWy,BudP2,BudP1,BudUWy,BudU,BudMWy,BudMJ,BudMW"},
    Set{built, STRN("Buildings of the land register"), STRN("The outlines of the buildings, the most exact ones"), parcels, "budynki"},
    Set{built, STRN("Parcels"), STRN("The parcels with their numbers: the land of the railway is seen by them"), parcels, "dzialki,numery_dzialek"},
    Set{built, STRN("Addresses"), STRN("The numbers of the houses and the streets"), addresses, "A08_Ulice,A07_Punkty_adresowe"},
    Set{built, STRN("Development plans"), STRN("What the plan of the commune has there"), plans, "raster,wektor-str,wektor-pow,wektor-lin"},
    Set{networks, STRN("Overhead power and telephone lines"), STRN("The power lines of the medium voltage and up, and the telephone lines"), bdot, "LTel,LEle"},
    Set{networks, STRN("Masts, chimneys and tanks"), STRN("The tall structures, the tanks and the pipelines"), bdot, "PRur,ZbTA,ZbTP,WyBT"},
    Set{networks, STRN("Power network"), STRN("The cables and the lines of every voltage, the low one too"), utilities, "przewod_elektroenergetyczny"},
    Set{networks, STRN("Devices of the networks"), STRN("Poles, lamps, manholes, cabinets"), utilities, "przewod_urzadzenia"},
    Set{networks, STRN("Water, sewers, gas, heat and telecom"), STRN("The rest of the networks"), utilities, "przewod_telekomunikacyjny,przewod_cieplowniczy,przewod_gazowy,przewod_kanalizacyjny,przewod_wodociagowy"},
};

std::vector<std::string_view> namesOf(std::string_view Of)
{
	std::vector<std::string_view> names;
	while (false == Of.empty())
	{
		auto const comma{Of.find(',')};
		if (auto const name{Of.substr(0, comma)}; false == name.empty())
			names.push_back(name);
		Of = comma == std::string_view::npos ? std::string_view{} : Of.substr(comma + 1);
	}
	return names;
}

std::string joined(std::vector<std::string_view> const &Names)
{
	std::string text;
	for (auto const name : Names)
	{
		if (false == text.empty())
			text += ',';
		text += name;
	}
	return text;
}

// the place of a layer among all those of the sets, past them all for one of none
std::size_t rankOf(std::string_view const Name)
{
	std::size_t rank{0};
	for (auto const &set : sets)
		for (auto const name : namesOf(set.layers))
		{
			if (name == Name)
				return rank;
			++rank;
		}
	return rank;
}

} // namespace

std::span<Service const> Services()
{
	return services;
}

std::span<Set const> Sets()
{
	return sets;
}

bool Has(std::string_view const Of, std::string_view const Asked)
{
	auto const names{namesOf(Of)};
	return std::ranges::all_of(namesOf(Asked), [&names](std::string_view const Name) { return std::ranges::find(names, Name) != names.end(); });
}

std::string With(std::string_view const Of, std::string_view const Added)
{
	auto names{namesOf(Of)};
	for (auto const name : namesOf(Added))
		if (std::ranges::find(names, name) == names.end())
			names.push_back(name);
	std::ranges::stable_sort(names, {}, rankOf);
	return joined(names);
}

std::string Without(std::string_view const Of, std::string_view const Taken)
{
	auto names{namesOf(Of)};
	auto const taken{namesOf(Taken)};
	std::erase_if(names, [&taken](std::string_view const Name) { return std::ranges::find(taken, Name) != taken.end(); });
	return joined(names);
}

} // namespace map_catalogue
