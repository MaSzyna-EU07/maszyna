#include "stdafx.h"
#include "vr/cabbindings.h"

#include <unordered_map>

namespace
{

std::unordered_map<std::string, cab_binding> const bindings =
{
    /*{ "jointctrl:", {
        user_command::jointcontrollerset,
        user_command::none } },*/
    { "mainctrl:", {
        user_command::mastercontrollerincrease,
        user_command::mastercontrollerdecrease } },
    { "scndctrl:", {
        user_command::secondcontrollerincrease,
        user_command::secondcontrollerdecrease } },
    { "shuntmodepower:", {
        user_command::secondcontrollerincrease,
        user_command::secondcontrollerdecrease } },
    { "tempomat_sw:", {
        user_command::tempomattoggle,
        user_command::none } },
    { "dirkey:", {
        user_command::reverserincrease,
        user_command::reverserdecrease } },
    { "dirforward_bt:", {
        user_command::reverserforward,
        user_command::none } },
    { "dirneutral_bt:", {
        user_command::reverserneutral,
        user_command::none } },
    { "dirbackward_bt:", {
        user_command::reverserbackward,
        user_command::none } },
    { "brakectrl:", {
        user_command::trainbrakeincrease,
        user_command::trainbrakedecrease } },
    { "localbrake:", {
        user_command::independentbrakeincrease,
        user_command::independentbrakedecrease } },
    { "manualbrake:", {
        user_command::manualbrakeincrease,
        user_command::manualbrakedecrease } },
    { "alarmchain:", {
        user_command::alarmchaintoggle,
        user_command::none } },
    { "alarmchainon:", {
        user_command::alarmchainenable,
        user_command::none} },
    { "alarmchainoff:", {
        user_command::alarmchainenable,
        user_command::none} },
    { "brakeprofile_sw:", {
        user_command::brakeactingspeedincrease,
        user_command::brakeactingspeeddecrease } },
    // TODO: dedicated methods for braking speed switches
    { "brakeprofileg_sw:", {
        user_command::brakeactingspeedsetcargo,
        user_command::brakeactingspeedsetpassenger } },
    { "brakeprofiler_sw:", {
        user_command::brakeactingspeedsetrapid,
        user_command::brakeactingspeedsetpassenger } },
    { "brakeopmode_sw:", {
        user_command::trainbrakeoperationmodeincrease,
        user_command::trainbrakeoperationmodedecrease } },
    { "maxcurrent_sw:", {
        user_command::motoroverloadrelaythresholdtoggle,
        user_command::none } },
    { "waterpumpbreaker_sw:", {
        user_command::waterpumpbreakertoggle,
        user_command::none } },
    { "waterpump_sw:", {
        user_command::waterpumptoggle,
        user_command::none } },
    { "waterheaterbreaker_sw:", {
        user_command::waterheaterbreakertoggle,
        user_command::none } },
    { "waterheater_sw:", {
        user_command::waterheatertoggle,
        user_command::none } },
    { "fuelpump_sw:", {
        user_command::fuelpumptoggle,
        user_command::none } },
    { "oilpump_sw:", {
        user_command::oilpumptoggle,
        user_command::none } },
    { "oilfuelpump_sw:", {
        user_command::oilfuelpumptoggle,
        user_command::none } },
    { "motorblowersfront_sw:", {
        user_command::motorblowerstogglefront,
        user_command::none } },
    { "motorblowersrear_sw:", {
        user_command::motorblowerstogglerear,
        user_command::none } },
    { "motorblowersalloff_sw:", {
        user_command::motorblowersdisableall,
        user_command::none } },
    { "coolingfans_sw:", {
        user_command::coolingfanstoggle,
        user_command::none } },
    { "main_off_bt:", {
        user_command::linebreakeropen,
        user_command::none } },
    { "main_on_bt:",{
        user_command::linebreakerclose,
        user_command::none } },
    { "mainb_off_bt:", {
        user_command::linebreakeropenb,
        user_command::none } },
    { "mainb_on_bt:", {
        user_command::linebreakercloseb,
        user_command::none } },
    { "mainc_off_bt:", {
        user_command::linebreakeropenc,
        user_command::none } },
    { "mainc_on_bt:", {
        user_command::linebreakerclosec,
        user_command::none } },
    { "security_reset_bt:", {
        user_command::alerteracknowledge,
        user_command::none } },
    { "shp_reset_bt:", {
        user_command::cabsignalacknowledge,
        user_command::none } },
    { "releaser_bt:", {
        user_command::independentbrakebailoff,
        user_command::none } },
    { "springbraketoggle_bt:",{
        user_command::springbraketoggle,
        user_command::none } },
    { "springbrakeon_bt:",{
        user_command::springbrakeenable,
        user_command::none } },
    { "springbrakeoff_bt:",{
        user_command::springbrakedisable,
        user_command::none } },
    { "universalbrake1_bt:",{
        user_command::universalbrakebutton1,
        user_command::none } },
    { "universalbrake2_bt:",{
        user_command::universalbrakebutton2,
        user_command::none } },
    { "universalbrake3_bt:",{
        user_command::universalbrakebutton3,
        user_command::none } },
    { "epbrake_bt:",{
        user_command::epbrakecontroltoggle,
        user_command::none } },
    { "sand_bt:", {
        user_command::sandboxactivate,
        user_command::none } },
    { "antislip_bt:", {
        user_command::wheelspinbrakeactivate,
        user_command::none } },
    { "horn_bt:", {
        user_command::hornhighactivate,
        user_command::hornlowactivate } },
    { "hornlow_bt:", {
        user_command::hornlowactivate,
        user_command::none } },
    { "hornhigh_bt:", {
        user_command::hornhighactivate,
        user_command::none } },
    { "whistle_bt:", {
        user_command::whistleactivate,
        user_command::none } },
    { "fuse_bt:", {
        user_command::motoroverloadrelayreset,
        user_command::none } },
    { "converterfuse_bt:", {
        user_command::converteroverloadrelayreset,
        user_command::none } },
    { "relayreset1_bt:", {
        user_command::universalrelayreset1,
        user_command::none } },
    { "relayreset2_bt:", {
        user_command::universalrelayreset2,
        user_command::none } },
    { "relayreset3_bt:", {
        user_command::universalrelayreset3,
        user_command::none } },
    { "stlinoff_bt:", {
        user_command::motorconnectorsopen,
        user_command::none } },
    { "doorleftpermit_sw:", {
        user_command::doorpermitleft,
        user_command::none } },
    { "doorrightpermit_sw:", {
        user_command::doorpermitright,
        user_command::none } },
    { "doorpermitpreset_sw:", {
        user_command::doorpermitpresetactivatenext,
        user_command::doorpermitpresetactivateprevious } },
    { "door_left_sw:", {
        user_command::doortoggleleft,
        user_command::none } },
    { "door_right_sw:", {
        user_command::doortoggleright,
        user_command::none } },
    { "doorlefton_sw:", {
        user_command::dooropenleft,
        user_command::none } },
    { "doorrighton_sw:", {
        user_command::dooropenright,
        user_command::none } },
    { "doorleftoff_sw:", {
        user_command::doorcloseleft,
        user_command::none } },
    { "doorrightoff_sw:", {
        user_command::doorcloseright,
        user_command::none } },
    { "doorallon_sw:", {
        user_command::dooropenall,
        user_command::none } },
    { "dooralloff_sw:", {
        user_command::doorcloseall,
        user_command::none } },
    { "doorstep_sw:", {
        user_command::doorsteptoggle,
        user_command::none } },
    { "doormode_sw:", {
        user_command::doormodetoggle,
        user_command::none } },
    { "departure_signal_bt:", {
        user_command::departureannounce,
        user_command::none } },
    { "upperlight_sw:", {
        user_command::headlighttoggleupper,
        user_command::none } },
    { "leftlight_sw:", {
        user_command::headlighttoggleleft,
        user_command::none } },
    { "rightlight_sw:", {
        user_command::headlighttoggleright,
        user_command::none } },
    { "dimheadlights_sw:", {
        user_command::headlightsdimtoggle,
        user_command::none } },
    { "leftend_sw:", {
        user_command::redmarkertoggleleft,
        user_command::none } },
    { "rightend_sw:", {
        user_command::redmarkertoggleright,
        user_command::none } },
    { "lights_sw:", {
        user_command::lightspresetactivatenext,
        user_command::lightspresetactivateprevious } },
    { "rearupperlight_sw:", {
        user_command::headlighttogglerearupper,
        user_command::none } },
    { "rearleftlight_sw:", {
        user_command::headlighttogglerearleft,
        user_command::none } },
    { "rearrightlight_sw:", {
        user_command::headlighttogglerearright,
        user_command::none } },
    { "rearleftend_sw:", {
        user_command::redmarkertogglerearleft,
        user_command::none } },
    { "rearrightend_sw:", {
        user_command::redmarkertogglerearright,
        user_command::none } },
    { "compressor_sw:", {
        user_command::compressortoggle,
        user_command::none } },
    { "compressorlocal_sw:", {
        user_command::compressortogglelocal,
        user_command::none } },
    { "compressorlist_sw:", {
        user_command::compressorpresetactivatenext,
        user_command::compressorpresetactivateprevious } },
    { "converter_sw:", {
        user_command::convertertoggle,
        user_command::none } },
    { "converterlocal_sw:", {
        user_command::convertertogglelocal,
        user_command::none } },
    { "converteroff_sw:", {
        user_command::convertertoggle,
        user_command::none } }, // TODO: dedicated converter shutdown command
    { "main_sw:", {
        user_command::linebreakertoggle,
        user_command::none } },
    { "mainb_sw:", {
        user_command::linebreakertoggleb,
        user_command::none } },
    { "mainc_sw:", {
        user_command::linebreakertogglec,
        user_command::none } },
    { "radio_sw:", {
        user_command::radiotoggle,
        user_command::none } },
    { "radioon_sw:", {
        user_command::radioenable,
        user_command::none } },
    { "radiooff_sw:", {
        user_command::radiodisable,
        user_command::none } },
    { "radiofuse_sw:", {
        user_command::radiofusetoggle,
        user_command::none } },
    { "radiofuseon_sw:", {
        user_command::radiofuseenable,
        user_command::none } },
    { "radiofuseoff_sw:", {
        user_command::radiofusedisable,
        user_command::none } },
    { "radiochannel_sw:", {
        user_command::radiochannelincrease,
        user_command::radiochanneldecrease } },
    { "radiochannelprev_sw:", {
        user_command::radiochanneldecrease,
        user_command::none } },
    { "radiochannelnext_sw:", {
        user_command::radiochannelincrease,
        user_command::none } },
    { "radiostop_sw:", {
        user_command::radiostopsend,
        user_command::none } },
    { "radiostopon_sw:", {
        user_command::radiostopenable,
        user_command::none } },
    { "radiostopoff_sw:", {
        user_command::radiostopdisable,
        user_command::none } },
    { "radiotest_sw:", {
        user_command::radiostoptest,
        user_command::none } },
	{ "radiocall1_sw:", {
		user_command::radiocall1send,
		user_command::none } },
	{ "radiocall3_sw:", {
		user_command::radiocall3send,
		user_command::none } },
    { "radiovolume_sw:",{
        user_command::radiovolumeincrease,
        user_command::radiovolumedecrease } },
    { "radiovolumeprev_sw:",{
        user_command::radiovolumedecrease,
        user_command::none } },
    { "radiovolumenext_sw:",{
        user_command::radiovolumeincrease,
        user_command::none } },
    { "pantfront_sw:", {
        user_command::pantographtogglefront,
        user_command::none } },
    { "pantrear_sw:", {
        user_command::pantographtogglerear,
        user_command::none } },
    { "pantfrontoff_sw:", {
        user_command::pantographlowerfront,
        user_command::none } },
    { "pantrearoff_sw:", {
        user_command::pantographlowerrear,
        user_command::none } },
    { "pantalloff_sw:", {
        user_command::pantographlowerall,
        user_command::none } },
    { "pantselected_sw:", {
        user_command::pantographtoggleselected,
        user_command::none } }, // TBD: bind lowerselected in case of toggle switch
    { "pantselectedoff_sw:", {
        user_command::pantographlowerselected,
        user_command::none } },
    { "pantselect_sw:", {
        user_command::pantographselectnext,
        user_command::pantographselectprevious } },
    { "pantcompressor_sw:", {
        user_command::pantographcompressoractivate,
        user_command::none } },
    { "pantcompressorvalve_sw:", {
        user_command::pantographcompressorvalvetoggle,
        user_command::none } },
    { "trainheating_sw:", {
        user_command::heatingtoggle,
        user_command::none } },
    { "signalling_sw:", {
        user_command::mubrakingindicatortoggle,
        user_command::none } },
    { "door_signalling_sw:", {
        user_command::doorlocktoggle,
        user_command::none } },
    { "nextcurrent_sw:", {
        user_command::mucurrentindicatorothersourceactivate,
        user_command::none } },
    { "distancecounter_sw:", {
        user_command::distancecounteractivate,
        user_command::none } },
    { "instrumentlight_sw:", {
        user_command::instrumentlighttoggle,
        user_command::none } },
    { "dashboardlight_sw:", {
        user_command::dashboardlighttoggle,
        user_command::none } },
    { "dashboardlighton_sw:", {
        user_command::dashboardlightenable,
        user_command::none } },
    { "dashboardlightoff_sw:", {
        user_command::dashboardlightdisable,
        user_command::none } },
    { "timetablelight_sw:", {
        user_command::timetablelighttoggle,
        user_command::none } },
    { "timetablelighton_sw:", {
        user_command::timetablelightenable,
        user_command::none } },
    { "timetablelightoff_sw:", {
        user_command::timetablelightdisable,
        user_command::none } },
    { "cablight_sw:", {
        user_command::interiorlighttoggle,
        user_command::none } },
    { "cablightdim_sw:", {
        user_command::interiorlightdimtoggle,
        user_command::none } },
    { "compartmentlights_sw:", {
        user_command::compartmentlightstoggle,
        user_command::none } },
    { "compartmentlightson_sw:", {
        user_command::compartmentlightsenable,
        user_command::none } },
    { "compartmentlightsoff_sw:", {
        user_command::compartmentlightsdisable,
        user_command::none } },
    { "battery_sw:", {
        user_command::batterytoggle,
        user_command::none } },
    { "batteryon_sw:", {
        user_command::batteryenable,
        user_command::none } },
    { "batteryoff_sw:", {
        user_command::batterydisable,
        user_command::none } },
    { "couplingdisconnect_sw:",{
        user_command::occupiedcarcouplingdisconnect,
        user_command::none } },
    { "universal0:", {
        user_command::generictoggle0,
        user_command::none } },
    { "universal1:", {
        user_command::generictoggle1,
        user_command::none } },
    { "universal2:", {
        user_command::generictoggle2,
        user_command::none } },
    { "universal3:", {
        user_command::generictoggle3,
        user_command::none } },
    { "universal4:", {
        user_command::generictoggle4,
        user_command::none } },
    { "universal5:", {
        user_command::generictoggle5,
        user_command::none } },
    { "universal6:", {
        user_command::generictoggle6,
        user_command::none } },
    { "universal7:", {
        user_command::generictoggle7,
        user_command::none } },
    { "universal8:", {
        user_command::generictoggle8,
        user_command::none } },
    { "universal9:", {
        user_command::generictoggle9,
        user_command::none } },
    { "speedinc_bt:",{
        user_command::speedcontrolincrease,
        user_command::none } },
    { "speeddec_bt:",{
        user_command::speedcontroldecrease,
        user_command::none } },
    { "speedctrlpowerinc_bt:",{
        user_command::speedcontrolpowerincrease,
        user_command::none } },
    { "speedctrlpowerdec_bt:",{
        user_command::speedcontrolpowerdecrease,
        user_command::none } },
    { "speedbutton0:",{
        user_command::speedcontrolbutton0,
        user_command::none } },
    { "speedbutton1:",{
        user_command::speedcontrolbutton1,
        user_command::none } },
    { "speedbutton2:",{
        user_command::speedcontrolbutton2,
        user_command::none } },
    { "speedbutton3:",{
        user_command::speedcontrolbutton3,
        user_command::none } },
    { "speedbutton4:",{
        user_command::speedcontrolbutton4,
        user_command::none } },
    { "speedbutton5:",{
        user_command::speedcontrolbutton5,
        user_command::none } },
    { "speedbutton6:",{
        user_command::speedcontrolbutton6,
        user_command::none } },
    { "speedbutton7:",{
        user_command::speedcontrolbutton7,
        user_command::none } },
    { "speedbutton8:",{
        user_command::speedcontrolbutton8,
        user_command::none } },
    { "speedbutton9:",{
        user_command::speedcontrolbutton9,
        user_command::none } },
    { "inverterenable1_bt:",{
        user_command::inverterenable1,
        user_command::none } },
    { "inverterenable2_bt:",{
        user_command::inverterenable2,
        user_command::none } },
    { "inverterenable3_bt:",{
        user_command::inverterenable3,
        user_command::none } },
    { "inverterenable4_bt:",{
        user_command::inverterenable4,
        user_command::none } },
    { "inverterenable5_bt:",{
        user_command::inverterenable5,
        user_command::none } },
    { "inverterenable6_bt:",{
        user_command::inverterenable6,
        user_command::none } },
    { "inverterenable7_bt:",{
        user_command::inverterenable7,
        user_command::none } },
    { "inverterenable8_bt:",{
        user_command::inverterenable8,
        user_command::none } },
    { "inverterenable9_bt:",{
        user_command::inverterenable9,
        user_command::none } },
    { "inverterenable10_bt:",{
        user_command::inverterenable10,
        user_command::none } },
    { "inverterenable11_bt:",{
        user_command::inverterenable11,
        user_command::none } },
    { "inverterenable12_bt:",{
        user_command::inverterenable12,
        user_command::none } },
    { "inverterdisable1_bt:",{
        user_command::inverterdisable1,
        user_command::none } },
    { "inverterdisable2_bt:",{
        user_command::inverterdisable2,
        user_command::none } },
    { "inverterdisable3_bt:",{
        user_command::inverterdisable3,
        user_command::none } },
    { "inverterdisable4_bt:",{
        user_command::inverterdisable4,
        user_command::none } },
    { "inverterdisable5_bt:",{
        user_command::inverterdisable5,
        user_command::none } },
    { "inverterdisable6_bt:",{
        user_command::inverterdisable6,
        user_command::none } },
    { "inverterdisable7_bt:",{
        user_command::inverterdisable7,
        user_command::none } },
    { "inverterdisable8_bt:",{
        user_command::inverterdisable8,
        user_command::none } },
    { "inverterdisable9_bt:",{
        user_command::inverterdisable9,
        user_command::none } },
    { "inverterdisable10_bt:",{
        user_command::inverterdisable10,
        user_command::none } },
    { "inverterdisable11_bt:",{
        user_command::inverterdisable11,
        user_command::none } },
    { "inverterdisable12_bt:",{
        user_command::inverterdisable12,
        user_command::none } },
    { "invertertoggle1_bt:",{
        user_command::invertertoggle1,
        user_command::none } },
    { "invertertoggle2_bt:",{
        user_command::invertertoggle2,
        user_command::none } },
    { "invertertoggle3_bt:",{
        user_command::invertertoggle3,
        user_command::none } },
    { "invertertoggle4_bt:",{
        user_command::invertertoggle4,
        user_command::none } },
    { "invertertoggle5_bt:",{
        user_command::invertertoggle5,
        user_command::none } },
    { "invertertoggle6_bt:",{
        user_command::invertertoggle6,
        user_command::none } },
    { "invertertoggle7_bt:",{
        user_command::invertertoggle7,
        user_command::none } },
    { "invertertoggle8_bt:",{
        user_command::invertertoggle8,
        user_command::none } },
    { "invertertoggle9_bt:",{
        user_command::invertertoggle9,
        user_command::none } },
    { "invertertoggle10_bt:",{
        user_command::invertertoggle10,
        user_command::none } },
    { "invertertoggle11_bt:",{
        user_command::invertertoggle11,
        user_command::none } },
    { "invertertoggle12_bt:",{
        user_command::invertertoggle12,
        user_command::none } },
};

} // namespace

cab_binding const *CabBindings(std::string const &Label)
{
    auto const found{bindings.find(Label)};
    return found != bindings.end() ? &found->second : nullptr;
}
