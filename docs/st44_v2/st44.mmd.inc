models: main/(p1).t3d#
animations: 6 0 0 4 2 0 -1
animwheelprefix: wheel0
lowpolyinterior: main/lowpoly.t3d 
attachments: { 

components/decals/(p2).t3d 

}

endmodels

locations:
 tractionmotors: -4.3 4.3 end
 bogies: -4.3 4.3 end
endlocations

sounds: 
curve: {
 amplitudefactor: 1.55
 amplitudeoffset: 1.35 
 range: 100
 crossfade: 75
 sound1: 20786_104e_curve_1.wav
 sound15: 20786_104e_curve_1.wav
 sound30: 697_et22_curve.wav
 sound80: silence1.wav }
wheel_clatter: 80 -6.4 697_st44-stukot1.wav -4.3 697_st44-stukot1.wav -2.2 697_st44-stukot2.wav 2.2 697_st44-stukot1.wav 4.3 697_st44-stukot2.wav 6.4 697_st44-stukot1.wav end
oilpump: { soundmain: 697_st44-oilpump-v2.wav range: 150 }
engine: {
 amplitudefactor: 0.9
 amplitudeoffset: 1.0
 range: 150
 crossfade: 90
 soundend: 697_st44-end.wav
 sound300: silence1.wav pitch300: 300
 sound399: 697_st44-idle-1.wav pitch399: 399
 sound500: 697_st44-idle-2.wav pitch500: 500
 sound625: 697_st44-idle-3.wav pitch625: 625
 sound750: 697_st44-idle-4.wav pitch750: 750  }
tractionmotor: {
 amplitudefactor: 0.1
 amplitudeoffset: 0.6
 frequencyfactor: 0.19
 frequencyoffset: 0.1
 range: 130
 crossfade: 80
 sound1: silence1.wav pitch1: 20
 sound45: 697_st44-motor-10.wav pitch45: 65
 sound90: 697_st44-motor-20.wav pitch90: 95
 sound140: 697_st44-motor-30.wav pitch140: 140
 sound210: 697_st44-motor-45.wav pitch210: 210
 sound1000: silence1.wav pitch1000: 1000 }
brake: {
 amplitudefactor: 1.35
 amplitudeoffset: 0.85 
 range: 130
 crossfade: 85
 sound1: 26284_brake_v1.flac
 sound7: 26284_brake_v2.flac
 sound12: silence1.wav
 sound16: silence1.wav }
  brakesound: {
 amplitudefactor: 1.7
 amplitudeoffset: 0.1 
 range: 130
 crossfade: 85
 placement: external
 soundproofing: [ 0 0.1 0 1 1 1 ]
 sound0: silence1.wav
 sound15: brake-15.wav
 sound25: brake-25.wav
 sound30: brake-30.wav
 sound40: brake-40.wav
 sound50: brake-50.wav
 sound60: brake-60.wav
 sound80: brake-80.wav
 sound100: brake-100.wav
 sound130: brake-130.wav 
 sound200: brake-130.wav }
derail: derail.wav 200
horn2: { soundset: [ 14745_M62gwizdstart.wav|14745_M62gwizdtrwa.wav|14745_M62gwizdstop.wav ] range: 200 } 
horn1: { soundset: [ !horn-st44-start-1|!horn-st44-1|!horn-st44-stop-1, !horn-st44-start-2|!horn-st44-2|!horn-st44-stop-2, 697_st44-horn1a|697_st44-horn1b|697_st44-horn1c, 697_st44-horn2a|697_st44-horn2b|697_st44-horn2c, 26284_st44_horn_low-1.wav|26284_st44_horn_low-2.wav|26284_st44_horn_low-3.wav ] range: 800 }
sand: sand_1.wav sand_2.wav sand_3.wav 15
releaser: releaser_1.wav releaser_2.wav releaser_3.wav 15
 outernoise: { range: 190 soundmain: runningnoise.wav }
    unbrake: { soundmain: [1007]estluz.wav soundproofing: [ 0.0001 0.01 0.0001 1 1 1 ] }
emergencybrake: { soundbegin: 20786_et22_emergency_brake_1 soundmain: 20786_et22_emergency_brake_2 soundend: 20786_et22_emergency_brake_3 placement: internal offset: [-0.5, 1.4, 4.1] }
endsounds

internaldata:
rainsound: { sound0: rainsound_default.wav sound30: rain_normal.wav sound70: rain_heavy.wav amplitudefactor: 0.5 }
buzzer: TEM2-czuwak.wav
tachoclock: { sound1: hasler_1_km.wav sound2: hasler_2_km.wav sound3: hasler_3_km.wav sound4: hasler_4_km.wav sound5: 20786_hasler_5km.wav sound10: 20786_hasler_10_km.wav sound20: 20786_hasler_20_km.wav sound30: 20786_hasler_30_km.wav sound40: 20786_hasler_40_km.wav sound50: 20786_hasler_50_km.wav  sound60: 20786_hasler_60_km.wav sound70: 20786_hasler_70_km.wav sound80: 20786_hasler_80_km.wav sound90: 20786_hasler_90_km.wav sound100: 20786_hasler_100_km.wav sound110: 20786_hasler_110_km.wav sound120: 20786_hasler_120_km.wav sound130: 20786_hasler_130_km.wav sound140: 20786_hasler_140_km.wav sound150: 20786_hasler_150_km.wav sound500: 20786_hasler_150_km.wav }
//switch: 14745_przelacznik181.wav
relay: pss.wav
pneumaticrelay: 14745_M62odluzniacz.wav
  couplerattach: [ couplerattach_v2.wav couplerattach_default.wav couplerattach.wav ]
  couplerdetach: [ couplerdetach_v2.wav couplerdetach_default.wav couplerdetach.wav ]
  brakehoseattach: brakehoseattach.wav  // przewod glowny hamulca zapiecie
  brakehosedetach: mainhosedetach.wav  // przewod glowny hamulca rozpiecie
  mainhoseattach: mainhoseattach.wav  // przewod zasilajacy zapiecie
  mainhosedetach: mainhosedetach.wav  // przewod zasilajacy rozpiecie
  controlattach: controlattach.wav // ukrotnienie zapiecie
  controldetach: controldetach.wav // ukrotnienie rozpiecie
  gangwayattach: gangwaydetach.wav // mostek zapiecie
  gengwaydetach: gengwaydetach.wav // mostek rozpiecie
  heatingattach: heatingattach.wav // ogrzewanie zapiecie
  heatingdetach: heatingdetach.wav // ogrzewanie rozpiecie
reverserkey: 14745_kierunkowy181.wav
 ignition: { soundmain: 697_st44-start.wav range: 150 }
 radiostop: [ 24150_radmor_rs_sygnal.wav 697_radiostop.wav ]

brakesound: 697_brake.wav 0.2 0.0 1.5 0.2
slipperysound: brake-slipp.wav 2.0 0.2  
airsound:  { soundmain: [ 697_fv4a_syk.wav 697_ep05-hiss.wav sm42-powietrze.wav 07]hiss.wav ] amplitudefactor: 0.7 amplitudeoffset: -0.01 }
airsound2: [1007]fv4a_luz.wav 0.025 -0.01
airsound3: [1007]fv4a_e.wav 0.15 -0.01
airsound4: { soundmain: [ [1007]fv4a_x.wav 20786_et22_popelnianie.wav ] amplitudefactor: 0.15 amplitudeoffset: -0.01 }
airsound5: [1007]fv4a_t.wav 10.0 -0.01
localbrakesound: { soundset: [ 697_303e_localbrake-start.wav|697_303e_localbrake-end.wav|silence1.wav, 26284_201e_localbrakesound_start.wav|26284_201e_localbrakesound_main.wav|26284_201e_localbrakesound_stop.wav ] placement: internal amplitudeoffset: 0.2 amplitudefactor: 2.5 range: 50 }
localbrakesound2: { soundbegin: 697_303e_localbrake2-start.wav soundmain: 697_303e_localbrake2-end.wav soundend: silence1.wav placement: internal amplitudefactor: 0.3 }
runningnoise: { range: -1 frequencyfactor: 1.7 soundmain: 697_runningnoise-st44_2.wav }

mechspring: 100      0.02 0.2 0.2 0.03 0.15  0.02   0.01
enginespring: 1.5 100 0.5 475 0.3

cab1definition:
-1.55 1.9 6.83 1.55 1.9 7.536
driver1pos:
0.577 3.569 6.929
driver1sitpos:
-0.797 3.203 6.934
cab1model: st44_A.t3d

cab2definition:
-1.55 1.9 -7.536 1.55 1.9 -6.82
driver2pos:
-0.577 3.569 -6.929
driver2sitpos:
0.797 3.203 -6.934
cab2model: st44_B.t3d

mainctrl: { nastawnik rot -0.059 0.0 0.1 sound0: 20786_st44_001_control_dec_0.wav sound1: 20786_st44_001_control_inc_1.wav sound2: 20786_st44_001_control_inc_2.wav sound3: 20786_st44_001_control_inc_3.wav sound4: 20786_st44_001_control_inc_4.wav sound5: 20786_st44_001_control_inc_5.wav sound6: 20786_st44_001_control_inc_6.wav sound7: 20786_st44_001_control_inc_7.wav sound8: 20786_st44_001_control_inc_8.wav sound9: 20786_st44_001_control_inc_9.wav sound10: 20786_st44_001_control_inc_10.wav sound11: 20786_st44_001_control_inc_11.wav sound12: 20786_st44_001_control_inc_12.wav sound13: 20786_st44_001_control_inc_13.wav sound14: 20786_st44_001_control_inc_14.wav sound15: 20786_st44_001_control_inc_20.wav } 
dirkey: { nawrotnik rot -0.1 0.01 0.1 soundinc: 697_st44-kier-2.wav sounddec: 697_st44-kier-2.wav sound0: 697_st44-kier-1.wav }
brakectrl: { zasadniczy rot 0.073 0.0 0.1 sound-2: 20786_203E_nast_ham_odc_1.wav sound-1: 20786_203E_nast_ham_pop_1.wav sound0: 20786_203E_nast_ham_0_4.wav sound1: 20786_203E_nast_ham_1_1.wav sound4: 20786_203E_nast_ham_2_1.wav sound5: 20786_203E_nast_ham_3_1.wav sound6: 20786_203E_nast_ham_nag_1.wav }
localbrake: { pomocniczy rot 0.05 0.0 0.1 soundinc: 20786_203e_additional_brake_1.wav sounddec: 20786_203e_additional_unbrake_1.wav sound0: 20786_203e_additional_strong_unbrake_1.wav sound10: 20786_203e_additional_strong_brake_1.wav }

upperlight_sw: { reflektor_gorny_bialy rot -0.1 0 0.1 soundinc: 20786_st44_001_switch_1_on.wav sounddec: 20786_st44_001_switch_1_off.wav }
leftlight_sw: { reflektor_lewy_bialy rot -0.1 0 0.1 soundinc: 20786_st44_001_switch_2_on.wav sounddec: 20786_st44_001_switch_2_off.wav }
rightlight_sw: { reflektor_prawy_bialy rot -0.1 0 0.1 soundinc: 20786_st44_001_switch_3_on.wav sounddec: 20786_st44_001_switch_2_on.wav }
leftend_sw: { reflektor_lewy_czerwony rot -0.1 0 0.1 soundinc: 20786_st44_001_switch_4_on.wav sounddec: 20786_st44_001_switch_4_off.wav }
rightend_sw: { reflektor_prawy_czerwony rot -0.1 0 0.1 soundinc: 20786_st44_001_switch_5_on.wav sounddec: 20786_st44_001_switch_5_off.wav }
battery_sw: { rozrzad rot -0.03 0 0.1 soundinc: 697_st44-switch-1.wav sounddec: 697_st44-switch-2.wav }
fuelpump_sw: { pompa_paliwa rot -0.03 0 0.1 soundinc: 20786_st44_001_switch_6_on.wav sounddec: 20786_st44_001_switch_6_off.wav }
pantfront_sw: { urzadzenia_sygnalowe rot -0.03 0 0.1 soundinc: 20786_st44_001_switch_7_on.wav sounddec: 20786_st44_001_switch_7_off.wav }
trainheating_sw: { grzejnik rot -0.03 0 0.1 soundinc: 20786_st44_001_switch_8_on.wav sounddec: 20786_st44_001_switch_8_off.wav } 
instrumentlight_sw: { oswietlenie_przyrzadow rot 0.1 0 0.0 soundinc: 20786_st44_001_switch_9_on.wav sounddec: 20786_st44_001_switch_9_off.wav } 
main_on_bt: { start1 mov -0.002 0 0.1 soundinc: 20786_st44_001_button_shp_1_on.wav sounddec: 20786_st44_001_button_shp_1_off.wav }
security_reset_bt: { czuwak_kasowanie mov -0.002 0 0.1 soundinc: 20786_st44_001_button_shp_2_on.wav sounddec: 20786_st44_001_button_shp_2_off.wav } 
releaser_bt: { odluzniacz mov -0.002 0 0.1 soundinc: 20786_st44_001_button_3_on.wav sounddec: 20786_st44_001_button_3_off.wav }
horn_bt: { syrena_manipulator rot -0.05 0 0.1 soundinc: 20786_203E_switch_horn_pom_high_3_on.wav sounddec: 20786_203E_switch_horn_pom_high_3_of.wav } 
sand_bt: { piasecznice mov -0.005 0 0.1 soundinc: 20786_203E_sandbox_pedal_3_on.wav sounddec: 20786_203E_sandbox_pedal_3_of.wav } 
cablight_sw: { oswietleniakabinacala rot -0.126 0 0.1 soundinc: 20786_203E_switch_lights_cabin_2_on.wav sounddec: 20786_203E_switch_lights_cabin_2_of.wav }
// the control of the radiators on the desk (book ch. 7.9.3): automatic, or the water and oil shutters and the fan by hand.
// the levers of the cab model sw-*, their throw as the other levers of the cab (to be checked on the model)
coolingauto_sw: { sw-automatyka_zaluzji rot 0.1 0 0.1 soundinc: 20786_st44_001_switch_9_on.wav sounddec: 20786_st44_001_switch_9_off.wav }
watershutters_sw: { sw-zaluzje_wody rot 0.1 0 0.1 soundinc: 20786_st44_001_switch_9_on.wav sounddec: 20786_st44_001_switch_9_off.wav }
oilshutters_sw: { sw-zaluzje_oleju rot 0.1 0 0.1 soundinc: 20786_st44_001_switch_9_on.wav sounddec: 20786_st44_001_switch_9_off.wav }
radiatorfan_sw: { sw-went_chlodnic rot 0.1 0 0.1 soundinc: 20786_st44_001_switch_9_on.wav sounddec: 20786_st44_001_switch_9_off.wav }


radiochannel_sw: { swr-kanal rot -0.085 0 0.1 soundinc: [ 20786_radmor_pokretlo1.wav 20786_radmor_pokretlo2.wav 20786_radmor_pokretlo3.wav 20786_radmor_pokretlo4.wav 20786_radmor_pokretlo5.wav ] sounddec: [ 20786_radmor_pokretlo1.wav 20786_radmor_pokretlo2.wav 20786_radmor_pokretlo3.wav 20786_radmor_pokretlo4.wav 20786_radmor_pokretlo5.wav ] }
radiovolume_sw: { swr-glosnosc rot -0.7 0 0.1 soundinc: [ 20786_radmor_pokretlo1.wav 20786_radmor_pokretlo2.wav 20786_radmor_pokretlo3.wav 20786_radmor_pokretlo4.wav 20786_radmor_pokretlo5.wav ] sounddec: [ 20786_radmor_pokretlo1.wav 20786_radmor_pokretlo2.wav 20786_radmor_pokretlo3.wav 20786_radmor_pokretlo4.wav 20786_radmor_pokretlo5.wav ] }
radiostop_sw: radiostop mov -0.005 0 0
radio_sw: { swr-wl mov -0.004 0 0.002 soundinc: 20786_203e_button_radio_3_on.wav sounddec: 20786_203e_button_radio_3_of.wav }
radiocall3_sw: { swr-wywolanie3 mov -0.004 0 0.002 soundinc: 20786_203e_button_radio_3_on.wav sounddec: 20786_203e_button_radio_3_of.wav }


tachometer: speedknob rot 0.0055 0 0  
universal2: okno_odchyl rot 0.20 0 0.3
hVcurrent1: wskaznik00978 rot -0.000036136 0 0.4
universal1: OKNO_MECHANIK mov 0.4 0.0 0.3
distcounter: hasler dgt 1 004562 0
hvoltage: wskaznik00976 rot -0.0003 0 0.4
brakepress: cyl rot 0.74897 0 0
pipepress: Przgl rot 0.7630 0 0
compressor: ZbGl rot 0.4714192 0 0.2
water1temp: termometr_woda rot -0.005 0 0.1 //nie idzie skalibrować tych termometrów
water1tempb: termometr_woda2 rot -0.005 0 0.1 //nie idzie skalibrować tych termometrów
oiltemp: termometr_olej rot -0.005 0 0.1 //nie idzie skalibrować tych termometrów
oilpress: barometr_olej rot -0.2037 0 0.1
oilpressb: barometr_olej2 rot -0.2037 0 0.1

manualbrake: { recznyhamulec rot 0.4 0 0.5 sound0: hamulec_reczny_poczatek.wav sound1: 20786_201e_boczV2_dec_1.wav sound2: hamulec_reczny_1.wav sound3: hamulec_reczny_2.wav sound17: hamulec_reczny_4.wav sound18: hamulec_reczny_4.wav sound19: hamulec_reczny_4.wav sound20: hamulec_reczny_koniec.wav soundinc: hamulec_reczny_3.wav sounddec: hamulec_reczny_3.wav }
clock_seconds: {
 ClockMhand rot 0 0 0
 soundinc: { soundmain: 24014_haslerclocktick2.wav amplitudefactor: 0.65 range: 1.0 }
 sounddec: { soundmain: 24014_haslerclocktick2.wav amplitudefactor: 0.65 range: 1.0 }
}
clock: analog  

i-instrumentlight: podswietlenie
// lamp 15 of the desk: steady with the load taken off by the temperatures, blinking with the slip relays picked up
i-loadoff: i-zdjecie_obciazenia1
i-cablight: lampasufit
i-radio: ir-wl

cab0definition:
0.95 2.7 -2.6 1.18 2.6 4.4
driver0pos:
1.0 2.6 0.0

cab0model: components/lowpoly/lowpoly_masz.t3d
