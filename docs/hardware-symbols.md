# The symbols of the hardware interfaces

What a device can read of the simulator and do in it, one list for all the interfaces. The hardware protocol v2 uses the names as they
are here. In [MQTT](mqtt.md) the first dot is a slash: `state.velocity` is the topic `state/velocity`.

- **Type**: `boolean`, `integer`, `float` or `string`.
- **Range**: both ends included. `from 0` of a controller ends at its last position in the vehicle: ask for it with `request_topics` in
  MQTT, or `QUERY_SYMBOL` in the protocol v2. Ask again in another vehicle: MQTT tells it by `vehicle/session`, the protocol v2 by
  `SYMBOL_CONTEXT_CHANGED`. A value out of the range is refused.
- **Direction**: `from` the simulator or `to` it.
- **Kind**: a `state`, a control set to a `value`, or a `button`, pressed and let go.
- **MQTT**: whether MQTT offers it. The commands of the simulator itself, the camera, the couplings and the like are not.

The names are public. The table is compared with the code by a test (`tests/engine/test_hardware_symbols.cpp`), which writes the rows as
they should be to `hardware-symbols.txt` in its build folder. A new row can be added at any time. Removing or renaming one MQTT offers, or changing
its type or the meaning of its values, raises `interface/version` (`hardware/mqtt/mqttinterface.cpp`).

| Name | Type | Unit | Range | Direction | Kind | MQTT |
|---|---|---|---|---|---|---|
| `state.shp` | boolean |  |  | from | state | yes |
| `state.alerter` | boolean |  |  | from | state | yes |
| `state.alerter_sound` | boolean |  |  | from | state | yes |
| `state.radio_stop` | boolean |  |  | from | state | yes |
| `state.motor_resistors` | boolean |  |  | from | state | yes |
| `state.line_breaker` | boolean |  |  | from | state | yes |
| `state.ground_relay` | boolean |  |  | from | state | yes |
| `state.motor_overload` | boolean |  |  | from | state | yes |
| `state.motor_overload_threshold` | boolean |  |  | from | state | yes |
| `state.motor_connectors` | boolean |  |  | from | state | yes |
| `state.wheelslip` | boolean |  |  | from | state | yes |
| `state.converter_overload` | boolean |  |  | from | state | yes |
| `state.converter_off` | boolean |  |  | from | state | yes |
| `state.compressor_overload` | boolean |  |  | from | state | yes |
| `state.ventilator_overload` | boolean |  |  | from | state | yes |
| `state.train_heating` | boolean |  |  | from | state | yes |
| `state.coupled_hv_voltage_relays` | boolean |  |  | from | state | yes |
| `state.recorder_braking` | boolean |  |  | from | state | yes |
| `state.recorder_power` | boolean |  |  | from | state | yes |
| `state.springbrake_active` | boolean |  |  | from | state | yes |
| `state.epbrake_enabled` | boolean |  |  | from | state | yes |
| `state.emergencybrake` | boolean |  |  | from | state | yes |
| `state.lockpipe` | boolean |  |  | from | state | yes |
| `state.battery` | boolean |  |  | from | state | yes |
| `state.radiomessageindicator` | boolean |  |  | from | state | yes |
| `state.dir_forward` | boolean |  |  | from | state | yes |
| `state.dir_backward` | boolean |  |  | from | state | yes |
| `state.doorleftallowed` | boolean |  |  | from | state | yes |
| `state.doorleftopened` | boolean |  |  | from | state | yes |
| `state.doorrightallowed` | boolean |  |  | from | state | yes |
| `state.doorrightopened` | boolean |  |  | from | state | yes |
| `state.doorstepallowed` | boolean |  |  | from | state | yes |
| `state.pantograph_front` | boolean |  |  | from | state | yes |
| `state.pantograph_rear` | boolean |  |  | from | state | yes |
| `state.headlight_left` | boolean |  |  | from | state | yes |
| `state.headlight_upper` | boolean |  |  | from | state | yes |
| `state.headlight_right` | boolean |  |  | from | state | yes |
| `state.redmarker_left` | boolean |  |  | from | state | yes |
| `state.redmarker_right` | boolean |  |  | from | state | yes |
| `state.headlight_rear_left` | boolean |  |  | from | state | yes |
| `state.headlight_rear_upper` | boolean |  |  | from | state | yes |
| `state.headlight_rear_right` | boolean |  |  | from | state | yes |
| `state.redmarker_rear_left` | boolean |  |  | from | state | yes |
| `state.redmarker_rear_right` | boolean |  |  | from | state | yes |
| `state.etcs_ack_wanted` | boolean |  |  | from | state | yes |
| `state.cruise_active` | boolean |  |  | from | state | yes |
| `state.lights_position` | integer |  |  | from | state | yes |
| `state.dimmer_position` | integer |  |  | from | state | yes |
| `state.wiper1_position` | integer |  |  | from | state | yes |
| `state.wiper2_position` | integer |  |  | from | state | yes |
| `state.wiper3_position` | integer |  |  | from | state | yes |
| `state.wiper4_position` | integer |  |  | from | state | yes |
| `state.etcs_level_number` | integer |  | 0 to 5 | from | state | yes |
| `state.etcs_mode_number` | integer |  | 0 to 16 | from | state | yes |
| `state.cab` | integer |  | 0 to 2 | from | state | yes |
| `state.cab_indicator` | integer |  | 0 to 1 | from | state | yes |
| `state.radio_channel` | integer |  | 0 to 15 | from | state | yes |
| `state.velocity` | float | km/h | 0 to 400 | from | state | yes |
| `state.cruise_speed` | float | km/h | 0 to 400 | from | state | yes |
| `state.reservoir_pressure` | float | bar | 0 to 16 | from | state | yes |
| `state.pipe_pressure` | float | bar | 0 to 16 | from | state | yes |
| `state.brake_pressure` | float | bar | 0 to 16 | from | state | yes |
| `state.pantograph_pressure` | float | bar | 0 to 16 | from | state | yes |
| `state.hv_voltage` | float | V | 0 to 40000 | from | state | yes |
| `state.hv_current_1` | float | A | -5000 to 5000 | from | state | yes |
| `state.hv_current_2` | float | A | -5000 to 5000 | from | state | yes |
| `state.hv_current_3` | float | A | -5000 to 5000 | from | state | yes |
| `state.engine_voltage` | float | V | 0 to 40000 | from | state | yes |
| `state.lv_voltage` | float | V | 0 to 200 | from | state | yes |
| `state.distance` | float | m |  | from | state | yes |
| `state.time_month_of_era` | integer |  |  | from | state | yes |
| `state.time_minute_of_month` | integer |  |  | from | state | yes |
| `state.time_millisecond_of_minute` | integer |  |  | from | state | yes |
| `state.time_millisecond_of_day` | integer |  |  | from | state | yes |
| `command.aidriverenable` | float |  |  | to | button | no |
| `command.aidriverdisable` | float |  |  | to | button | no |
| `command.jointcontrollerset` | float |  | 0 to 1 | to | value | yes |
| `command.mastercontrollerincrease` | float |  |  | to | button | yes |
| `command.mastercontrollerincreasefast` | float |  |  | to | button | yes |
| `command.mastercontrollerdecrease` | float |  |  | to | button | yes |
| `command.mastercontrollerdecreasefast` | float |  |  | to | button | yes |
| `command.mastercontrollerset` | float |  | from 0 | to | value | yes |
| `command.dynamicbrakecontrollerincrease` | float |  |  | to | button | yes |
| `command.dynamicbrakecontrollerdecrease` | float |  |  | to | button | yes |
| `command.dynamicbrakecontrollerset` | float |  | 0 to 1 | to | value | yes |
| `command.dynamicbrakecontrollerincreasefast` | float |  |  | to | button | yes |
| `command.dynamicbrakecontrollerdecreasefast` | float |  |  | to | button | yes |
| `command.secondcontrollerincrease` | float |  |  | to | button | yes |
| `command.secondcontrollerincreasefast` | float |  |  | to | button | yes |
| `command.secondcontrollerdecrease` | float |  |  | to | button | yes |
| `command.secondcontrollerdecreasefast` | float |  |  | to | button | yes |
| `command.secondcontrollerset` | float |  | from 0 | to | value | yes |
| `command.mucurrentindicatorothersourceactivate` | float |  |  | to | button | yes |
| `command.independentbrakeincrease` | float |  |  | to | button | yes |
| `command.independentbrakeincreasefast` | float |  |  | to | button | yes |
| `command.independentbrakedecrease` | float |  |  | to | button | yes |
| `command.independentbrakedecreasefast` | float |  |  | to | button | yes |
| `command.independentbrakeset` | float |  | 0 to 1 | to | value | yes |
| `command.independentbrakebailoff` | float |  |  | to | button | yes |
| `command.universalbrakebutton1` | float |  |  | to | button | yes |
| `command.universalbrakebutton2` | float |  |  | to | button | yes |
| `command.universalbrakebutton3` | float |  |  | to | button | yes |
| `command.trainbrakeincrease` | float |  |  | to | button | yes |
| `command.trainbrakedecrease` | float |  |  | to | button | yes |
| `command.trainbrakeset` | float |  | 0 to 1 | to | value | yes |
| `command.trainbrakecharging` | float |  |  | to | button | yes |
| `command.trainbrakerelease` | float |  |  | to | button | yes |
| `command.trainbrakefirstservice` | float |  |  | to | button | yes |
| `command.trainbrakeservice` | float |  |  | to | button | yes |
| `command.trainbrakefullservice` | float |  |  | to | button | yes |
| `command.trainbrakehandleoff` | float |  |  | to | button | yes |
| `command.trainbrakeemergency` | float |  |  | to | button | yes |
| `command.trainbrakebasepressureincrease` | float |  |  | to | button | yes |
| `command.trainbrakebasepressuredecrease` | float |  |  | to | button | yes |
| `command.trainbrakebasepressurereset` | float |  |  | to | button | yes |
| `command.trainbrakeoperationtoggle` | float |  |  | to | button | yes |
| `command.manualbrakeincrease` | float |  |  | to | button | yes |
| `command.manualbrakedecrease` | float |  |  | to | button | yes |
| `command.alarmchaintoggle` | float |  |  | to | button | yes |
| `command.alarmchainenable` | float |  |  | to | button | yes |
| `command.alarmchaindisable` | float |  |  | to | button | yes |
| `command.wheelspinbrakeactivate` | float |  |  | to | button | yes |
| `command.sandboxactivate` | float |  |  | to | button | yes |
| `command.autosandboxtoggle` | float |  |  | to | button | yes |
| `command.autosandboxactivate` | float |  |  | to | button | yes |
| `command.autosandboxdeactivate` | float |  |  | to | button | yes |
| `command.reverserincrease` | float |  |  | to | button | yes |
| `command.reverserdecrease` | float |  |  | to | button | yes |
| `command.reverserforwardhigh` | float |  |  | to | button | yes |
| `command.reverserforward` | float |  |  | to | button | yes |
| `command.reverserneutral` | float |  |  | to | button | yes |
| `command.reverserbackward` | float |  |  | to | button | yes |
| `command.waterpumpbreakertoggle` | float |  |  | to | button | yes |
| `command.waterpumpbreakerclose` | float |  |  | to | button | yes |
| `command.waterpumpbreakeropen` | float |  |  | to | button | yes |
| `command.waterpumptoggle` | float |  |  | to | button | yes |
| `command.waterpumpenable` | float |  |  | to | button | yes |
| `command.waterpumpdisable` | float |  |  | to | button | yes |
| `command.waterheaterbreakertoggle` | float |  |  | to | button | yes |
| `command.waterheaterbreakerclose` | float |  |  | to | button | yes |
| `command.waterheaterbreakeropen` | float |  |  | to | button | yes |
| `command.waterheatertoggle` | float |  |  | to | button | yes |
| `command.waterheaterenable` | float |  |  | to | button | yes |
| `command.waterheaterdisable` | float |  |  | to | button | yes |
| `command.watercircuitslinktoggle` | float |  |  | to | button | yes |
| `command.watercircuitslinkenable` | float |  |  | to | button | yes |
| `command.watercircuitslinkdisable` | float |  |  | to | button | yes |
| `command.fuelpumptoggle` | float |  |  | to | button | yes |
| `command.fuelpumpenable` | float |  |  | to | button | yes |
| `command.fuelpumpdisable` | float |  |  | to | button | yes |
| `command.oilpumptoggle` | float |  |  | to | button | yes |
| `command.oilpumpenable` | float |  |  | to | button | yes |
| `command.oilpumpdisable` | float |  |  | to | button | yes |
| `command.linebreakertoggle` | float |  |  | to | button | yes |
| `command.linebreakeropen` | float |  |  | to | button | yes |
| `command.linebreakerclose` | float |  |  | to | button | yes |
| `command.convertertoggle` | float |  |  | to | button | yes |
| `command.converterenable` | float |  |  | to | button | yes |
| `command.converterdisable` | float |  |  | to | button | yes |
| `command.convertertogglelocal` | float |  |  | to | button | yes |
| `command.converteroverloadrelayreset` | float |  |  | to | button | yes |
| `command.compressortoggle` | float |  |  | to | button | yes |
| `command.compressorenable` | float |  |  | to | button | yes |
| `command.compressordisable` | float |  |  | to | button | yes |
| `command.compressortogglelocal` | float |  |  | to | button | yes |
| `command.compressorpresetactivatenext` | float |  |  | to | button | yes |
| `command.compressorpresetactivateprevious` | float |  |  | to | button | yes |
| `command.compressorpresetactivatedefault` | float |  |  | to | button | yes |
| `command.motoroverloadrelaythresholdtoggle` | float |  |  | to | button | yes |
| `command.motoroverloadrelaythresholdsetlow` | float |  |  | to | button | yes |
| `command.motoroverloadrelaythresholdsethigh` | float |  |  | to | button | yes |
| `command.motoroverloadrelayreset` | float |  |  | to | button | yes |
| `command.universalrelayreset1` | float |  |  | to | button | yes |
| `command.universalrelayreset2` | float |  |  | to | button | yes |
| `command.universalrelayreset3` | float |  |  | to | button | yes |
| `command.notchingrelaytoggle` | float |  |  | to | button | yes |
| `command.epbrakecontroltoggle` | float |  |  | to | button | yes |
| `command.epbrakecontrolenable` | float |  |  | to | button | yes |
| `command.epbrakecontroldisable` | float |  |  | to | button | yes |
| `command.trainbrakeoperationmodeincrease` | float |  |  | to | button | yes |
| `command.trainbrakeoperationmodedecrease` | float |  |  | to | button | yes |
| `command.brakeactingspeedincrease` | float |  |  | to | button | yes |
| `command.brakeactingspeeddecrease` | float |  |  | to | button | yes |
| `command.brakeactingspeedsetcargo` | float |  |  | to | button | yes |
| `command.brakeactingspeedsetpassenger` | float |  |  | to | button | yes |
| `command.brakeactingspeedsetrapid` | float |  |  | to | button | yes |
| `command.brakeloadcompensationincrease` | float |  |  | to | button | yes |
| `command.brakeloadcompensationdecrease` | float |  |  | to | button | yes |
| `command.mubrakingindicatortoggle` | float |  |  | to | button | yes |
| `command.alerteracknowledge` | float |  |  | to | button | yes |
| `command.cabsignalacknowledge` | float |  |  | to | button | yes |
| `command.hornlowactivate` | float |  |  | to | button | yes |
| `command.hornhighactivate` | float |  |  | to | button | yes |
| `command.whistleactivate` | float |  |  | to | button | yes |
| `command.radiotoggle` | float |  |  | to | button | yes |
| `command.radioenable` | float |  |  | to | button | yes |
| `command.radiodisable` | float |  |  | to | button | yes |
| `command.radiochannelincrease` | float |  |  | to | button | yes |
| `command.radiochanneldecrease` | float |  |  | to | button | yes |
| `command.radiochannelset` | float |  | 1 to 10 | to | value | yes |
| `command.radiostopsend` | float |  |  | to | button | yes |
| `command.radiostopenable` | float |  |  | to | button | yes |
| `command.radiostopdisable` | float |  |  | to | button | yes |
| `command.radiostoptest` | float |  |  | to | button | yes |
| `command.radiocall1send` | float |  |  | to | button | yes |
| `command.radiocall3send` | float |  |  | to | button | yes |
| `command.radiovolumeincrease` | float |  |  | to | button | yes |
| `command.radiovolumedecrease` | float |  |  | to | button | yes |
| `command.radiovolumeset` | float |  | 0 to 1 | to | value | yes |
| `command.radiofusetoggle` | float |  |  | to | button | yes |
| `command.radiofuseenable` | float |  |  | to | button | yes |
| `command.radiofusedisable` | float |  |  | to | button | yes |
| `command.cabchangeforward` | float |  |  | to | button | yes |
| `command.cabchangebackward` | float |  |  | to | button | yes |
| `command.modernlightdimmerdecrease` | float |  |  | to | button | yes |
| `command.modernlightdimmerincrease` | float |  |  | to | button | yes |
| `command.viewturn` | float |  |  | to | button | no |
| `command.movehorizontal` | float |  |  | to | button | no |
| `command.movehorizontalfast` | float |  |  | to | button | no |
| `command.movevertical` | float |  |  | to | button | no |
| `command.moveverticalfast` | float |  |  | to | button | no |
| `command.moveleft` | float |  |  | to | button | no |
| `command.moveright` | float |  |  | to | button | no |
| `command.moveforward` | float |  |  | to | button | no |
| `command.moveback` | float |  |  | to | button | no |
| `command.moveup` | float |  |  | to | button | no |
| `command.movedown` | float |  |  | to | button | no |
| `command.nearestcarcouplingincrease` | float |  |  | to | button | no |
| `command.nearestcarcouplingdisconnect` | float |  |  | to | button | no |
| `command.nearestcarcoupleradapterattach` | float |  |  | to | button | no |
| `command.nearestcarcoupleradapterremove` | float |  |  | to | button | no |
| `command.occupiedcarcouplingdisconnect` | float |  |  | to | button | no |
| `command.occupiedcarcouplingdisconnectback` | float |  |  | to | button | no |
| `command.doortoggleleft` | float |  |  | to | button | yes |
| `command.doortoggleright` | float |  |  | to | button | yes |
| `command.doorpermitleft` | float |  |  | to | button | yes |
| `command.doorpermitright` | float |  |  | to | button | yes |
| `command.doorpermitpresetactivatenext` | float |  |  | to | button | yes |
| `command.doorpermitpresetactivateprevious` | float |  |  | to | button | yes |
| `command.dooropenleft` | float |  |  | to | button | yes |
| `command.dooropenright` | float |  |  | to | button | yes |
| `command.dooropenall` | float |  |  | to | button | yes |
| `command.doorcloseleft` | float |  |  | to | button | yes |
| `command.doorcloseright` | float |  |  | to | button | yes |
| `command.doorcloseall` | float |  |  | to | button | yes |
| `command.doorsteptoggle` | float |  |  | to | button | yes |
| `command.doormodetoggle` | float |  |  | to | button | yes |
| `command.mirrorstoggle` | float |  |  | to | button | yes |
| `command.departureannounce` | float |  |  | to | button | yes |
| `command.doorlocktoggle` | float |  |  | to | button | yes |
| `command.pantographcompressorvalvetoggle` | float |  |  | to | button | yes |
| `command.pantographcompressorvalveenable` | float |  |  | to | button | yes |
| `command.pantographcompressorvalvedisable` | float |  |  | to | button | yes |
| `command.pantographcompressoractivate` | float |  |  | to | button | yes |
| `command.pantographtogglefront` | float |  |  | to | button | yes |
| `command.pantographtogglerear` | float |  |  | to | button | yes |
| `command.pantographraisefront` | float |  |  | to | button | yes |
| `command.pantographraiserear` | float |  |  | to | button | yes |
| `command.pantographlowerfront` | float |  |  | to | button | yes |
| `command.pantographlowerrear` | float |  |  | to | button | yes |
| `command.pantographlowerall` | float |  |  | to | button | yes |
| `command.pantographselectnext` | float |  |  | to | button | yes |
| `command.pantographselectprevious` | float |  |  | to | button | yes |
| `command.pantographtoggleselected` | float |  |  | to | button | yes |
| `command.pantographraiseselected` | float |  |  | to | button | yes |
| `command.pantographlowerselected` | float |  |  | to | button | yes |
| `command.pantographvalvesupdate` | float |  |  | to | button | yes |
| `command.pantographvalvesoff` | float |  |  | to | button | yes |
| `command.heatingtoggle` | float |  |  | to | button | yes |
| `command.heatingenable` | float |  |  | to | button | yes |
| `command.heatingdisable` | float |  |  | to | button | yes |
| `command.lightspresetactivatenext` | float |  |  | to | button | yes |
| `command.lightspresetactivateprevious` | float |  |  | to | button | yes |
| `command.headlighttoggleleft` | float |  |  | to | button | yes |
| `command.headlightenableleft` | float |  |  | to | button | yes |
| `command.headlightdisableleft` | float |  |  | to | button | yes |
| `command.headlighttoggleright` | float |  |  | to | button | yes |
| `command.headlightenableright` | float |  |  | to | button | yes |
| `command.headlightdisableright` | float |  |  | to | button | yes |
| `command.headlighttoggleupper` | float |  |  | to | button | yes |
| `command.headlightenableupper` | float |  |  | to | button | yes |
| `command.headlightdisableupper` | float |  |  | to | button | yes |
| `command.redmarkertoggleleft` | float |  |  | to | button | yes |
| `command.redmarkerenableleft` | float |  |  | to | button | yes |
| `command.redmarkerdisableleft` | float |  |  | to | button | yes |
| `command.redmarkertoggleright` | float |  |  | to | button | yes |
| `command.redmarkerenableright` | float |  |  | to | button | yes |
| `command.redmarkerdisableright` | float |  |  | to | button | yes |
| `command.headlighttogglerearleft` | float |  |  | to | button | yes |
| `command.headlightenablerearleft` | float |  |  | to | button | yes |
| `command.headlightdisablerearleft` | float |  |  | to | button | yes |
| `command.headlighttogglerearright` | float |  |  | to | button | yes |
| `command.headlightenablerearright` | float |  |  | to | button | yes |
| `command.headlightdisablerearright` | float |  |  | to | button | yes |
| `command.headlighttogglerearupper` | float |  |  | to | button | yes |
| `command.headlightenablerearupper` | float |  |  | to | button | yes |
| `command.headlightdisablerearupper` | float |  |  | to | button | yes |
| `command.redmarkertogglerearleft` | float |  |  | to | button | yes |
| `command.redmarkerenablerearleft` | float |  |  | to | button | yes |
| `command.redmarkerdisablerearleft` | float |  |  | to | button | yes |
| `command.redmarkertogglerearright` | float |  |  | to | button | yes |
| `command.redmarkerenablerearright` | float |  |  | to | button | yes |
| `command.redmarkerdisablerearright` | float |  |  | to | button | yes |
| `command.redmarkerstoggle` | float |  |  | to | button | yes |
| `command.endsignalstoggle` | float |  |  | to | button | yes |
| `command.headlightsdimtoggle` | float |  |  | to | button | yes |
| `command.headlightsdimenable` | float |  |  | to | button | yes |
| `command.headlightsdimdisable` | float |  |  | to | button | yes |
| `command.motorconnectorsopen` | float |  |  | to | button | yes |
| `command.motorconnectorsclose` | float |  |  | to | button | yes |
| `command.motordisconnect` | float |  |  | to | button | yes |
| `command.interiorlighttoggle` | float |  |  | to | button | yes |
| `command.interiorlightenable` | float |  |  | to | button | yes |
| `command.interiorlightdisable` | float |  |  | to | button | yes |
| `command.interiorlightdimtoggle` | float |  |  | to | button | yes |
| `command.interiorlightdimenable` | float |  |  | to | button | yes |
| `command.interiorlightdimdisable` | float |  |  | to | button | yes |
| `command.compartmentlightstoggle` | float |  |  | to | button | yes |
| `command.compartmentlightsenable` | float |  |  | to | button | yes |
| `command.compartmentlightsdisable` | float |  |  | to | button | yes |
| `command.instrumentlighttoggle` | float |  |  | to | button | yes |
| `command.instrumentlightenable` | float |  |  | to | button | yes |
| `command.instrumentlightdisable` | float |  |  | to | button | yes |
| `command.dashboardlighttoggle` | float |  |  | to | button | yes |
| `command.dashboardlightenable` | float |  |  | to | button | yes |
| `command.dashboardlightdisable` | float |  |  | to | button | yes |
| `command.timetablelighttoggle` | float |  |  | to | button | yes |
| `command.timetablelightenable` | float |  |  | to | button | yes |
| `command.timetablelightdisable` | float |  |  | to | button | yes |
| `command.generictoggle0` | float |  |  | to | button | yes |
| `command.generictoggle1` | float |  |  | to | button | yes |
| `command.generictoggle2` | float |  |  | to | button | yes |
| `command.generictoggle3` | float |  |  | to | button | yes |
| `command.generictoggle4` | float |  |  | to | button | yes |
| `command.generictoggle5` | float |  |  | to | button | yes |
| `command.generictoggle6` | float |  |  | to | button | yes |
| `command.generictoggle7` | float |  |  | to | button | yes |
| `command.generictoggle8` | float |  |  | to | button | yes |
| `command.generictoggle9` | float |  |  | to | button | yes |
| `command.generictoggle10` | float |  |  | to | button | yes |
| `command.generictoggle11` | float |  |  | to | button | yes |
| `command.generictoggle12` | float |  |  | to | button | yes |
| `command.generictoggle13` | float |  |  | to | button | yes |
| `command.generictoggle14` | float |  |  | to | button | yes |
| `command.generictoggle15` | float |  |  | to | button | yes |
| `command.generictoggle16` | float |  |  | to | button | yes |
| `command.generictoggle17` | float |  |  | to | button | yes |
| `command.generictoggle18` | float |  |  | to | button | yes |
| `command.generictoggle19` | float |  |  | to | button | yes |
| `command.generictoggle20` | float |  |  | to | button | yes |
| `command.generictoggle21` | float |  |  | to | button | yes |
| `command.generictoggle22` | float |  |  | to | button | yes |
| `command.generictoggle23` | float |  |  | to | button | yes |
| `command.generictoggle24` | float |  |  | to | button | yes |
| `command.generictoggle25` | float |  |  | to | button | yes |
| `command.generictoggle26` | float |  |  | to | button | yes |
| `command.generictoggle27` | float |  |  | to | button | yes |
| `command.generictoggle28` | float |  |  | to | button | yes |
| `command.generictoggle29` | float |  |  | to | button | yes |
| `command.batterytoggle` | float |  |  | to | button | yes |
| `command.batteryenable` | float |  |  | to | button | yes |
| `command.batterydisable` | float |  |  | to | button | yes |
| `command.cabactivationtoggle` | float |  |  | to | button | yes |
| `command.cabactivationenable` | float |  |  | to | button | yes |
| `command.cabactivationdisable` | float |  |  | to | button | yes |
| `command.motorblowerstogglefront` | float |  |  | to | button | yes |
| `command.motorblowerstogglerear` | float |  |  | to | button | yes |
| `command.motorblowersdisableall` | float |  |  | to | button | yes |
| `command.coolingfanstoggle` | float |  |  | to | button | yes |
| `command.tempomattoggle` | float |  |  | to | button | yes |
| `command.springbraketoggle` | float |  |  | to | button | yes |
| `command.springbrakeenable` | float |  |  | to | button | yes |
| `command.springbrakedisable` | float |  |  | to | button | yes |
| `command.springbrakeshutofftoggle` | float |  |  | to | button | yes |
| `command.springbrakeshutoffenable` | float |  |  | to | button | yes |
| `command.springbrakeshutoffdisable` | float |  |  | to | button | yes |
| `command.springbrakerelease` | float |  |  | to | button | yes |
| `command.distancecounteractivate` | float |  |  | to | button | yes |
| `command.speedcontrolincrease` | float |  |  | to | button | yes |
| `command.speedcontroldecrease` | float |  |  | to | button | yes |
| `command.speedcontrolpowerincrease` | float |  |  | to | button | yes |
| `command.speedcontrolpowerdecrease` | float |  |  | to | button | yes |
| `command.speedcontrolbutton0` | float |  |  | to | button | yes |
| `command.speedcontrolbutton1` | float |  |  | to | button | yes |
| `command.speedcontrolbutton2` | float |  |  | to | button | yes |
| `command.speedcontrolbutton3` | float |  |  | to | button | yes |
| `command.speedcontrolbutton4` | float |  |  | to | button | yes |
| `command.speedcontrolbutton5` | float |  |  | to | button | yes |
| `command.speedcontrolbutton6` | float |  |  | to | button | yes |
| `command.speedcontrolbutton7` | float |  |  | to | button | yes |
| `command.speedcontrolbutton8` | float |  |  | to | button | yes |
| `command.speedcontrolbutton9` | float |  |  | to | button | yes |
| `command.inverterenable1` | float |  |  | to | button | yes |
| `command.inverterenable2` | float |  |  | to | button | yes |
| `command.inverterenable3` | float |  |  | to | button | yes |
| `command.inverterenable4` | float |  |  | to | button | yes |
| `command.inverterenable5` | float |  |  | to | button | yes |
| `command.inverterenable6` | float |  |  | to | button | yes |
| `command.inverterenable7` | float |  |  | to | button | yes |
| `command.inverterenable8` | float |  |  | to | button | yes |
| `command.inverterenable9` | float |  |  | to | button | yes |
| `command.inverterenable10` | float |  |  | to | button | yes |
| `command.inverterenable11` | float |  |  | to | button | yes |
| `command.inverterenable12` | float |  |  | to | button | yes |
| `command.inverterdisable1` | float |  |  | to | button | yes |
| `command.inverterdisable2` | float |  |  | to | button | yes |
| `command.inverterdisable3` | float |  |  | to | button | yes |
| `command.inverterdisable4` | float |  |  | to | button | yes |
| `command.inverterdisable5` | float |  |  | to | button | yes |
| `command.inverterdisable6` | float |  |  | to | button | yes |
| `command.inverterdisable7` | float |  |  | to | button | yes |
| `command.inverterdisable8` | float |  |  | to | button | yes |
| `command.inverterdisable9` | float |  |  | to | button | yes |
| `command.inverterdisable10` | float |  |  | to | button | yes |
| `command.inverterdisable11` | float |  |  | to | button | yes |
| `command.inverterdisable12` | float |  |  | to | button | yes |
| `command.invertertoggle1` | float |  |  | to | button | yes |
| `command.invertertoggle2` | float |  |  | to | button | yes |
| `command.invertertoggle3` | float |  |  | to | button | yes |
| `command.invertertoggle4` | float |  |  | to | button | yes |
| `command.invertertoggle5` | float |  |  | to | button | yes |
| `command.invertertoggle6` | float |  |  | to | button | yes |
| `command.invertertoggle7` | float |  |  | to | button | yes |
| `command.invertertoggle8` | float |  |  | to | button | yes |
| `command.invertertoggle9` | float |  |  | to | button | yes |
| `command.invertertoggle10` | float |  |  | to | button | yes |
| `command.invertertoggle11` | float |  |  | to | button | yes |
| `command.invertertoggle12` | float |  |  | to | button | yes |
| `command.globalradiostop` | float |  |  | to | button | no |
| `command.timejump` | float |  |  | to | button | no |
| `command.timejumplarge` | float |  |  | to | button | no |
| `command.timejumpsmall` | float |  |  | to | button | no |
| `command.setdatetime` | float |  |  | to | button | no |
| `command.setweather` | float |  |  | to | button | no |
| `command.settemperature` | float |  |  | to | button | no |
| `command.vehiclemoveforwards` | float |  |  | to | button | no |
| `command.vehiclemovebackwards` | float |  |  | to | button | no |
| `command.vehicleboost` | float |  |  | to | button | no |
| `command.debugtoggle` | float |  |  | to | button | no |
| `command.focuspauseset` | float |  |  | to | button | no |
| `command.pausetoggle` | float |  |  | to | button | no |
| `command.entervehicle` | float |  |  | to | button | no |
| `command.resetconsist` | float |  |  | to | button | no |
| `command.fillcompressor` | float |  |  | to | button | no |
| `command.consistreleaser` | float |  |  | to | button | no |
| `command.queueevent` | float |  |  | to | button | no |
| `command.setlight` | float |  |  | to | button | no |
| `command.insertmodel` | float |  |  | to | button | no |
| `command.deletemodel` | float |  |  | to | button | no |
| `command.trainsetmove` | float |  |  | to | button | no |
| `command.consistteleport` | float |  |  | to | button | no |
| `command.pullalarmchain` | float |  |  | to | button | no |
| `command.sendaicommand` | float |  |  | to | button | no |
| `command.spawntrainset` | float |  |  | to | button | no |
| `command.destroytrainset` | float |  |  | to | button | no |
| `command.quitsimulation` | float |  |  | to | button | no |
| `command.wiperswitchincrease` | float |  |  | to | button | yes |
| `command.wiperswitchdecrease` | float |  |  | to | button | yes |
| `command.wiper1switchincrease` | float |  |  | to | button | yes |
| `command.wiper2switchincrease` | float |  |  | to | button | yes |
| `command.wiper3switchincrease` | float |  |  | to | button | yes |
| `command.wiper4switchincrease` | float |  |  | to | button | yes |
| `command.wiper1switchdecrease` | float |  |  | to | button | yes |
| `command.wiper2switchdecrease` | float |  |  | to | button | yes |
| `command.wiper3switchdecrease` | float |  |  | to | button | yes |
| `command.wiper4switchdecrease` | float |  |  | to | button | yes |
| `command.wiper1cutofftoggle` | float |  |  | to | button | yes |
| `command.wiper2cutofftoggle` | float |  |  | to | button | yes |
| `command.wiper3cutofftoggle` | float |  |  | to | button | yes |
| `command.wiper4cutofftoggle` | float |  |  | to | button | yes |
| `command.wiper1handle` | float |  |  | to | button | yes |
| `command.wiper2handle` | float |  |  | to | button | yes |
| `command.wiper3handle` | float |  |  | to | button | yes |
| `command.wiper4handle` | float |  |  | to | button | yes |
| `command.wiper1handleset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper2handleset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper3handleset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper4handleset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper1reducerincrease` | float |  |  | to | button | yes |
| `command.wiper2reducerincrease` | float |  |  | to | button | yes |
| `command.wiper3reducerincrease` | float |  |  | to | button | yes |
| `command.wiper4reducerincrease` | float |  |  | to | button | yes |
| `command.wiper1reducerdecrease` | float |  |  | to | button | yes |
| `command.wiper2reducerdecrease` | float |  |  | to | button | yes |
| `command.wiper3reducerdecrease` | float |  |  | to | button | yes |
| `command.wiper4reducerdecrease` | float |  |  | to | button | yes |
| `command.wiper1reducerset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper2reducerset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper3reducerset` | float |  | 0 to 1 | to | value | yes |
| `command.wiper4reducerset` | float |  | 0 to 1 | to | value | yes |
| `command.lightsset` | float |  |  | to | button | no |
| `command.fmradiotoggle` | float |  |  | to | button | yes |
| `command.fmradiovolumeincrease` | float |  |  | to | button | yes |
| `command.fmradiovolumedecrease` | float |  |  | to | button | yes |
| `command.fmradiovolumeset` | float |  | 0 to 1 | to | value | yes |
| `command.fmradiotuneincrease` | float |  |  | to | button | yes |
| `command.fmradiotunedecrease` | float |  |  | to | button | yes |
| `command.fmradiotuneset` | float |  | 87.5 to 108 | to | value | yes |
| `command.oilfuelpumptoggle` | float |  |  | to | button | yes |
| `command.linebreakertoggleb` | float |  |  | to | button | yes |
| `command.linebreakeropenb` | float |  |  | to | button | yes |
| `command.linebreakercloseb` | float |  |  | to | button | yes |
| `command.linebreakertogglec` | float |  |  | to | button | yes |
| `command.linebreakeropenc` | float |  |  | to | button | yes |
| `command.linebreakerclosec` | float |  |  | to | button | yes |
| `command.repaircoupler` | float |  |  | to | button | no |
| `command.genericset0` | float |  | 0 to 1 | to | value | yes |
| `command.genericset1` | float |  | 0 to 1 | to | value | yes |
| `command.genericset2` | float |  | 0 to 1 | to | value | yes |
| `command.genericset3` | float |  | 0 to 1 | to | value | yes |
| `command.genericset4` | float |  | 0 to 1 | to | value | yes |
| `command.genericset5` | float |  | 0 to 1 | to | value | yes |
| `command.genericset6` | float |  | 0 to 1 | to | value | yes |
| `command.genericset7` | float |  | 0 to 1 | to | value | yes |
| `command.genericset8` | float |  | 0 to 1 | to | value | yes |
| `command.genericset9` | float |  | 0 to 1 | to | value | yes |
| `command.genericset10` | float |  | 0 to 1 | to | value | yes |
| `command.genericset11` | float |  | 0 to 1 | to | value | yes |
| `command.genericset12` | float |  | 0 to 1 | to | value | yes |
| `command.genericset13` | float |  | 0 to 1 | to | value | yes |
| `command.genericset14` | float |  | 0 to 1 | to | value | yes |
| `command.genericset15` | float |  | 0 to 1 | to | value | yes |
| `command.genericset16` | float |  | 0 to 1 | to | value | yes |
| `command.genericset17` | float |  | 0 to 1 | to | value | yes |
| `command.genericset18` | float |  | 0 to 1 | to | value | yes |
| `command.genericset19` | float |  | 0 to 1 | to | value | yes |
| `command.genericset20` | float |  | 0 to 1 | to | value | yes |
| `command.genericset21` | float |  | 0 to 1 | to | value | yes |
| `command.genericset22` | float |  | 0 to 1 | to | value | yes |
| `command.genericset23` | float |  | 0 to 1 | to | value | yes |
| `command.genericset24` | float |  | 0 to 1 | to | value | yes |
| `command.genericset25` | float |  | 0 to 1 | to | value | yes |
| `command.genericset26` | float |  | 0 to 1 | to | value | yes |
| `command.genericset27` | float |  | 0 to 1 | to | value | yes |
| `command.genericset28` | float |  | 0 to 1 | to | value | yes |
| `command.genericset29` | float |  | 0 to 1 | to | value | yes |
| `command.tractionmodetoggle` | float |  |  | to | button | yes |
| `command.tractionmodecatenary` | float |  |  | to | button | yes |
| `command.tractionmodegenset` | float |  |  | to | button | yes |
| `command.gensettoggle` | float |  |  | to | button | yes |
| `command.gensetenable` | float |  |  | to | button | yes |
| `command.gensetdisable` | float |  |  | to | button | yes |
| `command.flashlighttoggle` | float |  |  | to | button | no |
| `command.snapshotsave` | float |  |  | to | button | no |
| `command.etcsdmi` | float |  |  | to | button | no |
| `command.emergencymotorstoggle` | float |  |  | to | button | yes |
| `command.emergencyexcitationtoggle` | float |  |  | to | button | yes |
| `command.coolingautomatictoggle` | float |  |  | to | button | yes |
| `command.watershutterstoggle` | float |  |  | to | button | yes |
| `command.oilshutterstoggle` | float |  |  | to | button | yes |
| `command.radiatorfantoggle` | float |  |  | to | button | yes |
| `command.tempomatdisable` | float |  |  | to | button | yes |
| `command.eventkey0` | float |  |  | to | button | no |
| `command.eventkey1` | float |  |  | to | button | no |
| `command.eventkey2` | float |  |  | to | button | no |
| `command.eventkey3` | float |  |  | to | button | no |
| `command.eventkey4` | float |  |  | to | button | no |
| `command.eventkey5` | float |  |  | to | button | no |
| `command.eventkey6` | float |  |  | to | button | no |
| `command.eventkey7` | float |  |  | to | button | no |
| `command.eventkey8` | float |  |  | to | button | no |
| `command.eventkey9` | float |  |  | to | button | no |
| `command.blindset` | float |  |  | to | button | no |
| `command.blindroll` | float |  |  | to | button | no |
| `command.controllerpoweroff` | float |  |  | to | button | no |
| `command.mastercontrollersetpercent` | float |  | 0 to 1 | to | value | no |
