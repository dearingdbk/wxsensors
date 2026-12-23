# Weather scenario data sets for the wxsensors emulators

Each folder is one weather event: `README.md` (what it tests, run time, timeline with expected behaviour) and `data_files/` with one file per emulator (wind, rh_temp, ptb330, pres_weather, ceilometer, tss928, ice, rain). No BTD-300 files. The DSP8100 reads the PTB-330 file.

## Scenarios

| Folder | Description | Run time |
|---|---|---|
| `WIND_Gust_Criteria_Ladder` | Gust reporting criteria (5 base/peak pairs) | 65 min |
| `WIND_Light_Variable_Calm` | Calm, light winds and VRB wind | 60 min |
| `WIND_Variable_Direction_Ranges` | Variable wind direction group (dndndnVdxdxdx) | 108 min |
| `HURRICANE_Over100KT_Winds` | Winds above 100 KT in a tropical-cyclone style event | 26 min |
| `FRONT_Wind_Shift_SPECI` | Wind shift SPECI criteria (with controls) | 184 min |
| `WIND_Mean_Rise_and_UserGust_SPECI` | Mean-speed rise and user-defined gust SPECI | 119 min |
| `WIND_Direction_Sweep_Crosswind` | Direction sweep in 30 deg steps for runway crosswind and magnetic variation | 42 min |
| `WIND_QC_Jump_and_Sampling` | Wind jump QC and valid-sample percentage | 62 min |
| `QC_Stuck_Sensors_75min` | Stuck-sensor QC for wind, temperature, humidity, pressure and visibility | 75 min |
| `VIS_Reportable_Increments_Ladder` | Visibility reporting increments from 0 to 25 SM | 123 min |
| `RVR_Dense_Fog_Day_Ladder_Tendency` | RVR ladder, tendency and variability (day) | 138 min |
| `RVR_Dense_Fog_Night_Ladder` | RVR ladder (night, low background luminance) | 66 min |
| `RAIN_Intensity_Ladder` | Rain intensity classes from the tipping bucket, with cross-checks | 103 min |
| `RAIN_Accumulation_Rollover_999_99` | AtmosVUE accumulation rolling over from 999.99 mm to zero | 45 min |
| `DRIZZLE_Intensity_Visibility` | Drizzle intensity vs visibility rules | 46 min |
| `SNOW_PelletsGrains_Intensity` | Snow, snow grains and ice pellets vs visibility | 79 min |
| `PWX_Obstruction_Consistency_HZ_BR_FG_FZFG` | HZ / BR / FG / FZFG cross-reference rules | 147 min |
| `FOG_Radiation_Fog_Formation_Clearing` | Radiation fog from clear night to morning clearing | 254 min |
| `TSRA_Heavy_Thunderstorm_Passage` | Heavy thunderstorm with rain, gusts and outflow (+TSRA) | 133 min |
| `LIGHTNING_Range_Ring_Cases` | Lightning range rings and direction (dry thunderstorm) | 152 min |
| `FREEZING_Precip_Matrix_T_le_0C` | Freezing-precipitation matrix at T = -3 C | 113 min |
| `FREEZING_Precip_Matrix_T_gt_0C` | Freezing-precipitation matrix at T = +0.4 C (wet-bulb below 0) | 89 min |
| `SKY_Cloud_Height_Increments` | Cloud base height reporting increments | 175 min |
| `SKY_Coverage_Summation_FEW_to_OVC` | Sky cover from cloud-hit fraction, single and multiple layers | 210 min |
| `SKY_Ceiling_SPECI_and_VV` | Ceiling SPECI thresholds and vertical visibility | 120 min |
| `SKY_Persistence_13hr_Stuck_Ceilometer` | 13-hour constant ceilometer layer (stuck-sensor test) | 780 min |
| `TEMP_Rounding_Ladder` | Temperature rounding and format (24 values) | 106 min |
| `DEWPOINT_Rounding_Ladder` | Dew-point rounding (24 values) | 110 min |
| `TEMP_ZeroCrossing_Down_Up` | Temperature crossing zero | 56 min |
| `TEMP_DewPoint_MixedSign_Pairs` | Mixed-sign temperature / dew-point pairs | 84 min |
| `TEMP_TdGreaterThanT_Suppression` | Dew point above temperature | 91 min |
| `TEMP_SPECI_Rise_from_20C` | Temperature SPECI: +5 C rise from >= 20 C | 91 min |
| `TEMP_SPECI_Fall_to_2C_and_Boundaries` | Temperature SPECI: fall to 2 C or below, plus raw-value boundaries | 157 min |
| `TEMP_Averaging_Step_and_Ramp` | Temperature averaging response (step and ramp) | 61 min |
| `QC_Jump_Temp_RH_Pressure` | Jump QC for temperature, humidity and pressure | 100 min |
| `COLD_FRONT_Passage_Showers_Gusts` | Cold front passage (realistic all-sensor event) | 243 min |
| `GENERIC_Fair_Weather_Baseline` | Quiet fair weather (filler for sensors not under test) | 60 min |

## Emulator arguments

```
windobserver75 data_files/wind.txt   ...      (4 Hz stream)
rh_temp         data_files/rh_temp.txt
ptb330 / dsp8100 data_files/ptb330.txt
pres_weather    data_files/pres_weather.txt
ceilometer      data_files/ceilometer.txt
tss928          data_files/tss928.txt
ice             data_files/ice.txt
rain (cs700h)   data_files/rain.txt
```

## Assumptions to check

1. **Gust case 12 KT / peak 20 KT.** The bench sheet marks it "nil gust", but the stated rule (peak > 15 KT and >= 5 KT above the 2-min mean) would give a gust (20 >= 17). The data follows the sheet recipe; confirm the intended result.
2. **AtmosVUE 30 SYNOP/METAR codes** follow manual Tables C-1 and C-2: RA 61/62/63, DZ 51/52/53, SN 71/72/73, PL 74/75/76 (-PL/PL/+PL), HZ 4 (5 below 1 km), BR 10, FG and FZFG 30 (35 for the rime case), UP 41, NSW 0. Intensity (slight/moderate/heavy) in the SYNOP code follows the METAR qualifier (Table C-2 note 4 allows - and + on DZ, RA, SN and PL). SG has no qualifier. Light freezing cases use -FZDZ 54 and -FZRA 64 (the FZ descriptor with an intensity qualifier is my reading of notes 3 and 4). The sensor can also output FZBR, FZFG, FZDZ and FZRA itself (Table C-2 note 3), so the freezing codes -FZDZ 54, -FZRA 64, FZBR 10 and FZFG 30 are used where a scenario has the sensor report them.
3. **Dew point formula** is Sonntag/Magnus over water; the AWOS formula is not known to me.
4. **RVR** uses visibility = RVR in feet x 0.3048 (the AWOS luminance/RVR transform is not known).
5. **TSS-928 ring boundaries** follow the program header: OVHD 0-5 NM, NEAR 5-15 NM, DIST 15-30 NM. The AWOS 6 mi (TS) and 10 mi (VCTS) limits do not line up exactly with these rings. The CLOUD column is 0 throughout.
6. **Ice detector** rows use phase 2 (freezing rain) at 6 mm/h to make the probe frequency fall; the emulator never clears ice itself, so ICE cases run last in the matrix scenarios and the AWOS must send the de-ice command (Z3) to clear it.
7. **Ceilometer** lines copy the format of your sample files (alarm word 8000 when a layer is detected, 0000 otherwise). Cloud cover comes from the share of samples with a hit, as the sensor does not report oktas.
8. **Temperature/humidity jump limits** are applied as steps between consecutive samples; the bench sheet does not state the time base.

## Bench items that need a bench action, not a data file

- Missing temperature or dew point (T MISG / DP MISG), missing visibility, wind or sky sensor (U/S): stop the matching emulator for the time the checklist asks.
- Missing present-weather sensor rows in Table 2: stop the pres_weather emulator during the ICE case.
- Temperature/humidity/pressure sample-count QC (< 66% valid): no invalid-sample code is defined for the HC2A/PTB-330 emulators, so only the wind (status 04) version is supplied.
- User-defined SPECI thresholds other than those in the README of each scenario depend on your AWOS configuration.
