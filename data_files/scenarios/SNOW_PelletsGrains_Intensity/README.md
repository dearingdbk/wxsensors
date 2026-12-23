# SNOW_PelletsGrains_Intensity

**Snow, snow grains and ice pellets vs visibility**

Snow at three intensities with visibility rules, snow with mismatched visibility, snow grains and ice pellets.

## Run time

Run all sensor emulators together for **1:19 (79 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Moderate/heavy SN, SG, PL need VIS <= 1/2 SM
- Light SN and light PL at higher VIS (intensity qualifiers - and + are allowed on DZ, RA, SN and PL)
- Snow with ice detector at T > 0 is a wet-snow false-alarm check (see FREEZING_ scenarios for the full matrix)

**Bench checklist reference:** Present weather: SN/SG/PL

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 18960 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 474 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 474 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 316 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 158 | one line per 30 s |
| TSS-928 | `tss928.txt` | 474 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 79 | one row per minute |
| CS700H rain | `rain.txt` | 79 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Dry cold |  |
| 0:05 | 8 min | -SN, VIS 3000 m | -SN |
| 0:13 | 8 min | SN, VIS 700 m | SN |
| 0:21 | 8 min | +SN, VIS 300 m | +SN |
| 0:29 | 8 min | SN with VIS 4000 m (inconsistent) | moderate SN with VIS > 1/2 SM: check AWOS handling |
| 0:37 | 8 min | SG, VIS 600 m | SG |
| 0:45 | 10 min | -PL, VIS 3000 m (ramp 2 min) | -PL |
| 0:55 | 8 min | PL, VIS 600 m | PL |
| 1:03 | 8 min | +PL, VIS 300 m | +PL |
| 1:11 | 8 min | Cessation | SPECI, nil weather |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
