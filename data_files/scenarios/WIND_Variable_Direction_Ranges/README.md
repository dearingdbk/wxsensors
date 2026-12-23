# WIND_Variable_Direction_Ranges

**Variable wind direction group (dndndnVdxdxdx)**

Constant 15 KT wind whose direction swings through increasing ranges (triangle wave, 4 min period).

## Run time

Run all sensor emulators together for **1:48 (108 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- < 60 deg: no variable group
- >= 60 and < 180 deg over 10 min: variable group dndndnVdxdxdx
- >= 180 deg: VRB15KT

**Bench checklist reference:** Wind: variable wind format

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 25920 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 648 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 648 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 432 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 216 | one line per 30 s |
| TSS-928 | `tss928.txt` | 648 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 108 | one row per minute |
| CS700H rain | `rain.txt` | 108 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 12 min | 15 KT, mean 250, swing 30 deg | no variable group |
| 0:12 | 12 min | 15 KT, mean 250, swing 50 deg | no variable group |
| 0:24 | 12 min | 15 KT, mean 250, swing 59 deg | no variable group |
| 0:36 | 12 min | 15 KT, mean 250, swing 60 deg | variable group 220 V 280 |
| 0:48 | 12 min | 15 KT, mean 250, swing 100 deg | variable group 200 V 300 |
| 1:00 | 12 min | 15 KT, mean 250, swing 120 deg | variable group 190 V 310 |
| 1:12 | 12 min | 15 KT, mean 250, swing 179 deg | variable group 161 V 339 |
| 1:24 | 12 min | 15 KT, mean 250, swing 180 deg | VRB15KT |
| 1:36 | 12 min | 15 KT, mean 250, swing 270 deg | VRB15KT |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
