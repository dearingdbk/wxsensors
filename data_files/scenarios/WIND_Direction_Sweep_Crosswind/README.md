# WIND_Direction_Sweep_Crosswind

**Direction sweep in 30 deg steps for runway crosswind and magnetic variation**

20 KT wind stepped through 360 deg in 30 deg steps, then 5 KT and 35 KT beam wind.

## Run time

Run all sensor emulators together for **42 min (42 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Reported direction vs configured magnetic variation
- Crosswind component against the configured runway heading
- Correct 000/360 handling

**Bench checklist reference:** Wind: magnetic variation / crosswind

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 10080 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 252 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 252 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 168 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 84 | one line per 30 s |
| TSS-928 | `tss928.txt` | 252 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 42 | one row per minute |
| CS700H rain | `rain.txt` | 42 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 3 min | Direction 000, 20 KT | dir 000 (mag. var. applied) |
| 0:03 | 3 min | Direction 030, 20 KT | dir 030 (mag. var. applied) |
| 0:06 | 3 min | Direction 060, 20 KT | dir 060 (mag. var. applied) |
| 0:09 | 3 min | Direction 090, 20 KT | dir 090 (mag. var. applied) |
| 0:12 | 3 min | Direction 120, 20 KT | dir 120 (mag. var. applied) |
| 0:15 | 3 min | Direction 150, 20 KT | dir 150 (mag. var. applied) |
| 0:18 | 3 min | Direction 180, 20 KT | dir 180 (mag. var. applied) |
| 0:21 | 3 min | Direction 210, 20 KT | dir 210 (mag. var. applied) |
| 0:24 | 3 min | Direction 240, 20 KT | dir 240 (mag. var. applied) |
| 0:27 | 3 min | Direction 270, 20 KT | dir 270 (mag. var. applied) |
| 0:30 | 3 min | Direction 300, 20 KT | dir 300 (mag. var. applied) |
| 0:33 | 3 min | Direction 330, 20 KT | dir 330 (mag. var. applied) |
| 0:36 | 3 min | Beam wind 5 KT, 090 |  |
| 0:39 | 3 min | Beam wind 35 KT, 090 |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
