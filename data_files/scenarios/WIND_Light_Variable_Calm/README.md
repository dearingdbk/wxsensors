# WIND_Light_Variable_Calm

**Calm, light winds and VRB wind**

Steady winds around the 2 KT calm threshold, then light winds with a swinging direction.

## Run time

Run all sensor emulators together for **1:00 (60 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Winds < 2 KT report as 00000KT
- 2 and 3 KT with >= 60 deg variation over 10 min report VRB02KT / VRB03KT
- Higher speed with a >= 180 deg swing reports VRBffKT

**Bench checklist reference:** Wind: calm / variable wind format

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 14400 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 360 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 360 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 240 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 120 | one line per 30 s |
| TSS-928 | `tss928.txt` | 360 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 60 | one row per minute |
| CS700H rain | `rain.txt` | 60 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 4 min | Steady 0.0 KT | 00000KT |
| 0:04 | 4 min | Steady 1.0 KT | 00000KT |
| 0:08 | 4 min | Steady 1.9 KT | 00000KT |
| 0:12 | 4 min | Steady 2.0 KT | 02 KT, direction 200 |
| 0:16 | 4 min | Steady 2.9 KT | 03 KT, direction 200 |
| 0:20 | 4 min | Steady 3.0 KT | 03 KT, direction 200 |
| 0:24 | 12 min | 2 KT, direction swings 180 deg | VRB02KT |
| 0:36 | 12 min | 3 KT, direction swings 180 deg | VRB03KT |
| 0:48 | 12 min | 8 KT, direction swings 200 deg | VRB08KT |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
