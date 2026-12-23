# FRONT_Wind_Shift_SPECI

**Wind shift SPECI criteria (with controls)**

A real shift (55 deg with +11 KT inside 8 min), then two controls that must not trigger: 40 deg / +9 KT and 60 deg / +6 KT.

## Run time

Run all sensor emulators together for **3:04 (184 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- SPECI for >= 45 deg shift within 15 min with a 10 KT change by the end of the shift
- No SPECI for 40 deg shift (+9 KT) or for 60 deg shift with only +6 KT

**Bench checklist reference:** Wind: SPECI criteria

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 44160 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 1104 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 1104 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 736 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 368 | one line per 30 s |
| TSS-928 | `tss928.txt` | 1104 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 184 | one row per minute |
| CS700H rain | `rain.txt` | 184 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 15 min | Settle 250 deg / 8 KT |  |
| 0:15 | 23 min | Shift to 305 deg / 19 KT over 8 min (ramp 8 min) | SPECI (wind shift) |
| 0:38 | 35 min | Recover to 250 deg / 8 KT slowly (ramp 20 min) | (recovery, any SPECI here is not under test) |
| 1:13 | 23 min | Control A: 40 deg shift, +9 KT (ramp 8 min) | no wind-shift SPECI |
| 1:36 | 35 min | Recover (ramp 20 min) |  |
| 2:11 | 23 min | Control B: 60 deg shift, +6 KT (ramp 8 min) | no wind-shift SPECI |
| 2:34 | 30 min | Recover (ramp 20 min) |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
