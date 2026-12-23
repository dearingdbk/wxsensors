# WIND_Mean_Rise_and_UserGust_SPECI

**Mean-speed rise and user-defined gust SPECI**

2-min mean +11 KT (trigger) and +9 KT (control); then gust peaks of 26 KT and 24 KT against a 25 KT user threshold.

## Run time

Run all sensor emulators together for **1:59 (119 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- SPECI when 2-min mean rises by 10 KT or more
- User-defined gust threshold (assumed 25 KT here; adjust to your AWOS config)

**Bench checklist reference:** Wind: SPECI criteria

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 28560 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 714 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 714 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 476 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 238 | one line per 30 s |
| TSS-928 | `tss928.txt` | 714 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 119 | one row per minute |
| CS700H rain | `rain.txt` | 119 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 15 min | Settle 8 KT |  |
| 0:15 | 18 min | Mean +11 KT over 3 min (ramp 3 min) | SPECI (mean +10 KT) |
| 0:33 | 25 min | Back to 8 KT (ramp 15 min) |  |
| 0:58 | 18 min | Mean +9 KT over 3 min (ramp 3 min) | no mean-rise SPECI |
| 1:16 | 17 min | Settle at 14 KT (ramp 5 min) |  |
| 1:33 | 13 min | Peak 26 KT | SPECI if threshold is 25 KT |
| 1:46 | 13 min | Peak 24 KT | no gust SPECI |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
