# TEMP_ZeroCrossing_Down_Up

**Temperature crossing zero**

Temperature down through zero (+2 to -2 C) and back up, Td 3 C below T.

## Run time

Run all sensor emulators together for **56 min (56 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- +2/+1/+0.5/0/-0.5/-1/-2 report 02/01/01/00/00/M01/M02
- -0.5 -> 00 (no M00) and +0.5 -> 01 behaviour on the way up

**Bench checklist reference:** Temp: zero crossing

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 13440 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 336 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 336 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 224 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 112 | one line per 30 s |
| TSS-928 | `tss928.txt` | 336 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 56 | one row per minute |
| CS700H rain | `rain.txt` | 56 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Settle |  |
| 0:05 | 3 min | T = +2.0 (down) | 02 |
| 0:08 | 4 min | T = +1.0 (down) (ramp 1 min) | 01 |
| 0:12 | 4 min | T = +0.5 (down) (ramp 1 min) | 01 |
| 0:16 | 4 min | T = +0.0 (down) (ramp 1 min) | 00 |
| 0:20 | 4 min | T = -0.5 (down) (ramp 1 min) | 00 |
| 0:24 | 4 min | T = -1.0 (down) (ramp 1 min) | M01 |
| 0:28 | 4 min | T = -2.0 (down) (ramp 1 min) | M02 |
| 0:32 | 4 min | T = -1.0 (up) (ramp 1 min) | M01 |
| 0:36 | 4 min | T = -0.5 (up) (ramp 1 min) | 00 |
| 0:40 | 4 min | T = +0.0 (up) (ramp 1 min) | 00 |
| 0:44 | 4 min | T = +0.5 (up) (ramp 1 min) | 01 |
| 0:48 | 4 min | T = +1.0 (up) (ramp 1 min) | 01 |
| 0:52 | 4 min | T = +2.0 (up) (ramp 1 min) | 02 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
