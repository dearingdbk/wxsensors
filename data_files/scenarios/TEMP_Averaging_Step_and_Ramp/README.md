# TEMP_Averaging_Step_and_Ramp

**Temperature averaging response (step and ramp)**

A 2 C step and a slow 0.5 C/min ramp, with one-minute plateaus for checking the configured averaging period.

## Run time

Run all sensor emulators together for **1:01 (61 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Reported T follows the configured averaging (e.g. 1-min mean) for a step input and a ramp input
- Step is 2 C (below the jump QC limit)

**Bench checklist reference:** Temp: averaging

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 14640 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 366 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 366 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 244 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 122 | one line per 30 s |
| TSS-928 | `tss928.txt` | 366 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 61 | one row per minute |
| CS700H rain | `rain.txt` | 61 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 10 min | Baseline 10 C |  |
| 0:10 | 10 min | Step to 12 C | average reaches 12 after the averaging period |
| 0:20 | 21 min | Ramp 12 -> 20 C at 0.5 C/min (ramp 16 min) | lagging by half the averaging period |
| 0:41 | 10 min | Hold 20 C |  |
| 0:51 | 10 min | Step to 18 C |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
