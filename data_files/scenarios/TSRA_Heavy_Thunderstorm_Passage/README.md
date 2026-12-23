# TSRA_Heavy_Thunderstorm_Passage

**Heavy thunderstorm with rain, gusts and outflow (+TSRA)**

A storm approaches from the SW, passes overhead with heavy rain, gusts, a temperature drop and a pressure jump, then departs NE.

## Run time

Run all sensor emulators together for **2:13 (133 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Remark for flashes 10-30 mi, then VCTS (<= 10 mi), then TS with applicable precipitation (<= 6 mi)
- TS must be reported with the precipitation; heavy rain from the gauge (+RA)
- SPECI on TS/VCTS onset/cessation and intensity changes
- Gust and temperature-drop handling in the outflow

**Bench checklist reference:** Present weather: TS/VCTS/remarks, RA intensity; SPECI triggers

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 31920 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 798 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 798 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 532 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 266 | one line per 30 s |
| TSS-928 | `tss928.txt` | 798 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 133 | one row per minute |
| CS700H rain | `rain.txt` | 133 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 10 min | Pre-storm, scattered cloud | no lightning |
| 0:10 | 15 min | Distant lightning (15-30 NM, SW) | RMK flashes distant SW (10-30 mi) |
| 0:25 | 15 min | Vicinity lightning (5-15 NM, SW) | VCTS |
| 0:40 | 5 min | Overhead onset, moderate rain | TS RA (moderate) |
| 0:45 | 19 min | Core: heavy rain, gusts, outflow (ramp 7 min) | +TSRA, gust 36 KT, T drop 9 C, P up 2 hPa |
| 1:04 | 10 min | Passing, moderate rain | TSRA decreasing, SPECI on intensity change |
| 1:14 | 15 min | Departing NE, light rain | VCTS, then remark only |
| 1:29 | 15 min | Far lightning only (15-30 NM, NE) | remark only |
| 1:44 | 29 min | No lightning, TS persistence (ramp 4 min) | TS/VCTS must clear about 15 min after the last flash |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
