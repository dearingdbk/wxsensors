# TEMP_SPECI_Rise_from_20C

**Temperature SPECI: +5 C rise from >= 20 C**

Rises of 5 C starting at 21 C and from 19 C (hold, rise over 3 min at <= 2 C/min, hold).

## Run time

Run all sensor emulators together for **1:31 (91 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- SPECI when temperature rises 5 C or more and the previous reported value was >= 20 C: 20->25 and 21->26 trigger
- 20->24 and 19->24 must not trigger
- Dew point has no SPECI criterion of its own

**Bench checklist reference:** Temp: SPECI criteria

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 21840 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 546 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 546 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 364 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 182 | one line per 30 s |
| TSS-928 | `tss928.txt` | 546 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 91 | one row per minute |
| CS700H rain | `rain.txt` | 91 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 8 min | Settle 20 C |  |
| 0:08 | 8 min | Start 20 C | - |
| 0:16 | 11 min | Rise to 25 C (ramp 3 min) | SPECI |
| 0:27 | 10 min | Start 21 C (ramp 2 min) | - |
| 0:37 | 11 min | Rise to 26 C (ramp 3 min) | SPECI |
| 0:48 | 11 min | Start 20 C (ramp 3 min) | - |
| 0:59 | 10 min | Rise to 24 C (ramp 2 min) | no SPECI |
| 1:09 | 11 min | Start 19 C (ramp 3 min) | - |
| 1:20 | 11 min | Rise to 24 C (ramp 3 min) | no SPECI |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
