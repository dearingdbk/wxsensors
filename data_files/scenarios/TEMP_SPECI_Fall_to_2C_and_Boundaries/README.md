# TEMP_SPECI_Fall_to_2C_and_Boundaries

**Temperature SPECI: fall to 2 C or below, plus raw-value boundaries**

Falls into/out of the 2 C threshold and raw values 2.4 / 2.5 / 1.5 that straddle the rounding of the threshold.

## Run time

Run all sensor emulators together for **2:37 (157 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- SPECI when the reported temperature decreases to 2 C or below: 3->2, 4->1, 3->0 trigger
- 4->3 and 1->2 must not trigger
- Raw 2.4 reports 02, 2.5 reports 03, 1.5 reports 02: the threshold applies to the reported (rounded) value

**Bench checklist reference:** Temp: SPECI criteria, boundary raw values

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 37680 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 942 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 942 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 628 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 314 | one line per 30 s |
| TSS-928 | `tss928.txt` | 942 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 157 | one row per minute |
| CS700H rain | `rain.txt` | 157 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 8 min | Settle 6 C |  |
| 0:08 | 10 min | Start 3 C (ramp 2 min) |  |
| 0:18 | 9 min | To 2 C (ramp 1 min) | SPECI |
| 0:27 | 9 min | Start 4 C (ramp 1 min) |  |
| 0:36 | 10 min | To 1 C (ramp 2 min) | SPECI |
| 0:46 | 9 min | Start 3 C (ramp 1 min) |  |
| 0:55 | 10 min | To 0 C (ramp 2 min) | SPECI |
| 1:05 | 10 min | Start 4 C (ramp 2 min) |  |
| 1:15 | 9 min | To 3 C (ramp 1 min) | no SPECI |
| 1:24 | 9 min | Start 1 C (ramp 1 min) |  |
| 1:33 | 9 min | To 2 C (ramp 1 min) | no SPECI |
| 1:42 | 9 min | Start 4 C (ramp 1 min) |  |
| 1:51 | 9 min | To 2.5 C (ramp 1 min) | raw 2.5 reports 03: no SPECI |
| 2:00 | 9 min | Start 4 C (ramp 1 min) |  |
| 2:09 | 9 min | To 2.4 C (ramp 1 min) | raw 2.4 reports 02: SPECI |
| 2:18 | 9 min | Start 4 C (ramp 1 min) |  |
| 2:27 | 10 min | To 1.5 C (ramp 2 min) | raw 1.5 reports 02: SPECI |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
