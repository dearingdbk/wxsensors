# TEMP_Rounding_Ladder

**Temperature rounding and format (24 values)**

Air temperature held at each rounding test value, ascending, 3 min per value, Td 8 C below T so RH stays about 50%.

## Run time

Run all sensor emulators together for **1:46 (106 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Rounding to whole degrees, halves go to the warmer value (0.5 -> 01, -0.5 -> 00, -1.5 -> M01, 9.5 -> 10, -9.5 -> M09)
- Two-digit format and M prefix for negatives
- Plateau is 3 min (AWOS averaging configured as 1-min mean); transitions ramp at <= 2 C/min to avoid the jump QC

**Bench checklist reference:** Temp/Dew point: rounding matrix, format (MANOBS 8th Ed. Amdt 3)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 25440 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 636 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 636 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 424 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 212 | one line per 30 s |
| TSS-928 | `tss928.txt` | 636 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 106 | one row per minute |
| CS700H rain | `rain.txt` | 106 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Settle |  |
| 0:05 | 3 min | T = -10.6 C | T reports M11 |
| 0:08 | 4 min | T = -10.5 C (ramp 1 min) | T reports M10 |
| 0:12 | 4 min | T = -10.4 C (ramp 1 min) | T reports M10 |
| 0:16 | 4 min | T = -9.6 C (ramp 1 min) | T reports M10 |
| 0:20 | 4 min | T = -9.5 C (ramp 1 min) | T reports M09 |
| 0:24 | 4 min | T = -9.4 C (ramp 1 min) | T reports M09 |
| 0:28 | 7 min | T = -1.6 C (ramp 4 min) | T reports M02 |
| 0:35 | 4 min | T = -1.5 C (ramp 1 min) | T reports M01 |
| 0:39 | 4 min | T = -1.4 C (ramp 1 min) | T reports M01 |
| 0:43 | 4 min | T = -0.6 C (ramp 1 min) | T reports M01 |
| 0:47 | 4 min | T = -0.5 C (ramp 1 min) | T reports 00 |
| 0:51 | 4 min | T = -0.4 C (ramp 1 min) | T reports 00 |
| 0:55 | 4 min | T = +0.4 C (ramp 1 min) | T reports 00 |
| 0:59 | 4 min | T = +0.5 C (ramp 1 min) | T reports 01 |
| 1:03 | 4 min | T = +0.6 C (ramp 1 min) | T reports 01 |
| 1:07 | 4 min | T = +1.4 C (ramp 1 min) | T reports 01 |
| 1:11 | 4 min | T = +1.5 C (ramp 1 min) | T reports 02 |
| 1:15 | 4 min | T = +1.6 C (ramp 1 min) | T reports 02 |
| 1:19 | 7 min | T = +9.4 C (ramp 4 min) | T reports 09 |
| 1:26 | 4 min | T = +9.5 C (ramp 1 min) | T reports 10 |
| 1:30 | 4 min | T = +9.6 C (ramp 1 min) | T reports 10 |
| 1:34 | 4 min | T = +10.4 C (ramp 1 min) | T reports 10 |
| 1:38 | 4 min | T = +10.5 C (ramp 1 min) | T reports 11 |
| 1:42 | 4 min | T = +10.6 C (ramp 1 min) | T reports 11 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
