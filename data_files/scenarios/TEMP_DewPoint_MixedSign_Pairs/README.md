# TEMP_DewPoint_MixedSign_Pairs

**Mixed-sign temperature / dew-point pairs**

T/Td pairs where one is positive and the other negative or near zero, 4 min each.

## Run time

Run all sensor emulators together for **1:24 (84 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Each of T and Td is rounded independently and formatted (M prefix only on negative)
- e.g. T+6/Td0 -> 06/00, T+6/Td-0.4 -> 06/00, T+6/Td-0.6 -> 06/M01, T-5/Td-10 -> M05/M10

**Bench checklist reference:** Temp/Dew point: mixed sign pairs

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 20160 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 504 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 504 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 336 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 168 | one line per 30 s |
| TSS-928 | `tss928.txt` | 504 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 84 | one row per minute |
| CS700H rain | `rain.txt` | 84 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Settle |  |
| 0:05 | 4 min | T +6.0 / Td +0.0 | 06 / 00 |
| 0:09 | 5 min | T +6.0 / Td -0.4 (ramp 1 min) | 06 / 00 |
| 0:14 | 5 min | T +6.0 / Td -0.6 (ramp 1 min) | 06 / M01 |
| 0:19 | 11 min | T +0.4 / Td -0.4 (ramp 7 min) | 00 / 00 |
| 0:30 | 5 min | T +0.4 / Td -0.6 (ramp 1 min) | 00 / M01 |
| 0:35 | 5 min | T +0.6 / Td -0.4 (ramp 1 min) | 01 / 00 |
| 0:40 | 5 min | T +0.5 / Td -0.5 (ramp 1 min) | 01 / 00 |
| 0:45 | 6 min | T +2.0 / Td -0.5 (ramp 2 min) | 02 / 00 |
| 0:51 | 6 min | T +1.5 / Td +0.5 (ramp 2 min) | 02 / 01 |
| 0:57 | 6 min | T -0.4 / Td -0.6 (ramp 2 min) | 00 / M01 |
| 1:03 | 11 min | T -5.0 / Td -10.0 (ramp 7 min) | M05 / M10 |
| 1:14 | 10 min | T -0.6 / Td -1.4 (ramp 6 min) | M01 / M01 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
