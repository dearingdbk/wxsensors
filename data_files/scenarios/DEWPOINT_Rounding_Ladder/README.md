# DEWPOINT_Rounding_Ladder

**Dew-point rounding (24 values)**

Td ladder at T 20 C / 22 C alternating (so temperature is not flagged stuck). RH is computed from Td with the Sonntag/Magnus formula (a=17.62, b=243.12).

## Run time

Run all sensor emulators together for **1:50 (110 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Same 24 rounding values as the temperature ladder, applied to dew point
- The AWOS must use the same Td formula as this file or boundary values (x.5) may flip

**Bench checklist reference:** Temp/Dew point: dew-point rounding (formula dependent, see INDEX)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 26400 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 660 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 660 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 440 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 220 | one line per 30 s |
| TSS-928 | `tss928.txt` | 660 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 110 | one row per minute |
| CS700H rain | `rain.txt` | 110 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Settle |  |
| 0:05 | 3 min | Td = -10.6 C (T 20) | Td reports M11 |
| 0:08 | 4 min | Td = -10.5 C (T 22) (ramp 1 min) | Td reports M10 |
| 0:12 | 4 min | Td = -10.4 C (T 20) (ramp 1 min) | Td reports M10 |
| 0:16 | 4 min | Td = -9.6 C (T 22) (ramp 1 min) | Td reports M10 |
| 0:20 | 4 min | Td = -9.5 C (T 20) (ramp 1 min) | Td reports M09 |
| 0:24 | 4 min | Td = -9.4 C (T 22) (ramp 1 min) | Td reports M09 |
| 0:28 | 6 min | Td = -1.6 C (T 20) (ramp 3 min) | Td reports M02 |
| 0:34 | 4 min | Td = -1.5 C (T 22) (ramp 1 min) | Td reports M01 |
| 0:38 | 4 min | Td = -1.4 C (T 20) (ramp 1 min) | Td reports M01 |
| 0:42 | 4 min | Td = -0.6 C (T 22) (ramp 1 min) | Td reports M01 |
| 0:46 | 4 min | Td = -0.5 C (T 20) (ramp 1 min) | Td reports 00 |
| 0:50 | 4 min | Td = -0.4 C (T 22) (ramp 1 min) | Td reports 00 |
| 0:54 | 4 min | Td = +0.4 C (T 20) (ramp 1 min) | Td reports 00 |
| 0:58 | 4 min | Td = +0.5 C (T 22) (ramp 1 min) | Td reports 01 |
| 1:02 | 4 min | Td = +0.6 C (T 20) (ramp 1 min) | Td reports 01 |
| 1:06 | 4 min | Td = +1.4 C (T 22) (ramp 1 min) | Td reports 01 |
| 1:10 | 4 min | Td = +1.5 C (T 20) (ramp 1 min) | Td reports 02 |
| 1:14 | 4 min | Td = +1.6 C (T 22) (ramp 1 min) | Td reports 02 |
| 1:18 | 8 min | Td = +9.4 C (T 20) (ramp 5 min) | Td reports 09 |
| 1:26 | 5 min | Td = +9.5 C (T 22) (ramp 2 min) | Td reports 10 |
| 1:31 | 5 min | Td = +9.6 C (T 20) (ramp 2 min) | Td reports 10 |
| 1:36 | 4 min | Td = +10.4 C (T 22) (ramp 1 min) | Td reports 10 |
| 1:40 | 5 min | Td = +10.5 C (T 20) (ramp 2 min) | Td reports 11 |
| 1:45 | 5 min | Td = +10.6 C (T 22) (ramp 2 min) | Td reports 11 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
