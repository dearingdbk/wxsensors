# VIS_Reportable_Increments_Ladder

**Visibility reporting increments from 0 to 25 SM**

Visibility steps through every reportable value and a value between steps, ascending, 3 min each.

## Run time

Run all sensor emulators together for **2:03 (123 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- 0, 1/8 ... 3/4 SM below 1 SM
- 1/4 SM steps from 1 to 2 1/2 SM
- 1 SM steps from 3 to 15 SM
- 5 SM steps above 15 SM
- Between-step values report the lower step
- No CAVOK and no M1/8SM
- Visibility is a 1-min mean

**Bench checklist reference:** Visibility: reportable increments

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 29520 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 738 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 738 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 492 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 246 | one line per 30 s |
| TSS-928 | `tss928.txt` | 738 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 123 | one row per minute |
| CS700H rain | `rain.txt` | 123 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 3 min | VIS 0.04 SM (64 m) | VIS 0 (below 1/8) SM |
| 0:03 | 3 min | VIS 0.0625 SM (101 m) | VIS 0 (below 1/8) SM |
| 0:06 | 3 min | VIS 0.125 SM (201 m) | VIS 1/8 SM |
| 0:09 | 3 min | VIS 0.1875 SM (302 m) | VIS 1/8 SM |
| 0:12 | 3 min | VIS 0.25 SM (402 m) | VIS 1/4 SM |
| 0:15 | 3 min | VIS 0.3125 SM (503 m) | VIS 1/4 SM |
| 0:18 | 3 min | VIS 0.375 SM (604 m) | VIS 3/8 SM |
| 0:21 | 3 min | VIS 0.4375 SM (704 m) | VIS 3/8 SM |
| 0:24 | 3 min | VIS 0.5 SM (805 m) | VIS 1/2 SM |
| 0:27 | 3 min | VIS 0.5625 SM (905 m) | VIS 1/2 SM |
| 0:30 | 3 min | VIS 0.625 SM (1006 m) | VIS 5/8 SM |
| 0:33 | 3 min | VIS 0.6875 SM (1106 m) | VIS 5/8 SM |
| 0:36 | 3 min | VIS 0.75 SM (1207 m) | VIS 3/4 SM |
| 0:39 | 3 min | VIS 0.875 SM (1408 m) | VIS 3/4 SM |
| 0:42 | 3 min | VIS 1 SM (1609 m) | VIS 1 SM |
| 0:45 | 3 min | VIS 1.125 SM (1811 m) | VIS 1 SM |
| 0:48 | 3 min | VIS 1.25 SM (2012 m) | VIS 1 1/4 SM |
| 0:51 | 3 min | VIS 1.5 SM (2414 m) | VIS 1 1/2 SM |
| 0:54 | 3 min | VIS 1.75 SM (2816 m) | VIS 1 3/4 SM |
| 0:57 | 3 min | VIS 2 SM (3219 m) | VIS 2 SM |
| 1:00 | 3 min | VIS 2.25 SM (3621 m) | VIS 2 1/4 SM |
| 1:03 | 3 min | VIS 2.5 SM (4023 m) | VIS 2 1/2 SM |
| 1:06 | 3 min | VIS 2.75 SM (4426 m) | VIS 2 1/2 SM |
| 1:09 | 3 min | VIS 3 SM (4828 m) | VIS 3 SM |
| 1:12 | 3 min | VIS 3.5 SM (5633 m) | VIS 3 SM |
| 1:15 | 3 min | VIS 4 SM (6437 m) | VIS 4 SM |
| 1:18 | 3 min | VIS 5 SM (8047 m) | VIS 5 SM |
| 1:21 | 3 min | VIS 6 SM (9656 m) | VIS 6 SM |
| 1:24 | 3 min | VIS 7 SM (11265 m) | VIS 7 SM |
| 1:27 | 3 min | VIS 8 SM (12875 m) | VIS 8 SM |
| 1:30 | 3 min | VIS 9 SM (14484 m) | VIS 9 SM |
| 1:33 | 3 min | VIS 10 SM (16093 m) | VIS 10 SM |
| 1:36 | 3 min | VIS 11 SM (17703 m) | VIS 11 SM |
| 1:39 | 3 min | VIS 12 SM (19312 m) | VIS 12 SM |
| 1:42 | 3 min | VIS 13 SM (20921 m) | VIS 13 SM |
| 1:45 | 3 min | VIS 14 SM (22531 m) | VIS 14 SM |
| 1:48 | 3 min | VIS 15 SM (24140 m) | VIS 15 SM |
| 1:51 | 3 min | VIS 17 SM (27359 m) | VIS 15 SM |
| 1:54 | 3 min | VIS 20 SM (32187 m) | VIS 20 SM |
| 1:57 | 3 min | VIS 22 SM (35406 m) | VIS 20 SM |
| 2:00 | 3 min | VIS 25 SM (40234 m) | VIS 25 SM |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
