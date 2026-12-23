# RVR_Dense_Fog_Day_Ladder_Tendency

**RVR ladder, tendency and variability (day)**

RVR ladder in dense fog (day), 3 min per step. Then tendency and variability checks.

## Run time

Run all sensor emulators together for **2:18 (138 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- RVR increments: M300, 100 ft to 1200, 200 ft to 3000, 500 ft to 6000, P6000 above
- In-between values report the lower step
- RVR reported when <= 6000 ft or VIS <= 1 SM
- RVR tendency U/D/N using +/-300 ft between first and last 5 min
- Variable RVR when the 1-min extreme is > 150 ft or 20% from the 10-min mean

**Bench checklist reference:** Visibility: RVR increments/tendency/variability (ASSUMPTION: vis_m = RVR_ft x 0.3048)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 33120 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 828 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 828 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 552 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 276 | one line per 30 s |
| TSS-928 | `tss928.txt` | 828 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 138 | one row per minute |
| CS700H rain | `rain.txt` | 138 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 3 min | RVR 7000 ft (VIS 2133 m) | RVR P6000 |
| 0:03 | 3 min | RVR 6500 ft (VIS 1981 m) | RVR P6000 |
| 0:06 | 3 min | RVR 6000 ft (VIS 1828 m) | RVR 6000 |
| 0:09 | 3 min | RVR 5750 ft (VIS 1752 m) | RVR 5500 |
| 0:12 | 3 min | RVR 5500 ft (VIS 1676 m) | RVR 5500 |
| 0:15 | 3 min | RVR 5250 ft (VIS 1600 m) | RVR 5000 |
| 0:18 | 3 min | RVR 5000 ft (VIS 1524 m) | RVR 5000 |
| 0:21 | 3 min | RVR 3250 ft (VIS 990 m) | RVR 3000 |
| 0:24 | 3 min | RVR 3000 ft (VIS 914 m) | RVR 3000 |
| 0:27 | 3 min | RVR 2900 ft (VIS 883 m) | RVR 2800 |
| 0:30 | 3 min | RVR 2800 ft (VIS 853 m) | RVR 2800 |
| 0:33 | 3 min | RVR 2300 ft (VIS 701 m) | RVR 2200 |
| 0:36 | 3 min | RVR 1500 ft (VIS 457 m) | RVR 1400 |
| 0:39 | 3 min | RVR 1250 ft (VIS 381 m) | RVR 1200 |
| 0:42 | 3 min | RVR 1200 ft (VIS 365 m) | RVR 1200 |
| 0:45 | 3 min | RVR 1150 ft (VIS 350 m) | RVR 1100 |
| 0:48 | 3 min | RVR 1100 ft (VIS 335 m) | RVR 1100 |
| 0:51 | 3 min | RVR 700 ft (VIS 213 m) | RVR 700 |
| 0:54 | 3 min | RVR 450 ft (VIS 137 m) | RVR 400 |
| 0:57 | 3 min | RVR 350 ft (VIS 106 m) | RVR 300 |
| 1:00 | 3 min | RVR 300 ft (VIS 91 m) | RVR 300 |
| 1:03 | 3 min | RVR 250 ft (VIS 76 m) | RVR M300 |
| 1:06 | 10 min | Steady 2000 ft | RVR 2000, tendency N |
| 1:16 | 20 min | Fall 2000 -> 1600 ft over 10 min (ramp 10 min) | tendency D (-400 ft) |
| 1:36 | 20 min | Rise 1600 -> 2100 ft over 10 min (ramp 10 min) | tendency U (+500 ft) |
| 1:56 | 10 min | Steady 2100 ft +/-100 | tendency N |
| 2:06 | 1 min | Alternate 1400 ft |  |
| 2:07 | 1 min | Alternate 2200 ft |  |
| 2:08 | 1 min | Alternate 1400 ft |  |
| 2:09 | 1 min | Alternate 2200 ft |  |
| 2:10 | 1 min | Alternate 1400 ft |  |
| 2:11 | 1 min | Alternate 2200 ft |  |
| 2:12 | 1 min | Alternate 1400 ft |  |
| 2:13 | 1 min | Alternate 2200 ft |  |
| 2:14 | 1 min | Alternate 1400 ft |  |
| 2:15 | 1 min | Alternate 2200 ft |  |
| 2:16 | 1 min | Alternate 1400 ft |  |
| 2:17 | 1 min | Alternate 2200 ft | variable RVR (1400V2200) |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
