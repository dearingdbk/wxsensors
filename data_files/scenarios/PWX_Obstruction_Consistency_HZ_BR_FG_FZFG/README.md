# PWX_Obstruction_Consistency_HZ_BR_FG_FZFG

**HZ / BR / FG / FZFG cross-reference rules**

Each case is a consistent or deliberately inconsistent combination of present-weather code, visibility and T-Td.

## Run time

Run all sensor emulators together for **2:27 (147 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- FG must be FZFG for T < 0
- FG/FZFG need VIS <= 1/2 SM
- BR and HZ need VIS <= 6 SM
- FG/FZFG/BR need T-Td <= 2
- VIS <= 6 SM should have a reported obstruction
- ICE detector with FZFG gives the ICE ON INDICATOR remark

**Bench checklist reference:** Present weather: obstruction cross-checks

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 35280 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 882 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 882 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 588 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 294 | one line per 30 s |
| TSS-928 | `tss928.txt` | 882 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 147 | one row per minute |
| CS700H rain | `rain.txt` | 147 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 9 min | HZ, VIS 4000 m, T-Td 8 (ramp 1 min) | HZ valid |
| 0:09 | 15 min | BR, VIS 4000 m, T-Td 1 (ramp 7 min) | BR valid |
| 0:24 | 12 min | BR, VIS 4000 m, T-Td 4 (ramp 4 min) | BR rejected (T-Td > 2) |
| 0:36 | 12 min | HZ, VIS 9000 m (5.6 SM) (ramp 4 min) | HZ valid |
| 0:48 | 8 min | HZ, VIS 11000 m (6.8 SM) | HZ rejected (VIS > 6 SM) |
| 0:56 | 16 min | FG, VIS 400 m, T 8 (ramp 8 min) | FG valid |
| 1:12 | 14 min | FZBR, VIS 4000 m, T -3, T-Td 1 (ramp 6 min) | FZBR valid (FZ allowed on BR) |
| 1:26 | 14 min | FG, VIS 900 m (> 1/2 SM) (ramp 6 min) | FG rejected (VIS > 1/2 SM) |
| 1:40 | 14 min | FG at T -3 (ramp 6 min) | must become FZFG |
| 1:54 | 8 min | FZFG, VIS 400 m, T -3 | FZFG valid |
| 2:02 | 8 min | FZFG with ICE detected (rime) | FZFG + RMK ICE ON INDICATOR |
| 2:10 | 17 min | VIS 4000 m with no obstruction code (ramp 9 min) | VIS <= 6 SM should carry an obstruction: check AWOS handling |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
