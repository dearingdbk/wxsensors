# LIGHTNING_Range_Ring_Cases

**Lightning range rings and direction (dry thunderstorm)**

One ring at a time, no precipitation, each separated by 20 min of quiet to let thunderstorm persistence expire. Ends with a NEAR-ring sector sweep.

## Run time

Run all sensor emulators together for **2:32 (152 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Flashes 0-5 NM: TS
- 5-15 NM: VCTS (ring edge at 10 mi falls inside this ring: see caveat)
- 15-30 NM: remark only with direction
- TSS-928 ring boundaries from the program header: OVHD 0-5 NM, NEAR 5-15 NM, DIST 15-30 NM

**Bench checklist reference:** Present weather: TS/VCTS/remarks

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 36480 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 912 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 912 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 608 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 304 | one line per 30 s |
| TSS-928 | `tss928.txt` | 912 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 152 | one row per minute |
| CS700H rain | `rain.txt` | 152 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 20 min | Quiet |  |
| 0:20 | 12 min | DIST ring only (SE) | remark only (flashes DSNT SE) |
| 0:32 | 20 min | Quiet |  |
| 0:52 | 12 min | NEAR ring only (NE) | VCTS |
| 1:04 | 20 min | Quiet |  |
| 1:24 | 12 min | OVHD only (dry thunderstorm) | TS, no precipitation |
| 1:36 | 20 min | Quiet |  |
| 1:56 | 2 min | NEAR ring sector N | VCTS N |
| 1:58 | 2 min | NEAR ring sector NE | VCTS NE |
| 2:00 | 2 min | NEAR ring sector E | VCTS E |
| 2:02 | 2 min | NEAR ring sector SE | VCTS SE |
| 2:04 | 2 min | NEAR ring sector S | VCTS S |
| 2:06 | 2 min | NEAR ring sector SW | VCTS SW |
| 2:08 | 2 min | NEAR ring sector W | VCTS W |
| 2:10 | 2 min | NEAR ring sector NW | VCTS NW |
| 2:12 | 20 min | Quiet |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
