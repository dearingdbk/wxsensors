# SKY_Cloud_Height_Increments

**Cloud base height reporting increments**

A single overcast layer stepped through the reportable heights, 10 min each (the AWOS sky condition uses a 30-min window weighted to the last 10 min).

## Run time

Run all sensor emulators together for **2:55 (175 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- 100 ft steps up to 10 000 ft, 1000 ft steps above
- Between-step heights report the lower step
- Up to 25 000 ft
- No FEW above BKN, NCD/CLR BLO when nothing is detected

**Bench checklist reference:** Sky condition: height increments

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 42000 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 1050 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 1050 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 700 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 350 | one line per 30 s |
| TSS-928 | `tss928.txt` | 1050 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 175 | one row per minute |
| CS700H rain | `rain.txt` | 175 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 15 min | Clear start | NCD or CLR BLO 120 |
| 0:15 | 10 min | OVC at 100 ft | OVC001 |
| 0:25 | 10 min | OVC at 300 ft | OVC003 |
| 0:35 | 10 min | OVC at 900 ft | OVC009 |
| 0:45 | 10 min | OVC at 950 ft | OVC009 |
| 0:55 | 10 min | OVC at 1000 ft | OVC010 |
| 1:05 | 10 min | OVC at 1450 ft | OVC014 |
| 1:15 | 10 min | OVC at 2500 ft | OVC025 |
| 1:25 | 10 min | OVC at 4950 ft | OVC049 |
| 1:35 | 10 min | OVC at 5000 ft | OVC050 |
| 1:45 | 10 min | OVC at 9900 ft | OVC099 |
| 1:55 | 10 min | OVC at 10000 ft | OVC100 |
| 2:05 | 10 min | OVC at 10900 ft | OVC100 |
| 2:15 | 10 min | OVC at 12500 ft | OVC120 |
| 2:25 | 10 min | OVC at 15000 ft | OVC150 |
| 2:35 | 10 min | OVC at 20000 ft | OVC200 |
| 2:45 | 10 min | OVC at 25000 ft | OVC250 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
