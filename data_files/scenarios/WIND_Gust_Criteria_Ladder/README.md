# WIND_Gust_Criteria_Ladder

**Gust reporting criteria (5 base/peak pairs)**

Five steady-wind cases, each with one short peak, to check when a gust group is (and is not) added to METAR/SPECI.

## Run time

Run all sensor emulators together for **1:05 (65 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Gust only when peak > 15 KT and >= 5 KT above the 2-min mean
- Peak = 15 lines (3.75 s) of the peak speed on top of a base wind (the bench file recipe: 600 lines base + 15 lines peak)
- Each case lasts 13 min so the previous peak has left the 10-min gust window before the next one starts

**Bench checklist reference:** Wind: Gust / Sustained (Table 0 rows 1-2)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 15600 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 390 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 390 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 260 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 130 | one line per 30 s |
| TSS-928 | `tss928.txt` | 390 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 65 | one row per minute |
| CS700H rain | `rain.txt` | 65 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 13 min | Base 3 KT, peak 20 KT | Gust (per bench doc) |
| 0:13 | 13 min | Base 12 KT, peak 20 KT | Bench doc says nil gust (see caveat in INDEX: 20 KT is 8 KT above 12 KT) |
| 0:26 | 13 min | Base 15 KT, peak 20 KT | Gust (per bench doc) |
| 0:39 | 13 min | Base 18 KT, peak 20 KT | Nil gust (20 < 18+5) |
| 0:52 | 13 min | Base 20 KT, peak 30 KT | Gust (30 > 20+5) |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
