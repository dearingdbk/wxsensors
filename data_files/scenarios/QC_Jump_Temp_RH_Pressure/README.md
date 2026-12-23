# QC_Jump_Temp_RH_Pressure

**Jump QC for temperature, humidity and pressure**

Instant steps in each parameter that sit below, between and above the suspect/fail limits, each held 5 min and then reversed.

## Run time

Run all sensor emulators together for **1:40 (100 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Temperature jump: 2.5 C (pass), 3.5 C (suspect, limit 3), 11 C (fail, limit 10)
- RH jump: 9% (pass), 12% (suspect, limit 10), 16% (fail, limit 15)
- Pressure jump: 0.4 hPa (pass), 0.7 hPa (suspect, limit 0.5), 2.5 hPa (fail, limit 2)
- The bench doc gives the limits as 10/3 C, 10/15% and 2/0.5 hPa; time base for the jump is assumed to be between consecutive samples

**Bench checklist reference:** QC: jump tests (temperature, humidity, pressure)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 24000 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 600 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 600 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 400 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 200 | one line per 30 s |
| TSS-928 | `tss928.txt` | 600 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 100 | one row per minute |
| CS700H rain | `rain.txt` | 100 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 10 min | Settle |  |
| 0:10 | 5 min | T +2.5 C | T jump pass |
| 0:15 | 5 min | T back |  |
| 0:20 | 5 min | T +3.5 C | T jump suspect |
| 0:25 | 5 min | T back |  |
| 0:30 | 5 min | T +11.0 C | T jump fail |
| 0:35 | 5 min | T back |  |
| 0:40 | 5 min | RH +9% | RH jump pass |
| 0:45 | 5 min | RH back |  |
| 0:50 | 5 min | RH +12% | RH jump suspect |
| 0:55 | 5 min | RH back |  |
| 1:00 | 5 min | RH +16% | RH jump fail |
| 1:05 | 5 min | RH back |  |
| 1:10 | 5 min | P +0.4 hPa | P jump pass |
| 1:15 | 5 min | P back |  |
| 1:20 | 5 min | P +0.7 hPa | P jump suspect |
| 1:25 | 5 min | P back |  |
| 1:30 | 5 min | P +2.5 hPa | P jump fail |
| 1:35 | 5 min | P back |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
