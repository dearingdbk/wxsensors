# COLD_FRONT_Passage_Showers_Gusts

**Cold front passage (realistic all-sensor event)**

Pre-frontal SW wind, falling pressure, lowering cloud, frontal rain with gusts and a NW wind shift, post-frontal showers and clearing. A general-purpose event to check that the AWOS output as a whole is sensible.

## Run time

Run all sensor emulators together for **4:03 (243 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Wind shift SPECI and gust reporting in a real event
- Pressure falling then rising (tendency fields set to -2.5 and +3.0 hPa)
- Temperature and dew-point drop
- Rain on/off SPECIs, sky lowering and clearing

**Bench checklist reference:** Combined: wind, temperature, pressure, present weather, sky (not a numbered bench item)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 58320 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 1458 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 1458 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 972 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 486 | one line per 30 s |
| TSS-928 | `tss928.txt` | 1458 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 243 | one row per minute |
| CS700H rain | `rain.txt` | 243 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 30 min | Pre-frontal SW |  |
| 0:30 | 60 min | Approach: pressure falling (ramp 30 min) | gust 25 KT, ceiling 2500 |
| 1:30 | 33 min | Frontal passage: shift to NW, rain (ramp 8 min) | SPECI wind shift, RA, gust 34 KT |
| 2:03 | 20 min | Pressure rising (ramp 10 min) |  |
| 2:23 | 10 min | Showers |  |
| 2:33 | 10 min | Dry spell |  |
| 2:43 | 10 min | Shower |  |
| 2:53 | 70 min | Clearing (ramp 15 min) |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
