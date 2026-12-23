# FOG_Radiation_Fog_Formation_Clearing

**Radiation fog from clear night to morning clearing**

Night cooling, mist, fog, very dense fog with VV, sunrise and clearing back to fair weather.

## Run time

Run all sensor emulators together for **4:14 (254 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Obstruction type follows visibility and T-Td (BR, FG)
- VV from the ceilometer in dense fog
- SPECI on visibility thresholds and FG onset/cessation
- Luminance change at sunrise for RVR/visibility handling

**Bench checklist reference:** Visibility / present weather / sky: fog sequence

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 60960 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 1524 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 1524 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 1016 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 508 | one line per 30 s |
| TSS-928 | `tss928.txt` | 1524 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 254 | one row per minute |
| CS700H rain | `rain.txt` | 254 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 10 min | Clear night |  |
| 0:10 | 30 min | Mist forms (VIS to 9000 m) (ramp 15 min) |  |
| 0:40 | 28 min | Mist deepens (VIS 3000 m) (ramp 8 min) |  |
| 1:08 | 28 min | Fog (VIS 700 m) (ramp 8 min) |  |
| 1:36 | 28 min | Dense fog (VIS 300 m) (ramp 8 min) |  |
| 2:04 | 20 min | Very dense fog (VIS 150 m) (ramp 5 min) |  |
| 2:24 | 15 min | Sunrise (luminance up) |  |
| 2:39 | 35 min | Fog lifts to mist (VIS 1500 m) (ramp 15 min) |  |
| 3:14 | 30 min | Mist (VIS 6000 m) (ramp 10 min) |  |
| 3:44 | 30 min | Clear (VIS 15000 m) (ramp 10 min) |  |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
