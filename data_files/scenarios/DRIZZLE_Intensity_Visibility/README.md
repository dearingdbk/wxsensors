# DRIZZLE_Intensity_Visibility

**Drizzle intensity vs visibility rules**

Light, moderate and heavy drizzle with matching and non-matching visibility.

## Run time

Run all sensor emulators together for **46 min (46 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Moderate/heavy DZ must have VIS <= 1/2 SM
- Light DZ may have higher VIS
- DZ needs BKN/OVC/VV and T >= 0

**Bench checklist reference:** Present weather: DZ cross-checks

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 11040 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 276 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 276 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 184 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 92 | one line per 30 s |
| TSS-928 | `tss928.txt` | 276 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 46 | one row per minute |
| CS700H rain | `rain.txt` | 46 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Dry |  |
| 0:05 | 8 min | -DZ, VIS 5000 m | -DZ |
| 0:13 | 8 min | DZ, VIS 700 m | DZ (VIS <= 1/2 SM) |
| 0:21 | 8 min | +DZ, VIS 350 m | +DZ |
| 0:29 | 8 min | DZ with VIS 3000 m (inconsistent) | moderate DZ with VIS > 1/2 SM: check AWOS handling |
| 0:37 | 9 min | Cessation (ramp 1 min) | BR remains |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
