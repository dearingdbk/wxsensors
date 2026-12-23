# RAIN_Intensity_Ladder

**Rain intensity classes from the tipping bucket, with cross-checks**

Rain stepped through the light/moderate/heavy boundaries (rain gauge file) with a matching present-weather sensor, plus mismatch and low-visibility cases. About 90 min of rain so the PCPN past-hour remark can be checked.

## Run time

Run all sensor emulators together for **1:43 (103 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Intensity class comes from the gauge: <= 2.5 mm/h light, 2.6-7.5 moderate, >= 7.6 heavy
- Light/moderate RA needs VIS > 2 SM
- Rain needs BKN/OVC/VV and T >= 0
- PCPN XX.X MM PAST HR remark
- SPECI on onset, cessation and intensity change

**Bench checklist reference:** Present weather: RA intensity, cross-checks, PCPN remark

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 24720 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 618 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 618 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 412 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 206 | one line per 30 s |
| TSS-928 | `tss928.txt` | 618 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 103 | one row per minute |
| CS700H rain | `rain.txt` | 103 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Dry | nil |
| 0:05 | 8 min | Rain 0.5 mm/h | -RA |
| 0:13 | 8 min | Rain 2.5 mm/h | -RA (upper edge of light) |
| 0:21 | 8 min | Rain 2.6 mm/h | RA (moderate) |
| 0:29 | 8 min | Rain 7.5 mm/h | RA (upper edge of moderate) |
| 0:37 | 8 min | Rain 7.6 mm/h | +RA (heavy) |
| 0:45 | 8 min | Rain 15 mm/h | +RA |
| 0:53 | 8 min | Rain 30 mm/h | +RA |
| 1:01 | 8 min | Rain 2.0 mm/h again | -RA, SPECI on decrease |
| 1:09 | 8 min | Mismatch: sensor -RA (1 mm/h), gauge 9 mm/h | gauge governs: +RA |
| 1:17 | 8 min | Mismatch: sensor +RA (30 mm/h), gauge 1 mm/h | gauge governs: -RA (vis 1500 m is also <= 2 SM) |
| 1:25 | 8 min | Light rain with VIS 1500 m (<= 2 SM) | light/moderate RA with VIS <= 2 SM is inconsistent: check AWOS handling |
| 1:33 | 10 min | Cessation | SPECI RA ended, PCPN remark for the past hour |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
