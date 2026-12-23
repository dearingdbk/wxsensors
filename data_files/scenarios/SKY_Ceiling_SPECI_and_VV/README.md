# SKY_Ceiling_SPECI_and_VV

**Ceiling SPECI thresholds and vertical visibility**

Overcast ceiling moved across the 2500 ft and 1000 ft SPECI thresholds in both directions, then vertical visibility in fog.

## Run time

Run all sensor emulators together for **2:00 (120 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- SPECI when ceiling falls below / rises above 2500 ft and 1000 ft
- VV reported when the ceilometer reports full obscuration (status 5)
- VV consistency with present weather (FG)

**Bench checklist reference:** Sky condition: ceiling SPECI, VV

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 28800 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 720 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 720 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 480 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 240 | one line per 30 s |
| TSS-928 | `tss928.txt` | 720 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 120 | one row per minute |
| CS700H rain | `rain.txt` | 120 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 12 min | OVC 3000 ft | baseline |
| 0:12 | 12 min | OVC 2400 ft | SPECI (ceiling < 2500) |
| 0:24 | 12 min | OVC 2600 ft | SPECI (ceiling >= 2500) |
| 0:36 | 12 min | OVC 3000 ft | - |
| 0:48 | 12 min | OVC 1100 ft | SPECI (< 2500) if not already |
| 1:00 | 12 min | OVC 900 ft | SPECI (< 1000) |
| 1:12 | 12 min | OVC 1100 ft | SPECI (>= 1000) |
| 1:24 | 12 min | Fog, VV 600 ft | VV006 |
| 1:36 | 12 min | Dense fog, VV 100 ft | VV001 + FG |
| 1:48 | 12 min | Fog lifts | ceiling replaces VV |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
