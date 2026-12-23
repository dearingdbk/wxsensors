# RAIN_Accumulation_Rollover_999_99

**AtmosVUE accumulation rolling over from 999.99 mm to zero**

The AtmosVUE accumulation field starts at 995.00 mm. Steady heavy rain (30 mm/h, sensor intensity) takes it past 999.99 so it must restart at zero; light rain and a dry spell follow.

## Run time

Run all sensor emulators together for **45 min (45 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Accumulation field wraps from 999.99 to 0.00 (about 15 min into the run, 10 min after the rain starts)
- AWOS must not treat the drop as a negative amount or a fault, and PCPN past-hour remarks still come from the tipping bucket
- Accumulation keeps counting from zero after the wrap and holds while dry

**Bench checklist reference:** AtmosVUE 30 accumulation range (manual omits the field; layout per pres_weather.c)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 10800 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 270 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 270 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 180 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 90 | one line per 30 s |
| TSS-928 | `tss928.txt` | 270 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 45 | one row per minute |
| CS700H rain | `rain.txt` | 45 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Dry | accumulation 995.00 |
| 0:05 | 15 min | Heavy rain 30 mm/h (+2.5 mm every 5 min) | accumulation passes 999.99 about 10 min into the rain and restarts at 0.00 |
| 0:20 | 15 min | Moderate rain 5 mm/h | accumulation continues from zero |
| 0:35 | 10 min | Dry | accumulation holds |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
