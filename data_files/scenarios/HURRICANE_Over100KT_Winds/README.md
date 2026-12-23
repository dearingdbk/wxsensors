# HURRICANE_Over100KT_Winds

**Winds above 100 KT in a tropical-cyclone style event**

Steady 105-145 KT winds with and without peaks, heavy rain and very low pressure.

## Run time

Run all sensor emulators together for **26 min (26 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Winds > 100 KT with and without gust are reportable (3-digit speed)
- WO75 maximum is 75 m/s (about 145.8 KT); 145 KT is the top case

**Bench checklist reference:** Wind: > 100 KT

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 6240 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 156 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 156 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 104 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 52 | one line per 30 s |
| TSS-928 | `tss928.txt` | 156 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 26 | one row per minute |
| CS700H rain | `rain.txt` | 26 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 6 min | 105 KT steady | dddvvKT with 105 |
| 0:06 | 6 min | 125 KT steady | 125 KT |
| 0:12 | 8 min | 110 KT with 140 KT peaks | 110G140KT |
| 0:20 | 6 min | 145 KT steady | 145 KT (near sensor limit) |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
