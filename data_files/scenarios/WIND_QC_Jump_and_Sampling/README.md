# WIND_QC_Jump_and_Sampling

**Wind jump QC and valid-sample percentage**

Step changes in the 2-min mean wind around the 20 KT and 40 KT jump limits, then invalid-sample fractions around the 75% rule.

## Run time

Run all sensor emulators together for **1:02 (62 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Jump > 20 KT (suspect) and > 40 KT (fail) between successive 2-min means
- Less than 75% valid samples in 2 min: wind suppressed (WIND MISG)
- Invalid lines use WO75 status 04 (axis 1 and 2 failed)

**Bench checklist reference:** Wind QC: jump, sampling

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 14880 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 372 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 372 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 248 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 124 | one line per 30 s |
| TSS-928 | `tss928.txt` | 372 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 62 | one row per minute |
| CS700H rain | `rain.txt` | 62 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 8 min | Settle 10 KT |  |
| 0:08 | 5 min | Step to 25 KT | jump 15 KT: pass |
| 0:13 | 5 min | Back to 10 KT |  |
| 0:18 | 5 min | Step to 32 KT | jump 22 KT: suspect |
| 0:23 | 5 min | Back to 10 KT |  |
| 0:28 | 5 min | Step to 52 KT | jump 42 KT: fail |
| 0:33 | 5 min | Back to 10 KT |  |
| 0:38 | 6 min | 20% of lines status 04 | 80% valid: reported |
| 0:44 | 6 min | 30% of lines status 04 | 70% valid: suppressed |
| 0:50 | 6 min | 100% of lines status 04 | 0% valid: missing |
| 0:56 | 6 min | Valid again | wind resumes |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
