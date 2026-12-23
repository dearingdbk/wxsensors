# SKY_Coverage_Summation_FEW_to_OVC

**Sky cover from cloud-hit fraction, single and multiple layers**

The ceilometer reports hits only; the AWOS derives FEW/SCT/BKN/OVC from the fraction of samples with a hit over 30 min. Each window below is 30 min.

## Run time

Run all sensor emulators together for **3:30 (210 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- FEW (1-2 oktas) / SCT (3-4) / BKN (5-7) / OVC (8) from hit fractions 25% / 50% / 75% / 100%
- Multiple layers use summative cover (no FEW above BKN, upper layers get the sum)
- Clear after cloud: NCD or CLR BLO

**Bench checklist reference:** Sky condition: coverage / summation

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 50400 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 1260 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 1260 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 840 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 420 | one line per 30 s |
| TSS-928 | `tss928.txt` | 1260 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 210 | one row per minute |
| CS700H rain | `rain.txt` | 210 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 30 min | One layer 2500 ft, 25% hits | FEW025 |
| 0:30 | 30 min | One layer 2500 ft, 50% hits | SCT025 |
| 1:00 | 30 min | One layer 2500 ft, 75% hits | BKN025 |
| 1:30 | 30 min | One layer 2500 ft, 100% hits | OVC025 |
| 2:00 | 30 min | Two layers: 1500 ft 25%, 3500 ft 50% | FEW015 BKN035 (summative 75%) |
| 2:30 | 30 min | Three layers: 1200/2800/6000 ft at 20% each | FEW012 FEW028 SCT060 (summative) |
| 3:00 | 30 min | Clear | NCD / CLR BLO 120 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
- Temperature, dew point and pressure carry a slow small drift (about +/-0.5 C, +/-0.35 hPa) so the stuck-sensor QC checks stay quiet.
