# FREEZING_Precip_Matrix_T_le_0C

**Freezing-precipitation matrix at T = -3 C**

Table 2 of the bench checklist: present-weather type x icing detector state at T <= 0 C (9 types x ICE/no ICE = 18 cases, 6 min each). This file adds sensor-reported FZDZ and FZRA, which the AtmosVUE can output (Table C-2 note 3). No-ICE cases run first, ICE cases last, because ice stays on the probe until a de-ice cycle (Z3) clears it.

## Run time

Run all sensor emulators together for **1:53 (113 min)**, started at the same moment. Every data file covers exactly this period and loops back to the first line at end of file. The first 5-15 min are settling time before the first test case.

## What it tests

- Sensor-reported FZRA/FZDZ with and without ICE (not in Table 2: check they stay FZRA/FZDZ)
- Positive ICE + RA/DZ -> FZRA/FZDZ at <= 0 C
- ICE + PL/SG/SN/UP -> unchanged type + RMK ICE ON INDICATOR at <= 0 C (SN: nil RMK above 0 C)
- PL/SG at > 0 C -> reported as RA (possible GS/GR)
- ICE with nil precipitation at <= 0 C -> RMK ICE ON INDICATOR
- Wet snow false-alarm check (-SN with ICE)

**Bench checklist reference:** Present weather: Table 2 freezing precipitation matrix, T <= 0 (T missing and PWS missing rows need a bench action, see INDEX)

## Data files (folder `data_files/`)

| Sensor | File | Lines | Cadence |
|---|---|---|---|
| WindObserver 75 | `wind.txt` | 27120 | 4 Hz, one line per 0.25 s |
| HC2A | `rh_temp.txt` | 678 | one line per 10 s |
| PTB-330 (also point DSP8100 at this file) | `ptb330.txt` | 678 | one line per 10 s |
| AtmosVUE 30 | `pres_weather.txt` | 452 | one line per 15 s |
| SkyVUE 8 | `ceilometer.txt` | 226 | one line per 30 s |
| TSS-928 | `tss928.txt` | 678 | one line per 10 s (polled every 60 s) |
| 0872F1 ice | `ice.txt` | 113 | one row per minute |
| CS700H rain | `rain.txt` | 113 | one line per 60 s block |

All files are generated from one timeline, so wind, temperature, pressure, visibility, present weather, cloud, lightning and ice agree at every moment. The DSP8100 uses the PTB-330 file. No BTD-300 file is provided.

## Timeline

| Start | Length | Step | Expected AWOS behaviour |
|---|---|---|---|
| 0:00 | 5 min | Settle |  |
| 0:05 | 6 min | NIL PCPN, ICE nil | Table 2 row: NIL PCPN / nil / T <= 0 |
| 0:11 | 6 min | Drizzle, ICE nil | Table 2 row: Drizzle / nil / T <= 0 |
| 0:17 | 6 min | Rain, ICE nil | Table 2 row: Rain / nil / T <= 0 |
| 0:23 | 6 min | Ice pellets, ICE nil | Table 2 row: Ice pellets / nil / T <= 0 |
| 0:29 | 6 min | Snow grains, ICE nil | Table 2 row: Snow grains / nil / T <= 0 |
| 0:35 | 6 min | Snow, ICE nil | Table 2 row: Snow / nil / T <= 0 |
| 0:41 | 6 min | Unknown precip, ICE nil | Table 2 row: Unknown precip / nil / T <= 0 |
| 0:47 | 6 min | Freezing drizzle (sensor -FZDZ), ICE nil | Table 2 row: Freezing drizzle (sensor -FZDZ) / nil / T <= 0 |
| 0:53 | 6 min | Freezing rain (sensor -FZRA), ICE nil | Table 2 row: Freezing rain (sensor -FZRA) / nil / T <= 0 |
| 0:59 | 6 min | NIL PCPN, ICE detected | Table 2 row: NIL PCPN / ICE / T <= 0 |
| 1:05 | 6 min | Drizzle, ICE detected | Table 2 row: Drizzle / ICE / T <= 0 |
| 1:11 | 6 min | Rain, ICE detected | Table 2 row: Rain / ICE / T <= 0 |
| 1:17 | 6 min | Ice pellets, ICE detected | Table 2 row: Ice pellets / ICE / T <= 0 |
| 1:23 | 6 min | Snow grains, ICE detected | Table 2 row: Snow grains / ICE / T <= 0 |
| 1:29 | 6 min | Snow, ICE detected | Table 2 row: Snow / ICE / T <= 0 |
| 1:35 | 6 min | Unknown precip, ICE detected | Table 2 row: Unknown precip / ICE / T <= 0 |
| 1:41 | 6 min | Freezing drizzle (sensor -FZDZ), ICE detected | Table 2 row: Freezing drizzle (sensor -FZDZ) / ICE / T <= 0 |
| 1:47 | 6 min | Freezing rain (sensor -FZRA), ICE detected | Table 2 row: Freezing rain (sensor -FZRA) / ICE / T <= 0 |

## Notes

- WindObserver status code is 60 (heater enabled and OK) on every line unless the timeline says otherwise (status 04 marks invalid samples).
- AtmosVUE 30 SYNOP and METAR codes follow the AtmosVUE 30 manual Tables C-1 and C-2.
- Dew point is derived from T and RH with the Sonntag/Magnus formula (a=17.62, b=243.12 over water). If the AWOS uses a different formula, values on a rounding boundary can differ by one step.
- AtmosVUE 30 lines have 33 fields: particle count is an integer 0-7200 (about 128 per mm/h in rain, 100 otherwise, capped), then intensity (mm/h), then accumulation (mm, integrates the intensity from the start of the file, 0.00-999.99 then restarts at 0). The file loops, so accumulation drops back to its start value at each loop, like an ACCRES.
- Expected-behaviour text is taken from the bench checklist wording; check it against your configured AWOS rules.
