# wxsensors

Weather Sensor Emulation Scripts and Programs

## Overview

wxsensors is a collection of C programs designed to emulate various meteorological sensors over RS-485/RS-422/RS-232/SDI-12 serial connections, or, for the rain gauge and the aspirated shield fan, over a Raspberry Pi GPIO line. The serial emulators read pre-recorded sensor data from text files and transmit it over serial ports, mimicking the behavior and protocols of real weather instrumentation.

This project is useful for:
- Testing data acquisition systems without physical sensors
- Developing and debugging weather station software
- Training and educational purposes
- Validating communication protocols before field deployment

Each running program emulates **one** sensor. To emulate several sensors, run several instances, each on its own serial port (or TCP port, see [Serial Port Configuration](#serial-port-configuration)).

## Architecture

Each sensor emulator follows a common architecture:
- **Receiver thread**: Listens for and parses incoming serial commands
- **Sender thread**: Transmits sensor data continuously or on-demand (polled mode)
- **Signal thread**: Waits for `SIGINT`, `SIGTERM` or `SIGQUIT` (Ctrl-C), sets the `atomic_bool terminate` flag and wakes the other threads so they can join and the program can close the serial port cleanly
- **Protocol handling**: Implements sensor-specific data framing with STX/ETX and checksums as required.

A few programs add a thread of their own: `tss928` has a data thread that feeds the strike counters, `cs700h` (rain) has a reader and a GPIO sender, and `fan_sim` has a keyboard input thread.

Shared code lives in `common/` and `include/` (serial port setup, console output, file reading, CRC/checksum helpers, and one `*_utils` pair per sensor). Every `.c` file in `common/` is linked into every program.

## Supported Sensors

| Sensor | Manufacturer | Type | Description |
|--------|--------------|------|-------------|
| WindObserver 75 | Gill Instruments | Wind | Ultrasonic anemometer measuring wind speed (0-75 m/s) and direction (0-359°) |
| HC2A-S3 | Rotronic | Temperature/Humidity | HygroClip2 T/RH probe (-50°C to +100°C, 0-100% RH) housed in Apogee TS-100 aspirated shield |
| AtmosVue30 | Campbell Scientific | Present Weather | Multi-variable sensor providing visibility (10 m to 30 km), precipitation type/intensity, and WMO weather codes |
| DSP8100 | GE Druck  | Pressure | Barometric pressure sensor emulator (one sensor per instance, optional RS-485 address) |
| PTB-330 | Vaisala   | Pressure | Barometric pressure sensor emulator |
| SkyVUE8 | Campbell Scientific | Cloud Height | Cloud base height and sky condition sensor emulator |
| BTD-300 | Biral | Lightning | Lightning detection sensor emulator |
| TSS-928 | Vaisala | Lightning | Lightning detection sensor emulator |
| 0872F1  | Goodrich | Ice Detector | Ultrasonic axially vibrating tube ice accumulation detector |
| CS700H  | Campbell Scientific | Rain | Tipping bucket rain gauge, emulated as tip pulses on a GPIO pin |
| Fan tachometer | (Apogee TS-100 shield fan) | Aspirated shield fan | Tach pulses on a GPIO pin, RPM adjustable with the arrow keys |

## Supported Commands

Each emulator answers the command set of the sensor it emulates. Commands are sent on the serial port and end with a carriage return (`\r`) unless the sensor's protocol says otherwise. The tables below list the commands each emulator recognises. Some commands are recognised but only partly implemented; the header comment of each source file has the details.

<details>

<summary><h3> Sensor WindObserver 75 </h3></summary>

### Sensor WindObserver 75 (Gill ASCII protocol)
| Command | Description |
| :--- | :--- |
| `A` to `Z` | Poll: send the next line of the data file as one message (the letter is the unit address) |
| `?` | Switch a polled mode to continuous output |
| `!` | Switch a continuous mode to polled output |
| `&` | Send the unit identification message |
| `*` | Enter configuration mode (`M1`-`M5` units, `O1`-`O3` output format, `H1`-`H10` output rate) |

Data is sent as `<STX>A,284,000.54,M,00,<ETX>01<CR><LF>` (address, direction, speed, units, status, then a two digit hex XOR checksum).

</details>

<details>

<summary><h3> Sensor HC2A-S3 </h3></summary>

### Sensor [HC2A-S3](https://s.campbellsci.com/documents/us/manuals/hc2s3.pdf)
| Command | Description |
| :--- | :--- |
|`{F00RDD}`| `<{> <ID> <Address> <RDD> <}>` Read the next data line. The address is two digits, 00-99. |
|`{F00REN}`, `HCA`, `LGC`, `ERD`, `TID`, `HRD` | Recognised, but not implemented (no reply) |


### {F00RDD} Response
`{F00rdd 001;4.45;%RH;000;=;20.07;°C;000;=;nc;---.-;°C;000; ;001;V1.7;0060568338;HC2-S3;000}`

</details>

<details>

<summary><h3> Sensor AtmosVue30 </h3></summary>

### Sensor AtmosVue30
| Command | Description |
| :--- | :--- |
| `POLL:<id>:0:<crc>:` | Poll the sensor for one message |
| `GET:<id>:0:<crc>:` | Retrieve the current user settings |
| `SET:<id>:<params>:<crc>:` | Configure settings (saved) |
| `SETNC:<id>:<params>:<crc>:` | Configure settings (temporary, not saved) |
| `MSGSET:<id>:<hex>:<crc>:` | Configure the message format |
| `ACCRES:<id>:0:<crc>:` | Reset the precipitation accumulation |

Commands are wrapped in `<STX>` and `<ETX>`, and the CRC is CRC-16/XMODEM.

</details>

<details>

<summary><h3> Sensor SkyVUE8 </h3></summary>

### Sensor SkyVUE8
| Command | Description |
| :--- | :--- |
| `POLL <id> [message]` | Request a message, answered from the next data file line |

The Campbell terminal-mode commands (`OPEN`, `CLOSE`, `STATUS`, `SERIAL`, `MCFG` ...) are listed in the header of `ceilometer.c`, but only `POLL` is implemented.

</details>

<details>

<summary><h3> Sensor DSP8100 </h3></summary>

### Sensor DSP8100 (Druck DPS8000 series protocol)
| Command | Description |
| :--- | :--- |
| `R`, `*R` | Get the current pressure (the second form includes the units) |
| `I`, `*I`, `0:I` | Transducer identity and setup information |
| `A,<interval>` / `A,<format>,<interval>` / `A,?` | Set or query the auto-send interval (0 = off) |
| `N,<address>` / `N,?` | Set or query the device address (0-98, 0 = direct mode) |
| `F`, `U`, `*U`, `B`, `X` | Filter, units, global wait and status settings |
| `C`, `H`, `M`, `O`, `P`, `S`, `W` | PIN protected calibration, message, communication, PIN, offset and write commands |

In network mode a command is prefixed with the address (`<address>:<command>`). A command addressed to another device is ignored by this instance.

</details>

<details>

<summary><h3> Sensor BTD-300 </h3></summary>

### Sensor [BTD-300](https://www.biral.com/wp-content/uploads/2023/04/106543.04F.pdf)
| Command | Description |
|---------|-------------|
| `RUN` | Enable continuous data output mode (sensor starts in this mode, one `DATA:` message every 2 seconds) |
| `STOP` | Disable continuous mode  |
| `SITE?` | Reply with the site (sensor) address |
| `R?` | Recognised, but the self-test message is not implemented (no serial reply) |
| `DIST?` | Request distance limits |
| `DISTDEF` | Reset the flash distance limits to FAA Defaults 5,10,20,30 NM |
| `DISTx,yyyy` | Set Distance Limits x == 0-OH, 1-V, 2-ND, 3-FD. yyyy == decametres |
| `SN?` | Request sensor serial number |

`RUN` and `STOP` answer `COMMAND NOT ALLOWED` if the sensor is already in that mode. The other commands in the Biral manual (`PV?`, `RTC?`, `LOCAL?`, `LEVEL?`, `RELAY?`, `HYST?`, `W?`, `DOSITE`, `RST`) are not implemented.

</details>

<details>

<summary><h3> Sensor TSS-928</h3></summary>

### Sensor TSS-928
| Command | Description |
|---------|-------------|
| `A`	| send a present weather message. (default)
| `B` 	| send a status message.
| `C` 	| send a selftest message.
| `D` 	| reset the sensor.
| `E` 	| perform a type test.
| `F` 	| send a system run time message.
| `G` 	| send a version message.
| `H` 	| set the data output message. Arguments [0-2] 0 == Poll.
| `I` 	| set the distance unit. Arguments [1-3] 1 == miles. (NOT IMPLEMENTED, only for the TSS924)
| `J` 	| set the aging interval. Arguments [1-4] 1 == 15 minutes.
| `K` 	| set diagnostic mode, and run a test. Arguments [1-3].
| `L` 	| set the angle of rotation. Arguments [0-359] 0 default.
| `N` 	| set the current time. Arguments [0-23]:[0-59]:[0-59] 00:00:00 default.
| `P` 	| return the # of optical and enable crossings. Arguments [0] 0 resets the count.
| `R` 	| return the average and standard deviation of the last 20 E/B rations.
| `? or *?` | list available commands.
| `*DEF` | restore default settings.
| `*STATUS` | send a status message.
| `*SELFTEST` | send a selftest message.
| `*RESET` | reset the sensor.
| `*VERSION` | send a version message.
| `*FORMAT` | set the data output message. Arguments [0-2] 0 == Poll.
| `*TIME` | set the current time. Arguments [0-23]:[0-59]:[0-59] 00:00:00 default.
| `*NOISE` | return the # of optical and enable crossings. Arguments [0] 0 resets the count.
| `*EBRATIO` | return the average and standard deviation of the last 20 E/B rations.

</details>

<details>

<summary><h3> Sensor PTB-330 </h3></summary>

### Sensor [PTB-330](https://docs.vaisala.com/viewer/book-attachment/kZW4tXhynko07HLEqbcq3Q/xy6s8h~KZ_iCT2U9pW5CMw-kZW4tXhynko07HLEqbcq3Q)
| Command | Description |
| :--- | :--- |
| `R`        		| Start continuous output (RUN mode)
| `S`        		| Stop continuous output (STOP mode)
| `SEND`    	  	| Request a single measurement message
| `INTV`      		| Set/Query continuous output interval (0-255 s/min/h/d)
| `?`     	    	| Show device information (SN, SW version, etc.)
| `VERS`   	   		| Display product name and software version
| `SNUM`    	  	| Show serial numbers for device and modules
| `ERRS`      		| List and clear unacknowledged error flags
| `HELP`      		| Display list of available serial commands
| `UNIT <u/q>` 		| Set units (hPa, mbar, bar, kPa, Pa, inHg, mmH2O, inH2O, mmHg, torr, psi)
| `FORM <str>` 		| Set custom output format string (`FORM ??` lists the variables)
| `SMODE <m>`  		| Set start mode (STOP, POLL, RUN, SEND)
| `ADDR <a>`   		| Set device address for RS-485 networking (0-255)
| `OPEN <a>` / `CLOSE` | Open or close the line in POLL mode
| `SERI <b p d s>`	| Set baud, parity, data bits, stop bits (only stored and reported)
| `ECHO <on/off>` 	| Set the echo flag (only stored and reported)
| `SDELAY`, `HHCP`, `HQNH`, `HQFE`, `TQFE`, `PSTAB`, `AVRG`, `...` | Recognised, but stubs

</details>

<details>

<summary><h3> Sensor 0872F1 </h3></summary>

### Sensor 0872F1 (Goodrich ice detector)
| Command | Description |
| :--- | :--- |
| `Z1` | Send routine data (`ZP` pass or `ZD` de-icing, with the probe frequency) |
| `Z3XX` | Activate the de-ice heaters for XX seconds (01-60), replies `ZDOK` |
| `Z4` | Perform extended diagnostics |
| `F4` | Field calibration (recalibrate probe frequency to 40,000 Hz) |

</details>

## Output Format

Framing and checksums are specific to each sensor, see the header comment of each source file:

| Sensor | Framing | Checksum |
|--------|---------|----------|
| WindObserver 75 | `<STX>data<ETX>checksum<CR><LF>` | 2 hex digits, XOR of the data bytes |
| HC2A-S3 | `{...}` reply, then checksum character and `<CR>` | Rotronic checksum character |
| AtmosVue30 | `<STX>fields CRC<ETX><CR><LF>` | CRC-16/XMODEM, 4 hex digits |
| SkyVUE8 | `<SOH>...<STX>data<ETX>...<EOT>` | CRC-16 |
| 0872F1 | `<STX><CR><LF>data CC<ETX><CR><LF>` | 8-bit sum |
| PTB-330 | Set with the `FORM` command | Set with the `FORM` command |
| DSP8100 | `value<CR>` | None |
| BTD-300 | `DATA:,...<CR><LF>` | None |
| TSS-928 | Text lines ending `<CR><LF>` | None |

## Dependencies

- GCC compiler
- POSIX threads (pthread)
- Linux serial port support
- `pkg-config`, GTK 3 and libgpiod (the makefile checks for both, even for a sensors-only build)

```bash
# C build essentials package.
sudo apt install build-essential pkg-config

# GTK-3 Libraries (the makefile requires them, the GUI itself is built with `make gui`).
sudo apt install libgtk-3-dev

# GPIO Line Support for Raspberry Pi (rain and fan_sim). libgpiod v1 and v2 are both supported.
sudo apt install libgpiod-dev gpiod

# add the user to the dialout group, enabling access to serial devices.
sudo usermod -aG dialout $USER && logout

# add the moreutils package if you want to time the different programs.
sudo apt install moreutils

# optional: socat for virtual serial ports and serial-over-TCP, doxygen for the source documentation.
sudo apt install socat doxygen
```

## Building

The makefile expects the source directory to be named `wxsensors` (`SRC_DIR = ../wxsensors`), and writes `bin/` and `obj/` to the directory you run `make` from.

```bash
# Build only the sensors (default, sanitizers on)
make

# Build only the GUI
make gui

# Build everything (sensors + GUI)
make full

# Clean all
make clean

# Build only the sensors with sanitize options on
make sanitize

# Build only the sensors with sanitize options off
make nosanitize

# Build everything sanitize options on
make full-sanitize

# Build everything sanitize options off
make full-nosanitize
```

By default the programs are built with AddressSanitizer and UndefinedBehaviorSanitizer (`sanitize=1`). Use `make sanitize=0` (or `nosanitize`) for a build without them.

One executable is built for every folder that contains a `.c` file, with the same name as the folder. Executables are output to `bin/<folder>/<folder>`, for example `bin/wind/wind` and `bin/rain/rain`. The `rain` and `fan_sim` folders are built with the libgpiod flags.

## Usage

Press `Ctrl-C` to stop any emulator. It closes the serial port and exits cleanly.

```bash
# General usage pattern (serial sensors)
<sensor> <data_file> [serial_port] [baud_rate] [RS232|RS422|RS485|SDI12]

# GPIO sensors
rain <data_file> [gpio_chip] [gpio_pin]
fan_sim <gpio_chip> [gpio_pin] [max_rpm]

# Timing
<sensor> <data_file> [serial_port] [baud_rate] [RS232|RS422|RS485|SDI12] | ts '[%Y-%m-%d %H:%M:%.S]'

# Examples
bin/wind/wind /path/to/wind_data.txt
bin/wind/wind /path/to/wind_data.txt /dev/ttyUSB0 9600 RS485
bin/rh_temp/rh_temp /path/to/rh_temp_data.txt /dev/ttyUSB1 19200 RS422
bin/dsp8100/dsp8100 /path/to/pressure.txt /dev/ttyUSB2 9600 RS485 5 2
bin/rain/rain data_files/rain/rain_data.txt /dev/gpiochip15 17
bin/fan_sim/fan_sim /dev/gpiochip15 27 6000
```

To change an argument you must supply every argument before it.

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| data_file | (required) | Path to file containing sensor data to transmit |
| serial_port | /dev/ttyUSB0 | Serial device (must match `/dev/tty(S\|USB\|ACM\|V\|v\|pts/)[0-9]+`, so real ports and the `/dev/ttyV0` style socat links are accepted) |
| baud_rate | per sensor, see below | Serial baud rate |
| mode | RS485 | Serial mode: RS232, RS422, RS485, or SDI12. RS232 is set up the same way as RS422 (full duplex, no RTS control). An unknown value gives RS485. |

Default baud rates:

| Program | Default baud rate |
|---------|-------------------|
| `wind`, `dsp8100`, `tss928`, `btd300` | 9600 |
| `rh_temp` | 19200 |
| `pres_weather` | 38400 |
| `ceilometer` | 115200 |
| `ptb330` | 4800 |
| `ice` | 2400 |

Extra arguments:

| Program | Extra arguments |
|---------|-----------------|
| `dsp8100` | `[address] [column]` after the mode. `address` is the RS-485 address (0 = direct mode, the default). `column` is the comma separated field of the data file to read the pressure from (1 = first, the default), so several instances can share one multi-column file. |
| `tss928` | A sixth argument, any text, turns on error test mode. |
| `rain` | `[gpio_chip] [gpio_pin]`, defaults `/dev/gpiochip15` and BCM pin 17. |
| `fan_sim` | `<gpio_chip>` is required, `[gpio_pin]` defaults to BCM pin 27, `[max_rpm]` defaults to 6000. Up and Down arrows change the RPM in steps of 100, starting at 3000. |

The GPIO chip for a Raspberry Pi 5 was `/dev/gpiochip4` until September 2026, and is now `/dev/gpiochip15`. Earlier boards use `/dev/gpiochip0`.

## Data Files

Each emulator reads line-by-line from a data file, cycling back to the beginning when EOF is reached. Data files should contain one sensor reading per line in the appropriate format for that sensor type.

Example data files are provided in the `data_files/` directory, one folder per sensor type:

| Sensor | Line format | Example |
|--------|-------------|---------|
| WindObserver 75 | `address,direction,speed[,status]` | `A,284,000.54` |
| HC2A-S3 | `RH,RH alarm,temp,temp alarm,alarm byte` (the alarm fields default to 0). Lines that are not numbers are skipped. | `45.62,0,22.14,0,0` |
| AtmosVue30 | One complete message 14 (33 space separated fields) | see `data_files/pres_weather/` |
| SkyVUE8 | One message per line | see `data_files/ceilometer/skyvue8_test_data.txt` |
| DSP8100 | Pressure in the chosen column, other columns ignored | `1013.25,1013.24,1013.26,...` |
| PTB-330 | `P1,P2,P3,TP1,TP2,TP3,Err1,Err2,Err3,Pavg,Trend,Tendency` | `1013.25,1013.24,1013.26,23.4,23.5,23.2,0,0,0,1013.25,0.00,0` |
| BTD-300 | `DATA:,ID,DDMMYY,HHMMSS,flashes,warning,flags,selftest,` then 4 flash groups. The date and time are replaced with the current time when sent. | `DATA:,01,131125,142809,0,0,00,OOOOO,000000,000000,000,00000,000,...` |
| TSS-928 | 19 comma separated fields: 8 NEAR counts (N..NW), 8 DIST counts (N..NW), overhead, cloud, temperature in °C. One line is read every 10 seconds. | `1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,20` |
| 0872F1 | `RH,temp_C,precip_phase (0-4),precip_rate_mm_per_h` | `98.84,-4.2,3,1.5` |
| CS700H | `mm_per_hour,duration_seconds` | `30,60` (30 mm/hr of rain for 60 seconds, a rate of 0 is dry) |

Some files in `data_files/` are in an older layout that the current programs do not read (for example `rh_temp/rh_temp_data.txt`, which holds complete HC2A replies, and `ice/ice_data2.txt`). Use the files named above or the ones matching the format in the table.

## Serial Port Configuration

For consistent USB serial device naming, create a udev rule:

1. Find your device's Vendor ID and Product ID:
```bash
   lsusb | awk '{print $6}'
```

2. Create a udev rule in `/etc/udev/rules.d/usb-serial.rules`:
```
   SUBSYSTEM=="tty", ATTRS{idVendor}=="<VENDOR_ID>", ATTRS{idProduct}=="<PRODUCT_ID>", SYMLINK+="ttyUSB_wind"
```

3. Reload udev rules:
```bash
   sudo udevadm control --reload-rules
   sudo udevadm trigger
```

Note the symlink name must still match the pattern in [Parameters](#parameters), so `ttyUSB_wind` above would be refused. Use a name such as `ttyUSB5` or `ttyV5`.

### Virtual serial ports and TCP

The programs can be pointed at a virtual serial port, so the software under test can be on the same machine or on another one. The `service_files/` folder has two systemd units, described in `service_files/README.txt`:

- `socat-pty.service` creates a linked pair of virtual serial ports, `/dev/ttyV0` and `/dev/ttyV1`. Point an emulator at one end and the software under test at the other.
- `socat-tcp.service` listens on TCP port 3030 and connects it to `/dev/ttyV0`, to reach an emulator over the network.

Copy both to `/etc/systemd/system/` and enable them:
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now socat-pty.service socat-tcp.service
ls -la /dev/ttyV0 /dev/ttyV1
```

## GUI Control Panel

`make gui` builds `bin/sensor_control`, a GTK 3 window that starts and stops the emulators. Run it from the directory that contains `bin/` and `data_files/`:

```bash
bin/sensor_control
```

Each sensor has a status LED (green running, red stopped), an editable flags entry (the command line arguments passed to the sensor), and Start and Stop buttons. There are also Start All and Stop All buttons. Stop sends `SIGTERM` to the sensor's process group, and `SIGKILL` if it has not exited after 3 seconds.

The sensors shown are listed in the `sensor_defs[]` table at the top of `sensor_control/sensor_control.c`, with the default flags for each. Add a line there to add a sensor (up to `MAX_SENSORS`, 10). The table currently lists `wind`, `rh_temp`, `pres_weather`, `ptb330`, `ceilometer`, `tss928`, `ice`, `rain` and `fan_sim`; `dsp8100` and `btd300` are not in it.

## Documentation

The source files carry Doxygen comments (`@file`, `@brief`, `@param`, `@return`). To build the HTML documentation, create a Doxyfile and set at least:

```
OPTIMIZE_OUTPUT_FOR_C = YES
EXTRACT_STATIC        = YES
INPUT                 = <sensor folder> include common
```

then run `doxygen Doxyfile`.

## Project Structure
```
wxsensors/
├── include/              # Shared header files
│   ├── atmosvue30_utils.h
│   ├── btd300_utils.h
│   ├── console_utils.h
│   ├── crc_utils.h
│   ├── dsp8100_utils.h
│   ├── file_utils.h
│   ├── g0872f1_utils.h
│   ├── hc2a_utils.h
│   ├── ptb330_utils.h
│   ├── q1_31.h
│   ├── serial_utils.h
│   ├── skyvue8_utils.h
│   ├── tss928_utils.h
│   └── windobserver75_utils.h
├── common/               # Shared source files
│   ├── atmosvue30_utils.c
│   ├── btd300_utils.c
│   ├── console_utils.c
│   ├── crc_utils.c
│   ├── dsp8100_utils.c
│   ├── file_utils.c
│   ├── g0872f1_utils.c
│   ├── hc2a_utils.c
│   ├── ptb330_utils.c
│   ├── serial_utils.c
│   ├── skyvue8_utils.c
│   ├── tss928_utils.c
│   └── windobserver75_utils.c
├── wind/                 # Gill WindObserver 75 emulator
│   └── windobserver75.c
├── rh_temp/              # Rotronic HC2A-S3 emulator
│   └── tmp_rh_listen.c
├── pres_weather/         # Campbell Scientific AtmosVue30 emulator
│   └── pres_weather.c
├── dsp8100/              # Druck DSP-8100 barometric pressure emulator
│   └── dsp8100.c
├── ptb330/               # Vaisala PTB-330 barometric pressure emulator
│   └── ptb330.c
├── tss928/               # Vaisala TSS-928 lightning sensor emulator
│   └── tss928.c
├── ceilometer/           # Campbell Scientific SkyVue8 Ceilometer emulator
│   └── ceilometer.c
├── ice/                  # Ice Accumulation Detection emulator
│   └── ice.c
├── btd300/               # Biral BTD-300 Lightning sensor emulator
│   └── btd300.c
├── rain/                 # Rain tipping bucket sensor emulator (GPIO)
│   └── cs700h.c
├── fan_sim/              # Aspirated Shield Fan Tachometer Signal emulator (GPIO)
│   └── fan_sim.c
├── sensor_control/       # Graphical User Interface Program
│   └── sensor_control.c
├── service_files/        # systemd units for virtual serial ports and serial over TCP
│   ├── README.txt
│   ├── socat-pty.service
│   └── socat-tcp.service
├── data_files/           # Sample sensor data files, one folder per sensor type, and a scenarios/ folder with ~37 bench test weather events.
├── bin/                  # Compiled executables (generated)
├── obj/                  # Object files (generated)
├── images/               # Related images of analog connections and Raspberry Pi pinout.
├── makefile
├── LICENSE.md
└── README.md
```

## License

Copyright (C) 2025

This project is licensed under the GNU General Public License v3.0 - see the [LICENSE](LICENSE.md) file for details.

This project is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the [GNU General Public License]

## Author

Bruce Dearing

## Contributing

[Add contribution guidelines here]
