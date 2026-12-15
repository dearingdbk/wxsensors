/*
 * File:     dsp8100.c
 * Author:   Bruce Dearing
 * Date:     16/01/2026
 * Version:  2.0
 * Purpose:  Emulates a single Druck DPS8100 Barometric Pressure Sensor over RS-485/RS-422/USB.
 *           Each running instance of this program is ONE sensor. To emulate several sensors,
 *           run several instances (separate serial ports, or one shared RS-485 bus with a
 *           different address for each instance).
 *
 *           This program sets up a serial connection with two threads:
 *            - Receiver thread: parses and responds to incoming commands
 *            - Sender thread: periodically transmits pressure data when in auto-send mode
 *
 *           Supported commands (per Druck DPS8000 series protocol):
 *             Measurement Commands:
 *               R        - Get current pressure reading
 *               *R       - Get pressure reading with units
 *
 *             Information Commands:
 *               I        - Get transducer identity and setup information
 *               *I       - Get formatted identity information
 *               0:I      - Global identity request (network mode, returns serial number)
 *
 *             General Setup Commands:
 *               A,<interval>              - Set auto-send interval (0.01-9999 sec, 0=off)
 *               A,<format>,<interval>     - Set output format and interval
 *               A,?                       - Query auto-send settings
 *               N,<address>               - Set device address (0-98, 0=direct mode)
 *               N,?                       - Query device address
 *               F,<filter>                - Set filter number (0-5)
 *               F,<filter>,<prescaler>    - Set filter and measurement speed
 *               F,?                       - Query filter settings
 *               U,<unit>                  - Set pressure units (0-24)
 *               *U                        - Interactive - Set pressure units (0-24)
 *               U,?                       - Query pressure units
 *               *U,?                      - Query pressure units formatted.
 *               B,<wait>                  - Set global wait interval for network mode
 *               B,?                       - Query wait interval
 *               X,?                       - Status check
 *
 *             PIN-Protected Commands:
 *               C,<PIN>,1,<P1>            - First calibration point
 *               C,<PIN>,2,<P2>            - Second calibration point
 *               C,?                       - Query calibration settings
 *               H,<PIN>,<pressure>        - Change slope/span
 *               H,?                       - Query slope
 *               M,<PIN>,<message>         - Set user message (16 chars max)
 *               M,?                       - Query user message
 *               O,<PIN>,<baud>,<parity>,<databits>,<stopbits>,<termchars> - Set comm settings
 *               O,?                       - Query communication settings
 *               P,<old_PIN>,<new_PIN>     - Change PIN
 *               P,?                       - Query if PIN is set
 *               S,<PIN>,<pressure>        - Set offset
 *               S,<PIN>,X                 - Clear offset
 *               S,?                       - Query offset
 *               W,<PIN>                   - Write settings to non-volatile memory
 *
 *           Output format:
 *             Standard ASCII text: <Pressure value><CR> or <Pressure value><Units><CR>
 *             Communication: 9600 baud (default), 8 data bits, 1 stop bit, no parity
 *             Line termination: <CR> or <CR><LF>
 *
 *           Network mode:
 *             Supports addressed mode with up to 98 devices on an RS-485 bus
 *             Address format: <address>:<command>
 *             Global commands: 0:R, 0:I, 0:B (all devices respond)
 *             A command addressed to a different device is ignored by this instance.
 *
 *           Data includes: barometric pressure (mbar default), status
 *
 * Usage:    dsp8100 <file_path> [serial_port] [baud_rate] [RS232|RS422|RS485] [address] [column]
 *           dsp8100 <file_path> // Defaults: /dev/ttyUSB0, 9600 baud, RS485, address 0 (direct mode), column 1
 *
 *           The data file holds one reading per line. The pressure is taken from the comma separated
 *           field given by [column] (1 = first field, the default), any other fields on the line are
 *           ignored. This lets several instances share one multi-column file, each reading its own
 *           column. One line is consumed for every reading sent (R, *R, or an auto-send message).
 *
 * Sensor:   Druck DPS8100 Barometric Pressure Sensor
 *           - TERPS (Trench Etched Resonant Pressure Sensor) technology
 *           - Digital pressure output with microprocessor
 *           - Pressure range: 600-1100 mbar (typical barometric range)
 *           - Accuracy: ±0.08 mbar (±0.008% FS typical)
 *           - Resolution: 0.001 mbar
 *           - Long-term stability: ±0.02 mbar/year
 *           - Operating temperature: -40°C to +85°C
 *           - Temperature compensation: Internal (automatic)
 *           - Output: RS-232, RS-485, or USB
 *           - Default baud rate: 9600
 *           - Default protocol: RS-485 half-duplex
 *           - Power: 5-32 VDC, 16 mA nominal (RS-485/RS-232), 20 mA (USB)
 *           - Update rate: Configurable via filter settings (10ms to 50s)
 *           - Available pressure units: 25 different units (mbar, Pa, kPa, psi, inHg, etc.)
 *           - Non-volatile memory: Stores configuration, calibration, user message
 *
 * Note:     DPS models have integrated microprocessor and provide digital pressure output only.
 *           RPS models provide raw frequency + diode voltage requiring external calculation.
 *           Temperature is used internally for compensation but not output by DPS models.
 *
 * Aeronautical Parameters (for barometric sensors):
 *           - QFE: Field elevation pressure
 *           - QNH: Nautical height (sea level pressure)
 *           - QFF: Local station pressure reduced to mean sea level
 *           - MSL: Mean sea level pressure
 *
 * Mods:     15/12/2026 - Reworked to emulate one sensor per instance (removed sensor_two,
 *                        sensor_three, sensor_map and address reassignment), restructured to
 *                        match the other sensor programs (ptb330, tss928), added optional
 *                        [address] and [column] arguments.
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <pthread.h>
#include <signal.h>
#include <time.h>
#include <ctype.h>
#include <poll.h>
#include "dsp8100_utils.h"
#include "serial_utils.h"
#include "console_utils.h"
#include "file_utils.h"

#define SERIAL_PORT "/dev/ttyUSB0"   // Adjust as needed, main has logic to take arguments for a new location
#define BAUD_RATE   B9600	     // Adjust as needed, main has logic to take arguments for a new baud rate
#define MAX_CMD_LENGTH 256
#define CPU_WAIT_USEC 10000
#define MAX_FORMAT_NUM 12
#define MIN_TRANS_INTERVAL 0.0f
#define MAX_TRANS_INTERVAL 9999.0f
#define MAX_DEVICE_ADDRESS 98
#define MAX_DATA_COLUMN 32
#define MAX_UNIT_TYPE 24
#define NSEC_PER_SEC 1000000000L
#define DEADLINE_GUARD_NSEC 1000L // 1 us, ensures dsp8100_is_ready_to_send() sees the whole interval elapsed after a timed wait.

#define DEBUG_MODE // Comment this line out to disable all debug prints

#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif

FILE *file_ptr = NULL; // Global File pointer
char *file_path = NULL; // path to file

// Shared state
volatile sig_atomic_t terminate = 0;

int serial_fd = -1;
int data_column = 1; // Which comma separated field of each data line is the pressure, 1 based. Set once in main before any thread starts.
const char *program_name = "unknown";

// This needs to be freed upon exit.
dsp8100_sensor *sensor_one = NULL; // Global pointer to struct for the DPS8100 sensor.

// Synchronization primitives
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER; // protects file_ptr / file access
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER; // protects sensor_one
static pthread_cond_t  sensor_cond; // Moved initialization down to main to allow for CLOCK_MONOTONIC

// Global pointers to receiver, sender and signal threads.
pthread_t recv_thread, send_thread, sig_thread;

bool recv_thread_created = false;
bool send_thread_created = false;
bool sig_thread_created = false;

bool sensor_cond_init = false;

/*
 * Name:         cleanup_and_exit
 * Purpose:      helper function to cleanup the sensor, threads and file descriptors.
 * Arguments:    exit_code, the exit code to send on close.
 *
 * Output:       None.
 * Modifies:     Frees the sensor, closes file descriptors, and serial devices.
 * Returns:      None.
 * Assumptions:
 *
 * Bugs:         None known.
 * Notes:
 */
void cleanup_and_exit(int exit_code) {
    pthread_mutex_lock(&sensor_mutex);
    terminate = 1;
    if (sensor_cond_init) pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);

    if (recv_thread_created) {
        pthread_join(recv_thread, NULL);
        recv_thread_created = false;
    }
    if (send_thread_created) {
        pthread_join(send_thread, NULL);
        send_thread_created = false;
    }

    if (sig_thread_created) {
        pthread_cancel(sig_thread);
        pthread_join(sig_thread, NULL);
        sig_thread_created = false;
    }

    pthread_mutex_destroy(&sensor_mutex);
    pthread_mutex_destroy(&file_mutex);
    if (sensor_cond_init) pthread_cond_destroy(&sensor_cond);

    if (sensor_one) free(sensor_one);
    // Close resources
    if (serial_fd >= 0) {
        tcflush(serial_fd, TCOFLUSH);
        close(serial_fd);
    }
    if (file_ptr) fclose(file_ptr);
    // Cleanup utilities
    console_cleanup();
    serial_utils_cleanup();
    exit(exit_code);
}

// ---------------- Command handling ----------------

/*
 * Name:         snapshot_sensor
 * Purpose:      Takes a copy of the sensor state under the lock, so that serial output can be
 *               built from the copy without holding sensor_mutex during I/O.
 * Arguments:    dst - destination struct for the copy.
 *
 * Output:       None.
 * Modifies:     dst.
 * Returns:      None.
 * Assumptions:  sensor_one has been initialized.
 *
 * Bugs:         None known.
 * Notes:
 */
static void snapshot_sensor(dsp8100_sensor *dst) {
    pthread_mutex_lock(&sensor_mutex);
    *dst = *sensor_one;
    pthread_mutex_unlock(&sensor_mutex);
}

/*
 * Name:         command_is_for_sensor
 * Purpose:      Decides if a received command is meant for this sensor. On an RS-485 bus every
 *               device sees every command, only the addressed device (or all devices for a
 *               global 0: command) respond.
 * Arguments:    p_cmd - the parsed command.
 *
 * Output:       None.
 * Modifies:     None.
 * Returns:      true if the command is not addressed, is a global (0:) command, or is addressed
 *               to this sensor's address; false if it is addressed to another device.
 * Assumptions:  sensor_one has been initialized.
 *
 * Bugs:         None known.
 * Notes:
 */
static bool command_is_for_sensor(const ParsedCommand *p_cmd) {
    if (!p_cmd->is_addressed || p_cmd->address == 0) return true;

    pthread_mutex_lock(&sensor_mutex);
    bool mine = (p_cmd->address == sensor_one->device_address);
    pthread_mutex_unlock(&sensor_mutex);
    return mine;
}

/*
 * Name:         update_pressure_from_file
 * Purpose:      Reads the next line of the data file and stores the field selected by data_column
 *               as the sensor's current pressure.
 * Arguments:    None.
 *
 * Output:       None.
 * Modifies:     sensor_one->current_pressure.
 * Returns:      None.
 * Assumptions:  file_ptr is open, sensor_one has been initialized.
 *
 * Bugs:         None known.
 * Notes:        If the file can't supply a line the last known reading is kept. A line where the
 *               selected field is missing or isn't a number sets the pressure to zero.
 *               Other comma separated fields on the line are ignored.
 */
static void update_pressure_from_file(void) {
    char *line = get_next_line_copy(file_ptr, &file_mutex);
    if (line == NULL) return;

    // Walk forward to the start of the selected field, 1 based.
    const char *field = line;
    for (int col = 1; col < data_column && field != NULL; col++) {
        field = strchr(field, ',');
        if (field != NULL) field++; // step past the comma.
    }

    float pressure = 0.0f;
    if (field == NULL || sscanf(field, "%f", &pressure) != 1) {
        DEBUG_PRINT("Malformed data line: %s\n", line);
        pressure = 0.0f;
    }
    free(line);

    pthread_mutex_lock(&sensor_mutex);
    sensor_one->current_pressure = pressure;
    pthread_mutex_unlock(&sensor_mutex);
}

/*
 * Name:         information_print_f
 * Purpose:      helper function to print response to '*I' command.
 * Arguments:    s a pointer to a dsp8100_sensor (normally a local copy) to read the data from.
 *
 * Output:       Prints to serial device the sensor information.
 * Modifies:     None.
 * Returns:      None.
 * Assumptions:
 *
 * Bugs:         None known.
 * Notes:
 */
void information_print_f(const dsp8100_sensor *s) {
    if (s != NULL) {
        safe_serial_write(serial_fd, "Unit Type = %d\r"
                                     "Serial Number = %s\r"
                                     "Style = %s\r"
                                     "Minimum Pressure = %.2f\r"
                                     "Maximum Pressure = %.2f\r"
                                     "Manufacture Date = %s\r"
                                     "Software Version = %s\r"
                                     "Transmission Interval = %.2f\r"
                                     "Units Sent = %c\r"
                                     "Measurement Speed = %d\r"
                                     "Filter Factor = %d\r"
                                     "Filter Step = %hhu\r"
                                     "User Message = %s\r"
                                     "Units = %s\r"
                                     "PIN Set  = %c\r"
                                     "User Zero = %c\r"
                                     "User FS = %c\r"
                                     "Sensor SN = %s\r"
                                     "Internal Checksum = %d\r\n",
                                     s->sensor_type,
                                     s->serial_number,
                                     "Style",
                                     s->min_pressure,
                                     s->max_pressure,
                                     "12/23/2005",
                                     "10.7.8",
                                     s->transmission_interval,
                                     s->units_sent ? 'Y' : 'N',
                                     s->filter_prescaler,
                                     s->filter_prescaler,
                                     s->filter_number,
                                     s->user_message,
                                     get_pressure_units_text(s->pressure_units),
                                     s->pin_set ? 'Y' : 'N',
                                     'Y',
                                     'Y',
                                     s->serial_number,
                                     14);
    }
}

/*
 * Name:         information_print
 * Purpose:      helper function to print response to 'I' command.
 * Arguments:    s a pointer to a dsp8100_sensor (normally a local copy) to read the data from.
 *
 * Output:       Prints to serial device the sensor information.
 * Modifies:     None.
 * Returns:      None.
 * Assumptions:
 *
 * Bugs:         None known.
 * Notes:
 */
void information_print(const dsp8100_sensor *s) {
    if (s != NULL) {
        safe_serial_write(serial_fd, "%d,%s,%s,%s,%.2f,%.2f,%s,%s,%.2f,%c,%d,%hhu,%s,%hhu,%c,%c,%c,%s,%d\r",
                                     s->sensor_type,
                                     s->serial_number,
                                     "Style",
                                     "Calibration Unit",
                                     s->min_pressure,
                                     s->max_pressure,
                                     "12/23/2005",
                                     "10.7.8",
                                     s->transmission_interval,
                                     s->units_sent ? 'Y' : 'N',
                                     s->filter_prescaler,
                                     s->filter_number,
                                     s->user_message,
                                     s->pressure_units,
                                     s->pin_set ? 'Y' : 'N',
                                     'Y',
                                     'Y',
                                     s->serial_number,
                                     14);
    }
}

/*
 * Name:         parse_command
 * Purpose:      Translates a received string to command enum.
 * Arguments:    buf: the string to translate to a command enum.
 *               p_cmd: a ParsedCommand struct that can hold values to pass to handle_command().
 *
 * Output:       None.
 * Modifies:     Sets all values of p_cmd to zero on call.
 * Returns:      returns an enum representing the correct command, or Unknown Command as the default.
 * Assumptions:  The string recieved is a string and should be able to translate to one of the commands.
 *
 * Bugs:         None known.
 * Notes:        Addresses and the N and U parameters are range checked here, so they can't wrap
 *               when stored in the uint8_t fields of ParsedCommand.
 */
CommandType parse_command(const char *buf, ParsedCommand *p_cmd) {
    if (buf == NULL || p_cmd == NULL) return CMD_UNKNOWN;

    memset(p_cmd, 0, sizeof(ParsedCommand));
    const char *ptr = buf;
    // Skip leading whitespace
    while (*ptr == ' ') ptr++;
    // Check for formatter wildcard (*)
    if (*ptr == '*') {
        p_cmd->is_wildcard = true;
        p_cmd->is_formatted = true;
        ptr++;
    }

    // Check for address (digits followed by colon)
    if (isdigit((unsigned char)*ptr)) {
        char addr_str[4] = {0}; // fill our address string with '\0' this will ensure the string is terminated.
        int i = 0;
        while (isdigit((unsigned char)*ptr) && i < 3) { // expect a max of 2 digits 0-98
            addr_str[i++] = *ptr++; // add the digit from ptr to the address string.
        }
        if (*ptr == ':') {
            // This is an address
            int address = atoi(addr_str); // convert that address string to an int, before it is squeezed into a uint8_t.
            if (address > MAX_DEVICE_ADDRESS) {
                return CMD_BAD_CMD; // Reject out of range address.
            }
            p_cmd->is_addressed = true; // mark the 'is_addressed' value to true.
            p_cmd->address = (uint8_t)address;
            ptr++; // skip ':'
            if (*ptr == '*') { // The wildcard can follow the address too, i.e. <SPACE>1:*N,1<CR>
                p_cmd->is_wildcard = true;
                p_cmd->is_formatted = true;
                ptr++;
            }
        } else {
            // Not an address - invalid format
            return CMD_NULL_PARAM;
        }
    }

    // Get command character
    if (!isalpha((unsigned char)*ptr)) {
        return CMD_BAD_CMD; // return Bad Command, if we get a non-aplha char. !A-Z
    }

    char command_char = toupper((unsigned char)*ptr); // Ensure the command char is in uppercase.
    ptr++; // Advance past command char.

    // The rest of the string (if any) will be the payload, i.e. A,1,2,4, or A,? where the payload would be ,1,2,3 or ,?
    const char *payload = ptr;

    // Now parse based on command
    if (*payload == ',') {
        payload++; // skip comma
        switch (command_char) {
            case 'A':
                if (*payload == '?') {
                    return p_cmd->is_formatted ? CMD_A_FORMATTED : CMD_A_QUERY;
                } else {
                    // Parse interval and optional format
                    if (sscanf(payload, "%hhu,%f",
                               &p_cmd->params.auto_send.format,
                               &p_cmd->params.auto_send.interval) == 2) {
                        // Both values were scanned in, nothing else to do here.
                    } else {
                        p_cmd->params.auto_send.format = 1;  // default
                        if (sscanf(payload, "%f", &p_cmd->params.auto_send.interval) == 1) {
                            return CMD_A_SET;
                        } else {
                            return CMD_BAD_CMD;
                        }
                    }
                    return CMD_A_SET;
                }
                break;
            case 'B':
                if (*payload == '?') {
                    return CMD_B_QUERY;
                } else {
                    p_cmd->params.bus_wait.wait_interval = atoi(payload); // update the wait interval.
                    return CMD_B_SET;
                }
                break;
            case 'N':
                if (*payload == '?') {
                    return p_cmd->is_formatted ? CMD_N_FORMATTED : CMD_N_QUERY;
                } else {
                    int new_address = atoi(payload);
                    if (new_address < 0 || new_address > MAX_DEVICE_ADDRESS) return CMD_BAD_VALUE;
                    p_cmd->params.set_address.address = (uint8_t)new_address; // update the new address.
                    return p_cmd->is_formatted ? CMD_N_LONG : CMD_N_SET;
                }
                break;
            case 'U':
                if (*payload == '?') {
                    return p_cmd->is_formatted ? CMD_U_FORMATTED : CMD_U_QUERY;
                } else {
                    int unit_code = atoi(payload);
                    if (unit_code < 0 || unit_code > MAX_UNIT_TYPE) return CMD_BAD_VALUE;
                    p_cmd->params.units.unit_code = (uint8_t)unit_code; // update the units type.
                    return CMD_U_SET;
                }
                break;
            default:
                return CMD_BAD_CMD;
        }
    } else {
        // No payload - simple commands
        switch (command_char) {
            case 'R':
                // Check for R1, R2, etc Note: These are for an RPS sensor not DPS.
                if (isdigit((unsigned char)*payload)) {
                    int variant = *payload - '0'; // convert one char to int by subtracting ASCII 48
                    if (p_cmd->is_formatted) {
                        if (variant == 1) return CMD_R1_UNITS;
                        if (variant == 2) return CMD_R2_UNITS;
                    } else {
                        if (variant == 1) return CMD_R1;
                        if (variant == 2) return CMD_R2;
                        if (variant == 3) return CMD_R3;
                        if (variant == 4) return CMD_R4;
                        if (variant == 5) return CMD_R5;
                    }
                } else {
                    if (*payload == '?') {
                        return CMD_BAD_CMD;
                    } else {
                        return p_cmd->is_formatted ? CMD_R_UNITS : CMD_R;
                    }
                }
                return CMD_NULL_PARAM;
            case 'I':
                return p_cmd->is_formatted ? CMD_I_FORMATTED : CMD_I;
            case 'X':
                return CMD_X_QUERY;
            case 'U':
                return p_cmd->is_formatted ? CMD_U_INTERACTIVE : CMD_UNKNOWN;
            default:
                return CMD_BAD_CMD;
        }
    }
    return CMD_BAD_FMT;
}


/*
 * Name:         handle_command
 * Purpose:      Handle each command and send response on serial.
 * Arguments:    cmd: the command enum we want to handle.
 *               p_cmd: the parsed command, holding the address and any parameters.
 *
 * Output:       Prints to serial port the requsite response to the command.
 * Modifies:     The sensor settings, for the commands which change them.
 * Returns:      None.
 * Assumptions:  None.
 *
 * Bugs:         None known.
 * Notes:        Commands addressed to another device are ignored. sensor_mutex is only held
 *               while sensor state is read or changed, never during serial I/O.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {
    dsp8100_sensor snap; // Local copy of the sensor, used to build responses outside the lock.

    if (!command_is_for_sensor(p_cmd)) return; // On a shared bus, this one is for somebody else.

    const bool to_me = p_cmd->is_addressed && p_cmd->address != 0;     // i.e. <SPACE>1:R, addressed at this sensor.
    const bool is_global = p_cmd->is_addressed && p_cmd->address == 0; // i.e. <SPACE>0:R, addressed at every sensor.

    switch (cmd) {
        case CMD_A_SET:
            if (p_cmd->params.auto_send.format <= MAX_FORMAT_NUM &&
                p_cmd->params.auto_send.interval >= MIN_TRANS_INTERVAL &&
                p_cmd->params.auto_send.interval <= MAX_TRANS_INTERVAL) {
                pthread_mutex_lock(&sensor_mutex);
                sensor_one->output_format = p_cmd->params.auto_send.format;
                sensor_one->transmission_interval = p_cmd->params.auto_send.interval;
                pthread_cond_signal(&sensor_cond); // Wake our sender thread, to pick up the new interval.
                pthread_mutex_unlock(&sensor_mutex);
            } else safe_serial_write(serial_fd, "ERROR !011 Bad Value\r\n");
            break;
        case CMD_A_FORMATTED:
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "Format = %d\r,Interval = %.2f\r",
                                         snap.output_format,
                                         snap.transmission_interval);
            break;
        case CMD_A_QUERY:
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "%d,%.2f\r",
                                         snap.output_format,
                                         snap.transmission_interval);
            break;
        case CMD_B_SET:
            pthread_mutex_lock(&sensor_mutex);
            sensor_one->wait_interval = p_cmd->params.bus_wait.wait_interval;
            pthread_mutex_unlock(&sensor_mutex);
            break;
        case CMD_B_QUERY:
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "%d\r", snap.wait_interval);
            break;
        case CMD_C_CAL:
            break;
        case CMD_C_QUERY:
            break;
        case CMD_F_SET:
            break;
        case CMD_F_QUERY:
            break;
        case CMD_H_SET:
            break;
        case CMD_H_QUERY:
            break;
        case CMD_I:
            snapshot_sensor(&snap);
            if (is_global) { // 0:I is a global identity request, every device answers with its serial number.
                safe_serial_write(serial_fd, "%s\r", snap.serial_number);
            } else {
                information_print(&snap);
            }
            break;
        case CMD_I_FORMATTED:
            snapshot_sensor(&snap);
            information_print_f(&snap);
            break;
        case CMD_M_SET:
            break;
        case CMD_M_QUERY:
            break;
        case CMD_N_SET: {
            bool bad_cmd = false;
            pthread_mutex_lock(&sensor_mutex);
            if (to_me) {
                if (p_cmd->params.set_address.address == 0) {
                    sensor_one->long_errors = false;
                } else { // The sensor is addressed, and we want to change to the new address.
                    sensor_one->device_address = p_cmd->params.set_address.address;
                }
            } else { // Direct mode.
                if (p_cmd->params.set_address.address == 0) {
                    sensor_one->long_errors = false;
                } else {
                    bad_cmd = true;
                }
            }
            pthread_mutex_unlock(&sensor_mutex);
            if (bad_cmd) safe_serial_write(serial_fd, "ERROR !004 Bad Command\r\n");
            break;
        }
        case CMD_N_QUERY:
            break;
        case CMD_N_FORMATTED:
            break;
        case CMD_N_LONG: {
            const char *error_msg = NULL;
            pthread_mutex_lock(&sensor_mutex);
            if (to_me) {
                if (sensor_one->device_address == p_cmd->params.set_address.address) {
                    sensor_one->long_errors = true;
                } else {
                    // The command was addressed, but address and new address were not the same, bad command. i.e. <SPACE>1:*N,0<CR>
                    // Here we expect the command to switch to long error messages i.e. <SPACE>1:*N,1<CR>
                    error_msg = "ERROR !004 Bad Command\r\n";
                }
            } else { // Direct mode.
                if (p_cmd->params.set_address.address == 0) { // A zero here triggers a long error message change.
                    sensor_one->long_errors = true;
                } else {
                    // The command was not expected i.e. <SPACE>*N,1<CR>
                    error_msg = "ERROR !009 Missing Param(s)\r\n";
                }
            }
            pthread_mutex_unlock(&sensor_mutex);
            if (error_msg) safe_serial_write(serial_fd, "%s", error_msg);
            break;
        }
        case CMD_O_SET:
            break;
        case CMD_O_QUERY:
            break;
        case CMD_P_SET:
            break;
        case CMD_P_QUERY:
            break;
        case CMD_R:
            update_pressure_from_file();
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "%.3f\r\n", snap.current_pressure);
            break;
        case CMD_R_UNITS:
            update_pressure_from_file();
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "%.3f %s\r\n",
                                         snap.current_pressure,
                                         get_pressure_units_text(snap.pressure_units));
            break;
        case CMD_R1:
            break; // RPS Sensor do not implement
        case CMD_R1_UNITS:
            break; // RPS Sensor do not implement
        case CMD_R2:
            break; // RPS Sensor do not implement
        case CMD_R2_UNITS:
            break; // RPS Sensor do not implement
        case CMD_R3:
            break; // RPS Sensor do not implement
        case CMD_R4:
            break; // RPS Sensor do not implement
        case CMD_R5:
            break; // RPS Sensor do not implement
        case CMD_S_SET:
            break;
        case CMD_S_CLEAR:
            break;
        case CMD_S_QUERY:
            break;
        case CMD_U_SET:
            if (p_cmd->params.units.unit_code <= MAX_UNIT_TYPE) {
                pthread_mutex_lock(&sensor_mutex);
                sensor_one->pressure_units = p_cmd->params.units.unit_code;
                pthread_mutex_unlock(&sensor_mutex);
            } else {
                safe_serial_write(serial_fd, "ERROR !011 Bad Value\r\n");
            }
            break;
        case CMD_U_QUERY: // <SPACE>U,?<CR>
            snapshot_sensor(&snap);
            safe_serial_write(serial_fd, "%d\r", snap.pressure_units);
            break;
        case CMD_U_FORMATTED: // <SPACE>*U,?<CR>
            snapshot_sensor(&snap);
            if (to_me) {
                safe_serial_write(serial_fd, "Units = %d\r", snap.pressure_units);
            } else {
                safe_serial_write(serial_fd, "%d:Units = %d\r", snap.device_address, snap.pressure_units);
            }
            break;
        case CMD_U_INTERACTIVE: // <SPACE>*U<CR>
            break; // Complex interactive requirement, implement only if required.
        case CMD_W_SAVE:
            break;
        case CMD_X_QUERY:
            break;
        case CMD_UNKNOWN:
            break;
        case CMD_BAD_CMD:
            safe_serial_write(serial_fd, "ERROR !004 Bad Command\r\n");
            break;
        case CMD_NULL_PARAM:
            safe_serial_write(serial_fd, "ERROR !009 Missing Param(s)\r\n");
            break;
        case CMD_BAD_VALUE:
            safe_serial_write(serial_fd, "ERROR !011 Bad Value\r\n");
            break;
        case CMD_BAD_FMT:
            safe_serial_write(serial_fd, "ERROR !008 Bad Format\r\n");
            break;
        default:
            safe_console_error("%s: Unknown or Bad Command:\n", program_name);
            break;
    }
}


// ---------------- Threads ----------------

/*
 * Name:         signal_thread
 * Purpose:      Captures any kill signals, and sets volitile bool 'terminate' to true,
                 allowing the while loop to break, and threads to join.
 * Arguments:    None
 *
 * Output:       None.
 * Modifies:     Changes terminate to true.
 * Returns:      None.
 * Assumptions:  Terminate is set to false.
 *
 * Bugs:         None known.
 * Notes:        Signal handler: must do async-safe ops only (set sig_atomic_t flags)
 */
void* signal_thread(void* arg) {
    (void)arg;
    int sig;
    sigset_t wait_set;
    sigemptyset(&wait_set);
    sigaddset(&wait_set, SIGINT);
    sigaddset(&wait_set, SIGTERM);
    sigaddset(&wait_set, SIGQUIT); // Ctrl+backslash

    sigwait(&wait_set, &sig);     // Blocks until a signal arrives

    terminate = 1;

    // Now safely wake any threads
    pthread_mutex_lock(&sensor_mutex);
    pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);

    return NULL;
}

/*
 * Name:         receiver_thread
 * Purpose:      thread which reads from a serial port, checks if there is data, if there is data read,
 *               it parses the string as a command, and sends the command to handle_command() function.
 * Arguments:    arg: thread arguments.
 *
 * Output:       None.
 * Modifies:     None.
 * Returns:      NULL.
 * Assumptions:  serial port will have data, and that data will translate to a command.
 *
 * Bugs:         None known.
 * Notes:
 */
void* receiver_thread(void* arg) {
    (void)arg;
    char line[MAX_CMD_LENGTH];
    size_t len = 0;

    while (!terminate) {
        char c;
        int n = read(serial_fd, &c, 1);
        if (n > 0) {
            if (c == '\r' || c == '\n') {
                if (len > 0) {
                    line[len] = '\0'; // Terminate with NULL for safety.

                    ParsedCommand local_cmd;
                    CommandType cmd_type = parse_command(line, &local_cmd);

                    handle_command(cmd_type, &local_cmd); // handle received command here.
                    len = 0;
                } else { // empty line ignore
                }
            } else {
                if (len < sizeof(line)-1) {
                    line[len++] = c;
                } else {
                    len = 0;
                }
            }
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            safe_console_error("%s: read: %s\n", program_name, strerror(errno));
        } else {
            // no data available n == 0, avoid busy loop
            usleep(CPU_WAIT_USEC);
        }
    }
    return NULL;
}

/*
 * Name:         sender_thread
 * Purpose:      While auto-send is on (transmission_interval > 0) and assuming terminate != 1, it sleeps until
 *               the next transmission is due, reads the next line of the data file using get_next_line_copy(),
 *               and sends that pressure to the serial device.
 * Arguments:    arg: thread arguments.
 *
 * Output:       Error messages if encountered, prints to serial device.
 * Modifies:     sensor_one->last_send_time, sensor_one->current_pressure.
 * Returns:      NULL.
 * Assumptions:  serial port will have data, and that data will translate to a command.
 *
 * Bugs:         None known.
 * Notes:        The transmission interval can be as small as 0.01 s, so the wait deadline is built from
 *               last_send_time plus the (fractional) interval, instead of whole seconds. With auto-send
 *               off the thread sleeps until the receiver thread signals a change.
 *               last_send_time is stamped when the decision to send is made, so the time spent on file
 *               and serial I/O doesn't stretch the interval.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec ts;
    bool should_send = false;

    while (!terminate) {
        pthread_mutex_lock(&sensor_mutex);

        if (terminate) { // Re-check under the lock, a wake-up sent before we got here would be lost.
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // Determine if we should wait for a specific time or indefinitely
        if (sensor_one != NULL && sensor_one->transmission_interval > 0.0f) {
            double interval = (double)sensor_one->transmission_interval;
            time_t whole_sec = (time_t)interval;
            // Calculate absolute time: Last Send Time + Interval
            ts = sensor_one->last_send_time;
            ts.tv_sec += whole_sec;
            ts.tv_nsec += (long)((interval - (double)whole_sec) * 1.0e9) + DEADLINE_GUARD_NSEC;
            while (ts.tv_nsec >= NSEC_PER_SEC) {
                ts.tv_sec += 1;
                ts.tv_nsec -= NSEC_PER_SEC;
            }
            // Wait until that specific time arrives OR a signal interrupts us
            pthread_cond_timedwait(&sensor_cond, &sensor_mutex, &ts);
        } else {
            // If auto-send is off, wait indefinitely for a signal from the receiver
            pthread_cond_wait(&sensor_cond, &sensor_mutex);
        }

        if (terminate) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // dsp8100_is_ready_to_send() handles the interval and timing logic internally.
        should_send = (sensor_one != NULL && dsp8100_is_ready_to_send(sensor_one));
        if (should_send) clock_gettime(CLOCK_MONOTONIC, &sensor_one->last_send_time);

        pthread_mutex_unlock(&sensor_mutex);  // <-- UNLOCK BEFORE I/O

        // Do I/O operations WITHOUT holding the mutex
        if (should_send) {
            dsp8100_sensor local_sensor;

            update_pressure_from_file(); // Only consume a data line when we really send, to avoid depleting the data file.
            snapshot_sensor(&local_sensor);
            safe_serial_write(serial_fd, "%f\r\n", local_sensor.current_pressure);
            fflush(NULL);  // Flush all output streams
        }
    }
    return NULL;
}

/*
 * Name:         Main
 * Purpose:      Main funstion, which opens up serial port, and creates a receiver and transmit threads to listen, and respond to commands
 *               over that serial port. Takes between one and six arguments. To change the serial device name or baud rate, supply
 *               every argument before it too.
 *               i.e. dsp8100 <file_path> [serial_device] [baud_rate] [RS232|RS422|RS485] [address] [column]
 *               uses ternary statements to set either default values for SERIAL_PORT, and BAUD_RATE which are defined above.
 *               (condition) ? (value if true) : (value if false)
 *
 * Arguments:    file_path: The location of the file we want to read from, line by line.
 *               device: the string representing the file descriptor of the serial port which should
 *               match the pattern ^/dev/tty(S|USB)[0-9]+$. This is tested with function is_valid_tty()
 *               baud: the string value representing the proposed baud rate, this string is sent to get_baud_rate() which returns a speed_t value.
 *               mode: RS232, RS422 or RS485, RS485 is the default.
 *               address: the sensor's device address on an RS-485 bus 0-98, 0 (the default) is direct mode.
 *               column: which comma separated field of each data line to read as the pressure, 1-32, 1 (the default) is the first.
 *
 * Output:       Prints to stderr the appropriate error messages if encountered.
 * Modifies:     None.
 * Returns:      Returns an int 0 representing success once the program closes the fd, and joins the threads, or 1 if unable to open the serial port.
 * Assumptions:  device is a valid char * pointer and the line contains
 *               characters other than white space, and points to an FD.
 *               The int provided by arguments is a valid baud rate, although B9600 is set on any errors.
 *
 * Bugs:         None known.
 * Notes:
 */
int main(int argc, char *argv[]) {

    program_name = argv[0]; // Global variable to hold the program name for console errors.

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> <serial_device> <baud_rate> <RS422|RS485> [address] [column]\n", argv[0]);
        cleanup_and_exit(1);
    }

    // Optional device address, 0 (direct mode) unless supplied. Checked first, before we open anything.
    uint8_t address = 0;
    if (argc >= 6) {
        char *end = NULL;
        long requested = strtol(argv[5], &end, 10);
        if (end == argv[5] || *end != '\0' || requested < 0 || requested > MAX_DEVICE_ADDRESS) {
            safe_console_error("%s: Invalid address '%s', expected 0-%d\n", program_name, argv[5], MAX_DEVICE_ADDRESS);
            cleanup_and_exit(1);
        }
        address = (uint8_t)requested;
    }

    // Optional data column, 1 (the first field) unless supplied.
    if (argc >= 7) {
        char *end = NULL;
        long requested = strtol(argv[6], &end, 10);
        if (end == argv[6] || *end != '\0' || requested < 1 || requested > MAX_DATA_COLUMN) {
            safe_console_error("%s: Invalid column '%s', expected 1-%d\n", program_name, argv[6], MAX_DATA_COLUMN);
            cleanup_and_exit(1);
        }
        data_column = (int)requested;
    }

    file_path = argv[1];

    file_ptr = fopen(file_path, "r");
    if (!file_ptr) {
        safe_console_error("Failed to open file: %s\n", strerror(errno));
        cleanup_and_exit(1);
    }
    //ternary statement to set SERIAL_PORT if supplied in args or the default
    const char *device = (argc >= 3 && is_valid_tty(argv[2]) == 0) ? argv[2] : SERIAL_PORT;

    // ternary statement to set BAUD_RATE if supplied in args or default
    speed_t baud = (argc >= 4) ? get_baud_rate(argv[3]) : BAUD_RATE;

    SerialMode mode = (argc >= 5) ? get_mode(argv[4]) : SERIAL_RS485; // returns RS485 by default.

    serial_fd = open_serial_port(device, baud, mode);

    if (serial_fd < 0) {
        cleanup_and_exit(1);
    }

    // Initialize the sensor BEFORE creating threads
    if (init_dsp8100_sensor(&sensor_one) != 0) {
        safe_console_error("Failed to initialize sensor_one\n");
        cleanup_and_exit(1);
    }
    sensor_one->device_address = address; // No other thread exists yet, so no lock needed.

    // define a signal handler, to capture kill signals and instead set our volatile bool 'terminate' to true,
    // allowing our c program, to close its loop, join threads, and close our serial device.
    sigset_t block_set;
    sigemptyset(&block_set);
    sigaddset(&block_set, SIGINT);
    sigaddset(&block_set, SIGTERM);
    sigaddset(&block_set, SIGQUIT);
    pthread_sigmask(SIG_BLOCK, &block_set, NULL);

    // Initialize the send condition to use CLOCK_MONOTONIC
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&sensor_cond, &attr); // Initialize the global variable here
    sensor_cond_init = true;
    pthread_condattr_destroy(&attr);

    // create the signal thread
    if (pthread_create(&sig_thread, NULL, signal_thread, NULL) != 0) {
        safe_console_error("Failed to create signal thread: %s\n", strerror(errno));
        terminate = 1;
        cleanup_and_exit(1);
    } else sig_thread_created = true;

    if (pthread_create(&recv_thread, NULL, receiver_thread, NULL) != 0) {
        safe_console_error("Failed to create receiver thread: %s\n", strerror(errno));
        terminate = 1;          // <- needed because sig_thread is running.
        cleanup_and_exit(1);
    } else recv_thread_created = true;

    if (pthread_create(&send_thread, NULL, sender_thread, NULL) != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(errno));
        terminate = 1;          // <- needed because recv_thread is running, cleanup_and_exit() joins it.
        cleanup_and_exit(1);
    } else send_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");
    pthread_join(sig_thread, NULL);
    sig_thread_created = false;

    safe_console_print("\rProgram %s terminated.\n", program_name);
    cleanup_and_exit(0);
    return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}
