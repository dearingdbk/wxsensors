/**
 * @file      ptb330_utils.h
 * @author    Bruce Dearing
 * @date      16/01/2026
 * @version   1.1
 * @brief     Structures and prototypes for Vaisala PTB330 emulation.
 *
 * @details   Declares the sensor state, the serial command table, the parsed command and data
 *            message structures, the compiled FORM output items, and the functions implemented
 *            in ptb330_utils.c. Used by ptb330.c.
 *
 * @par Mods
 *   - 16/01/2026 1.0 Initial version.
 *   - 18/12/2026 1.1 IntervalData::multiplier widened to 32 bits (86400 did not fit in 16);
 *                    fixed the `lcp3` and `delete` command-table entries; added `s` (stop);
 *                    added NS_PER_SEC and the get_scaled_pressure() prototype; Doxygen comments.
 */

#ifndef PTB330_UTILS_H
#define PTB330_UTILS_H

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#define MAX_FORM_STR 128 /**< Size of the stored FORM string and of ParsedCommand::raw_params. */
#define MAX_ADDR_LEN 4 /**< Reserved: address string length. Currently unused. */
#define MAX_SN_LEN 16 /**< Size of a serial number buffer, including the terminating NUL. */
#define MAX_BATCH_NUM 64 /**< Size of a batch number buffer, including the terminating NUL. */
#define MAX_LITERAL_SIZE 30 /**< Size of a FormItem literal buffer; literals longer than 29 characters are rejected. */
#define MAX_FORM_ITEMS 50 /**< Most items a compiled FORM string can hold (array indexes 0-49). */
#define MAX_INTV_STR 16 /**< Size of the interval unit label buffer ("s", "min", "h", "d"). */
#define MAX_DATE_STR 11 /**< Size of a "YYYY-MM-DD" date string including the terminating NUL. */
#define MAX_UNIT_STR 32 /**< Size of the temporary buffer used to pad a unit label. */
#define SECONDS_IN_MIN 60 /**< Seconds in a minute. */
#define SECONDS_IN_HOUR 3600 /**< Seconds in an hour. */
#define SECONDS_IN_DAY 86400 /**< Seconds in a day. */
#define NS_PER_SEC 1000000000LL /**< Nanoseconds in one second. */

/** @brief Start/serial mode of the barometer (SMODE command). */
typedef enum {
    SMODE_STOP, ///< No output
    SMODE_POLL, ///< Output only on SEND
    SMODE_RUN, ///< Continuous output on startup
    SMODE_SEND ///< Output once on startup, then STOP
} PTB330_SMode;

/** @brief Pressure units selectable with the UNIT command. */
typedef enum {
    UNIT_HPA, UNIT_MBAR, UNIT_KPA, UNIT_PA, UNIT_BAR,
    UNIT_INHG, UNIT_MMH2O, UNIT_MMHG, UNIT_TORR, UNIT_PSI, UNIT_INH2O
} PTB330_Unit;


/** @brief One row of the unit table: a unit, its label and its conversion factor. */
typedef struct {
    PTB330_Unit unit;       ///< The unit this row describes.
    const char *label;      ///< Label as typed in the UNIT command and printed in output, e.g. "hPa".
    double multiplier;      ///< Multiplier to convert from hPa to this unit.
} UnitConversion;

/** @brief Conversion factors from hPa, searched by get_unit_str(), get_scaled_pressure() and the UNIT command. */
static const UnitConversion unit_table[] = {
    {UNIT_HPA,   "hPa",  1.0},
    {UNIT_MBAR,  "mbar", 1.0},
	{UNIT_BAR,   "bar",  0.001},
	{UNIT_MMH2O, "mmH2O", 10.19716},
	{UNIT_INH2O, "inH2O", 0.401463},
    {UNIT_KPA,   "kPa",  0.1},
    {UNIT_PA,    "Pa",   100.0},
    {UNIT_INHG,  "inHg", 0.0295299},
    {UNIT_MMHG,  "mmHg", 0.750062},
    {UNIT_TORR,  "torr", 0.750062},
    {UNIT_PSI,   "psi",  0.0145038}
};


/** @brief Serial data bits (SERI command). */
typedef enum {
    DATA_8 = 8, ///< 8 bit
    DATA_7 = 7 ///< 7 bit
} DataFormat;


/** @brief Serial stop bits (SERI command). */
typedef enum {
    STOP_1 = 1, ///< 1 bit
    STOP_2 = 2 ///< 2 bit
} StopBits;

/** @brief Serial parity (SERI command); the value is the letter the PTB330 uses. */
typedef enum {
    EVEN = 'E',
	ODD = 'O',
	NONE = 'N'
} ParityFormat;


/** @brief Baud rate codes; each value is the index of the matching row in #baud_table. */
typedef enum {
	BAUD_110 = 0,
	BAUD_150 = 1,
	BAUD_300 = 2,
	BAUD_600 = 3,
    BAUD_1200 = 4,
    BAUD_2400 = 5,
	BAUD_4800 = 6, ///< Default
	BAUD_9600 = 7,
    BAUD_19200 = 8,
    BAUD_38400 = 9,
    BAUD_57600 = 10,
    BAUD_115200 = 11,
	BAUD_230400 = 12
} BaudRateCode;


/** @brief One row of the baud table. */
typedef struct {
    const uint32_t baud_num;  ///< Baud rate in bits per second.
    BaudRateCode code;        ///< Matching code.
} BaudCodeMap;

/** @brief Baud rates, indexed by #BaudRateCode. */
static const BaudCodeMap baud_table[] = {
	{110, 		BAUD_110},
	{150, 		BAUD_150},
	{300, 		BAUD_300},
	{600, 		BAUD_600},
	{1200, 		BAUD_1200},
	{2400, 		BAUD_2400},
	{4800, 		BAUD_4800},
	{9600, 		BAUD_9600},
	{19200, 	BAUD_19200},
	{38400, 	BAUD_38400},
	{57600, 	BAUD_57600},
	{115200, 	BAUD_115200},
	{230400, 	BAUD_230400}
};

/** @brief State of one BARO-1 pressure module. */
typedef struct {
    char serial_number[MAX_SN_LEN];  ///< Module serial number.
	double pressure;                 ///< Reserved: module pressure. Currently unused.
	double temperature;              ///< Reserved: module temperature. Currently unused.
	char batch_num[MAX_BATCH_NUM];   ///< Module batch number.
} BAROModule;

/** @brief Continuous output interval (INTV command). */
typedef struct {
    uint32_t interval;   ///< Interval in seconds. Already includes the unit: `INTV 5 min` stores 300.
	char interval_units[MAX_INTV_STR]; ///< Unit label to display: "s", "min", "h" or "d".
	uint32_t multiplier; ///< Seconds per unit: 1, 60, 3600 or 86400. Used only to show the interval in its own unit.
} IntervalData;

/** @brief Complete state of the emulated PTB330 barometer. */
typedef struct {
    // Identity
    char serial_number[MAX_SN_LEN]; ///< Device serial number.
    char software_version[12]; ///< Software version string, e.g. "1.12".
    uint8_t address; ///< Device address for RS-485 networking, 0-255.
	char batch_num[MAX_BATCH_NUM]; ///< Device batch number.

    // Configuration
    PTB330_SMode mode; ///< Current serial mode.
    PTB330_Unit units; ///< Output pressure unit.
	IntervalData intv_data; ///< Continuous output interval.
    char format_string[MAX_FORM_STR]; ///< The FORM string as the user typed it.
    uint16_t send_delay; ///< Answer delay in ms. Reserved; the SDELAY command is not implemented.
    bool echo_enabled; ///< True when serial echo is on (ECHO command). The setting is stored but characters are not echoed yet.
	char date_string[MAX_DATE_STR]; ///< Date the sensor started, "YYYY-MM-DD" in UTC.
	// Communication
	BaudRateCode baud; ///< Reported baud rate. Set by SERI; it does not change the real serial port.
	ParityFormat parity; ///< Reported parity. Set by SERI.
	DataFormat data_f; ///< Reported data bits. Set by SERI.
	StopBits stop_b; ///< Reported stop bits. Set by SERI.

    // Pressure State
    double pressure; ///< Reserved: current reading from file.
    double offset; ///< Reserved: linear adjustment.
    double hcp_altitude; ///< Altitude in metres used for height corrected pressure.
    // Timing
    struct timespec last_send_time; ///< CLOCK_MONOTONIC time of the last continuous transmission.
    bool initialized; ///< True once init_ptb330_sensor() has filled the structure.
	BAROModule module_one; ///< Barometer module 1.
	BAROModule module_two; ///< Barometer module 2.
	BAROModule module_three; ///< Barometer module 3.
	BAROModule module_four; ///< Module 4 slot. Reported as EMPTY.
} ptb330_sensor;


/** @brief Serial commands the emulator recognises, plus error results. Most are accepted but not yet implemented. */
// Command type enumeration
typedef enum {
    CMD_UNKNOWN,
// General Commands
	CMD_BNUM, ///< Shows the device and module batch numbers.
	CMD_SERI, ///< Shows or sets the serial port settings for the user port.
	CMD_SNUM, ///< Shows the device and module serial numbers.
	CMD_ERRS, ///< Shows all unacknowledged errors (and clears them).
	CMD_HELP, ///< Shows the available commands.
	CMD_LOCK, ///< Shows or sets the keyboard lock.
	CMD_INFO, ///< '?' Outputs information on the device.
	CMD_ECHO, ///< Shows or sets the serial interface echoing.
	CMD_RESET, ///< Resets the device
	CMD_VERS, ///< Displays the product name and software version number.
	CMD_MODS, ///< Acknowledges added or removed modules.
	CMD_CON, ///< Adjusts display contrast.

// Measurement Commands
	CMD_R, ///< Changes the serial mode to RUN and starts displaying measurement results according to the FORM string (with interval defined by INTV).
	CMD_S,
	CMD_INTV, ///< Shows or sets the continuous output interval (for RUN mode). 0–255 s/min/h/d
    CMD_SEND, ///< Shows the measurement results according to the configured form. 0-255.
	CMD_ADDR, ///< Sets the barometer address.
    CMD_SMODE, ///< Shows or sets the start mode. - STOP/POLL/RUN/SEND/PA11A, Default value STOP
	CMD_SDELAY, ///< Shows or sets the answer delay for the serial line in tens of milliseconds. 0–254 (0–2540 ms)
	CMD_OPEN, ///< Opens communications after the CLOSE command.
	CMD_CLOSE, ///< Closes communications until the OPEN command is entered.
	CMD_SCOM, ///< Shows or sets an alias (a user-specific form) for the SEND command. The given alias cannot be a command already in use.

// Measurement Setting Commands
	CMD_TQFE, ///< Shows or sets the temperature for QFE corrected pressure. −80 ... +200 °C
	CMD_DPMAX, ///< Shows or sets the maximum permissible difference pressure between barometer modules. 0–9999.99 hPa
	CMD_HHCP, ///< Shows or sets the altitude for height corrected pressure. −30 ... +30 m
	CMD_HQFE, ///< Shows or sets the altitude for the QFE corrected pressure. −30 ... +30 m
	CMD_HQNH, ///< Shows or sets the altitude for the QNH corrected pressure. −30 ... +3000 m
	CMD_ICAOQNH, ///< Selects the calculation formula and rounding method used for QNH and QFE calculations.
	CMD_PSTAB, ///< Shows or sets the pressure stability limits. 	0–9999.99 hPa
	CMD_AVRG, ///< Sets the barometer measurement averaging time (in seconds). 0-600 s

// Formatting Commands
	CMD_FORM, ///< Sets the custom output for the SEND command and for RUN mode.
	CMD_TIME, ///< Shows or changes the current time.
	CMD_DATE, ///< Shows or changes the current date.
	CMD_UNIT, ///< Shows or sets unit for a quantities.

// Data Recording Commands
	CMD_DSEL, ///< Selects the quantities that are displayed on the graphical user interface as well as quantities for data recording.
	CMD_DELETE, ///< Erases the log memory.
	CMD_UNDELETE, ///< Restores the erased log memory
	CMD_DIR, ///< Lists the available logs in the logging memory.
	CMD_PLAY, ///< Shows the trend, min, and max values of the given log.

// Calibration and Adjustment Commands
	CMD_CDATE, ///< Shows or sets the calibration date.
	CMD_LCP1, ///< Performs a linear adjustment for the barometer module/module.
	CMD_LCP2, ///< Performs a linear adjustment for the barometer module/module.
	CMD_LCP3, ///< Performs a linear adjustment for the barometer module/module.
	CMD_MPCP1, ///< Performs a multipoint adjustment for the barometer module/module.
	CMD_MPCP2, ///< Performs a multipoint adjustment for the barometer module/module.
	CMD_MPCP3, ///< Performs a multipoint adjustment for the barometer module/module.
	CMD_CTEXT, ///< Shows or sets the calibration info text.

// Setting and testing the analog output Commands
	CMD_AMODE, ///< Displays the analog output mode (if an AOUT-1 module is connected).
	CMD_ASEL, ///< Sets the analog output quantity and scaling (low/high).
	CMD_ACAL, ///< Adjusts the analog output.
	CMD_AERR, ///< Sets the analog output error value.
	CMD_ATEST, ///< Starts/ends an analog output test.

// Setting and Testing Commands
	CMD_RSEL, ///< Sets the relay scaling (if a RELAY-1 module is connected)
	CMD_RTEST, ///< Starts/ends a relay output test.

// Error responses
    CMD_ERROR, ///< General error
    CMD_INVALID_CRC, ///< CRC check failed
    CMD_INVALID_ID, ///< Sensor ID mismatch
    CMD_INVALID_FORMAT ///< Command format error
} CommandType;

/** @brief One row of the command lookup table. */
typedef struct {
    const char *name;   ///< Command word, lower case.
    CommandType type;   ///< Command the word maps to.
	size_t len;         ///< Length of @c name.
} CommandMap;

/**
 * @brief Builds a #CommandMap initialiser, computing the length at compile time.
 * @param str       Command word string literal.
 * @param enum_val  The #CommandType it maps to.
 */
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }

/**
 * @brief Command words searched by parse_command().
 * @note  Declared static in the header, so each translation unit that includes it gets its own copy.
 */
static const CommandMap cmd_table[] = {
    CMD_ENTRY("undelete", CMD_UNDELETE), 	CMD_ENTRY("delete",	CMD_DELETE),
    CMD_ENTRY("bnum",     CMD_BNUM),		CMD_ENTRY("seri",     CMD_SERI),
    CMD_ENTRY("snum",     CMD_SNUM),    	CMD_ENTRY("errs",     CMD_ERRS),
    CMD_ENTRY("help",     CMD_HELP),    	CMD_ENTRY("?",       CMD_INFO),
    CMD_ENTRY("lock",     CMD_LOCK),    	CMD_ENTRY("echo",     CMD_ECHO),
    CMD_ENTRY("reset",    CMD_RESET),   	CMD_ENTRY("vers",     CMD_VERS),
    CMD_ENTRY("mods",     CMD_MODS),    	CMD_ENTRY("con",      CMD_CON),
    CMD_ENTRY("intv",     CMD_INTV),    	CMD_ENTRY("send",     CMD_SEND),
    CMD_ENTRY("addr",     CMD_ADDR),		CMD_ENTRY("cdate",	CMD_CDATE),
    CMD_ENTRY("smode",    CMD_SMODE),		CMD_ENTRY("sdelay",   CMD_SDELAY),
    CMD_ENTRY("open",     CMD_OPEN),		CMD_ENTRY("close",    CMD_CLOSE),
    CMD_ENTRY("scom",     CMD_SCOM),		CMD_ENTRY("tqfe",     CMD_TQFE),
    CMD_ENTRY("dpmax",    CMD_DPMAX),   	CMD_ENTRY("hhcp",     CMD_HHCP),
    CMD_ENTRY("hqfe",     CMD_HQFE),    	CMD_ENTRY("hqnh",     CMD_HQNH),
    CMD_ENTRY("icaoqnh",  CMD_ICAOQNH), 	CMD_ENTRY("pstab",    CMD_PSTAB),
    CMD_ENTRY("avrg",     CMD_AVRG),    	CMD_ENTRY("form",     CMD_FORM),
    CMD_ENTRY("time",     CMD_TIME),    	CMD_ENTRY("date",     CMD_DATE),
    CMD_ENTRY("unit",     CMD_UNIT),    	CMD_ENTRY("dsel",     CMD_DSEL),
    CMD_ENTRY("dir",      CMD_DIR),     	CMD_ENTRY("play",     CMD_PLAY),
    CMD_ENTRY("lcp1",     CMD_LCP1),    	CMD_ENTRY("lcp2",     CMD_LCP2),
    CMD_ENTRY("lcp3",     CMD_LCP3),    	CMD_ENTRY("mpcp1",    CMD_MPCP1),
    CMD_ENTRY("mpcp2",    CMD_MPCP2),   	CMD_ENTRY("mpcp3",    CMD_MPCP3),
	CMD_ENTRY("ctext",    CMD_CTEXT),   	CMD_ENTRY("amode",    CMD_AMODE),
	CMD_ENTRY("asel",     CMD_ASEL),		CMD_ENTRY("acal",     CMD_ACAL),
    CMD_ENTRY("aerr",     CMD_AERR),    	CMD_ENTRY("atest",    CMD_ATEST),
    CMD_ENTRY("rsel",     CMD_RSEL),    	CMD_ENTRY("rtest",    CMD_RTEST),
    CMD_ENTRY("r",		 CMD_R),
    CMD_ENTRY("s",		 CMD_S)
};

/** @brief Number of entries in #cmd_table. */
#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap))

/** @brief Result of parsing one received command line. */
// Parsed command structure
typedef struct {
    CommandType type; ///< The command that was recognised, or #CMD_UNKNOWN.
    uint8_t sensor_id; ///< Reserved: target sensor ID. Currently unused.
    bool crc_valid; ///< Reserved: CRC check result. Currently unused.
    uint16_t received_crc; ///< Reserved: CRC received. Currently unused.
    uint16_t calculated_crc; ///< Reserved: CRC calculated. Currently unused.
    char raw_params[MAX_FORM_STR]; ///< Everything after the command word, with leading white space and the line ending removed.
	/** @brief Reserved for parsed per-command parameters. Currently empty and unused. */
	union {

		struct {

		} form_params;

		struct {

		} unit_params;

	} params;
} ParsedCommand;


/** @brief Error flag of one pressure module in a data line. */
typedef enum {
    IS_ERROR = 1,
    NO_ERROR = 0
} SensorError;


/**
 * @brief One data record read from the data file, plus the sensor settings needed to format it.
 * @details File format, one record per line:
 *          `P1,P2,P3,TP1,TP2,TP3,Err1,Err2,Err3,Pavg,Trend,Tendency`, e.g. `1013.25,1013.24,1013.26,23.4,23.5,23.2,0,0,0,1013.25,0.00,0`.
 *          Pressures are in hPa and temperatures in degrees C; they are converted to the selected unit on output.
 */
// Parsed message structure
typedef struct {
	double p1_pressure; ///< Module 1 pressure, hPa.
	double p2_pressure; ///< Module 2 pressure, hPa.
	double p3_pressure; ///< Module 3 pressure, hPa.
	double p1_temperature; ///< Module 1 temperature, degrees C.
	double p2_temperature; ///< Module 2 temperature, degrees C.
	double p3_temperature; ///< Module 3 temperature, degrees C.
	SensorError p1_sensor_error; ///< Module 1 error flag.
	SensorError p2_sensor_error; ///< Module 2 error flag.
	SensorError p3_sensor_error; ///< Module 3 error flag.
	double p_average; ///< Average pressure, hPa.
	double trend; ///< Pressure trend over 3 hours (P3H).
	double tendency; ///< Pressure tendency over 3 hours (A3H).
	double altitude; ///< Height corrected pressure altitude in metres, copied from the sensor.
	char serial_num[MAX_SN_LEN]; ///< Device serial number, copied from the sensor.
	uint8_t address; ///< Device address, copied from the sensor.
	PTB330_Unit units; ///< Output unit, copied from the sensor.
} ParsedMessage;

/** @brief Kind of item in a compiled FORM string. */
typedef enum {
    FORM_LITERAL, ///< Anything user defined within quotes.
    FORM_VAR_P, ///< P
    FORM_VAR_P1, ///< P1
    FORM_VAR_P2, ///< P2
    FORM_VAR_P3, ///< P3
    FORM_VAR_ERR, ///< ERR
    FORM_VAR_P3H, ///< P3H
    FORM_VAR_DP12, ///< DP12
    FORM_VAR_DP13, ///< DP13
    FORM_VAR_DP23, ///< DP23
    FORM_VAR_HCP, ///< HCP
    FORM_VAR_QFE, ///< QFE
    FORM_VAR_QNH, ///< QNH
    FORM_VAR_TP1, ///< TP1
    FORM_VAR_TP2, ///< TP2
    FORM_VAR_TP3, ///< TP3
    FORM_VAR_A3H, ///< A3H Tendency
	FORM_VAR_UNIT, ///< Un
	FORM_VAR_CS2, ///< CS2
	FORM_VAR_CS4, ///< CS4
	FORM_VAR_CSX, ///< CSX
	FORM_VAR_SN, ///< SN
	FORM_VAR_PSTAB, ///< PSTAB
	FORM_VAR_ADDR, ///< ADDR
	FORM_VAR_DATE, ///< DATE
	FORM_VAR_TIME ///< TIME
    // ... add others as needed
} FormItemType;

/** @brief One compiled item of a FORM string: literal text or a variable to print. */
typedef struct {
    FormItemType type;                 ///< What this item is.
    char literal[MAX_LITERAL_SIZE];    ///< Text for #FORM_LITERAL items, e.g. " " or "\r\n".
	uint8_t width;                     ///< 0 means natural length; otherwise the field width.
	uint8_t precision;                 ///< y in the x.y field: digits after the decimal point.
} FormItem;

// Store the compiled format here
// FormItem compiled_form[MAX_FORM_ITEMS];
// int form_item_count = 0;


// Function Prototypes. Full descriptions are with the definitions in ptb330_utils.c.

/** @brief Allocates and initialises a PTB330 sensor with factory defaults. */
int init_ptb330_sensor(ptb330_sensor **ptr);

/** @brief Tells the sender thread whether a continuous transmission is due. */
bool ptb330_is_ready_to_send(ptb330_sensor *sensor);

//void ptb330_parse_command(const char *input, ptb330_command *cmd);

/**
 * @brief Declared but not defined anywhere. Reserved.
 * @param sensor   Unused.
 * @param dest     Unused.
 * @param max_len  Unused.
 */
void ptb330_format_output(ptb330_sensor *sensor, char *dest, size_t max_len);

/** @brief Compiles a FORM string into the global #compiled_form array. */
void parse_form_string(const char *input);

/** @brief Builds the output string for one data record from the compiled FORM string. */
void build_dynamic_output(ParsedMessage *live_date, char *output_buf, size_t buf_len);

/** @brief Height corrected pressure from station pressure and altitude, using the ISA model. */
double get_hcp_pressure(double station_p, double altitude_m);

/** @brief Label for a pressure unit, e.g. "hPa". */
const char* get_unit_str(PTB330_Unit unit);

/** @brief Converts a pressure in hPa to the given unit. */
double get_scaled_pressure(double hpa_val, PTB330_Unit unit);
#endif /* PTB330_UTILS_H */
