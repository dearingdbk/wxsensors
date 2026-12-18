/**
 * @file      ptb330_utils.c
 * @author    Bruce Dearing
 * @date      16/01/2026
 * @version   1.1
 * @brief     Implementation of Vaisala PTB330-specific logic: sensor setup, the FORM string
 *            compiler, output formatting and pressure conversion.
 *
 * @par Mods
 *   - 16/01/2026 1.0 Initial version.
 *   - 18/12/2026 1.1 ptb330_is_ready_to_send() no longer multiplies the interval by the unit
 *                    multiplier a second time and compares with nanosecond precision;
 *                    get_scaled_pressure() takes a double; build_dynamic_output() no longer
 *                    stops at an empty item and uses a re-entrant localtime; FORM variable
 *                    names stop at `#`; init uses gmtime_r; Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "ptb330_utils.h"

// #define OUTPUT_STRING "\" \"  P1 \" \" P2 \" \" P3 \" \" ERR \" \" P \" \" P3H \\R \\N"
// <space>P1<space>P2<space>P3<space>ERR<space>P<space>P3H\r \n

/**
 * @brief Default FORM string, used when the sensor starts.
 * @details Prints `<STX>ADDR","P","P1","P2","P3","U","ERR","CSX` followed by CR LF.
 */
#define OUTPUT_STRING "\\002 ADDR\",\"P\",\"P1\",\"P2\",\"P3\",\"U\",\"ERR\",\"CSX\\R\\N" 
// <STX>ADDR","P","P1","P2","P3","U","ERR","CSX\\R\\N 

/** @brief The compiled FORM string, filled by parse_form_string() and read by build_dynamic_output(). */
FormItem compiled_form[MAX_FORM_ITEMS];
/** @brief Number of valid entries in #compiled_form. */
int form_item_count = 0;

/** @brief Field width set by the most recent `n.n` or `n` token while parse_form_string() is running. */
int active_width = 0;
/** @brief Precision set by the most recent `n.n` token while parse_form_string() is running. */
int active_precision = 0;

/**
 * @brief   Allocates a PTB330 sensor structure and sets every member to its factory default.
 *
 * @param[out] ptr  Receives the address of the allocated structure.
 *
 * @return  0 on success, -1 if memory allocation fails.
 *
 * @pre     @p ptr is the address of a pointer variable.
 * @post    On success `*ptr` points to a populated structure that the caller must free().
 *          The default FORM string is compiled into #compiled_form.
 *
 * @note    Defaults: 4800 baud N 8 1, mode STOP, hPa, 1 s interval, address 0, echo off.
 *          Uses CLOCK_MONOTONIC for thread timing and UTC (gmtime_r) for the start date.
 */
int init_ptb330_sensor(ptb330_sensor **ptr) {
    *ptr = calloc(1, sizeof(ptb330_sensor));
    if (!*ptr) return -1;

    ptb330_sensor *s = *ptr;
	// Identity
	strncpy(s->serial_number, "G1234567", MAX_SN_LEN - 1);
    s->serial_number[MAX_SN_LEN - 1] = '\0';
    strncpy(s->software_version, "1.12", 5);
    s->software_version[4] = '\0';
    s->address = 0;
	strncpy(s->batch_num, "1234", MAX_BATCH_NUM - 1);
    s->batch_num[MAX_BATCH_NUM - 1] = '\0';
	// Configuration
    s->mode = SMODE_STOP;
    s->units = UNIT_HPA;
    s->intv_data.interval = 1;
	s->intv_data.interval_units[0] = 's';
	s->intv_data.interval_units[1] = '\0'; // Manually terminate string.
	s->intv_data.multiplier = 1; // stored in seconds.
    strncpy(s->format_string, OUTPUT_STRING, MAX_FORM_STR - 1); // Our default format P11A11.
	s->format_string[MAX_FORM_STR - 1] = '\0'; // Manually terminate string.
	parse_form_string(s->format_string);
    s->pressure = 1013.25;
    s->offset = 0.0;
    s->echo_enabled = false;
	s->initialized = true;
	s->baud = 6; // 4800 default.
	s->data_f = 8;
	s->parity = 'N';
	s->stop_b = 1;
	memset(&s->module_one, 0, sizeof(s->module_one));
	memset(&s->module_two, 0, sizeof(s->module_two));
	memset(&s->module_three, 0, sizeof(s->module_three));
	memset(&s->module_four, 0, sizeof(s->module_four));
	strncpy(s->module_one.serial_number, "M1234567", MAX_SN_LEN - 1);
	s->module_one.serial_number[MAX_SN_LEN - 1] = '\0'; // NULL Terminate
	strncpy(s->module_two.serial_number, "M7654321", MAX_SN_LEN - 1);
	s->module_two.serial_number[MAX_SN_LEN - 1] = '\0'; // NULL Terminate
	strncpy(s->module_three.serial_number, "M4713526", MAX_SN_LEN - 1);
	s->module_three.serial_number[MAX_SN_LEN - 1] = '\0'; // NULL Terminate
	strncpy(s->module_one.batch_num, "550", MAX_BATCH_NUM - 1);
	s->module_one.batch_num[MAX_BATCH_NUM - 1] = '\0'; // NULL Terminate
	strncpy(s->module_two.batch_num, "550", MAX_BATCH_NUM - 1);
	s->module_two.batch_num[MAX_BATCH_NUM - 1] = '\0'; // NULL Terminate
	strncpy(s->module_three.batch_num, "550", MAX_BATCH_NUM - 1);
	s->module_three.batch_num[MAX_BATCH_NUM - 1] = '\0'; // NULL Terminate
	s->initialized = true;
	clock_gettime(CLOCK_MONOTONIC, &s->last_send_time);
	time_t now = time(NULL);
	struct tm now_tm;
	gmtime_r(&now, &now_tm);
	strftime(s->date_string, sizeof(s->date_string), "%Y-%m-%d", &now_tm);
    return 0;
}

/**
 * @brief   Determines whether the sender thread should transmit a continuous message now.
 *
 * @param[in] sensor  Sensor structure holding the mode, interval and last send time.
 *
 * @return  true if the sensor is in #SMODE_RUN and at least `intv_data.interval` seconds
 *          have passed since `last_send_time`; false otherwise or if @p sensor is NULL.
 *
 * @pre     `sensor->last_send_time` was set from CLOCK_MONOTONIC.
 *
 * @note    `intv_data.interval` is already in seconds (`INTV 5 min` stores 300), so the
 *          unit multiplier is not applied again. The comparison uses nanoseconds so a
 *          partial second cannot count as a whole one. The caller must hold the lock
 *          that protects @p sensor.
 */
bool ptb330_is_ready_to_send(ptb330_sensor *sensor) {
    if (!sensor || sensor->mode != SMODE_RUN) return false;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    // intv_data.interval is already stored in seconds, the multiplier is only used to display it.
    long long elapsed_ns = (long long)(now.tv_sec - sensor->last_send_time.tv_sec) * NS_PER_SEC
                         + (long long)(now.tv_nsec - sensor->last_send_time.tv_nsec);
    if (elapsed_ns >= (long long)sensor->intv_data.interval * NS_PER_SEC) return true;

    return false;
}


/**
 * @brief   Looks up the label for a pressure unit.
 *
 * @param[in] unit  The unit to look up.
 *
 * @return  A constant string such as "hPa" or "psi"; "hPa" if @p unit is not in #unit_table.
 */
const char* get_unit_str(PTB330_Unit unit) {
    for (int i = 0; i < (int)(sizeof(unit_table)/sizeof(UnitConversion)); i++) {
        if (unit_table[i].unit == unit) return unit_table[i].label;
    }
    return "hPa";
}

/**
 * @brief   Converts a pressure from hPa to the given unit.
 *
 * @param[in] hpa_val  Pressure in hectopascals. A double, so no precision is lost before scaling.
 * @param[in] unit     Target unit.
 *
 * @return  The converted value, or @p hpa_val unchanged if @p unit is not in #unit_table.
 */
double get_scaled_pressure(double hpa_val, PTB330_Unit unit) {
    for (int i = 0; i < (int)(sizeof(unit_table)/sizeof(UnitConversion)); i++) {
        if (unit_table[i].unit == unit) return hpa_val * unit_table[i].multiplier;
    }
    return hpa_val;
}


/**
 * @brief   Compiles a PTB330 FORM string into #compiled_form.
 *
 * @param[in] input  The format string, e.g. `"P=" 6.2 P1 " " U \R\N`.
 *
 * @details Recognised items:
 *          - `n` or `n.m`: sets the field width (and precision) for the variables that follow.
 *          - `"text"`: a literal, stored in upper case; at most 29 characters.
 *          - `\R`, `\N`, `\T` (or `#R`, `#N`, `#T`): CR, LF, tab; `\RN` gives CR LF in one item.
 *          - `\nnn` or `#nnn`: the byte with that decimal value.
 *          - `U` or `Un`: the unit label, optionally padded to `n` characters.
 *          - Variables: P, P1, P2, P3, P3H, ERR, DP12, DP13, DP23, HCP, QFE, QNH, TP1, TP2, TP3,
 *            A3H, CS2, CS4, CSX, SN, PSTAB, ADDR, DATE, TIME. Unknown names are skipped.
 *
 * @post    #compiled_form and #form_item_count are replaced; #active_width and
 *          #active_precision are reset first so settings from an earlier call do not carry over.
 *
 * @note    Holds at most #MAX_FORM_ITEMS items (array indexes 0 to 49). A variable name ends at
 *          white space, a quote, a backslash or `#`. Not thread safe: the caller must hold the
 *          sensor lock because build_dynamic_output() reads the same array.
 */
void parse_form_string(const char *input) {
    form_item_count = 0;
    active_width = 0;
    active_precision = 0;
    const char *p = input;

    while (*p && form_item_count < (MAX_FORM_ITEMS)) { // This array is size 50, only add entries at 0-49.
		if (isdigit((unsigned char)p[0])) {
        	// Update the "active" format state
        	active_width = atoi(p); // Pulls out the first integer, up to . without moving pointer.
        	while (isdigit((unsigned char)*p)) p++; // Move the pointer up to the decimal.
        	if (*p == '.') {
            	p++;
            	active_precision = atoi(p); // Set the precision.
            	while (isdigit((unsigned char)*p)) p++; // Move the pointer to the next non-digit.
        	}
        	// We don't create a FormItem here; we just updated the 'rule'
    	}
    	else if (*p == '"') {
            // Handle string literals, i.e. anything in quotes.
            p++; // Skip leading quote
            int i = 0;
            while (*p && *p != '"' && i < (MAX_LITERAL_SIZE - 1)) { // char array 'literal' in struct is size 32.
                compiled_form[form_item_count].literal[i++] = toupper((unsigned char)*p++);
            }
            if (*p == '"') {
				p++; // Skip trailing quote, if there was no trailing quote the string is likely truncated and full of junk.
            	compiled_form[form_item_count].literal[i] = '\0'; // here is why we need the (MAX_LITERAL_SIZE - 1) above.
            	compiled_form[form_item_count].type = FORM_LITERAL;
			} else { // There was no trailing quote, null out the string and shout.
				fprintf(stderr, "Error: Unclosed string literal in format\n");
            	compiled_form[form_item_count].literal[0] = '\0'; // NULL terminate the string, this dumps all the consumed string.
            	compiled_form[form_item_count].type = FORM_LITERAL;
			}
            form_item_count++;
        } else if (*p == '\\' || *p == '#') {
			char next = toupper((unsigned char)*(p + 1));
			if (next == 'T' || next == 'R' || next == 'N') {
            	compiled_form[form_item_count].type = FORM_LITERAL;

				if (next == 'T') {
					compiled_form[form_item_count].literal[0] = '\t';
		            compiled_form[form_item_count].literal[1] = '\0';
					p += 2;
            	}
				else if (next == 'N') {
					compiled_form[form_item_count].literal[0] = '\n';
		            compiled_form[form_item_count].literal[1] = '\0';
					p += 2;
            	}
				else if (next == 'R') {
					compiled_form[form_item_count].literal[0] = '\r';
		            compiled_form[form_item_count].literal[1] = '\0';
					next = toupper((unsigned char)*(p + 2)); // Check for RN
					if (next == 'N') {
						compiled_form[form_item_count].literal[1] = '\n';
			            compiled_form[form_item_count].literal[2] = '\0';
						p += 3;
					} else p += 2;
				}
            	form_item_count++; // Keep an eye on this, in the event \* is received.
        	} else if (isdigit((unsigned char)p[1])) {
				p++; // move pointer past '\\' or '#'
				int dec_val = atoi(p);
				while(*p && isdigit(*p)) p++; // Move pointer past the decimal code byte numbers.
				compiled_form[form_item_count].type = FORM_LITERAL;
				compiled_form[form_item_count].literal[0] = (unsigned char)dec_val;
	            compiled_form[form_item_count].literal[1] = '\0';
				form_item_count++;
			} else {
				p++; // Catch the bug if someone enters \\ or \* into the string.
			}
		} else if (*p == 'U' || *p == 'u') {
			compiled_form[form_item_count].type = FORM_VAR_UNIT;
			if (isdigit((unsigned char)p[1])) {
        		compiled_form[form_item_count].width = p[1] - '0'; // Convert '3' to 3
        		p += 2; // Jump past 'U' and the digit
    		} else {
        		compiled_form[form_item_count].width = 0; // Default: no fixed width
        		p += 1; // Jump past 'U'
    		}
			form_item_count++;
		}
		else if (isgraph(*p)) {
            // Handle Variables (P, P1, ERR, etc.)
            char var_name[10];
            int i = 0;
			bool bad_cmd = false;
            while (*p && !isspace(*p) && *p != '"' && *p != '\\' && *p != '#' && i < 9) {
                var_name[i++] = toupper((unsigned char)*p++);
            }
            var_name[i] = '\0';
			// make sure that it cascades into selection, i.e. check for PSTAB before P.
            if (strncmp(var_name, "P1", 2) == 0) compiled_form[form_item_count].type = FORM_VAR_P1;
            else if (strncmp(var_name, "P2", 2) == 0) compiled_form[form_item_count].type = FORM_VAR_P2;
            else if (strncmp(var_name, "P3H", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_P3H;
            else if (strncmp(var_name, "P3", 2) == 0) compiled_form[form_item_count].type = FORM_VAR_P3;
            else if (strncmp(var_name, "ERR", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_ERR;
            else if (strncmp(var_name, "DP12", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_DP12;
            else if (strncmp(var_name, "DP13", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_DP13;
            else if (strncmp(var_name, "DP23", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_DP23;
            else if (strncmp(var_name, "HCP", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_HCP;
            else if (strncmp(var_name, "QFE", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_QFE;
            else if (strncmp(var_name, "QNH", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_QNH;
            else if (strncmp(var_name, "TP1", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_TP1;
            else if (strncmp(var_name, "TP2", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_TP2;
            else if (strncmp(var_name, "TP3", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_TP3;
            else if (strncmp(var_name, "A3H", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_A3H;
            else if (strncmp(var_name, "CS2", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_CS2;
            else if (strncmp(var_name, "CS4", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_CS4;
            else if (strncmp(var_name, "CSX", 3) == 0) compiled_form[form_item_count].type = FORM_VAR_CSX;
            else if (strncmp(var_name, "SN", 2) == 0) compiled_form[form_item_count].type = FORM_VAR_SN;
            else if (strncmp(var_name, "PSTAB", 5) == 0) compiled_form[form_item_count].type = FORM_VAR_PSTAB;
            else if (strncmp(var_name, "ADDR", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_ADDR;
            else if (strncmp(var_name, "DATE", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_DATE;
            else if (strncmp(var_name, "TIME", 4) == 0) compiled_form[form_item_count].type = FORM_VAR_TIME;
            else if (strncmp(var_name, "P", 1) == 0) compiled_form[form_item_count].type = FORM_VAR_P;
			// ... and so on
            else bad_cmd = true;

			if (!bad_cmd) {
				compiled_form[form_item_count].width = active_width;
        		compiled_form[form_item_count].precision = active_precision;
        		form_item_count++;
			}
        }
        else {
            p++; // Skip spaces between tokens
        }
    }
}



// This function is called every time a measurement is requested (e.g., every 1 second)

/**
 * @brief   Builds the output string for one data record from the compiled FORM string.
 *
 * @param[in]  p_msg       The data record and the sensor settings to format it with.
 * @param[out] output_buf  Receives the NUL-terminated result.
 * @param[in]  buf_len     Size of @p output_buf in bytes.
 *
 * @details Walks #compiled_form and appends each item. Variables use `%*.*f` with the
 *          width and precision from the FORM string, or `%.2f` when no width was given.
 *          Pressures are converted to the selected unit. The checksum variables (CS2, CS4,
 *          CSX) cover everything written to the buffer so far, including a leading STX.
 *
 * @pre     #compiled_form and #form_item_count are populated and @p output_buf holds at least
 *          @p buf_len bytes.
 *
 * @note    Stops early, leaving a truncated but terminated string, if the buffer fills.
 *          An item that prints nothing (an empty literal, for example) does not stop the output.
 *          The caller must hold the lock that protects the FORM settings.
 */
void build_dynamic_output(ParsedMessage *p_msg, char *output_buf, size_t buf_len) {
    char *ptr = output_buf;
    size_t remaining = buf_len;
    output_buf[0] = '\0';    // Terminate the string at the first char.

	time_t t = time(NULL);
	struct tm tm_buf;
	struct tm *tm_info = localtime_r(&t, &tm_buf); // Re-entrant: handle_command() also asks for the time.


    for (int i = 0; i < form_item_count; i++) {
        int written = 0;

        switch (compiled_form[i].type) {
            case FORM_LITERAL:
                // Copy the static text the user wanted (e.g., "Pressure: " or any \t \r \n chars)
                written = snprintf(ptr, remaining, "%s", compiled_form[i].literal);
                break;

            case FORM_VAR_P1:
                // Fetch the CURRENT value of P1
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure(p_msg->p1_pressure, p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure(p_msg->p1_pressure, p_msg->units));
				}
                break;
            case FORM_VAR_P2:
                // Fetch the CURRENT value of P2
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure(p_msg->p2_pressure, p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure(p_msg->p2_pressure, p_msg->units));
				}
                break;
            case FORM_VAR_P3:
                // Fetch the CURRENT value of P3
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure(p_msg->p3_pressure, p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure(p_msg->p3_pressure, p_msg->units));
				}
                break;

            case FORM_VAR_P:
                // Fetch the CURRENT value of P3
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure(p_msg->p_average, p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure(p_msg->p_average, p_msg->units));
				}
				break;
            case FORM_VAR_ERR: {
				written = snprintf(ptr, remaining, "%X%X%X",
                       p_msg->p1_sensor_error,
                       p_msg->p2_sensor_error,
                       p_msg->p3_sensor_error);
			    break;
			}
            case FORM_VAR_P3H:
                // Fetch the CURRENT 3-hour pressure trend
                written = snprintf(ptr, remaining, "%+.2f", p_msg->trend);
                break;
			case FORM_VAR_UNIT: {
				const char *unit_str = get_unit_str(p_msg->units); // e.g., "hPa"
    			int w = compiled_form[i].width;

    			if (w > 0) {
        			// Use a temporary buffer to handle the truncation/padding safely
        			char temp_unit[MAX_UNIT_STR];
        			// Format: Left-justified, fixed width 'w', max characters 'w'
					if (w > (int)sizeof(temp_unit) - 1) w = (int)sizeof(temp_unit) - 1;
        			snprintf(temp_unit, sizeof(temp_unit), "%-*.*s", w, w, unit_str);
        			written = snprintf(ptr, remaining, "%s", temp_unit);
    			} else {
        			// Just print the natural string
        			written = snprintf(ptr, remaining, "%s", unit_str);
    			}
				break;
			}
			case FORM_VAR_DATE: {
    			// Format: 2026-02-09
    			written = snprintf(ptr, remaining, "%04d-%02d-%02d",
                       tm_info->tm_year + 1900,
                       tm_info->tm_mon + 1,
                       tm_info->tm_mday);
    			break;
			}
			case FORM_VAR_TIME: {
			    // Format: 13:56:55
			    written = snprintf(ptr, remaining, "%02d:%02d:%02d",
                       tm_info->tm_hour,
                       tm_info->tm_min,
                       tm_info->tm_sec);
			    break;
			}
			case FORM_VAR_DP12: { // Delta p1 - p2
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure((p_msg->p1_pressure - p_msg->p2_pressure), p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure((p_msg->p1_pressure - p_msg->p2_pressure), p_msg->units));
				}
				break;
			}
			case FORM_VAR_DP13: { // Delta p1 - p3
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure((p_msg->p1_pressure - p_msg->p3_pressure),p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure((p_msg->p1_pressure - p_msg->p3_pressure), p_msg->units));
				}
				break;
			}
			case FORM_VAR_DP23: { // Delta p2 - p3
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2f", get_scaled_pressure((p_msg->p2_pressure - p_msg->p3_pressure), p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*f",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure((p_msg->p2_pressure - p_msg->p3_pressure), p_msg->units));
				}
				break;
			}
			case FORM_VAR_QNH: // Fall into HCP as the code is the same.
			case FORM_VAR_HCP: {
				double cor_altitude = get_scaled_pressure(get_hcp_pressure(p_msg->p_average, p_msg->altitude), p_msg->units);
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2lf", cor_altitude);
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		cor_altitude);
				}
				break;
			}
			case FORM_VAR_QFE: {
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2lf", get_scaled_pressure(p_msg->p_average, p_msg->units));
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		get_scaled_pressure(p_msg->p_average, p_msg->units));
				}
				break;
			}
			case FORM_VAR_TP1: {
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2lf", p_msg->p1_temperature);
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		p_msg->p1_temperature);
				}
				break;
			}
			case FORM_VAR_TP2: {
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2lf", p_msg->p2_temperature);
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		p_msg->p2_temperature);
				}
				break;
			}
			case FORM_VAR_TP3: {
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
    				written = snprintf(ptr, remaining, "%.2lf", p_msg->p3_temperature);
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		p_msg->p3_temperature);
				}
				break;
			}
			case FORM_VAR_A3H: {
				if (compiled_form[i].width == 0) {
				    // 0.0 case: Revert to default sensor precision
	                written = snprintf(ptr, remaining, "%+.2f", p_msg->tendency);
				} else {
    				// Custom case: Use the x.y provided by the user
    				written = snprintf(ptr, remaining, "%*.*lf",
                    	   	compiled_form[i].width,
                       		compiled_form[i].precision,
                       		p_msg->tendency);
				}
				break;
			}
			case FORM_VAR_CS2: {
				// Calculate length of string built up to this exact moment
    			size_t current_len = (size_t)(ptr - output_buf);

			    // Run the sum on the existing content
			    unsigned char cs2_val = calculate_cs2(output_buf, current_len);

			    // Print the hex result into the buffer
			    written = snprintf(ptr, remaining, "%02X", cs2_val);
			    break;
			}
			case FORM_VAR_CS4: {
				// Calculate length of string built up to this exact moment
    			size_t current_len = (size_t)(ptr - output_buf);

			    // Run the sum on the existing content
			    uint16_t cs4_val = calculate_cs4(output_buf, current_len);

			    // Print the hex result into the buffer
			    written = snprintf(ptr, remaining, "%04X", cs4_val);
				break;
			}
			case FORM_VAR_CSX: {
				// Calculate length of string built up to this exact moment
    			size_t current_len = (size_t)(ptr - output_buf);

			    // Run the sum on the existing content
			    unsigned char csx_val = calculate_csx(output_buf, current_len);

			    // Print the hex result into the buffer
			    written = snprintf(ptr, remaining, "%02X", csx_val);
				break;
			}
			case FORM_VAR_PSTAB: {
			    written = snprintf(ptr, remaining, "OK");
				break;
			}
			case FORM_VAR_SN: {
			    written = snprintf(ptr, remaining, "%s", p_msg->serial_num);
				break;
			}
			case FORM_VAR_ADDR: {
			    written = snprintf(ptr, remaining, "%d", p_msg->address);
				break;
			}
        }
        // Move the pointer forward so the next item appends to the end
        if (written >= 0 && (size_t)written < remaining) { // 0 is fine: an empty literal or empty field adds nothing.
            ptr += written;
            remaining -= written;
        } else break; // Buffer is full, break out of our loop here.
    }
}

/**
 * @brief   Calculates sea level pressure from station pressure, elevation and temperature.
 *
 * @param[in] station_p    Pressure measured at the station.
 * @param[in] elevation_m  Station elevation in metres.
 * @param[in] temp_c       Ambient temperature in degrees C.
 *
 * @return  Sea level pressure in the same units as @p station_p.
 *
 * @details Uses the hypsometric formula with a lapse rate of 0.0065 K/m:
 *          `P0 = Ps / (1 - L*h / (Ts + L*h)) ^ (g / (R*L))`.
 *
 * @note    Not currently called and not declared in ptb330_utils.h.
 */
double calculate_sea_level_pressure(double station_p, double elevation_m, double temp_c) {
    double temp_k = temp_c + 273.15;
    double lapse_rate = 0.0065; // K/m
    double g = 9.80665;
    double r = 287.05;

    // The exponent part of the equation: (g / (R * L))
    double exponent = g / (r * lapse_rate);

    // The base part of the equation
    double base = 1 - (lapse_rate * elevation_m) / (temp_k + lapse_rate * elevation_m);

    return station_p / pow(base, exponent);
}


/**
 * @brief   Calculates Height Corrected Pressure (HCP) using the International Standard Atmosphere model.
 *
 * @param[in] station_p   Pressure measured at the station.
 * @param[in] altitude_m  Elevation difference in metres.
 *
 * @return  The corrected pressure in the same units as @p station_p; @p station_p unchanged if
 *          @p altitude_m is 0.
 *
 * @details Uses `P0 = Ps / (1 - L*h / T0) ^ (g / (R*L))` with T0 = 288.15 K (15 degrees C),
 *          L = 0.0065 K/m, g = 9.80665 m/s2 and R = 287.05 J/(kg K).
 */
double get_hcp_pressure(double station_p, double altitude_m) {
    // Standard atmosphere constants
    const double sea_level_temp_k = 288.15; // 15 degrees C
    const double lapse_rate = 0.0065;      // K/m
    const double g = 9.80665;
    const double r = 287.05;

    // If altitude is 0, no correction needed
    if (altitude_m == 0.0f) return station_p;

    // ISA Formula: P = Ps * (1 - (L*H)/To)^(-g/RL)
    // Note: To is usually the sea-level standard temperature (288.15K)
    double exponent = g / (r * lapse_rate);
    double base = 1.0 - (lapse_rate * altitude_m) / sea_level_temp_k;

    return station_p / pow(base, exponent);
}
