/*
 * protocol.h - text commands from the laptop (one per line).
 *
 * Laptop -> STM32 (case does not matter):
 *   PING                  replies PONG
 *   VER                   firmware version
 *   GRASP                 start a grasp (Fig. 7)
 *   LIFTED                the small test lift is finished
 *   LOWERED               the object is back on the table after a failed lift
 *   RELEASE  (or OPEN)    open the jaw
 *   STOP                  freeze the jaw where it is
 *   CLEAR                 leave FAULT or STOPPED without moving the jaw
 *   STATUS                one-line summary
 *   TARE                  re-record the tactile-array baseline (jaw open)
 *   TEL <hz>              telemetry lines per second (0 = off)
 *   SET <name> <value>    change a setting (see cfg.c)
 *   CFG?                  list every setting
 *   FSRCAL <n> r1 f1 ...  load an FSR table of n (ratio, newtons) pairs
 *   FSRCAL?               show the FSR table
 *   TORQUE <0|1>          servo torque off/on (bring-up; only when idle)
 *   JAW <pos>             move the jaw to a servo position (bring-up; idle)
 *
 * STM32 -> laptop: lines starting with
 *   ACK / ERR      reply to a command
 *   EVT            something happened (READY_TO_LIFT, HELD, NOT_HELD, ...)
 *   TELHDR / TEL   telemetry header and comma-separated telemetry
 *   STATUS / CFG / FSRCAL   replies to queries
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

typedef enum {
    P_EMPTY = 0, P_UNKNOWN,
    P_PING, P_VER, P_GRASP, P_LIFTED, P_LOWERED, P_RELEASE, P_STOP, P_CLEAR,
    P_STATUS, P_TARE, P_TEL, P_SET, P_CFG_Q, P_FSRCAL, P_FSRCAL_Q,
    P_TORQUE, P_JAW
} proto_cmd_t;

#define PROTO_MAX_ARGS 28

typedef struct {
    proto_cmd_t cmd;
    const char *word;                 /* the command word as typed         */
    int         argc;                 /* number of arguments after it      */
    char       *argv[PROTO_MAX_ARGS];
} proto_line_t;

/* Splits the line into words (changes the line in place) and identifies
 * the command.                                                           */
void proto_parse(char *line, proto_line_t *out);

#endif /* PROTOCOL_H */
