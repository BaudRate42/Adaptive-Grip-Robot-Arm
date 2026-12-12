/*
 * tof_cmd.h - splits a command line such as "BUDGET 20" into words.
 * No hardware code, so it is tested on the laptop (host_tests).
 */
#ifndef TOF_CMD_H
#define TOF_CMD_H

#include <stdbool.h>

#define TOF_CMD_WORD_MAX  16
#define TOF_CMD_ARGS_MAX  4

typedef struct {
    char word[TOF_CMD_WORD_MAX];                       /* upper case       */
    int  argc;
    char argv[TOF_CMD_ARGS_MAX][TOF_CMD_WORD_MAX];
} tof_cmd_t;

/* Returns false for an empty line. Extra words past TOF_CMD_ARGS_MAX and
 * characters past TOF_CMD_WORD_MAX - 1 are dropped; too_long is set.      */
bool tof_cmd_parse(const char *line, tof_cmd_t *out, bool *too_long);

#endif /* TOF_CMD_H */
