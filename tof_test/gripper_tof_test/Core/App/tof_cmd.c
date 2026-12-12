/*
 * tof_cmd.c - see tof_cmd.h.
 */
#include "tof_cmd.h"
#include <string.h>

static bool is_space(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static char upper(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

/* Copies one word starting at p into dst; returns the position after it. */
static const char *take_word(const char *p, char *dst, bool make_upper, bool *too_long)
{
    size_t n = 0;
    while (*p && !is_space(*p)) {
        if (n < TOF_CMD_WORD_MAX - 1u) {
            dst[n++] = make_upper ? upper(*p) : *p;
        } else {
            *too_long = true;
        }
        p++;
    }
    dst[n] = '\0';
    return p;
}

bool tof_cmd_parse(const char *line, tof_cmd_t *out, bool *too_long)
{
    memset(out, 0, sizeof(*out));
    *too_long = false;
    const char *p = line;
    while (*p && is_space(*p)) p++;
    if (*p == '\0') {
        return false;
    }
    p = take_word(p, out->word, true, too_long);
    for (;;) {
        while (*p && is_space(*p)) p++;
        if (*p == '\0') {
            break;
        }
        if (out->argc >= TOF_CMD_ARGS_MAX) {
            *too_long = true;
            break;
        }
        p = take_word(p, out->argv[out->argc], false, too_long);
        out->argc++;
    }
    return true;
}
