/*
 * protocol.c - command line parsing (see protocol.h).
 */
#include "protocol.h"
#include <ctype.h>
#include <stddef.h>

typedef struct {
    const char *word;
    proto_cmd_t cmd;
} entry_t;

static const entry_t k_words[] = {
    {"PING", P_PING},       {"VER", P_VER},         {"GRASP", P_GRASP},
    {"LIFTED", P_LIFTED},   {"LOWERED", P_LOWERED}, {"RELEASE", P_RELEASE},
    {"OPEN", P_RELEASE},    {"STOP", P_STOP},       {"CLEAR", P_CLEAR},
    {"STATUS", P_STATUS},   {"TARE", P_TARE},       {"TEL", P_TEL},
    {"SET", P_SET},         {"CFG?", P_CFG_Q},      {"FSRCAL", P_FSRCAL},
    {"FSRCAL?", P_FSRCAL_Q},{"TORQUE", P_TORQUE},   {"JAW", P_JAW},
};

static int same_word(const char *a, const char *b)
{
    while (*a && *b) {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return 0;
        }
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

void proto_parse(char *line, proto_line_t *out)
{
    out->cmd = P_EMPTY;
    out->word = "";
    out->argc = 0;

    char *words[PROTO_MAX_ARGS + 1];
    int n = 0;
    char *p = line;
    while (*p && n < PROTO_MAX_ARGS + 1) {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
            *p++ = '\0';
        }
        if (*p == '\0') {
            break;
        }
        words[n++] = p;
        while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
            p++;
        }
    }
    if (n == 0) {
        return;
    }
    out->word = words[0];
    out->cmd = P_UNKNOWN;
    for (size_t i = 0; i < sizeof(k_words) / sizeof(k_words[0]); i++) {
        if (same_word(words[0], k_words[i].word)) {
            out->cmd = k_words[i].cmd;
            break;
        }
    }
    for (int i = 1; i < n; i++) {
        out->argv[out->argc++] = words[i];
    }
}
