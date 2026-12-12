/*
 * util.h - small helpers shared by the firmware modules.
 *
 * The STM32 C library (newlib-nano) does not print floats with %f unless an
 * extra linker option is turned on. To avoid depending on that setting, all
 * messages are built with these helpers, which print floats themselves.
 */
#ifndef UTIL_H
#define UTIL_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/* A fixed-size text buffer that is always zero-terminated. */
typedef struct {
    char  *buf;
    size_t cap;   /* total size of buf, including the terminating zero */
    size_t len;   /* characters used so far */
} strbuf_t;

void sb_init(strbuf_t *sb, char *buf, size_t cap);
void sb_str(strbuf_t *sb, const char *s);
void sb_char(strbuf_t *sb, char c);
void sb_int(strbuf_t *sb, long v);
void sb_uint(strbuf_t *sb, unsigned long v);
/* Prints v with a fixed number of decimal places (0 to 4), for example 1.25 */
void sb_float(strbuf_t *sb, float v, int decimals);

/* Parse helpers. They return false if the text is not a valid number. */
bool parse_float(const char *s, float *out);
bool parse_long(const char *s, long *out);

static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float absf(float v) { return (v < 0.0f) ? -v : v; }

#endif /* UTIL_H */
