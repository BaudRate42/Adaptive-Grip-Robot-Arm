/*
 * util.c - text helpers (see util.h).
 */
#include "util.h"
#include <stdlib.h>
#include <string.h>

void sb_init(strbuf_t *sb, char *buf, size_t cap)
{
    sb->buf = buf;
    sb->cap = cap;
    sb->len = 0;
    if (cap > 0) {
        buf[0] = '\0';
    }
}

void sb_char(strbuf_t *sb, char c)
{
    if (sb->cap == 0 || sb->len + 1 >= sb->cap) {
        return; /* full: silently drop */
    }
    sb->buf[sb->len++] = c;
    sb->buf[sb->len] = '\0';
}

void sb_str(strbuf_t *sb, const char *s)
{
    while (s && *s) {
        sb_char(sb, *s++);
    }
}

void sb_uint(strbuf_t *sb, unsigned long v)
{
    char tmp[12];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u && n < (int)sizeof(tmp));
    while (n > 0) {
        sb_char(sb, tmp[--n]);
    }
}

void sb_int(strbuf_t *sb, long v)
{
    if (v < 0) {
        sb_char(sb, '-');
        /* negate as unsigned so the most negative value also works */
        sb_uint(sb, (unsigned long)(-(v + 1)) + 1u);
    } else {
        sb_uint(sb, (unsigned long)v);
    }
}

void sb_float(strbuf_t *sb, float v, int decimals)
{
    static const long scale_table[5] = {1, 10, 100, 1000, 10000};
    if (decimals < 0) decimals = 0;
    if (decimals > 4) decimals = 4;
    long scale = scale_table[decimals];

    if (v != v) { /* NaN */
        sb_str(sb, "nan");
        return;
    }
    if (v < 0.0f) {
        sb_char(sb, '-');
        v = -v;
    }
    if (v > 2.0e9f / (float)scale) { /* too large to print exactly */
        sb_str(sb, "big");
        return;
    }
    long scaled = (long)(v * (float)scale + 0.5f);
    sb_uint(sb, (unsigned long)(scaled / scale));
    if (decimals > 0) {
        sb_char(sb, '.');
        long frac = scaled % scale;
        /* leading zeros of the fraction, for example 1.05 */
        long digit_scale = scale / 10;
        while (digit_scale > 0) {
            sb_char(sb, (char)('0' + (frac / digit_scale) % 10));
            digit_scale /= 10;
        }
    }
}

bool parse_float(const char *s, float *out)
{
    if (s == NULL || *s == '\0') {
        return false;
    }
    char *end = NULL;
    double d = strtod(s, &end);
    if (end == s || (end && *end != '\0')) {
        return false;
    }
    *out = (float)d;
    return true;
}

bool parse_long(const char *s, long *out)
{
    if (s == NULL || *s == '\0') {
        return false;
    }
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || (end && *end != '\0')) {
        return false;
    }
    *out = v;
    return true;
}
