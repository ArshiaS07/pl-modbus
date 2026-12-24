/**
 * @file  test_vectors.h
 * @brief Reader for the test data in vectors/: lines of words, '#' starts a comment line.
 */
#ifndef TEST_VECTORS_H
#define TEST_VECTORS_H

#include "pl_modbus.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/** Position in a text. */
typedef struct {
    const uint8_t *pos;
    const uint8_t *end;
} reader_t;

/** Moves to the end of the current line. */
static inline void skip_line(reader_t *r)
{
    while (r->pos < r->end && *r->pos != '\n') {
        ++r->pos;
    }
}

/** Moves to the next line with contents. Returns false at the end of the text. */
static inline bool next_line(reader_t *r)
{
    while (r->pos < r->end) {
        if (*r->pos == '#') {
            skip_line(r);
        } else if (*r->pos == '\n') {
            ++r->pos;
        } else {
            return true;
        }
    }
    return false;
}

/** Returns the length of the next word of the line, whose start is stored in *word. */
static inline size_t next_word(reader_t *r, const uint8_t **word)
{
    while (r->pos < r->end && *r->pos == ' ') {
        ++r->pos;
    }
    *word = r->pos;
    while (r->pos < r->end && *r->pos != ' ' && *r->pos != '\n') {
        ++r->pos;
    }
    return (size_t)(r->pos - *word);
}

/** Skips the next word of the line if it is equal to expected. */
static inline bool accept_word(reader_t *r, const char *expected)
{
    reader_t       ahead = *r;
    const uint8_t *word = NULL;
    const size_t   len = next_word(&ahead, &word);

    if (len != strlen(expected) || memcmp(word, expected, len) != 0) {
        return false;
    }
    *r = ahead;
    return true;
}

/** Reads a decimal number. */
static inline uint32_t next_number(reader_t *r)
{
    const uint8_t *word = NULL;
    const size_t   len = next_word(r, &word);
    uint32_t       value = 0u;

    for (size_t i = 0; i < len; ++i) {
        value = value * 10u + (uint32_t)(word[i] - (uint8_t)'0');
    }
    return value;
}

static inline uint8_t hex_digit(uint8_t c)
{
    return (uint8_t)(c <= (uint8_t)'9' ? c - (uint8_t)'0' : c - (uint8_t)'A' + 10);
}

/** Reads hexadecimal bytes. Returns their number, limited to size. */
static inline size_t next_bytes(reader_t *r, uint8_t *dst, size_t size)
{
    const uint8_t *word = NULL;
    const size_t   len = next_word(r, &word) / 2u;
    size_t         i = 0u;

    for (; i < len && i < size; ++i) {
        dst[i] = (uint8_t)(hex_digit(word[2u * i]) << 4 | hex_digit(word[2u * i + 1u]));
    }
    return i;
}

/** Reads text with the sequences \r and \n. Returns its length, limited to size. */
static inline size_t next_text(reader_t *r, uint8_t *dst, size_t size)
{
    const uint8_t *word = NULL;
    const size_t   len = next_word(r, &word);
    size_t         n = 0u;

    for (size_t i = 0; i < len && n < size; ++i) {
        uint8_t c = word[i];

        if (c == '\\' && i + 1u < len) {
            ++i;
            c = word[i] == 'r' ? '\r' : '\n';
        }
        dst[n] = c;
        ++n;
    }
    return n;
}

/** Reads the name of a frame format. */
static inline const pl_modbus_framing_t *next_framing(reader_t *r)
{
    if (accept_word(r, "rtu")) {
        return &pl_modbus_rtu;
    }
    if (accept_word(r, "ascii")) {
        return &pl_modbus_ascii;
    }
    return accept_word(r, "tcp") ? &pl_modbus_tcp : NULL;
}

#endif /* TEST_VECTORS_H */
