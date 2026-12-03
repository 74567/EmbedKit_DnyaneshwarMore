/*
 * uart_parser.c - Byte-driven UART frame parser with inter-byte timeout.
 *
 * Frame:    | SOF | CMD | LEN | PAYLOAD (LEN bytes) | CHECKSUM |
 * Checksum: XOR of CMD, LEN and all payload bytes.
 *
 * Build: gcc -Wall -std=c99 uart_parser.c -o uart_parser
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define UART_SOF            0xAAu
#define UART_MAX_PAYLOAD    16u
#define TEST_TIMEOUT_MS     50u
#define TIMEOUT_DISABLED    0u

#define ARRAY_COUNT(a)      (sizeof(a) / sizeof((a)[0]))

typedef enum {
    STATE_WAIT_SOF,
    STATE_CMD,
    STATE_LEN,
    STATE_PAYLOAD,
    STATE_CHECKSUM
} parser_state_t;

typedef enum {
    PARSE_TIMEOUT     = -2,
    PARSE_ERROR       = -1,   /* checksum mismatch or invalid length */
    PARSE_IN_PROGRESS =  0,
    PARSE_FRAME_OK    =  1
} parse_result_t;

typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t payload[UART_MAX_PAYLOAD];
} uart_frame_t;

typedef struct {
    parser_state_t state;
    uart_frame_t   frame;
    uint8_t        payload_index;
    uint8_t        computed_checksum;
    uint32_t       timeout_ms;      /* 0 disables the timeout */
    uint32_t       last_byte_ms;
} uart_parser_t;

/* Drop any partial frame and wait for the next SOF. */
static void uart_parser_reset(uart_parser_t *parser)
{
    parser->state             = STATE_WAIT_SOF;
    parser->payload_index     = 0u;
    parser->computed_checksum = 0u;
}

static void uart_parser_init(uart_parser_t *parser, uint32_t timeout_ms)
{
    memset(parser, 0, sizeof(*parser));
    parser->timeout_ms = timeout_ms;
    uart_parser_reset(parser);
}

/*
 * Feed one received byte into the parser.
 *
 * On PARSE_TIMEOUT the parser has been reset and the byte has NOT been
 * consumed. The caller must feed the same byte again.
 */
static parse_result_t uart_parser_feed(uart_parser_t *parser,
                                       uint8_t byte,
                                       uint32_t now_ms)
{
    /* The timeout check must come before the byte enters the state machine. */
    if (parser->state != STATE_WAIT_SOF &&
        parser->timeout_ms != TIMEOUT_DISABLED &&
        (uint32_t)(now_ms - parser->last_byte_ms) > parser->timeout_ms) {
        uart_parser_reset(parser);
        return PARSE_TIMEOUT;
    }

    parser->last_byte_ms = now_ms;

    switch (parser->state) {
    case STATE_WAIT_SOF:
        if (byte == UART_SOF) {
            uart_parser_reset(parser);
            parser->state = STATE_CMD;
        }
        break;

    case STATE_CMD:
        parser->frame.cmd         = byte;
        parser->computed_checksum = byte;
        parser->state             = STATE_LEN;
        break;

    case STATE_LEN:
        if (byte > UART_MAX_PAYLOAD) {      /* prevents buffer overflow */
            uart_parser_reset(parser);
            return PARSE_ERROR;
        }
        parser->frame.len          = byte;
        parser->computed_checksum ^= byte;
        parser->state = (byte == 0u) ? STATE_CHECKSUM : STATE_PAYLOAD;
        break;

    case STATE_PAYLOAD:
        parser->frame.payload[parser->payload_index++] = byte;
        parser->computed_checksum ^= byte;
        if (parser->payload_index >= parser->frame.len) {
            parser->state = STATE_CHECKSUM;
        }
        break;

    case STATE_CHECKSUM: {
        parse_result_t result = (byte == parser->computed_checksum)
                                ? PARSE_FRAME_OK : PARSE_ERROR;
        /* frame data stays valid until the next frame overwrites it */
        parser->state = STATE_WAIT_SOF;
        return result;
    }

    default:
        uart_parser_reset(parser);
        break;
    }

    return PARSE_IN_PROGRESS;
}

static void print_frame(const uart_frame_t *frame)
{
    uint8_t i;

    printf("FRAME OK CMD=0x%02X LEN=%u PAYLOAD=[",
           (unsigned)frame->cmd, (unsigned)frame->len);
    for (i = 0u; i < frame->len; i++) {
        printf("%s%02X", (i == 0u) ? "" : " ", (unsigned)frame->payload[i]);
    }
    printf("]");
}

/* Feed an array of timestamped bytes and log what happens to each one. */
static void uart_parser_feed_and_log(uart_parser_t *parser,
                                     const uint8_t *bytes,
                                     const uint32_t *times_ms,
                                     size_t count)
{
    size_t i;

    for (i = 0u; i < count; i++) {
        const char *note = "";
        uint32_t gap_ms = times_ms[i] - parser->last_byte_ms;
        uint8_t bad_length;
        parse_result_t result;

        /* remember this before feeding: the state changes during the call */
        bad_length = (parser->state == STATE_LEN) &&
                     (bytes[i] > UART_MAX_PAYLOAD);

        result = uart_parser_feed(parser, bytes[i], times_ms[i]);

        if (result == PARSE_TIMEOUT) {
            printf("t=%3lums   byte=0x%02X   -> TIMEOUT (%lums gap > %lums)"
                   " -- parser reset\n",
                   (unsigned long)times_ms[i], (unsigned)bytes[i],
                   (unsigned long)gap_ms, (unsigned long)parser->timeout_ms);
            bad_length = 0;
            note = "   (re-fed after reset)";
            result = uart_parser_feed(parser, bytes[i], times_ms[i]);
        }

        printf("t=%3lums   byte=0x%02X   -> ",
               (unsigned long)times_ms[i], (unsigned)bytes[i]);

        if (result == PARSE_FRAME_OK) {
            print_frame(&parser->frame);
        } else if (result == PARSE_ERROR && bad_length) {
            printf("INVALID LENGTH (max %u) -- parser reset",
                   (unsigned)UART_MAX_PAYLOAD);
        } else if (result == PARSE_ERROR) {
            printf("CHECKSUM ERROR (expected 0x%02X) -- parser reset",
                   (unsigned)parser->computed_checksum);
        } else if (parser->state == STATE_WAIT_SOF) {
            printf("discarded (waiting for SOF)");
        } else {
            printf("receiving...");
        }
        printf("%s\n", note);
    }
}

static void run_test(const char *title,
                     uint32_t timeout_ms,
                     const uint8_t *bytes,
                     const uint32_t *times_ms,
                     size_t count)
{
    uart_parser_t parser;

    printf("\n=== %s (timeout = %lums) ===\n",
           title, (unsigned long)timeout_ms);
    uart_parser_init(&parser, timeout_ms);
    uart_parser_feed_and_log(&parser, bytes, times_ms, count);
}

int main(void)
{
    /*
     * Test 1: 01^03^10^20^30 = 0x02. The problem statement prints 0x22,
     * which is an arithmetic error, so both streams are run below.
     */
    static const uint8_t clean_bytes[] = {
        UART_SOF, 0x01, 0x03, 0x10, 0x20, 0x30, 0x02
    };
    static const uint8_t pdf_bytes[] = {
        UART_SOF, 0x01, 0x03, 0x10, 0x20, 0x30, 0x22
    };
    static const uint32_t clean_times[] = { 0, 5, 10, 15, 20, 25, 30 };

    /* Tests 2 and 4: recovery checksum = 05^01^7F = 7B */
    static const uint8_t gap_bytes[] = {
        UART_SOF, 0x01, 0x03, 0x10,
        UART_SOF, 0x05, 0x01, 0x7F, 0x7B
    };
    static const uint32_t gap_times[] = {
        0, 5, 10, 15, 200, 205, 210, 215, 220
    };

    /* Test 3: cs1 = 03^01^55 = 57, cs2 = 04^02^AA^BB = 17 */
    static const uint8_t double_bytes[] = {
        UART_SOF, 0x03, 0x01, 0x55, 0x57,
        UART_SOF, 0x04, 0x02, 0xAA, 0xBB, 0x17
    };
    static const uint32_t double_times[] = {
        0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50
    };

    run_test("Test 1: Clean valid frame", TEST_TIMEOUT_MS,
             clean_bytes, clean_times, ARRAY_COUNT(clean_bytes));

    run_test("Test 1 (as printed in the problem statement, CHECKSUM=0x22)",
             TEST_TIMEOUT_MS, pdf_bytes, clean_times, ARRAY_COUNT(pdf_bytes));
    printf("\nNOTE: 0x01^0x03^0x10^0x20^0x30 = 0x02, so 0x22 is correctly"
           " rejected.\n");

    run_test("Test 2: Timeout mid-frame, then recovery", TEST_TIMEOUT_MS,
             gap_bytes, gap_times, ARRAY_COUNT(gap_bytes));

    run_test("Test 3: Two frames back-to-back", TEST_TIMEOUT_MS,
             double_bytes, double_times, ARRAY_COUNT(double_bytes));

    run_test("Test 4: Timeout disabled", TIMEOUT_DISABLED,
             gap_bytes, gap_times, ARRAY_COUNT(gap_bytes));
    printf("\nNOTE: Unlike Test 2, no timeout fired. The stale partial frame\n"
           "absorbed the new frame's bytes, failed its checksum, and the\n"
           "valid recovery frame (CMD=0x05) was lost.\n");

    return 0;
}
