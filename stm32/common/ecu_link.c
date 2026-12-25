#include "ecu_link.h"
#include "uart1.h"
#include "system.h"

static proto_parser_t s_parser;
static uint8_t  s_inited;
static int16_t  s_last_seq = -1;     /* SEQ cua goi da xu ly gan nhat */
static uint8_t  s_last_type;
static uint8_t  s_last_reply[PROTO_MAX_FRAME];
static uint16_t s_last_reply_len;
static uint8_t  s_tx_seq;

static void remember_and_send(const proto_frame_t *req, uint8_t type,
                              const uint8_t *pl, uint8_t len)
{
    s_last_reply_len = proto_build(s_last_reply, req->seq, type, pl, len);
    s_last_seq = req->seq;
    s_last_type = req->type;
    uart1_write(s_last_reply, s_last_reply_len);
}

const proto_frame_t *link_poll(void)
{
    if (!s_inited) {
        proto_parser_init(&s_parser);
        s_inited = 1;
    }
    uint8_t b;
    while (rb_get(&g_uart_rx, &b)) {
        proto_rx_t r = proto_parse_byte(&s_parser, b, millis());
        if (r == PROTO_RX_BAD_CRC) {
            uint8_t pl[2] = { s_parser.frame.seq, E_BAD_CRC };
            uint8_t out[8];
            uart1_write(out, proto_build(out, s_parser.frame.seq, T_NACK, pl, 2));
        } else if (r == PROTO_RX_FRAME) {
            const proto_frame_t *f = &s_parser.frame;
            if (f->type == T_ACK || f->type == T_NACK) {
                continue;                    /* ECU khong cho ACK cua ai */
            }
            if (s_last_seq == f->seq && s_last_type == f->type && s_last_reply_len) {
                uart1_write(s_last_reply, s_last_reply_len);   /* goi trung */
                continue;
            }
            return f;
        }
    }
    return 0;
}

void link_ack(const proto_frame_t *req, const uint8_t *data, uint8_t len)
{
    uint8_t pl[PROTO_MAX_PAYLOAD];
    if (len > PROTO_MAX_PAYLOAD - 1u) {
        len = PROTO_MAX_PAYLOAD - 1u;
    }
    pl[0] = req->seq;
    for (uint8_t i = 0; i < len; i++) {
        pl[1 + i] = data[i];
    }
    remember_and_send(req, T_ACK, pl, (uint8_t)(len + 1u));
}

void link_nack(const proto_frame_t *req, uint8_t err)
{
    uint8_t pl[2] = { req->seq, err };
    remember_and_send(req, T_NACK, pl, 2);
}

void link_send(uint8_t type, const uint8_t *data, uint8_t len)
{
    uint8_t out[PROTO_MAX_FRAME];
    uart1_write(out, proto_build(out, s_tx_seq++, type, data, len));
}
