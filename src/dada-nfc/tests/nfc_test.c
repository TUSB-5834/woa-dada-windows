/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "../core.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t rx_stream[2048];
    size_t rx_head;
    size_t rx_tail;

    uint8_t tx_log[32][DN_ST54L_RAW_MAX];
    size_t tx_lens[32];
    size_t tx_count;

    int reset_log[16];
    size_t reset_count;
    int reset_state;

    int nacks_before_read;
    int nacks_before_write;
    int auto_respond;
    int emit_mode_reset_ntf;
    uint64_t now_ms;
} MOCK_ST54L;

static void mock_push_rx(MOCK_ST54L *m, const uint8_t *bytes, size_t len) {
    assert(m->rx_tail + len <= sizeof(m->rx_stream));
    memcpy(m->rx_stream + m->rx_tail, bytes, len);
    m->rx_tail += len;
}

static int mock_i2c_read(void *cookie, uint8_t *data, size_t len) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    if (m->nacks_before_read > 0) {
        m->nacks_before_read--;
        return DN_ERR_NACK;
    }
    if (m->rx_tail - m->rx_head < len)
        return DN_ERR_NACK;
    memcpy(data, m->rx_stream + m->rx_head, len);
    m->rx_head += len;
    return DN_OK;
}

static int mock_i2c_write(void *cookie, const uint8_t *data, size_t len) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    if (m->nacks_before_write > 0) {
        m->nacks_before_write--;
        return DN_ERR_NACK;
    }
    assert(m->tx_count < 32u);
    memcpy(m->tx_log[m->tx_count], data, len);
    m->tx_lens[m->tx_count] = len;
    m->tx_count++;

    if (m->auto_respond) {
        if (len == 4u && data[0] == 0x20u && data[1] == 0x00u) {
            static const uint8_t kRstRsp[] = { 0x40u, 0x00u, 0x01u, 0x00u };
            const uint8_t kRstNtf[] = {
                0x60u, 0x00u, 0x0bu, 0x02u, data[3], 0x20u, 0x02u, 0x06u, 0x06u, 0x51u, 0x02u, 0x14u, 0x09u, 0x03u
            };
            mock_push_rx(m, kRstRsp, sizeof(kRstRsp));
            mock_push_rx(m, kRstNtf, sizeof(kRstNtf));
        } else if (len == 5u && data[0] == 0x20u && data[1] == 0x01u) {
            static const uint8_t kInitRsp[] = {
                0x40u, 0x01u, 0x0au, 0x00u, 0x1au, 0x7eu, 0x06u, 0x00u, 0x02u, 0xffu, 0x00u, 0x04u, 0x01u
            };
            mock_push_rx(m, kInitRsp, sizeof(kInitRsp));
        } else if (len == 5u && data[0] == 0x2fu && data[1] == 0x02u) {
            static const uint8_t kPropRsp[] = { 0x4fu, 0x02u, 0x01u, 0x00u };
            static const uint8_t kDiagNtf[] = { 0x6fu, 0x02u, 0x02u, 0xaa, 0x55 };
            mock_push_rx(m, kPropRsp, sizeof(kPropRsp));
            mock_push_rx(m, kDiagNtf, sizeof(kDiagNtf));
            if (m->emit_mode_reset_ntf) {
                static const uint8_t kModeRst[] = {
                    0x60u, 0x00u, 0x0bu, 0xa0u, 0x00u, 0x20u, 0x02u, 0x06u, 0x06u, 0x51u, 0x02u, 0x14u, 0x09u, 0x03u
                };
                mock_push_rx(m, kModeRst, sizeof(kModeRst));
            }
        } else if (len >= 4u && data[0] == 0x20u && data[1] == 0x03u) {
            /* CORE_GET_CONFIG: ST54L rejects NCI 1.x CON_DISCOVERY_PARAM (0x54) */
            int has54 = 0;
            for (size_t i = 4u; i < len; i++)
                if (data[i] == 0x54u)
                    has54 = 1;
            if (has54) {
                static const uint8_t kReject[] = { 0x40u, 0x03u, 0x04u, 0x09u, 0x01u, 0x54u, 0x00u };
                mock_push_rx(m, kReject, sizeof(kReject));
            } else {
                uint8_t rsp[64] = { 0x40u, 0x03u, 0x02u, 0x00u, data[3] };
                size_t o = 5u;
                for (size_t i = 4u; i < len; i++) {
                    rsp[o++] = data[i];
                    rsp[o++] = 1u;
                    rsp[o++] = 0xaau;
                }
                rsp[2] = (uint8_t)(o - 3u);
                mock_push_rx(m, rsp, o);
            }
        } else if (len >= 4u && data[0] == 0x20u && data[1] == 0x02u) {
            static const uint8_t kSetRsp[] = { 0x40u, 0x02u, 0x02u, 0x00u, 0x00u };
            mock_push_rx(m, kSetRsp, sizeof(kSetRsp));
        } else if (len >= 4u && data[0] == 0x21u && data[1] == 0x01u) {
            static const uint8_t kRouteRsp[] = { 0x41u, 0x01u, 0x01u, 0x00u };
            mock_push_rx(m, kRouteRsp, sizeof(kRouteRsp));
        } else if (len >= 4u && data[0] == 0x21u && data[1] == 0x03u) {
            static const uint8_t kDiscRsp[] = { 0x41u, 0x03u, 0x01u, 0x00u };
            mock_push_rx(m, kDiscRsp, sizeof(kDiscRsp));
        } else if (len >= 4u && data[0] == 0x21u && data[1] == 0x06u) {
            static const uint8_t kDeactRsp[] = { 0x41u, 0x06u, 0x01u, 0x00u };
            mock_push_rx(m, kDeactRsp, sizeof(kDeactRsp));
        }
    }
    return DN_OK;
}

static void mock_set_reset(void *cookie, int high) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    m->reset_state = high ? 1 : 0;
    if (m->reset_count < 16u)
        m->reset_log[m->reset_count++] = m->reset_state;

    /* On second rising edge of GPIO34 reset, enqueue ST54L boot identity frame with 0x7e sync prefix */
    if (m->reset_count == 4u && m->reset_state == 1) {
        static const uint8_t kBootStream[] = {
            0x7eu, 0x7eu,
            0x60u, 0x00u, 0x0bu, 0x01u, 0x00u, 0x20u, 0x02u, 0x06u, 0x06u, 0x51u, 0x02u, 0x14u, 0x09u, 0x03u
        };
        mock_push_rx(m, kBootStream, sizeof(kBootStream));
    }
}

static int mock_get_irq(void *cookie) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    return (m->rx_tail > m->rx_head) ? 1 : 0;
}

static void mock_sleep_ms(void *cookie, unsigned ms) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    m->now_ms += ms;
}

static uint64_t mock_now_ms(void *cookie) {
    MOCK_ST54L *m = (MOCK_ST54L *)cookie;
    return m->now_ms;
}

static void bind_mock(MOCK_ST54L *m, DN_CORE *c) {
    memset(m, 0, sizeof(*m));
    DN_IO io = {
        m, mock_i2c_write, mock_i2c_read, mock_set_reset, mock_get_irq, mock_sleep_ms, mock_now_ms
    };
    dn_core_init(c, &io);
}

static void test_boot_and_selftest_with_mode_reset(void) {
    MOCK_ST54L m;
    DN_CORE c;
    bind_mock(&m, &c);
    m.auto_respond = 1;
    m.emit_mode_reset_ntf = 1;
    m.nacks_before_read = 2; /* verify 5x address-NACK retry */
    m.nacks_before_write = 1;

    DADA_NFC_SELFTEST_RESULT res;
    int rc = dn_selftest(&c, &res);
    assert(rc == DN_OK);
    assert(res.identified == 1u);
    assert(res.rf_mode_armed == 1u);
    assert(res.nci_version == 0x20u);
    assert(res.hw_rev == 0x51u);
    assert(res.fw_version == 0x02140903u);
    assert(res.pll_error_count == 0u);
    assert(res.init_rsp_len == 13u);

    /* Reset pulse sequence 0 -> 1 -> 0 -> 1 + kept high (1) on close */
    assert(m.reset_count == 5u);
    assert(m.reset_log[0] == 0 && m.reset_log[1] == 1 && m.reset_log[2] == 0 && m.reset_log[3] == 1 && m.reset_log[4] == 1);
    assert(m.reset_state == 1);

    /* Exact Linux wire sequence: CORE_RESET -> pre-CORE_INIT -> 2F 02 02 02 01 -> final CORE_INIT */
    assert(m.tx_count == 4u);
    assert(m.tx_log[0][0] == 0x20u && m.tx_log[0][1] == 0x00u);
    assert(m.tx_log[1][0] == 0x20u && m.tx_log[1][1] == 0x01u);
    assert(m.tx_log[2][0] == 0x2fu && m.tx_log[2][1] == 0x02u);
    assert(m.tx_log[3][0] == 0x20u && m.tx_log[3][1] == 0x01u);

    DADA_NFC_SNAPSHOT snap;
    dn_fill_snapshot(&c, &snap);
    assert(snap.sync_7e_stripped == 2u);
    assert(snap.prop_ntf_dropped == 1u);
    assert(snap.error_count == 0u);
}

static void test_selftest_already_in_rf_mode_without_reset_ntf(void) {
    MOCK_ST54L m;
    DN_CORE c;
    bind_mock(&m, &c);
    m.auto_respond = 1;
    m.emit_mode_reset_ntf = 0; /* Simulate NVM already in RF mode: 4F 02 01 00 without 60 00 A0 */

    DADA_NFC_SELFTEST_RESULT res;
    int rc = dn_selftest(&c, &res);
    assert(rc == DN_OK);
    assert(res.rf_mode_armed == 1u);
    /* Should issue Keep-Config CORE_RESET (20 00 01 00) before final CORE_INIT */
    assert(m.tx_count == 5u);
    assert(m.tx_log[3][0] == 0x20u && m.tx_log[3][1] == 0x00u && m.tx_log[3][3] == 0x00u);
    assert(m.tx_log[4][0] == 0x20u && m.tx_log[4][1] == 0x01u);
}

static void test_mifare_classic_and_pll_error_handling(void) {
    MOCK_ST54L m;
    DN_CORE c;
    bind_mock(&m, &c);
    m.auto_respond = 1;
    m.emit_mode_reset_ntf = 1;

    assert(dn_open(&c) == DN_OK);
    c.rf_mode_armed = 1u;

    /* 0a. CORE_INIT_RSP (40 01) advertises ST54L RF Interface 0x90 as NXP TAG_CMD 0x80 */
    m.auto_respond = 0;
    const uint8_t init_rsp_st54l[] = {
        0x40u, 0x01u, 0x1au, 0x00u, 0x2au, 0x7eu, 0x06u, 0x00u, 0x01u, 0x00u, 0x04u, 0xffu, 0xffu,
        0x00u, 0x0cu, 0x01u, 0x05u, 0x01u, 0x01u, 0x02u, 0x02u, 0x01u, 0x02u, 0x03u, 0x00u, 0x00u,
        0x00u, 0x90u, 0x00u
    };
    mock_push_rx(&m, init_rsp_st54l, sizeof(init_rsp_st54l));
    uint8_t rx[DADA_NFC_MAX_FRAME_BYTES];
    size_t rx_len = 0u;
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 29u && rx[27] == DN_NCI_RF_INTF_MIFARE && rx[28] == 0x00u);

    /* 0b. RF_DISCOVER_MAP_CMD (21 00) translates Windows NXP TAG_CMD 0x80/0x80 -> ST54L 0x90/0x90 */
    const uint8_t map_cmd[] = { 0x21u, 0x00u, 0x07u, 0x02u, 0x04u, 0x03u, 0x02u, 0x80u, 0x01u, 0x80u };
    assert(dn_send_nci(&c, map_cmd, sizeof(map_cmd)) == DN_OK);
    assert(m.tx_log[m.tx_count - 1u][7] == 0x90u && m.tx_log[m.tx_count - 1u][9] == 0x90u);

    /* 1. RF_DISCOVER_NTF (61 03) with ST MIFARE Classic 0x90 on discovery ID 3 -> NfcCx 0x80 */
    const uint8_t disc_ntf[] = { 0x61u, 0x03u, 0x06u, 0x03u, 0x90u, 0x00u, 0x01u, 0x00u, 0x00u };
    mock_push_rx(&m, disc_ntf, sizeof(disc_ntf));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx[4] == DN_NCI_RF_PROTO_MIFARE);

    /* 2. Host sends RF_SELECT_CMD (21 04) for ID 3 with MIFARE (0x80/0x80) -> translated back to 0x90 / 0x90 */
    const uint8_t sel_cmd[] = { 0x21u, 0x04u, 0x03u, 0x03u, DN_NCI_RF_PROTO_MIFARE, DN_NCI_RF_INTF_MIFARE };
    assert(dn_send_nci(&c, sel_cmd, sizeof(sel_cmd)) == DN_OK);
    assert(m.tx_log[m.tx_count - 1u][4] == 0x90u && m.tx_log[m.tx_count - 1u][5] == 0x90u);

    /* 3. RF_INTF_ACTIVATED_NTF (61 05) with live 1K card UID 44-D7-3A-F8 -> 0x80 / 0x80 + UID captured */
    const uint8_t act_ntf[] = {
        0x61u, 0x05u, 0x15u, 0x01u, 0x90u, 0x90u, 0x00u, 0xffu, 0x00u, 0x0au,
        0x04u, 0x00u, 0x04u, 0x44u, 0xd7u, 0x3au, 0xf8u, 0x01u, 0x08u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u
    };
    mock_push_rx(&m, act_ntf, sizeof(act_ntf));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx[4] == DN_NCI_RF_INTF_MIFARE && rx[5] == DN_NCI_RF_PROTO_MIFARE);
    assert(c.classic_uid[0] == 0x44u && c.classic_uid[1] == 0xd7u &&
           c.classic_uid[2] == 0x3au && c.classic_uid[3] == 0xf8u);

    /* 3a. Preset-key MFC_AUTHENTICATE_REQ (40 00 01 = Sector 0, Key A MAD) -> ST54L 12B Crypto1 auth */
    const uint8_t auth_preset[] = { 0x00u, 0x00u, 0x03u, 0x40u, 0x00u, 0x01u };
    assert(dn_send_nci(&c, auth_preset, sizeof(auth_preset)) == DN_OK);
    const uint8_t *auth_wire = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 15u && auth_wire[2] == 12u);
    assert(auth_wire[3] == 0x60u && auth_wire[4] == 0x00u);
    assert(auth_wire[5] == 0x44u && auth_wire[6] == 0xd7u && auth_wire[7] == 0x3au && auth_wire[8] == 0xf8u);
    assert(auth_wire[9] == 0xa0u && auth_wire[14] == 0xa5u);
    const uint8_t auth_fail_rx[] = { 0x00u, 0x00u, 0x01u, 0x03u };
    mock_push_rx(&m, auth_fail_rx, sizeof(auth_fail_rx));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 5u && rx[2] == 2u && rx[3] == 0x40u && rx[4] == 0x03u);

    /* 3b. Explicit-key MFC_AUTHENTICATE_REQ (Sector 1 -> Block 4, Key B = 0x80|0x10) -> 00 00 02 40 00 */
    const uint8_t auth_explicit[] = {
        0x00u, 0x00u, 0x09u, 0x40u, 0x01u, 0x90u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u
    };
    assert(dn_send_nci(&c, auth_explicit, sizeof(auth_explicit)) == DN_OK);
    auth_wire = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 15u && auth_wire[3] == 0x61u && auth_wire[4] == 0x04u);
    assert(auth_wire[9] == 0x11u && auth_wire[14] == 0x66u);
    const uint8_t auth_ok_rx[] = { 0x00u, 0x00u, 0x01u, 0x00u };
    mock_push_rx(&m, auth_ok_rx, sizeof(auth_ok_rx));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 5u && rx[2] == 2u && rx[3] == 0x40u && rx[4] == 0x00u);

    /* 3c. XCHG_DATA_REQ (10 30 04 = READ block 4) -> stripped to 30 04, 16B reply wrapped as 10 <16B> 00 */
    const uint8_t read_cmd[] = { 0x00u, 0x00u, 0x03u, 0x10u, 0x30u, 0x04u };
    assert(dn_send_nci(&c, read_cmd, sizeof(read_cmd)) == DN_OK);
    assert(m.tx_lens[m.tx_count - 1u] == 5u && m.tx_log[m.tx_count - 1u][3] == 0x30u && m.tx_log[m.tx_count - 1u][4] == 0x04u);

    uint8_t bare_read[19] = { 0x00u, 0x00u, 16u };
    for (unsigned i = 0; i < 16u; i++)
        bare_read[3u + i] = (uint8_t)(0xa0u + i);
    mock_push_rx(&m, bare_read, sizeof(bare_read));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 21u && rx[2] == 18u && rx[3] == 0x10u && rx[4] == 0xa0u && rx[19] == 0xafu && rx[20] == 0x00u);

    /* 3d. 2-step MIFARE Classic WRITE (10 A0 08 -> synth credit+ACK, then 10 <16B> -> A0 08 <16B>) */
    const uint8_t wr_step1[] = { 0x00u, 0x00u, 0x03u, 0x10u, 0xa0u, 0x08u };
    size_t tx_before = m.tx_count;
    assert(dn_send_nci(&c, wr_step1, sizeof(wr_step1)) == DN_OK);
    assert(m.tx_count == tx_before); /* buffered locally until 16-byte payload arrives */
    assert(dn_has_pending_rx(&c));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 6u && rx[0] == 0x60u && rx[1] == 0x06u && rx[5] == 0x01u); /* Conn0 credit */
    assert(dn_has_pending_rx(&c));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 6u && rx[3] == 0x10u && rx[4] == 0x0au && rx[5] == 0x00u); /* 4-bit ACK 0x0A */
    assert(!dn_has_pending_rx(&c));

    uint8_t wr_step2[20] = { 0x00u, 0x00u, 0x11u, 0x10u };
    for (unsigned i = 0; i < 16u; i++)
        wr_step2[4u + i] = (uint8_t)(0x50u + i);
    assert(dn_send_nci(&c, wr_step2, sizeof(wr_step2)) == DN_OK);
    assert(m.tx_count == tx_before + 1u);
    const uint8_t *wr_wire = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 21u && wr_wire[2] == 18u);
    assert(wr_wire[3] == 0xa0u && wr_wire[4] == 0x08u && wr_wire[5] == 0x50u && wr_wire[20] == 0x5fu);
    const uint8_t wr_ok_rx[] = { 0x00u, 0x00u, 0x01u, 0x00u };
    mock_push_rx(&m, wr_ok_rx, sizeof(wr_ok_rx));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 6u && rx[3] == 0x10u && rx[4] == 0x0au && rx[5] == 0x00u);

    /* 3e. HLTA (10 50 00) timeout 0xB3 from ST54L -> translated to NXP RF_TIMEOUT 10 B2 */
    const uint8_t hlta_cmd[] = { 0x00u, 0x00u, 0x03u, 0x10u, 0x50u, 0x00u };
    assert(dn_send_nci(&c, hlta_cmd, sizeof(hlta_cmd)) == DN_OK);
    const uint8_t hlta_rx[] = { 0x00u, 0x00u, 0x01u, 0xb3u };
    mock_push_rx(&m, hlta_rx, sizeof(hlta_rx));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 5u && rx[2] == 2u && rx[3] == 0x10u && rx[4] == 0xb2u);

    /* 4. PLL error notification (60 07 01 E6) increments pll_error_count */
    const uint8_t pll_err[] = { 0x60u, 0x07u, 0x01u, 0xe6u };
    mock_push_rx(&m, pll_err, sizeof(pll_err));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(c.pll_error_count == 1u);

    dn_close(&c);
}

static void test_get_config_unsupported_param_is_learned(void) {
    MOCK_ST54L m;
    DN_CORE c;
    bind_mock(&m, &c);
    m.auto_respond = 1;
    m.emit_mode_reset_ntf = 1;
    assert(dn_open(&c) == DN_OK);
    c.rf_mode_armed = 1u;

    uint8_t rx[DADA_NFC_MAX_FRAME_BYTES];
    size_t rx_len = 0u;
    const uint8_t get_cmd[] = { 0x20u, 0x03u, 0x04u, 0x03u, 0x21u, 0x54u, 0x30u };

    /* First attempt: ST54L rejects 0x54, response passed through unchanged */
    assert(dn_send_nci(&c, get_cmd, sizeof(get_cmd)) == DN_OK);
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx_len == 7u && rx[3] == 0x09u && rx[5] == 0x54u);
    assert(c.unsup_count == 1u && c.unsup_ids[0] == 0x54u);

    /* Retry: 0x54 stripped on the wire, answered locally in the response */
    assert(dn_send_nci(&c, get_cmd, sizeof(get_cmd)) == DN_OK);
    const uint8_t *wire = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 6u && wire[2] == 3u && wire[3] == 2u);
    assert(wire[4] == 0x21u && wire[5] == 0x30u);
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(rx[3] == 0x00u && rx[4] == 3u && rx_len == 14u && rx[2] == 11u);
    assert(rx[11] == 0x54u && rx[12] == 1u && rx[13] == 0u);

    /* SET_CONFIG with 0x54 only: stripped to zero params, value cached for later GET */
    const uint8_t set_cmd[] = { 0x20u, 0x02u, 0x04u, 0x01u, 0x54u, 0x01u, 0x01u };
    m.auto_respond = 0;
    assert(dn_send_nci(&c, set_cmd, sizeof(set_cmd)) == DN_OK);
    assert(m.tx_lens[m.tx_count - 1u] == 4u && m.tx_log[m.tx_count - 1u][3] == 0u);
    assert(c.unsup_vals[0] == 0x01u);
    assert(c.config_params_filtered == 2u);
    dn_close(&c);
}

static void test_hce_type4_card_emulation_and_set_config_reject(void) {
    MOCK_ST54L m;
    DN_CORE c;
    bind_mock(&m, &c);
    m.auto_respond = 1;
    m.emit_mode_reset_ntf = 1;
    assert(dn_open(&c) == DN_OK);
    c.rf_mode_armed = 1u;

    /* Verify NCI 2.0 SET_CONFIG_RSP (40 02) 1-byte rejected ID learning */
    m.auto_respond = 0;
    const uint8_t set_bad[] = { 0x20u, 0x02u, 0x07u, 0x02u, 0xa1u, 0x01u, 0x01u, 0xa2u, 0x01u, 0x02u };
    assert(dn_send_nci(&c, set_bad, sizeof(set_bad)) == DN_OK);
    const uint8_t set_rej[] = { 0x40u, 0x02u, 0x04u, 0x09u, 0x02u, 0xa1u, 0xa2u };
    mock_push_rx(&m, set_rej, sizeof(set_rej));
    uint8_t rx[DADA_NFC_MAX_FRAME_BYTES];
    size_t rx_len = 0u;
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_OK);
    assert(c.unsup_count == 2u && c.unsup_ids[0] == 0xa1u && c.unsup_ids[1] == 0xa2u);

    /* Arm Type-4A HCE with the exact 37-byte Genshin Impact NDEF record & UID 44-D7-3A-F8 */
    static const uint8_t kGenshinNdef[37] = {
        0xd4u, 0x0fu, 0x13u,
        'a','n','d','r','o','i','d','.','c','o','m',':','p','k','g',
        'c','o','m','.','m','i','H','o','Y','o','.','Y','u','a','n','s','h','e','n'
    };
    DADA_NFC_CE_CONFIG cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.size = sizeof(cfg);
    cfg.enabled = 1u;
    cfg.prefer_isodep = 1u;
    cfg.uid_len = 4u;
    cfg.uid[0] = 0x44u; cfg.uid[1] = 0xd7u; cfg.uid[2] = 0x3au; cfg.uid[3] = 0xf8u;
    cfg.ndef_len = sizeof(kGenshinNdef);
    memcpy(cfg.ndef, kGenshinNdef, sizeof(kGenshinNdef));

    m.auto_respond = 1;
    m.tx_count = 0u;
    assert(dn_set_ce_config(&c, &cfg) == DN_OK);

    DADA_NFC_CE_STATUS st;
    dn_get_ce_status(&c, &st);
    assert(st.enabled == 1u && st.prefer_isodep == 1u && st.uid_applied == 1u && st.ndef_len == 37u);

    /* Simulate external phone tap: Field ON -> Listen ISO-DEP Activated -> PPSE -> T4T AID -> CC -> NDEF */
    m.auto_respond = 0;
    m.tx_count = 0u;
    const uint8_t act_ce[] = {
        0x61u, 0x05u, 0x0bu, 0x01u, 0x02u, 0x04u, 0x80u, 0xffu, 0x01u, 0x00u, 0x00u, 0x01u, 0x80u, 0x00u
    };
    mock_push_rx(&m, act_ce, sizeof(act_ce));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(c.ce_active == 1u);

    const uint8_t field_on[] = { 0x61u, 0x07u, 0x01u, 0x01u };
    mock_push_rx(&m, field_on, sizeof(field_on));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);

    /* 1) Android probes PPSE 2PAY.SYS.DDF01 -> 6A 82 */
    const uint8_t sel_ppse[] = {
        0x00u, 0x00u, 0x14u, 0x00u, 0xa4u, 0x04u, 0x00u, 0x0eu,
        '2','P','A','Y','.','S','Y','S','.','D','D','F','0','1', 0x00u
    };
    mock_push_rx(&m, sel_ppse, sizeof(sel_ppse));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(m.tx_count == 1u && m.tx_lens[0] == 5u && m.tx_log[0][3] == 0x6au && m.tx_log[0][4] == 0x82u);

    const uint8_t conn_credit[] = { 0x60u, 0x06u, 0x03u, 0x01u, 0x00u, 0x01u };
    mock_push_rx(&m, conn_credit, sizeof(conn_credit));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);

    /* 2) SELECT NDEF Tag Application D2760000850101 -> 90 00 */
    const uint8_t sel_ndef_app[] = {
        0x00u, 0x00u, 0x0du, 0x00u, 0xa4u, 0x04u, 0x00u, 0x07u,
        0xd2u, 0x76u, 0x00u, 0x00u, 0x85u, 0x01u, 0x01u, 0x00u
    };
    mock_push_rx(&m, sel_ndef_app, sizeof(sel_ndef_app));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(m.tx_log[m.tx_count - 1u][3] == 0x90u && m.tx_log[m.tx_count - 1u][4] == 0x00u);

    /* 3) SELECT CC E103 + READ BINARY 15B */
    const uint8_t sel_cc[] = { 0x00u, 0x00u, 0x07u, 0x00u, 0xa4u, 0x00u, 0x0cu, 0x02u, 0xe1u, 0x03u };
    const uint8_t rd_cc[]  = { 0x00u, 0x00u, 0x05u, 0x00u, 0xb0u, 0x00u, 0x00u, 0x0fu };
    mock_push_rx(&m, sel_cc, sizeof(sel_cc));
    mock_push_rx(&m, rd_cc, sizeof(rd_cc));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    const uint8_t *cc_rsp = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 20u && cc_rsp[3] == 0x00u && cc_rsp[4] == 0x0fu && cc_rsp[18] == 0x90u);

    /* 4) SELECT NDEF E104 + READ NLEN (00 25) + READ 37B payload */
    const uint8_t sel_ndef[] = { 0x00u, 0x00u, 0x07u, 0x00u, 0xa4u, 0x00u, 0x0cu, 0x02u, 0xe1u, 0x04u };
    const uint8_t rd_nlen[]  = { 0x00u, 0x00u, 0x05u, 0x00u, 0xb0u, 0x00u, 0x00u, 0x02u };
    const uint8_t rd_body[]  = { 0x00u, 0x00u, 0x05u, 0x00u, 0xb0u, 0x00u, 0x02u, 0x25u };
    mock_push_rx(&m, sel_ndef, sizeof(sel_ndef));
    mock_push_rx(&m, rd_nlen, sizeof(rd_nlen));
    mock_push_rx(&m, rd_body, sizeof(rd_body));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    const uint8_t *nlen_rsp = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 7u && nlen_rsp[3] == 0x00u && nlen_rsp[4] == 0x25u && nlen_rsp[5] == 0x90u);
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    const uint8_t *body_rsp = m.tx_log[m.tx_count - 1u];
    assert(m.tx_lens[m.tx_count - 1u] == 42u && memcmp(&body_rsp[3], kGenshinNdef, 37u) == 0 && body_rsp[40] == 0x90u);

    /* 5) Reader leaves RF field -> 61 06 02 02 04 returns cleanly to RFST_DISCOVERY */
    const uint8_t deact_disc[] = { 0x61u, 0x06u, 0x02u, 0x02u, 0x04u };
    mock_push_rx(&m, deact_disc, sizeof(deact_disc));
    assert(dn_receive_nci(&c, rx, &rx_len) == DN_ERR_SKIP);
    assert(c.ce_active == 0u);

    dn_get_ce_status(&c, &st);
    assert(st.rf_field_ntfs == 1u && st.listen_activations == 1u &&
           st.select_aid_count == 1u && st.ndef_reads == 1u && st.apdu_count == 7u);
    dn_close(&c);
}

int main(void) {
    test_boot_and_selftest_with_mode_reset();
    test_selftest_already_in_rf_mode_without_reset_ntf();
    test_mifare_classic_and_pll_error_handling();
    test_get_config_unsupported_param_is_learned();
    test_hce_type4_card_emulation_and_set_config_reject();
    puts("nfc passed");
    return 0;
}
