/* SPDX-License-Identifier: LGPL-3.0-only
 * Copyright (c) 2026 Erik Fuller and OpenVCX contributors.
 * See LICENSE and COPYING for terms; provided without warranty.
 */
/* Offline regressions using the real backend/API, a scripted device and a
 * real competing RX thread. No COM port is opened. */
#include <windows.h>
#include <stdint.h>
static long config_test_xact(uint8_t, uint8_t, const uint8_t *, int);
static BOOL WINAPI test_write(HANDLE, LPCVOID, DWORD, LPDWORD, LPOVERLAPPED);
static DWORD WINAPI test_ini(LPCSTR, LPCSTR, LPCSTR, LPSTR, DWORD, LPCSTR);
#define VCX_CONFIG_TEST
#define WriteFile test_write
#define GetPrivateProfileStringA test_ini
#include "device_vcx.c"
#include "api.c"
#undef WriteFile
#undef GetPrivateProfileStringA

static int failures, warm = 1;
static long stop_result, add_result, enable_result, off_result, on_result;
static bool device_slots[DEV_MAX_CHANNELS][VCX_FW_PERIODIC_SLOTS], rail_on;
static int off_count, tx_fail;
static long open_result;
static HANDLE rx_attempted, rx_thread;
static HANDLE init_sent;
static bool inject_rx;
static uint8_t periodic_wire[25], periodic_wire_chan;
static int periodic_wire_len, periodic_enables, port_writes;
static uint8_t last_port_frame[64]; static DWORD last_port_frame_len;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static DWORD WINAPI test_ini(LPCSTR section, LPCSTR key, LPCSTR fallback,
                             LPSTR out, DWORD cap, LPCSTR path)
{
    (void)section; (void)path;
    const char *value = !strcmp(key, "keep_warm") ? (warm ? "1" : "0") : fallback;
    if (!cap) return 0;
    snprintf(out, cap, "%s", value);
    return (DWORD)strlen(out);
}

static long config_test_xact(uint8_t op, uint8_t ch, const uint8_t *p, int n)
{
    if (s_com == INVALID_HANDLE_VALUE) return -1;
    if (op == VCX_OP_OPEN && open_result) return open_result;
    if (op == VCX_OP_PERIODIC_ADD) {
        CHECK(ch < DEV_MAX_CHANNELS && p[1] < VCX_FW_PERIODIC_SLOTS);
        if (n == 9) {
            if (stop_result) return stop_result; /* stop never reached device */
            device_slots[ch][p[1]] = false;
        } else {
            CHECK(n <= (int)sizeof(periodic_wire));
            if (n <= (int)sizeof(periodic_wire)) memcpy(periodic_wire, p, n);
            periodic_wire_len = n; periodic_wire_chan = ch;
            device_slots[ch][p[1]] = true;
            return add_result; /* negative means applied, but reply lost */
        }
    }
    if (op == VCX_OP_PERIODIC_CTRL) {
        CHECK(n == 1 && p[0] == 1);
        periodic_enables++;
        return enable_result;
    }
    if (op == 0x85) {
        if (p[1] == 0xFF) {
            off_count++;
            if (off_result) return off_result;
            rail_on = false;
        } else {
            rail_on = true;
            return on_result;
        }
    }
    return STATUS_NOERROR;
}

static DWORD WINAPI receive_during_write(LPVOID unused)
{
    (void)unused;
    /* Signal only after attempting the channel lock, making the contention
     * deterministic instead of depending on thread scheduling or Sleep. */
    BOOL acquired = TryEnterCriticalSection(&s_chan);
    SetEvent(rx_attempted);
    if (acquired) LeaveCriticalSection(&s_chan);
    uint8_t frame[15] = {0x80,0,0,0, 0,0,0,0, 0,5, 0,0,7,0xE8,0x62};
    route_rx(0, frame, sizeof(frame), 0);
    return 0;
}

static BOOL WINAPI test_write(HANDLE port, LPCVOID bytes, DWORD n,
                              LPDWORD written, LPOVERLAPPED overlapped)
{
    (void)port; (void)overlapped;
    port_writes++;
    last_port_frame_len = n < (DWORD)sizeof(last_port_frame) ? n : (DWORD)sizeof(last_port_frame);
    memcpy(last_port_frame, bytes, last_port_frame_len);
    if (init_sent) SetEvent(init_sent);
    if (inject_rx) {
        rx_thread = CreateThread(NULL, 0, receive_during_write, NULL, 0, NULL);
        CHECK(rx_thread != NULL);
        CHECK(WaitForSingleObject(rx_attempted, 1000) == WAIT_OBJECT_0);
        /* The reader must be waiting for s_chan while WriteFile is active. */
        CHECK(WaitForSingleObject(rx_thread, 20) == WAIT_TIMEOUT);
    }
    *written = tx_fail ? 0 : n;
    if (tx_fail) SetLastError(ERROR_WRITE_FAULT);
    return !tx_fail;
}

static void reset_channel(void)
{
    dev_channels_clear();
    if (s_com != INVALID_HANDLE_VALUE) CloseHandle(s_com);
    s_com = CreateEvent(NULL, FALSE, FALSE, NULL); /* harmless stand-in handle */
    CHECK(s_com != NULL);
    memset(s_periodic, 0, sizeof(s_periodic));
    memset(s_fw_slot_used, 0, sizeof(s_fw_slot_used));
    memset(device_slots, 0, sizeof(device_slots));
    memset(s_cfg_n, 0, sizeof(s_cfg_n));
    s_prog_maybe_on = rail_on = false;
    s_prog_pin = 0; s_prog_target_mv = 0;
    stop_result = add_result = enable_result = off_result = on_result = 0;
    off_count = tx_fail = 0; inject_rx = false; warm = 1;
    periodic_wire_len = periodic_enables = 0;
    dev_session_clear_loss();
    s_session_active = true; g_open = 1;
    CHECK(dev_channel_add(1, J2534_ISO15765) != NULL);
}

/* ---- diagnostic log capture: the real logger, pointed at a scratch file ---- */
static void log_capture_begin(void)
{
    char dir[MAX_PATH];
    DWORD len = GetTempPathA(sizeof(dir), dir);
    if (!len || len >= sizeof(dir) || !GetTempFileNameA(dir, "vcx", 0, s_logpath)) {
        fprintf(stderr, "Cannot create temporary lifecycle log (error %lu)\n", GetLastError());
        exit(1);
    }
    s_log_failed = false; s_log_level = 2;
    InterlockedExchange(&s_logging, 1);
}

/* Stop logging and return the file's text (caller frees). */
static char *log_capture_end(void)
{
    dev_log_runs_flush(0);
    EnterCriticalSection(&s_log_cs);
    InterlockedExchange(&s_logging, 0);
    if (s_logf) { fclose(s_logf); s_logf = NULL; }
    s_log_header_done = false;
    LeaveCriticalSection(&s_log_cs);
    FILE *f = fopen(s_logpath, "r");     /* text mode: the log is written with CRLF */
    if (!f) { DeleteFileA(s_logpath); return NULL; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    char *text = calloc(1, (size_t)n + 1);
    if (text) text[fread(text, 1, (size_t)n, f)] = 0;
    fclose(f);
    CHECK(DeleteFileA(s_logpath));
    return text;
}

static int count_of(const char *text, const char *needle)
{
    int n = 0;
    for (const char *p = text; (p = strstr(p, needle)) != NULL; p += strlen(needle)) n++;
    return n;
}

static void push_rx(void)
{
    uint8_t bytes[5] = {0,0,7,0xE8,0x62};
    EnterCriticalSection(&s_chan);
    CHECK(chan_push_locked(&s_channels[0], 0, bytes, sizeof(bytes), 0) == CHAN_PUSH_OK);
    LeaveCriticalSection(&s_chan);
}

static DWORD WINAPI empty_reads(LPVOID unused)
{
    (void)unused;
    PASSTHRU_MSG m; unsigned long n;
    for (int i = 0; i < 5; i++) { n = 1; PassThruReadMsgs(1, &m, &n, 0); }
    return 0;
}

/* A host polling at line rate gets one log line per run of identical
 * outcomes, per thread; GetLastError still describes each call. */
static void log_collapse_contract(void)
{
    static PASSTHRU_MSG msgs[2];
    char err[256];
    unsigned long n;
    reset_channel();
    log_capture_begin();
    for (int i = 0; i < 50; i++) {
        n = 1;
        CHECK(PassThruReadMsgs(1, msgs, &n, 0) == ERR_BUFFER_EMPTY && n == 0);
    }
    CHECK(PassThruGetLastError(err) == 0 && strstr(err, "no messages"));
    for (int i = 0; i < 3; i++) {
        n = 1;
        CHECK(PassThruReadMsgs(9, msgs, &n, 0) == ERR_INVALID_CHANNEL_ID);
    }
    for (int i = 0; i < 2; i++) {
        n = 1; msgs[0].ProtocolID = J2534_ISO15765; msgs[0].DataSize = 5;
        CHECK(PassThruWriteMsgs(9, msgs, &n, 0) == ERR_INVALID_CHANNEL_ID);
    }
    HANDLE other = CreateThread(NULL, 0, empty_reads, NULL, 0, NULL);
    CHECK(other && WaitForSingleObject(other, 2000) == WAIT_OBJECT_0);
    if (other) CloseHandle(other);
    push_rx();
    n = 1;
    CHECK(PassThruReadMsgs(1, msgs, &n, 0) == 0 && n == 1);
    char *text = log_capture_end();
    CHECK(text && strstr(text, "read_empty rc=16 ") && strstr(text, "want=1 timeout=0 x50\n"));
    CHECK(text && strstr(text, "read_badch rc=2 ") && strstr(text, "ch=9 want=1 timeout=0 x3\n"));
    CHECK(text && strstr(text, "write_badch rc=2 ") && strstr(text, "ch=9 count=1 timeout=0 x2\n"));
    CHECK(text && strstr(text, "want=1 timeout=0 x5\n"));     /* the second thread's own run */
    CHECK(text && count_of(text, "collapsed [") == 4);
    CHECK(text && count_of(text, "error ") == 0);
    CHECK(text && count_of(text, "PassThruReadMsgs -> ") == 1); /* the read that returned data */
    /* The main thread's runs precede the successful read's entry line. */
    CHECK(text && strstr(text, "x2\n") && strstr(text, "x2\n") < strstr(text, "PassThruReadMsgs -> "));
    free(text);

    /* log_collapse=0 keeps the per-call entry and error lines. */
    s_log_collapse = false;
    log_capture_begin();
    for (int i = 0; i < 3; i++) { n = 1; PassThruReadMsgs(1, msgs, &n, 0); }
    text = log_capture_end();
    CHECK(text && count_of(text, "PassThruReadMsgs -> ") == 3);
    CHECK(text && count_of(text, "error 16: ") == 3);
    CHECK(text && count_of(text, "collapsed [") == 0);
    free(text);
    s_log_collapse = true;
}

static long filter(uint32_t kind, uint32_t *id)
{
    uint8_t req[26] = {0}, resp[4] = {0}; uint16_t rn = 0;
    wr32le(req, 1); wr32le(req + 4, kind);
    req[12] = req[14] = 4;
    memset(req + 18, 0xFF, 4); req[24] = 7; req[25] = 0xE8;
    long rc = dev_request(PT_CMD_START_FILTER, req, sizeof(req), resp, &rn, 4);
    *id = rd32le(resp);
    return rc;
}

static long start_periodic(uint32_t *id)
{
    uint8_t req[19] = {0}, resp[4] = {0}; uint16_t rn = 0;
    wr32le(req, 1); wr32le(req + 4, 100);
    req[12] = 5; req[16] = 7; req[17] = 0xE0; req[18] = 0x3E;
    long rc = dev_request(PT_CMD_START_PERIODIC, req, sizeof(req), resp, &rn, 4);
    *id = rd32le(resp);
    return rc;
}

/* Exercise the public API through the real encoder. The firmware consumes
 * two distinct prefixes: BE32 TX flags, then BE32 CAN id inside J2534 Data.
 * Moving the id into the first prefix, or removing that prefix, is wrong. */
static void periodic_wire_contract(void)
{
    static const uint32_t protocols[] = { J2534_CAN, J2534_ISO15765 };
    static const uint8_t messages[][12] = {
        {0, 0, 7, 0, 0xA1},
        {0, 0, 7, 1, 0xB3, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE},
        {0, 0, 0, 0, 0xA5}, /* a caller-supplied zero id is also preserved */
    };
    static const unsigned sizes[] = {5, 12, 5};
    static const uint8_t intervals[][4] = {
        {0x40, 0x42, 0x0F, 0}, /* 1000 ms -> 1000000 us */
        {0x80, 0x4F, 0x12, 0}, /* 1200 ms -> 1200000 us */
        {0x88, 0x13, 0, 0},    /* 5 ms -> 5000 us */
    };
    static const unsigned periods[] = {1000, 1200, 5};
    for (unsigned proto = 0; proto < 2; proto++) {
        reset_channel();
        dev_channels_clear();
        CHECK(dev_channel_add(2, protocols[proto]) != NULL);
        unsigned long ids[3];
        for (unsigned i = 0; i < 3; i++) {
            PASSTHRU_MSG msg = {0};
            msg.ProtocolID = protocols[proto]; msg.DataSize = sizes[i];
            memcpy(msg.Data, messages[i], sizes[i]);
            CHECK(PassThruStartPeriodicMsg(2, &msg, &ids[i], periods[i]) == 0);
            CHECK(periodic_wire_chan == 1 && periodic_wire_len == 13 + (int)sizes[i]);
            CHECK(periodic_wire[0] == 1 && periodic_wire[1] == i);
            CHECK(periodic_wire[2] == 0xC9 && periodic_wire[3] == 4 + sizes[i]);
            CHECK(periodic_wire[4] == 0);
            CHECK(memcmp(periodic_wire + 5, intervals[i], 4) == 0);
            CHECK(rd32le(periodic_wire + 9) == 0); /* flags, not identifier */
            CHECK(memcmp(periodic_wire + 13, messages[i], sizes[i]) == 0);
            CHECK(periodic_enables == (int)i + 1 && s_periodic_thread == NULL);
        }
        for (unsigned i = 0; i < 3; i++) CHECK(PassThruStopPeriodicMsg(2, ids[i]) == 0);
    }
    /* Keep unsupported forms on the existing host path. */
    CHECK(!fw_periodic_flag(0x8001, J2534_TX_ISO15765_ADDR_TYPE, 5));
    CHECK(!fw_periodic_flag(0x8101, 0x100, 5)); /* CAN_29BIT_ID */
    CHECK(!fw_periodic_flag(0x8001, 0, 13));
    CHECK(!fw_periodic_flag(0x9001, 0, 5));
}

/* K-line keep-alives on the ISO9141 engine use the firmware timer record:
 * the message's own TX flags in buffer[0..3] (the same word do_write sends),
 * flag 0xC8 (kline_periodic=idle) or 0xC9 (kline_periodic=fixed, the
 * minimal-profile default).  The normal default, host, is checked below. */
static void kline_periodic_contract(void)
{
    static const uint8_t keepalive[5] = {0x60, 0x05, 0x70, 0x02, 0x29};
    static const uint32_t protocols[] = { J2534_ISO9141, J2534_2_HONDA_DIAGH_PS };
    static const kline_per_mode_t modes[] = { KLINE_PER_IDLE, KLINE_PER_FIXED };
    static const uint8_t flags[] = { 0xC8, 0xC9 };
    for (unsigned m = 0; m < 2; m++)
        for (unsigned proto = 0; proto < 2; proto++) {
            reset_channel();
            dev_channels_clear();
            s_kline_periodic = modes[m];
            CHECK(dev_channel_add(1, protocols[proto]) != NULL);
            PASSTHRU_MSG msg = {0};
            msg.ProtocolID = protocols[proto]; msg.TxFlags = J2534_TX_WAIT_P3_MIN_ONLY;
            msg.DataSize = sizeof(keepalive);
            memcpy(msg.Data, keepalive, sizeof(keepalive));
            unsigned long id = 0;
            CHECK(PassThruStartPeriodicMsg(1, &msg, &id, 3000) == 0);
            CHECK(periodic_wire_chan == 0 && periodic_wire_len == 18);
            CHECK(periodic_wire[0] == 1 && periodic_wire[1] == 0);
            CHECK(periodic_wire[2] == flags[m] && periodic_wire[3] == 9 && periodic_wire[4] == 0);
            CHECK(rd32le(periodic_wire + 5) == 3000000u);
            CHECK(periodic_wire[9] == 0 && periodic_wire[10] == 0 &&
                  periodic_wire[11] == 0x02 && periodic_wire[12] == 0); /* BE32 0x200 */
            CHECK(memcmp(periodic_wire + 13, keepalive, sizeof(keepalive)) == 0);
            CHECK(periodic_enables == 1 && s_periodic_thread == NULL);
            CHECK(s_periodic[0].in_use && s_periodic[0].fw && s_fw_slot_used[0] == 1);
            CHECK(PassThruStopPeriodicMsg(1, id) == 0);
            CHECK(!device_slots[0][0] && !s_periodic[0].in_use && !s_fw_slot_used[0]);
        }
    s_kline_periodic = KLINE_PER_IDLE;
    CHECK(fw_periodic_flag(0x9104, 0, 12) == 0xC8);
    CHECK(!fw_periodic_flag(0x9104, 0, 13));             /* record holds 16 bytes */
    CHECK(!fw_periodic_flag(0x9104, 0x04, 5));           /* fast-init bit */
    CHECK(!fw_periodic_flag(0x9104, 0x08, 5));           /* five-baud bit */
    CHECK(!fw_periodic_flag(0x9104, 0x40000, 5));        /* skip-P3_MIN bit */
    CHECK(!fw_periodic_flag(0x9004, 0, 5));              /* ISO14230 stays on host */
    CHECK(!fw_periodic_flag(0x9204, 0, 5));              /* KW1281 stays on host */
    s_kline_periodic = KLINE_PER_HOST;
    CHECK(!fw_periodic_flag(0x9104, J2534_TX_WAIT_P3_MIN_ONLY, 5));
    CHECK(fw_periodic_flag(0x8001, 0, 5) == 0xC9);       /* CAN unaffected */
    s_kline_periodic = KLINE_PER_DEFAULT;
}

/* HDS asks HONDA_DIAGH_PS channels for J1962 pin 14 or 1.  The refusal stands,
 * and nothing is sent on pin 7 for that channel until pin 7 is selected. */
static void refused_pin_contract(void)
{
    reset_channel();
    dev_channels_clear();
    CHECK(dev_channel_add(1, J2534_2_HONDA_DIAGH_PS) != NULL);
    s_uart_pin[0] = 7; s_uart_pin_refused[0] = false;
    static const uint8_t probe[5] = {0x60, 0x05, 0x70, 0x02, 0x29};
    PASSTHRU_MSG msg = {0};
    msg.ProtocolID = J2534_2_HONDA_DIAGH_PS; msg.DataSize = sizeof(probe);
    memcpy(msg.Data, probe, sizeof(probe));
    SCONFIG pin1 = { J2534_2_CFG_J1962_PINS, 0x0100 };
    SCONFIG_LIST list = { 1, &pin1 };
#ifdef VCX_MINIMAL_PROFILE
    /* Minimal forwards the pin to the engine (vendor behaviour); the firmware
     * then drives no line, so the DLL has nothing to suppress. */
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == 0);
    CHECK(!s_uart_pin_refused[0] && s_uart_pin[0] == 1);
    dev_channels_clear();
    return;
#endif
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_NOT_SUPPORTED);
    CHECK(s_uart_pin_refused[0] && s_uart_pin[0] == 7);
    /* A firmware keep-alive running when the refusal lands is stopped with its
     * id and slot kept, and re-added with its own flag once pin 7 is selected. */
    s_uart_pin_refused[0] = false;
    s_kline_periodic = KLINE_PER_IDLE;
    unsigned long fw_id = 0;
    CHECK(PassThruStartPeriodicMsg(1, &msg, &fw_id, 3000) == 0 && s_periodic[0].fw);
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_NOT_SUPPORTED);
    CHECK(s_uart_pin_refused[0] && s_periodic[0].in_use && s_periodic[0].fw &&
          s_periodic[0].parked && s_fw_slot_used[0] == 1 && !device_slots[0][0] &&
          s_periodic_thread == NULL);
    SCONFIG lift = { J2534_2_CFG_J1962_PINS, 0x0700 };
    SCONFIG_LIST lift_list = { 1, &lift };
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &lift_list, NULL) == 0);
    CHECK(!s_uart_pin_refused[0] && s_periodic[0].fw && !s_periodic[0].parked &&
          device_slots[0][0] && periodic_wire[2] == 0xC8 && s_periodic_thread == NULL);
    /* Lost resume replies must fail SET_CONFIG and restore suppression. If
     * rollback also fails, the next refusal must retry the uncertain slot. */
    for (int phase = 0; phase < 2; phase++) {
        for (int rollback_fails = 0; rollback_fails < 2; rollback_fails++) {
            CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_NOT_SUPPORTED);
            CHECK(s_periodic[0].parked && !device_slots[0][0]);
            if (phase) enable_result = -1; else add_result = -1;
            stop_result = rollback_fails ? -1 : 0;
            CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &lift_list, NULL) == ERR_TIMEOUT);
            CHECK(s_uart_pin_refused[0] && s_periodic[0].in_use &&
                  s_periodic[0].id == fw_id && s_fw_slot_used[0] == 1);
            CHECK(s_periodic[0].parked == !rollback_fails &&
                  device_slots[0][0] == (bool)rollback_fails);
            stop_result = add_result = enable_result = 0;
            CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_NOT_SUPPORTED);
            CHECK(s_uart_pin_refused[0] && s_periodic[0].parked && !device_slots[0][0]);
            CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &lift_list, NULL) == 0);
            CHECK(!s_uart_pin_refused[0] && !s_periodic[0].parked && device_slots[0][0]);
        }
    }
    CHECK(PassThruStopPeriodicMsg(1, fw_id) == 0);
    CHECK(!device_slots[0][0] && !s_fw_slot_used[0]);
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_NOT_SUPPORTED);
    CHECK(periodic_stop_all() == STATUS_NOERROR && s_periodic_thread == NULL);
    s_kline_periodic = KLINE_PER_DEFAULT;
    periodic_wire_len = 0;
    unsigned long n = 1; port_writes = 0;
    CHECK(PassThruWriteMsgs(1, &msg, &n, 100) == 0 && n == 1);
    CHECK(port_writes == 0);
    /* A keep-alive started now must not reach a firmware timer on pin 7. */
    unsigned long id = 0;
    CHECK(PassThruStartPeriodicMsg(1, &msg, &id, 3000) == 0);
    CHECK(s_periodic[0].in_use && !s_periodic[0].fw && periodic_wire_len == 0);
    CHECK(PassThruStopPeriodicMsg(1, id) == 0);
    CHECK(periodic_stop_all() == STATUS_NOERROR && s_periodic_thread == NULL);
    /* A rejected list does not lift the refusal, even with pin 7 in it. */
    SCONFIG mixed[2] = { { J2534_2_CFG_J1962_PINS, 0x0700 }, { J2534_CFG_LOOPBACK, 2 } };
    SCONFIG_LIST bad = { 2, mixed };
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &bad, NULL) != 0);
    CHECK(s_uart_pin_refused[0]);
    SCONFIG pin7 = { J2534_2_CFG_J1962_PINS, 0x0700 };
    list.ConfigPtr = &pin7;
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == 0);
    CHECK(!s_uart_pin_refused[0]);
    n = 1; port_writes = 0;
    CHECK(PassThruWriteMsgs(1, &msg, &n, 100) == 0 && n == 1);
    CHECK(port_writes == 1);
    /* Reconnecting starts clean. */
    s_uart_pin_refused[0] = true;
    dev_channels_clear();
}

/* Frames in one serial read are back-dated by the bytes after them, and
 * internal stamps stay increasing across reads, long idle periods and wrap. */
static void rx_stamp_contract(void)
{
    uint64_t last = 999000;
    CHECK(rx_byte_stamp(1000000, 24, 0, &last) == 1000000 - 249);  /* 23 bytes * 10.85 us */
    CHECK(rx_byte_stamp(1000000, 24, 23, &last) == 1000000);
    CHECK(rx_byte_stamp(1000100, 24, 0, &last) == 1000001);       /* not before the previous read */
    last = 0xFFFFFFF0u;
    CHECK(rx_byte_stamp(0x100000005ull, 1, 0, &last) == 5);
    CHECK(last == 0x100000005ull);
    /* A warm reader may stay idle past the signed or full 32-bit clock range. */
    last = 1000000;
    CHECK(rx_byte_stamp(2401000000ull, 1, 0, &last) == 2401000000u);
    CHECK(last == 2401000000ull);
    last = 1000000;
    CHECK(rx_byte_stamp(0x100000000ull + 2401000000ull, 1, 0, &last) == 2401000000u);
    CHECK(last == 0x100000000ull + 2401000000ull);
}

static long write_one(unsigned long ch)
{
    PASSTHRU_MSG msg = {0}; msg.ProtocolID = J2534_ISO15765;
    msg.DataSize = 5; msg.Data[2] = 7; msg.Data[3] = 0xE0; msg.Data[4] = 0x22;
    unsigned long count = 1;
    return PassThruWriteMsgs(ch, &msg, &count, 0);
}

/* A physical loss latches the whole open session until Close. */
static void link_loss_contract(void)
{
    PASSTHRU_MSG msgs[1], mask = {0}, pattern = {0};
    unsigned long n, fid;
    char version[256];
    reset_channel();
    dev_disconnect();
    CHECK(dev_session_lost() && g_open);
    n = 1; CHECK(PassThruReadMsgs(1, msgs, &n, 0) == ERR_DEVICE_NOT_CONNECTED && n == 0);
    n = 1; CHECK(PassThruReadMsgs(2, msgs, &n, 50) == ERR_DEVICE_NOT_CONNECTED);
    CHECK(write_one(1) == ERR_DEVICE_NOT_CONNECTED);
    mask.ProtocolID = pattern.ProtocolID = J2534_ISO15765;
    mask.DataSize = pattern.DataSize = 4;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &fid) ==
          ERR_DEVICE_NOT_CONNECTED);
    CHECK(PassThruStopMsgFilter(1, 1) == ERR_DEVICE_NOT_CONNECTED);
    CHECK(PassThruIoctl(1, VCX_IOCTL_VW_IGNITION_SENSE, NULL, NULL) == ERR_DEVICE_NOT_CONNECTED);
    CHECK(PassThruReadVersion(1, version, version, version) == ERR_DEVICE_NOT_CONNECTED);
    CHECK(PassThruDisconnect(1) == ERR_DEVICE_NOT_CONNECTED);
    CHECK(PassThruOpen(NULL, &fid) == ERR_DEVICE_NOT_CONNECTED);
    log_capture_begin();
    for (int i = 0; i < 3; i++) { n = 1; PassThruReadMsgs(1, msgs, &n, 0); }
    char *text = log_capture_end();
    CHECK(text && strstr(text, "read_lost rc=8 ch=1 want=1 timeout=0 x3\n"));
    free(text);
    CHECK(PassThruClose(1) == ERR_DEVICE_NOT_CONNECTED && !g_open && !dev_session_lost());
    n = 1; CHECK(PassThruReadMsgs(1, msgs, &n, 0) == ERR_INVALID_CHANNEL_ID);
    reset_channel();
    CHECK(PassThruClose(1) == 0 && !dev_session_lost());
    /* A failed serial write alone is still a timeout, even when repeated. */
    reset_channel(); tx_fail = 1;
    for (int i = 0; i < 16; i++) CHECK(write_one(1) == ERR_TIMEOUT);
    CHECK(!dev_session_lost());
    tx_fail = 0;
    CHECK(write_one(1) == 0);
    dev_channels_clear();
}

static DWORD WINAPI lose_link_after_drain(LPVOID unused)
{
    (void)unused;
    for (int i = 0; i < 200 && s_channels[0].count; i++) Sleep(10);
    declare_link_dead();
    SetEvent(s_channels[0].rx_event);
    return 0;
}

/* Only a dead link latches the loss: a firmware OPEN refusal (0xFE) on a live
 * link fails that Connect alone.  When the link drops during a read, frames
 * already taken off the queue are delivered and the next call fails. */
static void partial_loss_contract(void)
{
    reset_channel();
    dev_channel_remove(1);
    unsigned long ch = 0;
    open_result = 0xFE;
    CHECK(PassThruConnect(1, J2534_ISO15765, 0, 500000, &ch) == ERR_DEVICE_NOT_CONNECTED);
    open_result = 0;
    CHECK(!dev_session_lost() && g_open);
    CHECK(PassThruConnect(1, J2534_ISO15765, 0, 500000, &ch) == 0 && ch == 1);
    CHECK(write_one(1) == 0);

    PASSTHRU_MSG msgs[3]; unsigned long n = 3;
    PassThruReadMsgs(1, msgs, &n, 0);   /* drop the write's own echo */
    CHECK(s_channels[0].count == 0);
    uint8_t frame[15] = {0x80,0,0,0, 0,0,0,0, 0,5, 0,0,7,0xE8,0x62};
    route_rx(0, frame, sizeof(frame), 0);
    route_rx(0, frame, sizeof(frame), 0);
    CHECK(s_channels[0].count == 2);
    HANDLE loser = CreateThread(NULL, 0, lose_link_after_drain, NULL, 0, NULL);
    CHECK(loser != NULL);
    n = 3;
    CHECK(PassThruReadMsgs(1, msgs, &n, 2000) == 0 && n == 2);
    if (loser) { WaitForSingleObject(loser, INFINITE); CloseHandle(loser); }
    n = 1; CHECK(PassThruReadMsgs(1, msgs, &n, 0) == ERR_DEVICE_NOT_CONNECTED && n == 0);
    CHECK(PassThruClose(1) == ERR_DEVICE_NOT_CONNECTED && !g_open && !dev_session_lost());
    dev_channels_clear();
}

static DWORD WINAPI init_without_reply(LPVOID arg)
{
    if (*(bool *)arg) {
        uint8_t address = 0x33, keys[2];
        SBYTE_ARRAY in = {1, &address}, out = {2, keys};
        return PassThruIoctl(1, J2534_IOCTL_FIVE_BAUD_INIT, &in, &out);
    }
    PASSTHRU_MSG reply = {0};
    return PassThruIoctl(1, J2534_IOCTL_FAST_INIT, NULL, &reply);
}

/* The watcher cannot acquire s_link until the IOCTL returns. */
static void init_link_loss_contract(bool five_baud)
{
    reset_channel();
    dev_channel_remove(1);
    CHECK(dev_channel_add(1, J2534_ISO9141) != NULL);
    s_fast_init_timeout_ms = 4000;
    init_sent = CreateEvent(NULL, FALSE, FALSE, NULL);
    CHECK(init_sent != NULL);
    HANDLE worker = CreateThread(NULL, 0, init_without_reply, &five_baud, 0, NULL);
    CHECK(worker != NULL);
    if (worker) {
        CHECK(WaitForSingleObject(init_sent, 2000) == WAIT_OBJECT_0);
        EnterCriticalSection(&s_io);  /* let the init write finish first */
        declare_link_dead();
        LeaveCriticalSection(&s_io);
        CHECK(WaitForSingleObject(worker, 1000) == WAIT_OBJECT_0);
        WaitForSingleObject(worker, INFINITE);
        DWORD result;
        CHECK(GetExitCodeThread(worker, &result) && result == ERR_DEVICE_NOT_CONNECTED);
        CloseHandle(worker);
    }
    CloseHandle(init_sent); init_sent = NULL;
    s_fast_init_timeout_ms = 0;
    dev_disconnect();
}

/* Device-level and refused requests say what actually decided them. */
static void api_answers_contract(void)
{
    char err[256];
    uint32_t id;
    /* VW's ignition-sense IOCTL on the device handle: not supported, whether or
     * not channel 1 (the same number) is open. */
    reset_channel();
    CHECK(PassThruIoctl(1, VCX_IOCTL_VW_IGNITION_SENSE, NULL, NULL) == ERR_NOT_SUPPORTED);
    dev_channels_clear();
    CHECK(PassThruIoctl(1, VCX_IOCTL_VW_IGNITION_SENSE, NULL, NULL) == ERR_NOT_SUPPORTED);
    CHECK(PassThruGetLastError(err) == 0 && strstr(err, "ignition sense"));
    /* Return codes are J2534 errors regardless of where the failure occurred. */
    reset_channel();
    SCONFIG cfg[2] = {{J2534_CFG_LOOPBACK, 1}, {J2534_CFG_LOOPBACK, 7}};
    SCONFIG_LIST list = {2, cfg};
    CHECK(PassThruIoctl(1, J2534_IOCTL_SET_CONFIG, &list, NULL) == ERR_INVALID_IOCTL_VALUE);
    CHECK(PassThruGetLastError(err) == 0 && strstr(err, "J2534 error"));
    /* Keep the firmware status separate from the translated error. */
    CHECK(start_periodic(&id) == 0);
    stop_result = 0x96;
    CHECK(PassThruStopPeriodicMsg(1, id) == ERR_FAILED);
    CHECK(PassThruGetLastError(err) == 0 && strstr(err, "J2534 error 7"));
    stop_result = 0;
    CHECK(PassThruStopPeriodicMsg(1, id) == 0);
    /* A SET_CONFIG for a channel that does not exist is logged before it is
     * refused, so what the application meant to configure is on record. */
    log_capture_begin();
    CHECK(PassThruIoctl(0xFFFFFFFFu, J2534_IOCTL_SET_CONFIG, &list, NULL) ==
          ERR_INVALID_CHANNEL_ID);
    SCONFIG_LIST bad = {3, (SCONFIG *)(uintptr_t)0x10};   /* unreadable */
    CHECK(PassThruIoctl(0xFFFFFFFFu, J2534_IOCTL_SET_CONFIG, &bad, NULL) ==
          ERR_INVALID_CHANNEL_ID);
    char *text = log_capture_end();
    CHECK(text && strstr(text, "SET_CONFIG for ch=4294967295 (0xFFFFFFFF): 2 entries"));
    CHECK(text && strstr(text, "param=0x03 value=1\n") && strstr(text, "param=0x03 value=7\n"));
    CHECK(text && strstr(text, "): 3 entries at ") && strstr(text, "10, unreadable\n"));
    free(text);
    dev_channels_clear();
}

/* Host-run KW1281: the firmware flag word on a complement write carries
 * skip-P3_MIN only on a marked channel and only with kw1281_skip_p3=1. */
static uint32_t kline_write_flags(uint8_t byte)
{
    PASSTHRU_MSG msg = {0}; msg.ProtocolID = J2534_ISO9141;
    msg.DataSize = 1; msg.Data[0] = byte;
    unsigned long count = 1;
    last_port_frame_len = 0;
    CHECK(PassThruWriteMsgs(1, &msg, &count, 0) == 0);
    /* delimiter, 80 01 <op> <ch>, then the body: flag word BE32, len BE16, data */
    CHECK(last_port_frame_len >= 12 && last_port_frame[2] == 0x01);
    return (uint32_t)last_port_frame[5] << 24 | (uint32_t)last_port_frame[6] << 16 |
           (uint32_t)last_port_frame[7] << 8 | last_port_frame[8];
}

static void kw1281_contract(void)
{
    dev_channels_clear();
    if (s_com == INVALID_HANDLE_VALUE) s_com = CreateEvent(NULL, FALSE, FALSE, NULL);
    dev_session_clear_loss();
    s_session_active = true; g_open = 1;
    CHECK(dev_channel_add(1, J2534_ISO9141) != NULL);
    s_uart_pin[0] = 7; s_uart_pin_refused[0] = false;
    s_kw1281_skip_p3 = true;
    CHECK(kline_write_flags(0x75) == 0);                 /* not KW1281 yet */
    dev_kline_keybytes(1, 0x08, 0x94, 0);
    CHECK(!s_kw1281[0] && kline_write_flags(0x75) == 0); /* ISO 9141-2 key bytes */
    log_capture_begin();
    dev_kline_keybytes(1, 0x01, 0x8A, 0);
    CHECK(s_kw1281[0]);
    CHECK(kline_write_flags(0x75) == VCX_FW_TX_SKIP_P3_MIN);
    uint8_t ecu[11] = {0x80,0,0,0, 0,0,0,0, 0,1, 0x0F};  /* one ECU byte */
    route_rx(0, ecu, sizeof(ecu), dev_host_us());
    CHECK(s_kline_have_rx[0]);
    CHECK(kline_write_flags(0xF0) == VCX_FW_TX_SKIP_P3_MIN);
    s_kw1281_skip_p3 = false;
    CHECK(kline_write_flags(0xF0) == 0);                 /* logged, flag word untouched */
    char *text = log_capture_end();
    CHECK(text && strstr(text, "key word 1281"));
    CHECK(text && strstr(text, "kw1281 tx ch=0 len=1: no ECU frame since the init (skip P3_MIN=1)"));
    CHECK(text && strstr(text, " us after the last ECU frame reached the host (skip P3_MIN=1)"));
    CHECK(text && strstr(text, " us after the last ECU frame reached the host (skip P3_MIN=0)"));
    free(text);
    s_kw1281_skip_p3 = true;
    CHECK(PassThruIoctl(1, J2534_IOCTL_FAST_INIT, NULL, NULL) == 0);
    CHECK(!s_kw1281[0] && !s_kline_have_rx[0]);
    CHECK(kline_write_flags(0x75) == 0);
    /* A new five-baud init clears the mark until its key bytes are known. */
    dev_kline_keybytes(1, 0x01, 0x8A, 0);
    uint32_t worst = 0;
    CHECK(dev_five_baud_begin(1, &worst) == 0 && !s_kw1281[0]);
    CHECK(kline_write_flags(0x75) == 0);
    /* First ECU byte can reach the reader before the init call marks KW1281. */
    route_rx(0, ecu, sizeof(ecu), 1001);
    dev_kline_keybytes(1, 0x01, 0x8A, 1000);
    CHECK(s_kw1281[0] && s_kline_have_rx[0] && s_kline_last_rx_us[0] == 1001);
    s_kw1281_skip_p3 = false;
    dev_channels_clear();
}

static void inject_can(uint32_t status, uint8_t id, uint8_t payload)
{
    uint8_t rx[15] = {0x80,1,0,0, 0,0,(uint8_t)(status >> 8),(uint8_t)status,
                      0,5, 0,0,1,id,payload};
    route_rx(0, rx, sizeof(rx), 0);
}

static void raw_can_filter_contract(void)
{
    reset_channel();
    dev_channel_remove(1);
    CHECK(dev_channel_add(1, J2534_CAN) != NULL);
    s_connect_flags[0] = J2534_CONNECT_CAN_ID_BOTH;
    PASSTHRU_MSG mask = {0}, pattern = {0}, msg[6];
    mask.ProtocolID = pattern.ProtocolID = J2534_CAN;
    mask.DataSize = pattern.DataSize = 4;
    unsigned long std, ext, dup, block, n;
    inject_can(0, 0x23, 0x62);
    CHECK(s_channels[0].count == 0);
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &std) == 0);
    /* CAN_29BIT_ID on either the mask or the pattern makes the rule extended. */
    pattern.TxFlags = J2534_TX_CAN_29BIT_ID;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &dup) == 0);
    mask.TxFlags = J2534_TX_CAN_29BIT_ID;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &ext) == 0);
    CHECK(std != ext && dup != ext && dup != std);
    inject_can(0, 0x23, 0x62);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x62);
    n = 2; CHECK(PassThruReadMsgs(1, msg, &n, 0) == 0 && n == 2);
    CHECK(msg[0].RxStatus == 0 && msg[1].RxStatus == J2534_RX_CAN_29BIT_ID);
    CHECK(PassThruStopMsgFilter(1, std) == 0);
    CHECK(PassThruStopMsgFilter(1, ext) == 0);
    inject_can(0, 0x23, 0x62);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x62);
    n = 1; CHECK(PassThruReadMsgs(1, msg, &n, 0) == 0 && msg[0].RxStatus == J2534_RX_CAN_29BIT_ID);
    CHECK(PassThruStopMsgFilter(1, dup) == 0);
    CHECK(PassThruStopMsgFilter(1, dup) == ERR_INVALID_FILTER_ID);
    /* Match both ID and payload, including an extended numeric ID below 0x800. */
    mask.DataSize = pattern.DataSize = 5;
    memset(mask.Data, 0xFF, 5);
    pattern.Data[2] = 1; pattern.Data[3] = 0x23; pattern.Data[4] = 0x62;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &ext) == 0);
    mask.TxFlags = pattern.TxFlags = 0;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &std) == 0);
    CHECK(PassThruStartMsgFilter(1, J2534_BLOCK_FILTER, &mask, &pattern, NULL, &block) == 0);
    inject_can(0, 0x23, 0x62);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x24, 0x62);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x63);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x62);
    n = 1; CHECK(PassThruReadMsgs(1, msg, &n, 0) == 0 && msg[0].RxStatus == J2534_RX_CAN_29BIT_ID);
    CHECK(PassThruStopMsgFilter(1, block) == 0);
    CHECK(PassThruStopMsgFilter(1, ext) == 0);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x62);
    inject_can(0, 0x23, 0x62);
    n = 1; CHECK(PassThruReadMsgs(1, msg, &n, 0) == 0 && msg[0].RxStatus == 0);
    CHECK(PassThruIoctl(1, J2534_IOCTL_CLEAR_MSG_FILTERS, NULL, NULL) == 0);
    CHECK(PassThruStopMsgFilter(1, std) == ERR_INVALID_FILTER_ID);
    inject_can(0, 0x23, 0x62);
    inject_can(J2534_RX_TX_MSG_TYPE, 0x23, 0x62);
    n = 1; CHECK(PassThruReadMsgs(1, msg, &n, 0) == 0 && msg[0].RxStatus == J2534_RX_TX_MSG_TYPE);
    CHECK(s_channels[0].count == 0);
    /* A standard-only channel still rejects extended frames, even if a
     * caller installed a width-mismatched receive rule. */
    s_connect_flags[0] = 0;
    mask.TxFlags = pattern.TxFlags = J2534_TX_CAN_29BIT_ID;
    CHECK(PassThruStartMsgFilter(1, J2534_PASS_FILTER, &mask, &pattern, NULL, &ext) == 0);
    inject_can(J2534_RX_CAN_29BIT_ID, 0x23, 0x62);
    CHECK(s_channels[0].count == 0);
}

int main(void)
{
    /* dev_init opens the configured log immediately, before the first capture. */
    if (_putenv("VCX_NANO_LOG=") != 0) return 1;
    dev_init(GetModuleHandle(NULL));
    rx_stamp_contract();
    periodic_wire_contract();
    kline_periodic_contract();
    refused_pin_contract();
    log_collapse_contract();
    raw_can_filter_contract();
    uint32_t id;
    for (uint32_t kind = J2534_PASS_FILTER; kind <= J2534_BLOCK_FILTER; kind++) {
        reset_channel();
        for (uint32_t i = 1; i <= 300; i++) {
            CHECK(filter(kind, &id) == 0); CHECK(id == i);
            CHECK(PassThruStopMsgFilter(1, id) == 0);
        }
    }

    /* Closing without explicit channel disconnect must not leak filters. */
    for (int keep = 0; keep <= 1; keep++) {
        reset_channel(); warm = keep;
        CHECK(filter(J2534_PASS_FILTER, &id) == 0);
        CHECK(filter(J2534_BLOCK_FILTER, &id) == 0);
        CHECK(PassThruClose(1) == 0);
        CHECK(s_filt_n[0] == 0 && !s_block[0][0].in_use);
        if (s_com == INVALID_HANDLE_VALUE) s_com = CreateEvent(NULL, FALSE, FALSE, NULL);
        uint8_t req[16] = {0}, resp[4]; uint16_t rn;
        wr32le(req, J2534_ISO15765); wr32le(req + 8, 500000);
        CHECK(dev_request(PT_CMD_CONNECT, req, sizeof(req), resp, &rn, 4) == 0);
        CHECK(dev_channel_add(1, J2534_ISO15765) != NULL);
        CHECK(filter(J2534_PASS_FILTER, &id) == 0);
        uint8_t rx[15] = {0x80,0,0,0, 0,0,0,0, 0,5, 0,0,7,0xE8,0x62};
        route_rx(0, rx, sizeof(rx), 0);
        CHECK(s_channels[0].count == 1);
    }

    /* A failed stop must be visible and retryable through Stop, CLEAR and Close. */
    reset_channel(); CHECK(start_periodic(&id) == 0);
    stop_result = -1;
    CHECK(PassThruStopPeriodicMsg(1, id) == ERR_TIMEOUT);
    CHECK(device_slots[0][0] && s_periodic[0].in_use && s_fw_slot_used[0] == 1);
    CHECK(PassThruIoctl(1, J2534_IOCTL_CLEAR_PERIODIC_MSGS, NULL, NULL) == ERR_TIMEOUT);
    CHECK(PassThruDisconnect(1) == ERR_TIMEOUT); CHECK(dev_channel_find(1) != NULL);
    CHECK(PassThruClose(1) == ERR_TIMEOUT); CHECK(g_open && s_session_active);
    CHECK(s_periodic[0].in_use);
    stop_result = 1;
    CHECK(PassThruStopPeriodicMsg(1, id) == ERR_FAILED);
    stop_result = 0;
    CHECK(PassThruStopPeriodicMsg(1, id) == 0);
    CHECK(!device_slots[0][0] && !s_periodic[0].in_use && !s_fw_slot_used[0]);
    CHECK(PassThruClose(1) == 0); CHECK(!g_open && !s_session_active);

    /* Lost ADD/ENABLE replies trigger device rollback; failed rollback stays
     * tracked even though Start returned an error and supplied no usable ID. */
    for (int phase = 0; phase < 2; phase++) {
        reset_channel();
        if (phase) enable_result = -1; else add_result = -1;
        CHECK(start_periodic(&id) == -1);
        CHECK(!device_slots[0][0] && !s_periodic[0].in_use && !s_fw_slot_used[0]);
        stop_result = -1;
        CHECK(start_periodic(&id) == -1);
        CHECK(device_slots[0][0] && s_periodic[0].in_use && s_fw_slot_used[0] == 1);
        stop_result = add_result = enable_result = 0;
        uint32_t second;
        CHECK(start_periodic(&second) == 0); CHECK(device_slots[0][1]);
        CHECK(PassThruIoctl(1, J2534_IOCTL_CLEAR_PERIODIC_MSGS, NULL, NULL) == 0);
        CHECK(!device_slots[0][0] && !device_slots[0][1] && !s_fw_slot_used[0]);
    }

    /* Voltage cleanup covers both close policies and ambiguous ON results. */
    for (int keep = 0; keep <= 1; keep++) {
        reset_channel(); warm = keep;
        CHECK(PassThruSetProgrammingVoltage(1, 13, 18000) == 0);
        CHECK(rail_on && s_prog_maybe_on);
        off_result = -1;
        CHECK(PassThruClose(1) == ERR_TIMEOUT);
        CHECK(rail_on && s_prog_maybe_on && g_open && s_session_active);
        off_result = 0;
        CHECK(PassThruClose(1) == 0);
        CHECK(off_count >= 2 && !rail_on && !s_prog_maybe_on);
    }
    reset_channel(); on_result = -1;
    CHECK(PassThruSetProgrammingVoltage(1, 13, 18000) == ERR_TIMEOUT);
    CHECK(rail_on && s_prog_maybe_on);
    CHECK(PassThruClose(1) == 0); CHECK(!rail_on && off_count == 1);

    /* A lost physical link retains uncertain device state, but must not
     * strand g_open and prevent a subsequent rediscovery/reconnect. */
    reset_channel(); CHECK(start_periodic(&id) == 0);
    CHECK(PassThruSetProgrammingVoltage(1, 13, 18000) == 0);
    stop_result = off_result = -1;
    dev_disconnect();
    CHECK(s_com == INVALID_HANDLE_VALUE && s_prog_maybe_on && s_periodic[0].in_use);
    CHECK(PassThruClose(1) == ERR_DEVICE_NOT_CONNECTED); CHECK(!g_open);
    s_com = CreateEvent(NULL, FALSE, FALSE, NULL); /* rediscovered link */
    off_result = 0;
    CHECK(release_prog_voltage() == 0); CHECK(!rail_on);
    uint8_t reconnect[16] = {0}, connected[4]; uint16_t connected_len;
    wr32le(reconnect, J2534_ISO15765); wr32le(reconnect + 8, 500000);
    CHECK(dev_request(PT_CMD_CONNECT, reconnect, sizeof(reconnect), connected, &connected_len, 4) == -1);
    CHECK(!s_channels[0].in_use && s_periodic[0].in_use);
    stop_result = 0;
    CHECK(dev_request(PT_CMD_CONNECT, reconnect, sizeof(reconnect), connected, &connected_len, 4) == 0);
    CHECK(!device_slots[0][0] && !s_periodic[0].in_use);
    link_loss_contract();
    partial_loss_contract();
    init_link_loss_contract(false);
    init_link_loss_contract(true);
    api_answers_contract();
    kw1281_contract();

    /* Real thread contention: loopback -> TxDone -> ECU response. A write
     * failure must release the lock and must not synthesize confirmations. */
    for (int fail = 0; fail <= 1; fail++) {
        reset_channel(); cfg_set(0, J2534_CFG_LOOPBACK, 1);
        inject_rx = true; tx_fail = fail;
        rx_attempted = CreateEvent(NULL, FALSE, FALSE, NULL);
        PASSTHRU_MSG msg = {0}; msg.ProtocolID = J2534_ISO15765;
        msg.DataSize = 5; msg.Data[2] = 7; msg.Data[3] = 0xE0; msg.Data[4] = 0x22;
        unsigned long count = 1;
        CHECK(PassThruWriteMsgs(1, &msg, &count, 0) == (fail ? ERR_TIMEOUT : 0));
        CHECK(WaitForSingleObject(rx_thread, 1000) == WAIT_OBJECT_0);
        uint32_t expected[] = {1,9,0};
        for (int i = fail ? 2 : 0; i < 3; i++) {
            rx_msg_t *m = dev_channel_pop(dev_channel_find(1));
            CHECK(m && m->rx_status == expected[i]); free(m);
        }
        CHECK(s_channels[0].count == 0);
        CloseHandle(rx_thread); CloseHandle(rx_attempted);
    }
    inject_rx = false;
    CHECK(PassThruClose(1) == 0);
    dev_shutdown();
    printf("lifecycle regressions: %s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
