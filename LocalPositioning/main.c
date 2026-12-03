#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "mcp2515.h"
#include "adc_capture.h"
#include "tone_detect.h"
#include "filters.h"

// Shield firmware of the Pico 2 W. FreeRTOS SMP, three tasks on the two RP2350 cores:
//   core 0  NetTask   (prio 2)  Wi-Fi and lwIP in poll mode: camera pose and clicked waypoint
//           CanTask   (prio 3)  every 100 ms: sends the newest pose, the waypoint and the tone commands
//   core 1  AudioTask (prio 3)  microphone: FIR or IIR filter and Goertzel on each 100 ms block,
//                               queues each new tone command. USB keys: c calibrate, m change filter
// A CAN send without ACK blocks up to 1 s. In its own task, it does not stop the Wi-Fi or the audio.
// RetoMicPDS/pds_pico stays the diagnostic firmware for the microphone (FFT viewer, threshold calibration).

static const char *WIFI_SSID = "embedded";
static const char *WIFI_PASSWORD = "12345678";
static const uint16_t TELEMETRY_PORT = 5000;

// Our team's ArUco marker. The camera PC sends every team's markers.
#define MARKER_ID 3

// CAN-ID database (int16 and uint16 values are big-endian)
//   0x100 LPdata,   DLC 7: D0-D1 x in mm, D2-D3 y in mm, D4-D5 angle in degrees, D6 sequence number
//   0x101 Waypoint, DLC 8: waypoint x, y in mm, white corner x, y in mm, camera frame (from tools/waypoint_click.py)
//   0x102 Tone,     DLC 4: D0 crop field (1 = A, 2 = B), D1-D2 tone amplitude in ADC counts, D3 sequence number
// The CAN CRC and ACK detect damaged frames. The sequence number lets the Zumo detect lost frames and repeats.
#define CAN_ID_LPDATA     0x100
#define CAN_DLC_LPDATA    7
#define CAN_ID_WAYPOINT   0x101
#define CAN_DLC_WAYPOINT  8
#define CAN_ID_TONE       0x102
#define CAN_DLC_TONE      4
#define CAN_PERIOD_MS     100
#define WAYPOINT_SENDS    5    // send each new waypoint this many times, in case one frame is lost
#define TONE_SENDS        5    // the same for each tone command; the repeats keep the same sequence number
#define AUDIO_STATS_BLOCKS 50  // print the audio timing every 50 blocks (5 s)
#define AUDIO_SETTLE_BLOCKS 10 // skip the first second, then calibrate the threshold

typedef struct { float x, y, angle; } pose_t;
typedef struct { float x, y, cx, cy; } wp_t;          // waypoint and white corner (m)
typedef struct { uint8_t field; uint16_t ampl; } tone_t;

static QueueHandle_t pose_q, wp_q;   // length 1, the writer overwrites: only the newest value matters
static QueueHandle_t tone_q;         // length 4: every tone command is an event, none may be lost

// ---------------------------------------------------------------- core 0: Wi-Fi

// Reads the number after "key": inside str. Returns false if the key is missing.
static bool read_number(const char *str, const char *key, float *out) {
    const char *p = strstr(str, key);
    if (p == NULL) return false;
    *out = strtof(p + strlen(key), NULL);
    return true;
}

// Finds our marker in one JSON line such as:
// {..."markers":[{"id":1,"x":-0.333,"y":-0.74,"angle":-78.0}],...}
static bool parse_marker(const char *json, pose_t *p) {
    char needle[16];
    snprintf(needle, sizeof needle, "{\"id\":%d,", MARKER_ID);   // the brace and comma stop "id":1 matching "id":12
    const char *m = strstr(json, needle);
    if (m == NULL) return false;   // our marker is not in view
    return read_number(m, "\"x\":", &p->x) &&
           read_number(m, "\"y\":", &p->y) &&
           read_number(m, "\"angle\":", &p->angle);
}

// Finds our waypoint in a line such as:
// {"waypoint":{"id":3,"x":0.12,"y":-0.30,"cx":-0.70,"cy":-0.65}}
static bool parse_waypoint(const char *json, wp_t *w) {
    char needle[32];
    snprintf(needle, sizeof needle, "\"waypoint\":{\"id\":%d,", MARKER_ID);
    const char *m = strstr(json, needle);
    if (m == NULL) return false;
    return read_number(m, "\"x\":", &w->x) &&
           read_number(m, "\"y\":", &w->y) &&
           read_number(m, "\"cx\":", &w->cx) &&
           read_number(m, "\"cy\":", &w->cy);
}

// Poll mode: lwIP calls this from cyw43_arch_poll() inside NetTask, so the normal queue calls are safe.
static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;
    if (p == NULL) return;

    // The payload is not null-terminated, so copy it into a string first.
    char json[512];
    u16_t n = pbuf_copy_partial(p, json, sizeof json - 1, 0);
    json[n] = '\0';
    pbuf_free(p);

    pose_t pose;
    wp_t wp;
    if (parse_marker(json, &pose)) xQueueOverwrite(pose_q, &pose);
    else if (parse_waypoint(json, &wp)) xQueueOverwrite(wp_q, &wp);
}

static void NetTask(void *arg) {
    (void)arg;
    if (cyw43_arch_init()) {   // here, so the Wi-Fi interrupt runs on core 0 with this task
        printf("Wi-Fi init failed\n");
        vTaskDelete(NULL);
    }
    cyw43_arch_enable_sta_mode();
    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                              CYW43_AUTH_WPA2_AES_PSK, 30000) != 0) {
        printf("Wi-Fi connect failed, retrying...\n");
    }
    printf("Connected\n");

    // Without this, the radio delays broadcast packets by several seconds.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);

    while (true) {
        cyw43_arch_poll();
        cyw43_arch_wait_for_work_until(make_timeout_time_ms(1));
    }
}

// ---------------------------------------------------------------- core 0: CAN

static void put_int16(uint8_t *dst, int16_t v) {
    dst[0] = (uint8_t)((uint16_t)v >> 8);
    dst[1] = (uint8_t)((uint16_t)v & 0xFF);
}

// If the Pico boots while the Zumo switch is OFF (transceivers without 5 V), the MCP2515
// stays stuck: NO ACK with TEC=0 forever, even after the switch goes ON. A reset clears it.
#define NO_ACK_RESET  3   // consecutive NO ACK frames (about 1 s each) before the reset

static void send_frame(const can_frame_t *frame) {
    static int no_ack = 0;
    mcp2515_send_message(frame);
    // The class driver returns true even on timeout, so read TXB0CTRL instead:
    // TXREQ (bit 3) still set means no node ACKed the frame.
    uint8_t txctrl = mcp2515_read_register(MCP2515_TXB0CTRL);
    bool ok = (txctrl & 0x08) == 0;
    printf("TX ID=0x%03X DLC=%d Data=", (unsigned)frame->id, frame->dlc);
    for (int i = 0; i < frame->dlc; i++) printf("%02X ", frame->data[i]);
    if (ok) {
        printf("OK\n");
        no_ack = 0;
    } else {
        printf("NO ACK | TXB0CTRL=0x%02X TEC=%u REC=%u EFLG=0x%02X\n", txctrl,
               mcp2515_read_register(0x1C), mcp2515_read_register(0x1D),
               mcp2515_read_register(0x2D));
        mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x00);   // drop the stale frame so the next one carries fresh data
        if (++no_ack >= NO_ACK_RESET) {
            no_ack = 0;
            mcp2515_reset();
            bool up = mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
            printf("%d frames without ACK: MCP2515 reset %s. Is the Zumo switch ON?\n",
                   NO_ACK_RESET, up ? "done" : "FAILED");
        }
    }
}

static void send_lpdata(const pose_t *p, uint8_t seq) {
    can_frame_t frame = { .id = CAN_ID_LPDATA, .dlc = CAN_DLC_LPDATA };
    put_int16(&frame.data[0], (int16_t)(p->x * 1000.0f));
    put_int16(&frame.data[2], (int16_t)(p->y * 1000.0f));
    put_int16(&frame.data[4], (int16_t)p->angle);
    frame.data[6] = seq;
    printf("LP x=%.3f y=%.3f angle=%.1f | ", p->x, p->y, p->angle);
    send_frame(&frame);
}

static void send_waypoint(const wp_t *w) {
    can_frame_t frame = { .id = CAN_ID_WAYPOINT, .dlc = CAN_DLC_WAYPOINT };
    const float v[4] = { w->x, w->y, w->cx, w->cy };
    for (int i = 0; i < 4; i++) put_int16(&frame.data[2 * i], (int16_t)(v[i] * 1000.0f));
    printf("WP x=%.3f y=%.3f corner=%.3f,%.3f | ", w->x, w->y, w->cx, w->cy);
    send_frame(&frame);
}

static void send_tone(const tone_t *t, uint8_t seq) {
    can_frame_t frame = { .id = CAN_ID_TONE, .dlc = CAN_DLC_TONE };
    frame.data[0] = t->field;
    put_int16(&frame.data[1], (int16_t)t->ampl);   // same bytes as a uint16
    frame.data[3] = seq;
    printf("TONE field %c ampl=%u | ", t->field == 1 ? 'A' : 'B', t->ampl);
    send_frame(&frame);
}

static void CanTask(void *arg) {
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    uint8_t pose_seq = 0, tone_seq = 0;
    wp_t wp;
    tone_t tone;
    int wp_left = 0, tone_left = 0;
    while (true) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CAN_PERIOD_MS));
        pose_t p;
        // Send only fresh poses, so the Zumo can tell when the marker is lost.
        if (xQueueReceive(pose_q, &p, 0) == pdTRUE) send_lpdata(&p, pose_seq++);
        if (xQueueReceive(wp_q, &wp, 0) == pdTRUE) wp_left = WAYPOINT_SENDS;
        if (wp_left > 0) {
            wp_left--;
            send_waypoint(&wp);
        }
        if (tone_left == 0 && xQueueReceive(tone_q, &tone, 0) == pdTRUE) {
            tone_left = TONE_SENDS;
            tone_seq++;
        }
        if (tone_left > 0) {
            tone_left--;
            send_tone(&tone, tone_seq);
        }
    }
}

// ---------------------------------------------------------------- core 1: audio

static float xblk[BLOCK_N], yblk[BLOCK_N];
static filter_bank_t filt;   // static: too large for the task stack

static void AudioTask(void *arg) {
    (void)arg;
    static tone_detector_t det;
    tone_detector_init(&det, (float)FS_HZ);
    filter_bank_init(&filt, (float)FS_HZ, (filter_mode_t)FILTER_DEFAULT);
    adc_capture_init();   // here, so the DMA interrupt runs on core 1 with this task
    adc_capture_start();

    command_t prev = CMD_NONE;
    uint32_t n = 0, us_sum = 0, us_max = 0;
    int settle = AUDIO_SETTLE_BLOCKS;
    while (true) {
        int key = getchar_timeout_us(0);
        if (key == 'm') {
            filter_bank_set_mode(&filt, (filter_mode_t)((filt.mode + 1) % FILTER_MODES));
            n = us_sum = us_max = 0;   // the times of the old filter do not count for the new one
        }
        if (key == 'c' || key == 'm') {   // a new filter changes the noise floor
            tone_detector_calibrate(&det, DET_CAL_BLOCKS);
            printf("Calibrating with filter %s: no tone for 1 s\n", FILTER_NAMES[filt.mode]);
        }
        const uint16_t *b = adc_capture_get_block();
        if (b == NULL) {   // a new block arrives every 100 ms
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        // Remove DC: the MAX4466 output sits at VCC/2.
        float mean = 0.0f;
        for (int i = 0; i < BLOCK_N; i++) mean += b[i];
        mean /= BLOCK_N;
        for (int i = 0; i < BLOCK_N; i++) xblk[i] = (float)b[i] - mean;

        bool calibrating = det.cal_left > 0;
        uint32_t t0 = time_us_32();
        filter_bank_process(&filt, xblk, yblk, BLOCK_N);
        command_t cmd = tone_detector_process(&det, yblk, xblk, BLOCK_N);
        uint32_t dt = time_us_32() - t0;
        us_sum += dt;
        if (dt > us_max) us_max = dt;

        if (settle > 0) {   // ADC and filter start-up: no command yet
            us_sum = us_max = 0;   // and no timing: these blocks are not counted in n
            if (--settle == 0) {
                tone_detector_calibrate(&det, DET_CAL_BLOCKS);
                printf("Calibrating the tone threshold: no tone for 1 s\n");
            }
            continue;
        }
        if (calibrating && det.cal_left == 0)
            printf("Threshold %.1f counts (noise max %.1f), filter %s\n",
                   det.min_ampl, det.cal_max, FILTER_NAMES[filt.mode]);

        if (cmd != prev && cmd != CMD_NONE) {
            tone_t t = { (uint8_t)(cmd + 1), (uint16_t)fminf(det.ampl[cmd], 65535.0f) };
            if (xQueueSend(tone_q, &t, 0) != pdTRUE) printf("Tone queue full, command dropped\n");
            printf("Tone %s: amplitude %.1f, other tone %.1f, SNR %.1f dB\n", TONE_NAMES[cmd],
                   det.ampl[cmd], det.ampl[1 - cmd], det.snr_db);
        }
        prev = cmd;

        if (++n == AUDIO_STATS_BLOCKS) {
            adc_stats_t s;
            adc_capture_get_stats(&s);
            printf("Audio timing (core 1): %lu blocks, filter+Goertzel avg %lu max %lu us of %u us, overruns %lu, fs %.1f Hz\n",
                   (unsigned long)n, (unsigned long)(us_sum / n), (unsigned long)us_max,
                   (unsigned)(BLOCK_N * 1000000ull / FS_HZ), (unsigned long)s.overruns, s.fs_measured_hz);
            adc_capture_reset_stats();
            n = us_sum = us_max = 0;
        }
    }
}

// ---------------------------------------------------------------- start

int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // time to open the serial monitor

    mcp2515_init();
    mcp2515_set_bitrate_500kbps_8mhz();
    mcp2515_set_mode(MCP2515_MODE_NORMAL);
    printf("MCP2515 ready (500 kbps)\n");

    pose_q = xQueueCreate(1, sizeof(pose_t));
    wp_q = xQueueCreate(1, sizeof(wp_t));
    tone_q = xQueueCreate(4, sizeof(tone_t));

    TaskHandle_t net_h, can_h, audio_h;
    xTaskCreate(NetTask, "Net", 2048, NULL, tskIDLE_PRIORITY + 2, &net_h);
    xTaskCreate(CanTask, "CAN", 1024, NULL, tskIDLE_PRIORITY + 3, &can_h);
    xTaskCreate(AudioTask, "Audio", 1024, NULL, tskIDLE_PRIORITY + 3, &audio_h);
    vTaskCoreAffinitySet(net_h, 1 << 0);
    vTaskCoreAffinitySet(can_h, 1 << 0);
    vTaskCoreAffinitySet(audio_h, 1 << 1);

    printf("Starting scheduler: Net and CAN on core 0, Audio on core 1\n");
    vTaskStartScheduler();
    while (true) {}
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    (void)name;
    while (true) {}
}

void vApplicationMallocFailedHook(void) {
    while (true) {}
}
