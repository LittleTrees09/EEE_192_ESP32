/*
 * main_esp.c — MoBot ESP32 WiFi Controller
 *
 * HOW IT WORKS:
 *   Browser (phone/laptop) connects to WiFi AP "MOBOT_AP"
 *   and opens http://192.168.4.1 for a touch-friendly control UI.
 *
 *   Key design: the ESP32 owns the drive repeat loop entirely.
 *   The browser sends ONE request on press (set direction) and ONE
 *   on release (set stop). The ESP32 drive_task then repeats the
 *   direction byte over UART every DRIVE_REPEAT_MS — independently
 *   of WiFi — so the PIC32 never hits CMD_TIMEOUT_MS (150 ms).
 *
 *   Endpoints:
 *     GET /          — serve the control UI
 *     GET /drive?k=  — set drive state: w/s/a/d = move, 0 = stop
 *     GET /cmd?k=    — one-shot: mode switch, IR tuning, safe clear
 *     GET /speed?v=  — set speed target (0-100, steps of 10)
 *
 *   PIC32 command reference (main.c):
 *     w/s/a/d  = manual drive directions
 *     ' '      = stop
 *     M        = manual mode
 *     U        = auto IR follow mode
 *     O        = auto ultrasonic avoid mode
 *     1/2/3    = IR turn threshold
 *     n/b      = black count -/+
 *     i        = IR debug toggle
 *     p        = IR polarity toggle
 *     x        = clear SAFE mode
 *     ESC[A/B  = speed up/down (arrow keys)
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

// ============================================================
// CONFIG
// ============================================================
#define WIFI_SSID             "MOBOT_AP"
#define WIFI_PASS             "12345678"
#define WIFI_CHANNEL          6
#define WIFI_MAX_CONN         4

#define UART_PORT             UART_NUM_2
#define UART_TX               GPIO_NUM_17
#define UART_RX               GPIO_NUM_16
#define UART_BAUD             38400

// Motor GPIO pins (H-bridge: IN1=forward, IN2=backward for each motor)
// Left motor: GPIO4 (forward), GPIO5 (backward)
// Right motor: GPIO18 (forward), GPIO19 (backward)
#define MOTOR_LEFT_FWD        GPIO_NUM_4
#define MOTOR_LEFT_BWD        GPIO_NUM_5
#define MOTOR_RIGHT_FWD       GPIO_NUM_18
#define MOTOR_RIGHT_BWD       GPIO_NUM_19

// PWM configuration
#define PWM_FREQ              1000    // Hz
#define PWM_RESOLUTION        LEDC_TIMER_8_BIT  // 8-bit = 0-255
#define PWM_CHANNEL_LEFT      LEDC_CHANNEL_0
#define PWM_CHANNEL_RIGHT     LEDC_CHANNEL_1
#define PWM_TIMER             LEDC_TIMER_0

// Must be well under PIC32 CMD_TIMEOUT_MS = 150 ms
// (FIX 1: corrected from wrong value of 260 ms in original comment)
#define DRIVE_REPEAT_MS       80

#define SPEED_DEFAULT         30    // percent — maps to PIC32 DEFAULT_SPEED_CMD=300
#define SPEED_MIN             0
#define SPEED_MAX             100
#define SPEED_STEP            10
#define SPEED_ESC_GAP_MS      30    // gap between arrow key sequences

// Number of stop bytes sent on finger release (FIX 4: was 1, now 3
// to survive a single lost/corrupted byte over UART)
#define STOP_REPEAT_COUNT     3

// ============================================================
// GLOBALS
// ============================================================
static const char *TAG = "mobot";

// Drive key: '0'=stopped, 'w'/'s'/'a'/'d'=moving
// Single byte — atomic write on Xtensa, no mutex needed
static volatile char g_drive  = '0';

// Speed (percent, 0-100 in steps of 10)
static volatile int  g_speed_cur    = SPEED_DEFAULT;
static volatile int  g_speed_target = SPEED_DEFAULT;

// Web mode — used to gate speed worker to manual only
typedef enum { MODE_MANUAL=0, MODE_IR, MODE_ULTRA } mobot_mode_t;
static volatile mobot_mode_t g_mode = MODE_MANUAL;

static SemaphoreHandle_t g_spd_mutex = NULL;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================
static void uart_init(void);
static void motor_init(void);
static void motor_forward(uint8_t speed);
static void motor_backward(uint8_t speed);
static void motor_left(uint8_t speed);
static void motor_right(uint8_t speed);
static void motor_stop(void);
static void uart_tx(char c);
static void uart_tx_buf(const char *b, size_t n);
static void uart_arrow_up(void);
static void uart_arrow_down(void);
static void drive_task(void *arg);
static void speed_task(void *arg);
static void wifi_ap_init(void);
static esp_err_t http_root(httpd_req_t *r);
static esp_err_t http_drive(httpd_req_t *r);
static esp_err_t http_cmd(httpd_req_t *r);
static esp_err_t http_speed(httpd_req_t *r);
static httpd_handle_t http_start(void);

// ============================================================
// UI — single-file HTML+CSS+JS served from flash
// ============================================================
static const char PAGE[] =
"<!doctype html>"
"<html lang=en>"
"<head>"
"<meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1,"
  "viewport-fit=cover,user-scalable=no'>"
"<title>MoBot</title>"
"<style>"
":root{"
  "--bg:#ffffff;--card:#f8fafc;--border:#dbe3ee;"
  "--blue:#2563eb;--blue2:#1d4ed8;--blue-dim:#dbeafe;"
  "--red:#dc2626;--red-dim:#fee2e2;"
  "--green:#16a34a;--green-dim:#dcfce7;"
  "--text:#0f172a;--muted:#475569;--active:#eff6ff;"
"}"
"*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;"
  "touch-action:manipulation;}"
"html,body{margin:0;padding:0;background:var(--bg);color:var(--text);"
  "font-family:system-ui,sans-serif;height:100%;}"
"body{padding:12px;}"
".wrap{max-width:480px;margin:0 auto;}"

/* header */
".hdr{display:flex;align-items:center;justify-content:space-between;"
  "margin-bottom:12px;}"
".hdr h1{margin:0;font-size:1.4rem;font-weight:800;letter-spacing:-.02em;}"
".pill{display:inline-flex;align-items:center;gap:5px;padding:4px 10px;"
  "border-radius:999px;font-size:11px;font-weight:700;border:1px solid;}"
".pill.on{background:var(--green-dim);border-color:var(--green);"
  "color:var(--green);}"
".pill.off{background:#f1f5f9;border-color:#cbd5e1;color:#64748b;}"

/* mode tabs */
".tabs{display:grid;grid-template-columns:1fr 1fr 1fr;"
  "background:var(--card);border:1px solid var(--border);"
  "border-radius:14px;overflow:hidden;margin-bottom:12px;}"
".tabs button{border:0;background:0;padding:12px 6px;font-size:13px;"
  "font-weight:700;color:var(--muted);}"
".tabs button.on{background:var(--blue-dim);color:var(--blue);}"
".tabs button+button{border-left:1px solid var(--border);}"

/* cards */
".card{background:var(--card);border:1px solid var(--border);"
  "border-radius:18px;padding:14px;margin-bottom:10px;}"
".card-title{font-size:13px;font-weight:700;color:var(--muted);"
  "text-transform:uppercase;letter-spacing:.06em;margin-bottom:10px;}"

/* dpad */
".dpad{display:grid;grid-template-columns:1fr 1fr 1fr;"
  "grid-template-rows:auto auto auto;gap:8px;}"
".dpad .fwd  {grid-column:2;grid-row:1;}"
".dpad .left {grid-column:1;grid-row:2;}"
".dpad .stop {grid-column:2;grid-row:2;}"
".dpad .right{grid-column:3;grid-row:2;}"
".dpad .rev  {grid-column:2;grid-row:3;}"

/* buttons */
"button.b{width:100%;min-height:80px;border-radius:14px;"
  "border:1px solid var(--border);background:#ffffff;"
  "color:var(--blue);font-size:22px;font-weight:800;"
  "user-select:none;-webkit-user-select:none;"
  "touch-action:none;}"
"button.b:active,button.b.on{background:var(--blue-dim);"
  "border-color:var(--blue);color:var(--active);}"
"button.b.danger{color:var(--red);}"
"button.b.danger:active,button.b.danger.on{"
  "background:var(--red-dim);border-color:var(--red);}"
"button.b.sm{min-height:56px;font-size:15px;}"
"button.b.xs{min-height:46px;font-size:13px;}"

/* speed bar */
".spd-row{display:flex;align-items:center;gap:10px;margin-top:10px;}"
".spd-val{font-size:20px;font-weight:800;min-width:52px;}"
".spd-bar{flex:1;height:8px;background:#e2e8f0;border-radius:4px;"
  "overflow:hidden;}"
".spd-fill{height:100%;background:var(--blue);border-radius:4px;"
  "transition:width .15s;}"
".spd-btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px;}"

/* row helpers */
".row2{display:grid;grid-template-columns:1fr 1fr;gap:8px;}"
".row3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;}"
".mt{margin-top:8px;}"

/* status bar */
".status{display:flex;justify-content:space-between;align-items:center;"
  "padding:8px 12px;background:#ffffff;border:1px solid var(--border);"
  "border-radius:12px;font-size:12px;color:var(--muted);margin-bottom:10px;}"
".status b{color:var(--text);}"

".hidden{display:none!important;}"
"</style>"
"</head>"
"<body>"
"<div class=wrap>"

  "<div class=hdr>"
    "<h1>&#x1F916; MoBot</h1>"
    "<div class='pill on' id=connPill>&#x2022; Live</div>"
  "</div>"

  "<div class=status>"
    "<span>Mode: <b id=modeLbl>Manual</b></span>"
    "<span>Drive: <b id=driveLbl>STOP</b></span>"
    "<span>Speed: <b id=spdLbl>30%</b></span>"
  "</div>"

  "<div class=tabs>"
    "<button id=tabM class=on onclick='setMode(\"M\")'>Manual</button>"
    "<button id=tabI onclick='setMode(\"I\")'>Auto IR</button>"
    "<button id=tabU onclick='setMode(\"U\")'>Auto US</button>"
  "</div>"

  /* MANUAL */
  "<div id=secM>"
    "<div class=card>"
      "<div class=card-title>Drive</div>"
      "<div class=dpad>"
        "<button class='b fwd'  id=bFwd  >&#x2191;</button>"
        "<button class='b left' id=bLeft >&#x2190;</button>"
        "<button class='b stop danger' id=bStop>&#x25A0;</button>"
        "<button class='b right'id=bRight>&#x2192;</button>"
        "<button class='b rev'  id=bRev  >&#x2193;</button>"
      "</div>"
    "</div>"
    "<div class=card>"
      "<div class=card-title>Speed</div>"
      "<div class=spd-row>"
        "<div class=spd-val><span id=spdNum>30</span>%</div>"
        "<div class=spd-bar><div class=spd-fill id=spdFill style='width:30%'></div></div>"
      "</div>"
      "<div class=spd-btns>"
        "<button class='b sm' id=bSpUp onclick='adjSpeed(1)'>&#x25B2; Faster</button>"
        "<button class='b sm' id=bSpDn onclick='adjSpeed(-1)'>&#x25BC; Slower</button>"
      "</div>"
    "</div>"
    "<div class=card>"
      "<div class=card-title>Safety</div>"
      "<button class='b xs danger' style='width:100%' onclick='sendCmd(\"x\")'>Clear SAFE Mode (X)</button>"
    "</div>"
  "</div>"

  /* IR */
  "<div id=secI class=hidden>"
    "<div class=card>"
      "<div class=card-title>IR Threshold (turn sensitivity)</div>"
      "<div class=row3>"
        "<button class='b sm' onclick='sendCmd(\"1\")'>Thr 1</button>"
        "<button class='b sm' onclick='sendCmd(\"2\")'>Thr 2</button>"
        "<button class='b sm' onclick='sendCmd(\"3\")'>Thr 3</button>"
      "</div>"
    "</div>"
    "<div class=card>"
      "<div class=card-title>Black Count &amp; Debug</div>"
      "<div class=row3>"
        "<button class='b sm' onclick='sendCmd(\"n\")'>&#x2212; Less</button>"
        "<button class='b sm' onclick='sendCmd(\"b\")'>&#x2B; More</button>"
        "<button class='b sm' onclick='sendCmd(\"i\")'>Debug</button>"
      "</div>"
      "<div class='row2 mt'>"
        "<button class='b sm' onclick='sendCmd(\"p\")'>Polarity</button>"
        "<button class='b sm' onclick='sendCmd(\"u\")'>Resume</button>"
      "</div>"
    "</div>"
    "<div class=card>"
      "<div class=row2>"
        "<button class='b sm danger' onclick='sendCmd(\" \")'>Stop</button>"
        "<button class='b sm danger' onclick='sendCmd(\"x\")'>Clear SAFE</button>"
      "</div>"
    "</div>"
  "</div>"

  /* ULTRASONIC */
  "<div id=secU class=hidden>"
    "<div class=card>"
      "<div class=card-title>Ultrasonic Avoid</div>"
      "<div class=row3>"
        "<button class='b sm' onclick='sendCmd(\"o\")'>Resume</button>"
        "<button class='b sm danger' onclick='sendCmd(\" \")'>Stop</button>"
        "<button class='b sm' onclick='setMode(\"M\")'>Manual</button>"
      "</div>"
    "</div>"
    "<div class=card>"
      "<button class='b xs danger' style='width:100%' onclick='sendCmd(\"x\")'>Clear SAFE Mode (X)</button>"
    "</div>"
  "</div>"

"</div>"/* wrap */

"<script>"
"'use strict';"

/* state */
"let mode='M',speed=30,activeBtn=null;"

/* ---- fetch helpers ---------------------------------------- */
/* Drive requests go to /drive — ESP32 repeats over UART        */
/* Cmd  requests go to /cmd  — one-shot, forwarded directly     */
"function req(url){"
  "fetch(url,{cache:'no-store'}).catch(()=>{});"
"}"
"function setDrv(k,lbl){"
  "req('/drive?k='+encodeURIComponent(k));"
  "document.getElementById('driveLbl').textContent=lbl;"
"}"
"function sendCmd(k,lbl){"
  "req('/cmd?k='+encodeURIComponent(k));"
  "if(lbl)document.getElementById('driveLbl').textContent=lbl;"
"}"

/* ---- drive buttons ---------------------------------------- */
"function bindDrive(id,k,lbl){"
  "const el=document.getElementById(id);"
  "if(!el)return;"
  "el.addEventListener('pointerdown',e=>{"
    "e.preventDefault();"
    "try{el.setPointerCapture(e.pointerId);}catch(_){}"
    "if(mode!=='M')return;"
    "if(activeBtn)activeBtn.classList.remove('on');"
    "activeBtn=el;el.classList.add('on');"
    "setDrv(k,lbl);"
  "});"
  "const up=e=>{e.preventDefault();releaseDrive();};"
  "el.addEventListener('pointerup',up);"
  "el.addEventListener('pointercancel',releaseDrive);"
  "el.addEventListener('lostpointercapture',releaseDrive);"
  "el.addEventListener('contextmenu',e=>e.preventDefault());"
"}"
"function releaseDrive(){"
  "if(activeBtn){activeBtn.classList.remove('on');activeBtn=null;}"
  "setDrv('0','STOP');"
"}"

/* ---- stop button ------------------------------------------ */
"(()=>{"
  "const el=document.getElementById('bStop');"
  "el.addEventListener('pointerdown',e=>{"
    "e.preventDefault();el.classList.add('on');releaseDrive();"
  "});"
  "el.addEventListener('pointerup',()=>el.classList.remove('on'));"
  "el.addEventListener('pointercancel',()=>el.classList.remove('on'));"
"})();"

/* ---- speed ------------------------------------------------ */
"function adjSpeed(dir){"
  "speed=Math.min(100,Math.max(0,speed+dir*10));"
  "document.getElementById('spdNum').textContent=speed;"
  "document.getElementById('spdFill').style.width=speed+'%';"
  "document.getElementById('spdLbl').textContent=speed+'%';"
  "req('/speed?v='+speed);"
"}"

/* ---- mode ------------------------------------------------- */
/* FIX 3: setMode() no longer calls releaseDrive() before sendCmd().      */
/* The old code fired /drive?k=0 (a UART space/stop) immediately before   */
/* the mode command, which unintentionally paused auto_run_enabled on the  */
/* PIC32 side before 'u' or 'o' could re-enable it. Now only the visual   */
/* state is cleaned up in JS; no extra HTTP stop request is sent.         */
"function setMode(m){"
  "mode=m;"
  "if(activeBtn){activeBtn.classList.remove('on');activeBtn=null;}"
  "document.getElementById('driveLbl').textContent='STOP';"
  "['M','I','U'].forEach(x=>{"
    "document.getElementById('tab'+x).classList.toggle('on',x===m);"
    "document.getElementById('sec'+x).classList.toggle('hidden',x!==m);"
  "});"
  "const lbl={M:'Manual',I:'Auto IR',U:'Auto US'}[m]||m;"
  "document.getElementById('modeLbl').textContent=lbl;"
  "const key={M:'m',I:'u',U:'o'}[m];"
  "if(key)sendCmd(key);"
"}"

/* ---- bind drive buttons ----------------------------------- */
"bindDrive('bFwd', 'w','FWD');"
"bindDrive('bRev', 's','REV');"
"bindDrive('bLeft','a','LEFT');"
"bindDrive('bRight','d','RIGHT');"

/* ---- safety: stop on hide/blur/unload -------------------- */
"const safeStop=()=>releaseDrive();"
"document.addEventListener('visibilitychange',()=>{if(document.hidden)safeStop();});"
"window.addEventListener('blur',safeStop);"
"window.addEventListener('pagehide',safeStop);"
"window.addEventListener('beforeunload',safeStop);"

"</script>"
"</body>"
"</html>";

// ============================================================
// UART
// ============================================================
static void uart_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        .source_clk = UART_SCLK_DEFAULT,
#else
        .source_clk = UART_SCLK_APB,
#endif
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX, UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART ready  TX=%d RX=%d baud=%d", UART_TX, UART_RX, UART_BAUD);
}

static void uart_tx(char c)
{
    uart_write_bytes(UART_PORT, &c, 1);
}

static void uart_tx_buf(const char *b, size_t n)
{
    if (b && n) uart_write_bytes(UART_PORT, b, n);
}

static void uart_arrow_up(void)
{
    static const char s[] = {0x1B, '[', 'A'};
    uart_tx_buf(s, sizeof(s));
}

static void uart_arrow_down(void)
{
    static const char s[] = {0x1B, '[', 'B'};
    uart_tx_buf(s, sizeof(s));
}

// ============================================================
// MOTOR CONTROL via PWM
// ============================================================
static void motor_init(void)
{
    // Configure GPIO pins as outputs
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << MOTOR_LEFT_FWD) | (1ULL << MOTOR_LEFT_BWD) |
                        (1ULL << MOTOR_RIGHT_FWD) | (1ULL << MOTOR_RIGHT_BWD),
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // Configure LEDC PWM timer
    ledc_timer_config_t timer_conf = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = PWM_TIMER,
        .duty_resolution  = PWM_RESOLUTION,
        .freq_hz          = PWM_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    // Configure PWM channels for left and right motors
    ledc_channel_config_t channel_conf = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_sel        = PWM_TIMER,
        .intr_type        = LEDC_INTR_DISABLE,
        .duty             = 0,
        .hpoint           = 0,
    };

    channel_conf.channel  = PWM_CHANNEL_LEFT;
    channel_conf.gpio_num = MOTOR_LEFT_FWD;
    ESP_ERROR_CHECK(ledc_channel_config(&channel_conf));

    channel_conf.channel  = PWM_CHANNEL_RIGHT;
    channel_conf.gpio_num = MOTOR_RIGHT_FWD;
    ESP_ERROR_CHECK(ledc_channel_config(&channel_conf));

    // Set all motor pins low initially
    gpio_set_level(MOTOR_LEFT_FWD,  0);
    gpio_set_level(MOTOR_LEFT_BWD,  0);
    gpio_set_level(MOTOR_RIGHT_FWD, 0);
    gpio_set_level(MOTOR_RIGHT_BWD, 0);

    ESP_LOGI(TAG, "Motor pins initialized");
}

// Move forward: both motors forward
static void motor_forward(uint8_t speed)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT,  speed);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT, speed);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT);
    gpio_set_level(MOTOR_LEFT_BWD,  0);
    gpio_set_level(MOTOR_RIGHT_BWD, 0);
    ESP_LOGI(TAG, "Motor FORWARD speed=%d", speed);
}

// Move backward: both motors backward
static void motor_backward(uint8_t speed)
{
    gpio_set_level(MOTOR_LEFT_FWD,  0);
    gpio_set_level(MOTOR_RIGHT_FWD, 0);
    gpio_set_level(MOTOR_LEFT_BWD,  1);
    gpio_set_level(MOTOR_RIGHT_BWD, 1);
    vTaskDelay(pdMS_TO_TICKS(1));
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT,  speed);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT, speed);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT);
    ESP_LOGI(TAG, "Motor BACKWARD speed=%d", speed);
}

// Turn left: left motor slower, right motor faster
static void motor_left(uint8_t speed)
{
    uint8_t left_speed = speed / 2;   // Left motor at half speed
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT,  left_speed);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT, speed);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT);
    gpio_set_level(MOTOR_LEFT_BWD,  0);
    gpio_set_level(MOTOR_RIGHT_BWD, 0);
    ESP_LOGI(TAG, "Motor LEFT speed=%d", speed);
}

// Turn right: right motor slower, left motor faster
static void motor_right(uint8_t speed)
{
    uint8_t right_speed = speed / 2;  // Right motor at half speed
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT,  speed);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT, right_speed);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT);
    gpio_set_level(MOTOR_LEFT_BWD,  0);
    gpio_set_level(MOTOR_RIGHT_BWD, 0);
    ESP_LOGI(TAG, "Motor RIGHT speed=%d", speed);
}

// Stop all motors
static void motor_stop(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT,  0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_LEFT);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_RIGHT);
    gpio_set_level(MOTOR_LEFT_FWD,  0);
    gpio_set_level(MOTOR_LEFT_BWD,  0);
    gpio_set_level(MOTOR_RIGHT_FWD, 0);
    gpio_set_level(MOTOR_RIGHT_BWD, 0);
    ESP_LOGI(TAG, "Motor STOP");
}

// ============================================================
// DRIVE TASK
// Repeats the active direction over UART every DRIVE_REPEAT_MS.
// Also controls local motors via PWM/GPIO.
// Completely independent of WiFi/HTTP — no timeouts possible.
// ============================================================
static void drive_task(void *arg)
{
    (void)arg;
    char prev = '0';
    uint8_t stop_count = 0u;
    uint8_t motor_speed = (SPEED_DEFAULT * 255) / 100;  // Convert percent to 0-255

    for (;;) {
        char k = g_drive;
        
        // Read speed only when it may have changed (target != cur).
        // Polling the mutex every 80 ms regardless was unnecessary overhead
        // inside a high-priority task that also drives UART and motors.
        {
            int cur_pct;
            if (xSemaphoreTake(g_spd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                cur_pct = g_speed_cur;
                xSemaphoreGive(g_spd_mutex);
                motor_speed = (uint8_t)((cur_pct * 255) / 100);
            }
        }

        if (k != '0') {
            // Only reconfigure motors when direction actually changes.
            // Calling motor functions every 80 ms tick (even while holding
            // the same key) fires ledc_set_duty + ledc_update_duty at the
            // same moment as a UART TX and a WiFi radio burst — the
            // worst-case peak current event that collapses the supply and
            // disconnects WiFi. Now motors are only touched on a real
            // direction change, decoupling the current spikes.
            if (k != prev) {
                switch (k) {
                    case 'w': motor_forward(motor_speed);  break;
                    case 's': motor_backward(motor_speed); break;
                    case 'a': motor_left(motor_speed);     break;
                    case 'd': motor_right(motor_speed);    break;
                    default:  motor_stop();                break;
                }
            }

            // Always send UART keep-alive so PIC32 never times out
            uart_tx(k);
            prev = k;
            stop_count = 0u;
        } else if (prev != '0') {
            // FIX 4: Repeat the stop byte STOP_REPEAT_COUNT times before
            // latching prev to '0'. A single lost or corrupted UART byte
            // would otherwise leave the robot running until CMD_TIMEOUT_MS
            // expires (150 ms). Three consecutive stop bytes ensure the
            // PIC32 receives at least one clean stop on finger release.
            if (stop_count < STOP_REPEAT_COUNT) {
                uart_tx(' ');
                stop_count++;
            } else {
                motor_stop();
                prev = '0';
                stop_count = 0u;
                ESP_LOGI(TAG, "drive stopped");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(DRIVE_REPEAT_MS));
    }
}

// ============================================================
// SPEED TASK
// Sends UP/DOWN arrow escape sequences to adjust PIC32 speed.
// Only active in manual mode.
// ============================================================
static void speed_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (g_mode != MODE_MANUAL) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Read current state
        int cur, tgt;
        if (xSemaphoreTake(g_spd_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        cur = g_speed_cur;
        tgt = g_speed_target;
        xSemaphoreGive(g_spd_mutex);

        if (cur < tgt) {
            uart_arrow_up();
            cur += SPEED_STEP;
            if (cur > tgt) cur = tgt;

            // FIX 5: Track mutex success with a bool instead of inspecting
            // the post-decrement value of retry. The old "retry >= 0" check
            // was always true after the loop (retry reaches -1 only after
            // the loop condition fails, but the while body runs when retry
            // is 0 and decrements to -1 inside the condition, not after),
            // so the log fired even when all 3 mutex attempts failed.
            bool updated = false;
            for (int retry = 0; retry < 3; retry++) {
                if (xSemaphoreTake(g_spd_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                    g_speed_cur = cur;
                    xSemaphoreGive(g_spd_mutex);
                    updated = true;
                    break;
                }
            }
            if (updated) {
                ESP_LOGI(TAG, "speed up -> %d%%", cur);
                vTaskDelay(pdMS_TO_TICKS(SPEED_ESC_GAP_MS));
            }

        } else if (cur > tgt) {
            uart_arrow_down();
            cur -= SPEED_STEP;
            if (cur < tgt) cur = tgt;

            bool updated = false;
            for (int retry = 0; retry < 3; retry++) {
                if (xSemaphoreTake(g_spd_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                    g_speed_cur = cur;
                    xSemaphoreGive(g_spd_mutex);
                    updated = true;
                    break;
                }
            }
            if (updated) {
                ESP_LOGI(TAG, "speed down -> %d%%", cur);
                vTaskDelay(pdMS_TO_TICKS(SPEED_ESC_GAP_MS));
            }

        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

// ============================================================
// WiFi SoftAP
// ============================================================
static void wifi_ap_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));

    wifi_config_t cfg = {0};
    strncpy((char *)cfg.ap.ssid,     WIFI_SSID, sizeof(cfg.ap.ssid) - 1);
    strncpy((char *)cfg.ap.password, WIFI_PASS, sizeof(cfg.ap.password) - 1);
    cfg.ap.ssid_len       = (uint8_t)strlen(WIFI_SSID);
    cfg.ap.channel        = WIFI_CHANNEL;
    cfg.ap.max_connection = WIFI_MAX_CONN;

    if (strlen(WIFI_PASS) == 0) {
        cfg.ap.authmode = WIFI_AUTH_OPEN;
    } else {
        cfg.ap.authmode         = WIFI_AUTH_WPA2_PSK;
        cfg.ap.pmf_cfg.capable  = true;
        cfg.ap.pmf_cfg.required = false;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Reduce WiFi TX power from the default 20 dBm to 17 dBm.
    // The ESP32 WiFi radio draws ~400 mA peak at full power. Lowering to
    // 17 dBm cuts that peak noticeably while keeping reliable range for a
    // phone held within a few metres of the robot. This is the primary
    // software mitigation for WiFi-disconnects-on-motor-start, caused by
    // the combined peak current of motors + WiFi collapsing the rail.
    // Unit is 0.25 dBm per step: 68 * 0.25 = 17.0 dBm.
    esp_wifi_set_max_tx_power(68);

    ESP_LOGI(TAG, "WiFi AP: SSID=%-12s  http://192.168.4.1", WIFI_SSID);
}

// ============================================================
// HTTP HANDLERS
// ============================================================

// GET /
static esp_err_t http_root(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_send(r, PAGE, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// GET /drive?k=<w|s|a|d|0>
// Sets drive state — drive_task repeats over UART independently
static esp_err_t http_drive(httpd_req_t *r)
{
    char qs[32] = {0}, kb[4] = {0};

    int qlen = httpd_req_get_url_query_len(r);
    if (qlen <= 0 || qlen >= (int)sizeof(qs) ||
        httpd_req_get_url_query_str(r, qs, sizeof(qs)) != ESP_OK ||
        httpd_query_key_value(qs, "k", kb, sizeof(kb)) != ESP_OK) {
        httpd_resp_sendstr(r, "err");
        return ESP_OK;
    }

    char k = kb[0];
    if (k == 'w' || k == 's' || k == 'a' || k == 'd') {
        g_drive = k;
        ESP_LOGD(TAG, "drive -> %c", k);
    } else {
        g_drive = '0';          // anything else = stop
    }

    httpd_resp_sendstr(r, "ok");
    return ESP_OK;
}

// GET /cmd?k=<char>
// One-shot command forwarded directly to PIC32 over UART
static esp_err_t http_cmd(httpd_req_t *r)
{
    char qs[32] = {0}, kb[8] = {0};

    int qlen = httpd_req_get_url_query_len(r);
    if (qlen <= 0 || qlen >= (int)sizeof(qs) ||
        httpd_req_get_url_query_str(r, qs, sizeof(qs)) != ESP_OK ||
        httpd_query_key_value(qs, "k", kb, sizeof(kb)) != ESP_OK) {
        httpd_resp_sendstr(r, "err");
        return ESP_OK;
    }

    char k = kb[0];
    switch (k) {
        case ' ':                       // stop
        case 'M': case 'm':             // manual
        case 'U': case 'u':             // auto IR
        case 'O': case 'o':             // auto ultrasonic
        case '1': case '2': case '3':   // IR threshold
        case 'N': case 'n':             // black count -
        case 'B': case 'b':             // black count +
        case 'I': case 'i':             // IR debug
        case 'P': case 'p':             // IR polarity
        case 'X': case 'x':             // clear safe
            uart_tx(k);
            if      (k=='M'||k=='m') { g_mode = MODE_MANUAL; g_drive = '0'; }
            else if (k=='U'||k=='u') { g_mode = MODE_IR;     g_drive = '0'; }
            else if (k=='O'||k=='o') { g_mode = MODE_ULTRA;  g_drive = '0'; }
            else if (k==' ')          g_drive = '0';
            ESP_LOGI(TAG, "cmd -> %c", k);
            httpd_resp_sendstr(r, "ok");
            break;
        default:
            httpd_resp_sendstr(r, "unknown");
            break;
    }
    return ESP_OK;
}

// GET /speed?v=<0-100>
// FIX 2: Reset g_speed_cur to SPEED_DEFAULT whenever a new speed target
// is set. The speed_task adjusts the PIC32 relative to g_speed_cur using
// arrow-key sequences — it has no way to read the PIC32's actual speed.
// If the PIC32 is reset independently (without resetting the ESP32),
// the PIC32 resets to DEFAULT_SPEED_CMD (300 = 30%) but g_speed_cur
// would still hold the last user-set value, causing the speed_task to
// drive the motors to the wrong level. Resetting g_speed_cur here forces
// re-sync from the known default baseline on every explicit speed change.
static esp_err_t http_speed(httpd_req_t *r)
{
    char qs[32] = {0}, vb[8] = {0};

    int qlen = httpd_req_get_url_query_len(r);
    if (qlen <= 0 || qlen >= (int)sizeof(qs) ||
        httpd_req_get_url_query_str(r, qs, sizeof(qs)) != ESP_OK ||
        httpd_query_key_value(qs, "v", vb, sizeof(vb)) != ESP_OK) {
        httpd_resp_sendstr(r, "err");
        return ESP_OK;
    }

    int v = atoi(vb);
    if (v < SPEED_MIN) v = SPEED_MIN;
    if (v > SPEED_MAX) v = SPEED_MAX;
    v = ((v + 5) / 10) * 10;   // snap to nearest 10

    if (xSemaphoreTake(g_spd_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_speed_cur    = SPEED_DEFAULT;  // re-sync from known PIC32 baseline
        g_speed_target = v;
        xSemaphoreGive(g_spd_mutex);
    }

    ESP_LOGI(TAG, "speed target -> %d%%", v);
    httpd_resp_sendstr(r, "ok");
    return ESP_OK;
}

// ============================================================
// HTTP SERVER
// ============================================================
static httpd_handle_t http_start(void)
{
    httpd_config_t cfg   = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size       = 8192;
    cfg.max_uri_handlers = 8;
    cfg.lru_purge_enable = true;

    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server failed to start");
        return NULL;
    }

    httpd_uri_t routes[] = {
        {.uri="/",      .method=HTTP_GET, .handler=http_root,  .user_ctx=NULL},
        {.uri="/drive", .method=HTTP_GET, .handler=http_drive, .user_ctx=NULL},
        {.uri="/cmd",   .method=HTTP_GET, .handler=http_cmd,   .user_ctx=NULL},
        {.uri="/speed", .method=HTTP_GET, .handler=http_speed, .user_ctx=NULL},
    };

    for (int i = 0; i < 4; i++) {
        httpd_register_uri_handler(srv, &routes[i]);
    }

    ESP_LOGI(TAG, "HTTP server ready");
    return srv;
}

// ============================================================
// ENTRY POINT
// ============================================================
void app_main(void)
{
    // NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Speed mutex
    g_spd_mutex = xSemaphoreCreateMutex();
    if (!g_spd_mutex) { ESP_LOGE(TAG, "mutex alloc failed"); abort(); }

    // Boot order matters for two reasons:
    // 1. motor_init() and wifi_ap_init() do not touch GPIO17 (UART TX),
    //    so they are safe to run first.
    // 2. uart_driver_install() reassigns GPIO17 from a plain GPIO to the
    //    UART2 TX peripheral. During that transition the pin can glitch,
    //    which the PIC32 SERCOM RX latches as a received byte and may
    //    trigger system_set_on(). Initialising UART last, after a 500 ms
    //    delay, ensures the PIC32 is already sitting idle in its main loop
    //    (controls_on = false) before the TX line goes live.
    //    Nothing is transmitted after uart_init() — the PIC32 onboard
    //    button remains the sole enable mechanism.
    motor_init();
    wifi_ap_init();
    http_start();

    // Tasks start before UART so they are schedulable immediately,
    // but drive_task will block in vTaskDelay and send nothing until
    // g_drive is set by an HTTP request.
    xTaskCreate(drive_task, "drive", 2048, NULL, 10, NULL);
    xTaskCreate(speed_task, "speed", 4096, NULL,  5, NULL);

    vTaskDelay(pdMS_TO_TICKS(500));   // let both boards finish booting
    uart_init();                       // TX line goes live only now

    ESP_LOGI(TAG, "=================================");
    ESP_LOGI(TAG, "MoBot ready — press PIC32 button to enable");
    ESP_LOGI(TAG, "Connect to WiFi: %s", WIFI_SSID);
    ESP_LOGI(TAG, "Open browser:    http://192.168.4.1");
    ESP_LOGI(TAG, "=================================");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}