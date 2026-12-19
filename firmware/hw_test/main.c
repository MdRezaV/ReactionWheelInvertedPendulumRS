#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#define PIN_LED 25

// AS5600 on I2C0
#define PIN_I2C_SDA 0
#define PIN_I2C_SCL 1
#define I2C_PORT i2c0
#define I2C_BAUD 100000
#define AS5600_ADDR 0x36
#define I2C_TIMEOUT_US 20000

// AS5600 register addresses
#define AS5600_REG_CONF 0x07
#define AS5600_REG_STATUS 0x0B
#define AS5600_REG_RAW_ANGLE 0x0C
#define AS5600_REG_ANGLE 0x0E
#define AS5600_REG_AGC 0x1A
#define AS5600_REG_MAGNITUDE 0x1B

// HW-095 (L298N) motor driver pins
#define PIN_ENA 13
#define PIN_IN1 14
#define PIN_IN2 15
// 125 MHz / (6249 + 1) = 20 kHz PWM
#define PWM_WRAP 6249
#define HIL_WATCHDOG_US 400000

static uint pwm_slice;
static uint pwm_chan;
static bool hil_motor_active = false;
static int hil_applied_permille = 0;
static absolute_time_t last_hil_cmd;

static int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static bool as5600_configured = false;

static bool as5600_read_reg(uint8_t reg, uint8_t *buf, size_t len) {
    int w = i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, &reg, 1, true, I2C_TIMEOUT_US);
    if (w != 1) {
        return false;
    }
    int r = i2c_read_timeout_us(I2C_PORT, AS5600_ADDR, buf, len, false, I2C_TIMEOUT_US);
    return r == (int)len;
}

static bool as5600_write_reg(uint8_t reg, const uint8_t *buf, size_t len) {
    uint8_t tx[8];
    if (len + 1 > sizeof(tx)) {
        return false;
    }
    tx[0] = reg;
    memcpy(&tx[1], buf, len);
    int w = i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, tx, len + 1, false, I2C_TIMEOUT_US);
    return w == (int)(len + 1);
}

// Configure AS5600 RAM CONF (0x07..0x08) without burning OTP:
//   WD=0 (watchdog off), FTH=000 (slow filter only), SF=00 (16x, 0.015 deg RMS),
//   HYST=00 (configurable hysteresis off), PM=00 (normal power mode).
static bool as5600_configure(void) {
    uint8_t conf[2] = {0};
    if (!as5600_read_reg(AS5600_REG_CONF, conf, 2)) {
        as5600_configured = false;
        return false;
    }

    // Preserve reserved bits [7:6] in 0x07 and PWMF/OUTS [7:4] in 0x08.
    conf[0] = (uint8_t)(conf[0] & 0xC0u);
    conf[1] = (uint8_t)(conf[1] & 0xF0u);

    if (!as5600_write_reg(AS5600_REG_CONF, conf, 2)) {
        as5600_configured = false;
        return false;
    }

    uint8_t verify[2] = {0};
    if (!as5600_read_reg(AS5600_REG_CONF, verify, 2)) {
        as5600_configured = false;
        return false;
    }

    as5600_configured = (verify[0] == conf[0]) && (verify[1] == conf[1]);
    return as5600_configured;
}

typedef struct {
    bool ok;
    uint8_t status;
    uint16_t raw_angle;
    uint16_t angle;
    uint8_t agc;
    uint16_t magnitude;
} as5600_reading_t;

static as5600_reading_t as5600_read_all(void) {
    as5600_reading_t res = {0};
    uint8_t buf[5] = {0};
    uint8_t mag_buf[3] = {0};

    if (!as5600_configured) {
        as5600_configure();
    }

    // Read STATUS (0x0B), RAW_ANGLE (0x0C..0x0D), ANGLE (0x0E..0x0F)
    if (!as5600_read_reg(AS5600_REG_STATUS, buf, 5)) {
        return res;
    }
    // Read AGC (0x1A), MAGNITUDE (0x1B..0x1C)
    if (!as5600_read_reg(AS5600_REG_AGC, mag_buf, 3)) {
        return res;
    }

    res.ok = true;
    res.status = buf[0];
    res.raw_angle = (((uint16_t)(buf[1] & 0x0F)) << 8) | buf[2];
    res.angle = (((uint16_t)(buf[3] & 0x0F)) << 8) | buf[4];
    res.agc = mag_buf[0];
    res.magnitude = (((uint16_t)(mag_buf[1] & 0x0F)) << 8) | mag_buf[2];
    return res;
}

static void print_as5600_status_flags(uint8_t status) {
    bool md = (status & (1u << 5)) != 0;
    bool ml = (status & (1u << 4)) != 0;
    bool mh = (status & (1u << 3)) != 0;
    printf("MD=%d(detected) ML=%d(too_weak) MH=%d(too_strong)", md ? 1 : 0, ml ? 1 : 0, mh ? 1 : 0);
}

static void motor_stop(void) {
    gpio_put(PIN_IN1, 0);
    gpio_put(PIN_IN2, 0);
    pwm_set_chan_level(pwm_slice, pwm_chan, 0);
    hil_motor_active = false;
    hil_applied_permille = 0;
}

static void print_hil_line(void) {
    as5600_reading_t r = as5600_read_all();
    if (!r.ok) {
        printf("HIL ERR\n");
    } else {
        printf("HIL %u %02X %d %u %u\n",
               r.raw_angle, r.status, hil_applied_permille, r.agc, r.magnitude);
    }
    fflush(stdout);
}

static void cmd_hil_voltage(int permille) {
    permille = clamp_int(permille, -1000, 1000);
    if (abs(permille) < 5) {
        motor_stop();
    } else {
        bool forward = permille > 0;
        int mag = forward ? permille : -permille;
        uint16_t level = (uint16_t)(((uint32_t)mag * PWM_WRAP) / 1000u);
        gpio_put(PIN_IN1, forward ? 1 : 0);
        gpio_put(PIN_IN2, forward ? 0 : 1);
        pwm_set_chan_level(pwm_slice, pwm_chan, level);
        hil_motor_active = true;
        hil_applied_permille = permille;
        last_hil_cmd = get_absolute_time();
    }
    print_hil_line();
}

static void cmd_help(void) {
    printf("Commands:\n");
    printf("  ping                  -> PONG\n");
    printf("  help                  -> show this help\n");
    printf("  scan                  -> scan I2C0 (GP0/GP1) addresses 0x08..0x77\n");
    printf("  sensor                -> read AS5600 status, angle, AGC, magnitude\n");
    printf("  stream [ms]           -> stream AS5600 readings (200..30000 ms, default 5000)\n");
    printf("  fwd <duty> <ms>       -> drive motor forward (duty 0..100, ms 50..5000)\n");
    printf("  rev <duty> <ms>       -> drive motor reverse (duty 0..100, ms 50..5000)\n");
    printf("  stop                  -> immediately stop motor\n");
    fflush(stdout);
}

static void cmd_scan(void) {
    printf("I2C0 scan (SDA=GP%d, SCL=GP%d):\n", PIN_I2C_SDA, PIN_I2C_SCL);
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        uint8_t rx = 0;
        int ret = i2c_read_timeout_us(I2C_PORT, addr, &rx, 1, false, 10000);
        if (ret >= 0) {
            printf("  FOUND 0x%02X%s\n", addr, addr == AS5600_ADDR ? " (AS5600)" : "");
            found++;
        }
    }
    printf("I2C0 scan complete: %d device(s) found\n", found);
    fflush(stdout);
}

static void cmd_sensor(void) {
    as5600_reading_t r = as5600_read_all();
    if (!r.ok) {
        printf("SENSOR_ERR: AS5600 did not respond at 0x%02X\n", AS5600_ADDR);
        fflush(stdout);
        return;
    }
    float raw_deg = (float)r.raw_angle * 360.0f / 4096.0f;
    float ang_deg = (float)r.angle * 360.0f / 4096.0f;
    printf("AS5600: STATUS=0x%02X [", r.status);
    print_as5600_status_flags(r.status);
    printf("] RAW=%u (%.2f deg) ANGLE=%u (%.2f deg) AGC=%u MAG=%u",
           r.raw_angle, raw_deg, r.angle, ang_deg, r.agc, r.magnitude);
    uint8_t conf[2] = {0};
    if (as5600_read_reg(AS5600_REG_CONF, conf, 2)) {
        uint8_t wd = (conf[0] >> 5) & 0x01u;
        uint8_t fth = (conf[0] >> 2) & 0x07u;
        uint8_t sf = conf[0] & 0x03u;
        uint8_t hyst = (conf[1] >> 2) & 0x03u;
        uint8_t pm = conf[1] & 0x03u;
        printf(" CONF=0x%02X%02X(PM=%u HYST=%u SF=%u FTH=%u WD=%u)",
               conf[0], conf[1], pm, hyst, sf, fth, wd);
    }
    printf("\n");
    fflush(stdout);
}

static void cmd_stream(int duration_ms) {
    duration_ms = clamp_int(duration_ms, 200, 30000);
    printf("STREAM_START duration=%d ms (send any key to abort)\n", duration_ms);
    fflush(stdout);

    absolute_time_t start = get_absolute_time();
    while (absolute_time_diff_us(start, get_absolute_time()) < (int64_t)duration_ms * 1000) {
        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            printf("STREAM_ABORTED\n");
            fflush(stdout);
            return;
        }
        int elapsed_ms = (int)(absolute_time_diff_us(start, get_absolute_time()) / 1000);
        as5600_reading_t r = as5600_read_all();
        if (!r.ok) {
            printf("t=%5d ms ERR: no I2C response\n", elapsed_ms);
        } else {
            float raw_deg = (float)r.raw_angle * 360.0f / 4096.0f;
            float ang_deg = (float)r.angle * 360.0f / 4096.0f;
            printf("t=%5d ms RAW=%4u (%.2f deg) ANG=%4u (%.2f deg) STATUS=0x%02X [",
                   elapsed_ms, r.raw_angle, raw_deg, r.angle, ang_deg, r.status);
            print_as5600_status_flags(r.status);
            printf("] AGC=%u MAG=%u\n", r.agc, r.magnitude);
        }
        fflush(stdout);
        sleep_ms(100);
    }
    printf("STREAM_DONE\n");
    fflush(stdout);
}

static void motor_drive(bool forward, int duty_pct, int duration_ms) {
    duty_pct = clamp_int(duty_pct, 0, 100);
    duration_ms = clamp_int(duration_ms, 50, 5000);

    as5600_reading_t before = as5600_read_all();
    uint16_t level = (uint16_t)(((uint32_t)duty_pct * PWM_WRAP) / 100u);

    printf("MOTOR_%s_START duty=%d%% (pwm=%u/%u) duration=%d ms\n",
           forward ? "FWD" : "REV", duty_pct, level, PWM_WRAP, duration_ms);
    fflush(stdout);

    gpio_put(PIN_IN1, forward ? 1 : 0);
    gpio_put(PIN_IN2, forward ? 0 : 1);
    pwm_set_chan_level(pwm_slice, pwm_chan, level);

    as5600_reading_t mid = {0};
    bool mid_taken = false;
    bool aborted = false;

    int elapsed = 0;
    while (elapsed < duration_ms) {
        int step = duration_ms - elapsed;
        if (step > 100) step = 100;
        sleep_ms((uint32_t)step);
        elapsed += step;

        if (!mid_taken && elapsed >= duration_ms / 2) {
            mid = as5600_read_all();
            mid_taken = true;
        }

        int ch = getchar_timeout_us(0);
        if (ch == 's' || ch == 'S' || ch == 3) {
            aborted = true;
            break;
        }
    }

    motor_stop();
    sleep_ms(50);
    as5600_reading_t after = as5600_read_all();

    printf("MOTOR_%s_%s", forward ? "FWD" : "REV", aborted ? "ABORTED" : "DONE");
    if (before.ok) {
        printf(" start_raw=%u (%.2f deg)", before.raw_angle, (float)before.raw_angle * 360.0f / 4096.0f);
    } else {
        printf(" start_raw=ERR");
    }
    if (mid_taken && mid.ok) {
        printf(" mid_raw=%u (%.2f deg)", mid.raw_angle, (float)mid.raw_angle * 360.0f / 4096.0f);
    } else {
        printf(" mid_raw=ERR");
    }
    if (after.ok) {
        printf(" end_raw=%u (%.2f deg)", after.raw_angle, (float)after.raw_angle * 360.0f / 4096.0f);
    } else {
        printf(" end_raw=ERR");
    }
    printf("\n");
    fflush(stdout);
}

static void handle_line(char *line) {
    // Trim trailing whitespace
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1])) {
        line[--len] = '\0';
    }
    // Trim leading whitespace
    char *p = line;
    while (*p && isspace((unsigned char)*p)) {
        p++;
    }
    if (*p == '\0') {
        return;
    }

    char cmd[32] = {0};
    int arg1 = 0;
    int arg2 = 0;
    int n = sscanf(p, "%31s %d %d", cmd, &arg1, &arg2);
    if (n <= 0) {
        return;
    }

    if (strcmp(cmd, "r") == 0) {
        print_hil_line();
    } else if (strcmp(cmd, "v") == 0) {
        int permille = (n >= 2) ? arg1 : 0;
        cmd_hil_voltage(permille);
    } else if (strcmp(cmd, "ping") == 0) {
        printf("PONG\n");
        fflush(stdout);
    } else if (strcmp(cmd, "help") == 0) {
        cmd_help();
    } else if (strcmp(cmd, "scan") == 0) {
        cmd_scan();
    } else if (strcmp(cmd, "sensor") == 0) {
        cmd_sensor();
    } else if (strcmp(cmd, "stream") == 0) {
        int ms = (n >= 2) ? arg1 : 5000;
        cmd_stream(ms);
    } else if (strcmp(cmd, "fwd") == 0) {
        int duty = (n >= 2) ? arg1 : 50;
        int ms = (n >= 3) ? arg2 : 600;
        motor_drive(true, duty, ms);
    } else if (strcmp(cmd, "rev") == 0) {
        int duty = (n >= 2) ? arg1 : 50;
        int ms = (n >= 3) ? arg2 : 600;
        motor_drive(false, duty, ms);
    } else if (strcmp(cmd, "stop") == 0) {
        motor_stop();
        printf("MOTOR_STOPPED\n");
        fflush(stdout);
    } else {
        printf("ERR: unknown command '%s' (type 'help')\n", cmd);
        fflush(stdout);
    }
}

int main(void) {
    stdio_init_all();

    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_put(PIN_LED, 0);

    // Initialize motor pins safely (stopped)
    gpio_init(PIN_IN1);
    gpio_set_dir(PIN_IN1, GPIO_OUT);
    gpio_put(PIN_IN1, 0);

    gpio_init(PIN_IN2);
    gpio_set_dir(PIN_IN2, GPIO_OUT);
    gpio_put(PIN_IN2, 0);

    gpio_set_function(PIN_ENA, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(PIN_ENA);
    pwm_chan = pwm_gpio_to_channel(PIN_ENA);
    pwm_set_wrap(pwm_slice, PWM_WRAP);
    pwm_set_chan_level(pwm_slice, pwm_chan, 0);
    pwm_set_enabled(pwm_slice, true);

    // Initialize I2C0 for AS5600
    i2c_init(I2C_PORT, I2C_BAUD);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    sleep_ms(5);
    as5600_configure();

    char line_buf[128];
    size_t line_len = 0;
    bool led_state = false;
    absolute_time_t last_blink = get_absolute_time();
    last_hil_cmd = last_blink;

    for (;;) {
        int ch = getchar_timeout_us(10000);
        if (ch != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                line_buf[line_len] = '\0';
                handle_line(line_buf);
                line_len = 0;
            } else if (ch == 3) {
                motor_stop();
                line_len = 0;
                printf("MOTOR_STOPPED\n");
                fflush(stdout);
            } else if (line_len + 1 < sizeof(line_buf)) {
                line_buf[line_len++] = (char)ch;
            }
        }

        if (hil_motor_active &&
            absolute_time_diff_us(last_hil_cmd, get_absolute_time()) > HIL_WATCHDOG_US) {
            motor_stop();
        }

        if (absolute_time_diff_us(last_blink, get_absolute_time()) >= 500000) {
            led_state = !led_state;
            gpio_put(PIN_LED, led_state);
            last_blink = get_absolute_time();
        }
    }
}
