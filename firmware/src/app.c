#include "probepen_app.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "probepen_lcd.h"
#include "probepen_logic.h"
#include "probepen_usb.h"

/* ---- timebase -------------------------------------------------------------------------------- */

static const uint32_t TIMEBASE_NS[] = {
    100u, 200u, 500u, 1000u, 2000u, 5000u, 10000u, 20000u, 50000u, 100000u, 200000u, 500000u,
    1000000u, 2000000u, 5000000u, 10000000u, 20000000u, 50000000u,
};
#define TB_COUNT (sizeof(TIMEBASE_NS) / sizeof(TIMEBASE_NS[0]))

static bool scope_mode(app_mode_t m);
#define TB_DEFAULT 6u            /* 10 us/div */
#define SCREEN_DIVS 10u

size_t app_timebase_count(void) {
    return TB_COUNT;
}

uint32_t app_timebase_ns(const app_t *app) {
    return TIMEBASE_NS[(app && app->tb < TB_COUNT) ? app->tb : TB_DEFAULT];
}

uint32_t app_clkdiv(const app_t *app) {
    /* aim for two samples per screen column, rounded down to an integer divider (no clock jitter) */
    double want_hz = (2.0 * LCD_WIDTH) / (SCREEN_DIVS * (double)app_timebase_ns(app) * 1e-9);
    double k = floor((double)APP_ADC_MAX_HZ / want_hz);
    if (k < 1.0) {
        k = 1.0;
    }
    /* slowest rate: a peak-detect group (2k/30 words) must fit in half the 4096-word DMA ring, and the
     * pod's 2k divider must stay within the PIO's 16-bit integer divider */
    if (k > (double)APP_CLKDIV_MAX) {
        k = (double)APP_CLKDIV_MAX;
    }
    uint32_t ki = (uint32_t)k;
    if (ki >= 2u * APP_PEAK_CLKDIV) {
        ki = (ki / APP_PEAK_CLKDIV) * APP_PEAK_CLKDIV;   /* a whole number of peak-detect groups */
    }
    return ki;
}

uint32_t app_peak_factor(const app_t *app) {
    uint32_t k = app_clkdiv(app);
    if (!app || !scope_mode(app_view(app)) || k < 2u * APP_PEAK_CLKDIV) {
        return 0u;
    }
    return 2u * k / APP_PEAK_CLKDIV;
}

float app_sample_rate_hz(const app_t *app) {
    return APP_ADC_MAX_HZ / (float)app_clkdiv(app);
}

size_t app_screen_samples(const app_t *app) {
    double s = (double)app_sample_rate_hz(app) * SCREEN_DIVS * (double)app_timebase_ns(app) * 1e-9;
    size_t n = (size_t)(s + 0.5);
    return n < 2u ? 2u : n;
}

size_t app_capture_samples(const app_t *app, size_t max_samples) {
    size_t n = 4u * app_screen_samples(app);
    if (n < 512u) {
        n = 512u;
    }
    return n > max_samples ? max_samples : n;
}

/* ---- buttons --------------------------------------------------------------------------------- */

void buttons_init(buttons_t *b) {
    if (b) {
        memset(b, 0, sizeof *b);
    }
}

size_t buttons_update(buttons_t *b, uint8_t pressed_mask, uint32_t now_ms, uint8_t *events, size_t max_events) {
    size_t n = 0u;
    if (!b) {
        return 0u;
    }
    for (uint8_t i = 0u; i < BTN_COUNT; ++i) {
        uint8_t bit = (uint8_t)(1u << i);
        if ((pressed_mask & bit) != (b->raw & bit)) {
            b->raw = (uint8_t)((b->raw & ~bit) | (pressed_mask & bit));
            b->t_change[i] = now_ms;
        }
        btn_event_t ev = BTN_EV_NONE;
        if ((b->raw & bit) != (b->stable & bit) && now_ms - b->t_change[i] >= BTN_DEBOUNCE_MS) {
            b->stable = (uint8_t)((b->stable & ~bit) | (b->raw & bit));
            if (b->stable & bit) {
                b->t_press[i] = now_ms;
                b->long_fired[i] = false;
            } else if (!b->long_fired[i]) {
                ev = BTN_EV_SHORT;
            }
        } else if (b->stable & bit) {
            if (!b->long_fired[i] && now_ms - b->t_press[i] >= BTN_LONG_MS) {
                b->long_fired[i] = true;
                b->t_repeat[i] = now_ms;
                ev = BTN_EV_LONG;
            } else if (b->long_fired[i] && now_ms - b->t_repeat[i] >= BTN_REPEAT_MS) {
                b->t_repeat[i] = now_ms;
                ev = BTN_EV_REPEAT;
            }
        }
        if (ev != BTN_EV_NONE && events && n < max_events) {
            events[n++] = (uint8_t)((i << 4) | (uint8_t)ev);
        }
    }
    return n;
}

/* ---- METER: averaging and its own window ------------------------------------------------------ */

#define METER_TB_MAX 15u   /* 10 ms/div: the longest window METER picks by itself (0.4 s of signal) */

static void meter_reset(app_t *app) {
    for (int c = 0; c < 2; ++c) {
        meter_avg_t *m = &app->mavg[c];
        m->dc = m->vrms = m->vpp = m->freq = m->t_high = m->t_low = m->duty = NAN;
        for (int k = 0; k < 6; ++k) {
            m->pend[k] = NAN;
        }
    }
}

/* One step of the average: a = dt / (tau + dt). A change beyond 15 % (and beyond `floor`, the reading's own
 * noise) is a new value, not noise: it is followed at once, as a bench meter does, once a second reading in a
 * row agrees with it (`pend` holds the first). A lone odd reading is dropped. */
static float smooth(float avg, float x, float a, float floor, float *pend) {
    if (!isfinite(avg) || !isfinite(x) || x == 0.0f || avg == 0.0f) {
        *pend = NAN;
        return x;
    }
    float d = fabsf(x - avg);
    if (d > floor && d > 0.15f * fabsf(avg)) {
        if (isfinite(*pend) && fabsf(x - *pend) <= floor + 0.15f * fabsf(x)) {
            *pend = NAN;
            return x;
        }
        *pend = x;
        return avg;
    }
    *pend = NAN;
    return avg + a * (x - avg);
}

static float meter_alpha(float dt) {
    return dt / (APP_METER_TAU_S + dt);
}

const meter_avg_t *app_meter_avg(const app_t *app, int ch) {
    return app ? &app->mavg[ch & 1] : NULL;
}

/* ---- state ----------------------------------------------------------------------------------- */

void app_init(app_t *app) {
    if (!app) {
        return;
    }
    memset(app, 0, sizeof *app);
    app->mode = APP_MODE_DUAL;
    app->tb = TB_DEFAULT;
    app->run = true;
    app->auto_range = true;
    app->range[0] = AFE_RANGE_10X;   /* start on the +-25 V range until the first capture */
    app->range[1] = AFE_RANGE_10X;
    app->trig_level = 128u;
    app->trig_src = 0u;
    app->trig_slope = TRIG_RISING;
    app->logic_thr_mv = logic_family_default_mv(LOGIC_FAMILY_CMOS33);
    afe_cal_init_default(&app->cal[0]);
    afe_cal_init_default(&app->cal[1]);
    app->sample_rate_hz = app_sample_rate_hz(app);
    app->win_len = app_screen_samples(app);
    app->scope_tb = TB_DEFAULT;
    meter_reset(app);
}

static bool scope_mode(app_mode_t m) {
    return m == APP_MODE_DUAL || m == APP_MODE_CH1 || m == APP_MODE_CH2;
}

/* ---- DECODE mode: the buses UP / DOWN step through ------------------------------------------- */

typedef struct {
    uint8_t proto, src;
    float rate, data;       /* rate 0: UART auto-baud */
    const char *name;
} dec_preset_t;

static const dec_preset_t DEC_PRESETS[] = {
    {DEC_PROTO_UART, DEC_SRC_CH1, 0.0f, 0.0f, "UART CH1 auto"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 9600.0f, 0.0f, "UART CH1 9600"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 19200.0f, 0.0f, "UART CH1 19200"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 38400.0f, 0.0f, "UART CH1 38400"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 57600.0f, 0.0f, "UART CH1 57600"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 115200.0f, 0.0f, "UART CH1 115200"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 230400.0f, 0.0f, "UART CH1 230400"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 460800.0f, 0.0f, "UART CH1 460800"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 921600.0f, 0.0f, "UART CH1 921600"},
    {DEC_PROTO_UART, DEC_SRC_CH1, 1e6f, 0.0f, "UART CH1 1M"},
    {DEC_PROTO_UART, DEC_SRC_CH2, 0.0f, 0.0f, "UART CH2 auto"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 125e3f, 0.0f, "CAN 125k"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 250e3f, 0.0f, "CAN 250k"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 500e3f, 0.0f, "CAN 500k"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 1e6f, 0.0f, "CAN 1M"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 500e3f, 2e6f, "CAN FD 500k/2M"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 500e3f, 5e6f, "CAN FD 500k/5M"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 1e6f, 5e6f, "CAN FD 1M/5M"},
    {DEC_PROTO_CAN, DEC_SRC_DIFF, 1e6f, 8e6f, "CAN FD 1M/8M"},
};
#define DEC_PRESET_COUNT ((int)(sizeof DEC_PRESETS / sizeof DEC_PRESETS[0]))
#define AUTO_LISTEN_BAUD 1e6f   /* auto-baud listens at 1 Mbaud's sample rate (8.3 MS/s at 150 MHz, live) */
#define AUTO_EDGES       40u    /* edges to see before picking a rate */

static const float STD_BAUD[] = {300.0f, 1200.0f, 2400.0f, 4800.0f, 9600.0f, 14400.0f, 19200.0f, 38400.0f, 57600.0f,
                                 76800.0f, 115200.0f, 230400.0f, 250000.0f, 460800.0f, 500000.0f, 921600.0f, 1e6f,
                                 1.5e6f, 2e6f};

size_t app_decode_preset_count(void) {
    return (size_t)DEC_PRESET_COUNT;
}

const char *app_decode_preset_name(int i) {
    return (i >= 0 && i < DEC_PRESET_COUNT) ? DEC_PRESETS[i].name : "";
}

static void decode_begin(app_t *app, const dec_t *plan) {
    if (plan->src == DEC_SRC_DIFF && app->range[0] != app->range[1]) {
        /* CH1 - CH2 subtracts codes, so both channels need the same range: +-5 V unless either channel's last
         * capture went past 4.5 V */
        float peak = 0.0f;
        for (int c = 0; c < 2; ++c) {
            peak = fmaxf(peak, fmaxf(fabsf(app->meas[c].vmin), fabsf(app->meas[c].vmax)));
        }
        app->range[0] = app->range[1] = peak > 4.5f ? AFE_RANGE_10X : AFE_RANGE_1X;
    }
    app->decode_plan = *plan;
    app->decode_stop = false;
    app->decode_req = true;
    app->dec_hold = false;
}

static void decode_halt(app_t *app) {
    if (app->decoding || app->decode_req) {
        app->decode_stop = true;
        app->decode_req = true;
    }
    app->dec_auto = false;
}

static void decode_start_preset(app_t *app) {
    if (app->dec_preset < 0 || app->dec_preset >= DEC_PRESET_COUNT) {
        app->dec_preset = 0;
    }
    const dec_preset_t *p = &DEC_PRESETS[app->dec_preset];
    bool aut = p->proto == DEC_PROTO_UART && !(p->rate > 0.0f);
    dec_t plan;
    if (!dec_plan(&plan, p->proto, p->src, aut ? AUTO_LISTEN_BAUD : p->rate, p->data, APP_ADC_MAX_HZ)) {
        return;
    }
    plan.listen = aut;
    app->dec_auto = aut;
    app_decode_text(app, "\n-- ");
    app_decode_text(app, p->name);
    app_decode_text(app, aut ? " (listening)\n" : "\n");
    decode_begin(app, &plan);
}

app_mode_t app_view(const app_t *app) {
    if (!app) {
        return APP_MODE_DUAL;
    }
    return app->mode == APP_MODE_AI ? app->ai_view : app->mode;
}

/* What a change of view brings: leaving DECODE stops it; METER picks its own window and gives the scope's
 * timebase back on leaving. */
static void view_change(app_t *app, app_mode_t was, app_mode_t now) {
    if (was == now) {
        return;
    }
    if (was == APP_MODE_DECODE) {
        decode_halt(app);
    }
    if (was == APP_MODE_METER) {
        app->tb = app->scope_tb;
    } else if (now == APP_MODE_METER) {
        app->scope_tb = app->tb;
        meter_reset(app);
        app->tb = 0u;                     /* the window search starts at the fastest rate */
        app->meter_search = true;
    }
    if (now == APP_MODE_CH2) {
        app->trig_src = 1u;
    } else if (now == APP_MODE_CH1) {
        app->trig_src = 0u;
    }
}

static void ai_set_view(app_t *app, app_mode_t v) {
    app_mode_t was = app_view(app);
    app->ai_view = v;
    view_change(app, was, app_view(app));
}

/* A new question for the computer: a fresh capture of both channels goes out as an AIASK snapshot. */
static void ai_ask(app_t *app) {
    ai_set_view(app, APP_MODE_DUAL);
    app->ai_state = AI_ASKING;
    app->ai_req = true;
    app->ai_ask_ms = 0u;
    app->ai_page = 1u;
    app->run = true;
}

/* Mode changes go through here: entering DECODE starts the bus last picked, entering AI asks the computer. */
static void set_mode(app_t *app, app_mode_t m) {
    app_mode_t was = app->mode, was_view = app_view(app);
    app->mode = m;
    if (m == APP_MODE_AI && was != APP_MODE_AI) {
        app->ai_view = APP_MODE_DUAL;
    }
    view_change(app, was_view, app_view(app));
    if (m == APP_MODE_DECODE && was != APP_MODE_DECODE && !app->streaming && !app->deep_busy) {
        decode_start_preset(app);
    }
    if (m == APP_MODE_AI && was != APP_MODE_AI) {
        ai_ask(app);
    }
}

void app_ai_tick(app_t *app, uint32_t now_ms) {
    if (!app || app->mode != APP_MODE_AI || (app->ai_state != AI_ASKING && app->ai_state != AI_THINKING) ||
        app->ai_req) {
        return;
    }
    if (!app->ai_ask_ms) {
        app->ai_ask_ms = now_ms ? now_ms : 1u;   /* the snapshot has gone out: start counting */
    } else if (now_ms - app->ai_ask_ms > (app->ai_state == AI_THINKING ? 120000u : APP_AI_TIMEOUT_MS)) {
        app->ai_state = AI_NO_ANSWER;
    }
}

void app_decode_tick(app_t *app) {
    if (!app || !app->decoding || !app->dec_auto || app->decode_req) {
        return;
    }
    const dec_t *d = &app->decode_plan;
    float seen = dec_seen_rate(d);
    if (d->edges < AUTO_EDGES || !(seen > 0.0f)) {
        return;
    }
    float baud = seen;
    for (size_t i = 0u; i < sizeof STD_BAUD / sizeof STD_BAUD[0]; ++i) {
        float r = seen / STD_BAUD[i];
        if (r > 0.94f && r < 1.06f) {
            baud = STD_BAUD[i];
            break;
        }
    }
    dec_t plan;
    if (!dec_plan(&plan, DEC_PROTO_UART, d->src, baud, 0.0f, APP_ADC_MAX_HZ)) {
        return;
    }
    char buf[40];
    snprintf(buf, sizeof buf, "-- %.0f baud\n", (double)baud);
    app_decode_text(app, buf);
    app->dec_auto = false;
    decode_begin(app, &plan);
}

void app_button_event(app_t *app, uint8_t button, btn_event_t ev) {
    if (!app || ev == BTN_EV_NONE) {
        return;
    }
    if (app->streaming) {   /* any button stops a USB stream */
        if (ev == BTN_EV_SHORT || ev == BTN_EV_LONG) {
            app->stream_want_hz = 0.0f;
            app->stream_req = true;
        }
        return;
    }
    if (app->mode == APP_MODE_AI) {
        if (ev != BTN_EV_SHORT) {
            return;
        }
        if (button == BTN_MODE) {
            set_mode(app, APP_MODE_DUAL);            /* AI is the last mode */
        } else if (button == BTN_ASK) {
            ai_ask(app);                             /* look again */
        } else {
            app->ai_page ^= 1u;                      /* UP / DOWN: the view or the explanation */
        }
        return;
    }
    if (app->mode == APP_MODE_DECODE) {
        if (ev != BTN_EV_SHORT) {
            return;
        }
        if (button == BTN_MODE) {
            set_mode(app, APP_MODE_AI);
        } else if (button == BTN_ASK) {              /* hold / go on */
            if (app->decoding && !app->decode_stop) {
                decode_halt(app);
                app->dec_hold = true;
            } else {
                decode_start_preset(app);
            }
        } else if (button == BTN_UP || button == BTN_DOWN) {
            int n = DEC_PRESET_COUNT;
            if (app->dec_preset < 0) {   /* from a decode the host set: the first bus, or the last */
                app->dec_preset = (int8_t)(button == BTN_UP ? 0 : n - 1);
            } else {
                app->dec_preset = (int8_t)((app->dec_preset + (button == BTN_UP ? 1 : n - 1)) % n);
            }
            decode_start_preset(app);
        }
        return;
    }
    if (app->decoding) {    /* a decode the host started in another mode: any button stops it */
        if (ev == BTN_EV_SHORT || ev == BTN_EV_LONG) {
            decode_halt(app);
        }
        return;
    }
    switch (button) {
    case BTN_MODE:
        if (ev == BTN_EV_SHORT) {
            set_mode(app, (app_mode_t)((app->mode + 1) % APP_MODE_COUNT));
        } else if (ev == BTN_EV_LONG && scope_mode(app->mode)) {
            /* cycle CH1 rising -> CH1 falling -> CH2 rising -> CH2 falling */
            if (app->trig_slope == TRIG_RISING) {
                app->trig_slope = TRIG_FALLING;
            } else {
                app->trig_slope = TRIG_RISING;
                app->trig_src = (uint8_t)(app->trig_src ^ 1u);
            }
        }
        break;
    case BTN_UP:
    case BTN_DOWN: {
        bool up = (button == BTN_UP);
        if (app->mode == APP_MODE_METER) {   /* the meter sets its own window: UP / DOWN turn the page */
            if (ev == BTN_EV_SHORT) {
                app->meter_page = (uint8_t)((app->meter_page + 1u) % APP_METER_PAGES);
            }
            break;
        }
        if (ev == BTN_EV_SHORT) {
            if (up && app->tb + 1u < TB_COUNT) {
                ++app->tb;
            } else if (!up && app->tb > 0u) {
                --app->tb;
            }
        } else if (scope_mode(app->mode)) {   /* held: move the trigger level */
            int lvl = (int)app->trig_level + (up ? 4 : -4);
            app->trig_level = (uint16_t)(lvl < 0 ? 0 : (lvl > (int)SCOPE_CODE_MAX ? (int)SCOPE_CODE_MAX : lvl));
        }
        break;
    }
    case BTN_ASK:
        if (ev == BTN_EV_SHORT) {
            app->run = !app->run;
        } else if (ev == BTN_EV_LONG && scope_mode(app->mode)) {   /* the snapshot carries scope samples */
            app->ask_pending = true;
        }
        break;
    default:
        break;
    }
}

/* ---- processing ------------------------------------------------------------------------------ */

static void range_scale(const app_t *app, int ch, afe_range_t r, float *code_scale, float *zero_code) {
    const afe_cal_t *cal = &app->cal[ch & 1];
    float gain = (r == AFE_RANGE_10X) ? cal->gain_10x : cal->gain_1x;
    float offs = (r == AFE_RANGE_10X) ? cal->offset_10x_v : cal->offset_1x_v;
    *code_scale = gain * 1.024f / 256.0f;        /* 1.024 V ADC span over 256 codes */
    *zero_code = 128.0f - offs / *code_scale;
}

/* After a METER capture of `window` seconds: average the readings, then pick the next window.
 *
 * The window that fits holds 6 to 60 periods of the faster channel. To find it the meter starts at the
 * fastest rate and lengthens the window step by step: a frequency only counts with 20 samples or more per
 * period, so a slow sample rate can never pass an alias off as the signal (searching down from the longest
 * window could). DC or a quiet input ends at the longest window. While searching, the readings shown stay as
 * they were. */
static void meter_update(app_t *app, float window) {
    float fast = 0.0f;
    bool swing = false;
    bool real[2];
    for (int c = 0; c < 2; ++c) {
        const scope_meas_t *s = &app->meas[c];
        float scale, zero;
        range_scale(app, c, app->range[c], &scale, &zero);
        bool big = s->vpp / scale >= 16.0f;   /* well above the noise */
        real[c] = big && s->freq_hz > 0.0f && s->freq_hz <= app->sample_rate_hz / 20.0f;
        swing = swing || big;
        if (real[c]) {
            fast = fmaxf(fast, s->freq_hz);
        }
    }
    float periods = fast * window;
    if (!app->meter_search) {   /* a window that fits: average this capture */
        float a = meter_alpha(window + 0.03f);   /* plus about 30 ms to draw and start the next capture */
        float t_floor = 1.5f / app->sample_rate_hz;
        for (int c = 0; c < 2; ++c) {
            const scope_meas_t *s = &app->meas[c];
            meter_avg_t *m = &app->mavg[c];
            float scale, zero;
            range_scale(app, c, app->range[c], &scale, &zero);
            m->vrms = smooth(m->vrms, s->vrms_ac, a, 3.0f * scale, &m->pend[1]);
            m->vpp = smooth(m->vpp, s->vpp, a, 3.0f * scale, &m->pend[2]);
            m->freq = smooth(m->freq, real[c] ? s->freq_hz : 0.0f, a, 0.0f, &m->pend[3]);
            m->t_high = smooth(m->t_high, real[c] ? s->t_high_s : 0.0f, a, t_floor, &m->pend[4]);
            m->t_low = smooth(m->t_low, real[c] ? s->t_low_s : 0.0f, a, t_floor, &m->pend[5]);
            m->duty = (m->t_high > 0.0f && m->t_low > 0.0f) ? m->t_high / (m->t_high + m->t_low) : 0.0f;
        }
    }
    bool longest = app->tb >= METER_TB_MAX;
    bool fits = fast > 0.0f && (periods >= 6.0f || longest);   /* below 15 Hz the longest window has to do */
    if (app->meter_search) {
        if (fits || longest) {
            app->meter_search = false;
            if (periods > 60.0f && app->tb > 0u) {
                --app->tb;
            }
        } else {
            ++app->tb;
        }
    } else if (fast > 0.0f && periods > 60.0f && app->tb > 0u) {
        --app->tb;                        /* faster signal: shorter window (a faster rate cannot alias) */
    } else if ((fast > 0.0f && !fits) || (fast == 0.0f && swing) || (fast == 0.0f && !swing && !longest)) {
        app->tb = 0u;                     /* lost it, or it went quiet: search again from the fastest rate */
        app->meter_search = true;
    }
}

void app_process_scope(app_t *app, const uint16_t *ch_a, const uint16_t *ch_b, size_t n) {
    if (!app) {
        return;
    }
    const uint16_t *ch[2] = {ch_a, ch_b};
    app->sample_rate_hz = app_sample_rate_hz(app);
    for (int c = 0; c < 2; ++c) {
        float scale, zero;
        range_scale(app, c, app->range[c], &scale, &zero);
        scope_measure_buffer(ch[c], ch[c] ? n : 0u, app->sample_rate_hz, scale, zero, app->trig_slope, &app->meas[c]);
    }
    if (app->cal_pending && ch_a && ch_b && n > 0u) {
        /* Inputs shorted: what each channel still reads is its own offset. It is converted to ADC codes (it
         * comes from the gain stage and the ADC, after the range switch) and applied to both of that
         * channel's ranges. */
        for (int c = 0; c < 2; ++c) {
            float scale, zero, s1, s10, z;
            range_scale(app, c, app->range[c], &scale, &zero);
            float d_code = app->meas[c].vavg / scale;
            range_scale(app, c, AFE_RANGE_1X, &s1, &z);
            range_scale(app, c, AFE_RANGE_10X, &s10, &z);
            app->cal[c].offset_1x_v -= d_code * s1;
            app->cal[c].offset_10x_v -= d_code * s10;
        }
        app->cal_pending = false;
        app->cal_changed = true;
        for (int c = 0; c < 2; ++c) {
            float scale, zero;
            range_scale(app, c, app->range[c], &scale, &zero);
            scope_measure_buffer(ch[c], n, app->sample_rate_hz, scale, zero, app->trig_slope, &app->meas[c]);
        }
    }
    if (app_peak_factor(app) > 0u) {
        /* Peak detect: when most min/max pairs span the full swing, the signal is faster than a slot and
         * the zero crossings of the envelope say nothing about its frequency. */
        for (int c = 0; c < 2; ++c) {
            if (!ch[c] || n < 4u) {
                continue;
            }
            uint16_t lo = SCOPE_CODE_MAX, hi = 0u;
            for (size_t i = 0u; i < n; ++i) {
                lo = ch[c][i] < lo ? ch[c][i] : lo;
                hi = ch[c][i] > hi ? ch[c][i] : hi;
            }
            size_t full = 0u;
            for (size_t i = 0u; i + 1u < n; i += 2u) {
                int d = (int)ch[c][i + 1u] - (int)ch[c][i];
                if ((d < 0 ? -d : d) * 2 > (int)(hi - lo)) {
                    ++full;
                }
            }
            if (full * 4u > n / 2u) {
                app->meas[c].freq_hz = 0.0f;
            }
        }
    }
    if (app->auto_range) {
        for (int c = 0; c < 2; ++c) {
            bool otr = false;
            for (size_t i = 0u; ch[c] && i < n; ++i) {
                if (ch[c][i] == 0u || ch[c][i] >= SCOPE_CODE_MAX) {
                    otr = true;
                    break;
                }
            }
            float peak = fmaxf(fabsf(app->meas[c].vmin), fabsf(app->meas[c].vmax));
            app->range[c] = afe_autorange_select(app->range[c], peak, otr);
        }
    }

    size_t span = app_screen_samples(app);
    size_t pre = span / 4u;
    const uint16_t *src = ch[app->trig_src & 1u];
    app->triggered = false;
    app->win_start = 0u;
    if (src && n > span) {
        bool found = false;
        size_t idx = scope_find_trigger(src, n - (span - pre), app->trig_level, 3u, app->trig_slope, pre, &found);
        if (found) {
            app->triggered = true;
            app->win_start = idx - pre;
        }
    }
    app->win_len = span < n ? span : n;
    if (app_view(app) == APP_MODE_METER && n > 0u) {
        meter_update(app, (float)n / app->sample_rate_hz);
    }
}

void app_process_logic(app_t *app, const uint8_t *nibbles, size_t n) {
    if (!app) {
        return;
    }
    app->sample_rate_hz = app_sample_rate_hz(app);
    for (uint8_t c = 0u; c < 4u; ++c) {
        app->pod_edges[c] = logic_count_pod_edges(nibbles, n, c);
        app->pod_level[c] = (nibbles && n > 0u) ? (uint8_t)((nibbles[n - 1u] >> c) & 1u) : 0u;
        app->pod_freq_hz[c] = 0.0f;
        /* frequency from the rising edges: (count - 1) periods between the first and the last one */
        size_t first = 0u, last = 0u, rises = 0u;
        for (size_t i = 1u; nibbles && i < n; ++i) {
            if (((nibbles[i] >> c) & 1u) && !((nibbles[i - 1u] >> c) & 1u)) {
                if (rises++ == 0u) {
                    first = i;
                }
                last = i;
            }
        }
        if (rises >= 2u && last > first) {
            app->pod_freq_hz[c] = (float)(rises - 1u) * app->sample_rate_hz / (float)(last - first);
        }
    }
    size_t span = app_screen_samples(app);
    app->win_start = 0u;
    app->win_len = span < n ? span : n;
    app->triggered = false;
}

void app_stream_scale(const app_t *app, int ch, float *lsb_v, float *zero_code) {
    float scale = 0.0f, zero = 128.0f;
    if (app) {
        range_scale(app, ch, app->range[ch & 1], &scale, &zero);
    }
    if (lsb_v) {
        *lsb_v = scale;
    }
    if (zero_code) {
        *zero_code = zero;
    }
}

void app_set_dc(app_t *app, uint16_t raw_ch1, uint16_t raw_ch2, uint16_t raw_vbus) {
    if (!app) {
        return;
    }
    app->dc_v[0] = afe_dc_sense_to_volts(&app->cal[0], app->range[0], raw_ch1);
    app->dc_v[1] = afe_dc_sense_to_volts(&app->cal[1], app->range[1], raw_ch2);
    for (int c = 0; c < 2; ++c) {   /* the main loop reads it every 100 ms */
        app->mavg[c].dc = smooth(app->mavg[c].dc, app->dc_v[c], meter_alpha(0.1f), 0.02f, &app->mavg[c].pend[0]);
    }
    app->vbus_v = (float)raw_vbus / 4096.0f * app->cal[0].vref_v * 2.0f;   /* R17/R18 100k:100k */
}

/* ---- text ------------------------------------------------------------------------------------ */

size_t app_format_eng(float value, const char *unit, char *out, size_t max_len) {
    static const struct { float lim; float mul; const char *pre; } P[] = {
        {1e-6f, 1e9f, "n"}, {1e-3f, 1e6f, "\x7f"}, {1.0f, 1e3f, "m"}, {1e3f, 1.0f, ""}, {1e6f, 1e-3f, "k"},
        {3.4e38f, 1e-6f, "M"},
    };
    if (!out || max_len == 0u) {
        return 0u;
    }
    if (!unit) {
        unit = "";
    }
    float a = fabsf(value);
    if (a < 1e-9f || !isfinite(value)) {
        return (size_t)snprintf(out, max_len, "0%s", unit);
    }
    size_t k = 0u;
    while (k + 1u < sizeof P / sizeof P[0] && a >= P[k].lim) {
        ++k;
    }
    float x = value * P[k].mul;
    float ax = fabsf(x);
    const char *fmt = (ax < 9.995f) ? "%.2f%s%s" : (ax < 99.95f) ? "%.1f%s%s" : "%.0f%s%s";
    return (size_t)snprintf(out, max_len, fmt, (double)x, P[k].pre, unit);
}

size_t app_format_meas(const app_t *app, char *out, size_t max_len) {
    if (!app || !out || max_len == 0u) {
        return 0u;
    }
    size_t len = 0u;
    out[0] = '\0';
    for (int c = 0; c < 2 && len < max_len; ++c) {
        const scope_meas_t *m = &app->meas[c];
        int w = snprintf(out + len, max_len - len,
                         "%sCH%d VPP=%.3f VMIN=%.3f VMAX=%.3f VAVG=%.3f F=%.1f RANGE=%s DC=%.3f VRMS=%.4f TH=%.4g TL=%.4g DUTY=%.3f",
                         c ? ";" : "", c + 1, (double)m->vpp, (double)m->vmin, (double)m->vmax, (double)m->vavg,
                         (double)m->freq_hz, app->range[c] == AFE_RANGE_10X ? "10X" : "1X", (double)app->dc_v[c],
                         (double)m->vrms_ac, (double)m->t_high_s, (double)m->t_low_s, (double)m->duty);
        if (w < 0) {
            break;
        }
        len += (size_t)w;
    }
    if (len < max_len) {
        int w = snprintf(out + len, max_len - len, ";FS=%.0f;TB=%lu;TRIG=%s;OVR=%s", (double)app->sample_rate_hz,
                         (unsigned long)app_timebase_ns(app), app->triggered ? "YES" : "NO",
                         app->overrun ? "YES" : "NO");
        if (w > 0) {
            len += (size_t)w;
        }
    }
    return len < max_len ? len : max_len - 1u;
}

void app_decode_text(app_t *app, const char *text) {
    if (!app || !text) {
        return;
    }
    for (; *text; ++text) {
        bool wrap = app->dec_log_col >= APP_DEC_COLS;
        if (*text == '\n' || wrap) {
            app->dec_log_line = (uint8_t)((app->dec_log_line + 1u) % APP_DEC_LINES);
            app->dec_log_col = 0u;
            memset(app->dec_log[app->dec_log_line], 0, sizeof app->dec_log[0]);
            if (*text == '\n') {
                continue;
            }
        }
        app->dec_log[app->dec_log_line][app->dec_log_col++] = *text;
    }
}

static void ai_add_line(app_t *app, const char *text) {
    size_t n = strlen(text);
    do {   /* long lines wrap */
        if (app->ai_nlines >= APP_AI_LINES) {
            return;
        }
        size_t k = n > APP_DEC_COLS ? APP_DEC_COLS : n;
        memcpy(app->ai_lines[app->ai_nlines], text, k);
        app->ai_lines[app->ai_nlines][k] = '\0';
        ++app->ai_nlines;
        text += k;
        n -= k;
    } while (n > 0u);
}

/* AI CLEAR | AI TITLE text | AI LINE text | AI WAIT | AI VIEW n [page] | AI FAIL | AI ASK | AI?
 * The computer's answer to an AIASK snapshot: what to say, then the view to show (n = MODE number 0..5). */
static int ai_command(app_t *app, const char *arg, char *reply, size_t max_len) {
    while (*arg == ' ') {
        ++arg;
    }
    if (*arg == '?') {
        return snprintf(reply, max_len, "AI STATE=%u VIEW=%u PAGE=%u LINES=%u", (unsigned)app->ai_state,
                        (unsigned)app->ai_view, (unsigned)app->ai_page, (unsigned)app->ai_nlines);
    }
    if (!strncmp(arg, "CLEAR", 5)) {
        app->ai_title[0] = '\0';
        app->ai_nlines = 0u;
    } else if (!strncmp(arg, "TITLE ", 6)) {
        snprintf(app->ai_title, sizeof app->ai_title, "%s", arg + 6);
    } else if (!strncmp(arg, "LINE", 4)) {
        ai_add_line(app, arg[4] == ' ' ? arg + 5 : "");
    } else if (!strncmp(arg, "WAIT", 4)) {
        app->ai_state = AI_THINKING;
        app->ai_ask_ms = 0u;
    } else if (!strncmp(arg, "FAIL", 4)) {
        app->ai_state = AI_NO_ANSWER;
        app->ai_page = 1u;
    } else if (!strncmp(arg, "ASK", 3)) {
        if (app->mode != APP_MODE_AI) {
            set_mode(app, APP_MODE_AI);
        } else {
            ai_ask(app);
        }
    } else if (!strncmp(arg, "VIEW ", 5)) {
        char *end = NULL;
        long v = strtol(arg + 5, &end, 10);
        long page = (end && *end) ? strtol(end, NULL, 10) : 0;
        if (v < 0 || v >= (long)APP_MODE_AI) {
            return snprintf(reply, max_len, "ERR");
        }
        if (app->mode != APP_MODE_AI) {   /* the host may show a view without being asked */
            app->ai_view = app_view(app);
            app->mode = APP_MODE_AI;
        }
        ai_set_view(app, (app_mode_t)v);
        if (v == APP_MODE_METER) {
            app->meter_page = (uint8_t)(page == 1 ? APP_METER_TIMING : APP_METER_VOLTS);
        }
        app->ai_state = AI_SHOWN;
        app->ai_page = 0u;
        app->ai_req = false;
    } else {
        return snprintf(reply, max_len, "ERR");
    }
    return snprintf(reply, max_len, "OK");
}

size_t app_usb_command(app_t *app, const char *line, char *reply, size_t max_len) {
    if (!app || !reply || max_len == 0u) {
        return 0u;
    }
    if (line) {
        const char *l = line;
        while (*l == ' ') {
            ++l;
        }
        if ((l[0] == 'A' || l[0] == 'a') && (l[1] == 'I' || l[1] == 'i') && (l[2] == ' ' || l[2] == '?')) {
            int w = ai_command(app, l + 2, reply, max_len);
            return w < 0 ? 0u : ((size_t)w < max_len ? (size_t)w : max_len - 1u);
        }
    }
    usb_cmd_t cmd = usb_parse_command(line);
    int w = -1;
    if (!cmd.valid) {
        w = snprintf(reply, max_len, "ERR");
    } else {
        switch (cmd.kind) {
        case USB_CMD_IDN:
            w = snprintf(reply, max_len, "ProbePen-AI,RP2354B+AD9288,%s", APP_FW_VERSION);
            break;
        case USB_CMD_MODE:
            if (cmd.arg_i >= 0 && cmd.arg_i < (int32_t)APP_MODE_COUNT) {
                set_mode(app, (app_mode_t)cmd.arg_i);
                w = snprintf(reply, max_len, "OK");
            } else {
                w = snprintf(reply, max_len, "ERR");
            }
            break;
        case USB_CMD_GAIN:
            if (cmd.arg_i == 0) {
                app->auto_range = true;
            } else {
                app->auto_range = false;
                app->range[0] = app->range[1] = (cmd.arg_i == 10) ? AFE_RANGE_10X : AFE_RANGE_1X;
            }
            w = snprintf(reply, max_len, "OK");
            break;
        case USB_CMD_THR:
            app->logic_thr_mv = (uint32_t)cmd.arg_i;
            w = snprintf(reply, max_len, "OK");
            break;
        case USB_CMD_CAL:      /* needs a scope capture: refused in LOGIC and METER */
            app->cal_pending = scope_mode(app_view(app));
            w = snprintf(reply, max_len, app->cal_pending ? "OK" : "ERR");
            break;
        case USB_CMD_MEAS:
            return app_format_meas(app, reply, max_len);
        case USB_CMD_TRIG:
            app->trig_level = (uint16_t)cmd.arg_i;
            w = snprintf(reply, max_len, "OK");
            break;
        case USB_CMD_CAPTURE:
            if (scope_mode(app_view(app))) {
                app->capture_req = (uint16_t)cmd.arg_i;
                w = snprintf(reply, max_len, "OK %ld", (long)cmd.arg_i);
            } else {
                w = snprintf(reply, max_len, "ERR");
            }
            break;
        case USB_CMD_TB:
            if (cmd.arg_i >= 0 && (size_t)cmd.arg_i < TB_COUNT) {
                app->tb = (uint8_t)cmd.arg_i;
                w = snprintf(reply, max_len, "OK %lu", (unsigned long)app_timebase_ns(app));
            } else {
                w = snprintf(reply, max_len, "ERR");
            }
            break;
        case USB_CMD_STREAM:
            if (app->decoding) {
                w = snprintf(reply, max_len, "ERR");
                break;
            }
            if (cmd.arg_f <= 0.0f) {
                app->stream_want_hz = 0.0f;
                app->stream_req = true;
                w = snprintf(reply, max_len, "OK");
                break;
            }
            {
                uint8_t flags = (uint8_t)((app->range[0] == AFE_RANGE_10X ? STREAM_FLAG_CH1_10X : 0u) |
                                          (app->range[1] == AFE_RANGE_10X ? STREAM_FLAG_CH2_10X : 0u));
                if (!stream_plan(&app->stream_plan, cmd.arg_f, (uint8_t)cmd.arg_i, APP_ADC_MAX_HZ, flags)) {
                    w = snprintf(reply, max_len, "ERR");
                    break;
                }
                float l1, z1, l2, z2;
                app_stream_scale(app, 0, &l1, &z1);
                app_stream_scale(app, 1, &l2, &z2);
                app->stream_want_hz = cmd.arg_f;
                app->stream_mask = (uint8_t)cmd.arg_i;
                app->stream_req = true;
                w = snprintf(reply, max_len, "OK RATE=%.3f RAW=%.1f DIV=%lu AVG=%lu CH=%d BPS=%.0f LSB1=%.5f ZERO1=%.2f LSB2=%.5f ZERO2=%.2f",
                             (double)app->stream_plan.rate_hz, (double)app->stream_plan.raw_hz,
                             (unsigned long)app->stream_plan.clkdiv, (unsigned long)app->stream_plan.avg,
                             (int)cmd.arg_i, (double)stream_bytes_per_s(&app->stream_plan),
                             (double)l1, (double)z1, (double)l2, (double)z2);
            }
            break;
        case USB_CMD_DEEP: {
            uint32_t n, k;
            float rate;
            if (app->streaming || app->deep_busy || app->decoding ||
                !deep_plan((uint32_t)cmd.arg_i, (uint8_t)cmd.arg_i2, cmd.arg_f > 0.0f ? cmd.arg_f : APP_ADC_MAX_HZ,
                           APP_ADC_MAX_HZ, &n, &k, &rate)) {
                w = snprintf(reply, max_len, "ERR");
                break;
            }
            float l1, z1, l2, z2;
            app_stream_scale(app, 0, &l1, &z1);
            app_stream_scale(app, 1, &l2, &z2);
            app->deep_n = n;
            app->deep_mask = (uint8_t)cmd.arg_i2;
            app->deep_clkdiv = k;
            app->deep_rate_hz = rate;
            app->deep_req = true;
            w = snprintf(reply, max_len, "OK N=%lu CH=%d RATE=%.1f DIV=%lu SECONDS=%.6f LSB1=%.5f ZERO1=%.2f LSB2=%.5f ZERO2=%.2f",
                         (unsigned long)n, (int)cmd.arg_i2, (double)rate, (unsigned long)k, (double)n / (double)rate,
                         (double)l1, (double)z1, (double)l2, (double)z2);
            break;
        }
        case USB_CMD_DECODE: {
            if (cmd.arg_i == 0) {
                decode_halt(app);
                app->dec_hold = true;
                w = snprintf(reply, max_len, "OK");
                break;
            }
            dec_t plan;
            if (app->streaming || app->deep_busy ||
                !dec_plan(&plan, (uint8_t)cmd.arg_i, (uint8_t)cmd.arg_i2, cmd.arg_f, cmd.arg_f2, APP_ADC_MAX_HZ)) {
                w = snprintf(reply, max_len, "ERR");
                break;
            }
            if (app->mode == APP_MODE_AI) {
                ai_set_view(app, APP_MODE_DECODE);   /* the AI picked a bus */
            } else {
                app->mode = APP_MODE_DECODE;   /* the pen shows it; UP / DOWN then step through its own buses */
            }
            app->dec_preset = -1;
            app->dec_auto = false;
            memset(app->dec_log, 0, sizeof app->dec_log);
            app->dec_log_line = 0u;
            app->dec_log_col = 0u;
            decode_begin(app, &plan);
            w = snprintf(reply, max_len, "OK PROTO=%s SRC=%d RATE=%.0f DATA=%.0f FS=%.1f DIV=%lu SPB=%.2f MODE=%s COVER=%.3f BURSTN=%lu",
                         plan.proto == DEC_PROTO_UART ? "UART" : "CAN", (int)plan.src, (double)plan.rate,
                         (double)plan.data_rate, (double)plan.fs, (unsigned long)plan.clkdiv, (double)plan.spb_data,
                         plan.burst ? "BURST" : "LIVE", (double)plan.coverage,
                         (unsigned long)(plan.burst ? plan.burst_n : 0u));
            break;
        }
        case USB_CMD_RUN:
            app->run = (cmd.arg_i != 0);
            w = snprintf(reply, max_len, "OK");
            break;
        default:
            w = snprintf(reply, max_len, "ERR");
            break;
        }
    }
    if (w < 0) {
        reply[0] = '\0';
        return 0u;
    }
    return (size_t)w < max_len ? (size_t)w : max_len - 1u;
}

/* ---- drawing --------------------------------------------------------------------------------- */

#define HDR_H   (LCD_GLYPH_H + 2)
#define FOOT_H  (2 * LCD_GLYPH_H + 3)
#define PLOT_Y0 HDR_H
#define PLOT_W  ((int)LCD_WIDTH)
#define PLOT_H  ((((int)LCD_HEIGHT - HDR_H - FOOT_H) / 10) * 10)
#define FOOT_Y  (PLOT_Y0 + PLOT_H + 2)

typedef struct {
    uint16_t bg, grid, axis, text, dim, ch[2], trig, hold, pod[4];
} palette_t;

static palette_t palette(void) {
    palette_t p;
    p.bg = lcd_rgb565(6, 8, 12);
    p.grid = lcd_rgb565(38, 44, 54);
    p.axis = lcd_rgb565(78, 88, 102);
    p.text = lcd_rgb565(225, 230, 235);
    p.dim = lcd_rgb565(130, 140, 152);
    p.ch[0] = lcd_rgb565(255, 214, 0);
    p.ch[1] = lcd_rgb565(0, 200, 255);
    p.trig = lcd_rgb565(255, 120, 0);
    p.hold = lcd_rgb565(255, 60, 60);
    p.pod[0] = lcd_rgb565(120, 255, 120);
    p.pod[1] = lcd_rgb565(255, 140, 220);
    p.pod[2] = lcd_rgb565(140, 170, 255);
    p.pod[3] = lcd_rgb565(255, 190, 110);
    return p;
}

static void draw_grid(uint16_t *fb, const palette_t *p) {
    for (int d = 0; d <= 10; ++d) {
        int x = (d * (PLOT_W - 1)) / 10;
        int y = PLOT_Y0 + (d * (PLOT_H - 1)) / 10;
        for (int yy = PLOT_Y0; yy < PLOT_Y0 + PLOT_H; yy += 2) {
            lcd_fb_pixel(fb, x, yy, d == 5 ? p->axis : p->grid);
        }
        for (int xx = 0; xx < PLOT_W; xx += 2) {
            lcd_fb_pixel(fb, xx, y, d == 5 ? p->axis : p->grid);
        }
    }
}

static void draw_trace(uint16_t *fb, const uint16_t *s, size_t n, uint16_t color) {
    uint8_t ymin[LCD_WIDTH];
    uint8_t ymax[LCD_WIDTH];
    if (!s || n == 0u) {
        return;
    }
    scope_decimate_min_max(s, n, ymin, ymax, (size_t)PLOT_W, (uint8_t)PLOT_H);
    for (int x = 0; x < PLOT_W; ++x) {
        int top = ymin[x], bot = ymax[x];
        if (x > 0) {
            if (top > ymax[x - 1]) {
                top = ymax[x - 1];
            }
            if (bot < ymin[x - 1]) {
                bot = ymin[x - 1];
            }
        }
        lcd_fb_vline(fb, x, PLOT_Y0 + top, PLOT_Y0 + bot, color);
    }
}

static int code_to_y(uint16_t code) {
    return PLOT_Y0 + (int)(((uint32_t)(SCOPE_CODE_MAX - (code > SCOPE_CODE_MAX ? SCOPE_CODE_MAX : code)) * (uint32_t)(PLOT_H - 1)) / SCOPE_CODE_MAX);
}

static void fmt_timebase(uint32_t ns, char *out, size_t len) {
    char v[16];
    app_format_eng((float)ns * 1e-9f, "s", v, sizeof v);
    snprintf(out, len, "%s/div", v);
}

static float volts_per_div(const app_t *app, int ch) {
    float gain = (app->range[ch] == AFE_RANGE_10X) ? app->cal[ch & 1].gain_10x : app->cal[ch & 1].gain_1x;
    return gain * 1.024f / 10.0f;   /* 1.024 V ADC span over 10 divisions: 1.06 V/div or 5.8 V/div */
}

static const char *mode_name(app_mode_t m) {
    static const char *const NAMES[APP_MODE_COUNT] = {"CH1+2", "CH1", "CH2", "LOGIC", "METER", "DECODE", "AI"};
    return m < APP_MODE_COUNT ? NAMES[m] : "?";
}

static void draw_header(const app_t *app, uint16_t *fb, const palette_t *p) {
    char buf[48];
    lcd_fb_rect(fb, 0, 0, (int)LCD_WIDTH, HDR_H - 1, lcd_rgb565(22, 26, 34));
    app_mode_t view = app_view(app);
    int x = lcd_fb_draw_text_scaled(fb, 2, 1, mode_name(view), 1, p->text) + 6;
    if (view != APP_MODE_METER) {
        fmt_timebase(app_timebase_ns(app), buf, sizeof buf);
        x = lcd_fb_draw_text_scaled(fb, x, 1, buf, 1, p->dim) + 6;
    }
    if (scope_mode(view)) {
        char v[16];
        float scale, zero;
        range_scale(app, app->trig_src & 1u, app->range[app->trig_src & 1u], &scale, &zero);
        app_format_eng(((float)app->trig_level - zero) * scale, "V", v, sizeof v);
        snprintf(buf, sizeof buf, "T%u%c%s", (unsigned)(app->trig_src + 1u), app->trig_slope == TRIG_RISING ? '/' : '\\', v);
        lcd_fb_draw_text_scaled(fb, x, 1, buf, 1, app->triggered ? p->trig : p->dim);
    }
    const char *st = app->overrun ? "OVR" : (app->run ? "RUN" : "HOLD");
    lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH - lcd_text_width(st, 1) - 1, 1, st, 1,
                            (app->run && !app->overrun) ? p->pod[0] : p->hold);
}

static void draw_channel_line(const app_t *app, uint16_t *fb, const palette_t *p, int ch, int y, bool detail) {
    char vdiv[16], a[16], b[16], buf[64];
    const scope_meas_t *m = &app->meas[ch];
    app_format_eng(volts_per_div(app, ch), "V", vdiv, sizeof vdiv);
    app_format_eng(m->vpp, "V", a, sizeof a);
    if (detail) {
        app_format_eng(m->vavg, "V", b, sizeof b);
        snprintf(buf, sizeof buf, "%d %s/d %s Vpp avg %s", ch + 1, vdiv, a, b);
    } else {
        app_format_eng(m->freq_hz, "Hz", b, sizeof b);
        snprintf(buf, sizeof buf, "%d %s/d %s Vpp %s", ch + 1, vdiv, a, m->freq_hz > 0.0f ? b : "--");
    }
    lcd_fb_draw_text_scaled(fb, 2, y, buf, 1, p->ch[ch]);
}

static void render_scope(const app_t *app, uint16_t *fb, const palette_t *p, const uint16_t *ch_a,
                         const uint16_t *ch_b, size_t n) {
    draw_grid(fb, p);
    size_t start = app->win_start < n ? app->win_start : 0u;
    size_t len = app->win_len;
    if (start + len > n) {
        len = n - start;
    }
    app_mode_t view = app_view(app);
    if (view != APP_MODE_CH2 && ch_a) {
        draw_trace(fb, ch_a + start, len, p->ch[0]);
    }
    if (view != APP_MODE_CH1 && ch_b) {
        draw_trace(fb, ch_b + start, len, p->ch[1]);
    }
    /* trigger level tick at the left edge, trigger position tick at the top */
    int ty = code_to_y(app->trig_level);
    lcd_fb_hline(fb, 0, 4, ty, p->trig);
    lcd_fb_vline(fb, PLOT_W / 4, PLOT_Y0, PLOT_Y0 + 3, p->trig);

    if (view == APP_MODE_DUAL) {
        draw_channel_line(app, fb, p, 0, FOOT_Y, false);
        draw_channel_line(app, fb, p, 1, FOOT_Y + LCD_GLYPH_H + 1, false);
    } else {
        int ch = view == APP_MODE_CH2 ? 1 : 0;
        char a[16], b[16], buf[64];
        draw_channel_line(app, fb, p, ch, FOOT_Y, true);
        app_format_eng(app->meas[ch].freq_hz, "Hz", a, sizeof a);
        app_format_eng(app->sample_rate_hz, "S/s", b, sizeof b);
        snprintf(buf, sizeof buf, "f %s  %s", app->meas[ch].freq_hz > 0.0f ? a : "--", b);
        lcd_fb_draw_text_scaled(fb, 2, FOOT_Y + LCD_GLYPH_H + 1, buf, 1, p->dim);
    }
}

static void render_logic(const app_t *app, uint16_t *fb, const palette_t *p, const uint8_t *nib, size_t n) {
    int lane = PLOT_H / 4;
    size_t start = app->win_start < n ? app->win_start : 0u;
    size_t len = app->win_len;
    if (start + len > n) {
        len = n - start;
    }
    for (int c = 0; c < 4; ++c) {
        int y_hi = PLOT_Y0 + c * lane + 2;
        int y_lo = PLOT_Y0 + (c + 1) * lane - 3;
        char lbl[4] = {'P', (char)('0' + c), '\0', '\0'};
        lcd_fb_hline(fb, 0, PLOT_W - 1, PLOT_Y0 + (c + 1) * lane - 1, p->grid);
        if (nib && len > 0u) {
            int prev = -1;
            for (int x = 0; x < PLOT_W; ++x) {
                size_t i0 = start + ((size_t)x * len) / (size_t)PLOT_W;
                size_t i1 = start + ((size_t)(x + 1) * len) / (size_t)PLOT_W;
                if (i1 <= i0) {
                    i1 = i0 + 1u;
                }
                bool hi = false, lo = false;
                for (size_t i = i0; i < i1 && i < start + len; ++i) {
                    if ((nib[i] >> c) & 1u) {
                        hi = true;
                    } else {
                        lo = true;
                    }
                }
                int cur = hi && lo ? 2 : (hi ? 1 : 0);
                if (cur == 2 || (prev >= 0 && prev != 2 && prev != cur)) {
                    lcd_fb_vline(fb, x, y_hi, y_lo, p->pod[c]);
                } else {
                    lcd_fb_pixel(fb, x, cur ? y_hi : y_lo, p->pod[c]);
                }
                prev = cur;
            }
        }
        lcd_fb_rect(fb, 1, y_hi, lcd_text_width(lbl, 1) + 1, LCD_GLYPH_H, p->bg);
        lcd_fb_draw_text_scaled(fb, 2, y_hi + 1, lbl, 1, p->pod[c]);
    }
    for (int c = 0; c < 4; ++c) {
        char f[16], buf[32];
        if (app->pod_freq_hz[c] > 0.0f) {
            app_format_eng(app->pod_freq_hz[c], "Hz", f, sizeof f);
        } else {
            snprintf(f, sizeof f, "%s", app->pod_level[c] ? "HIGH" : "LOW");
        }
        snprintf(buf, sizeof buf, "P%d %s", c, f);
        int col = (int)LCD_WIDTH / 2;
        lcd_fb_draw_text_scaled(fb, 2 + (c % 2) * col, FOOT_Y + (c / 2) * (LCD_GLYPH_H + 1), buf, 1, p->pod[c]);
    }
}

/* Draws text right-aligned to x_right; returns its left edge. */
static int text_right(uint16_t *fb, int x_right, int y, const char *s, int scale, uint16_t color) {
    int x = x_right - lcd_text_width(s, scale);
    lcd_fb_draw_text_scaled(fb, x, y, s, scale, color);
    return x;
}

/* Two pages of averaged readings in large digits, UP / DOWN to turn:
 *   VOLTS   per channel the DC level (12-bit DC-sense ADC) and the AC RMS (scope capture, whole periods)
 *   TIMING  per channel the frequency, the duty, and the time high (+W) and low (-W) */
static void render_meter(const app_t *app, uint16_t *fb, const palette_t *p) {
    bool wide = LCD_WIDTH >= 200u;
    int big = wide ? 3 : 1, mid = wide ? 2 : 1;
    int x_val = (int)LCD_WIDTH - (wide ? 26 : 14);   /* values end here, their units follow */
    int row = ((int)LCD_HEIGHT - HDR_H - LCD_GLYPH_H - 2) / 2;
    bool volts = app->meter_page == APP_METER_VOLTS;
    lcd_fb_draw_text_scaled(fb, lcd_text_width("METER ", 1) + 2, 1, volts ? "VOLTS" : "TIMING", 1, p->trig);
    for (int c = 0; c < 2; ++c) {
        const meter_avg_t *m = &app->mavg[c];
        char v[40], a[16], b[24];
        int y = HDR_H + 2 + c * row;
        snprintf(v, sizeof v, "CH%d", c + 1);
        lcd_fb_draw_text_scaled(fb, 2, y, v, 1, p->ch[c]);
        lcd_fb_draw_text_scaled(fb, 2, y + LCD_GLYPH_H + 1, app->range[c] == AFE_RANGE_10X ? "+-29V" : "+-5.3V", 1, p->dim);
        if (volts) {
            if (isfinite(m->dc)) {
                snprintf(v, sizeof v, fabsf(m->dc) < 9.995f ? "%+.3fV" : "%+.2fV", (double)m->dc);
            } else {
                snprintf(v, sizeof v, "--");
            }
            text_right(fb, x_val, y, v, big, p->ch[c]);
            lcd_fb_draw_text_scaled(fb, x_val + 3, y + (big - 1) * LCD_GLYPH_H, "DC", 1, p->dim);
            y += big * LCD_GLYPH_H + 3;
            if (isfinite(m->vrms)) {
                app_format_eng(m->vrms, "V", v, sizeof v);
            } else {
                snprintf(v, sizeof v, "--");
            }
            text_right(fb, x_val, y, v, mid, p->text);
            lcd_fb_draw_text_scaled(fb, x_val + 3, y + (mid - 1) * LCD_GLYPH_H, "rms", 1, p->dim);
            if (isfinite(m->vpp)) {
                app_format_eng(m->vpp, "V", a, sizeof a);
                snprintf(b, sizeof b, "%spp", a);
                lcd_fb_draw_text_scaled(fb, 2, y + (mid - 1) * LCD_GLYPH_H, b, 1, p->dim);
            }
        } else {
            if (isfinite(m->freq) && m->freq > 0.0f) {
                app_format_eng(m->freq, "Hz", v, sizeof v);
            } else {
                snprintf(v, sizeof v, "--Hz");
            }
            text_right(fb, x_val + (wide ? 18 : 6), y, v, big, p->ch[c]);
            y += big * LCD_GLYPH_H + 3;
            bool widths = isfinite(m->t_high) && m->t_high > 0.0f && isfinite(m->t_low) && m->t_low > 0.0f;
            if (widths) {
                snprintf(v, sizeof v, "%.1f%%", (double)(m->duty * 100.0f));
            } else {
                snprintf(v, sizeof v, "--%%");
            }
            int xd = text_right(fb, (int)LCD_WIDTH / 2 - 4, y, v, mid, p->text);
            lcd_fb_draw_text_scaled(fb, xd - lcd_text_width("D ", 1), y + (mid - 1) * LCD_GLYPH_H, "D", 1, p->dim);
            if (widths) {
                app_format_eng(m->t_high, "s", a, sizeof a);
                app_format_eng(m->t_low, "s", b, sizeof b);
            } else {
                snprintf(a, sizeof a, "--");
                snprintf(b, sizeof b, "--");
            }
            snprintf(v, sizeof v, "+W %s", a);
            lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH / 2 + 6, y, v, 1, p->text);
            snprintf(v, sizeof v, "-W %s", b);
            lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH / 2 + 6, y + LCD_GLYPH_H, v, 1, p->text);
        }
    }
    char v[16], w[16], buf[64];
    app_format_eng(app->vbus_v, "V", v, sizeof v);
    app_format_eng((float)app_capture_samples(app, 4096u) / app_sample_rate_hz(app), "s", w, sizeof w);   /* main.c's CAPTURE_MAX */
    snprintf(buf, sizeof buf, "AVG  VBUS %s  win %s", v, w);
    int yf = (int)LCD_HEIGHT - LCD_GLYPH_H;
    lcd_fb_draw_text_scaled(fb, 2, yf, buf, 1, p->dim);
    text_right(fb, (int)LCD_WIDTH - 1, yf, "UP:page", 1, p->dim);
}

static void render_decode(const app_t *app, uint16_t *fb, const palette_t *p) {
    const dec_t *d = &app->decode_plan;
    static const char *const SRC[] = {"?", "CH1", "CH2", "CH1-CH2"};
    char r1[16], r2[16], buf[64];
    lcd_fb_rect(fb, 0, 0, (int)LCD_WIDTH, HDR_H - 1, lcd_rgb565(22, 26, 34));
    app_format_eng(d->rate, "", r1, sizeof r1);
    if (!d->proto) {
        snprintf(buf, sizeof buf, "DECODE");
    } else if (app->dec_auto) {
        snprintf(buf, sizeof buf, "UART %s auto", SRC[d->src & 3u]);
    } else if (d->proto == DEC_PROTO_CAN && d->data_rate > d->rate) {
        app_format_eng(d->data_rate, "", r2, sizeof r2);
        snprintf(buf, sizeof buf, "CAN FD %s %s/%s", SRC[d->src & 3u], r1, r2);
    } else if (d->proto == DEC_PROTO_UART) {
        snprintf(buf, sizeof buf, "UART %s %.0f", SRC[d->src & 3u], (double)d->rate);   /* 115200, not 115k */
    } else {
        snprintf(buf, sizeof buf, "CAN %s %s", SRC[d->src & 3u], r1);
    }
    lcd_fb_draw_text_scaled(fb, 2, 1, buf, 1, p->text);
    bool running = app->decoding && !app->decode_stop;
    if (!running) {
        snprintf(buf, sizeof buf, "HOLD");
    } else if (app->dec_auto) {
        snprintf(buf, sizeof buf, "LISTEN");
    } else if (d->burst) {
        snprintf(buf, sizeof buf, "BURST %d%%", (int)(d->coverage * 100.0f + 0.5f));
    } else {
        snprintf(buf, sizeof buf, "LIVE");
    }
    lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH - lcd_text_width(buf, 1) - 1, 1, buf, 1, running ? p->pod[0] : p->hold);
    int lh = LCD_GLYPH_H + 1;
    int lines = ((int)LCD_HEIGHT - HDR_H - lh - 2) / lh;
    if (lines > (int)APP_DEC_LINES) {
        lines = (int)APP_DEC_LINES;
    }
    for (int i = 0; i < lines; ++i) {   /* oldest first; the last line is the one being written */
        int k = ((int)app->dec_log_line - (lines - 1) + i + 2 * (int)APP_DEC_LINES) % (int)APP_DEC_LINES;
        lcd_fb_draw_text_scaled(fb, 2, HDR_H + 1 + i * lh, app->dec_log[k], 1, p->ch[0]);
    }
    float seen = dec_seen_rate(d);
    bool bad = d->errors || d->lost_events;
    int check = running ? dec_rate_check(d) : DEC_RATE_OK;
    if (check == DEC_RATE_TOO_FAST) {   /* say what the edges show, so a wrong setting is plain */
        snprintf(buf, sizeof buf, "edges too fast: rate set too low");
        bad = true;
    } else if (check != DEC_RATE_OK) {
        app_format_eng(seen, "", r1, sizeof r1);
        snprintf(buf, sizeof buf, "edges show ~%sbit/s: rate?", r1);
        bad = true;
    } else if (running && d->edges == 0u && d->pos > (uint64_t)d->fs) {
        snprintf(buf, sizeof buf, "no edges: check the source");
        bad = true;
    } else {
        snprintf(buf, sizeof buf, "%lu rec %lu err %lu lost", (unsigned long)d->records, (unsigned long)d->errors,
                 (unsigned long)d->lost_events);
    }
    lcd_fb_draw_text_scaled(fb, 2, (int)LCD_HEIGHT - lh, buf, 1, bad ? p->trig : p->dim);
    const char *hint = app->mode == APP_MODE_DECODE ? "UP/DN bus" : (app->mode == APP_MODE_AI ? "" : "btn: stop");
    lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH - lcd_text_width(hint, 1) - 1, (int)LCD_HEIGHT - lh, hint, 1, p->dim);
}

static void render_stream(const app_t *app, uint16_t *fb, const palette_t *p) {
    const stream_t *s = &app->stream_plan;
    char v[16], w[16], buf[64];
    lcd_fb_rect(fb, 0, 0, (int)LCD_WIDTH, HDR_H - 1, lcd_rgb565(22, 26, 34));
    lcd_fb_draw_text_scaled(fb, 2, 1, "USB STREAM", 1, p->text);
    lcd_fb_draw_text_scaled(fb, (int)LCD_WIDTH - lcd_text_width("LIVE", 1) - 1, 1, "LIVE", 1, p->pod[0]);
    int scale = LCD_WIDTH >= 200u ? 2 : 1;
    int y = HDR_H + 4;
    app_format_eng(s->rate_hz, "S/s", v, sizeof v);
    snprintf(buf, sizeof buf, "%s %s", v, s->chmask == 3u ? "CH1+2" : (s->chmask == 1u ? "CH1" : "CH2"));
    lcd_fb_draw_text_scaled(fb, 2, y, buf, scale, p->ch[0]);
    y += scale * (LCD_GLYPH_H + 2) + 2;
    app_format_eng(app->stream_bps, "B/s", v, sizeof v);
    app_format_eng(stream_bytes_per_s(s), "B/s", w, sizeof w);
    snprintf(buf, sizeof buf, "USB %s of %s", v, w);
    lcd_fb_draw_text_scaled(fb, 2, y, buf, scale, app->stream_lost ? p->trig : p->text);
    y += scale * (LCD_GLYPH_H + 2) + 2;
    snprintf(buf, sizeof buf, "lost %lu   avg %lu   div %lu", (unsigned long)app->stream_lost,
             (unsigned long)s->avg, (unsigned long)s->clkdiv);
    lcd_fb_draw_text_scaled(fb, 2, y, buf, 1, app->stream_lost ? p->trig : p->dim);
    for (int c = 0; c < 2; ++c) {
        if (!(s->chmask & (1u << c))) {
            continue;
        }
        snprintf(buf, sizeof buf, "CH%d %s", c + 1, app->range[c] == AFE_RANGE_10X ? "+-29V" : "+-5.3V");
        lcd_fb_draw_text_scaled(fb, 2 + c * ((int)LCD_WIDTH / 2), FOOT_Y, buf, 1, p->ch[c]);
    }
    lcd_fb_draw_text_scaled(fb, 2, FOOT_Y + LCD_GLYPH_H + 1, "any button: stop", 1, p->dim);
}

/* AI mode's own page: the question's status, the AI's title and its explanation. */
static void render_ai(const app_t *app, uint16_t *fb, const palette_t *p) {
    static const char *const STATE[] = {"", "ASKING", "THINKING", "SHOWN", "NO ANSWER"};
    lcd_fb_rect(fb, 0, 0, (int)LCD_WIDTH, HDR_H - 1, lcd_rgb565(40, 22, 52));
    lcd_fb_draw_text_scaled(fb, 2, 1, "AI", 1, p->trig);
    bool bad = app->ai_state == AI_NO_ANSWER;
    text_right(fb, (int)LCD_WIDTH - 1, 1, STATE[app->ai_state < 5u ? app->ai_state : 0u], 1, bad ? p->hold : p->pod[0]);
    int lh = LCD_GLYPH_H + 1, y = HDR_H + 2;
    const char *title = app->ai_title;
    if (app->ai_state == AI_ASKING) {
        title = "Asking the computer...";
    } else if (app->ai_state == AI_THINKING) {
        title = "The computer's AI is looking...";
    }
    lcd_fb_draw_text_scaled(fb, 2, y, title, 1, p->ch[0]);
    y += lh + 2;
    if (bad && app->ai_nlines == 0u) {
        static const char *const HELP[] = {"No answer from the computer.", "", "On the PC, run:", " host/probepen.py PORT ai",
                                           "or the simulator page from", " host/ai_server.py", "", "ASK: try again"};
        for (size_t i = 0u; i < sizeof HELP / sizeof HELP[0]; ++i, y += lh) {
            lcd_fb_draw_text_scaled(fb, 2, y, HELP[i], 1, p->text);
        }
    } else if (app->ai_state == AI_SHOWN || bad) {
        for (uint8_t i = 0u; i < app->ai_nlines && y < (int)LCD_HEIGHT - 2 * lh; ++i, y += lh) {
            lcd_fb_draw_text_scaled(fb, 2, y, app->ai_lines[i], 1, p->text);
        }
    }
    const char *hint = app->ai_state == AI_SHOWN ? "ASK: again  UP: the view  MODE: exit" : "ASK: again  MODE: exit";
    lcd_fb_draw_text_scaled(fb, 2, (int)LCD_HEIGHT - lh, hint, 1, p->dim);
}

void app_render(const app_t *app, uint16_t *fb, const uint16_t *ch_a, const uint16_t *ch_b, size_t n,
                const uint8_t *nibbles, size_t n_nib) {
    if (!app || !fb) {
        return;
    }
    palette_t p = palette();
    lcd_fb_clear(fb, p.bg);
    if (app->streaming) {
        render_stream(app, fb, &p);
        return;
    }
    bool ai = app->mode == APP_MODE_AI;
    if (ai && (app->ai_page || app->ai_state != AI_SHOWN)) {
        render_ai(app, fb, &p);
        return;
    }
    app_mode_t view = app_view(app);
    if (app->decoding || view == APP_MODE_DECODE) {
        render_decode(app, fb, &p);
    } else {
        draw_header(app, fb, &p);
        switch (view) {
        case APP_MODE_LOGIC:
            render_logic(app, fb, &p, nibbles, n_nib);
            break;
        case APP_MODE_METER:
            render_meter(app, fb, &p);
            break;
        default:
            render_scope(app, fb, &p, ch_a, ch_b, n);
            break;
        }
    }
    if (ai) {   /* the AI's title over the view's header; UP shows the whole explanation */
        lcd_fb_rect(fb, 0, 0, (int)LCD_WIDTH, HDR_H - 1, lcd_rgb565(40, 22, 52));
        int x = lcd_fb_draw_text_scaled(fb, 2, 1, "AI", 1, p.trig) + 5;
        char t[APP_DEC_COLS + 1];
        int room = ((int)LCD_WIDTH - x - lcd_text_width("UP:more", 1) - 4) / LCD_GLYPH_W;
        snprintf(t, sizeof t, "%.*s", room > 0 ? room : 0, app->ai_title[0] ? app->ai_title : mode_name(view));
        lcd_fb_draw_text_scaled(fb, x, 1, t, 1, p.text);
        text_right(fb, (int)LCD_WIDTH - 1, 1, "UP:more", 1, p.dim);
    }
}
