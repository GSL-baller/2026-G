/**
 ****************************************************************************************************
 * @file        main.c
 * @brief       基于 STM32F407 的信号采集、8192 点 FFT 分析与七寸屏显示程序
 *
 * 主要流程：
 * 1. ADC1 通过定时器触发和 DMA 连续采集输入信号；
 * 2. 对采样数据加窗并进行 FFT，提取基波、谐波、幅度和失真参数；
 * 3. 对测量结果进行稳定处理，然后显示波形、频谱和参数页面；
 * 4. 串口屏发送页面编号，控制七寸屏四个页面的切换；
 * 5. LCD 或 ADC 出现偶发异常时，执行自动恢复。
 ****************************************************************************************************
 */

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/LCD_7INCH/lcd7_ssd1963.h"
#include "./BSP/KEY/key.h"
#include "ADC/adc.h"


extern void lcd7_display_on(void);
extern void lcd7_backlight_set(uint8_t percent);
extern uint16_t g_lcd7_back_color;

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>


/* 七寸 LCD 界面颜色。 */
#define LCD7_DARKBLUE          0x01CFU
#define LCD7_LGRAY             0xC618U


#define UI_NAVY                0x0083U  /* deep-space header */
#define UI_BLUE                0x3DFFU  /* electric blue accent */
#define UI_CYAN                0x2F1CU  /* neon cyan accent */
#define UI_BG                  0x0042U  /* blue-black background */
#define UI_PANEL               0x08C5U  /* dark slate panel */
#define UI_GRID                0x19A9U  /* subdued minor grid */
#define UI_GRID_MAJOR          0x2A8DU  /* visible major grid */
#define UI_BORDER              0x2C96U  /* steel-cyan border */
#define UI_TEXT                0xE7BFU  /* cool white text */
#define UI_MUTED               0x8578U  /* blue-gray secondary text */
#define UI_PALE_BLUE           0x1168U  /* dark blue card header */
#define UI_PALE_CYAN           0x11C7U  /* dark teal table header */
#define UI_DANGER_BG           0x3883U  /* dark red warning panel */
#define UI_WAVE_CURVE          0x373FU  /* bright cyan waveform */
#define UI_VALUE               0xFE8CU  /* warm amber key values */

#ifndef PI
#define PI 3.14159265358979323846f
#endif

/* FFT 点数与 ADC DMA 采样点数保持一致。 */
#define FFT_N                   SAMPLS_NUM
#define FFT_HALF                (FFT_N / 2U)


/* ADC 参考电压和模拟前端校准参数。 */
#define ADC_VREF_MV             3300.0f


#define FRONTEND_GAIN           1.0f


#define INPUT_CAL_FACTOR        1.0f


/* 无信号判断与有效信号频率范围。 */
#define NO_SIGNAL_UPP_MV        10.0f
#define NO_SIGNAL_RMS_MV         3.0f
#define SPECTRUM_MIN_PEAK_MV     3.0f
/* 3 mVpp reporting floor = 1.5 mV peak; real harmonics are >= 5 mVpp. */
#define HARMONIC_MIN_PEAK_MV     1.5f
#define FUNDAMENTAL_MIN_PEAK_MV  2.0f


#define DISPLAY_MIN_PEAK_MV     25.0f

#define SIGNAL_MIN_FREQ_HZ      10000.0f
#define SIGNAL_MAX_FREQ_HZ      500000.0f


#define MAX_COMPONENTS          3U
#define MAX_PEAKS               20U
#define MAX_HARMONIC            20U

/*
 * Adaptive post-alias single-tone rejection.
 *
 * A digital filter cannot undo aliasing that already overlaps a wanted
 * harmonic.  This stage therefore works conservatively:
 *   1. fit the wanted harmonic model with the original algorithm;
 *   2. FFT the fitting residual;
 *   3. locate the strongest narrow-band non-harmonic residual;
 *   4. jointly refit wanted harmonics plus that nuisance tone;
 *   5. exclude the nuisance tone from Upp, Urms, spectrum and waveform.
 *
 * It keeps the original fixed-rate ADC/DMA path and does not reject a valid
 * input merely because only one harmonic is currently visible.
 */
#define DIGITAL_ALIAS_REJECTION_ENABLE          1U
#define STABLE_BASELINE_THEN_DIGITAL_VERSION     1U
#define WHOLE_CHAIN_11POINT_CALIBRATION_VERSION   1U
#define PERIODIC_LCD_KEEPALIVE_DISABLED_VERSION  1U
#define FINAL_DISPLAY_TRIPLE_ANTI_FLICKER_VERSION 1U
#define ADAPTIVE_FAST_RESPONSE_VERSION          1U
#define AMPLITUDE_LINEARITY_CAL_VERSION          1U
#define DIGITAL_ALIAS_SEARCH_MIN_HZ           1000.0f
#define DIGITAL_ALIAS_MIN_PEAK_MV               0.55f
#define DIGITAL_ALIAS_NOISE_RATIO                3.8f
#define DIGITAL_ALIAS_GUARD_BINS                 5U
#define DIGITAL_FIT_MAX_UNKNOWNS                 9U

/*
 * Fail-safe recognition and robust fitting.
 *
 * The original fixed-rate result is always the baseline.  The interference
 * rejection result is accepted only when it is numerically valid and lowers
 * the fitting residual.  Therefore the optional digital stage can improve a
 * measurement, but cannot turn an already valid input into NO VALID SIGNAL.
 */
#define DIGITAL_ROBUST_FIT_ENABLE                1U
#define DIGITAL_HUBER_MIN_DELTA_MV               1.0f
#define DIGITAL_HUBER_SCALE                      2.5f
#define DIGITAL_FILTER_MIN_RESIDUAL_REDUCTION    0.04f
#define DIGITAL_TARGET_MAX_AMPLITUDE_MV        400.0f

/*
 * Conservative post-filter acceptance limits.
 *
 * LPF-500KHz-7J reduces the specified 1 MHz / 200 mVpp interferer to only
 * about 1.058 mV peak.  Therefore a digital refit is not allowed to make a
 * large change to any wanted component.  These limits make the digital
 * stage strictly optional and protect the proven baseline measurement.
 */
#define DIGITAL_ALIAS_MAX_CREDIBLE_PEAK_MV      12.0f
#define DIGITAL_TARGET_MAX_CHANGE_MV              5.0f
#define DIGITAL_UPP_MAX_CHANGE_MV                 6.0f
#define DIGITAL_RMS_MAX_CHANGE_MV                 4.0f


/*
 * Analog + digital hybrid front-end for LPF-500KHz-7J.
 *
 * Measured S21 magnitude markers supplied for this exact filter:
 *   5 Hz      : -0.0848 dB
 *   10 kHz    : -0.0939 dB
 *   50 kHz    : -0.1338 dB
 *   100 kHz   : -0.2009 dB
 *   200 kHz   : -0.3156 dB
 *   400 kHz   : -0.6778 dB
 *   500 kHz   : -1.0325 dB
 *   1 MHz     : -39.512 dB
 *   3 MHz     : -89.694 dB
 *
 * Hardware order:
 *   signal -> LPF-500KHz-7J -> 1.65 V bias/low-Z driver
 *          -> PB0/ADC1_IN8 -> robust digital residual-tone rejection
 *
 * At 1 MHz, a maximum 200 mVpp interferer is expected to be reduced to
 * about 2.116 mVpp (1.058 mV peak).
 * The digital stage remains fail-safe: an unreliable correction falls back
 * to the original valid fixed-rate measurement.
 */
#define HYBRID_ANALOG_FILTER_ENABLE                    1U
#define HYBRID_ANALOG_STOPBAND_DB_1MHZ               39.512f
#define HYBRID_MAX_INTERFERENCE_VPP_MV               200.0f
#define HYBRID_EXPECTED_RESIDUAL_VPP_MV                2.116f
#define HYBRID_EXPECTED_RESIDUAL_PEAK_MV               1.058f

/*
 * Pass-band magnitude equalization.
 *
 * gain = Vout / Vin of the analog filter.
 * The fitted cosine/sine coefficients are divided by the interpolated gain.
 *
 * Eleven whole-chain calibration points cover 10~500 kHz.  They were
 * obtained on the actual board with a 100 mVpp single-tone input and use
 * A1 = 50.0 mV peak as the calibration target.  The table therefore
 * compensates the complete path: LPF-500KHz-7J, bias/buffer, ADC front-end
 * and the fixed ADC voltage scale.  Frequencies between points are linearly
 * interpolated in voltage gain.
 *
 * Only magnitude compensation is enabled.  Phase compensation remains off
 * because the supplied image does not contain S21 phase data.
 */
#define HYBRID_ANALOG_MAG_COMP_ENABLE                  1U
#define HYBRID_ANALOG_PHASE_COMP_ENABLE                0U
#define HYBRID_ANALOG_CAL_POINT_COUNT                 11U
#define HYBRID_ANALOG_MIN_VALID_GAIN                 0.85f
#define HYBRID_ANALOG_MAX_VALID_GAIN                 1.05f
#define HYBRID_ANALOG_MAX_CORRECTION                 1.15f
#define HYBRID_ANALOG_MAX_OUTPUT_AMPLITUDE_MV       500.0f
#define HYBRID_ANALOG_MAX_OUTPUT_UPP_MV             700.0f

/*
 * Mild amplitude-linearity correction derived from the user's whole-chain
 * measurements at 100, 400 and 500 kHz:
 *
 *   50 mVpp input  -> A1 = 25.0 mV (already accurate)
 *   100 mVpp input -> A1 = 50.0 mV (existing 11-point calibration anchor)
 *   250 mVpp input -> A1 = 124.0 / 124.6 / 123.7 mV
 *
 * The three high-level factors average to 1.007261362.
 * To avoid disturbing the proven low-level and 100 mVpp accuracy, the
 * correction is exactly 1.0 up to 50 mV peak, then rises smoothly and is
 * clamped at the measured 125 mV-peak endpoint.
 */
#define AMPLITUDE_LINEARITY_COMP_ENABLE               1U
#define AMPLITUDE_LINEARITY_START_PEAK_MV             50.0f
#define AMPLITUDE_LINEARITY_FULL_PEAK_MV             125.0f
#define AMPLITUDE_LINEARITY_HIGH_FACTOR               1.007261362f
#define AMPLITUDE_LINEARITY_MAX_FACTOR                1.012f

/*
 * 2026-07 mVpp residual calibration.
 *
 * The existing whole-chain frequency and linearity compensation remains the
 * baseline. This final correction is derived from the 16-frequency x
 * 5-amplitude mVpp measurement table and uses bilinear interpolation.
 *
 * Calibration range:
 *   frequency : 10 kHz ... 500 kHz
 *   amplitude : 50 mVpp ... 250 mVpp (25 ... 125 mV peak)
 */
#define AMPLITUDE_RESIDUAL_COMP_ENABLE                 1U
#define AMPLITUDE_RESIDUAL_FREQ_COUNT                 16U
#define AMPLITUDE_RESIDUAL_LEVEL_COUNT                 5U
#define AMPLITUDE_RESIDUAL_MIN_FACTOR               0.98f
#define AMPLITUDE_RESIDUAL_MAX_FACTOR               1.02f

/*
 * Phase equalization is implemented but disabled until the real filter phase
 * has been measured.  Enabling an inaccurate phase table can make composite
 * Upp worse even when each component amplitude is correct.
 */


#define WAVE_X                  30U
#define WAVE_Y                  88U
#define WAVE_W                  740U
#define WAVE_H                  356U

#define SPEC_X                  30U
#define SPEC_Y                  88U
#define SPEC_W                  740U
#define SPEC_H                  356U


#define SPEC_PLOT_LEFT          (SPEC_X + 18U)
#define SPEC_PLOT_RIGHT         (SPEC_X + SPEC_W - 18U)
#define SPEC_PLOT_WIDTH         (SPEC_PLOT_RIGHT - SPEC_PLOT_LEFT)


#define LCD_REFRESH_INTERVAL_MS 100U
#define UI_VALID_REDRAW_RETRY_FRAMES 0U

/*
 * Display-only waveform phase:
 *   -90 degrees starts the fundamental at its rising zero crossing.
 * For a pure sine wave, the left half-cycle is positive and the right
 * half-cycle is negative.  Measurement coefficients are not modified.
 */
#define WAVE_DISPLAY_PHASE_SHIFT_DEG          (-90.0f)

/*
 * LCD dynamic-plot anti-flicker thresholds.
 * These affect only whether the already-computed graph is repainted.
 */
#define WAVE_REDRAW_MIN_INTERVAL_MS             300U
#define WAVE_REDRAW_PIXEL_THRESHOLD                1U
#define WAVE_REDRAW_CHANGED_POINTS_MIN            12U
#define WAVE_REDRAW_FORCE_PIXEL_THRESHOLD           6U

#define SPEC_REDRAW_MIN_INTERVAL_MS             300U
#define SPEC_REDRAW_X_THRESHOLD                    1U
#define SPEC_REDRAW_HEIGHT_THRESHOLD               2U
#define SPEC_REDRAW_FORCE_X_THRESHOLD               4U
#define SPEC_REDRAW_FORCE_HEIGHT_THRESHOLD           6U


#define LCD_KEEPALIVE_INTERVAL_MS 2000U


#define PARAM_TOP_FIELD_CHARS       35U
#define PARAM_COMPONENT_FIELD_CHARS 68U


#define STARTUP_COUNTDOWN_SECONDS 40U


#define STARTUP_ADC_DISCARD_FRAMES 3U
#define ADC_CAPTURE_TIMEOUT_MS     50U
#define ADC_RECOVERY_FAILURE_LIMIT  3U
#define LCD_HEALTH_CHECK_MS      2000U


#define SIGNAL_ENTRY_UPP_MV      20.0f
#define SIGNAL_ENTRY_RMS_MV       6.0f


#define SIGNAL_ENTER_FRAMES       2U
#define ENTRY_INVALID_GRACE_FRAMES 3U

#define SIGNAL_EXIT_FRAMES        6U
#define RESULT_OUTLIER_FRAMES     2U


/*
 * Adaptive result smoothing.
 *
 * Stable measurements use alpha=0.20 to suppress frame-to-frame noise.
 * Real changes are detected with a sensitive 5%/small absolute threshold,
 * but still require two mutually consistent frames before fast following.
 *
 * A large amplitude step must be confirmed by two mutually consistent
 * frames. Only then is a short alpha=0.85 fast-follow interval enabled.
 * Fast mode exits as soon as the displayed result is close to the new
 * measurement, or after a strictly limited number of frames.
 */
#define RESULT_SMOOTH_ALPHA_SLOW             0.20f
#define RESULT_SMOOTH_ALPHA_FAST             0.95f
#define RESULT_FAST_CONFIRM_ALPHA            0.50f
#define RESULT_FAST_REL_THRESHOLD            0.05f
#define RESULT_FAST_UPP_ABS_THRESHOLD_MV      2.5f
#define RESULT_FAST_RMS_ABS_THRESHOLD_MV      1.5f
#define RESULT_FAST_COMPONENT_ABS_MV          1.5f
#define RESULT_FAST_CONFIRM_REL_TOLERANCE     0.08f
#define RESULT_FAST_CONFIRM_UPP_TOL_MV        4.0f
#define RESULT_FAST_CONFIRM_RMS_TOL_MV        2.5f
#define RESULT_FAST_CONFIRM_COMPONENT_TOL_MV  2.5f
#define RESULT_FAST_SETTLE_REL_TOLERANCE      0.01f
#define RESULT_FAST_SETTLE_UPP_TOL_MV         1.0f
#define RESULT_FAST_SETTLE_RMS_TOL_MV         0.8f
#define RESULT_FAST_SETTLE_COMPONENT_TOL_MV   0.8f
#define RESULT_FAST_CONFIRM_FRAMES            2U
#define RESULT_FAST_HOLD_FRAMES               3U
#define RESULT_FAST_MIN_HOLD_UPDATES          2U

#define PENDING_SMOOTH_ALPHA                  0.35f

/* Reject a fitted amplitude collapse only when the previous physical peak remains. */
#define SPECTRAL_GUARD_MIN_PEAK_MV             8.0f
#define SPECTRAL_GUARD_MAX_UPP_RATIO            0.50f
#define SPECTRAL_GUARD_STABLE_PEAK_RATIO        0.60f
#define SPECTRAL_GUARD_FREQ_REL_TOLERANCE       0.005f
#define SPECTRAL_GUARD_FREQ_ABS_TOLERANCE_HZ  500.0f


#define FREQ_CLOSE_MIN_HZ      1200.0f
#define FREQ_CLOSE_RATIO          0.015f


#define ENTRY_FREQ_CLOSE_MIN_HZ 3000.0f
#define ENTRY_FREQ_CLOSE_RATIO    0.030f

typedef enum
{
    DISPLAY_PAGE_WAVE_1 = 0,
    DISPLAY_PAGE_WAVE_3,
    DISPLAY_PAGE_SPECTRUM,
    DISPLAY_PAGE_PARAMETERS
} display_page_t;

typedef struct
{
    uint8_t valid;
    uint8_t component_count;
    uint8_t harmonic[MAX_COMPONENTS];

    float base_freq_hz;
    float amplitude_mv[MAX_COMPONENTS];


    float cos_coef[MAX_COMPONENTS];
    float sin_coef[MAX_COMPONENTS];

    float upp_mv;
    float urms_mv;
    float wave_min_mv;
    float wave_max_mv;
} signal_result_t;

static float g_fft_re[FFT_N];
static float g_fft_im[FFT_N];
static float g_fft_mag[FFT_HALF];
/*
 * The ADC DMA buffer must remain in normal SRAM.  The Hann window is only
 * accessed by the CPU, so place it in the 64-Kbyte CCM RAM to leave enough
 * DMA-accessible SRAM for the 8192-sample acquisition and FFT work buffers.
 */
__attribute__((aligned(4), section(".ccmram"), zero_init))
static float g_hann[FFT_N];
static float g_window_sum = 0.0f;


/*
 * LPF-500KHz-7J whole-chain empirical magnitude calibration.
 *
 * Test condition:
 *     sine wave, 100 mVpp at the filter input, no high-frequency interferer.
 *
 * For each frequency:
 *     raw_peak = old_displayed_A1 * old_gain
 *     calibrated_gain = raw_peak / 50.0 mV
 *
 * The response lookup function linearly interpolates calibrated voltage gain
 * between adjacent measured frequencies.  This is an amplitude calibration;
 * phase equalization remains disabled.
 */
static const float g_hybrid_filter_frequency_hz[
    HYBRID_ANALOG_CAL_POINT_COUNT] =
{
    10000.0f,
    50000.0f,
    100000.0f,
    150000.0f,
    200000.0f,
    250000.0f,
    300000.0f,
    350000.0f,
    400000.0f,
    450000.0f,
    500000.0f
};

static const float g_hybrid_filter_gain[
    HYBRID_ANALOG_CAL_POINT_COUNT] =
{
    0.993204578f,
    0.972897180f,
    0.930233442f,
    0.900834360f,
    0.898743810f,
    0.912474418f,
    0.920064656f,
    0.908604857f,
    0.897184443f,
    0.913678814f,
    0.939421873f
};

static const float g_hybrid_filter_phase_deg[
    HYBRID_ANALOG_CAL_POINT_COUNT] =
{
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f
};

static const float g_amplitude_residual_frequency_hz[
    AMPLITUDE_RESIDUAL_FREQ_COUNT] =
{
     10000.0f,  25000.0f,  50000.0f,  75000.0f,
    100000.0f, 125000.0f, 150000.0f, 200000.0f,
    250000.0f, 300000.0f, 350000.0f, 400000.0f,
    425000.0f, 450000.0f, 475000.0f, 500000.0f
};

/* The compensation functions operate on component peak amplitude. */
static const float g_amplitude_residual_peak_mv[
    AMPLITUDE_RESIDUAL_LEVEL_COUNT] =
{
    25.0f, 50.0f, 75.0f, 100.0f, 125.0f
};

/*
 * correction = reference_mVpp / measured_mVpp
 *
 * Rows: 50, 100, 150, 200 and 250 mVpp.
 * Columns follow g_amplitude_residual_frequency_hz.
 */
static const float g_amplitude_residual_factor
    [AMPLITUDE_RESIDUAL_LEVEL_COUNT]
    [AMPLITUDE_RESIDUAL_FREQ_COUNT] =
{
    {
        1.000000000f, 0.998003992f, 1.002004008f, 1.002004008f,
        1.000000000f, 1.006036217f, 1.002004008f, 1.004016064f,
        1.002004008f, 1.000000000f, 1.000000000f, 1.000000000f,
        1.004016064f, 1.002004008f, 1.000000000f, 1.002004008f
    },
    {
        1.000000000f, 0.998003992f, 1.001001001f, 1.000000000f,
        1.001001001f, 1.004016064f, 1.000000000f, 1.002004008f,
        1.001001001f, 1.000000000f, 0.999000999f, 0.999000999f,
        1.004016064f, 1.000000000f, 0.998003992f, 1.000000000f
    },
    {
        0.997340426f, 0.994694960f, 0.998003992f, 0.997340426f,
        0.997340426f, 1.000667111f, 0.997340426f, 0.999333777f,
        0.997340426f, 0.996015936f, 0.995355010f, 0.996015936f,
        1.000000000f, 0.996677741f, 0.994694960f, 0.996677741f
    },
    {
        0.994530085f, 0.991571641f, 0.994530085f, 0.994530085f,
        0.994035785f, 0.998003992f, 0.994035785f, 0.995520159f,
        0.994530085f, 0.993048659f, 0.992555831f, 0.992555831f,
        0.997506234f, 0.994035785f, 0.991571641f, 0.993541977f
    },
    {
        0.993640700f, 0.991276764f, 0.996810207f, 0.998801438f,
        1.001602564f, 1.007658202f, 1.005631537f, 1.008064516f,
        1.002807862f, 0.995222930f, 0.992851469f, 0.995619275f,
        1.002807862f, 1.002405774f, 1.002004008f, 1.004823151f
    }
};

/* Defined later in the display-stability section. */
static void recompute_result_metrics(signal_result_t *result);


static signal_result_t g_result;


static signal_result_t g_candidate_result;


static signal_result_t g_pending_result;

/* Independent amplitude-step tracker. */
static signal_result_t g_fast_pending_result;
static uint8_t g_fast_pending_valid = 0U;
static uint8_t g_fast_confirm_streak = 0U;
static uint8_t g_fast_hold_remaining = 0U;

static display_page_t g_display_page = DISPLAY_PAGE_WAVE_1;
static uint8_t g_page_dirty = 1U;
static uint8_t g_header_initialized = 0U;
static uint8_t g_signal_present = 0U;
static uint8_t g_valid_streak = 0U;
static uint8_t g_invalid_streak = 0U;
static uint8_t g_outlier_streak = 0U;
static uint8_t g_pending_valid = 0U;

/* Strongest peak from the current raw FFT, before harmonic model fitting. */
static float g_frame_strongest_peak_mv = 0.0f;
static float g_frame_strongest_freq_hz = 0.0f;


static uint16_t g_old_wave_y[WAVE_W];
static uint16_t g_new_wave_y[WAVE_W];
static uint8_t g_old_wave_valid = 0U;
static uint8_t g_old_wave_component_count = 0U;
static uint8_t g_old_wave_harmonic[MAX_COMPONENTS];
static uint32_t g_last_wave_redraw_ms = 0U;

static uint16_t g_old_spec_x[MAX_COMPONENTS];
static uint16_t g_old_spec_height[MAX_COMPONENTS];
static uint16_t g_new_spec_x[MAX_COMPONENTS];
static uint16_t g_new_spec_height[MAX_COMPONENTS];
static uint8_t g_old_spec_count = 0U;
static uint8_t g_new_spec_count = 0U;
static uint32_t g_last_spec_redraw_ms = 0U;


static int8_t g_last_ui_state = -1;
static uint8_t g_no_signal_overlay_visible = 0U;
static uint8_t g_valid_redraw_retry_remaining = 0U;


static uint32_t g_last_lcd_keepalive_ms = 0U;


static uint8_t g_parameter_cache_valid = 0U;
static char g_parameter_top_cache[3U][PARAM_TOP_FIELD_CHARS + 1U];
static char g_parameter_component_cache[MAX_COMPONENTS]
                                       [PARAM_COMPONENT_FIELD_CHARS + 1U];

/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */

static void lcd_keepalive_service(uint32_t now_ms,
                                  uint8_t force)
{
    if ((!force) &&
        ((uint32_t)(now_ms -
                    g_last_lcd_keepalive_ms) <
         LCD_KEEPALIVE_INTERVAL_MS))
    {
        return;
    }


    lcd7_display_on();
    lcd7_backlight_set(100U);

    g_last_lcd_keepalive_ms = now_ms;
}


static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

static void lcd_text_bg(uint16_t x,
                        uint16_t y,
                        uint16_t width,
                        uint16_t height,
                        uint8_t size,
                        const char *text,
                        uint16_t color,
                        uint16_t background)
{
    uint16_t old_background;

    old_background = g_lcd7_back_color;
    g_lcd7_back_color = background;

    lcd7_show_string(x,
                     y,
                     width,
                     height,
                     size,
                     text,
                     color);

    g_lcd7_back_color = old_background;
}

static void lcd_text_center_bg(uint16_t x,
                               uint16_t y,
                               uint16_t width,
                               uint16_t height,
                               uint8_t size,
                               const char *text,
                               uint16_t color,
                               uint16_t background)
{
    uint32_t text_width;
    uint16_t text_x;

    if (text == NULL)
    {
        return;
    }

    text_width = (uint32_t)strlen(text) *
                 (uint32_t)(size / 2U);

    if (text_width >= width)
    {
        text_x = x;
    }
    else
    {
        text_x = (uint16_t)(
            x + ((uint32_t)width - text_width) / 2U);
    }

    lcd_text_bg(text_x,
                y,
                width,
                height,
                size,
                text,
                color,
                background);
}


static void invalidate_parameter_cache(void)
{
    g_parameter_cache_valid = 0U;

    memset(g_parameter_top_cache,
           0,
           sizeof(g_parameter_top_cache));

    memset(g_parameter_component_cache,
           0,
           sizeof(g_parameter_component_cache));
}


static void draw_parameter_field_diff(uint16_t x,
                                      uint16_t y,
                                      uint8_t size,
                                      const char *text,
                                      uint16_t color,
                                      uint16_t background,
                                      char *cache,
                                      uint16_t max_chars)
{
    char padded[PARAM_COMPONENT_FIELD_CHARS + 1U];
    char one_char[2U];
    uint16_t index;
    uint16_t char_width;

    if ((text == NULL) ||
        (cache == NULL) ||
        (max_chars == 0U))
    {
        return;
    }

    if (max_chars > PARAM_COMPONENT_FIELD_CHARS)
    {
        max_chars = PARAM_COMPONENT_FIELD_CHARS;
    }

    for (index = 0U; index < max_chars; index++)
    {
        padded[index] = ' ';
    }

    index = 0U;

    while ((index < max_chars) &&
           (text[index] != '\0'))
    {
        padded[index] = text[index];
        index++;
    }

    padded[max_chars] = '\0';
    char_width = (uint16_t)(size / 2U);

    for (index = 0U; index < max_chars; index++)
    {
        if ((!g_parameter_cache_valid) ||
            (cache[index] != padded[index]))
        {
            one_char[0U] = padded[index];
            one_char[1U] = '\0';

            lcd_text_bg((uint16_t)(x +
                                  index * char_width),
                        y,
                        char_width,
                        size,
                        size,
                        one_char,
                        color,
                        background);

            cache[index] = padded[index];
        }
    }

    cache[max_chars] = '\0';
}


static void lcd7_draw_hline_fast(uint16_t x,
                                 uint16_t y,
                                 uint16_t length,
                                 uint16_t color)
{
    uint32_t x_end;

    if ((length == 0U) ||
        (x >= LCD7_WIDTH) ||
        (y >= LCD7_HEIGHT))
    {
        return;
    }

    x_end = (uint32_t)x +
            (uint32_t)length - 1U;

    if (x_end >= LCD7_WIDTH)
    {
        x_end = LCD7_WIDTH - 1U;
    }

    lcd7_fill(x,
              y,
              (uint16_t)x_end,
              y,
              color);
}

static void format_mv(char *buffer,
                      uint32_t buffer_size,
                      const char *name,
                      float value_mv)
{
    uint32_t value10;

    if (value_mv < 0.0f)
    {
        value_mv = -value_mv;
    }

    value10 = (uint32_t)(value_mv * 10.0f + 0.5f);

    snprintf(buffer,
             buffer_size,
             "%s%lu.%01lu mV",
             name,
             (unsigned long)(value10 / 10U),
             (unsigned long)(value10 % 10U));
}

static void format_khz(char *buffer,
                       uint32_t buffer_size,
                       const char *name,
                       float value_hz)
{
    uint32_t value;

    if (value_hz < 0.0f)
    {
        value_hz = -value_hz;
    }

    value = (uint32_t)(value_hz + 0.5f);

    snprintf(buffer,
             buffer_size,
             "%s%lu.%03lu kHz",
             name,
             (unsigned long)(value / 1000U),
             (unsigned long)(value % 1000U));
}

/* -------------------------------------------------------------------------- */
/* FFT                                                                         */
/* -------------------------------------------------------------------------- */

/* 初始化 FFT、窗函数及分析过程需要的缓存。 */
static void analyzer_init(void)
{
    uint32_t i;

    g_window_sum = 0.0f;

    for (i = 0U; i < FFT_N; i++)
    {
        g_hann[i] = 0.5f -
                    0.5f * cosf((2.0f * PI * (float)i) /
                                (float)(FFT_N - 1U));
        g_window_sum += g_hann[i];
    }

    memset(&g_result, 0, sizeof(g_result));
}


static void fft_radix2(float *real, float *imag, uint32_t n)
{
    uint32_t i;
    uint32_t j;
    uint32_t bit;
    uint32_t length;
    uint32_t half;
    uint32_t start;
    uint32_t k;

    float temp;
    float angle;
    float step_real;
    float step_imag;
    float w_real;
    float w_imag;
    float next_w_real;
    float u_real;
    float u_imag;
    float v_real;
    float v_imag;

    j = 0U;

    for (i = 1U; i < n; i++)
    {
        bit = n >> 1U;

        while ((j & bit) != 0U)
        {
            j ^= bit;
            bit >>= 1U;
        }

        j ^= bit;

        if (i < j)
        {
            temp = real[i];
            real[i] = real[j];
            real[j] = temp;

            temp = imag[i];
            imag[i] = imag[j];
            imag[j] = temp;
        }
    }

    for (length = 2U; length <= n; length <<= 1U)
    {
        half = length >> 1U;
        angle = -2.0f * PI / (float)length;
        step_real = cosf(angle);
        step_imag = sinf(angle);

        for (start = 0U; start < n; start += length)
        {
            w_real = 1.0f;
            w_imag = 0.0f;

            for (k = 0U; k < half; k++)
            {
                u_real = real[start + k];
                u_imag = imag[start + k];

                v_real = real[start + k + half] * w_real -
                         imag[start + k + half] * w_imag;
                v_imag = real[start + k + half] * w_imag +
                         imag[start + k + half] * w_real;

                real[start + k] = u_real + v_real;
                imag[start + k] = u_imag + v_imag;

                real[start + k + half] = u_real - v_real;
                imag[start + k + half] = u_imag - v_imag;

                next_w_real = w_real * step_real -
                              w_imag * step_imag;
                w_imag = w_real * step_imag +
                         w_imag * step_real;
                w_real = next_w_real;
            }
        }
    }
}

static float adc_code_to_ac_mv(uint16_t code, float mean_code)
{
    float voltage_mv;

    voltage_mv = ((float)code - mean_code) *
                 (ADC_VREF_MV / 4095.0f);

    voltage_mv /= FRONTEND_GAIN;
    voltage_mv *= INPUT_CAL_FACTOR;

    return voltage_mv;
}

static float parabolic_peak_delta(uint32_t bin)
{
    float left;
    float center;
    float right;
    float denominator;
    float delta;

    if ((bin == 0U) || (bin >= FFT_HALF - 1U))
    {
        return 0.0f;
    }

    left = g_fft_mag[bin - 1U];
    center = g_fft_mag[bin];
    right = g_fft_mag[bin + 1U];


    if ((left <= 1.0e-20f) ||
        (center <= 1.0e-20f) ||
        (right <= 1.0e-20f))
    {
        return 0.0f;
    }

    left = logf(left);
    center = logf(center);
    right = logf(right);

    denominator = left - 2.0f * center + right;

    if (fabsf(denominator) < 1.0e-12f)
    {
        return 0.0f;
    }

    delta = 0.5f * (left - right) / denominator;

    return clamp_float(delta, -0.5f, 0.5f);
}

static uint32_t find_local_max_bin(uint32_t center_bin, uint32_t radius)
{
    uint32_t start_bin;
    uint32_t end_bin;
    uint32_t bin;
    uint32_t best_bin;
    float best_magnitude;

    start_bin = (center_bin > radius) ?
                (center_bin - radius) : 1U;
    end_bin = center_bin + radius;

    if (end_bin >= FFT_HALF - 1U)
    {
        end_bin = FFT_HALF - 2U;
    }

    best_bin = start_bin;
    best_magnitude = g_fft_mag[start_bin];

    for (bin = start_bin + 1U; bin <= end_bin; bin++)
    {
        if (g_fft_mag[bin] > best_magnitude)
        {
            best_magnitude = g_fft_mag[bin];
            best_bin = bin;
        }
    }

    return best_bin;
}

/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */


static uint8_t solve_linear_system(
    float matrix[DIGITAL_FIT_MAX_UNKNOWNS]
                [DIGITAL_FIT_MAX_UNKNOWNS + 1U],
    uint8_t size,
    float *solution)
{
    uint8_t column;
    uint8_t row;
    uint8_t pivot_row;
    uint8_t j;
    float pivot_abs;
    float value_abs;
    float pivot;
    float factor;
    float temp;

    if ((size == 0U) ||
        (size > DIGITAL_FIT_MAX_UNKNOWNS))
    {
        return 0U;
    }

    for (column = 0U; column < size; column++)
    {
        pivot_row = column;
        pivot_abs = fabsf(matrix[column][column]);

        for (row = (uint8_t)(column + 1U);
             row < size;
             row++)
        {
            value_abs = fabsf(matrix[row][column]);

            if (value_abs > pivot_abs)
            {
                pivot_abs = value_abs;
                pivot_row = row;
            }
        }

        if (pivot_abs < 1.0e-8f)
        {
            return 0U;
        }

        if (pivot_row != column)
        {
            for (j = column; j <= size; j++)
            {
                temp = matrix[column][j];
                matrix[column][j] =
                    matrix[pivot_row][j];
                matrix[pivot_row][j] = temp;
            }
        }

        pivot = matrix[column][column];

        for (j = column; j <= size; j++)
        {
            matrix[column][j] /= pivot;
        }

        for (row = 0U; row < size; row++)
        {
            if (row == column)
            {
                continue;
            }

            factor = matrix[row][column];

            for (j = column; j <= size; j++)
            {
                matrix[row][j] -=
                    factor * matrix[column][j];
            }
        }
    }

    for (row = 0U; row < size; row++)
    {
        solution[row] = matrix[row][size];
    }

    return 1U;
}


static uint8_t digital_float_is_valid(float value)
{
    return (uint8_t)((value == value) &&
                     (value > -1.0e20f) &&
                     (value < 1.0e20f));
}

static void digital_oscillator_prepare(float frequency_hz,
                                       float *cos_step,
                                       float *sin_step)
{
    float angle;

    angle = 2.0f * PI * frequency_hz /
            ADC_SAMPLE_RATE_HZ;

    *cos_step = cosf(angle);
    *sin_step = sinf(angle);
}

static void digital_oscillator_advance(float *cos_state,
                                       float *sin_state,
                                       float cos_step,
                                       float sin_step)
{
    float next_cos;

    next_cos = *cos_state * cos_step -
               *sin_state * sin_step;

    *sin_state = *cos_state * sin_step +
                 *sin_state * cos_step;
    *cos_state = next_cos;
}

static void digital_oscillator_normalize(float *cos_state,
                                         float *sin_state)
{
    float magnitude_square;
    float inverse_magnitude;

    magnitude_square =
        *cos_state * *cos_state +
        *sin_state * *sin_state;

    if ((magnitude_square > 0.5f) &&
        (magnitude_square < 1.5f))
    {
        inverse_magnitude =
            1.0f / sqrtf(magnitude_square);

        *cos_state *= inverse_magnitude;
        *sin_state *= inverse_magnitude;
    }
}

static uint8_t fit_harmonic_model_internal(
    signal_result_t *result,
    float mean_code,
    uint8_t reject_interference,
    float interference_frequency_hz,
    float *residual_rms_out,
    float *interference_amplitude_out)
{
    float normal[DIGITAL_FIT_MAX_UNKNOWNS]
                [DIGITAL_FIT_MAX_UNKNOWNS + 1U];
    float solution[DIGITAL_FIT_MAX_UNKNOWNS];
    float robust_solution[DIGITAL_FIT_MAX_UNKNOWNS];
    float basis[DIGITAL_FIT_MAX_UNKNOWNS];
    float cos_step[MAX_COMPONENTS + 1U];
    float sin_step[MAX_COMPONENTS + 1U];
    float cos_state[MAX_COMPONENTS + 1U];
    float sin_state[MAX_COMPONENTS + 1U];
    float tone_frequency[MAX_COMPONENTS + 1U];
    uint8_t unknown_count;
    uint8_t interference_index;
    uint8_t tone_count;
    uint8_t tone;
    uint8_t component;
    uint8_t row;
    uint8_t column;
    uint32_t sample;

    float value_mv;
    float model_mv;
    float residual_mv;
    float residual_square_sum;
    float residual_abs_sum;
    float huber_delta;
    float weight;
    float amplitude;
    float rms_square;
    float reconstruction;
    float minimum;
    float maximum;
    float reconstruction_cos[MAX_COMPONENTS];
    float reconstruction_sin[MAX_COMPONENTS];
    float reconstruction_cos_step[MAX_COMPONENTS];
    float reconstruction_sin_step[MAX_COMPONENTS];
    float next_cos;
    uint32_t reconstruction_index;
    uint8_t robust_solution_valid;

    memset(normal, 0, sizeof(normal));
    memset(solution, 0, sizeof(solution));
    memset(robust_solution, 0, sizeof(robust_solution));
    memset(basis, 0, sizeof(basis));

    if (residual_rms_out != NULL)
    {
        *residual_rms_out = 0.0f;
    }

    if (interference_amplitude_out != NULL)
    {
        *interference_amplitude_out = 0.0f;
    }

    interference_index =
        (uint8_t)(2U * result->component_count);

    tone_count = result->component_count;
    unknown_count =
        (uint8_t)(interference_index + 1U);

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        tone_frequency[component] =
            result->base_freq_hz *
            (float)result->harmonic[component];
    }

    if (reject_interference)
    {
        tone_frequency[tone_count] =
            interference_frequency_hz;
        tone_count++;
        unknown_count =
            (uint8_t)(unknown_count + 2U);
    }

    if ((unknown_count > DIGITAL_FIT_MAX_UNKNOWNS) ||
        (tone_count > MAX_COMPONENTS + 1U))
    {
        return 0U;
    }

    for (tone = 0U; tone < tone_count; tone++)
    {
        digital_oscillator_prepare(tone_frequency[tone],
                                   &cos_step[tone],
                                   &sin_step[tone]);
        cos_state[tone] = 1.0f;
        sin_state[tone] = 0.0f;
    }

    /* First, unweighted least-squares fit. */
    for (sample = 0U; sample < FFT_N; sample++)
    {
        value_mv =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code);

        for (tone = 0U; tone < tone_count; tone++)
        {
            basis[2U * tone] = cos_state[tone];
            basis[2U * tone + 1U] = sin_state[tone];
        }

        basis[unknown_count - 1U] = 1.0f;

        for (row = 0U; row < unknown_count; row++)
        {
            normal[row][unknown_count] +=
                basis[row] * value_mv;

            for (column = 0U;
                 column < unknown_count;
                 column++)
            {
                normal[row][column] +=
                    basis[row] * basis[column];
            }
        }

        for (tone = 0U; tone < tone_count; tone++)
        {
            digital_oscillator_advance(&cos_state[tone],
                                       &sin_state[tone],
                                       cos_step[tone],
                                       sin_step[tone]);

            if ((sample & 255U) == 255U)
            {
                digital_oscillator_normalize(
                    &cos_state[tone],
                    &sin_state[tone]);
            }
        }
    }

    if (!solve_linear_system(normal,
                             unknown_count,
                             solution))
    {
        return 0U;
    }

#if (DIGITAL_ROBUST_FIT_ENABLE != 0U)
    /*
     * Compute first-pass residuals, then execute one Huber-weighted pass.
     * g_fft_re is reused as scratch, so no additional FFT_N-point buffer is
     * added to SRAM.
     */
    for (tone = 0U; tone < tone_count; tone++)
    {
        cos_state[tone] = 1.0f;
        sin_state[tone] = 0.0f;
    }

    residual_abs_sum = 0.0f;

    for (sample = 0U; sample < FFT_N; sample++)
    {
        value_mv =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code);
        model_mv = solution[unknown_count - 1U];

        for (tone = 0U; tone < tone_count; tone++)
        {
            model_mv +=
                solution[2U * tone] * cos_state[tone] +
                solution[2U * tone + 1U] * sin_state[tone];
        }

        residual_mv = value_mv - model_mv;
        g_fft_re[sample] = residual_mv;
        residual_abs_sum += fabsf(residual_mv);

        for (tone = 0U; tone < tone_count; tone++)
        {
            digital_oscillator_advance(&cos_state[tone],
                                       &sin_state[tone],
                                       cos_step[tone],
                                       sin_step[tone]);
        }
    }

    huber_delta =
        DIGITAL_HUBER_SCALE *
        residual_abs_sum / (float)FFT_N;

    if (huber_delta < DIGITAL_HUBER_MIN_DELTA_MV)
    {
        huber_delta = DIGITAL_HUBER_MIN_DELTA_MV;
    }

    memset(normal, 0, sizeof(normal));

    for (tone = 0U; tone < tone_count; tone++)
    {
        cos_state[tone] = 1.0f;
        sin_state[tone] = 0.0f;
    }

    for (sample = 0U; sample < FFT_N; sample++)
    {
        value_mv =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code);
        residual_mv = fabsf(g_fft_re[sample]);

        if (residual_mv <= huber_delta)
        {
            weight = 1.0f;
        }
        else
        {
            weight = huber_delta / residual_mv;
        }

        for (tone = 0U; tone < tone_count; tone++)
        {
            basis[2U * tone] = cos_state[tone];
            basis[2U * tone + 1U] = sin_state[tone];
        }

        basis[unknown_count - 1U] = 1.0f;

        for (row = 0U; row < unknown_count; row++)
        {
            normal[row][unknown_count] +=
                weight * basis[row] * value_mv;

            for (column = 0U;
                 column < unknown_count;
                 column++)
            {
                normal[row][column] +=
                    weight * basis[row] * basis[column];
            }
        }

        for (tone = 0U; tone < tone_count; tone++)
        {
            digital_oscillator_advance(&cos_state[tone],
                                       &sin_state[tone],
                                       cos_step[tone],
                                       sin_step[tone]);
        }
    }

    robust_solution_valid =
        solve_linear_system(normal,
                            unknown_count,
                            robust_solution);

    if (robust_solution_valid)
    {
        memcpy(solution,
               robust_solution,
               sizeof(solution));
    }
#else
    robust_solution_valid = 0U;
    (void)robust_solution_valid;
    (void)residual_abs_sum;
    (void)huber_delta;
    (void)weight;
#endif

    /* Final residual RMS for model-selection and diagnostics. */
    for (tone = 0U; tone < tone_count; tone++)
    {
        cos_state[tone] = 1.0f;
        sin_state[tone] = 0.0f;
    }

    residual_square_sum = 0.0f;

    for (sample = 0U; sample < FFT_N; sample++)
    {
        value_mv =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code);
        model_mv = solution[unknown_count - 1U];

        for (tone = 0U; tone < tone_count; tone++)
        {
            model_mv +=
                solution[2U * tone] * cos_state[tone] +
                solution[2U * tone + 1U] * sin_state[tone];
        }

        residual_mv = value_mv - model_mv;
        residual_square_sum += residual_mv * residual_mv;

        for (tone = 0U; tone < tone_count; tone++)
        {
            digital_oscillator_advance(&cos_state[tone],
                                       &sin_state[tone],
                                       cos_step[tone],
                                       sin_step[tone]);
        }
    }

    if (residual_rms_out != NULL)
    {
        *residual_rms_out =
            sqrtf(residual_square_sum /
                  (float)FFT_N);
    }

    if (reject_interference &&
        (interference_amplitude_out != NULL))
    {
        *interference_amplitude_out =
            sqrtf(solution[interference_index] *
                  solution[interference_index] +
                  solution[interference_index + 1U] *
                  solution[interference_index + 1U]);
    }

    rms_square = 0.0f;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        result->cos_coef[component] =
            solution[2U * component];
        result->sin_coef[component] =
            solution[2U * component + 1U];

        amplitude =
            sqrtf(result->cos_coef[component] *
                  result->cos_coef[component] +
                  result->sin_coef[component] *
                  result->sin_coef[component]);

        if (!digital_float_is_valid(amplitude))
        {
            return 0U;
        }

        result->amplitude_mv[component] = amplitude;
        rms_square += 0.5f * amplitude * amplitude;
    }

    result->urms_mv = sqrtf(rms_square);

    minimum = 1.0e30f;
    maximum = -1.0e30f;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        float reconstruction_angle;

        reconstruction_angle =
            2.0f * PI *
            (float)result->harmonic[component] /
            4096.0f;

        reconstruction_cos_step[component] =
            cosf(reconstruction_angle);
        reconstruction_sin_step[component] =
            sinf(reconstruction_angle);
        reconstruction_cos[component] = 1.0f;
        reconstruction_sin[component] = 0.0f;
    }

    for (reconstruction_index = 0U;
         reconstruction_index < 4096U;
         reconstruction_index++)
    {
        reconstruction = 0.0f;

        for (component = 0U;
             component < result->component_count;
             component++)
        {
            reconstruction +=
                result->cos_coef[component] *
                reconstruction_cos[component] +
                result->sin_coef[component] *
                reconstruction_sin[component];

            next_cos =
                reconstruction_cos[component] *
                reconstruction_cos_step[component] -
                reconstruction_sin[component] *
                reconstruction_sin_step[component];

            reconstruction_sin[component] =
                reconstruction_cos[component] *
                reconstruction_sin_step[component] +
                reconstruction_sin[component] *
                reconstruction_cos_step[component];
            reconstruction_cos[component] = next_cos;
        }

        if (reconstruction < minimum)
        {
            minimum = reconstruction;
        }

        if (reconstruction > maximum)
        {
            maximum = reconstruction;
        }
    }

    result->wave_min_mv = minimum;
    result->wave_max_mv = maximum;
    result->upp_mv = maximum - minimum;

    if ((!digital_float_is_valid(result->upp_mv)) ||
        (!digital_float_is_valid(result->urms_mv)))
    {
        return 0U;
    }

    return 1U;
}

static uint8_t fit_harmonic_model(signal_result_t *result,
                                  float mean_code,
                                  float *residual_rms_out)
{
    return fit_harmonic_model_internal(result,
                                       mean_code,
                                       0U,
                                       0.0f,
                                       residual_rms_out,
                                       NULL);
}

static uint8_t fit_harmonic_model_reject_tone(
    signal_result_t *result,
    float mean_code,
    float interference_frequency_hz,
    float *residual_rms_out,
    float *interference_amplitude_out)
{
    return fit_harmonic_model_internal(
        result,
        mean_code,
        1U,
        interference_frequency_hz,
        residual_rms_out,
        interference_amplitude_out);
}

static uint8_t digital_filtered_result_is_safe(
    const signal_result_t *baseline,
    const signal_result_t *filtered,
    float baseline_residual_rms,
    float filtered_residual_rms,
    float interference_amplitude_mv)
{
    uint8_t component;
    float required_residual;

    if ((baseline == NULL) ||
        (filtered == NULL))
    {
        return 0U;
    }

    if ((baseline->component_count == 0U) ||
        (baseline->component_count !=
         filtered->component_count))
    {
        return 0U;
    }

    if ((!digital_float_is_valid(baseline_residual_rms)) ||
        (!digital_float_is_valid(filtered_residual_rms)) ||
        (!digital_float_is_valid(interference_amplitude_mv)))
    {
        return 0U;
    }

    required_residual =
        baseline_residual_rms *
        (1.0f -
         DIGITAL_FILTER_MIN_RESIDUAL_REDUCTION);

    if ((baseline_residual_rms < 0.2f) ||
        (filtered_residual_rms >= required_residual) ||
        (interference_amplitude_mv <
         DIGITAL_ALIAS_MIN_PEAK_MV) ||
        (interference_amplitude_mv >
         DIGITAL_ALIAS_MAX_CREDIBLE_PEAK_MV))
    {
        return 0U;
    }

    for (component = 0U;
         component < baseline->component_count;
         component++)
    {
        if (baseline->harmonic[component] !=
            filtered->harmonic[component])
        {
            return 0U;
        }

        if ((!digital_float_is_valid(
                 filtered->amplitude_mv[component])) ||
            (filtered->amplitude_mv[component] < 0.0f) ||
            (filtered->amplitude_mv[component] >
             DIGITAL_TARGET_MAX_AMPLITUDE_MV) ||
            (fabsf(filtered->amplitude_mv[component] -
                   baseline->amplitude_mv[component]) >
             DIGITAL_TARGET_MAX_CHANGE_MV))
        {
            return 0U;
        }
    }

    if ((!digital_float_is_valid(filtered->upp_mv)) ||
        (!digital_float_is_valid(filtered->urms_mv)) ||
        (filtered->upp_mv < 0.0f) ||
        (filtered->upp_mv > 800.0f) ||
        (filtered->urms_mv < 0.0f) ||
        (filtered->urms_mv > 400.0f) ||
        (fabsf(filtered->upp_mv -
               baseline->upp_mv) >
         DIGITAL_UPP_MAX_CHANGE_MV) ||
        (fabsf(filtered->urms_mv -
               baseline->urms_mv) >
         DIGITAL_RMS_MAX_CHANGE_MV))
    {
        return 0U;
    }

    return 1U;
}

/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */


/* -------------------------------------------------------------------------- */
/* Analog-filter pass-band compensation                                       */
/* -------------------------------------------------------------------------- */

static uint8_t hybrid_filter_response_at(
    float frequency_hz,
    float *gain,
    float *phase_deg)
{
#if (HYBRID_ANALOG_FILTER_ENABLE == 0U) || \
    (HYBRID_ANALOG_MAG_COMP_ENABLE == 0U)
    (void)frequency_hz;

    if (gain != NULL)
    {
        *gain = 1.0f;
    }

    if (phase_deg != NULL)
    {
        *phase_deg = 0.0f;
    }

    return 1U;
#else
    uint8_t index;
    float ratio;
    float local_gain;
    float local_phase;

    if ((gain == NULL) ||
        (phase_deg == NULL))
    {
        return 0U;
    }

    if (frequency_hz <=
        g_hybrid_filter_frequency_hz[0U])
    {
        local_gain =
            g_hybrid_filter_gain[0U];
        local_phase =
            g_hybrid_filter_phase_deg[0U];
    }
    else if (frequency_hz >=
             g_hybrid_filter_frequency_hz[
                 HYBRID_ANALOG_CAL_POINT_COUNT - 1U])
    {
        local_gain =
            g_hybrid_filter_gain[
                HYBRID_ANALOG_CAL_POINT_COUNT - 1U];
        local_phase =
            g_hybrid_filter_phase_deg[
                HYBRID_ANALOG_CAL_POINT_COUNT - 1U];
    }
    else
    {
        local_gain = 1.0f;
        local_phase = 0.0f;

        for (index = 0U;
             index <
             HYBRID_ANALOG_CAL_POINT_COUNT - 1U;
             index++)
        {
            if (frequency_hz <=
                g_hybrid_filter_frequency_hz[
                    index + 1U])
            {
                ratio =
                    (frequency_hz -
                     g_hybrid_filter_frequency_hz[index]) /
                    (g_hybrid_filter_frequency_hz[
                         index + 1U] -
                     g_hybrid_filter_frequency_hz[index]);

                local_gain =
                    g_hybrid_filter_gain[index] +
                    ratio *
                    (g_hybrid_filter_gain[index + 1U] -
                     g_hybrid_filter_gain[index]);

                local_phase =
                    g_hybrid_filter_phase_deg[index] +
                    ratio *
                    (g_hybrid_filter_phase_deg[index + 1U] -
                     g_hybrid_filter_phase_deg[index]);

                break;
            }
        }
    }

    if ((!digital_float_is_valid(local_gain)) ||
        (!digital_float_is_valid(local_phase)) ||
        (local_gain < HYBRID_ANALOG_MIN_VALID_GAIN) ||
        (local_gain > HYBRID_ANALOG_MAX_VALID_GAIN) ||
        ((1.0f / local_gain) >
         HYBRID_ANALOG_MAX_CORRECTION))
    {
        return 0U;
    }

#if (HYBRID_ANALOG_PHASE_COMP_ENABLE == 0U)
    local_phase = 0.0f;
#endif

    *gain = local_gain;
    *phase_deg = local_phase;

    return 1U;
#endif
}

static float amplitude_linearity_factor(float peak_amplitude_mv)
{
#if (AMPLITUDE_LINEARITY_COMP_ENABLE == 0U)
    (void)peak_amplitude_mv;
    return 1.0f;
#else
    float ratio;
    float factor;

    if ((!digital_float_is_valid(peak_amplitude_mv)) ||
        (peak_amplitude_mv <=
         AMPLITUDE_LINEARITY_START_PEAK_MV))
    {
        return 1.0f;
    }

    ratio =
        (peak_amplitude_mv -
         AMPLITUDE_LINEARITY_START_PEAK_MV) /
        (AMPLITUDE_LINEARITY_FULL_PEAK_MV -
         AMPLITUDE_LINEARITY_START_PEAK_MV);

    if (ratio < 0.0f)
    {
        ratio = 0.0f;
    }
    else if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }

    factor =
        1.0f +
        ratio *
        (AMPLITUDE_LINEARITY_HIGH_FACTOR - 1.0f);

    if (factor > AMPLITUDE_LINEARITY_MAX_FACTOR)
    {
        factor = AMPLITUDE_LINEARITY_MAX_FACTOR;
    }

    if ((!digital_float_is_valid(factor)) ||
        (factor < 1.0f))
    {
        return 1.0f;
    }

    return factor;
#endif
}

static float amplitude_residual_factor_at(
    float frequency_hz,
    float peak_amplitude_mv)
{
#if (AMPLITUDE_RESIDUAL_COMP_ENABLE == 0U)
    (void)frequency_hz;
    (void)peak_amplitude_mv;
    return 1.0f;
#else
    uint8_t frequency_index;
    uint8_t level_index;
    float frequency_ratio;
    float level_ratio;
    float factor_low;
    float factor_high;
    float factor;

    if ((!digital_float_is_valid(frequency_hz)) ||
        (!digital_float_is_valid(peak_amplitude_mv)) ||
        (frequency_hz <= 0.0f) ||
        (peak_amplitude_mv <= 0.0f))
    {
        return 1.0f;
    }

    if (frequency_hz <=
        g_amplitude_residual_frequency_hz[0U])
    {
        frequency_index = 0U;
        frequency_ratio = 0.0f;
    }
    else if (frequency_hz >=
             g_amplitude_residual_frequency_hz[
                 AMPLITUDE_RESIDUAL_FREQ_COUNT - 1U])
    {
        frequency_index =
            AMPLITUDE_RESIDUAL_FREQ_COUNT - 2U;
        frequency_ratio = 1.0f;
    }
    else
    {
        frequency_index = 0U;
        frequency_ratio = 0.0f;

        while (frequency_index <
               AMPLITUDE_RESIDUAL_FREQ_COUNT - 1U)
        {
            if (frequency_hz <=
                g_amplitude_residual_frequency_hz[
                    frequency_index + 1U])
            {
                frequency_ratio =
                    (frequency_hz -
                     g_amplitude_residual_frequency_hz[
                         frequency_index]) /
                    (g_amplitude_residual_frequency_hz[
                         frequency_index + 1U] -
                     g_amplitude_residual_frequency_hz[
                         frequency_index]);
                break;
            }

            frequency_index++;
        }
    }

    if (peak_amplitude_mv <=
        g_amplitude_residual_peak_mv[0U])
    {
        level_index = 0U;
        level_ratio = 0.0f;
    }
    else if (peak_amplitude_mv >=
             g_amplitude_residual_peak_mv[
                 AMPLITUDE_RESIDUAL_LEVEL_COUNT - 1U])
    {
        level_index =
            AMPLITUDE_RESIDUAL_LEVEL_COUNT - 2U;
        level_ratio = 1.0f;
    }
    else
    {
        level_index = 0U;
        level_ratio = 0.0f;

        while (level_index <
               AMPLITUDE_RESIDUAL_LEVEL_COUNT - 1U)
        {
            if (peak_amplitude_mv <=
                g_amplitude_residual_peak_mv[
                    level_index + 1U])
            {
                level_ratio =
                    (peak_amplitude_mv -
                     g_amplitude_residual_peak_mv[
                         level_index]) /
                    (g_amplitude_residual_peak_mv[
                         level_index + 1U] -
                     g_amplitude_residual_peak_mv[
                         level_index]);
                break;
            }

            level_index++;
        }
    }

    factor_low =
        g_amplitude_residual_factor
            [level_index][frequency_index] +
        frequency_ratio *
        (g_amplitude_residual_factor
             [level_index][frequency_index + 1U] -
         g_amplitude_residual_factor
             [level_index][frequency_index]);

    factor_high =
        g_amplitude_residual_factor
            [level_index + 1U][frequency_index] +
        frequency_ratio *
        (g_amplitude_residual_factor
             [level_index + 1U][frequency_index + 1U] -
         g_amplitude_residual_factor
             [level_index + 1U][frequency_index]);

    factor =
        factor_low +
        level_ratio * (factor_high - factor_low);

    if ((!digital_float_is_valid(factor)) ||
        (factor < AMPLITUDE_RESIDUAL_MIN_FACTOR) ||
        (factor > AMPLITUDE_RESIDUAL_MAX_FACTOR))
    {
        return 1.0f;
    }

    return factor;
#endif
}


static uint8_t hybrid_apply_analog_filter_compensation(
    signal_result_t *result)
{
#if (HYBRID_ANALOG_FILTER_ENABLE == 0U) || \
    (HYBRID_ANALOG_MAG_COMP_ENABLE == 0U)
    (void)result;
    return 1U;
#else
    signal_result_t original;
    uint8_t component;
    float frequency_hz;
    float gain;
    float phase_deg;
    float phase_rad;
    float cosine;
    float sine;
    float output_cos;
    float output_sin;
    float corrected_cos;
    float corrected_sin;
    float corrected_amplitude;
    float linearity_factor;
    float residual_factor;

    if ((result == NULL) ||
        (result->component_count == 0U) ||
        (!digital_float_is_valid(result->base_freq_hz)) ||
        (result->base_freq_hz <= 0.0f))
    {
        return 0U;
    }

    original = *result;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        frequency_hz =
            result->base_freq_hz *
            (float)result->harmonic[component];

        if (!hybrid_filter_response_at(
                frequency_hz,
                &gain,
                &phase_deg))
        {
            *result = original;
            return 0U;
        }

        phase_rad =
            phase_deg * (PI / 180.0f);
        cosine = cosf(phase_rad);
        sine = sinf(phase_rad);

        output_cos =
            result->cos_coef[component];
        output_sin =
            result->sin_coef[component];

        /*
         * Coefficient convention:
         * y = C cos(wt) + S sin(wt), complex phasor Z = C - jS.
         * The analog filter output is H*Z.  Apply inverse H here.
         */
        corrected_cos =
            (output_cos * cosine -
             output_sin * sine) /
            gain;

        corrected_sin =
            (output_cos * sine +
             output_sin * cosine) /
            gain;

        if ((!digital_float_is_valid(corrected_cos)) ||
            (!digital_float_is_valid(corrected_sin)))
        {
            *result = original;
            return 0U;
        }

        corrected_amplitude =
            sqrtf(corrected_cos * corrected_cos +
                  corrected_sin * corrected_sin);

        linearity_factor =
            amplitude_linearity_factor(
                corrected_amplitude);

        corrected_cos *= linearity_factor;
        corrected_sin *= linearity_factor;
        corrected_amplitude *= linearity_factor;

        residual_factor =
            amplitude_residual_factor_at(
                frequency_hz,
                corrected_amplitude);

        corrected_cos *= residual_factor;
        corrected_sin *= residual_factor;

        if ((!digital_float_is_valid(corrected_cos)) ||
            (!digital_float_is_valid(corrected_sin)))
        {
            *result = original;
            return 0U;
        }

        result->cos_coef[component] =
            corrected_cos;
        result->sin_coef[component] =
            corrected_sin;
    }

    recompute_result_metrics(result);

    if ((!digital_float_is_valid(result->upp_mv)) ||
        (!digital_float_is_valid(result->urms_mv)) ||
        (result->upp_mv >
         HYBRID_ANALOG_MAX_OUTPUT_UPP_MV))
    {
        *result = original;
        return 0U;
    }

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        if ((!digital_float_is_valid(
                 result->amplitude_mv[component])) ||
            (result->amplitude_mv[component] >
             HYBRID_ANALOG_MAX_OUTPUT_AMPLITUDE_MV))
        {
            *result = original;
            return 0U;
        }
    }

    return 1U;
#endif
}


static uint8_t digital_frequency_is_harmonic_guarded(
    const signal_result_t *result,
    float frequency_hz,
    float guard_hz)
{
    uint8_t harmonic;
    float harmonic_frequency;

    for (harmonic = 1U;
         harmonic <= MAX_HARMONIC;
         harmonic++)
    {
        harmonic_frequency =
            result->base_freq_hz *
            (float)harmonic;

        if (harmonic_frequency >
            SIGNAL_MAX_FREQ_HZ + guard_hz)
        {
            break;
        }

        if (fabsf(frequency_hz -
                  harmonic_frequency) <= guard_hz)
        {
            return 1U;
        }
    }

    return 0U;
}

static uint8_t find_residual_interference_frequency(
    const signal_result_t *result,
    float mean_code,
    float *interference_frequency_hz)
{
#if (DIGITAL_ALIAS_REJECTION_ENABLE == 0U)
    (void)result;
    (void)mean_code;
    (void)interference_frequency_hz;
    return 0U;
#else
    uint32_t sample;
    uint32_t bin;
    uint32_t min_bin;
    uint32_t max_bin;
    uint32_t best_bin;
    uint32_t noise_count;

    uint8_t component;
    float frequency_step;
    float value_mv;
    float model_mv;
    float frequency_hz;
    float guard_hz;
    float noise_sum;
    float noise_floor;
    float threshold;
    float best_magnitude;

    if ((!result->valid) &&
        (result->component_count == 0U))
    {
        return 0U;
    }

    {
        float residual_cos_step[MAX_COMPONENTS];
        float residual_sin_step[MAX_COMPONENTS];
        float residual_cos_state[MAX_COMPONENTS];
        float residual_sin_state[MAX_COMPONENTS];

        for (component = 0U;
             component < result->component_count;
             component++)
        {
            digital_oscillator_prepare(
                result->base_freq_hz *
                (float)result->harmonic[component],
                &residual_cos_step[component],
                &residual_sin_step[component]);
            residual_cos_state[component] = 1.0f;
            residual_sin_state[component] = 0.0f;
        }

        for (sample = 0U; sample < FFT_N; sample++)
        {
            value_mv =
                adc_code_to_ac_mv(
                    ADC_SourceData[sample],
                    mean_code);

            model_mv = 0.0f;

            for (component = 0U;
                 component < result->component_count;
                 component++)
            {
                model_mv +=
                    result->cos_coef[component] *
                    residual_cos_state[component] +
                    result->sin_coef[component] *
                    residual_sin_state[component];

                digital_oscillator_advance(
                    &residual_cos_state[component],
                    &residual_sin_state[component],
                    residual_cos_step[component],
                    residual_sin_step[component]);
            }

            g_fft_re[sample] =
                (value_mv - model_mv) *
                g_hann[sample];
            g_fft_im[sample] = 0.0f;
        }
    }

    fft_radix2(g_fft_re, g_fft_im, FFT_N);

    for (bin = 0U; bin < FFT_HALF; bin++)
    {
        g_fft_mag[bin] =
            2.0f *
            sqrtf(g_fft_re[bin] * g_fft_re[bin] +
                  g_fft_im[bin] * g_fft_im[bin]) /
            g_window_sum;
    }

    frequency_step =
        ADC_SAMPLE_RATE_HZ / (float)FFT_N;

    min_bin =
        (uint32_t)(DIGITAL_ALIAS_SEARCH_MIN_HZ /
                   frequency_step);

    if (min_bin < 2U)
    {
        min_bin = 2U;
    }

    max_bin = FFT_HALF - 3U;

    guard_hz =
        (float)DIGITAL_ALIAS_GUARD_BINS *
        frequency_step;

    if (guard_hz < 1000.0f)
    {
        guard_hz = 1000.0f;
    }

    noise_sum = 0.0f;
    noise_count = 0U;

    for (bin = min_bin; bin <= max_bin; bin++)
    {
        frequency_hz = (float)bin *
                       frequency_step;

        if (!digital_frequency_is_harmonic_guarded(
                result,
                frequency_hz,
                guard_hz))
        {
            noise_sum += g_fft_mag[bin];
            noise_count++;
        }
    }

    if (noise_count == 0U)
    {
        return 0U;
    }

    noise_floor =
        noise_sum / (float)noise_count;

    threshold =
        noise_floor * DIGITAL_ALIAS_NOISE_RATIO;

    if (threshold < DIGITAL_ALIAS_MIN_PEAK_MV)
    {
        threshold = DIGITAL_ALIAS_MIN_PEAK_MV;
    }

    best_bin = 0U;
    best_magnitude = 0.0f;

    for (bin = min_bin + 1U;
         bin < max_bin;
         bin++)
    {
        frequency_hz =
            ((float)bin +
             parabolic_peak_delta(bin)) *
            frequency_step;

        if (digital_frequency_is_harmonic_guarded(
                result,
                frequency_hz,
                guard_hz))
        {
            continue;
        }

        if ((g_fft_mag[bin] > g_fft_mag[bin - 1U]) &&
            (g_fft_mag[bin] >= g_fft_mag[bin + 1U]) &&
            (g_fft_mag[bin] > best_magnitude))
        {
            best_magnitude = g_fft_mag[bin];
            best_bin = bin;
        }
    }

    if ((best_bin == 0U) ||
        (best_magnitude < threshold))
    {
        return 0U;
    }

    *interference_frequency_hz =
        ((float)best_bin +
         parabolic_peak_delta(best_bin)) *
        frequency_step;

    return 1U;
#endif
}


static void remove_subthreshold_harmonics(signal_result_t *result)
{
    uint8_t read_index;
    uint8_t write_index;

    if (result->component_count <= 1U)
    {
        return;
    }

    write_index = 1U;

    for (read_index = 1U;
         read_index < result->component_count;
         read_index++)
    {
        if (result->amplitude_mv[read_index] >=
            HARMONIC_MIN_PEAK_MV)
        {
            if (write_index != read_index)
            {
                result->harmonic[write_index] =
                    result->harmonic[read_index];
                result->amplitude_mv[write_index] =
                    result->amplitude_mv[read_index];
                result->cos_coef[write_index] =
                    result->cos_coef[read_index];
                result->sin_coef[write_index] =
                    result->sin_coef[read_index];
            }

            write_index++;
        }
    }

    for (read_index = write_index;
         read_index < MAX_COMPONENTS;
         read_index++)
    {
        result->harmonic[read_index] = 0U;
        result->amplitude_mv[read_index] = 0.0f;
        result->cos_coef[read_index] = 0.0f;
        result->sin_coef[read_index] = 0.0f;
    }

    if (write_index != result->component_count)
    {
        result->component_count = write_index;
        recompute_result_metrics(result);
    }
}


/* 对一帧 ADC 数据进行频谱、幅度和谐波分析。 */
static void analyze_signal(signal_result_t *result)
{
    uint32_t sample;
    uint32_t bin;
    uint32_t min_bin;
    uint32_t max_bin;
    uint32_t maximum_bin;

    uint32_t peak_bins[MAX_PEAKS];
    uint32_t peak_count;
    uint32_t candidate;
    uint32_t other;
    uint32_t best_base_bin;
    uint32_t expected_bin;
    uint32_t local_bin;

    uint64_t code_sum;
    float mean_code;
    float frequency_step;
    float maximum_magnitude;
    float threshold;

    float raw_value_mv;
    float raw_min_mv;
    float raw_max_mv;
    float raw_rms_mv;
    float raw_square_sum;
    float candidate_frequency;
    float other_frequency;
    float ratio;
    float nearest_harmonic;
    float tolerance_hz;
    float score;
    float best_score;
    uint8_t match_count;
    uint8_t best_match_count;
    float initial_base_frequency;
    float refined_base_sum;
    float refined_weight_sum;
    float refined_weight;
    uint8_t refined_harmonic;
    float expected_frequency;
    float local_magnitude;

    uint8_t selected_harmonic[MAX_HARMONIC];
    float selected_magnitude[MAX_HARMONIC];
    uint8_t selected_count;
    uint8_t harmonic;
    uint8_t index;
    uint8_t component;
    uint8_t weakest;
    uint8_t temp_harmonic;

    float interference_frequency_hz;
    float baseline_residual_rms;
    float filtered_residual_rms;
    float interference_amplitude_mv;
    signal_result_t baseline_result;
    signal_result_t filtered_result;

    memset(result, 0, sizeof(*result));
    g_frame_strongest_peak_mv = 0.0f;
    g_frame_strongest_freq_hz = 0.0f;

    code_sum = 0U;

    for (sample = 0U; sample < FFT_N; sample++)
    {
        code_sum += ADC_SourceData[sample];
    }

    mean_code = (float)code_sum / (float)FFT_N;


    raw_min_mv = 1.0e30f;
    raw_max_mv = -1.0e30f;
    raw_square_sum = 0.0f;

    for (sample = 0U; sample < FFT_N; sample++)
    {
        raw_value_mv =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code);

        if (raw_value_mv < raw_min_mv)
        {
            raw_min_mv = raw_value_mv;
        }

        if (raw_value_mv > raw_max_mv)
        {
            raw_max_mv = raw_value_mv;
        }

        raw_square_sum +=
            raw_value_mv * raw_value_mv;
    }

    raw_rms_mv =
        sqrtf(raw_square_sum / (float)FFT_N);

    if (((raw_max_mv - raw_min_mv) <
         NO_SIGNAL_UPP_MV) ||
        (raw_rms_mv < NO_SIGNAL_RMS_MV))
    {
        return;
    }

    for (sample = 0U; sample < FFT_N; sample++)
    {
        g_fft_re[sample] =
            adc_code_to_ac_mv(ADC_SourceData[sample],
                              mean_code) *
            g_hann[sample];
        g_fft_im[sample] = 0.0f;
    }

    fft_radix2(g_fft_re, g_fft_im, FFT_N);

    for (bin = 0U; bin < FFT_HALF; bin++)
    {
        g_fft_mag[bin] =
            2.0f *
            sqrtf(g_fft_re[bin] * g_fft_re[bin] +
                  g_fft_im[bin] * g_fft_im[bin]) /
            g_window_sum;
    }

    frequency_step =
        ADC_SAMPLE_RATE_HZ / (float)FFT_N;

    min_bin =
        (uint32_t)(SIGNAL_MIN_FREQ_HZ /
                   frequency_step);


    max_bin =
        (uint32_t)(SIGNAL_MAX_FREQ_HZ /
                   frequency_step + 2.5f);

    if (min_bin < 2U)
    {
        min_bin = 2U;
    }

    if (max_bin >= FFT_HALF - 2U)
    {
        max_bin = FFT_HALF - 3U;
    }

    maximum_magnitude = 0.0f;
    maximum_bin = min_bin;

    for (bin = min_bin; bin <= max_bin; bin++)
    {
        if (g_fft_mag[bin] > maximum_magnitude)
        {
            maximum_magnitude = g_fft_mag[bin];
            maximum_bin = bin;
        }
    }

    g_frame_strongest_peak_mv = maximum_magnitude;
    g_frame_strongest_freq_hz =
        ((float)maximum_bin +
         parabolic_peak_delta(maximum_bin)) *
        frequency_step;

    threshold = maximum_magnitude * 0.015f;

    if (threshold < 0.8f)
    {
        threshold = 0.8f;
    }

    if (maximum_magnitude < SPECTRUM_MIN_PEAK_MV)
    {
        return;
    }

    peak_count = 0U;

    for (bin = min_bin + 1U; bin < max_bin; bin++)
    {
        if ((g_fft_mag[bin] > g_fft_mag[bin - 1U]) &&
            (g_fft_mag[bin] >= g_fft_mag[bin + 1U]) &&
            (g_fft_mag[bin] >= threshold))
        {
            if (peak_count < MAX_PEAKS)
            {
                peak_bins[peak_count] = bin;
                peak_count++;
            }
        }
    }

    if (peak_count == 0U)
    {
        return;
    }


    best_score = -1.0f;
    best_match_count = 0U;
    best_base_bin = peak_bins[0];

    tolerance_hz = 3.0f * frequency_step;

    if (tolerance_hz < 400.0f)
    {
        tolerance_hz = 400.0f;
    }

    for (candidate = 0U;
         candidate < peak_count;
         candidate++)
    {
        /*
         * The specified fundamental is never below 5 mVpp.  Reject weaker
         * peaks as base-frequency candidates so a small low-frequency spur
         * cannot pull the entire waveform and spectrum toward zero.  Such a
         * peak may still be retained as a harmonic when appropriate.
         */
        if (g_fft_mag[peak_bins[candidate]] <
            FUNDAMENTAL_MIN_PEAK_MV)
        {
            continue;
        }

        candidate_frequency =
            ((float)peak_bins[candidate] +
             parabolic_peak_delta(peak_bins[candidate])) *
            frequency_step;

        /*
         * Stable baseline identification:
         * keep the candidate peak's own magnitude in the score, exactly as
         * in the proven pre-filter measurement version.  This is essential
         * for clean high-frequency single tones (400~500 kHz), where no
         * in-band second or third harmonic can exist.  Optional digital
         * interference rejection is applied only after this baseline result
         * has already been obtained.
         */
        score = g_fft_mag[peak_bins[candidate]];
        match_count = 1U;

        for (other = 0U; other < peak_count; other++)
        {
            if (other == candidate)
            {
                continue;
            }

            other_frequency =
                ((float)peak_bins[other] +
                 parabolic_peak_delta(peak_bins[other])) *
                frequency_step;

            ratio = other_frequency /
                    candidate_frequency;
            nearest_harmonic =
                floorf(ratio + 0.5f);

            if ((nearest_harmonic >= 2.0f) &&
                (nearest_harmonic <=
                 (float)MAX_HARMONIC) &&
                (fabsf(other_frequency -
                       nearest_harmonic *
                       candidate_frequency) <=
                 tolerance_hz))
            {
                score +=
                    g_fft_mag[peak_bins[other]];
                match_count++;
            }
        }

        if ((match_count > best_match_count) ||
            ((match_count == best_match_count) &&
             (score > best_score)))
        {
            best_match_count = match_count;
            best_score = score;
            best_base_bin = peak_bins[candidate];
        }
    }

    initial_base_frequency =
        ((float)best_base_bin +
         parabolic_peak_delta(best_base_bin)) *
        frequency_step;


    refined_base_sum = 0.0f;
    refined_weight_sum = 0.0f;

    for (other = 0U; other < peak_count; other++)
    {
        other_frequency =
            ((float)peak_bins[other] +
             parabolic_peak_delta(peak_bins[other])) *
            frequency_step;

        ratio = other_frequency /
                initial_base_frequency;
        refined_harmonic =
            (uint8_t)floorf(ratio + 0.5f);

        if ((refined_harmonic >= 1U) &&
            (refined_harmonic <= MAX_HARMONIC) &&
            (fabsf(other_frequency -
                   (float)refined_harmonic *
                   initial_base_frequency) <=
             tolerance_hz))
        {
            refined_weight =
                g_fft_mag[peak_bins[other]] *
                g_fft_mag[peak_bins[other]] *
                (float)refined_harmonic *
                (float)refined_harmonic;

            refined_base_sum +=
                refined_weight *
                (other_frequency /
                 (float)refined_harmonic);
            refined_weight_sum += refined_weight;
        }
    }

    if (refined_weight_sum > 1.0e-12f)
    {
        result->base_freq_hz =
            refined_base_sum / refined_weight_sum;
    }
    else
    {
        result->base_freq_hz =
            initial_base_frequency;
    }

    if ((result->base_freq_hz <
         SIGNAL_MIN_FREQ_HZ - 1000.0f) ||
        (result->base_freq_hz >
         SIGNAL_MAX_FREQ_HZ + 1000.0f))
    {
        return;
    }

    selected_count = 0U;
    memset(selected_harmonic,
           0,
           sizeof(selected_harmonic));
    memset(selected_magnitude,
           0,
           sizeof(selected_magnitude));

    for (harmonic = 1U;
         harmonic <= MAX_HARMONIC;
         harmonic++)
    {
        expected_frequency =
            result->base_freq_hz *
            (float)harmonic;

        if (expected_frequency >
            SIGNAL_MAX_FREQ_HZ + 1000.0f)
        {
            break;
        }

        expected_bin =
            (uint32_t)(expected_frequency /
                       frequency_step + 0.5f);

        local_bin =
            find_local_max_bin(expected_bin, 2U);
        local_magnitude = g_fft_mag[local_bin];

        if ((harmonic == 1U) ||
            (local_magnitude >= threshold))
        {
            selected_harmonic[selected_count] =
                harmonic;
            selected_magnitude[selected_count] =
                local_magnitude;
            selected_count++;

            if (selected_count >= MAX_HARMONIC)
            {
                break;
            }
        }
    }

    if (selected_count == 0U)
    {
        return;
    }

    result->harmonic[0] = 1U;
    result->component_count = 1U;

    for (index = 0U; index < selected_count; index++)
    {
        if (selected_harmonic[index] == 1U)
        {
            continue;
        }

        if (result->component_count <
            MAX_COMPONENTS)
        {
            component = result->component_count;
            result->harmonic[component] =
                selected_harmonic[index];
            result->amplitude_mv[component] =
                selected_magnitude[index];
            result->component_count++;
        }
        else
        {
            weakest = 1U;

            if (result->amplitude_mv[2] <
                result->amplitude_mv[1])
            {
                weakest = 2U;
            }

            if (selected_magnitude[index] >
                result->amplitude_mv[weakest])
            {
                result->harmonic[weakest] =
                    selected_harmonic[index];
                result->amplitude_mv[weakest] =
                    selected_magnitude[index];
            }
        }
    }


    for (index = 0U;
         index < result->component_count;
         index++)
    {
        for (component = (uint8_t)(index + 1U);
             component < result->component_count;
             component++)
        {
            if (result->harmonic[component] <
                result->harmonic[index])
            {
                temp_harmonic =
                    result->harmonic[index];
                result->harmonic[index] =
                    result->harmonic[component];
                result->harmonic[component] =
                    temp_harmonic;
            }
        }
    }

    baseline_residual_rms = 0.0f;

    if (!fit_harmonic_model(result,
                            mean_code,
                            &baseline_residual_rms))
    {
        memset(result, 0, sizeof(*result));
        return;
    }

    /*
     * Save the original fixed-rate result before optional filtering.  This
     * is the fail-safe path: every rejection, ill-conditioned solve or weak
     * residual simply returns this valid baseline instead of blanking the
     * display.
     */
    baseline_result = *result;

#if (DIGITAL_ALIAS_REJECTION_ENABLE != 0U)
    interference_frequency_hz = 0.0f;
    filtered_residual_rms = 0.0f;
    interference_amplitude_mv = 0.0f;

    if (find_residual_interference_frequency(
            &baseline_result,
            mean_code,
            &interference_frequency_hz))
    {
        filtered_result = baseline_result;

        if (fit_harmonic_model_reject_tone(
                &filtered_result,
                mean_code,
                interference_frequency_hz,
                &filtered_residual_rms,
                &interference_amplitude_mv) &&
            digital_filtered_result_is_safe(
                &baseline_result,
                &filtered_result,
                baseline_residual_rms,
                filtered_residual_rms,
                interference_amplitude_mv))
        {
            *result = filtered_result;
        }
        else
        {
            *result = baseline_result;
        }
    }
    else
    {
        *result = baseline_result;
    }
#else
    (void)interference_frequency_hz;
    (void)filtered_residual_rms;
    (void)interference_amplitude_mv;
    (void)filtered_result;
    *result = baseline_result;
#endif

    /*
     * The digital stage above estimates the waveform at the ADC input, i.e.
     * after the analog low-pass filter.  Apply the inverse pass-band response
     * only to the wanted harmonic coefficients.  Any calibration problem is
     * fail-open: the already valid post-filter result is restored.
     */
#if (HYBRID_ANALOG_FILTER_ENABLE != 0U) && \
    (HYBRID_ANALOG_MAG_COMP_ENABLE != 0U)
    (void)hybrid_apply_analog_filter_compensation(result);
#endif

    remove_subthreshold_harmonics(result);

    result->valid = 1U;
}

/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */

static void draw_thin_frame(uint16_t x1,
                            uint16_t y1,
                            uint16_t x2,
                            uint16_t y2,
                            uint16_t color)
{
    lcd7_draw_hline_fast(x1, y1, (uint16_t)(x2 - x1 + 1U), color);
    lcd7_draw_hline_fast(x1, y2, (uint16_t)(x2 - x1 + 1U), color);
    lcd7_draw_line(x1, y1, x1, y2, color);
    lcd7_draw_line(x2, y1, x2, y2, color);
}


static void draw_wave_axes(void)
{
    uint16_t center_x;
    uint16_t center_y;
    uint16_t x;
    uint16_t y;
    uint16_t division;

    center_x = WAVE_X + WAVE_W / 2U;
    center_y = WAVE_Y + WAVE_H / 2U;

    draw_thin_frame(WAVE_X,
                    WAVE_Y,
                    WAVE_X + WAVE_W,
                    WAVE_Y + WAVE_H,
                    UI_BORDER);


    for (division = 1U; division < 10U; division++)
    {
        x = (uint16_t)(
            WAVE_X +
            ((uint32_t)WAVE_W * division) / 10U);

        for (y = WAVE_Y + 4U;
             y < WAVE_Y + WAVE_H;
             y += 6U)
        {
            lcd7_draw_point(x, y, UI_GRID);
        }
    }


    for (division = 1U; division < 8U; division++)
    {
        y = (uint16_t)(
            WAVE_Y +
            ((uint32_t)WAVE_H * division) / 8U);

        for (x = WAVE_X + 4U;
             x < WAVE_X + WAVE_W;
             x += 6U)
        {
            lcd7_draw_point(x, y, UI_GRID);
        }
    }


    lcd7_draw_hline_fast(WAVE_X + 1U,
                         center_y,
                         WAVE_W - 1U,
                         UI_GRID_MAJOR);

    for (y = WAVE_Y + 2U;
         y < WAVE_Y + WAVE_H;
         y += 3U)
    {
        lcd7_draw_point(center_x,
                        y,
                        UI_GRID_MAJOR);
    }
}


static uint16_t spectrum_frequency_to_x(float frequency_hz)
{
    float ratio;
    float x;

    ratio = frequency_hz / SIGNAL_MAX_FREQ_HZ;
    ratio = clamp_float(ratio, 0.0f, 1.0f);

    x = (float)SPEC_PLOT_LEFT +
        ratio * (float)SPEC_PLOT_WIDTH;

    return (uint16_t)(x + 0.5f);
}


static void draw_spectrum_axes(void)
{
    static const char *labels[6U] =
    {
        "0", "100k", "200k", "300k", "400k", "500k"
    };

    uint16_t baseline_y;
    uint16_t x;
    uint16_t y;
    uint16_t division;
    uint16_t label_x;

    baseline_y = SPEC_Y + SPEC_H - 34U;

    draw_thin_frame(SPEC_X,
                    SPEC_Y,
                    SPEC_X + SPEC_W,
                    SPEC_Y + SPEC_H,
                    UI_BORDER);

    lcd7_draw_hline_fast(SPEC_PLOT_LEFT,
                         baseline_y,
                         SPEC_PLOT_WIDTH + 1U,
                         UI_GRID_MAJOR);


    for (division = 1U; division < 5U; division++)
    {
        y = (uint16_t)(
            SPEC_Y + 10U +
            ((uint32_t)(baseline_y - SPEC_Y - 18U) *
             division) / 5U);

        for (x = SPEC_PLOT_LEFT;
             x <= SPEC_PLOT_RIGHT;
             x += 6U)
        {
            lcd7_draw_point(x, y, UI_GRID);
        }
    }


    for (division = 0U; division <= 5U; division++)
    {
        x = (uint16_t)(
            SPEC_PLOT_LEFT +
            ((uint32_t)SPEC_PLOT_WIDTH * division) / 5U);

        for (y = SPEC_Y + 5U;
             y < baseline_y;
             y += 6U)
        {
            lcd7_draw_point(x, y, UI_GRID);
        }

        lcd7_draw_line(x,
                       baseline_y - 4U,
                       x,
                       baseline_y + 4U,
                       UI_GRID_MAJOR);

        if (division == 0U)
        {
            label_x = x - 2U;
        }
        else if (division == 5U)
        {
            label_x = x - 16U;
        }
        else
        {
            label_x = x - 14U;
        }

        lcd_text_bg(label_x,
                    SPEC_Y + SPEC_H - 25U,
                    40U,
                    14U,
                    12U,
                    labels[division],
                    UI_MUTED,
                    UI_PANEL);
    }
}

static float model_value_at_time(const signal_result_t *result,
                                 float time_s)
{
    uint8_t component;
    float value;
    float omega;

    value = 0.0f;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        omega = 2.0f * PI *
                result->base_freq_hz *
                (float)result->harmonic[component];

        value +=
            result->cos_coef[component] *
            cosf(omega * time_s) +
            result->sin_coef[component] *
            sinf(omega * time_s);
    }

    return value;
}


static float get_stable_start_time(const signal_result_t *result)
{
    float phase;
    float omega;
    float period;
    float start_time;

    if (result->component_count == 0U)
    {
        return 0.0f;
    }

    phase = atan2f(result->sin_coef[0],
                   result->cos_coef[0]);
    omega = 2.0f * PI * result->base_freq_hz;
    period = 1.0f / result->base_freq_hz;
    start_time = phase / omega;

    while (start_time < 0.0f)
    {
        start_time += period;
    }

    while (start_time >= period)
    {
        start_time -= period;
    }

    return start_time;
}


static float wrap_phase_pi(float phase)
{
    while (phase > PI)
    {
        phase -= 2.0f * PI;
    }

    while (phase < -PI)
    {
        phase += 2.0f * PI;
    }

    return phase;
}

static uint8_t result_structure_same(const signal_result_t *a,
                                     const signal_result_t *b)
{
    uint8_t component;

    if ((!a->valid) || (!b->valid))
    {
        return 0U;
    }

    if (a->component_count != b->component_count)
    {
        return 0U;
    }

    for (component = 0U;
         component < a->component_count;
         component++)
    {
        if (a->harmonic[component] !=
            b->harmonic[component])
        {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t result_frequency_close(const signal_result_t *a,
                                      const signal_result_t *b)
{
    float reference_hz;
    float tolerance_hz;

    if ((!a->valid) || (!b->valid))
    {
        return 0U;
    }

    reference_hz = a->base_freq_hz;

    if (b->base_freq_hz > reference_hz)
    {
        reference_hz = b->base_freq_hz;
    }

    tolerance_hz = reference_hz *
                   FREQ_CLOSE_RATIO;

    if (tolerance_hz < FREQ_CLOSE_MIN_HZ)
    {
        tolerance_hz = FREQ_CLOSE_MIN_HZ;
    }

    return (fabsf(a->base_freq_hz -
                  b->base_freq_hz) <=
            tolerance_hz) ? 1U : 0U;
}


static uint8_t strongest_peak_matches_stable_component(
    const signal_result_t *stable)
{
    uint8_t component;
    float expected_hz;
    float tolerance_hz;
    float required_peak_mv;

    if ((stable == NULL) ||
        (!stable->valid) ||
        (stable->component_count == 0U) ||
        (g_frame_strongest_peak_mv <
         SPECTRAL_GUARD_MIN_PEAK_MV))
    {
        return 0U;
    }

    for (component = 0U;
         component < stable->component_count;
         component++)
    {
        expected_hz =
            stable->base_freq_hz *
            (float)stable->harmonic[component];

        tolerance_hz =
            expected_hz *
            SPECTRAL_GUARD_FREQ_REL_TOLERANCE;

        if (tolerance_hz <
            SPECTRAL_GUARD_FREQ_ABS_TOLERANCE_HZ)
        {
            tolerance_hz =
                SPECTRAL_GUARD_FREQ_ABS_TOLERANCE_HZ;
        }

        required_peak_mv =
            stable->amplitude_mv[component] *
            SPECTRAL_GUARD_STABLE_PEAK_RATIO;

        if (required_peak_mv < SPECTRAL_GUARD_MIN_PEAK_MV)
        {
            required_peak_mv = SPECTRAL_GUARD_MIN_PEAK_MV;
        }

        if ((fabsf(g_frame_strongest_freq_hz -
                   expected_hz) <= tolerance_hz) &&
            (g_frame_strongest_peak_mv >= required_peak_mv))
        {
            return 1U;
        }
    }

    return 0U;
}


static uint8_t candidate_is_contradictory_low_jump(
    const signal_result_t *stable,
    const signal_result_t *candidate)
{
    if ((stable == NULL) ||
        (candidate == NULL) ||
        (!stable->valid) ||
        (!candidate->valid) ||
        (stable->base_freq_hz <= 0.0f) ||
        (stable->upp_mv <= 0.0f))
    {
        return 0U;
    }

    if (candidate->upp_mv >=
         stable->upp_mv *
         SPECTRAL_GUARD_MAX_UPP_RATIO)
    {
        return 0U;
    }

    return strongest_peak_matches_stable_component(stable);
}


static uint8_t result_frequency_close_for_entry(
                                    const signal_result_t *a,
                                    const signal_result_t *b)
{
    float reference_hz;
    float tolerance_hz;

    if ((!a->valid) || (!b->valid))
    {
        return 0U;
    }

    reference_hz = a->base_freq_hz;

    if (b->base_freq_hz > reference_hz)
    {
        reference_hz = b->base_freq_hz;
    }

    tolerance_hz =
        reference_hz * ENTRY_FREQ_CLOSE_RATIO;

    if (tolerance_hz < ENTRY_FREQ_CLOSE_MIN_HZ)
    {
        tolerance_hz = ENTRY_FREQ_CLOSE_MIN_HZ;
    }

    return (fabsf(a->base_freq_hz -
                  b->base_freq_hz) <=
            tolerance_hz) ? 1U : 0U;
}


static void normalize_result_phase(const signal_result_t *source,
                                   signal_result_t *normalized)
{
    uint8_t component;
    float base_phase;
    float component_phase;
    float relative_phase;
    float normalized_phase;
    float amplitude;

    memcpy(normalized,
           source,
           sizeof(signal_result_t));

    if ((!source->valid) ||
        (source->component_count == 0U))
    {
        return;
    }

    base_phase =
        atan2f(source->sin_coef[0],
               source->cos_coef[0]);

    for (component = 0U;
         component < source->component_count;
         component++)
    {
        amplitude =
            source->amplitude_mv[component];

        component_phase =
            atan2f(source->sin_coef[component],
                   source->cos_coef[component]);


        relative_phase =
            wrap_phase_pi(
                (float)source->harmonic[component] *
                base_phase -
                component_phase);


        normalized_phase = -relative_phase;

        normalized->cos_coef[component] =
            amplitude * cosf(normalized_phase);
        normalized->sin_coef[component] =
            amplitude * sinf(normalized_phase);
    }
}


static void recompute_result_metrics(signal_result_t *result)
{
    uint8_t component;
    uint32_t index;
    float amplitude;
    float rms_square;
    float period_time;
    float value;
    float minimum;
    float maximum;

    rms_square = 0.0f;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        amplitude =
            sqrtf(result->cos_coef[component] *
                  result->cos_coef[component] +
                  result->sin_coef[component] *
                  result->sin_coef[component]);

        result->amplitude_mv[component] =
            amplitude;

        rms_square +=
            0.5f * amplitude * amplitude;
    }

    result->urms_mv = sqrtf(rms_square);

    minimum = 1.0e30f;
    maximum = -1.0e30f;

    for (index = 0U; index < 2048U; index++)
    {
        period_time =
            ((float)index / 2048.0f) /
            result->base_freq_hz;

        value =
            model_value_at_time(result,
                                period_time);

        if (value < minimum)
        {
            minimum = value;
        }

        if (value > maximum)
        {
            maximum = value;
        }
    }

    result->wave_min_mv = minimum;
    result->wave_max_mv = maximum;
    result->upp_mv = maximum - minimum;
    result->valid = 1U;
}

static void smooth_result(signal_result_t *stable,
                          const signal_result_t *new_result,
                          float alpha)
{
    uint8_t component;
    float keep;

    keep = 1.0f - alpha;

    stable->base_freq_hz =
        keep * stable->base_freq_hz +
        alpha * new_result->base_freq_hz;

    for (component = 0U;
         component < stable->component_count;
         component++)
    {
        stable->cos_coef[component] =
            keep * stable->cos_coef[component] +
            alpha * new_result->cos_coef[component];

        stable->sin_coef[component] =
            keep * stable->sin_coef[component] +
            alpha * new_result->sin_coef[component];
    }

    recompute_result_metrics(stable);
}

static float adaptive_change_limit(float a,
                                   float b,
                                   float relative,
                                   float absolute_minimum)
{
    float reference;
    float limit;

    reference = fabsf(a);

    if (fabsf(b) > reference)
    {
        reference = fabsf(b);
    }

    limit = reference * relative;

    if (limit < absolute_minimum)
    {
        limit = absolute_minimum;
    }

    return limit;
}

static void reset_fast_response_state(void)
{
    memset(&g_fast_pending_result,
           0,
           sizeof(g_fast_pending_result));

    g_fast_pending_valid = 0U;
    g_fast_confirm_streak = 0U;
    g_fast_hold_remaining = 0U;
}

static uint8_t result_has_large_amplitude_step(
    const signal_result_t *stable,
    const signal_result_t *candidate)
{
    uint8_t component;
    float limit;

    limit = adaptive_change_limit(stable->upp_mv,
                                  candidate->upp_mv,
                                  RESULT_FAST_REL_THRESHOLD,
                                  RESULT_FAST_UPP_ABS_THRESHOLD_MV);
    if (fabsf(candidate->upp_mv - stable->upp_mv) > limit)
    {
        return 1U;
    }

    limit = adaptive_change_limit(stable->urms_mv,
                                  candidate->urms_mv,
                                  RESULT_FAST_REL_THRESHOLD,
                                  RESULT_FAST_RMS_ABS_THRESHOLD_MV);
    if (fabsf(candidate->urms_mv - stable->urms_mv) > limit)
    {
        return 1U;
    }

    for (component = 0U;
         component < stable->component_count;
         component++)
    {
        limit = adaptive_change_limit(
            stable->amplitude_mv[component],
            candidate->amplitude_mv[component],
            RESULT_FAST_REL_THRESHOLD,
            RESULT_FAST_COMPONENT_ABS_MV);

        if (fabsf(candidate->amplitude_mv[component] -
                  stable->amplitude_mv[component]) > limit)
        {
            return 1U;
        }
    }

    return 0U;
}

static uint8_t fast_candidates_consistent(
    const signal_result_t *a,
    const signal_result_t *b)
{
    uint8_t component;
    float limit;

    if ((!result_structure_same(a, b)) ||
        (!result_frequency_close(a, b)))
    {
        return 0U;
    }

    limit = adaptive_change_limit(a->upp_mv,
                                  b->upp_mv,
                                  RESULT_FAST_CONFIRM_REL_TOLERANCE,
                                  RESULT_FAST_CONFIRM_UPP_TOL_MV);
    if (fabsf(a->upp_mv - b->upp_mv) > limit)
    {
        return 0U;
    }

    limit = adaptive_change_limit(a->urms_mv,
                                  b->urms_mv,
                                  RESULT_FAST_CONFIRM_REL_TOLERANCE,
                                  RESULT_FAST_CONFIRM_RMS_TOL_MV);
    if (fabsf(a->urms_mv - b->urms_mv) > limit)
    {
        return 0U;
    }

    for (component = 0U;
         component < a->component_count;
         component++)
    {
        limit = adaptive_change_limit(
            a->amplitude_mv[component],
            b->amplitude_mv[component],
            RESULT_FAST_CONFIRM_REL_TOLERANCE,
            RESULT_FAST_CONFIRM_COMPONENT_TOL_MV);

        if (fabsf(a->amplitude_mv[component] -
                  b->amplitude_mv[component]) > limit)
        {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t fast_response_has_settled(
    const signal_result_t *stable,
    const signal_result_t *candidate)
{
    uint8_t component;
    float limit;

    limit = adaptive_change_limit(stable->upp_mv,
                                  candidate->upp_mv,
                                  RESULT_FAST_SETTLE_REL_TOLERANCE,
                                  RESULT_FAST_SETTLE_UPP_TOL_MV);
    if (fabsf(stable->upp_mv - candidate->upp_mv) > limit)
    {
        return 0U;
    }

    limit = adaptive_change_limit(stable->urms_mv,
                                  candidate->urms_mv,
                                  RESULT_FAST_SETTLE_REL_TOLERANCE,
                                  RESULT_FAST_SETTLE_RMS_TOL_MV);
    if (fabsf(stable->urms_mv - candidate->urms_mv) > limit)
    {
        return 0U;
    }

    for (component = 0U;
         component < stable->component_count;
         component++)
    {
        limit = adaptive_change_limit(
            stable->amplitude_mv[component],
            candidate->amplitude_mv[component],
            RESULT_FAST_SETTLE_REL_TOLERANCE,
            RESULT_FAST_SETTLE_COMPONENT_TOL_MV);

        if (fabsf(stable->amplitude_mv[component] -
                  candidate->amplitude_mv[component]) > limit)
        {
            return 0U;
        }
    }

    return 1U;
}

static void adaptive_smooth_same_signal(
    signal_result_t *stable,
    const signal_result_t *candidate)
{
    if (g_fast_hold_remaining > 0U)
    {
        smooth_result(stable,
                      candidate,
                      RESULT_SMOOTH_ALPHA_FAST);

        g_fast_hold_remaining--;

        /*
         * Keep at least two post-confirmation fast updates. Previously a
         * moderate step could leave fast mode after only one update and the
         * remaining small error then converged slowly with alpha=0.20.
         */
        if ((((uint8_t)RESULT_FAST_HOLD_FRAMES -
              g_fast_hold_remaining) >=
             RESULT_FAST_MIN_HOLD_UPDATES) &&
            fast_response_has_settled(stable, candidate))
        {
            reset_fast_response_state();
        }
        else if (g_fast_hold_remaining == 0U)
        {
            reset_fast_response_state();
        }

        return;
    }

    if (!result_has_large_amplitude_step(stable, candidate))
    {
        reset_fast_response_state();
        smooth_result(stable,
                      candidate,
                      RESULT_SMOOTH_ALPHA_SLOW);
        return;
    }

    /* One isolated FFT outlier cannot enable fast mode. */
    if ((!g_fast_pending_valid) ||
        (!fast_candidates_consistent(&g_fast_pending_result,
                                     candidate)))
    {
        memcpy(&g_fast_pending_result,
               candidate,
               sizeof(signal_result_t));

        g_fast_pending_valid = 1U;
        g_fast_confirm_streak = 1U;

        smooth_result(stable,
                      candidate,
                      RESULT_SMOOTH_ALPHA_SLOW);
        return;
    }

    smooth_result(&g_fast_pending_result,
                  candidate,
                  RESULT_FAST_CONFIRM_ALPHA);

    if (g_fast_confirm_streak < RESULT_FAST_CONFIRM_FRAMES)
    {
        g_fast_confirm_streak++;
    }

    if (g_fast_confirm_streak >= RESULT_FAST_CONFIRM_FRAMES)
    {
        smooth_result(stable,
                      &g_fast_pending_result,
                      RESULT_SMOOTH_ALPHA_FAST);

        g_fast_pending_valid = 0U;
        g_fast_confirm_streak = 0U;
        g_fast_hold_remaining = RESULT_FAST_HOLD_FRAMES;

        return;
    }

    smooth_result(stable,
                  candidate,
                  RESULT_SMOOTH_ALPHA_SLOW);
}


static uint8_t stabilize_measurement(const signal_result_t *candidate,
                                     signal_result_t *stable)
{
    signal_result_t normalized;


    if (candidate->valid &&
        (!g_signal_present) &&
        ((candidate->upp_mv < SIGNAL_ENTRY_UPP_MV) ||
         (candidate->urms_mv < SIGNAL_ENTRY_RMS_MV)))
    {
        g_valid_streak = 0U;
        g_invalid_streak = 0U;
        g_outlier_streak = 0U;
        g_pending_valid = 0U;
        reset_fast_response_state();

        return 0U;
    }

    if (!candidate->valid)
    {
        g_outlier_streak = 0U;
        reset_fast_response_state();

        if (!g_signal_present)
        {


            if (g_pending_valid)
            {
                if (g_invalid_streak <
                    (ENTRY_INVALID_GRACE_FRAMES + 1U))
                {
                    g_invalid_streak++;
                }

                if (g_invalid_streak >
                    ENTRY_INVALID_GRACE_FRAMES)
                {
                    g_valid_streak = 0U;
                    g_invalid_streak = 0U;
                    g_pending_valid = 0U;
                }
            }

            return 0U;
        }

        g_valid_streak = 0U;
        g_pending_valid = 0U;

        if (g_invalid_streak < SIGNAL_EXIT_FRAMES)
        {
            g_invalid_streak++;
        }

        if (g_invalid_streak >= SIGNAL_EXIT_FRAMES)
        {
            memset(stable,
                   0,
                   sizeof(signal_result_t));

            g_signal_present = 0U;
            g_invalid_streak = 0U;

            return 1U;
        }


        return 0U;
    }

    /*
     * The raw FFT still shows an established component at nearly its old
     * amplitude, but the fitted peak-to-peak value has suddenly collapsed.
     * Ignore only this internally contradictory frame.  A genuine amplitude
     * or frequency change is unaffected because its raw FFT peak also moves
     * or falls with the physical signal.
     */
    if (g_signal_present &&
        candidate_is_contradictory_low_jump(stable, candidate))
    {
        g_outlier_streak = 0U;
        g_pending_valid = 0U;
        reset_fast_response_state();
        return 0U;
    }

    normalize_result_phase(candidate,
                           &normalized);

    if (!g_signal_present)
    {
        reset_fast_response_state();


        if ((!g_pending_valid) ||
            (!result_frequency_close_for_entry(
                &g_pending_result,
                &normalized)))
        {
            memcpy(&g_pending_result,
                   &normalized,
                   sizeof(signal_result_t));

            g_pending_valid = 1U;
            g_valid_streak = 1U;
            g_invalid_streak = 0U;
        }
        else
        {
            if (result_structure_same(&g_pending_result,
                                      &normalized))
            {
                smooth_result(&g_pending_result,
                              &normalized,
                              PENDING_SMOOTH_ALPHA);
            }
            else
            {


                memcpy(&g_pending_result,
                       &normalized,
                       sizeof(signal_result_t));
            }

            if (g_valid_streak < SIGNAL_ENTER_FRAMES)
            {
                g_valid_streak++;
            }

            g_invalid_streak = 0U;
        }

        if (g_valid_streak >= SIGNAL_ENTER_FRAMES)
        {
            memcpy(stable,
                   &g_pending_result,
                   sizeof(signal_result_t));

            g_signal_present = 1U;
            g_valid_streak = 0U;
            g_invalid_streak = 0U;
            g_pending_valid = 0U;
            g_outlier_streak = 0U;

            return 1U;
        }

        return 0U;
    }

    g_invalid_streak = 0U;


    if (result_structure_same(stable,
                              &normalized) &&
        result_frequency_close(stable,
                               &normalized))
    {
        g_outlier_streak = 0U;
        g_pending_valid = 0U;

        adaptive_smooth_same_signal(
            stable,
            &normalized);

        return 1U;
    }


    reset_fast_response_state();

    if ((!g_pending_valid) ||
        (!result_structure_same(&g_pending_result,
                                &normalized)) ||
        (!result_frequency_close(&g_pending_result,
                                 &normalized)))
    {
        memcpy(&g_pending_result,
               &normalized,
               sizeof(signal_result_t));

        g_pending_valid = 1U;
        g_outlier_streak = 1U;

        return 0U;
    }

    smooth_result(&g_pending_result,
                  &normalized,
                  PENDING_SMOOTH_ALPHA);

    if (g_outlier_streak < RESULT_OUTLIER_FRAMES)
    {
        g_outlier_streak++;
    }

    if (g_outlier_streak >= RESULT_OUTLIER_FRAMES)
    {
        memcpy(stable,
               &g_pending_result,
               sizeof(signal_result_t));

        g_outlier_streak = 0U;
        g_pending_valid = 0U;

        return 1U;
    }

    return 0U;
}

static void reset_dynamic_drawing_state(void)
{
    g_old_wave_valid = 0U;
    g_old_wave_component_count = 0U;
    memset(g_old_wave_harmonic,
           0,
           sizeof(g_old_wave_harmonic));
    g_last_wave_redraw_ms = 0U;

    g_old_spec_count = 0U;
    g_new_spec_count = 0U;
    g_last_spec_redraw_ms = 0U;

    invalidate_parameter_cache();
}


static void erase_old_waveform(void)
{
    uint16_t x;

    if (!g_old_wave_valid)
    {
        return;
    }

    for (x = 2U; x < WAVE_W - 1U; x++)
    {
        lcd7_draw_line(WAVE_X + x - 1U,
                       g_old_wave_y[x - 1U],
                       WAVE_X + x,
                       g_old_wave_y[x],
                       UI_PANEL);
    }

    g_old_wave_valid = 0U;
}


static void draw_waveform_page(const signal_result_t *result,
                               uint8_t periods)
{
    uint8_t component;
    uint8_t structure_changed;
    uint16_t x;
    uint16_t last_x;
    uint16_t last_y;
    uint16_t y;
    uint16_t plot_top;
    uint16_t plot_bottom;
    uint16_t changed_points;
    uint16_t pixel_difference;
    uint16_t maximum_pixel_difference;
    uint32_t now_ms;
    float time_s;
    float value;
    float center_y;
    float scale;
    float maximum_abs;
    float start_time;
    float period_time;

    /*
     * Build the complete replacement curve in RAM before writing the LCD.
     * The display therefore never waits with the old curve already erased.
     */
    plot_top = WAVE_Y + 8U;
    plot_bottom = WAVE_Y + WAVE_H - 8U;
    center_y = ((float)plot_top +
                (float)plot_bottom) * 0.5f;

    maximum_abs = fabsf(result->wave_max_mv);

    if (fabsf(result->wave_min_mv) > maximum_abs)
    {
        maximum_abs = fabsf(result->wave_min_mv);
    }

    if (maximum_abs < DISPLAY_MIN_PEAK_MV)
    {
        maximum_abs = DISPLAY_MIN_PEAK_MV;
    }

    scale = ((float)(plot_bottom - plot_top) * 0.43f) /
            maximum_abs;

    start_time = get_stable_start_time(result);
    period_time = 1.0f / result->base_freq_hz;

    start_time +=
        period_time *
        (WAVE_DISPLAY_PHASE_SHIFT_DEG / 360.0f);

    while (start_time >= period_time)
    {
        start_time -= period_time;
    }

    while (start_time < 0.0f)
    {
        start_time += period_time;
    }

    value = model_value_at_time(result, start_time);

    g_new_wave_y[1U] = (uint16_t)clamp_float(
                           center_y - value * scale,
                           (float)plot_top,
                           (float)plot_bottom);

    for (x = 2U; x < WAVE_W - 1U; x++)
    {
        time_s =
            start_time +
            ((float)(x - 1U) /
             (float)(WAVE_W - 3U)) *
            ((float)periods /
             result->base_freq_hz);

        value = model_value_at_time(result, time_s);

        g_new_wave_y[x] = (uint16_t)clamp_float(
                              center_y - value * scale,
                              (float)plot_top,
                              (float)plot_bottom);
    }

    now_ms = HAL_GetTick();
    structure_changed = 0U;

    if (g_old_wave_valid)
    {
        if (g_old_wave_component_count !=
            result->component_count)
        {
            structure_changed = 1U;
        }
        else
        {
            for (component = 0U;
                 component < result->component_count;
                 component++)
            {
                if (g_old_wave_harmonic[component] !=
                    result->harmonic[component])
                {
                    structure_changed = 1U;
                    break;
                }
            }
        }
    }

    /*
     * Fitted coefficients normally move by one or two display pixels from
     * frame to frame.  Repainting for that sub-pixel measurement jitter is
     * the main cause of steady-state waveform flashing.
     * A changed harmonic structure is different: redraw it immediately so
     * adding or removing a harmonic is never hidden by the pixel filter.
     */
    if (g_old_wave_valid && (!structure_changed))
    {
        changed_points = 0U;
        maximum_pixel_difference = 0U;

        for (x = 1U; x < WAVE_W - 1U; x++)
        {
            if (g_new_wave_y[x] >= g_old_wave_y[x])
            {
                pixel_difference =
                    g_new_wave_y[x] - g_old_wave_y[x];
            }
            else
            {
                pixel_difference =
                    g_old_wave_y[x] - g_new_wave_y[x];
            }

            if (pixel_difference > maximum_pixel_difference)
            {
                maximum_pixel_difference = pixel_difference;
            }

            if (pixel_difference >
                WAVE_REDRAW_PIXEL_THRESHOLD)
            {
                changed_points++;
            }
        }

        if ((maximum_pixel_difference <=
             WAVE_REDRAW_PIXEL_THRESHOLD) ||
            (changed_points <
             WAVE_REDRAW_CHANGED_POINTS_MIN))
        {
            return;
        }

        if (((uint32_t)(now_ms - g_last_wave_redraw_ms) <
             WAVE_REDRAW_MIN_INTERVAL_MS) &&
            (maximum_pixel_difference <
             WAVE_REDRAW_FORCE_PIXEL_THRESHOLD))
        {
            return;
        }
    }

    erase_old_waveform();
    draw_wave_axes();

    last_x = WAVE_X + 1U;
    last_y = g_new_wave_y[1U];
    g_old_wave_y[1U] = last_y;

    for (x = 2U; x < WAVE_W - 1U; x++)
    {
        y = g_new_wave_y[x];

        lcd7_draw_line(last_x,
                       last_y,
                       WAVE_X + x,
                       y,
                       UI_WAVE_CURVE);

        g_old_wave_y[x] = y;
        last_x = WAVE_X + x;
        last_y = y;
    }

    g_old_wave_valid = 1U;
    g_old_wave_component_count = result->component_count;
    memset(g_old_wave_harmonic,
           0,
           sizeof(g_old_wave_harmonic));

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        g_old_wave_harmonic[component] =
            result->harmonic[component];
    }

    g_last_wave_redraw_ms = now_ms;
}

static void erase_old_spectrum(void)
{
    uint8_t component;
    uint16_t baseline_y;
    uint16_t x_start;
    uint16_t x_end;

    baseline_y = SPEC_Y + SPEC_H - 34U;

    for (component = 0U;
         component < g_old_spec_count;
         component++)
    {
        x_start = (g_old_spec_x[component] > 3U) ?
                  (g_old_spec_x[component] - 3U) :
                  g_old_spec_x[component];

        x_end = g_old_spec_x[component] + 3U;

        lcd7_fill(x_start,
                  baseline_y -
                  g_old_spec_height[component],
                  x_end,
                  baseline_y - 1U,
                  UI_PANEL);
    }

    g_old_spec_count = 0U;
}


static void draw_spectrum_page(const signal_result_t *result)
{
    uint8_t component;
    uint8_t redraw_required;
    uint8_t force_redraw;
    uint16_t x;
    uint16_t x_start;
    uint16_t x_end;
    uint16_t bar_height;
    uint16_t baseline_y;
    uint16_t x_difference;
    uint16_t height_difference;
    uint32_t now_ms;
    float maximum_amplitude;
    float frequency_hz;

    /*
     * Calculate all bars first.  Small one-pixel FFT/fitting fluctuations do
     * not require clearing and repainting the spectrum area.
     */
    maximum_amplitude = 1.0f;
    baseline_y = SPEC_Y + SPEC_H - 34U;

    for (component = 0U;
         component < result->component_count;
         component++)
    {
        if (result->amplitude_mv[component] >
            maximum_amplitude)
        {
            maximum_amplitude =
                result->amplitude_mv[component];
        }
    }

    g_new_spec_count = result->component_count;

    if (g_new_spec_count > MAX_COMPONENTS)
    {
        g_new_spec_count = MAX_COMPONENTS;
    }

    for (component = 0U;
         component < g_new_spec_count;
         component++)
    {
        frequency_hz =
            result->base_freq_hz *
            (float)result->harmonic[component];

        x = spectrum_frequency_to_x(frequency_hz);

        bar_height = (uint16_t)(
            (result->amplitude_mv[component] /
             maximum_amplitude) *
            (float)(SPEC_H - 62U));

        if (bar_height < 4U)
        {
            bar_height = 4U;
        }

        g_new_spec_x[component] = x;
        g_new_spec_height[component] = bar_height;
    }

    redraw_required =
        (g_old_spec_count != g_new_spec_count) ? 1U : 0U;
    force_redraw = redraw_required;

    if (!redraw_required)
    {
        for (component = 0U;
             component < g_new_spec_count;
             component++)
        {
            if (g_new_spec_x[component] >=
                g_old_spec_x[component])
            {
                x_difference =
                    g_new_spec_x[component] -
                    g_old_spec_x[component];
            }
            else
            {
                x_difference =
                    g_old_spec_x[component] -
                    g_new_spec_x[component];
            }

            if (g_new_spec_height[component] >=
                g_old_spec_height[component])
            {
                height_difference =
                    g_new_spec_height[component] -
                    g_old_spec_height[component];
            }
            else
            {
                height_difference =
                    g_old_spec_height[component] -
                    g_new_spec_height[component];
            }

            if ((x_difference >
                 SPEC_REDRAW_X_THRESHOLD) ||
                (height_difference >
                 SPEC_REDRAW_HEIGHT_THRESHOLD))
            {
                redraw_required = 1U;
            }

            if ((x_difference >=
                 SPEC_REDRAW_FORCE_X_THRESHOLD) ||
                (height_difference >=
                 SPEC_REDRAW_FORCE_HEIGHT_THRESHOLD))
            {
                force_redraw = 1U;
            }
        }
    }

    if (!redraw_required)
    {
        return;
    }

    now_ms = HAL_GetTick();

    if ((g_old_spec_count > 0U) &&
        (!force_redraw) &&
        ((uint32_t)(now_ms - g_last_spec_redraw_ms) <
         SPEC_REDRAW_MIN_INTERVAL_MS))
    {
        return;
    }

    erase_old_spectrum();
    draw_spectrum_axes();

    for (component = 0U;
         component < g_new_spec_count;
         component++)
    {
        x = g_new_spec_x[component];
        bar_height = g_new_spec_height[component];

        x_start = (x > 3U) ? (x - 3U) : x;
        x_end = x + 3U;

        lcd7_fill(x_start,
                  baseline_y - bar_height,
                  x_end,
                  baseline_y - 1U,
                  UI_BLUE);

        lcd7_draw_hline_fast(
            x_start,
            baseline_y - bar_height,
            (uint16_t)(x_end - x_start + 1U),
            UI_CYAN);

        g_old_spec_x[component] = x;
        g_old_spec_height[component] = bar_height;
    }

    g_old_spec_count = g_new_spec_count;
    g_last_spec_redraw_ms = now_ms;
}

static void draw_parameters_page(const signal_result_t *result)
{
    char buffer[80];
    uint8_t component;
    uint8_t harmonic_number;
    uint16_t y;
    float frequency_hz;
    uint32_t frequency_integer;
    uint32_t amplitude10;

    format_mv(buffer,
              sizeof(buffer),
              "",
              result->upp_mv);

    draw_parameter_field_diff(
        50U,
        164U,
        24U,
        buffer,
        UI_VALUE,
        UI_PANEL,
        g_parameter_top_cache[0U],
        16U);

    format_mv(buffer,
              sizeof(buffer),
              "",
              result->urms_mv);

    draw_parameter_field_diff(
        310U,
        164U,
        24U,
        buffer,
        UI_VALUE,
        UI_PANEL,
        g_parameter_top_cache[1U],
        16U);

    format_khz(buffer,
               sizeof(buffer),
               "",
               result->base_freq_hz);

    draw_parameter_field_diff(
        566U,
        164U,
        24U,
        buffer,
        UI_VALUE,
        UI_PANEL,
        g_parameter_top_cache[2U],
        16U);

    y = 303U;

    for (component = 0U;
         component < MAX_COMPONENTS;
         component++)
    {
        if (component < result->component_count)
        {
            harmonic_number =
                result->harmonic[component];

            frequency_hz =
                result->base_freq_hz *
                (float)harmonic_number;

            frequency_integer =
                (uint32_t)(frequency_hz + 0.5f);

            amplitude10 =
                (uint32_t)(
                    result->amplitude_mv[component] *
                    10.0f + 0.5f);

            snprintf(buffer,
                     sizeof(buffer),
                     "H%-2u                         %lu.%03lu kHz                    %lu.%01lu mV",
                     (unsigned int)harmonic_number,
                     (unsigned long)
                        (frequency_integer / 1000U),
                     (unsigned long)
                        (frequency_integer % 1000U),
                     (unsigned long)
                        (amplitude10 / 10U),
                     (unsigned long)
                        (amplitude10 % 10U));
        }
        else
        {
            buffer[0U] = '\0';
        }

        draw_parameter_field_diff(
            96U,
            y,
            16U,
            buffer,
            UI_TEXT,
            UI_PANEL,
            g_parameter_component_cache[component],
            68U);

        y += 43U;
    }

    g_parameter_cache_valid = 1U;
}


static const char *page_title(display_page_t page)
{
    switch (page)
    {
        case DISPLAY_PAGE_WAVE_1:
            return "WAVEFORM  |  1 PERIOD";

        case DISPLAY_PAGE_WAVE_3:
            return "WAVEFORM  |  3 PERIODS";

        case DISPLAY_PAGE_SPECTRUM:
            return "VOLTAGE SPECTRUM";

        case DISPLAY_PAGE_PARAMETERS:
            return "MEASUREMENT PARAMETERS";

        default:
            return "PERIODIC SIGNAL ANALYZER";
    }
}


static void draw_page_title_only(void)
{
    /*
     * Clear the complete title strip before centering the new title.
     * Page titles have different lengths, so overwriting character cells
     * alone can leave pixels from the previous title at either side.
     */
    lcd7_fill(0U,
              14U,
              LCD7_WIDTH - 1U,
              47U,
              UI_NAVY);

    lcd_text_center_bg(0U,
                       17U,
                       LCD7_WIDTH,
                       30U,
                       24U,
                       page_title(g_display_page),
                       LCD7_WHITE,
                       UI_NAVY);
}


static void draw_common_header(void)
{
    lcd7_fill(0U,
              0U,
              LCD7_WIDTH - 1U,
              58U,
              UI_NAVY);

    lcd7_fill(0U,
              59U,
              LCD7_WIDTH - 1U,
              62U,
              UI_CYAN);

    draw_page_title_only();
}


/*
 * Redraw only the dynamic content area.
 *
 * The header and page title are intentionally not cleared here.  This is
 * used when the signal changes between valid and invalid states, preventing
 * the title from flashing while still removing stale waveform, spectrum,
 * parameter or NO VALID SIGNAL content.
 */
static void draw_dynamic_page_static(void)
{
    uint16_t card_x1;
    uint16_t card_x2;
    uint8_t card;

    reset_dynamic_drawing_state();


    lcd7_fill(18U,
              78U,
              781U,
              462U,
              UI_PANEL);

    g_no_signal_overlay_visible = 0U;

    draw_thin_frame(18U,
                    78U,
                    781U,
                    462U,
                    UI_BORDER);

    switch (g_display_page)
    {
        case DISPLAY_PAGE_WAVE_1:
        case DISPLAY_PAGE_WAVE_3:
            draw_wave_axes();
            break;

        case DISPLAY_PAGE_SPECTRUM:
            draw_spectrum_axes();
            break;

        case DISPLAY_PAGE_PARAMETERS:

            for (card = 0U; card < 3U; card++)
            {
                card_x1 = (uint16_t)(36U +
                          (uint16_t)card * 256U);
                card_x2 = card_x1 + 216U;

                lcd7_fill(card_x1,
                          104U,
                          card_x2,
                          220U,
                          UI_PANEL);

                draw_thin_frame(card_x1,
                                104U,
                                card_x2,
                                220U,
                                UI_BORDER);

                lcd7_fill(card_x1 + 1U,
                          105U,
                          card_x2 - 1U,
                          139U,
                          UI_PALE_BLUE);
            }

            lcd_text_center_bg(36U,
                               115U,
                               216U,
                               18U,
                               16U,
                               "PEAK-TO-PEAK",
                               UI_BLUE,
                               UI_PALE_BLUE);

            lcd_text_center_bg(292U,
                               115U,
                               216U,
                               18U,
                               16U,
                               "TRUE RMS",
                               UI_BLUE,
                               UI_PALE_BLUE);

            lcd_text_center_bg(548U,
                               115U,
                               216U,
                               18U,
                               16U,
                               "FREQUENCY",
                               UI_BLUE,
                               UI_PALE_BLUE);


            lcd7_fill(36U,
                      248U,
                      764U,
                      430U,
                      UI_PANEL);

            draw_thin_frame(36U,
                            248U,
                            764U,
                            430U,
                            UI_BORDER);

            lcd7_fill(37U,
                      249U,
                      763U,
                      283U,
                      UI_PALE_CYAN);

            lcd_text_bg(92U,
                        259U,
                        120U,
                        18U,
                        16U,
                        "HARMONIC",
                        UI_BLUE,
                        UI_PALE_CYAN);

            lcd_text_bg(322U,
                        259U,
                        150U,
                        18U,
                        16U,
                        "FREQUENCY",
                        UI_BLUE,
                        UI_PALE_CYAN);

            lcd_text_bg(570U,
                        259U,
                        170U,
                        18U,
                        16U,
                        "PEAK AMPLITUDE",
                        UI_BLUE,
                        UI_PALE_CYAN);

            lcd7_draw_hline_fast(37U,
                                 326U,
                                 727U,
                                 UI_GRID);

            lcd7_draw_hline_fast(37U,
                                 369U,
                                 727U,
                                 UI_GRID);

            lcd7_draw_hline_fast(37U,
                                 412U,
                                 727U,
                                 UI_GRID);
            break;

        default:
            break;
    }


}


/* 绘制当前页面中不随测量结果变化的固定内容。 */
static void draw_static_page(void)
{
    /*
     * Clear the complete LCD only once at startup.  Later page changes keep
     * the header continuously visible, update only its title text, and
     * rebuild only the dynamic content area.
     */
    if (!g_header_initialized)
    {
        lcd7_clear(UI_BG);
        draw_common_header();
        g_header_initialized = 1U;
    }
    else
    {
        draw_page_title_only();
    }

    draw_dynamic_page_static();

    g_page_dirty = 0U;
}


static void draw_no_signal_page(void)
{
    lcd7_fill(205U,
              165U,
              595U,
              326U,
              UI_DANGER_BG);

    draw_thin_frame(205U,
                    165U,
                    595U,
                    326U,
                    LCD7_RED);

    lcd_text_center_bg(205U,
                       230U,
                       390U,
                       32U,
                       32U,
                       "NO VALID SIGNAL",
                       LCD7_RED,
                       UI_DANGER_BG);

    g_no_signal_overlay_visible = 1U;
}


static void clear_no_signal_transition_reliably(void)
{
    /*
     * Clear the complete dynamic region twice only when returning from the
     * warning page to a valid result.  The normal static-page rebuild follows
     * immediately, so a missed LCD bus write cannot leave the old warning
     * rectangle underneath the new waveform or parameter page.
     */
    lcd7_fill(18U,
              78U,
              781U,
              462U,
              UI_PANEL);

    lcd7_fill(18U,
              78U,
              781U,
              462U,
              UI_PANEL);
}


/* 根据最新测量结果刷新当前页面。 */
static void ui_update(const signal_result_t *result)
{
    int8_t new_state;
    uint8_t dynamic_redrawn;
    uint8_t overlay_was_visible;

    new_state = result->valid ? 1 : 0;
    dynamic_redrawn = 0U;
    overlay_was_visible = g_no_signal_overlay_visible;

    if ((new_state != 0) &&
        (overlay_was_visible != 0U))
    {
        clear_no_signal_transition_reliably();
    }

    /*
     * Full-screen redraw only for a genuine page change/start-up.
     */
    if (g_page_dirty)
    {
        draw_static_page();
        g_last_ui_state = new_state;
        dynamic_redrawn = 1U;

        if ((new_state != 0) &&
            (overlay_was_visible != 0U))
        {
            g_valid_redraw_retry_remaining =
                UI_VALID_REDRAW_RETRY_FRAMES;
        }
    }
    /*
     * When signal validity changes, clear and rebuild only the middle
     * content area.  The common header and page title remain untouched.
     */
    else if (g_last_ui_state != new_state)
    {
        draw_dynamic_page_static();
        g_last_ui_state = new_state;
        dynamic_redrawn = 1U;

        if (new_state != 0)
        {
            /*
             * A transient LCD bus write can leave the warning rectangle
             * visible even though the software state has already changed.
             * Retry only the dynamic region on the next two UI updates.
             */
            g_valid_redraw_retry_remaining =
                UI_VALID_REDRAW_RETRY_FRAMES;
        }
        else
        {
            g_valid_redraw_retry_remaining = 0U;
        }
    }
    else if ((new_state != 0) &&
             (g_no_signal_overlay_visible != 0U))
    {
        draw_dynamic_page_static();
        dynamic_redrawn = 1U;
        g_valid_redraw_retry_remaining =
            UI_VALID_REDRAW_RETRY_FRAMES;
    }
    else if ((new_state != 0) &&
             (g_valid_redraw_retry_remaining > 0U))
    {
        draw_dynamic_page_static();
        dynamic_redrawn = 1U;
        g_valid_redraw_retry_remaining--;
    }

    if (!result->valid)
    {
        g_valid_redraw_retry_remaining = 0U;

        /*
         * Draw the warning only after the dynamic region has been cleared.
         * Repeated invalid frames do not redraw it, avoiding visible flash.
         */
        if (dynamic_redrawn ||
            (g_no_signal_overlay_visible == 0U))
        {
            draw_no_signal_page();
        }

        return;
    }

    switch (g_display_page)
    {
        case DISPLAY_PAGE_WAVE_1:
            draw_waveform_page(result, 1U);
            break;

        case DISPLAY_PAGE_WAVE_3:
            draw_waveform_page(result, 3U);
            break;

        case DISPLAY_PAGE_SPECTRUM:
            draw_spectrum_page(result);
            break;

        case DISPLAY_PAGE_PARAMETERS:
            draw_parameters_page(result);
            break;

        default:
            break;
    }
}

/* 切换显示页面，并在必要时恢复 SSD1963 控制器。 */
static void select_display_page(display_page_t page)
{
    uint8_t lcd_recovered;

    /*
     * The HMI may transmit the current page command repeatedly.  Ignoring
     * an unchanged page prevents lcd7_clear() from being called again and
     * eliminates periodic title flashing.
     */
    if (g_display_page == page)
    {
        return;
    }

    /*
     * Verify the SSD1963 before drawing a new page. A real page change is a
     * good recovery point because the screen is going to be repainted anyway.
    */
    lcd_recovered = lcd7_recover_if_needed();
    lcd7_display_on();

    if (lcd_recovered != 0U)
    {
        g_header_initialized = 0U;
        reset_dynamic_drawing_state();
    }

    g_display_page = page;
    g_page_dirty = 1U;
    g_last_ui_state = -1;

    ui_update(&g_result);
}


/* 处理串口屏发送的页面切换命令。 */
static void serial_screen_service(void)
{
    volatile uint16_t *rx_state;
    volatile uint8_t *rx_data;
    uint16_t state_snapshot;
    uint16_t received_length;
    uint8_t command;

    /*
     * The legacy USART driver does not declare its interrupt-shared state
     * volatile. Access it through volatile pointers here so every loop sees
     * bytes written by the ISR.
     */
    rx_state = (volatile uint16_t *)&g_usart_rx_sta;
    rx_data = (volatile uint8_t *)g_usart_rx_buf;
    state_snapshot = *rx_state;
    received_length = state_snapshot & 0x3FFFU;

    if (received_length == 0U)
    {
        if ((state_snapshot & 0x8000U) != 0U)
        {
            *rx_state = 0U;
        }
        return;
    }

    command = rx_data[0];

    if ((command < (uint8_t)'1') || (command > (uint8_t)'4'))
    {
        if ((state_snapshot & 0x8000U) != 0U)
        {
            *rx_state = 0U;
        }
        return;
    }

    /*
     * Clear immediately after capturing a valid one-byte page command.
     * This accepts both a bare digit and the reference project's digit+CRLF.
     */
    *rx_state = 0U;

    switch (command)
    {
        case (uint8_t)'1':
            select_display_page(DISPLAY_PAGE_WAVE_3);
            break;

        case (uint8_t)'2':
            select_display_page(DISPLAY_PAGE_WAVE_1);
            break;

        case (uint8_t)'3':
            select_display_page(DISPLAY_PAGE_SPECTRUM);
            break;

        case (uint8_t)'4':
            select_display_page(DISPLAY_PAGE_PARAMETERS);
            break;

        default:
            break;
    }
}

static void recover_adc_acquisition(
    uint8_t *startup_discard_remaining)
{
    ADC_CaptureRecover();

    if (startup_discard_remaining != NULL)
    {
        *startup_discard_remaining =
            STARTUP_ADC_DISCARD_FRAMES;
    }

    /*
     * Keep an already valid displayed result during a rare recovery.
     * Before the first valid result, clear only the entry-confirmation
     * bookkeeping so fresh post-recovery frames can be accepted normally.
     */
    if (!g_signal_present)
    {
        g_valid_streak = 0U;
        g_invalid_streak = 0U;
        g_outlier_streak = 0U;
        g_pending_valid = 0U;
        reset_fast_response_state();
    }
}

/* -------------------------------------------------------------------------- */
/* main                                                                        */
/* -------------------------------------------------------------------------- */

/* 系统入口：初始化外设，然后循环完成采样、分析、显示和故障恢复。 */
int main(void)
{
#if 0
    /* Retained for restoring the original physical-key page controls. */
    uint8_t key_value;
#endif
    uint32_t now_ms;
    uint32_t last_lcd_refresh_ms;
    uint32_t adc_capture_start_ms;
    uint32_t last_lcd_health_check_ms;
    uint8_t startup_discard_remaining;
    uint8_t adc_failure_streak;
    uint8_t startup_seconds;
    char startup_countdown_text[32U];

    HAL_Init();
    sys_stm32_clock_init(336U, 8U, 2U, 7U);
    delay_init(168U);
    usart_init(115200U);

    /*
     * Let the LCD 5 V rail, backlight supply and SSD1963 reset network settle
     * before the first controller access.  This delay is start-up only and
     * does not change measurement timing after the system becomes ready.
     */
    delay_ms(500U);

    while (lcd7_init() != HAL_OK)
    {


        delay_ms(200U);
    }

    lcd_keepalive_service(HAL_GetTick(), 1U);
#if 0
    /* Original physical-key initialization retained but disabled. */
    key_init();
#endif

    Adc_Init();
    analyzer_init();

    g_display_page = DISPLAY_PAGE_WAVE_1;
    g_page_dirty = 1U;
    g_last_ui_state = -1;
    draw_static_page();

    lcd7_fill(220U,
              180U,
              580U,
              292U,
              UI_PALE_BLUE);

    draw_thin_frame(220U,
                    180U,
                    580U,
                    292U,
                    UI_BORDER);

    /*
     * Give the external supply, bias and analog front-end a full warm-up
     * interval before the first ADC capture.  The measurement implementation
     * below remains identical to 6.0; this loop is display-only start-up wait.
     */
    for (startup_seconds = STARTUP_COUNTDOWN_SECONDS;
         startup_seconds > 0U;
        startup_seconds--)
    {
        lcd7_fill(221U,
                  218U,
                  579U,
                  254U,
                  UI_PALE_BLUE);

        snprintf(startup_countdown_text,
                 sizeof(startup_countdown_text),
                 "STARTING IN %u s",
                 (unsigned int)startup_seconds);

        lcd_text_center_bg(220U,
                           224U,
                           360U,
                           24U,
                           24U,
                           startup_countdown_text,
                           UI_BLUE,
                           UI_PALE_BLUE);

        delay_ms(1000U);
    }


    /*
     * Restore only the dynamic content hidden by the startup card.  The
     * header and page title are already correct and must not be cleared and
     * drawn a second time, otherwise the title visibly flashes at boot.
     */
    draw_dynamic_page_static();
    g_page_dirty = 0U;
    g_last_ui_state = 0;

    memset(&g_result,
           0,
           sizeof(g_result));
    memset(&g_candidate_result,
           0,
           sizeof(g_candidate_result));
    memset(&g_pending_result,
           0,
           sizeof(g_pending_result));
    memset(&g_fast_pending_result,
           0,
           sizeof(g_fast_pending_result));

    g_fast_pending_valid = 0U;
    g_fast_confirm_streak = 0U;
    g_fast_hold_remaining = 0U;

    g_signal_present = 0U;
    g_valid_streak = 0U;
    g_invalid_streak = 0U;
    g_outlier_streak = 0U;
    g_pending_valid = 0U;


    ui_update(&g_result);

    last_lcd_refresh_ms =
        HAL_GetTick() - LCD_REFRESH_INTERVAL_MS;

    startup_discard_remaining =
        STARTUP_ADC_DISCARD_FRAMES;
    adc_failure_streak = 0U;

    ADC_CaptureStart();
    adc_capture_start_ms = HAL_GetTick();
    last_lcd_health_check_ms = adc_capture_start_ms;

    while (1)
    {
        now_ms = HAL_GetTick();

        /*
         * Do not periodically rewrite SSD1963 display/backlight registers.
         * Some LCD boards visibly blink when lcd7_display_on() or the
         * backlight duty register is written every two seconds.  Display-on
         * is still forced once at startup and on a genuine page change.
         */
#if 0
        /* Original physical-key page switching retained but disabled. */
        key_value = key_scan(0U);

        if (key_value == KEY0_PRES)
        {
            select_display_page(DISPLAY_PAGE_WAVE_1);
        }
        else if (key_value == KEY1_PRES)
        {
            select_display_page(DISPLAY_PAGE_WAVE_3);
        }
        else if (key_value == KEY2_PRES)
        {
            select_display_page(DISPLAY_PAGE_SPECTRUM);
        }
        else if (key_value == WKUP_PRES)
        {
            select_display_page(DISPLAY_PAGE_PARAMETERS);
        }
#endif

        serial_screen_service();

        /*
         * A failed trigger/DMA request does not always produce an ADC error
         * interrupt. Restart a capture that has not completed in time instead
         * of leaving the analyzer permanently at NO SIGNAL.
         */
        if ((adc_finish_fg == 0U) &&
            ((uint32_t)(now_ms - adc_capture_start_ms) >=
             ADC_CAPTURE_TIMEOUT_MS))
        {
            ADC_CaptureStop();

            if (adc_failure_streak <
                ADC_RECOVERY_FAILURE_LIMIT)
            {
                adc_failure_streak++;
            }

            if (adc_failure_streak >=
                ADC_RECOVERY_FAILURE_LIMIT)
            {
                recover_adc_acquisition(
                    &startup_discard_remaining);
                adc_failure_streak = 0U;
            }
            else
            {
                delay_ms(1U);
            }

            ADC_CaptureStart();
            adc_capture_start_ms = HAL_GetTick();
            continue;
        }

        /*
         * Read-only controller health check. It causes no periodic display
         * writes while healthy; only a failed SSD1963 ID check triggers a
         * controller reinitialization and full redraw.
         */
        if ((uint32_t)(now_ms - last_lcd_health_check_ms) >=
            LCD_HEALTH_CHECK_MS)
        {
            last_lcd_health_check_ms = now_ms;

            if (lcd7_recover_if_needed() != 0U)
            {
                g_header_initialized = 0U;
                g_page_dirty = 1U;
                g_last_ui_state = -1;
                reset_dynamic_drawing_state();
                ui_update(&g_result);
                last_lcd_refresh_ms = HAL_GetTick();
            }
        }

        if (adc_finish_fg == 1U)
        {
            ADC_CaptureStop();
            adc_failure_streak = 0U;

            if (startup_discard_remaining > 0U)
            {
                startup_discard_remaining--;

                memset(&g_candidate_result,
                       0,
                       sizeof(g_candidate_result));


                ADC_CaptureStart();
                adc_capture_start_ms = HAL_GetTick();
                continue;
            }

            analyze_signal(&g_candidate_result);
            stabilize_measurement(&g_candidate_result,
                                  &g_result);

            now_ms = HAL_GetTick();

            if ((uint32_t)(now_ms -
                           last_lcd_refresh_ms) >=
                LCD_REFRESH_INTERVAL_MS)
            {
                ui_update(&g_result);
                last_lcd_refresh_ms = now_ms;
            }

            ADC_CaptureStart();
            adc_capture_start_ms = HAL_GetTick();
        }
        else if (adc_finish_fg == 2U)
        {
            ADC_CaptureStop();

            if (adc_failure_streak <
                ADC_RECOVERY_FAILURE_LIMIT)
            {
                adc_failure_streak++;
            }

            memset(&g_candidate_result,
                   0,
                   sizeof(g_candidate_result));

            stabilize_measurement(&g_candidate_result,
                                  &g_result);

            now_ms = HAL_GetTick();

            if ((uint32_t)(now_ms -
                           last_lcd_refresh_ms) >=
                LCD_REFRESH_INTERVAL_MS)
            {
                ui_update(&g_result);
                last_lcd_refresh_ms = now_ms;
            }

            if (adc_failure_streak >=
                ADC_RECOVERY_FAILURE_LIMIT)
            {
                recover_adc_acquisition(
                    &startup_discard_remaining);
                adc_failure_streak = 0U;
            }
            else
            {
                delay_ms(20U);
            }

            ADC_CaptureStart();
            adc_capture_start_ms = HAL_GetTick();
        }
    }
}
