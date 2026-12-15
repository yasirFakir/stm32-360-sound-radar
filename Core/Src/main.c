#include "main.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ssd1306.h"
#include "fonts.h"

/* External ARM Thumb-2 Assembly routine (Core/Src/atan2_asm.s) */
extern int32_t atan2_deg_asm(int32_t y, int32_t x);

ADC_HandleTypeDef  hadc1;
I2C_HandleTypeDef  hi2c1;
TIM_HandleTypeDef  htim2;
UART_HandleTypeDef huart1;

/* ---------- Easy Tuning Parameters ---------- */
#define SOUND_THRESH       220   /* Raised to ignore room noise; triggers on claps */
#define SAMPLE_PERIOD_US   12    /* 12 us/frame (~83.3 kHz per microphone)       */
#define WAVE_LEN           240   /* 240 samples = 2.88 ms waveform window        */
#define PRE_TRIG_LEN       64    /* Keep 64 samples (768 us) BEFORE trigger      */
#define MAX_LAG            65    /* +/- 65 * 12 us = +/- 780 us search range     */
#define VALIDITY_GATE_US   780   /* Max arrival spread across 25 cm array (us)   */
#define MIN_SPREAD_US      20    /* Reject simultaneous flat noise (< 20 us)     */
#define STEPS_PER_REV      2048  /* 28BYJ-48 full-step mode (360 degrees)        */
#define STEP_DELAY_MS      3     /* Smooth, full-torque stepper speed            */
#define HOLD_MS            900   /* Hold OLED result before listening again      */
#define LOCKOUT_MS         350   /* Ignore echoes/motor noise after moving       */
#define OLED_IDLE_MS       1000U /* Idle OLED noise refresh interval (reduces I2C blind time) */
/* -------------------------------------------- */

/* 4-step full-drive sequence for 28BYJ-48 + ULN2003 (IN1..IN4 = PA4..PA7) */
static const uint8_t STEP_SEQ[4][4] = {
  {1, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 1},
  {1, 0, 0, 1}
};

static int32_t  g_current_steps = 0;  /* 0..2047 (boot position = 0 deg) */
static uint8_t  g_step_idx      = 0;
static int32_t  g_mic_base[3]   = {2048, 2048, 2048};
static uint8_t  g_mic_ok[3]     = {1, 1, 1};
static uint32_t g_event_count   = 0;
static uint32_t g_drop_count    = 0;
static int32_t  g_last_peak[3]  = {0, 0, 0};
static uint8_t  g_last_got[3]   = {0, 0, 0};
static int32_t  g_ch_skew_us    = 2;  /* Measured delay between ch0->ch1 (us) */
static uint8_t  g_paused        = 1;  /* Start PAUSED until 'A' is pressed */
static char     g_last_key      = 0;
static char     g_oled_key      = '-';

/* Low-overhead SysTick ('A') pause monitor (active only in RUNNING state) */
static volatile uint8_t g_pause_monitor_en = 0;
static volatile uint8_t g_capturing_wave   = 0;
static volatile uint8_t g_pause_requested  = 0;
static uint8_t          g_a_div            = 0;
static uint8_t          g_a_cnt            = 0;
static uint8_t          g_a_armed          = 0;

/* Pre-trigger circular ring & unwrapped waveform snapshot */
static int16_t  g_ring[3][WAVE_LEN];
static int16_t  g_wave[3][WAVE_LEN];
static int32_t  g_corr[2 * MAX_LAG + 1];

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);

static void dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void uart_print(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

static inline uint16_t adc_read_ch(uint8_t ch)
{
  ADC1->SQR3 = (uint32_t)ch;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  while (!(ADC1->SR & ADC_SR_EOC)) {}
  return (uint16_t)(ADC1->DR & 0x0FFFU);
}

static int32_t motor_angle_deg(void)
{
  return (g_current_steps * 360) / STEPS_PER_REV;
}

static void calibrate_mics(void)
{
  uint32_t sum[3] = {0, 0, 0};
  for (uint16_t i = 0; i < 256; i++)
  {
    sum[0] += adc_read_ch(0);
    sum[1] += adc_read_ch(1);
    sum[2] += adc_read_ch(2);
  }
  for (uint8_t ch = 0; ch < 3; ch++)
  {
    g_mic_base[ch] = (int32_t)(sum[ch] >> 8);
    /* Connected MAX4466 @ 3.3V sits near VCC/2 (~2048). */
    g_mic_ok[ch] = (g_mic_base[ch] >= 900 && g_mic_base[ch] <= 3200) ? 1U : 0U;
  }

  /* Measure inter-channel skew of sequential single-ADC reads (in us) */
  uint16_t t0 = (uint16_t)TIM2->CNT;
  (void)adc_read_ch(0);
  uint16_t t1 = (uint16_t)TIM2->CNT;
  (void)adc_read_ch(1);
  uint16_t t2 = (uint16_t)TIM2->CNT;
  g_ch_skew_us = (int32_t)((uint16_t)(t2 - t0) >> 1);
  (void)t1;
}

static void stepper_apply(uint8_t idx)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, STEP_SEQ[idx][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, STEP_SEQ[idx][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, STEP_SEQ[idx][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, STEP_SEQ[idx][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void stepper_release(void)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
}

/* Optimized 1-row keypad scan for Row 1 only ('1', '2', '3', 'A')
 * Columns driven as Outputs (overrides Blue Pill's R10 pull-up on PA12!):
 *   Cols (Outputs):    PB3 ('1'), PA15 ('2'), PA12 ('3'), PA11 ('A')
 *   Row 1 (Pull-Down): PB7 */
static char keypad_scan_raw(void)
{
  static GPIO_TypeDef * const colPorts[4] = {GPIOB, GPIOA, GPIOA, GPIOA};
  static const uint16_t       colPins[4]  = {GPIO_PIN_3, GPIO_PIN_15, GPIO_PIN_12, GPIO_PIN_11};
  static const char           row1Keys[4] = {'1', '2', '3', 'A'};

  for (uint8_t c = 0; c < 4; c++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15 | GPIO_PIN_12 | GPIO_PIN_11, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(colPorts[c], colPins[c], GPIO_PIN_SET);
    for (volatile uint16_t d = 0; d < 400; d++) { __asm__("nop"); } /* ~30 us settle */

    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
    {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15 | GPIO_PIN_12 | GPIO_PIN_11, GPIO_PIN_RESET);
      return row1Keys[c];
    }
  }

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15 | GPIO_PIN_12 | GPIO_PIN_11, GPIO_PIN_RESET);
  return 0;
}

/* Edge-triggered key read (fires strictly ONCE per press, never repeats while held) */
static char getPressedKey_edge(void)
{
  char k = keypad_scan_raw();
  if (k == 0)
  {
    g_last_key = 0;
    return 0;
  }
  if (k == g_last_key)
  {
    return 0;
  }
  HAL_Delay(30);
  if (keypad_scan_raw() != k) return 0;

  g_last_key = k;
  return k;
}

/* Called every 1 ms from SysTick_Handler. Only scans column 'A' (PA11->PB7)
 * once per 10 ms while RUNNING and outside the 2.1 ms triggered ADC burst. */
void keypad_systick_1ms(void)
{
  if (!g_pause_monitor_en || g_capturing_wave || g_pause_requested)
  {
    return;
  }

  if (++g_a_div < 10U)
  {
    return;
  }
  g_a_div = 0;

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
  for (volatile uint16_t d = 0; d < 200; d++) { __asm__("nop"); } /* ~6-8 us settle */
  GPIO_PinState state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  if (!g_a_armed)
  {
    /* Wait for start press of 'A' to be released before arming pause */
    if (state == GPIO_PIN_RESET)
    {
      if (++g_a_cnt >= 2U)
      {
        g_a_armed = 1U;
        g_a_cnt = 0;
      }
    }
    else
    {
      g_a_cnt = 0;
    }
    return;
  }

  if (state == GPIO_PIN_SET)
  {
    if (++g_a_cnt >= 2U) /* Debounced >= 20 ms */
    {
      g_pause_requested = 1U;
      g_a_cnt = 0;
    }
  }
  else
  {
    g_a_cnt = 0;
  }
}

static uint8_t delay_ms_check_pause(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < ms)
  {
    if (g_pause_requested)
    {
      return 1U;
    }
    HAL_Delay(5);
  }
  return g_pause_requested ? 1U : 0U;
}

/* Rotate 28BYJ-48 to target angle (0..359) using shortest path.
 * Tracks g_current_steps per step so an interrupted move still knows its angle.
 * Returns signed degree change (e.g. +90 for CW, -45 for CCW). */
static int32_t stepper_goto_angle(int32_t target_deg, uint8_t abort_on_pause)
{
  while (target_deg < 0)    target_deg += 360;
  while (target_deg >= 360) target_deg -= 360;

  int32_t target_steps = (target_deg * STEPS_PER_REV) / 360;
  int32_t diff = target_steps - g_current_steps;

  if (diff >  (STEPS_PER_REV / 2)) diff -= STEPS_PER_REV;
  if (diff < -(STEPS_PER_REV / 2)) diff += STEPS_PER_REV;

  /* Physical CW/CCW direction: +diff moves CW (toward Mic 3 at 120 deg) */
  int8_t dir = (diff >= 0) ? 1 : -1;
  int32_t count = (diff >= 0) ? diff : -diff;
  int32_t moved = 0;

  for (int32_t i = 0; i < count; i++)
  {
    if (abort_on_pause && g_pause_requested)
    {
      break;
    }
    g_step_idx = (uint8_t)((g_step_idx + dir + 4) & 3U);
    stepper_apply(g_step_idx);
    g_current_steps += dir;
    if (g_current_steps >= STEPS_PER_REV) g_current_steps -= STEPS_PER_REV;
    if (g_current_steps < 0)              g_current_steps += STEPS_PER_REV;
    moved++;
    HAL_Delay(STEP_DELAY_MS);
  }
  stepper_release();

  return (dir * moved * 360) / STEPS_PER_REV;
}

static void oled_show_boot(const char *msg)
{
  SSD1306_Fill(SSD1306_COLOR_BLACK);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts("ACOUSTIC WAVE", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 16);
  SSD1306_Puts("XCORR 360 MODE", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 32);
  SSD1306_Puts("UART:115200 OK", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 48);
  SSD1306_Puts((char *)msg, &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_UpdateScreen();
}

static void oled_show_ready(void)
{
  char line[24];
  SSD1306_Fill(SSD1306_COLOR_BLACK);

  if (!g_mic_ok[0] || !g_mic_ok[1] || !g_mic_ok[2])
  {
    snprintf(line, sizeof(line), "ERR MIC:%s%s%s",
             g_mic_ok[0] ? "" : "1 ",
             g_mic_ok[1] ? "" : "2 ",
             g_mic_ok[2] ? "" : "3");
    SSD1306_GotoXY(0, 0);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    snprintf(line, sizeof(line), "B:%ld %ld %ld",
             (long)g_mic_base[0], (long)g_mic_base[1], (long)g_mic_base[2]);
    SSD1306_GotoXY(0, 16);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    snprintf(line, sizeof(line), "MTR: %ld deg", (long)motor_angle_deg());
    SSD1306_GotoXY(0, 32);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    SSD1306_GotoXY(0, 48);
    SSD1306_Puts("Check PA0-PA2", &Font_7x10, SSD1306_COLOR_WHITE);
  }
  else if (g_paused)
  {
    snprintf(line, sizeof(line), "PAUSED  MTR:%ld", (long)motor_angle_deg());
    SSD1306_GotoXY(0, 0);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    SSD1306_GotoXY(0, 16);
    SSD1306_Puts("1:M1 2:M2 3:M3", &Font_7x10, SSD1306_COLOR_WHITE);

    snprintf(line, sizeof(line), "LAST KEY: %c", g_oled_key);
    SSD1306_GotoXY(0, 32);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    SSD1306_GotoXY(0, 48);
    SSD1306_Puts("A: START LISTEN", &Font_7x10, SSD1306_COLOR_WHITE);
  }
  else
  {
    snprintf(line, sizeof(line), "MTR:%ld TH:%d", (long)motor_angle_deg(), SOUND_THRESH);
    SSD1306_GotoXY(0, 0);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    snprintf(line, sizeof(line), "E:%lu D:%lu %d%d%d",
             (unsigned long)g_event_count, (unsigned long)g_drop_count,
             g_last_got[0], g_last_got[1], g_last_got[2]);
    SSD1306_GotoXY(0, 22);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    snprintf(line, sizeof(line), "N:%ld %ld %ld",
             (long)g_last_peak[0], (long)g_last_peak[1], (long)g_last_peak[2]);
    SSD1306_GotoXY(0, 46);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);
  }

  SSD1306_UpdateScreen();
}

static void oled_show_event(int32_t angle_deg, int32_t chg_deg,
                            int32_t dt12, int32_t dt13,
                            uint32_t asm_cyc, uint32_t c_cyc)
{
  char line[24];
  SSD1306_Fill(SSD1306_COLOR_BLACK);

  snprintf(line, sizeof(line), "DEG:%ld CHG:%+ld", (long)angle_deg, (long)chg_deg);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  snprintf(line, sizeof(line), "d12:%ld d13:%ld", (long)dt12, (long)dt13);
  SSD1306_GotoXY(0, 16);
  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  snprintf(line, sizeof(line), "ASM:%lu C:%lu", (unsigned long)asm_cyc, (unsigned long)c_cyc);
  SSD1306_GotoXY(0, 32);
  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  snprintf(line, sizeof(line), "MTR:%ld E:%lu", (long)motor_angle_deg(), (unsigned long)g_event_count);
  SSD1306_GotoXY(0, 48);
  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  SSD1306_UpdateScreen();
}

/* Cross-correlate reference waveform a[] against b[] across lags [-MAX_LAG..+MAX_LAG].
 * Positive lag means b[] arrived AFTER a[] (i.e. dt = t_b - t_a > 0).
 * Uses parabolic sub-sample interpolation for ~1-2 us effective resolution. */
static int32_t xcorr_lag_us(const int16_t *a, const int16_t *b, int32_t *out_peak)
{
  int32_t best_k = 0;
  int32_t best_v = -2147483647;
  const int32_t start = MAX_LAG;
  const int32_t end   = WAVE_LEN - MAX_LAG;

  for (int32_t k = -MAX_LAG; k <= MAX_LAG; k++)
  {
    int32_t sum = 0;
    for (int32_t i = start; i < end; i++)
    {
      sum += (int32_t)a[i] * (int32_t)b[i + k];
    }
    g_corr[k + MAX_LAG] = sum;
    if (sum > best_v)
    {
      best_v = sum;
      best_k = k;
    }
  }

  *out_peak = best_v;

  /* Sub-sample parabolic interpolation around peak */
  float delta = 0.0f;
  if (best_k > -MAX_LAG && best_k < MAX_LAG)
  {
    float yl = (float)g_corr[best_k - 1 + MAX_LAG];
    float yc = (float)g_corr[best_k     + MAX_LAG];
    float yr = (float)g_corr[best_k + 1 + MAX_LAG];
    float denom = 2.0f * (yl - 2.0f * yc + yr);
    if (denom < -1.0f || denom > 1.0f)
    {
      delta = (yl - yr) / denom;
      if (delta >  0.5f) delta =  0.5f;
      if (delta < -0.5f) delta = -0.5f;
    }
  }

  return (int32_t)(((float)best_k + delta) * (float)SAMPLE_PERIOD_US);
}

/* Capture synchronized 3-mic waveform using pre-trigger ring buffer + cross-correlation */
static uint8_t capture_sound_wave(int32_t *out_dt12, int32_t *out_dt13)
{
  uint16_t idx = 0;
  uint16_t warmup = 0;
  uint8_t  triggered = 0;
  uint16_t post_count = 0;
  int32_t  peak[3] = {0, 0, 0};
  uint32_t poll_start = HAL_GetTick();
  uint16_t next_t = (uint16_t)TIM2->CNT;

  while (1)
  {
    /* Wait until next exact SAMPLE_PERIOD_US tick */
    while ((int16_t)((uint16_t)TIM2->CNT - next_t) < 0) {}
    next_t = (uint16_t)(next_t + SAMPLE_PERIOD_US);

    int16_t s0 = (int16_t)((int32_t)adc_read_ch(0) - g_mic_base[0]);
    int16_t s1 = (int16_t)((int32_t)adc_read_ch(1) - g_mic_base[1]);
    int16_t s2 = (int16_t)((int32_t)adc_read_ch(2) - g_mic_base[2]);

    g_ring[0][idx] = s0;
    g_ring[1][idx] = s1;
    g_ring[2][idx] = s2;

    int32_t a0 = (s0 < 0) ? -s0 : s0;
    int32_t a1 = (s1 < 0) ? -s1 : s1;
    int32_t a2 = (s2 < 0) ? -s2 : s2;
    if (a0 > peak[0]) peak[0] = a0;
    if (a1 > peak[1]) peak[1] = a1;
    if (a2 > peak[2]) peak[2] = a2;

    idx++;
    if (idx >= WAVE_LEN) idx = 0;

    if (!triggered)
    {
      if (g_pause_requested)
      {
        g_capturing_wave = 0;
        return 0;
      }
      if (warmup < PRE_TRIG_LEN)
      {
        warmup++;
      }
      else if (a0 >= SOUND_THRESH || a1 >= SOUND_THRESH || a2 >= SOUND_THRESH)
      {
        triggered = 1;
        g_capturing_wave = 1;
        post_count = 0;
        g_last_got[0] = (a0 >= SOUND_THRESH) ? 1 : 0;
        g_last_got[1] = (a1 >= SOUND_THRESH) ? 1 : 0;
        g_last_got[2] = (a2 >= SOUND_THRESH) ? 1 : 0;
      }
      else if ((HAL_GetTick() - poll_start) >= OLED_IDLE_MS)
      {
        /* Quiet window elapsed: update live noise readout on OLED */
        g_last_peak[0] = peak[0];
        g_last_peak[1] = peak[1];
        g_last_peak[2] = peak[2];
        return 0;
      }
    }
    else
    {
      post_count++;
      if (post_count >= (WAVE_LEN - PRE_TRIG_LEN))
      {
        break;
      }
    }
  }

  g_capturing_wave = 0;
  if (g_pause_requested)
  {
    return 0;
  }

  /* Save peak amplitudes for live OLED display */
  g_last_peak[0] = peak[0];
  g_last_peak[1] = peak[1];
  g_last_peak[2] = peak[2];

  /* Unwrap circular ring buffer into chronological g_wave[] and remove DC mean */
  for (uint8_t ch = 0; ch < 3; ch++)
  {
    int32_t mean = 0;
    for (uint16_t i = 0; i < WAVE_LEN; i++)
    {
      uint16_t ri = (uint16_t)(idx + i);
      if (ri >= WAVE_LEN) ri -= WAVE_LEN;
      int16_t v = g_ring[ch][ri];
      g_wave[ch][i] = v;
      mean += v;
    }
    mean /= WAVE_LEN;
    for (uint16_t i = 0; i < WAVE_LEN; i++)
    {
      g_wave[ch][i] = (int16_t)(g_wave[ch][i] - mean);
    }
  }

  /* Compute true waveform cross-correlation lags */
  int32_t p12 = 0, p13 = 0;
  int32_t dt12 = xcorr_lag_us(g_wave[0], g_wave[1], &p12);
  int32_t dt13 = xcorr_lag_us(g_wave[0], g_wave[2], &p13);
  if (g_pause_requested) return 0;

  /* Compensate for sequential single-ADC read skew (ch0 -> ch1 -> ch2) */
  dt12 += g_ch_skew_us;
  dt13 += (2 * g_ch_skew_us);

  /* Check physical TDOA validity & positive waveform correlation */
  int32_t dt23 = dt13 - dt12;
  int32_t ad12 = (dt12 < 0) ? -dt12 : dt12;
  int32_t ad13 = (dt13 < 0) ? -dt13 : dt13;
  int32_t ad23 = (dt23 < 0) ? -dt23 : dt23;
  int32_t max_dt = ad12;
  if (ad13 > max_dt) max_dt = ad13;
  if (ad23 > max_dt) max_dt = ad23;

  /* Require real wave correlation & physically possible delay */
  if (p12 <= 0 || p13 <= 0 || max_dt < MIN_SPREAD_US || max_dt > VALIDITY_GATE_US)
  {
    char dbg[64];
    g_drop_count++;
    snprintf(dbg, sizeof(dbg), "DROP,d12=%ld,d13=%ld,p=%ld/%ld\r\n",
             (long)dt12, (long)dt13, (long)p12, (long)p13);
    uart_print(dbg);
    return 0;
  }

  g_last_got[0] = 1; g_last_got[1] = 1; g_last_got[2] = 1;
  *out_dt12 = dt12;
  *out_dt13 = dt13;
  return 1;
}

static void enter_paused_state(void)
{
  g_pause_monitor_en = 0;
  g_capturing_wave = 0;
  g_pause_requested = 0;
  g_paused = 1;
  g_oled_key = 'A';
  g_last_key = 'A'; /* Wait for release before accepting next key in PAUSED state */

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); /* LED off */
  uart_print("KEY,A\r\nKEY,PAUSED\r\n");

  if (g_current_steps != 0)
  {
    oled_show_boot("PAUSING -> MIC 1");
    stepper_goto_angle(0, 0); /* Rotate cleanly back to Mic 1 (0 deg) */
  }
  else
  {
    stepper_release();
  }

  uart_print("MTR_POS,0\r\n");
  oled_show_ready();
}

int main(void)
{
  char uart_buf[160];

  HAL_Init();
  SystemClock_Config();
  dwt_init();

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();

  HAL_TIM_Base_Start(&htim2);
  HAL_ADCEx_Calibration_Start(&hadc1);

  /* Power-up delay & OLED init */
  HAL_Delay(100);
  SSD1306_Init();

  /* Reset software zero to Mic 1 (0 deg) and prompt user */
  g_current_steps = 0;
  oled_show_boot("ALIGN -> MIC 1");
  HAL_Delay(1500);
  oled_show_boot("Calibrating...");

  HAL_Delay(1000);
  calibrate_mics();

  snprintf(uart_buf, sizeof(uart_buf),
           "\r\n=== Acoustic Waveform XCorr Ready (360 deg) ===\r\n"
           "BASE,%ld,%ld,%ld,SKEW_US,%ld\r\n"
           "ANGLE_DEG,DT12_US,DT13_US,ASM_CYC,C_CYC\r\n",
           (long)g_mic_base[0], (long)g_mic_base[1], (long)g_mic_base[2],
           (long)g_ch_skew_us);
  uart_print(uart_buf);

  oled_show_ready();

  while (1)
  {
    int32_t dt12 = 0, dt13 = 0;

    if (g_pause_requested)
    {
      enter_paused_state();
      continue;
    }

    if (!g_mic_ok[0] || !g_mic_ok[1] || !g_mic_ok[2])
    {
      oled_show_ready();
      HAL_Delay(500);
      calibrate_mics();
      continue;
    }

    if (g_paused)
    {
      char key = getPressedKey_edge();
      if (key != 0)
      {
        g_oled_key = key;
        snprintf(uart_buf, sizeof(uart_buf), "KEY,%c\r\n", key);
        uart_print(uart_buf);

        if (key == 'A')
        {
          g_a_div = 0;
          g_a_cnt = 0;
          g_a_armed = 0;
          g_pause_requested = 0;
          g_capturing_wave = 0;
          g_paused = 0;
          g_pause_monitor_en = 1;
          uart_print("KEY,RESUMED\r\n");
          oled_show_ready();
          continue;
        }
        else
        {
          /* While paused, ONLY keys 1, 2, 3 move the motor (assuming boot = Mic 1) */
          if      (key == '1') { stepper_goto_angle(0, 0);   oled_show_ready(); }
          else if (key == '2') { stepper_goto_angle(240, 0); oled_show_ready(); }
          else if (key == '3') { stepper_goto_angle(120, 0); oled_show_ready(); }
          else                 { oled_show_ready(); }

          snprintf(uart_buf, sizeof(uart_buf), "MTR_POS,%ld\r\n", (long)motor_angle_deg());
          uart_print(uart_buf);
        }
      }

      HAL_Delay(20);
      continue;
    }

    if (capture_sound_wave(&dt12, &dt13))
    {
      if (g_pause_requested)
      {
        enter_paused_state();
        continue;
      }

      g_event_count++;

      /* Exact equilateral triangle TDOA vector (0 deg = Mic 1, 120 = Mic 3, 240 = Mic 2):
       * u_east  = (dt12 - dt13) / sqrt(3)  (Q15: 18919 / 32768)
       * u_north = (dt12 + dt13) / 3        (Q15: 10923 / 32768) */
      int32_t u_east  = ((dt12 - dt13) * 18919) >> 15;
      int32_t u_north = ((dt12 + dt13) * 10923) >> 15;

      /* Benchmark ARM Thumb-2 Assembly atan2 LUT */
      uint32_t c0 = DWT->CYCCNT;
      int32_t angle_asm = atan2_deg_asm(u_east, u_north);
      uint32_t asm_cycles = DWT->CYCCNT - c0;

      /* Benchmark standard C atan2f() */
      c0 = DWT->CYCCNT;
      float rad = atan2f((float)u_east, (float)u_north);
      int32_t angle_c = (int32_t)(rad * 57.2957795f);
      if (angle_c < 0) angle_c += 360;
      uint32_t c_cycles = DWT->CYCCNT - c0;

      /* Log to PC over USART1 (PA9 TX / PA10 RX @ 115200) */
      snprintf(uart_buf, sizeof(uart_buf), "%ld,%ld,%ld,%lu,%lu\r\n",
               (long)angle_asm, (long)dt12, (long)dt13,
               (unsigned long)asm_cycles, (unsigned long)c_cycles);
      uart_print(uart_buf);
      (void)angle_c;

      /* Rotate 28BYJ-48 stepper (full 360 deg shortest path, interruptible by 'A') */
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
      int32_t chg_deg = stepper_goto_angle(angle_asm, 1);
      if (g_pause_requested)
      {
        enter_paused_state();
        continue;
      }

      oled_show_event(angle_asm, chg_deg, dt12, dt13, asm_cycles, c_cycles);
      if (delay_ms_check_pause(HOLD_MS))
      {
        enter_paused_state();
        continue;
      }
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

      /* Echo / motor noise lockout */
      if (delay_ms_check_pause(LOCKOUT_MS))
      {
        enter_paused_state();
        continue;
      }
    }

    if (g_pause_requested)
    {
      enter_paused_state();
      continue;
    }

    oled_show_ready();
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* ADC clock = 72 MHz / 6 = 12 MHz */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* PA0, PA1, PA2 as Analog Inputs for 3x MAX4466 mics */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_7CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfig.Channel = ADC_CHANNEL_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfig.Channel = ADC_CHANNEL_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  ADC1->CR2 |= ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL;
}

static void MX_USART1_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;          /* 72 MHz / 72 = 1 MHz (1 us per tick) */
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG(); /* Free PA15, PB3, PB4 while keeping SWD (PA13/PA14) */

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* PC13 built-in LED */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* PA4..PA7 for 28BYJ-48 ULN2003 IN1..IN4 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PB12 for Laser (optional, for later) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* 4x4 Keypad Columns (Outputs — overrides PA12 USB pull-up): PB3, PA15, PA12, PA11 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15 | GPIO_PIN_12 | GPIO_PIN_11, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_15 | GPIO_PIN_12 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 4x4 Keypad Rows (Inputs with Pull-Down): PB7, PB6, PB5, PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
