#include "main.h"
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
#define SOUND_THRESH       150   /* High-pass filtered trigger threshold           */
#define SAMPLE_PERIOD_US   12    /* 12 us/frame (~83.3 kHz per microphone)       */
#define WAVE_LEN           240   /* 240 samples = 2.88 ms waveform window        */
#define PRE_TRIG_LEN       64    /* Keep 64 samples (768 us) BEFORE trigger      */
#define NCC_WIN            80    /* 80 samples = 960 us direct-wavefront window  */
#define MAX_LAG            65    /* +/- 65 * 12 us = +/- 780 us search range     */
#define VALIDITY_GATE_US   780   /* Max arrival spread across 25 cm array (us)   */
#define MIN_SPREAD_US      20    /* Reject simultaneous flat noise (< 20 us)     */
#define STEPS_PER_REV      2048  /* 28BYJ-48 full-step mode (360 degrees)        */
#define STEP_DELAY_MS      3     /* Smooth, full-torque stepper speed            */
#define HOLD_MS            900   /* Hold OLED result before listening (motor ON)   */
#define LOCKOUT_MS         350   /* Ignore echoes/motor noise after moving       */
#define STAT_IDLE_MS       100U  /* Live Web App mic meter rate (10 Hz)          */
#define OLED_IDLE_MS       1000U /* Idle OLED noise refresh interval             */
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
static int32_t  g_hp_base_q[3]  = {2048 << 6, 2048 << 6, 2048 << 6}; /* ~207 Hz HPF Q6 */
static uint8_t  g_mic_ok[3]     = {1, 1, 1};
static uint32_t g_event_count   = 0;
static uint32_t g_drop_count    = 0;
static int32_t  g_last_peak[3]  = {0, 0, 0};
static uint8_t  g_last_got[3]   = {0, 0, 0};
static int32_t  g_ch_skew_us    = 2;  /* Measured delay between ch0->ch1 (us) */
static int32_t  g_gain_q8[3]    = {1280, 256, 256}; /* Q8 per-mic gain (256=1.0x, M1=5.0x) */
static int32_t  g_noise_floor[3] = {45, 45, 45};    /* Learned ambient noise EMA per mic */
static int32_t  g_dyn_thresh[3]  = {SOUND_THRESH, SOUND_THRESH, SOUND_THRESH};
static uint32_t g_last_hit_tick  = 0;               /* Freeze ambient learning during anomalies */
static uint32_t g_lockout_until_tick = 0;           /* Non-blocking echo lockout (keeps 10 Hz STAT live) */
static uint8_t  g_paused        = 1;  /* Start PAUSED until 'A' is received */
static uint8_t  g_oled_ok       = 0;  /* Auto-detected at boot (0 = skip I2C stalls) */
static uint8_t  g_motor_en      = 0;  /* 0 = Stage 2 radar-only (no motor delay), 1 = Motor ON */
static uint8_t  g_wave_dump     = 0;  /* 1 = Dump 240x3 g_ring waveforms over UART ('W' toggle) */
static char     g_oled_cmd      = '-';

/* Low-overhead SysTick UART ('A') pause monitor (active only in RUNNING state) */
static volatile uint8_t  g_pause_monitor_en = 0;
static volatile uint8_t  g_capturing_wave   = 0;
static volatile uint8_t  g_pause_requested  = 0;
static volatile uint32_t g_resume_tick      = 0;

/* Pre-trigger circular ring buffer & joint 3-pair correlation arrays */
static int16_t  g_ring[3][WAVE_LEN];
static int32_t  g_c12[2 * MAX_LAG + 1];
static int32_t  g_c13[2 * MAX_LAG + 1];
static int32_t  g_c23[2 * MAX_LAG + 1];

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

static int32_t motor_angle_deg(void)
{
  return (g_current_steps * 360) / STEPS_PER_REV;
}

static int32_t max_dyn_thresh(void)
{
  int32_t m = g_dyn_thresh[0];
  if (g_dyn_thresh[1] > m) m = g_dyn_thresh[1];
  if (g_dyn_thresh[2] > m) m = g_dyn_thresh[2];
  return m;
}

static void update_ambient_noise(const int32_t peak[3])
{
  /* Freeze ambient learning for 1.5s after a valid HIT so continuous streams
   * are not absorbed into the background noise floor. */
  if (g_last_hit_tick != 0U && (HAL_GetTick() - g_last_hit_tick) < 1500U)
  {
    return;
  }
  for (uint8_t ch = 0; ch < 3; ch++)
  {
    g_noise_floor[ch] = ((g_noise_floor[ch] * 7) + peak[ch]) >> 3;
    int32_t th = (g_noise_floor[ch] * 2) + 80;
    if (th < SOUND_THRESH) th = SOUND_THRESH;
    if (th > 900) th = 900;
    g_dyn_thresh[ch] = th;
  }
}

static void uart_send_stat(void)
{
  char buf[96];
  const char *st = (!g_mic_ok[0] || !g_mic_ok[1] || !g_mic_ok[2]) ? "ERR"
                   : (g_paused ? "PAUSED" : "LISTEN");
  snprintf(buf, sizeof(buf),
           "STAT,%s,%ld,%ld,%ld,%ld,%d,%lu,%lu,%u%u%u,%ld,%ld,%ld\r\n",
           st, (long)motor_angle_deg(),
           (long)g_last_peak[0], (long)g_last_peak[1], (long)g_last_peak[2],
           (int)max_dyn_thresh(), (unsigned long)g_event_count, (unsigned long)g_drop_count,
           (unsigned)g_mic_ok[0], (unsigned)g_mic_ok[1], (unsigned)g_mic_ok[2],
           (long)g_mic_base[0], (long)g_mic_base[1], (long)g_mic_base[2]);
  uart_print(buf);
}

static void uart_flush_rx(void)
{
  while (USART1->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE))
  {
    (void)USART1->DR;
  }
}

static char uart_poll_cmd(void)
{
  uint32_t sr = USART1->SR;
  if (sr & USART_SR_RXNE)
  {
    uint32_t dr = USART1->DR;
    if (sr & USART_SR_FE)
    {
      return 0;
    }
    char c = (char)(dr & 0xFFU);
    if (c == 'a') c = 'A';
    if (c == 'g') c = 'G';
    if (c == 'm') c = 'M';
    if (c == 'w') c = 'W';
    if (c == '1' || c == '2' || c == '3' || c == 'A' || c == 'G' || c == 'M' || c == 'W')
    {
      return c;
    }
  }
  else if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE))
  {
    (void)USART1->DR;
  }
  return 0;
}

static inline uint16_t adc_read_ch(uint8_t ch)
{
  ADC1->SQR3 = (uint32_t)ch;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  while (!(ADC1->SR & ADC_SR_EOC)) {}
  return (uint16_t)(ADC1->DR & 0x0FFFU);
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
    g_hp_base_q[ch] = g_mic_base[ch] << 6;
    g_noise_floor[ch] = 45;
    g_dyn_thresh[ch] = SOUND_THRESH;
    /* Connected MAX4466 @ 3.3V sits near VCC/2 (~2048). */
    g_mic_ok[ch] = (g_mic_base[ch] >= 900 && g_mic_base[ch] <= 3200) ? 1U : 0U;
  }
  g_last_hit_tick = 0U;

  /* Measure inter-channel skew of sequential single-ADC reads (in us) */
  uint16_t t0 = (uint16_t)TIM2->CNT;
  (void)adc_read_ch(0);
  uint16_t t1 = (uint16_t)TIM2->CNT;
  (void)adc_read_ch(1);
  uint16_t t2 = (uint16_t)TIM2->CNT;
  g_ch_skew_us = (int32_t)((uint16_t)(t2 - t0) >> 1);
  (void)t1;

  /* Seed per-mic ambient noise floor (~120 ms) so high-gain Mic 1 does not self-trigger */
  int32_t idle_pk[3] = {0, 0, 0};
  uint16_t next_t = (uint16_t)TIM2->CNT;
  for (uint16_t i = 0; i < 10000U; i++)
  {
    while ((int16_t)((uint16_t)TIM2->CNT - next_t) < 0) {}
    next_t = (uint16_t)(next_t + SAMPLE_PERIOD_US);
    for (uint8_t ch = 0; ch < 3; ch++)
    {
      int32_t r = (int32_t)adc_read_ch(ch);
      int32_t h = r - (g_hp_base_q[ch] >> 6);
      g_hp_base_q[ch] += h;
      if (i >= 400U)
      {
        int32_t s = (h * g_gain_q8[ch]) >> 8;
        int32_t a = (s < 0) ? -s : s;
        if (a > idle_pk[ch]) idle_pk[ch] = a;
      }
    }
  }
  for (uint8_t ch = 0; ch < 3; ch++)
  {
    g_noise_floor[ch] = idle_pk[ch];
    int32_t th = (g_noise_floor[ch] * 2) + 80;
    if (th < SOUND_THRESH) th = SOUND_THRESH;
    if (th > 900) th = 900;
    g_dyn_thresh[ch] = th;
  }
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

/* Called every 1 ms from SysTick_Handler. Polls USART1 RX (PA10) for 'A'
 * while RUNNING and outside the 2.1 ms triggered ADC burst. */
void uart_systick_1ms(void)
{
  if (!g_pause_monitor_en || g_capturing_wave || g_pause_requested)
  {
    return;
  }

  /* Ignore post-resume settle window (350 ms) */
  if ((HAL_GetTick() - g_resume_tick) < 350U)
  {
    (void)uart_poll_cmd();
    return;
  }

  if (uart_poll_cmd() == 'A')
  {
    g_pause_requested = 1U;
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

  if (!g_motor_en)
  {
    g_current_steps = target_steps;
    return (diff * 360) / STEPS_PER_REV;
  }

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
  if (!g_oled_ok) return;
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
  if (!g_oled_ok) return;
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

    snprintf(line, sizeof(line), "LAST CMD: %c", g_oled_cmd);
    SSD1306_GotoXY(0, 32);
    SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

    SSD1306_GotoXY(0, 48);
    SSD1306_Puts("A: START LISTEN", &Font_7x10, SSD1306_COLOR_WHITE);
  }
  else
  {
    snprintf(line, sizeof(line), "MTR:%ld TH:%d", (long)motor_angle_deg(), (int)max_dyn_thresh());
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
  if (!g_oled_ok) return;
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

static inline int16_t apply_sw_gain(int32_t s, uint8_t ch)
{
  int32_t v = (s * g_gain_q8[ch]) >> 8;
  if (v >  2047) v =  2047;
  if (v < -2047) v = -2047;
  return (int16_t)v;
}

/* Auto-balance per-mic Q8 software gains using a steady center tone (~1.2 s) */
static void calibrate_mic_gains(void)
{
  uint32_t abs_sum[3] = {0, 0, 0};
  const uint16_t N = 15000U;
  uint16_t next_t = (uint16_t)TIM2->CNT;

  uart_print("GAIN_CAL: Play steady tone above center...\r\n");
  for (uint16_t i = 0; i < N; i++)
  {
    while ((int16_t)((uint16_t)TIM2->CNT - next_t) < 0) {}
    next_t = (uint16_t)(next_t + 60U);

    for (uint8_t ch = 0; ch < 3; ch++)
    {
      int32_t r = (int32_t)adc_read_ch(ch);
      int32_t s = r - (g_hp_base_q[ch] >> 6);
      g_hp_base_q[ch] += s;
      if (i >= 400U)
      {
        abs_sum[ch] += (uint32_t)((s < 0) ? -s : s);
      }
    }
  }

  uint32_t max_sum = abs_sum[0];
  if (abs_sum[1] > max_sum) max_sum = abs_sum[1];
  if (abs_sum[2] > max_sum) max_sum = abs_sum[2];

  if (max_sum > 0U)
  {
    for (uint8_t ch = 0; ch < 3; ch++)
    {
      if (abs_sum[ch] > 0U)
      {
        int32_t g = (int32_t)((max_sum * 256ULL) / abs_sum[ch]);
        if (g < 256)  g = 256;
        if (g > 2048) g = 2048; /* Cap at 8.0x to limit quantization noise */
        g_gain_q8[ch] = g;
      }
    }
  }

  char buf[64];
  snprintf(buf, sizeof(buf), "GAIN_Q8,%ld,%ld,%ld\r\n",
           (long)g_gain_q8[0], (long)g_gain_q8[1], (long)g_gain_q8[2]);
  uart_print(buf);
}

static uint32_t isqrt64(uint64_t x)
{
  uint64_t res = 0;
  uint64_t bit = 1ULL << 62;
  while (bit > x) bit >>= 2;
  while (bit != 0)
  {
    if (x >= res + bit)
    {
      x -= res + bit;
      res = (res >> 1) + bit;
    }
    else
    {
      res >>= 1;
    }
    bit >>= 2;
  }
  return (uint32_t)res;
}

/* Compute per-lag Normalized Cross-Correlation in [-1000..+1000] over NCC_WIN samples */
static void compute_pair_ncc(const int16_t *a, const int16_t *b, int32_t *out_q10)
{
  const int32_t start = MAX_LAG;
  const int32_t end   = MAX_LAG + NCC_WIN;
  uint64_t ea = 0;
  for (int32_t i = start; i < end; i++)
  {
    int32_t va = a[i];
    ea += (uint64_t)((int64_t)va * va);
  }
  uint32_t sqrt_ea = isqrt64(ea);
  if (sqrt_ea == 0U)
  {
    for (int32_t k = 0; k <= 2 * MAX_LAG; k++) out_q10[k] = 0;
    return;
  }

  uint64_t eb = 0;
  for (int32_t i = start; i < end; i++)
  {
    int32_t vb = b[i - MAX_LAG];
    eb += (uint64_t)((int64_t)vb * vb);
  }

  for (int32_t k = -MAX_LAG; k <= MAX_LAG; k++)
  {
    int32_t dot = 0;
    for (int32_t i = start; i < end; i++)
    {
      dot += (int32_t)a[i] * (int32_t)b[i + k];
    }
    uint64_t denom = (uint64_t)sqrt_ea * (uint64_t)isqrt64(eb);
    out_q10[k + MAX_LAG] = (denom > 0ULL) ? (int32_t)(((int64_t)dot * 1000LL) / (int64_t)denom) : 0;

    if (k < MAX_LAG)
    {
      int32_t old_v = b[start + k];
      int32_t new_v = b[end + k];
      eb = eb - (uint64_t)((int64_t)old_v * old_v) + (uint64_t)((int64_t)new_v * new_v);
    }
  }
}

static int32_t parabolic_lag_us(int32_t best_k, int32_t yl, int32_t yc, int32_t yr)
{
  int32_t delta_us = 0;
  if (best_k > -MAX_LAG && best_k < MAX_LAG)
  {
    int64_t denom = 2LL * ((int64_t)yl - 2LL * (int64_t)yc + (int64_t)yr);
    if (denom < -1 || denom > 1)
    {
      int64_t num = ((int64_t)yl - (int64_t)yr) * (int64_t)SAMPLE_PERIOD_US;
      delta_us = (int32_t)(num / denom);
      int32_t half_p = SAMPLE_PERIOD_US / 2;
      if (delta_us >  half_p) delta_us =  half_p;
      if (delta_us < -half_p) delta_us = -half_p;
    }
  }
  return (best_k * SAMPLE_PERIOD_US) + delta_us;
}

static void reverse_i16(int16_t *arr, uint16_t l, uint16_t r)
{
  while (l < r)
  {
    int16_t tmp = arr[l];
    arr[l] = arr[r];
    arr[r] = tmp;
    l++;
    r--;
  }
}

/* Pure-integer C atan2 (0..359 deg) used for ASM-vs-C cycle benchmark without libm */
static int32_t atan2_deg_c(int32_t y, int32_t x)
{
  if (x == 0 && y == 0) return 0;
  int32_t ax = (x < 0) ? -x : x;
  int32_t ay = (y < 0) ? -y : y;
  int32_t deg;
  if (ax >= ay)
  {
    int32_t r = (ay << 10) / ax; /* Q10 in [0..1024] */
    deg = (45 * r + ((11 * r * (1024 - r)) >> 10)) >> 10;
  }
  else
  {
    int32_t r = (ax << 10) / ay;
    deg = 90 - ((45 * r + ((11 * r * (1024 - r)) >> 10)) >> 10);
  }
  if (x < 0 && y >= 0) deg = 180 - deg;
  else if (x < 0 && y < 0) deg = 180 + deg;
  else if (x >= 0 && y < 0) deg = 360 - deg;
  if (deg >= 360) deg -= 360;
  return deg;
}

static void uart_dump_wave(uint8_t hit, int32_t dt12, int32_t dt13,
                           int32_t n12, int32_t n13, int32_t n23)
{
  char buf[96];
  snprintf(buf, sizeof(buf),
           "WAVE_BEGIN,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
           (unsigned)hit, (long)dt12, (long)dt13,
           (long)n12, (long)n13, (long)n23,
           (long)g_last_peak[0], (long)g_last_peak[1], (long)g_last_peak[2],
           (long)g_ch_skew_us);
  uart_print(buf);
  for (uint16_t i = 0; i < WAVE_LEN; i++)
  {
    snprintf(buf, sizeof(buf), "W,%d,%d,%d\r\n",
             (int)g_ring[0][i], (int)g_ring[1][i], (int)g_ring[2][i]);
    uart_print(buf);
  }
  uart_print("WAVE_END\r\n");
}

/* Capture synchronized 3-mic waveform using pre-trigger ring buffer + cross-correlation */
static uint8_t capture_sound_wave(int32_t *out_dt12, int32_t *out_dt13)
{
  static uint8_t s_need_warmup = 1;
  uint16_t idx = 0;
  uint16_t warmup = s_need_warmup ? 0U : 320U;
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

    int32_t r0 = (int32_t)adc_read_ch(0);
    int32_t r1 = (int32_t)adc_read_ch(1);
    int32_t r2 = (int32_t)adc_read_ch(2);

    /* Leaky DC/hum high-pass (~207 Hz @ 83.3 kHz) + Q8 per-mic software gain */
    int32_t h0 = r0 - (g_hp_base_q[0] >> 6); g_hp_base_q[0] += h0;
    int32_t h1 = r1 - (g_hp_base_q[1] >> 6); g_hp_base_q[1] += h1;
    int32_t h2 = r2 - (g_hp_base_q[2] >> 6); g_hp_base_q[2] += h2;

    int16_t s0 = apply_sw_gain(h0, 0);
    int16_t s1 = apply_sw_gain(h1, 1);
    int16_t s2 = apply_sw_gain(h2, 2);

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
      if (warmup < 320U)
      {
        warmup++;
        if (warmup == 320U)
        {
          /* Discard initial HPF settle once */
          s_need_warmup = 0;
          peak[0] = 0; peak[1] = 0; peak[2] = 0;
        }
      }
      else if ((g_lockout_until_tick == 0U || (int32_t)(HAL_GetTick() - g_lockout_until_tick) >= 0) &&
               (a0 >= g_dyn_thresh[0] || a1 >= g_dyn_thresh[1] || a2 >= g_dyn_thresh[2]))
      {
        g_lockout_until_tick = 0U;
        triggered = 1;
        g_capturing_wave = 1;
        post_count = 0;
        g_last_got[0] = (a0 >= g_dyn_thresh[0]) ? 1 : 0;
        g_last_got[1] = (a1 >= g_dyn_thresh[1]) ? 1 : 0;
        g_last_got[2] = (a2 >= g_dyn_thresh[2]) ? 1 : 0;
      }
      else if ((HAL_GetTick() - poll_start) >= STAT_IDLE_MS)
      {
        /* 10 Hz live noise readout + adaptive ambient noise learning */
        g_last_peak[0] = peak[0];
        g_last_peak[1] = peak[1];
        g_last_peak[2] = peak[2];
        update_ambient_noise(peak);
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

  /* Save peak amplitudes for live Web App / OLED display */
  g_last_peak[0] = peak[0];
  g_last_peak[1] = peak[1];
  g_last_peak[2] = peak[2];

  /* Unwrap circular ring buffer in-place into chronological order and remove DC mean */
  for (uint8_t ch = 0; ch < 3; ch++)
  {
    if (idx > 0U && idx < WAVE_LEN)
    {
      reverse_i16(g_ring[ch], 0U, (uint16_t)(idx - 1U));
      reverse_i16(g_ring[ch], idx, (uint16_t)(WAVE_LEN - 1U));
      reverse_i16(g_ring[ch], 0U, (uint16_t)(WAVE_LEN - 1U));
    }
    int32_t mean = 0;
    for (uint16_t i = 0; i < WAVE_LEN; i++)
    {
      mean += g_ring[ch][i];
    }
    mean /= WAVE_LEN;
    for (uint16_t i = 0; i < WAVE_LEN; i++)
    {
      g_ring[ch][i] = (int16_t)(g_ring[ch][i] - mean);
    }
  }

  /* Precompute 3-pair per-lag Normalized Cross-Correlations ([-1000..+1000]) */
  compute_pair_ncc(g_ring[0], g_ring[1], g_c12);
  compute_pair_ncc(g_ring[0], g_ring[2], g_c13);
  compute_pair_ncc(g_ring[1], g_ring[2], g_c23);
  if (g_pause_requested) return 0;

  /* Joint 3-pair triangle search: maximize sum(ncc12[k12] + ncc13[k13] + ncc23[k13 - k12])
   * Per-lag normalization removes energy bias from late room/desk reflections. */
  int32_t best_k12 = 0, best_k13 = 0;
  int32_t best_score = -2147483647;
  for (int32_t k12 = -MAX_LAG; k12 <= MAX_LAG; k12 += 3)
  {
    int32_t s12 = g_c12[k12 + MAX_LAG];
    for (int32_t k13 = -MAX_LAG; k13 <= MAX_LAG; k13 += 3)
    {
      int32_t k23 = k13 - k12;
      if (k23 < -MAX_LAG || k23 > MAX_LAG) continue;
      int32_t sc = s12 + g_c13[k13 + MAX_LAG] + g_c23[k23 + MAX_LAG];
      if (sc > best_score)
      {
        best_score = sc;
        best_k12 = k12;
        best_k13 = k13;
      }
    }
  }

  /* Fine local search (+/- 3 samples around coarse triangle winner) */
  int32_t c12 = best_k12, c13 = best_k13;
  best_score = -2147483647;
  for (int32_t k12 = c12 - 3; k12 <= c12 + 3; k12++)
  {
    if (k12 < -MAX_LAG || k12 > MAX_LAG) continue;
    int32_t s12 = g_c12[k12 + MAX_LAG];
    for (int32_t k13 = c13 - 3; k13 <= c13 + 3; k13++)
    {
      if (k13 < -MAX_LAG || k13 > MAX_LAG) continue;
      int32_t k23 = k13 - k12;
      if (k23 < -MAX_LAG || k23 > MAX_LAG) continue;
      int32_t sc = s12 + g_c13[k13 + MAX_LAG] + g_c23[k23 + MAX_LAG];
      if (sc > best_score)
      {
        best_score = sc;
        best_k12 = k12;
        best_k13 = k13;
      }
    }
  }

  int32_t best_k23 = best_k13 - best_k12;
  int32_t n12 = g_c12[best_k12 + MAX_LAG] / 10;
  int32_t n13 = g_c13[best_k13 + MAX_LAG] / 10;
  int32_t n23 = g_c23[best_k23 + MAX_LAG] / 10;

  int32_t dt12 = parabolic_lag_us(best_k12,
                                  (best_k12 > -MAX_LAG) ? g_c12[best_k12 - 1 + MAX_LAG] : g_c12[best_k12 + MAX_LAG],
                                  g_c12[best_k12 + MAX_LAG],
                                  (best_k12 <  MAX_LAG) ? g_c12[best_k12 + 1 + MAX_LAG] : g_c12[best_k12 + MAX_LAG]);
  int32_t dt13 = parabolic_lag_us(best_k13,
                                  (best_k13 > -MAX_LAG) ? g_c13[best_k13 - 1 + MAX_LAG] : g_c13[best_k13 + MAX_LAG],
                                  g_c13[best_k13 + MAX_LAG],
                                  (best_k13 <  MAX_LAG) ? g_c13[best_k13 + 1 + MAX_LAG] : g_c13[best_k13 + MAX_LAG]);

  /* Compensate for sequential single-ADC read skew (ch0 -> ch1 -> ch2) */
  dt12 += g_ch_skew_us;
  dt13 += (2 * g_ch_skew_us);

  int32_t dt23 = dt13 - dt12;
  int32_t ad12 = (dt12 < 0) ? -dt12 : dt12;
  int32_t ad13 = (dt13 < 0) ? -dt13 : dt13;
  int32_t ad23 = (dt23 < 0) ? -dt23 : dt23;
  int32_t max_dt = ad12;
  if (ad13 > max_dt) max_dt = ad13;
  if (ad23 > max_dt) max_dt = ad23;

  /* Require strong normalized correlation across all 3 pairs & physical spread */
  if (n12 < 35 || n13 < 35 || n23 < 25 ||
      max_dt < MIN_SPREAD_US || max_dt > VALIDITY_GATE_US)
  {
    char dbg[72];
    g_drop_count++;
    snprintf(dbg, sizeof(dbg), "DROP,d12=%ld,d13=%ld,n=%ld/%ld/%ld\r\n",
             (long)dt12, (long)dt13, (long)n12, (long)n13, (long)n23);
    uart_print(dbg);
    if (g_wave_dump)
    {
      uart_dump_wave(0U, dt12, dt13, n12, n13, n23);
    }
    return 0;
  }

  if (g_wave_dump)
  {
    uart_dump_wave(1U, dt12, dt13, n12, n13, n23);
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
  g_oled_cmd = 'A';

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

  uart_flush_rx();
  uart_print("MTR_POS,0\r\n");
  uart_send_stat();
  oled_show_ready();
}

int main(void)
{
  char uart_buf[160];

  HAL_Init();
  SystemClock_Config();
  dwt_init();

  MX_GPIO_Init();
#ifdef MOTOR_TEST
  MX_USART1_UART_Init();
  uart_print("\r\n=== MOTOR TEST READY (PA4..PA7) ===\r\n");
  while (1)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    uart_print("MOTOR: CW 360\r\n");
    for (int32_t i = 0; i < STEPS_PER_REV; i++)
    {
      g_step_idx = (uint8_t)((g_step_idx + 1U) & 3U);
      stepper_apply(g_step_idx);
      HAL_Delay(STEP_DELAY_MS);
    }
    stepper_release();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(400);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    uart_print("MOTOR: CCW 360\r\n");
    for (int32_t i = 0; i < STEPS_PER_REV; i++)
    {
      g_step_idx = (uint8_t)((g_step_idx + 3U) & 3U);
      stepper_apply(g_step_idx);
      HAL_Delay(STEP_DELAY_MS);
    }
    stepper_release();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(400);
  }
#endif
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();

  HAL_TIM_Base_Start(&htim2);
  HAL_ADCEx_Calibration_Start(&hadc1);

#ifdef MIC_TEST
  uint8_t oled_ok = (HAL_I2C_IsDeviceReady(&hi2c1, 0x78U, 1U, 20U) == HAL_OK) ? 1U : 0U;
  if (oled_ok)
  {
    HAL_Delay(50);
    SSD1306_Init();
  }
  uint32_t mic_hits = 0;
  uart_print("\r\n=== STAGE 1: MIC DIAGNOSTIC + SW GAIN (Send 'G' to auto-balance) ===\r\n");
  uart_print("Pins: M1=PA0, M2=PA1, M3=PA2 | Target DC ~2048 | Clap PK >= 150\r\n");

  while (1)
  {
    if (uart_poll_cmd() == 'G')
    {
      calibrate_mic_gains();
    }

    uint32_t sum[3] = {0, 0, 0};
    int32_t  vmin[3] = {4095, 4095, 4095};
    int32_t  vmax[3] = {0, 0, 0};
    const uint16_t N = 2000U; /* ~40 ms capture window */
    uint16_t next_t = (uint16_t)TIM2->CNT;

    for (uint16_t i = 0; i < N; i++)
    {
      while ((int16_t)((uint16_t)TIM2->CNT - next_t) < 0) {}
      next_t = (uint16_t)(next_t + 20U); /* 50 kHz per mic */

      for (uint8_t ch = 0; ch < 3; ch++)
      {
        int32_t v = (int32_t)adc_read_ch(ch);
        sum[ch] += (uint32_t)v;
        if (v < vmin[ch]) vmin[ch] = v;
        if (v > vmax[ch]) vmax[ch] = v;
      }
    }

    int32_t dc[3], raw_pk[3], pk[3], pp[3];
    uint8_t ok[3];
    for (uint8_t ch = 0; ch < 3; ch++)
    {
      dc[ch] = (int32_t)(sum[ch] / N);
      int32_t raw_pp = vmax[ch] - vmin[ch];
      int32_t hi = vmax[ch] - dc[ch];
      int32_t lo = dc[ch] - vmin[ch];
      raw_pk[ch] = (hi > lo) ? hi : lo;
      pk[ch] = (raw_pk[ch] * g_gain_q8[ch]) >> 8;
      pp[ch] = (raw_pp * g_gain_q8[ch]) >> 8;
      if (pk[ch] > 2047) pk[ch] = 2047;
      ok[ch] = (dc[ch] >= 900 && dc[ch] <= 3200) ? 1U : 0U;
    }

    /* Compute 3-mic sensitivity balance % after SW gain (min_pp / max_pp * 100) */
    int32_t min_pp = pp[0], max_pp = pp[0];
    if (pp[1] < min_pp) min_pp = pp[1];
    if (pp[2] < min_pp) min_pp = pp[2];
    if (pp[1] > max_pp) max_pp = pp[1];
    if (pp[2] > max_pp) max_pp = pp[2];
    int32_t bal_pct = (max_pp > 0) ? ((min_pp * 100) / max_pp) : 100;

    /* LED ON & increment hit counter if any mic exceeds trigger threshold 150 */
    if (pk[0] >= SOUND_THRESH || pk[1] >= SOUND_THRESH || pk[2] >= SOUND_THRESH)
    {
      mic_hits++;
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    else
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    const char *st = (ok[0] && ok[1] && ok[2]) ? "LISTEN" : "ERR";
    snprintf(uart_buf, sizeof(uart_buf),
             "STAT,%s,0,%ld,%ld,%ld,%d,%lu,0,%u%u%u,%ld,%ld,%ld\r\n",
             st, (long)pk[0], (long)pk[1], (long)pk[2],
             SOUND_THRESH, (unsigned long)mic_hits,
             (unsigned)ok[0], (unsigned)ok[1], (unsigned)ok[2],
             (long)dc[0], (long)dc[1], (long)dc[2]);
    uart_print(uart_buf);

    snprintf(uart_buf, sizeof(uart_buf),
             "SW_PK[%ld,%ld,%ld] RAW_PK[%ld,%ld,%ld] G[%ld,%ld,%ld] BAL:%ld%%\r\n",
             (long)pk[0], (long)pk[1], (long)pk[2],
             (long)raw_pk[0], (long)raw_pk[1], (long)raw_pk[2],
             (long)g_gain_q8[0], (long)g_gain_q8[1], (long)g_gain_q8[2],
             (long)bal_pct);
    uart_print(uart_buf);

    if (oled_ok)
    {
      char line[24];
      SSD1306_Fill(SSD1306_COLOR_BLACK);
      SSD1306_GotoXY(0, 0);
      SSD1306_Puts("STAGE 1: MIC TEST", &Font_7x10, SSD1306_COLOR_WHITE);
      snprintf(line, sizeof(line), "M1:%4ld PK:%4ld", (long)dc[0], (long)pk[0]);
      SSD1306_GotoXY(0, 16);
      SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);
      snprintf(line, sizeof(line), "M2:%4ld PK:%4ld", (long)dc[1], (long)pk[1]);
      SSD1306_GotoXY(0, 32);
      SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);
      snprintf(line, sizeof(line), "M3:%4ld PK:%4ld", (long)dc[2], (long)pk[2]);
      SSD1306_GotoXY(0, 48);
      SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);
      SSD1306_UpdateScreen();
    }

    HAL_Delay(200);
  }
#endif

  /* Power-up delay & OLED init */
  HAL_Delay(100);
  SSD1306_Init();

#ifdef OLED_HELLO_TEST
  SSD1306_Fill(SSD1306_COLOR_BLACK);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts("HELLO WORLD!", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 18);
  SSD1306_Puts("OLED I2C1 OK", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 34);
  SSD1306_Puts("SCL:PB6 SDA:PB7", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 50);
  SSD1306_Puts("STM32F103C6 TEST", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_UpdateScreen();
  uart_print("\r\nOLED HELLO WORLD READY (PB6=SCL, PB7=SDA)\r\n");
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(500);
  }
#endif

  /* Probe OLED once (skip I2C timeouts if disconnected) */
  g_oled_ok = (HAL_I2C_IsDeviceReady(&hi2c1, 0x78U, 1U, 20U) == HAL_OK) ? 1U : 0U;
  if (g_oled_ok)
  {
    SSD1306_Init();
  }

  /* Reset software zero to Mic 1 (0 deg) and prompt user */
  g_current_steps = 0;
  if (g_oled_ok)
  {
    oled_show_boot("ALIGN -> MIC 1");
    HAL_Delay(1500);
    oled_show_boot("Calibrating...");
    HAL_Delay(1000);
  }
  else
  {
    HAL_Delay(200);
  }
  calibrate_mics();

  snprintf(uart_buf, sizeof(uart_buf),
           "\r\n=== Acoustic Waveform XCorr Ready (360 deg) ===\r\n"
           "BASE,%ld,%ld,%ld,SKEW_US,%ld\r\n"
           "ANGLE_DEG,DT12_US,DT13_US,ASM_CYC,C_CYC\r\n",
           (long)g_mic_base[0], (long)g_mic_base[1], (long)g_mic_base[2],
           (long)g_ch_skew_us);
  uart_print(uart_buf);

  oled_show_ready();
  uart_send_stat();
  uint32_t last_stat_tick = HAL_GetTick();
  uint32_t last_oled_tick = HAL_GetTick();

  while (1)
  {
    int32_t dt12 = 0, dt13 = 0;

    if (g_pause_requested)
    {
      enter_paused_state();
      last_stat_tick = HAL_GetTick();
      continue;
    }

    if (!g_mic_ok[0] || !g_mic_ok[1] || !g_mic_ok[2])
    {
      oled_show_ready();
      uart_send_stat();
      HAL_Delay(500);
      calibrate_mics();
      continue;
    }

    if (g_paused)
    {
      char key = uart_poll_cmd();
      if (key != 0)
      {
        g_oled_cmd = key;
        snprintf(uart_buf, sizeof(uart_buf), "KEY,%c\r\n", key);
        uart_print(uart_buf);

        if (key == 'A')
        {
          g_pause_requested = 0;
          g_capturing_wave = 0;
          g_paused = 0;
          g_resume_tick = HAL_GetTick();
          uart_flush_rx();
          g_pause_monitor_en = 1;
          uart_print("KEY,RESUMED\r\n");
          uart_send_stat();
          oled_show_ready();
          continue;
        }
        else if (key == 'M')
        {
          g_motor_en = g_motor_en ? 0U : 1U;
          uart_print(g_motor_en ? "MOTOR,ON\r\n" : "MOTOR,OFF\r\n");
        }
        else if (key == 'W')
        {
          g_wave_dump = g_wave_dump ? 0U : 1U;
          uart_print(g_wave_dump ? "WAVE_DUMP,ON\r\n" : "WAVE_DUMP,OFF\r\n");
        }
        else if (key == 'G')
        {
          calibrate_mic_gains();
        }
        else
        {
          /* Keys 1, 2, 3 move the motor (assuming boot = Mic 1) */
          if      (key == '1') { stepper_goto_angle(0, 0);   oled_show_ready(); }
          else if (key == '2') { stepper_goto_angle(240, 0); oled_show_ready(); }
          else if (key == '3') { stepper_goto_angle(120, 0); oled_show_ready(); }
          else                 { oled_show_ready(); }

          snprintf(uart_buf, sizeof(uart_buf), "MTR_POS,%ld\r\n", (long)motor_angle_deg());
          uart_print(uart_buf);
          uart_send_stat();
          last_stat_tick = HAL_GetTick();
        }
      }

      if ((HAL_GetTick() - last_stat_tick) >= STAT_IDLE_MS)
      {
        last_stat_tick = HAL_GetTick();
        uart_send_stat();
      }

      HAL_Delay(15);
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
      g_last_hit_tick = HAL_GetTick();

      /* Exact equilateral triangle TDOA vector (0 deg = Mic 1, 120 = Mic 3, 240 = Mic 2):
       * u_east  = (dt12 - dt13) / sqrt(3)  (Q15: 18919 / 32768)
       * u_north = (dt12 + dt13) / 3        (Q15: 10923 / 32768) */
      int32_t u_east  = ((dt12 - dt13) * 18919) >> 15;
      int32_t u_north = ((dt12 + dt13) * 10923) >> 15;

      /* Benchmark ARM Thumb-2 Assembly atan2 LUT */
      uint32_t c0 = DWT->CYCCNT;
      int32_t angle_asm = atan2_deg_asm(u_east, u_north);
      uint32_t asm_cycles = DWT->CYCCNT - c0;

      /* Benchmark integer C atan2 */
      c0 = DWT->CYCCNT;
      int32_t angle_c = atan2_deg_c(u_east, u_north);
      uint32_t c_cycles = DWT->CYCCNT - c0;

      /* Log to PC over USART1 (PA9 TX / PA10 RX @ 115200) */
      snprintf(uart_buf, sizeof(uart_buf), "%ld,%ld,%ld,%lu,%lu\r\n",
               (long)angle_asm, (long)dt12, (long)dt13,
               (unsigned long)asm_cycles, (unsigned long)c_cycles);
      uart_print(uart_buf);
      (void)angle_c;

      /* Rotate 28BYJ-48 stepper if enabled (0 ms if motor OFF in Stage 2) */
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
      int32_t chg_deg = stepper_goto_angle(angle_asm, 1);
      if (g_pause_requested)
      {
        enter_paused_state();
        continue;
      }

      snprintf(uart_buf, sizeof(uart_buf), "CHG,%ld,%ld,%ld\r\n",
               (long)angle_asm, (long)chg_deg, (long)motor_angle_deg());
      uart_print(uart_buf);

      oled_show_event(angle_asm, chg_deg, dt12, dt13, asm_cycles, c_cycles);
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
      /* Non-blocking echo / motor noise lockout so 10 Hz mic sense stays live */
      g_lockout_until_tick = HAL_GetTick() + (g_motor_en ? (HOLD_MS + LOCKOUT_MS) : 550U);
      last_oled_tick = HAL_GetTick();
      uart_send_stat();
    }

    if (g_pause_requested)
    {
      enter_paused_state();
      continue;
    }

    uart_send_stat();
    if (g_oled_ok && (HAL_GetTick() - last_oled_tick) >= OLED_IDLE_MS)
    {
      last_oled_tick = HAL_GetTick();
      oled_show_ready();
    }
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
  GPIO_InitStruct.Pull = GPIO_PULLUP;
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
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
