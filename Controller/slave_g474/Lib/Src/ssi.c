#include "ssi.h"

#include "Experiment_Config.h"
#include "slave_app.h"
#include "spi.h"

#include <stdint.h>

typedef struct {
  uint8_t tx_buf[3];
  uint8_t rx_buf[3];
  volatile uint32_t valid_sample_count;
  volatile uint32_t last_valid_tick_ms;
  volatile uint32_t transfer_start_error_count;
  volatile uint32_t rejected_sample_count;
  volatile uint32_t spi_error_count;
  volatile uint8_t has_valid_sample;
  float verified_angle;
  volatile uint8_t is_first;
  /* 基准双帧确认：使能瞬间的第一帧只作候选，需下一帧与之吻合才锁定
   * verified_angle，避免受扰帧污染基准后所有正确数据被永久拒绝。 */
  volatile uint8_t base_confirmed;
  float candidate_angle;
  /* 传输在途标志：从启动 DMA 起置位，直到完成回调把 rx_buf 解析完才清零，
   * 避免回调期间被 20 kHz 电流环抢占并覆盖正在解析的 rx_buf。 */
  volatile uint8_t in_flight;
  /* 使能重装时若停机轮询发起的 DMA 仍在途，丢弃该旧帧回调，避免串入使能样本。 */
  volatile uint8_t drop_next_cplt;
  volatile uint8_t recovering;
  volatile uint32_t started_ms;
  uint32_t started_cycles;
  uint32_t accepted_cycles;
  uint32_t candidate_cycles;
} SSI_State;

static volatile EncoderSample published;
static SSI_State ssi_state_sp = {
    .tx_buf = {0xFFU, 0xFFU, 0xFFU},
    .is_first = 1U,
};
static uint32_t ssi_background_tick_ms;
volatile uint32_t ssi_abort_count, ssi_raw_frame, ssi_busy_skips;

void SSI_InitClock(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void ssi_restore_interrupts(uint32_t primask)
{
  if ((primask & 1U) == 0U) {
    __enable_irq();
  }
}

EncoderSample SSI_Snapshot(void)
{
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  const EncoderSample copy = published;
  ssi_restore_interrupts(mask);
  return copy;
}

static uint8_t ssi_transfer_idle(const SSI_State *state,
                                 const SPI_HandleTypeDef *hspi)
{
  if (state->recovering || (state->in_flight != 0U) ||
      (HAL_SPI_GetState(hspi) != HAL_SPI_STATE_READY) ||
      (hspi->hdmatx == NULL) || (hspi->hdmarx == NULL) ||
      (hspi->hdmatx->State != HAL_DMA_STATE_READY) ||
      (hspi->hdmarx->State != HAL_DMA_STATE_READY)) {
    return 0U;
  }
  return 1U;
}

static void ssi_process_axis(SSI_State *state, SPI_HandleTypeDef *hspi)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (ssi_transfer_idle(state, hspi) == 0U) {
    ++ssi_busy_skips;
    ssi_restore_interrupts(primask);
    return;
  }
  state->started_ms = HAL_GetTick();
  state->started_cycles = DWT->CYCCNT;
  state->in_flight = 1U;
  if (HAL_SPI_TransmitReceive_DMA(hspi, state->tx_buf, state->rx_buf, 3U) !=
      HAL_OK) {
    state->transfer_start_error_count++;
    state->in_flight = 0U;
  }
  ssi_restore_interrupts(primask);
}

void ssi_process_sp(void)
{
  ssi_process_axis(&ssi_state_sp, &hspi1);
}

static float ssi_angle_delta(float current, float reference)
{
  float delta = current - reference;
  if (delta > 180.0f) {
    delta -= 360.0f;
  }
  if (delta < -180.0f) {
    delta += 360.0f;
  }
  return delta;
}

static void ssi_transfer_complete(SSI_State *state, float *current_angle)
{
  uint32_t raw_data = ((uint32_t)state->rx_buf[0] << 16) |
                      ((uint32_t)state->rx_buf[1] << 8) |
                      (uint32_t)state->rx_buf[2];
  ssi_raw_frame = raw_data;
  raw_data = (raw_data >> 4) & 0x7FFFFUL;
  const float current_raw_angle =
      (float)raw_data * 360.0f / SSI_ENCODER_COUNTS_PER_REV;

  const uint32_t now = HAL_GetTick();
  const uint32_t cycles = state->started_cycles;
  const uint32_t previous = state->base_confirmed ? state->accepted_cycles
                                                   : state->candidate_cycles;
  const float dt = (float)(cycles - previous) / (float)SystemCoreClock;
  /* Physical plausibility only. 0 degrees is valid. Do not guess the
   * vendor-specific alarm bits without the encoder data sheet. */
  float limit = 0.08f + 6.0f * FOC_MAX_RPM * 1.25f * dt;
  if (limit > SSI_MAX_STEP_DEG) limit = SSI_MAX_STEP_DEG;
  const float reference = state->base_confirmed ? state->verified_angle
                                                 : state->candidate_angle;
  const float delta = ssi_angle_delta(current_raw_angle, reference);
  const uint8_t idle = FOC_GetPowerState(LOCAL_AXIS) != 2U;
  const uint8_t reacquire = idle && state->has_valid_sample &&
      now - state->last_valid_tick_ms > SSI_MAX_FRAME_AGE_MS;
  if (state->is_first || reacquire ||
      (!state->base_confirmed && (delta >= limit || delta <= -limit))) {
    state->is_first = 0U;
    state->candidate_angle = current_raw_angle;
    state->candidate_cycles = cycles;
    state->base_confirmed = 0U;
    state->has_valid_sample = 0U;
    published.valid = 0U;
  } else if (delta < limit && delta > -limit) {
    /* Publish related fields together, so the ADC IRQ cannot consume a
     * new angle with a previous timestamp or sample sequence. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state->verified_angle = current_raw_angle;
    state->accepted_cycles = cycles;
    state->base_confirmed = 1U;
    *current_angle = current_raw_angle;
    state->last_valid_tick_ms = now;
    state->has_valid_sample = 1U;
    ++state->valid_sample_count;
    published = (EncoderSample){ssi_raw_frame, cycles, now, state->valid_sample_count,
                                current_raw_angle, 1U};
    ssi_restore_interrupts(mask);
  } else {
    ++state->rejected_sample_count;
  }
  state->in_flight = 0U;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if ((hspi == NULL) || (hspi->Instance != SPI1) ||
      (ssi_state_sp.in_flight == 0U)) {
    return;
  }
  if (ssi_state_sp.drop_next_cplt != 0U) {
    ssi_state_sp.drop_next_cplt = 0U;
    ssi_state_sp.in_flight = 0U;
    return;
  }
  float *angle = LOCAL_AXIS == FOC_AXIS_FY ? &current_angle_fy : &current_angle_sp;
  ssi_transfer_complete(&ssi_state_sp, angle);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if ((hspi != NULL) && (hspi->Instance == SPI1)) {
    ssi_state_sp.spi_error_count++;
    ssi_state_sp.drop_next_cplt = 0U;
    ssi_state_sp.in_flight = 0U;
  }
}

static uint32_t ssi_frame_age_ms(const SSI_State *state)
{
  if (state->has_valid_sample == 0U) {
    return UINT32_MAX;
  }
  return (uint32_t)(HAL_GetTick() - state->last_valid_tick_ms);
}

uint32_t SSI_GetValidSampleCount_sp(void)
{
  return ssi_state_sp.valid_sample_count;
}


uint32_t SSI_GetFrameAgeMs_sp(void)
{
  return ssi_frame_age_ms(&ssi_state_sp);
}


uint8_t SSI_IsFrameFresh_sp(uint32_t max_age_ms)
{
  return (SSI_GetFrameAgeMs_sp() <= max_age_ms) ? 1U : 0U;
}


uint32_t SSI_GetTransferStartErrorCount_sp(void)
{
  return ssi_state_sp.transfer_start_error_count;
}


uint32_t SSI_GetRejectedSampleCount_sp(void)
{
  return ssi_state_sp.rejected_sample_count;
}


uint32_t SSI_GetSpiErrorCount_sp(void)
{
  return ssi_state_sp.spi_error_count;
}


void SSI_Background(void)
{
  const uint32_t now_ms = HAL_GetTick();
  if ((uint32_t)(now_ms - ssi_background_tick_ms) < SSI_BACKGROUND_PERIOD_MS) {
    return;
  }
  ssi_background_tick_ms = now_ms;

  SSI_State *state = &ssi_state_sp;
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (state->recovering || ssi_transfer_idle(state, &hspi1) ||
      (uint32_t)(now_ms - state->started_ms) < SSI_WEDGE_TIMEOUT_MS ||
      (int32_t)(now_ms - state->started_ms) < 0) {
    ssi_restore_interrupts(mask);
    return;
  }
  state->recovering = 1U;
  state->in_flight = 0U;
  ssi_restore_interrupts(mask);
  ++ssi_abort_count;
  if (HAL_SPI_Abort(&hspi1) != HAL_OK) ++state->spi_error_count;
  state->drop_next_cplt = 0U;
  state->started_ms = HAL_GetTick();
  state->recovering = 0U;
}

static void ssi_rearm_validation(SSI_State *state)
{
  state->is_first = 1U;
  published.valid = 0U;
  state->has_valid_sample = 0U;
  state->base_confirmed = 0U;
  state->candidate_angle = 0.0f;
  /* 若停机轮询发起的 DMA 恰好在途，标记丢弃其完成回调，避免旧帧混入使能校验。 */
  state->drop_next_cplt = (state->in_flight != 0U) ? 1U : 0U;
}

void SSI_RearmValidation_sp(void)
{
  ssi_rearm_validation(&ssi_state_sp);
}
