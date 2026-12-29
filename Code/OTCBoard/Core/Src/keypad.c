#include "main.h"
#include "cmsis_os.h"
#include "usbd_hid.h"
#include "keypad.h"
#include <string.h>

extern ADC_HandleTypeDef hadc1, hadc2;
extern DMA_HandleTypeDef hdma_adc1, hdma_adc2;
extern OPAMP_HandleTypeDef hopamp3;
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ---- Tunables --------------------------------------------------------------- */
#define TRAVEL_UM        4000   /* full mechanical travel                          */
#define ACT_UM           2000   /* key counts as pressed at/after this depth       */
#define REL_UM           1600   /* ...and released at/before this depth (hysteresis)*/
#define DEFAULT_SPAN      480   /* counts rest->bottom (0.4 V @ 3.3 V ~ 496), refined
                                   automatically the first time a key bottoms out   */

/* HID usage IDs (keyboard page): D S A W  -- key order = KEY1..KEY4 */
static const uint8_t key_usage[NUM_KEYS] = { 0x07, 0x16, 0x04, 0x1A };

/* ---- ADC DMA buffers (order follows the sequencer ranks set in MX_ADCx_Init) -- */
static volatile uint16_t adc1_dma[2]; /* [0]=PB12 KEY1, [1]=PB14 KEY3            */
static volatile uint16_t adc2_dma[2]; /* [0]=PB15 KEY4, [1]=OPAMP3 out (PB13) KEY2*/

typedef struct {
  int32_t rest;      /* ADC counts with the key released                         */
  int32_t span;      /* |bottom - rest| in counts                                 */
  int32_t sign;      /* +1 if voltage rises when pressed, -1 if it falls          */
  int32_t travel_um; /* last computed travel                                       */
  uint8_t down;
} key_state_t;

static key_state_t keys[NUM_KEYS];

static void read_raw(uint16_t r[NUM_KEYS])
{
  r[0] = adc1_dma[0];   /* KEY1 PB12 */
  r[1] = adc2_dma[1];   /* KEY2 PB13 via OPAMP3 */
  r[2] = adc1_dma[1];   /* KEY3 PB14 */
  r[3] = adc2_dma[0];   /* KEY4 PB15 */
}

void keypad_init(void)
{
  /* Route OPAMP3 output to the ADC internally (frees PB1) and switch it on.*/
  hopamp3.Init.InternalOutput = ENABLE;
  if (HAL_OPAMP_Init(&hopamp3) != HAL_OK) { Error_Handler(); }
  if (HAL_OPAMP_Start(&hopamp3) != HAL_OK) { Error_Handler(); }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) { Error_Handler(); }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) { Error_Handler(); }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)adc1_dma, 2) != HAL_OK) { Error_Handler(); }
  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)(void *)adc2_dma, 2) != HAL_OK) { Error_Handler(); }

  /* Continuous scan + circular DMA would raise a transfer interrupt every few
   * microseconds. We only poll the buffers at 1 kHz, so mask those interrupts
   * (transfer-error stays enabled). */
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC | DMA_IT_HT);
  __HAL_DMA_DISABLE_IT(&hdma_adc2, DMA_IT_TC | DMA_IT_HT);

  osDelay(20); /* let the first sequences land */

  /* Learn the resting level of every key (keys must be released). */
  int32_t sum[NUM_KEYS] = {0};
  for (int n = 0; n < 128; n++)
  {
    uint16_t r[NUM_KEYS];
    read_raw(r);
    for (int i = 0; i < NUM_KEYS; i++) { sum[i] += r[i]; }
    osDelay(1);
  }
  for (int i = 0; i < NUM_KEYS; i++)
  {
    keys[i].rest = sum[i] / 128;
    keys[i].span = DEFAULT_SPAN;
    keys[i].sign = 1; /* measured: ~1.7 V released -> ~2.1 V pressed */
  }
}

int32_t keypad_travel_um(uint8_t key)
{
  return (key < NUM_KEYS) ? keys[key].travel_um : 0;
}

void keypad_step(void)
{
  static uint8_t report[8];      /* [0]=modifiers [1]=reserved [2..7]=keycodes */
  static uint8_t last[8];
  uint16_t r[NUM_KEYS];
  uint8_t newreport[8] = {0};
  int n = 0;

  read_raw(r);

  for (int i = 0; i < NUM_KEYS; i++)
  {
    key_state_t *k = &keys[i];
    int32_t depth = ((int32_t)r[i] - k->rest) * k->sign; /* counts, + = pressed */

    if (depth > k->span) { k->span = depth; }            /* learn true bottom-out */
    if (depth < 0) { depth = 0; }

    k->travel_um = depth * TRAVEL_UM / k->span;          /* output is ~linear     */

    if (!k->down && k->travel_um >= ACT_UM)      { k->down = 1; }
    else if (k->down && k->travel_um <= REL_UM)  { k->down = 0; }

    if (k->down && n < 6) { newreport[2 + n++] = key_usage[i]; }
  }

  if (memcmp(newreport, last, sizeof last) != 0)
  {
    USBD_HID_HandleTypeDef *h = (USBD_HID_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (h != NULL && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && h->state == HID_IDLE)
    {
      memcpy(report, newreport, sizeof report);          /* stable buffer for the USB core */
      USBD_HID_SendReport(&hUsbDeviceFS, report, sizeof report);
      memcpy(last, newreport, sizeof last);
    }
    /* else: endpoint busy -> 'last' unchanged, so we retry on the next call */
  }
}
