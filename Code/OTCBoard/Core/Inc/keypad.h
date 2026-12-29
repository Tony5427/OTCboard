#ifndef KEYPAD_H
#define KEYPAD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define NUM_KEYS 4

/* Starts OPAMP3 + both ADCs (DMA, circular) and learns each key's resting level.
 * Keep the keys released during the ~130 ms this takes. Call after MX_USB_Device_Init(). */
void keypad_init(void);

/* Call once per millisecond: reads the latest ADC samples, updates key state and
 * sends a USB HID keyboard report when the set of pressed keys changed. */
void keypad_step(void);

/* Current key travel in micrometres (0 = released, ~4000 = bottomed out). */
int32_t keypad_travel_um(uint8_t key);

#ifdef __cplusplus
}
#endif

#endif /* KEYPAD_H */
