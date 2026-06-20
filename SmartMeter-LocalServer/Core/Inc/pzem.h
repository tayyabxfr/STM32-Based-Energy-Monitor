/*
 * pzem.h
 *
 *  Created on: Jun 20, 2026
 *      Author: Black Mambi
 */

#ifndef PZEM_H
#define PZEM_H

#include "stm32f1xx_hal.h"   /* adjust if your series header differs, e.g. stm32f4xx_hal.h */
#include <stdint.h>
#include <stdbool.h>

#define PZEM_DEFAULT_ADDR   0xF8

typedef struct
{
    float voltage;     /* Volts */
    float current;     /* Amps */
    float power;       /* Watts */
    float energy;      /* kWh */
    float frequency;   /* Hz */
    float pf;          /* power factor */
    uint16_t alarms;   /* raw alarm register */
} pzem_data_t;

/* Call once at startup, pass the UART handle wired to PA9/PA10 (USART1) */
void pzem_init(UART_HandleTypeDef *huart, uint8_t addr);

/* Refresh cached values from the sensor (rate-limited internally to 200ms).
 * Returns true if the read+CRC check succeeded (or values were already fresh). */
bool pzem_update(void);

/* Accessors - call pzem_update() first, these just return the last cached value */
float pzem_get_voltage(void);
float pzem_get_current(void);
float pzem_get_power(void);
float pzem_get_energy(void);
float pzem_get_frequency(void);
float pzem_get_pf(void);
bool  pzem_get_alarm(void);

/* Optional device management */
bool pzem_reset_energy(void);
bool pzem_set_address(uint8_t addr);

#endif /* PZEM_H */
