/**
 * VL53L8CX Python Ctypes Wrapper for FT232H SPI
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>

#include "saps_base/vl53l8cx_api.h"

// Python callback function pointer definitions
typedef int (*py_spi_write_fn)(uint16_t reg_addr, const uint8_t *data, uint32_t len);
typedef int (*py_spi_read_fn)(uint16_t reg_addr, uint8_t *data, uint32_t len);

static py_spi_write_fn g_py_write = NULL;
static py_spi_read_fn  g_py_read = NULL;
static VL53L8CX_Configuration g_dev;
static VL53L8CX_ResultsData g_results;

void vl53l8cx_py_set_callbacks(py_spi_write_fn wr, py_spi_read_fn rd)
{
    g_py_write = wr;
    g_py_read = rd;
}

/* ST ULD Platform Implementations */

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size)
{
    (void)p_platform;
    if (!g_py_write) return 1;
    return (uint8_t)g_py_write(RegisterAdress, p_values, size);
}

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size)
{
    (void)p_platform;
    if (!g_py_read) return 1;
    return (uint8_t)g_py_read(RegisterAdress, p_values, size);
}

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t value)
{
    return VL53L8CX_WrMulti(p_platform, RegisterAdress, &value, 1);
}

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_value)
{
    return VL53L8CX_RdMulti(p_platform, RegisterAdress, p_value, 1);
}

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform, uint32_t ms)
{
    (void)p_platform;
    usleep(ms * 1000);
    return 0;
}

uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p_platform)
{
    (void)p_platform;
    return 0;
}

void VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    uint32_t i, tmp;
    for (i = 0; i < size; i += 4) {
        tmp = ((uint32_t)buffer[i] << 24)
            | ((uint32_t)buffer[i+1] << 16)
            | ((uint32_t)buffer[i+2] << 8)
            | ((uint32_t)buffer[i+3]);
        memcpy(&(buffer[i]), &tmp, 4);
    }
}

/* Python-exposed High-level APIs */

int vl53l8cx_py_is_alive(void)
{
    uint8_t is_alive = 0;
    uint8_t status = vl53l8cx_is_alive(&g_dev, &is_alive);
    if (status != 0 || !is_alive) {
        return 0;
    }
    return 1;
}

int vl53l8cx_py_init(void)
{
    memset(&g_dev, 0, sizeof(g_dev));
    return (int)vl53l8cx_init(&g_dev);
}

int vl53l8cx_py_set_resolution(uint8_t resolution)
{
    return (int)vl53l8cx_set_resolution(&g_dev, resolution);
}

int vl53l8cx_py_set_ranging_frequency_hz(uint8_t frequency_hz)
{
    return (int)vl53l8cx_set_ranging_frequency_hz(&g_dev, frequency_hz);
}

int vl53l8cx_py_start_ranging(void)
{
    return (int)vl53l8cx_start_ranging(&g_dev);
}

int vl53l8cx_py_stop_ranging(void)
{
    return (int)vl53l8cx_stop_ranging(&g_dev);
}

int vl53l8cx_py_check_data_ready(void)
{
    uint8_t is_ready = 0;
    uint8_t status = vl53l8cx_check_data_ready(&g_dev, &is_ready);
    if (status == 0 && is_ready) {
        return 1;
    }
    return 0;
}

int vl53l8cx_py_set_target_order(uint8_t target_order)
{
    // 1: Closest, 2: Strongest
    return (int)vl53l8cx_set_target_order(&g_dev, target_order);
}

int vl53l8cx_py_get_nb_targets_per_zone(void)
{
    return VL53L8CX_NB_TARGET_PER_ZONE;
}

int vl53l8cx_py_get_data(int16_t *distance_mm, uint8_t *target_status)
{
    uint8_t status = vl53l8cx_get_ranging_data(&g_dev, &g_results);
    if (status != 0) {
        return (int)status;
    }

    uint32_t total_targets = VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE;

    if (distance_mm) {
        memcpy(distance_mm, g_results.distance_mm, sizeof(int16_t) * total_targets);
    }
    if (target_status) {
        memcpy(target_status, g_results.target_status, sizeof(uint8_t) * total_targets);
    }
    return 0;
}

int vl53l8cx_py_get_data_full(int16_t *distance_mm, uint8_t *target_status, uint8_t *reflectance, uint8_t *nb_targets)
{
    uint8_t status = vl53l8cx_get_ranging_data(&g_dev, &g_results);
    if (status != 0) {
        return (int)status;
    }

    uint32_t total_targets = VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE;

    if (distance_mm) {
        memcpy(distance_mm, g_results.distance_mm, sizeof(int16_t) * total_targets);
    }
    if (target_status) {
        memcpy(target_status, g_results.target_status, sizeof(uint8_t) * total_targets);
    }
    if (reflectance) {
        memcpy(reflectance, g_results.reflectance, sizeof(uint8_t) * total_targets);
    }
    if (nb_targets) {
        memcpy(nb_targets, g_results.nb_target_detected, sizeof(uint8_t) * VL53L8CX_RESOLUTION_8X8);
    }
    return 0;
}
