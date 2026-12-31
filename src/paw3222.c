/*
 * Copyright 2024 Google LLC
 * Modifications Copyright 2025 sekigon-gonnoc
 * Modifications Copyright 2026 ld50themetaler
 *
 * Original source code:
 * https://github.com/zephyrproject-rtos/zephyr/blob/19c6240b6865bcb28e1d786d4dcadfb3a02067a0/drivers/input/input_paw32xx.c
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdlib.h>

#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SOC_SERIES_NRF52X)
#include <hal/nrf_gpio.h>
#include <hal/nrf_spim.h>
#endif

#include "paw3222.h"

#if IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS)
#include <cormoran/zmk/custom_settings.h>
#include <zmk/event_manager.h>
#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif
#endif

LOG_MODULE_REGISTER(paw32xx, CONFIG_ZMK_LOG_LEVEL);

#define DT_DRV_COMPAT pixart_paw3222

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define PAW32XX_PRODUCT_ID1 0x00
#define PAW32XX_PRODUCT_ID2 0x01
#define PAW32XX_MOTION 0x02
#define PAW32XX_DELTA_X 0x03
#define PAW32XX_DELTA_Y 0x04
#define PAW32XX_OPERATION_MODE 0x05
#define PAW32XX_CONFIGURATION 0x06
#define PAW32XX_WRITE_PROTECT 0x09
#define PAW32XX_SLEEP1 0x0a
#define PAW32XX_SLEEP2 0x0b
#define PAW32XX_SLEEP3 0x0c
#define PAW32XX_CPI_X 0x0d
#define PAW32XX_CPI_Y 0x0e
#define PAW32XX_DELTA_XY_HI 0x12
#define PAW32XX_MOUSE_OPTION 0x19

#define PRODUCT_ID_PAW32XX 0x30
#define SPI_WRITE BIT(7)

#define MOTION_STATUS_MOTION BIT(7)
#define OPERATION_MODE_SLP_ENH BIT(4)
#define OPERATION_MODE_SLP2_ENH BIT(3)
#define OPERATION_MODE_SLP_MASK (OPERATION_MODE_SLP_ENH | OPERATION_MODE_SLP2_ENH)
#define CONFIGURATION_PD_ENH BIT(3)
#define CONFIGURATION_RESET BIT(7)
#define WRITE_PROTECT_ENABLE 0x00
#define WRITE_PROTECT_DISABLE 0x5a
#define MOUSE_OPTION_MOVX_INV_BIT 3
#define MOUSE_OPTION_MOVY_INV_BIT 4

#define PAW32XX_DATA_SIZE_BITS 8

#define RESET_DELAY_MS 2

#define RES_STEP 38
#define RES_STEP_MIN 16
#define RES_STEP_MAX 127
#define RES_MIN (RES_STEP_MIN * RES_STEP)
#define RES_MAX (RES_STEP_MAX * RES_STEP)

#define PAW32XX_CPI_MIN 600
#define PAW32XX_CPI_MAX RES_MAX
#define PAW32XX_CPI_DEFAULT 800

#define PAW32XX_POLL_MS_MIN 4
#define PAW32XX_POLL_MS_MAX 30
#define PAW32XX_POLL_MS_DEFAULT 15

#define PAW32XX_SLEEP_MODE_NORMAL 0
#define PAW32XX_SLEEP_MODE_FAST_WAKE 1
#define PAW32XX_SLEEP_MODE_FORCE_AWAKE 2
#define PAW32XX_SLEEP_MODE_MIN 0
#define PAW32XX_SLEEP_MODE_MAX 2

#define TB_SENSOR_DEFAULT_CPI                                                                      \
    CLAMP(DT_INST_PROP_OR(0, res_cpi, PAW32XX_CPI_DEFAULT), PAW32XX_CPI_MIN, PAW32XX_CPI_MAX)
#define TB_SENSOR_DEFAULT_POLL_MS                                                                  \
    CLAMP(DT_INST_PROP_OR(0, poll_interval_ms, 8), PAW32XX_POLL_MS_MIN, PAW32XX_POLL_MS_MAX)
#define TB_SENSOR_DEFAULT_SLEEP_MODE                                                               \
    (DT_INST_PROP(0, force_awake) ? PAW32XX_SLEEP_MODE_FORCE_AWAKE                                 \
                                  : CLAMP(DT_INST_PROP_OR(0, sleep_mode, 0),                       \
                                          PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX))

struct paw32xx_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec irq_gpio;
    struct gpio_dt_spec power_gpio;
    int16_t res_cpi;
    uint16_t poll_interval_ms;
    uint8_t sleep_mode;
};

struct paw32xx_data {
    const struct device *dev;
    struct k_work motion_work;
    struct k_work sleep_mode_work;
    struct k_work cpi_work;
    struct gpio_callback motion_cb;
    struct k_timer motion_timer;
#if defined(CONFIG_SOC_SERIES_NRF52X)
    NRF_SPIM_Type *spim;
    uint32_t spim_mosi_psel;
    uint32_t spim_miso_psel;
    uint32_t spim_sclk_psel;
    bool spim_mosi_psel_saved;
    bool spim_miso_psel_saved;
#endif
};

static atomic_t paw32xx_active_cpi = ATOMIC_INIT(PAW32XX_CPI_DEFAULT);
static atomic_t paw32xx_active_poll_ms = ATOMIC_INIT(PAW32XX_POLL_MS_DEFAULT);
static atomic_t paw32xx_active_sleep_mode = ATOMIC_INIT(PAW32XX_SLEEP_MODE_NORMAL);
static atomic_t paw32xx_settings_loaded = ATOMIC_INIT(0);
static const struct device *paw32xx_active_dev;

static uint8_t paw32xx_cpi_to_steps(uint16_t req_cpi) {
    uint32_t steps = ((uint32_t)req_cpi + (RES_STEP / 2U)) / RES_STEP;
    return (uint8_t)CLAMP(steps, (uint32_t)RES_STEP_MIN, (uint32_t)RES_STEP_MAX);
}

uint16_t paw32xx_get_active_cpi(void) {
    uint16_t req_cpi = (uint16_t)CLAMP((int32_t)atomic_get(&paw32xx_active_cpi), PAW32XX_CPI_MIN,
                                       PAW32XX_CPI_MAX);
    return (uint16_t)(paw32xx_cpi_to_steps(req_cpi) * RES_STEP);
}

uint16_t paw32xx_get_active_poll_interval_ms(void) {
    return (uint16_t)CLAMP((int32_t)atomic_get(&paw32xx_active_poll_ms), PAW32XX_POLL_MS_MIN,
                           PAW32XX_POLL_MS_MAX);
}

int paw32xx_set_poll_interval_ms(const struct device *dev, uint16_t poll_ms) {
    ARG_UNUSED(dev);

    uint16_t clamped = CLAMP(poll_ms, PAW32XX_POLL_MS_MIN, PAW32XX_POLL_MS_MAX);
    atomic_set(&paw32xx_active_poll_ms, clamped);
    LOG_INF("PAW3222 poll interval set to %u ms", clamped);

    return 0;
}

#define PAW32XX_NRF_PSEL_CONNECT_BIT BIT(31)
#define PAW32XX_NRF_PSEL_PIN_MASK GENMASK(4, 0)
#define PAW32XX_NRF_PSEL_PORT_BIT BIT(5)

static NRF_SPIM_Type *paw32xx_nrf52_spim_from_bus(const struct device *dev) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    const struct paw32xx_config *cfg = dev->config;

#if DT_NODE_HAS_STATUS(DT_NODELABEL(spi0), okay) && defined(NRF_SPIM0)
    if (cfg->spi.bus == DEVICE_DT_GET(DT_NODELABEL(spi0))) {
        return NRF_SPIM0;
    }
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(spi1), okay) && defined(NRF_SPIM1)
    if (cfg->spi.bus == DEVICE_DT_GET(DT_NODELABEL(spi1))) {
        return NRF_SPIM1;
    }
#endif
    return NULL;
#else
    ARG_UNUSED(dev);
    return NULL;
#endif
}

static void paw32xx_nrf52_spim_deactivate(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim != NULL) {
        nrf_spim_disable(data->spim);
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_nrf52_spim_activate(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim != NULL) {
        nrf_spim_enable(data->spim);
    }
#else
    ARG_UNUSED(data);
#endif
}

static uint32_t paw32xx_nrf52_psel_to_pin(uint32_t psel) {
    uint32_t pin = psel & PAW32XX_NRF_PSEL_PIN_MASK;

    if ((psel & PAW32XX_NRF_PSEL_PORT_BIT) != 0U) {
        pin += 32U;
    }

    return pin;
}

static void paw32xx_sdio_init(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    data->spim_mosi_psel = data->spim->PSEL.MOSI;
    data->spim_miso_psel = data->spim->PSEL.MISO;
    data->spim_sclk_psel = data->spim->PSEL.SCK;

    data->spim_mosi_psel_saved = ((data->spim_mosi_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    data->spim_miso_psel_saved = ((data->spim_miso_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
    }
    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel));
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLUP);
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_sdio_disconnect(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    if (!data->spim_mosi_psel_saved) {
        data->spim_mosi_psel = data->spim->PSEL.MOSI;
        data->spim_mosi_psel_saved = ((data->spim_mosi_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    }
    if (!data->spim_miso_psel_saved) {
        data->spim_miso_psel = data->spim->PSEL.MISO;
        data->spim_miso_psel_saved = ((data->spim_miso_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    }

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
        data->spim->PSEL.MOSI = data->spim_mosi_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLUP);
        data->spim->PSEL.MISO = data->spim_miso_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_sdio_connect(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_output(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
        data->spim->PSEL.MOSI = data->spim_mosi_psel & ~PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_NOPULL);
        data->spim->PSEL.MISO = data->spim_miso_psel & ~PAW32XX_NRF_PSEL_CONNECT_BIT;
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_spi_transaction_begin(const struct device *dev) {
    struct paw32xx_data *data = dev->data;

    paw32xx_sdio_connect(data);
    paw32xx_nrf52_spim_activate(data);
}

static void paw32xx_spi_transaction_end(const struct device *dev) {
    struct paw32xx_data *data = dev->data;

    paw32xx_sdio_disconnect(data);
    paw32xx_nrf52_spim_deactivate(data);
}

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
static int paw32xx_force_cs(const struct device *dev, bool force_low) {
    const struct paw32xx_config *cfg = dev->config;
    const struct gpio_dt_spec *cs = NULL;
    int ret;

    if (cfg->spi.config.cs.gpio.port != NULL) {
        cs = &cfg->spi.config.cs.gpio;
    }

    if (cs == NULL || cs->port == NULL || !device_is_ready(cs->port)) {
        LOG_ERR("CS GPIO not defined or not ready");
        return ENODEV;
    }

    ret = gpio_pin_set_dt(cs, force_low ? 1 : 0);
    if (ret < 0) {
        LOG_ERR("Failed to drive CS pin: %d", ret);
        return ret;
    }

    return 0;
}
#endif

// Define a custom sign_extend function to avoid conflict with Zephyr's implementation
static inline int32_t _sign_extend(uint32_t value, uint8_t index) {
    __ASSERT_NO_MSG(index <= 31);

    uint8_t shift = 31 - index;

    return (int32_t)(value << shift) >> shift;
}

static int paw32xx_read_reg(const struct device *dev, uint8_t addr, uint8_t *value) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;

    const struct spi_buf tx_buf = {
        .buf = &addr,
        .len = sizeof(addr),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    struct spi_buf rx_buf[] = {
        {
            .buf = NULL,
            .len = sizeof(addr),
        },
        {
            .buf = value,
            .len = 1,
        },
    };
    const struct spi_buf_set rx = {
        .buffers = rx_buf,
        .count = ARRAY_SIZE(rx_buf),
    };

    paw32xx_spi_transaction_begin(dev);
    ret = spi_transceive_dt(&cfg->spi, &tx, &rx);
    paw32xx_spi_transaction_end(dev);

    return ret;
}

static int paw32xx_write_reg(const struct device *dev, uint8_t addr, uint8_t value) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;

    uint8_t write_buf[] = {addr | SPI_WRITE, value};
    const struct spi_buf tx_buf = {
        .buf = write_buf,
        .len = sizeof(write_buf),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    paw32xx_spi_transaction_begin(dev);
    ret = spi_write_dt(&cfg->spi, &tx);
    paw32xx_spi_transaction_end(dev);

    return ret;
}

static int paw32xx_update_reg(const struct device *dev, uint8_t addr, uint8_t mask, uint8_t value) {
    uint8_t val;
    int ret;

    ret = paw32xx_read_reg(dev, addr, &val);
    if (ret < 0) {
        return ret;
    }

    val = (val & ~mask) | (value & mask);

    ret = paw32xx_write_reg(dev, addr, val);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

static int paw32xx_read_xy(const struct device *dev, int16_t *x, int16_t *y) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;

    uint8_t tx_data[] = {
        PAW32XX_DELTA_X,
        0xff,
        PAW32XX_DELTA_Y,
        0xff,
    };
    uint8_t rx_data[sizeof(tx_data)];

    const struct spi_buf tx_buf = {
        .buf = tx_data,
        .len = sizeof(tx_data),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    struct spi_buf rx_buf = {
        .buf = rx_data,
        .len = sizeof(rx_data),
    };
    const struct spi_buf_set rx = {
        .buffers = &rx_buf,
        .count = 1,
    };

    paw32xx_spi_transaction_begin(dev);
    ret = spi_transceive_dt(&cfg->spi, &tx, &rx);
    paw32xx_spi_transaction_end(dev);
    if (ret < 0) {
        return ret;
    }

    *x = rx_data[1];
    *y = rx_data[3];

    *x = _sign_extend(*x, PAW32XX_DATA_SIZE_BITS - 1);
    *y = _sign_extend(*y, PAW32XX_DATA_SIZE_BITS - 1);

    return 0;
}

static int paw32xx_interrupt_configure(const struct device *dev, gpio_flags_t flags) {
    const struct paw32xx_config *cfg = dev->config;

    if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    return gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, flags);
}

static int paw32xx_interrupt_enable(const struct device *dev) {
    return paw32xx_interrupt_configure(dev, GPIO_INT_LEVEL_LOW);
}

static int paw32xx_interrupt_disable(const struct device *dev) {
    return paw32xx_interrupt_configure(dev, GPIO_INT_DISABLE);
}

static int paw32xx_apply_sleep_mode_reg(const struct device *dev, uint8_t mode) {
    uint8_t val;
    int ret;

    switch (CLAMP(mode, PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX)) {
    case PAW32XX_SLEEP_MODE_FORCE_AWAKE:
        val = 0;
        break;
    case PAW32XX_SLEEP_MODE_FAST_WAKE:
        val = OPERATION_MODE_SLP_ENH;
        break;
    case PAW32XX_SLEEP_MODE_NORMAL:
    default:
        val = OPERATION_MODE_SLP_MASK;
        break;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_update_reg(dev, PAW32XX_OPERATION_MODE, OPERATION_MODE_SLP_MASK, val);
    int lock_ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE);
    if (ret < 0) {
        return ret;
    }

    return lock_ret;
}

static int paw32xx_apply_resolution_reg(const struct device *dev, uint16_t req_cpi) {
    uint8_t val = paw32xx_cpi_to_steps(req_cpi);
    int ret;

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_CPI_X, val);
    if (ret >= 0) {
        ret = paw32xx_write_reg(dev, PAW32XX_CPI_Y, val);
    }

    int lock_ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE);
    if (ret < 0) {
        return ret;
    }

    return lock_ret;
}

static void paw32xx_cpi_work_handler(struct k_work *work) {
    struct paw32xx_data *data = CONTAINER_OF(work, struct paw32xx_data, cpi_work);
    const struct device *dev = data->dev;
    uint16_t req_cpi = (uint16_t)CLAMP((int32_t)atomic_get(&paw32xx_active_cpi), PAW32XX_CPI_MIN,
                                       PAW32XX_CPI_MAX);
    uint16_t actual_cpi = (uint16_t)(paw32xx_cpi_to_steps(req_cpi) * RES_STEP);

    int ret = paw32xx_apply_resolution_reg(dev, req_cpi);
    if (ret < 0) {
        LOG_ERR("Failed to apply PAW3222 CPI %u (actual %u): %d", req_cpi, actual_cpi, ret);
    } else {
        LOG_INF("PAW3222 CPI applied: %u (actual %u)", req_cpi, actual_cpi);
    }
}

static void paw32xx_sleep_mode_work_handler(struct k_work *work) {
    struct paw32xx_data *data = CONTAINER_OF(work, struct paw32xx_data, sleep_mode_work);
    const struct device *dev = data->dev;
    uint8_t mode = (uint8_t)CLAMP((int32_t)atomic_get(&paw32xx_active_sleep_mode),
                                  PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX);

    int ret = paw32xx_apply_sleep_mode_reg(dev, mode);
    if (ret < 0) {
        LOG_ERR("Failed to apply PAW3222 sleep mode %u: %d", mode, ret);
    } else {
        LOG_INF("PAW3222 sleep mode applied: %u", mode);
    }
}

#if IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS)
static const struct zmk_custom_setting_value tb_sensor_poll_ms_option_values[] = {
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 15},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 10},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 8},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 5},
};

static const char *const tb_sensor_poll_ms_option_labels[] = {
    "15ms (67Hz)",
    "10ms (100Hz)",
    "8ms (125Hz)",
    "5ms (200Hz)",
};

#define TB_SENSOR_POLL_MS_OPTIONS_CONSTRAINT                                                       \
    {                                                                                              \
        .type = ZMK_CUSTOM_SETTING_CONSTRAINT_OPTIONS,                                             \
        .options = {                                                                               \
            .values = tb_sensor_poll_ms_option_values,                                             \
            .labels = tb_sensor_poll_ms_option_labels,                                             \
            .count = ARRAY_SIZE(tb_sensor_poll_ms_option_values),                                  \
        },                                                                                         \
    }

static const struct zmk_custom_setting_value tb_sensor_sleep_mode_option_values[] = {
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 0},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 2},
};

static const char *const tb_sensor_sleep_mode_option_labels[] = {
    "Normal (Sleep1+2)",
    "Fast Wake (Sleep1 only)",
    "Force Awake (0ms Wake)",
};

#define TB_SENSOR_SLEEP_MODE_OPTIONS_CONSTRAINT                                                    \
    {                                                                                              \
        .type = ZMK_CUSTOM_SETTING_CONSTRAINT_OPTIONS,                                             \
        .options = {                                                                               \
            .values = tb_sensor_sleep_mode_option_values,                                          \
            .labels = tb_sensor_sleep_mode_option_labels,                                          \
            .count = ARRAY_SIZE(tb_sensor_sleep_mode_option_values),                               \
        },                                                                                         \
    }

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta tb_sensor_custom_settings_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool tb_sensor_handle_request(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);

    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(tb_sensor, &tb_sensor_custom_settings_meta, tb_sensor_handle_request);
#endif /* IS_ENABLED(CONFIG_ZMK_STUDIO_RPC) */

static const struct zmk_custom_setting_value tb_sensor_cpi_option_values[] = {
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 600},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 800},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1000},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1200},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1600},
};

static const char *const tb_sensor_cpi_option_labels[] = {
    "600 DPI (608)",
    "800 DPI (798)",
    "1000 DPI (988)",
    "1200 DPI (1216)",
    "1600 DPI (1596)",
};

#define TB_SENSOR_CPI_OPTIONS_CONSTRAINT                                                           \
    {                                                                                              \
        .type = ZMK_CUSTOM_SETTING_CONSTRAINT_OPTIONS,                                             \
        .options = {                                                                               \
            .values = tb_sensor_cpi_option_values,                                                 \
            .labels = tb_sensor_cpi_option_labels,                                                 \
            .count = ARRAY_SIZE(tb_sensor_cpi_option_values),                                      \
        },                                                                                         \
    }

ZMK_CUSTOM_SETTING_DEFINE(tb_sensor_cpi_setting, "tb_sensor", "cpi",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(TB_SENSOR_DEFAULT_CPI),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          TB_SENSOR_CPI_OPTIONS_CONSTRAINT);

ZMK_CUSTOM_SETTING_DEFINE(tb_sensor_poll_ms_setting, "tb_sensor", "poll_ms",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(TB_SENSOR_DEFAULT_POLL_MS),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          TB_SENSOR_POLL_MS_OPTIONS_CONSTRAINT);

ZMK_CUSTOM_SETTING_DEFINE(tb_sensor_sleep_mode_setting, "tb_sensor", "sleep_mode",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(TB_SENSOR_DEFAULT_SLEEP_MODE),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          TB_SENSOR_SLEEP_MODE_OPTIONS_CONSTRAINT);

static void tb_sensor_sync_cpi(void) {
    int32_t val = TB_SENSOR_DEFAULT_CPI;
    int ret = zmk_custom_setting_get_int32(&tb_sensor_cpi_setting, &val);
    if (ret == 0) {
        val = CLAMP(val, PAW32XX_CPI_MIN, PAW32XX_CPI_MAX);
        atomic_set(&paw32xx_active_cpi, val);
        atomic_set(&paw32xx_settings_loaded, 1);
        LOG_INF("PAW3222 cpi updated to %d (actual %u)", val, paw32xx_get_active_cpi());
        if (paw32xx_active_dev != NULL) {
            struct paw32xx_data *data = paw32xx_active_dev->data;
            k_work_submit(&data->cpi_work);
        }
    }
}

static void tb_sensor_sync_poll_ms(void) {
    int32_t val = TB_SENSOR_DEFAULT_POLL_MS;
    int ret = zmk_custom_setting_get_int32(&tb_sensor_poll_ms_setting, &val);
    if (ret == 0) {
        val = CLAMP(val, PAW32XX_POLL_MS_MIN, PAW32XX_POLL_MS_MAX);
        atomic_set(&paw32xx_active_poll_ms, val);
        atomic_set(&paw32xx_settings_loaded, 1);
        LOG_INF("PAW3222 poll_ms updated to %d", val);
    }
}

static void tb_sensor_sync_sleep_mode(void) {
    int32_t val = TB_SENSOR_DEFAULT_SLEEP_MODE;
    int ret = zmk_custom_setting_get_int32(&tb_sensor_sleep_mode_setting, &val);
    if (ret == 0) {
        val = CLAMP(val, PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX);
        atomic_set(&paw32xx_active_sleep_mode, val);
        atomic_set(&paw32xx_settings_loaded, 1);
        LOG_INF("PAW3222 sleep_mode updated to %d", val);
        if (paw32xx_active_dev != NULL) {
            struct paw32xx_data *data = paw32xx_active_dev->data;
            k_work_submit(&data->sleep_mode_work);
        }
    }
}

static int tb_sensor_settings_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) != NULL) {
        tb_sensor_sync_cpi();
        tb_sensor_sync_poll_ms();
        tb_sensor_sync_sleep_mode();
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev != NULL) {
        if (ev->setting == &tb_sensor_cpi_setting) {
            tb_sensor_sync_cpi();
        } else if (ev->setting == &tb_sensor_poll_ms_setting) {
            tb_sensor_sync_poll_ms();
        } else if (ev->setting == &tb_sensor_sleep_mode_setting) {
            tb_sensor_sync_sleep_mode();
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(tb_sensor_settings, tb_sensor_settings_listener);
ZMK_SUBSCRIPTION(tb_sensor_settings, zmk_custom_settings_initialized);
ZMK_SUBSCRIPTION(tb_sensor_settings, zmk_custom_setting_changed);
#endif /* IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS) */

static void paw32xx_motion_timer_handler(struct k_timer *timer) {
    struct paw32xx_data *data = CONTAINER_OF(timer, struct paw32xx_data, motion_timer);
    k_work_submit(&data->motion_work);
}

static void paw32xx_motion_work_handler(struct k_work *work) {
    struct paw32xx_data *data = CONTAINER_OF(work, struct paw32xx_data, motion_work);
    const struct device *dev = data->dev;
    const struct paw32xx_config *cfg = dev->config;
    uint8_t val;
    int16_t x, y;
    int ret;

    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &val);
    if (ret < 0) {
        paw32xx_interrupt_enable(dev);
        return;
    }

    if ((val & MOTION_STATUS_MOTION) == 0x00) {
        // No motion detected, re-enable interrupts and wait for next interrupt
        paw32xx_interrupt_enable(dev);

        if (gpio_pin_get_dt(&cfg->irq_gpio) == 0) {
            return;
        }

        // Motion pin is still asserted; disable interrupt while reading and polling
        paw32xx_interrupt_disable(dev);
    }

    ret = paw32xx_read_xy(dev, &x, &y);
    if (ret < 0) {
        paw32xx_interrupt_enable(dev);
        return;
    }

    LOG_DBG("x=%4d y=%4d", x, y);

    if (x != 0 || y != 0) {
        input_report_rel(data->dev, INPUT_REL_X, x, false, K_FOREVER);
        input_report_rel(data->dev, INPUT_REL_Y, y, true, K_FOREVER);
    }

    // Schedule next check after active poll interval without using interrupts
    uint16_t poll_ms = paw32xx_get_active_poll_interval_ms();
    k_timer_start(&data->motion_timer, K_MSEC(poll_ms), K_NO_WAIT);
}

static void paw32xx_motion_handler(const struct device *gpio_dev, struct gpio_callback *cb,
                                   uint32_t pins) {
    struct paw32xx_data *data = CONTAINER_OF(cb, struct paw32xx_data, motion_cb);
    const struct device *dev = data->dev;

    ARG_UNUSED(gpio_dev);
    ARG_UNUSED(pins);

    // Disable interrupts while timer is active
    paw32xx_interrupt_disable(dev);

    // Cancel any pending timer
    k_timer_stop(&data->motion_timer);

    // Process motion
    k_work_submit(&data->motion_work);
}

int paw32xx_set_resolution(const struct device *dev, uint16_t res_cpi) {
    if (!IN_RANGE(res_cpi, PAW32XX_CPI_MIN, PAW32XX_CPI_MAX)) {
        LOG_ERR("res_cpi out of range: %d", res_cpi);
        return -EINVAL;
    }

    atomic_set(&paw32xx_active_cpi, res_cpi);
    return paw32xx_apply_resolution_reg(dev, res_cpi);
}

int paw32xx_set_sleep_mode(const struct device *dev, uint8_t mode) {
    uint8_t clamped = CLAMP(mode, PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX);
    atomic_set(&paw32xx_active_sleep_mode, clamped);
    return paw32xx_apply_sleep_mode_reg(dev, clamped);
}

int paw32xx_force_awake(const struct device *dev, bool enable) {
    return paw32xx_set_sleep_mode(dev,
                                  enable ? PAW32XX_SLEEP_MODE_FORCE_AWAKE
                                         : PAW32XX_SLEEP_MODE_NORMAL);
}

static int paw32xx_configure(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    uint8_t val;
    int ret;
    int retry_count = 10;

    // Check if the device is ready
    while (retry_count--) {
        ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID1, &val);
        if (ret < 0) {
            if (retry_count == 0) {
                return ret;
            }
            k_sleep(K_MSEC(100)); // Wait before retrying
            continue;
        }

        if (val != PRODUCT_ID_PAW32XX) {
            LOG_ERR("Invalid product id: %02x", val);

            if (retry_count == 0) {
                return -ENODEV; // Device not ready after retries
            }
#if DT_INST_NODE_HAS_PROP(0, power_gpios)
            // reboot
            ret = paw32xx_force_cs(dev, true);
            if (ret < 0) {
                return ret;
            }

            gpio_pin_set_dt(&cfg->power_gpio, 0);
            k_sleep(K_MSEC(50)); // Wait before retrying
            gpio_pin_set_dt(&cfg->power_gpio, 1);

            ret = paw32xx_force_cs(dev, false);
            if (ret < 0) {
                return ret;
            }
#endif
            k_sleep(K_MSEC(100)); // Wait before retrying
            continue;
        } else {
            break; // Device is ready
        }
    }

    ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_RESET, CONFIGURATION_RESET);
    if (ret < 0) {
        return ret;
    }

    k_sleep(K_MSEC(RESET_DELAY_MS));

    uint16_t req_cpi = (uint16_t)CLAMP((int32_t)atomic_get(&paw32xx_active_cpi), PAW32XX_CPI_MIN,
                                       PAW32XX_CPI_MAX);
    paw32xx_apply_resolution_reg(dev, req_cpi);

    uint8_t sleep_mode = (uint8_t)CLAMP((int32_t)atomic_get(&paw32xx_active_sleep_mode),
                                        PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX);
    paw32xx_apply_sleep_mode_reg(dev, sleep_mode);

    // Dummy reads to clear any residual data
    paw32xx_read_reg(dev, PAW32XX_MOTION, &val);
    paw32xx_read_reg(dev, PAW32XX_DELTA_X, &val);
    paw32xx_read_reg(dev, PAW32XX_DELTA_Y, &val);
    paw32xx_read_reg(dev, PAW32XX_DELTA_XY_HI, &val);

    return 0;
}

static int paw32xx_init(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    struct paw32xx_data *data = dev->data;
    int ret;

    if (!spi_is_ready_dt(&cfg->spi)) {
        LOG_ERR("%s is not ready", cfg->spi.bus->name);
        return -ENODEV;
    }

#if defined(CONFIG_SOC_SERIES_NRF52X)
    data->spim = paw32xx_nrf52_spim_from_bus(dev);
#endif

    paw32xx_sdio_init(data);
    paw32xx_sdio_disconnect(data);

    data->dev = dev;

    if (atomic_get(&paw32xx_settings_loaded) == 0) {
        uint16_t init_cpi = (cfg->res_cpi > 0) ? (uint16_t)cfg->res_cpi : PAW32XX_CPI_DEFAULT;
        atomic_set(&paw32xx_active_cpi, CLAMP(init_cpi, PAW32XX_CPI_MIN, PAW32XX_CPI_MAX));
        atomic_set(&paw32xx_active_poll_ms,
                   CLAMP(cfg->poll_interval_ms, PAW32XX_POLL_MS_MIN, PAW32XX_POLL_MS_MAX));
        atomic_set(&paw32xx_active_sleep_mode,
                   CLAMP(cfg->sleep_mode, PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX));
    }

    k_work_init(&data->motion_work, paw32xx_motion_work_handler);
    k_work_init(&data->sleep_mode_work, paw32xx_sleep_mode_work_handler);
    k_work_init(&data->cpi_work, paw32xx_cpi_work_handler);
    k_timer_init(&data->motion_timer, paw32xx_motion_timer_handler, NULL);

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
    // Initialize power GPIO if defined
    if (gpio_is_ready_dt(&cfg->power_gpio)) {
        ret = paw32xx_force_cs(dev, true);
        if (ret != 0) {
            return ret;
        }

        // Configure as output but start with power OFF
        ret = gpio_pin_configure_dt(&cfg->power_gpio, GPIO_OUTPUT_INACTIVE);
        if (ret != 0) {
            LOG_ERR("Power pin configuration failed: %d", ret);
            return ret;
        }

        // Wait 0.01 seconds before turning on power
        k_sleep(K_MSEC(10));

        // Now turn on power
        ret = gpio_pin_set_dt(&cfg->power_gpio, 1);
        if (ret != 0) {
            LOG_ERR("Power pin set failed: %d", ret);
            return ret;
        }

        // Wait for power stabilization
        k_sleep(K_MSEC(500));

        ret = paw32xx_force_cs(dev, false);
        if (ret != 0) {
            return ret;
        }

        // Wait for power stabilization
        k_sleep(K_MSEC(50));
    }
#endif

    if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
        LOG_ERR("%s is not ready", cfg->irq_gpio.port->name);
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    if (ret != 0) {
        LOG_ERR("Motion pin configuration failed: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->motion_cb, paw32xx_motion_handler, BIT(cfg->irq_gpio.pin));

    ret = gpio_add_callback_dt(&cfg->irq_gpio, &data->motion_cb);
    if (ret < 0) {
        LOG_ERR("Could not set motion callback: %d", ret);
        return ret;
    }

    ret = paw32xx_configure(dev);
    if (ret != 0) {
        LOG_ERR("Device configuration failed: %d", ret);
        return ret;
    }

    paw32xx_active_dev = dev;

    ret = paw32xx_interrupt_enable(dev);
    if (ret != 0) {
        LOG_ERR("Motion interrupt configuration failed: %d", ret);
        return ret;
    }

    ret = pm_device_runtime_enable(dev);
    if (ret < 0) {
        LOG_ERR("Failed to enable runtime power management: %d", ret);
        return ret;
    }

    return 0;
}

#ifdef CONFIG_PM_DEVICE
static int paw32xx_pm_action(const struct device *dev, enum pm_device_action action) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;
    uint8_t val;

    switch (action) {
    case PM_DEVICE_ACTION_SUSPEND:
        // Disable IRQ interrupt
        ret = paw32xx_interrupt_disable(dev);
        if (ret < 0) {
            LOG_ERR("Failed to disable IRQ interrupt: %d", ret);
            return ret;
        }

        // Disconnect IRQ GPIO
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_DISCONNECTED);
        if (ret < 0) {
            LOG_ERR("Failed to disconnect IRQ GPIO: %d", ret);
            return ret;
        }

        val = CONFIGURATION_PD_ENH;
        ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_PD_ENH, val);
        if (ret < 0) {
            return ret;
        }

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
        // Power off the device
        gpio_pin_configure_dt(&cfg->spi.config.cs.gpio, GPIO_INPUT | GPIO_PULL_DOWN);
#if defined(CONFIG_SOC_SERIES_NRF52X)
        struct paw32xx_data *data = dev->data;
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLDOWN);
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel), NRF_GPIO_PIN_PULLDOWN);
#endif
        gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT | GPIO_PULL_DOWN);
        gpio_pin_configure_dt(&cfg->power_gpio, GPIO_INPUT | GPIO_PULL_DOWN);
#endif

        break;

    case PM_DEVICE_ACTION_RESUME:

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
        gpio_pin_configure_dt(&cfg->power_gpio, GPIO_OUTPUT_INACTIVE);
        k_sleep(K_MSEC(10));
        gpio_pin_set_dt(&cfg->power_gpio, 1);
        k_sleep(K_MSEC(500));

        paw32xx_configure(dev);
#endif

        val = 0;
        ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_PD_ENH, val);
        if (ret < 0) {
            return ret;
        }

        // Reconfigure IRQ GPIO as input
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
        if (ret < 0) {
            LOG_ERR("Failed to configure IRQ GPIO: %d", ret);
            return ret;
        }

        // Re-enable IRQ interrupt
        ret = paw32xx_interrupt_enable(dev);
        if (ret < 0) {
            LOG_ERR("Failed to enable IRQ interrupt: %d", ret);
            return ret;
        }
        break;

    default:
        return -ENOTSUP;
    }

    return 0;
}
#endif

#define PAW32XX_SPI_MODE                                                                           \
    (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_TRANSFER_MSB)

#define PAW32XX_INIT(n)                                                                            \
    BUILD_ASSERT(IN_RANGE(DT_INST_PROP_OR(n, res_cpi, PAW32XX_CPI_MIN), PAW32XX_CPI_MIN,           \
                          PAW32XX_CPI_MAX),                                                        \
                 "invalid res-cpi");                                                               \
                                                                                                   \
    static const struct paw32xx_config paw32xx_cfg_##n = {                                         \
        .spi = SPI_DT_SPEC_INST_GET(n, PAW32XX_SPI_MODE, 0),                                       \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .power_gpio = GPIO_DT_SPEC_INST_GET_OR(n, power_gpios, {0}),                               \
        .res_cpi = DT_INST_PROP_OR(n, res_cpi, -1),                                                \
        .poll_interval_ms = CLAMP(DT_INST_PROP_OR(n, poll_interval_ms, PAW32XX_POLL_MS_DEFAULT),   \
                                  PAW32XX_POLL_MS_MIN, PAW32XX_POLL_MS_MAX),                       \
        .sleep_mode = DT_INST_PROP(n, force_awake)                                                 \
                          ? PAW32XX_SLEEP_MODE_FORCE_AWAKE                                         \
                          : CLAMP(DT_INST_PROP_OR(n, sleep_mode, PAW32XX_SLEEP_MODE_NORMAL),       \
                                  PAW32XX_SLEEP_MODE_MIN, PAW32XX_SLEEP_MODE_MAX),                 \
    };                                                                                             \
                                                                                                   \
    static struct paw32xx_data paw32xx_data_##n;                                                   \
                                                                                                   \
    PM_DEVICE_DT_INST_DEFINE(n, paw32xx_pm_action);                                                \
                                                                                                   \
    DEVICE_DT_INST_DEFINE(n, paw32xx_init, PM_DEVICE_DT_INST_GET(n), &paw32xx_data_##n,            \
                          &paw32xx_cfg_##n, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(PAW32XX_INIT)

#endif // DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
