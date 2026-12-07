/* Host-test stand-in for ESP-IDF's driver/spi_master.h: only what the
   sensor drivers use. test/host/fake_spi.c implements the bus. */
#ifndef DRIVER_SPI_MASTER_H
#define DRIVER_SPI_MASTER_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct fake_spi_dev *spi_device_handle_t;

typedef struct {
    size_t      length;      /* bits */
    const void *tx_buffer;
    void       *rx_buffer;
} spi_transaction_t;

esp_err_t spi_device_polling_transmit(spi_device_handle_t h, spi_transaction_t *t);

#endif
