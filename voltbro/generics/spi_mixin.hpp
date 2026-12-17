#pragma once

#if defined(STM32G4) || defined(STM32_G)
#include "stm32g4xx_hal.h"
#ifdef HAL_SPI_MODULE_ENABLED
#include "stm32g4xx_ll_spi.h"

#include <cstddef>
#include <cstdint>
#include <atomic>

#include "voltbro/utils.hpp"

static_assert(std::atomic<bool>::is_always_lock_free);

class SPIMixin {
protected:
    SPI_HandleTypeDef* const spi;
    void (*const fault_callback)();
    std::atomic<bool> spi_fault_latched{false};

    explicit SPIMixin(SPI_HandleTypeDef* spi, void (*fault_callback)() = nullptr)
        : spi(spi), fault_callback(fault_callback) {}

    bool spi_healthy() const { return !spi_fault_latched.load(std::memory_order_acquire); }

    template<typename Predicate>
    bool spi_wait(Predicate pending) {
        // shortcut: the 2-tick bound is calculated, verify SPI latency on hardware before deployment.
        const uint32_t start = TIM2->CNT;
        uint32_t iterations = 0;
        while (pending()) {
            const uint32_t now = TIM2->CNT;
            if (static_cast<uint32_t>(now - start) >= 2U || ++iterations >= 50000U) {
                spi_fault_latched.store(true, std::memory_order_release);
                if (fault_callback) fault_callback();
                return false;
            }
        }
        return true;
    }

    bool spi_is_enabled() const {
        return spi != nullptr && spi->Instance != nullptr && LL_SPI_IsEnabled(spi->Instance);
    }

    bool spi_clear_rx_fifo() {
        auto* spix = spi->Instance;
        if (!spi_wait([&] {
            if (LL_SPI_GetRxFIFOLevel(spix) == LL_SPI_RX_FIFO_EMPTY) return false;
            if (spi->Init.DataSize > SPI_DATASIZE_8BIT) {
                (void)LL_SPI_ReceiveData16(spix);
            }
            else {
                (void)LL_SPI_ReceiveData8(spix);
            }
            return true;
        })) return false;
        if (LL_SPI_IsActiveFlag_OVR(spix)) {
            LL_SPI_ClearFlag_OVR(spix);
        }
        return true;
    }

    bool spi_prepare_transfer() {
        if (!spi_healthy()) return false;
        if (!spi_is_enabled()) {
            spi_fault_latched.store(true, std::memory_order_release);
            if (fault_callback) fault_callback();
            return false;
        }
        auto* spix = spi->Instance;
        return spi_wait([&] { return LL_SPI_IsActiveFlag_BSY(spix); }) && spi_clear_rx_fifo();
    }

    bool spi_finish_transfer() {
        auto* spix = spi->Instance;
        return spi_wait([&] { return LL_SPI_IsActiveFlag_BSY(spix); }) && spi_clear_rx_fifo();
    }

    bool spi_transmit_only(uint16_t command) {
        if (!spi_prepare_transfer()) return false;
        auto* spix = spi->Instance;

        if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_TXE(spix); })) return false;
        LL_SPI_TransmitData16(spix, command);

        if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_RXNE(spix); })) return false;
        (void)LL_SPI_ReceiveData16(spix);

        return spi_finish_transfer();
    }

    bool spi_begin_command(uint16_t command) {
        if (!spi_prepare_transfer()) return false;
        auto* spix = spi->Instance;

        if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_TXE(spix); })) return false;
        LL_SPI_TransmitData16(spix, command);
        return true;
    }

    bool spi_receive_response(uint16_t& response) {
        auto* spix = spi->Instance;
        if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_RXNE(spix); })) return false;
        const uint16_t resp = LL_SPI_ReceiveData16(spix);

        if (!spi_finish_transfer()) return false;
        response = resp;
        return true;
    }

    bool spi_transmit_command_receive(uint16_t command, uint16_t& response) {
        return spi_begin_command(command) && spi_receive_response(response);
    }

    HAL_StatusTypeDef spi_transmit_receive_buffer8(const uint8_t* tx, uint8_t* rx, size_t size) {
        if (!spi_prepare_transfer()) {
            return HAL_ERROR;
        }
        auto* spix = spi->Instance;

        for (size_t i = 0; i < size; i++) {
            if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_TXE(spix); })) return HAL_ERROR;
            LL_SPI_TransmitData8(spix, tx[i]);

            if (!spi_wait([&] { return !LL_SPI_IsActiveFlag_RXNE(spix); })) return HAL_ERROR;
            rx[i] = LL_SPI_ReceiveData8(spix);
        }

        return spi_finish_transfer() ? HAL_OK : HAL_ERROR;
    }
};

#endif
#endif
