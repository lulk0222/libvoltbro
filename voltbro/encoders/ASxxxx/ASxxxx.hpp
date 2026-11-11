#pragma once

#if defined(STM32G4) || defined(STM32_G)
#include "stm32g4xx_hal.h"
#ifdef HAL_SPI_MODULE_ENABLED

#include <cstdint>

#include "voltbro/encoders/generic.h"
#include "voltbro/utils.hpp"
#include "voltbro/devices/gpio.hpp"
#include "voltbro/generics/spi_mixin.hpp"

template<class ASxxxxParams>
class ASxxxx: public GenericEncoder, public SPIMixin {
private:
    GpioPin spi_ss;

    FORCE_INLINE void start_transaction() {
        spi_ss.reset();
    }

    FORCE_INLINE void end_transaction() {
        spi_ss.set();
    }

    uint16_t get_command(ASxxxxParams reg) {
        uint16_t command = to_underlying(ASxxxxParams::COM_READ);
        command = command | (uint16_t)reg;

        uint8_t parity = 0;
        uint16_t n = command;
        while (n) {
            parity = !parity;
            n = n & (n - 1);
        }

        ASxxxxParams parity_bit;
        if (parity) {
            parity_bit = ASxxxxParams::PARITY_BIT_1;
        } else {
            parity_bit = ASxxxxParams::PARITY_BIT_0;
        }
        command = command | to_underlying(parity_bit);

        return command;
    }

    bool read(uint16_t& result, bool recieve_immediate = false) {
        start_transaction();
        uint16_t response = 0;
        const bool first_ok = spi_transmit_command_receive(to_underlying(ASxxxxParams::READ_MESSAGE), response);
        end_transaction();
        if (!first_ok) return false;

        if (!recieve_immediate) {
            delay_cpu_cycles(to_underlying(ASxxxxParams::CS_DELAY_CYCLES));

            start_transaction();
            const bool second_ok = spi_transmit_command_receive((uint16_t)ASxxxxParams::REG_NOP, response);
            end_transaction();
            if (!second_ok) return false;
        }

        last_error = (response & to_underlying(ASxxxxParams::ERROR_BIT));

        // Return the data, stripping the parity and error bits
        result = response & ~to_underlying(ASxxxxParams::CLEAR_ERROR_AND_PARITY);
        return true;
    }

    bool get_angle(encoder_data& angle, bool recieve_immediate = true) {
        if (!read(angle, recieve_immediate)) return false;
        if (is_inverted) {
            angle = CPR - angle;
        }
        return true;
    }

public:
    ASxxxx(
        GpioPin&& spi_ss,
        SPI_HandleTypeDef* spi,
        encoder_data CPR,
        bool is_inverted = false,
        encoder_data electric_offset = 0,
        void (*fault_callback)() = nullptr
    ):
        GenericEncoder(CPR, is_inverted, false, electric_offset),
        SPIMixin(spi, fault_callback),
        spi_ss(std::move(spi_ss))
    {
        value = (encoder_data)-1;
    };

    void start_streaming() {
        // Warm up encoder
        for (size_t i = 0; i < 5; i++) {
            start_transaction();
            const bool ok = spi_transmit_only(get_command(ASxxxxParams::REG_ANGLE));
            end_transaction();
            if (!ok) return;
            delay_cpu_cycles(to_underlying(ASxxxxParams::CS_DELAY_CYCLES));
        }
    }

    void update_value() override {
        encoder_data new_value;
        if (!get_angle(new_value)) return;

        if (value == (encoder_data)-1) {
            value = new_value;
            return;
        }

        int32_t diff = (int32_t)value - (int32_t)new_value;
        const encoder_data half_cpr = CPR / 2;
        if (abs(diff) > half_cpr) {
            if (diff < 0) {
                decr_revolutions();
            }
            else {
                incr_revolutions();
            }
        }

        value = new_value;
    }

    HAL_StatusTypeDef init() override {
        HAL_StatusTypeDef result = GenericEncoder::init();
        if (result != HAL_OK) {
            return result;
        }
        LL_SPI_Enable(spi->Instance);
        start_streaming();
        return spi_healthy() ? HAL_OK : HAL_ERROR;
    }
    bool healthy() const override { return spi_healthy(); }
};

#endif
#endif
