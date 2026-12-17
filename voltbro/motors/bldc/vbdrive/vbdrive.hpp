#pragma once
#include <cstdint>
#include "temperature.hpp"
#include "ncv_pwl.hpp"
#include "voltbro/utils.hpp"
#if defined(STM32G4) || defined(STM32_G)
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_i2c.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_spi.h"
#include "stm32g4xx_ll_tim.h"

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_CORDIC_MODULE_ENABLED) && defined(HAL_ADC_MODULE_ENABLED) && defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_I2C_MODULE_ENABLED)

#include "../foc/foc.hpp"
#include <voltbro/encoders/ASxxxx/AS5047P.hpp>
#include <voltbro/devices/stspin32g4.hpp>
#include <voltbro/eeprom/eeprom.hpp>
#include "voltbro/generics/spi_mixin.hpp"

class VBInverter final: public BaseInverter {
private:
    static constexpr float adc_conversion_factor = 3.3f / (1.0f * 4096.0f);

    const volatile uint32_t __attribute__((aligned(4))) ADC_1_buffer[4] = {};
    ADC_HandleTypeDef* hadc_1;
    const volatile uint32_t __attribute__((aligned(4))) ADC_2_buffer[2] = {};
    ADC_HandleTypeDef* hadc_2;

    float stator_temperature = NAN;
    float mcu_temperature = NAN;
public:
    VBInverter(ADC_HandleTypeDef* hadc_1, ADC_HandleTypeDef* hadc_2):
        hadc_1(hadc_1), hadc_2(hadc_2) {};

    float get_stator_temperature() const { return stator_temperature; }
    float get_mcu_temperature() const { return mcu_temperature; }

    FORCE_INLINE float read_raw_A() const {
        return (float)ADC_1_buffer[0] * adc_conversion_factor;
    }
    FORCE_INLINE float read_raw_B() const {
        return (float)ADC_2_buffer[0] * adc_conversion_factor;
    }
    FORCE_INLINE float read_raw_V() const {
        return 16.0f * (float)ADC_1_buffer[1] * adc_conversion_factor;
    }
    void start() override{
        if (has_started()) {
            return;
        }
        is_started = true;

        HAL_ADCEx_Calibration_Start(hadc_1, ADC_SINGLE_ENDED);
        HAL_ADCEx_Calibration_Start(hadc_2, ADC_SINGLE_ENDED);
        HAL_ADC_Start_DMA(hadc_1, const_cast<uint32_t *>(ADC_1_buffer), 4);
        HAL_ADC_Start_DMA(hadc_2, const_cast<uint32_t *>(ADC_2_buffer), 2);

        HAL_Delay(100);

        // Record offset;
        int cycles = 100;
        for (int i = 0; i < cycles; i++) {
            HAL_Delay(2);
            I_A_offset += read_raw_A();
            I_B_offset += read_raw_B();
        }
        I_A_offset /= (float)cycles;
        I_B_offset /= (float)cycles;
    }

    void update() override {
        if (!has_started()) {
            return;
        }

        constexpr float shunt_res = 0.003f;
        constexpr float op_amp_gain = 20.0f;
        constexpr float conv_factor = shunt_res * op_amp_gain;

        I_A = (read_raw_A() - I_A_offset ) / conv_factor;
        I_B = (read_raw_B() - I_B_offset ) / conv_factor;
        busV = read_raw_V();
        I_C = -I_A - I_B;
    }

    // Convert factory-calibrated MCU and beta-model NTC ADC readings to Celsius.
    void update_temperature() {
        const auto vref_adc = ADC_1_buffer[3];
        if (!has_started() || vref_adc == 0 || vref_adc >= 4095 ||
            ADC_1_buffer[2] == 0 || ADC_1_buffer[2] >= 4095 ||
            *VREFINT_CAL_ADDR == 0 || *VREFINT_CAL_ADDR >= 4095 ||
            *TEMPSENSOR_CAL1_ADDR == 0 || *TEMPSENSOR_CAL2_ADDR >= 4095 ||
            *TEMPSENSOR_CAL2_ADDR <= *TEMPSENSOR_CAL1_ADDR) {
            mcu_temperature = NAN;
        } else {
            // STSPIN32G4 embeds STM32G431VBx3; its datasheet DS12589 Table 5 specifies 30/130 C at VDDA=3.0 V.
            // The bundled stm32g4xx_ll_adc.h incorrectly defines CAL2_TEMP as 110 C.
            // VREFINT scales the ADC reading to the factory calibration voltage.
            const float temp_adc_at_cal_vdda = static_cast<float>(ADC_1_buffer[2]) *
                static_cast<float>(*VREFINT_CAL_ADDR) / static_cast<float>(vref_adc);
            const float cal1 = static_cast<float>(*TEMPSENSOR_CAL1_ADDR);
            const float cal2 = static_cast<float>(*TEMPSENSOR_CAL2_ADDR);
            mcu_temperature = 30.0f + 100.0f * (temp_adc_at_cal_vdda - cal1) / (cal2 - cal1);
        }

        // Equal nominal divider/NTC resistances: R/R25 = adc / (4095 - adc).
        const auto therm_adc = ADC_2_buffer[1];
        if (!has_started() || therm_adc == 0 || therm_adc >= 4095) {
            stator_temperature = NAN;
            return;
        }
        float thermistor = 1.0f / (4095.0f / therm_adc - 1.0f);
        float steinhart = logf(thermistor);
        steinhart /= 3950.0f;
        steinhart += 1.0f / (25.0f + 273.15f);
        steinhart = 1.0f / steinhart;
        stator_temperature = steinhart - 273.15f;
    }
};

class InductiveSensor: public SPIMixin {
public:
    struct State {
        static constexpr uint32_t TYPE_ID = 0xAAAAAA99;
        uint32_t type_id;
        bool was_programmed;

        void reset() {
            was_programmed = false;
            type_id = TYPE_ID;
        }
    };
protected:
    encoder_data raw_value = 0;
    static const uint32_t read_pos_cmd = 209;

    const uint16_t state_location;

    EEPROM& eeprom;
    bool is_started = false;
    bool induct_comm_phase = false;
    GpioPin spi_cs;
    float current_angle = NAN;
    float correction = 0;
    float step = 0;
    int revolutions = 0;

    uint32_t transfer(uint32_t tx) {
        spi_cs.reset();
        uint16_t hi = 0, lo = 0;
        if (spi_transmit_command_receive(tx >> 16, hi))
            spi_transmit_command_receive(static_cast<uint16_t>(tx), lo);
        spi_cs.set();
        return (uint32_t(hi) << 16) | lo;
    }

    [[gnu::cold]] void power_cycle() {
        // The position ISR may have paused with CS asserted after the upper half.
        spi_cs.set();
        induct_comm_phase = false;
        LL_GPIO_ResetOutputPin(INDUCT_EN_GPIO_Port, INDUCT_EN_Pin);
        HAL_Delay(20);
        LL_GPIO_SetOutputPin(INDUCT_EN_GPIO_Port, INDUCT_EN_Pin);
        HAL_Delay(20);
    }

    [[gnu::cold]] bool write_block(unsigned start, const uint16_t* words, unsigned count,
                                   bool first_spi_enable = false) {
        // J3 ignored the key after operational traffic, even within the 100 ms window.
        power_cycle();
        transfer(ncv::frame(0xfb));
        if (!first_spi_enable) {
            // Read CAL checksum and SPI configuration. Replies lag one frame.
            transfer((7 << 10) | 0x201);
            const auto cal = transfer((8 << 10) | 0x201);
            const auto config = transfer((9 << 10) | 0x201);
            if (cal != ((uint32_t(start == 7 ? 0x0b32 : ncv::crc_cal) << 16) | 0x240f) ||
                config != 0x00043411 || !spi_healthy()) {
                power_cycle();
                return false;
            }
        }
        for (unsigned i = 0; i < count && spi_healthy(); ++i)
            transfer((uint32_t(words[i]) << 16) | ((start + i) << 10) | 0x101);
        if (!spi_healthy()) return false;
        transfer((start << 10) | 0x301 | ((start + count - 1) << 1));
        HAL_Delay(100);
        transfer(0x381);
        power_cycle();
        return spi_healthy();
    }

    bool program() {
        InductiveSensor::State state;
        HAL_IMPORTANT(eeprom.read<InductiveSensor::State>(&state, state_location));
        if (state.type_id != InductiveSensor::State::TYPE_ID) {
            state.reset();
        }

        LL_GPIO_SetOutputPin(INDUCT_EN_GPIO_Port, INDUCT_EN_Pin);

        if (state.was_programmed) {
            return true;
        }

        constexpr uint16_t spi_config[] = {ncv::crc_cal, ncv::calibration[0]};
        constexpr uint16_t pwl[] = {ncv::crc_pos1, ncv::position[0], ncv::position[1], ncv::position[2]};
        ncv::Snapshot actual;
        if (!write_block(7, spi_config, 2, true) || !snapshot(actual) || actual.error ||
            actual.memory(7) != ncv::crc_cal || actual.memory(8) != ncv::calibration[0]) return false;
        if (!write_block(12, pwl, 4) || !snapshot(actual) || actual.error ||
            (actual.replies[2] >> 16) != 0 || !actual.matches_profile() ||
            actual.memory(7) != ncv::crc_cal || actual.memory(12) != ncv::crc_pos1) return false;

        state.was_programmed = true;
        HAL_IMPORTANT(eeprom.write<InductiveSensor::State>(&state, state_location));
        return true;
    }

    [[gnu::cold]] bool snapshot(ncv::Snapshot& out) {
        return out.read([this](uint32_t tx) { return transfer(tx); }) && spi_healthy();
    }

public:
    ncv::Residual residual{};

    ncv::Position sample_position(uint16_t& code, uint32_t (&frames)[2]) {
        // The ISR is paused. Check the position response and rolling frame counter.
        uint32_t prev=frames[0]=transfer(read_pos_cmd);
        uint32_t rx=frames[1]=transfer(read_pos_cmd);
        if (!spi_healthy() || ncv::frame(rx>>8)!=rx || (rx&0xb00) ||
            (((rx>>12)-(prev>>12))&15)!=1) return ncv::Position::fault;
        if (rx&0x400) return ncv::Position::unavailable;
        code=rx>>16;
        return ncv::Position::valid;
    }

    [[gnu::cold]] bool read_table(ncv::Table& table, unsigned* legacy=nullptr) {
        power_cycle();
        // After power-up the first transaction may precede the first counter value.
        transfer(read_pos_cmd);
        static ncv::Snapshot data; // Single service task; retain the rejected readback.
        if (legacy) *legacy=0;
        if (!snapshot(data) || data.error) return false;
        if (legacy && (data.replies[2] >> 16)==0x8000 && data.matches_profile() &&
            data.memory(12)==0x7400 && (data.memory(7)==0x0b32 || data.memory(7)==ncv::crc_cal)) {
            // Legacy VBDrive changed the SPI mode and endpoints but left factory CRCs.
            for (unsigned a=21; a<=43; ++a) {
                unsigned expected=a==21 || a==30 ? 0x20dc : a==39 ? 0x0b32 : 0;
                if (data.memory(a)!=expected) return false;
            }
            *legacy=data.memory(7)==ncv::crc_cal ? 12 : 7;
            table.identity();
            return true;
        }
        if ((data.replies[2] >> 16) ||
            data.memory(7)!=ncv::crc_cal || data.memory(8)!=4) return false;
        uint16_t values[28];
        unsigned n=0;
        for (unsigned base=12; base<=39; base+=9) {
            unsigned size=base==39 ? 4 : 8;
            for (unsigned i=0; i<size; ++i) values[n+i]=data.memory(base+1+i);
            if (ncv::memory_crc(values+n,size)!=data.memory(base)) return false;
            n+=size;
        }
        table.identity();
        if (data.matches_profile()) return true;
        for (unsigned i=0; i<14; ++i) {
            table.y[i]=values[2*i];
            if (i<13) table.x[i+1]=values[2*i+1];
        }
        table.y[14]=values[27];
        return table.valid();
    }

    [[gnu::cold]] bool repair_crc(ncv::Table& prior, unsigned legacy) {
        if (legacy==7 && (!write_block(7,&ncv::crc_cal,1) ||
            !read_table(prior,&legacy))) return false;
        return legacy==12 && write_block(12,&ncv::crc_pos1,1) && read_table(prior);
    }

    [[gnu::cold]] bool write_table(const ncv::Table& table) {
        ncv::Table prior;
        if (!table.valid() || !read_table(prior)) return false;
        uint16_t values[28];
        for (unsigned i=0; i<14; ++i) {
            values[2*i]=table.y[i];
            values[2*i+1]=table.x[i+1];
        }
        values[27]=table.y[14];
        // Activate P1 last: the initial two-point profile ignores the remaining blocks.
        for (int base=39; base>=12; base-=9) {
            unsigned size=base==39 ? 4 : 8;
            uint16_t words[9];
            for (unsigned i=0; i<size; ++i) words[1+i]=values[(base-12)/9*8+i];
            words[0]=ncv::memory_crc(words+1,size);
            ncv::Snapshot data;
            if (!snapshot(data) || data.error) return false;
            bool same=true;
            for (unsigned i=0; i<=size; ++i) same &= data.memory(base+i)==words[i];
            if (same) continue;
            if (!write_block(base,words,size+1) || !snapshot(data) || data.error) return false;
            for (unsigned i=0; i<=size; ++i) if (data.memory(base+i)!=words[i]) return false;
        }
        if (!read_table(prior)) return false;
        for (unsigned i=0; i<15; ++i)
            if (prior.x[i]!=table.x[i] || prior.y[i]!=table.y[i]) return false;
        return true;
    }

    InductiveSensor(
        EEPROM& eeprom,
        uint16_t state_location,
        SPI_HandleTypeDef* hspi,
        GpioPin spi_cs,
        void (*fault_callback)() = nullptr
    ):
        SPIMixin(hspi, fault_callback),
        state_location(state_location),
        eeprom(eeprom),
        spi_cs(spi_cs)
        {}

    bool init() {
        if (has_started()) {
            return spi_healthy();
        }
        LL_SPI_Enable(spi->Instance);
        if (!program()) return false;
        is_started = true;
        return true;
    }

    bool has_started() const {
        return is_started;
    }
    bool healthy() const { return is_started && spi_healthy(); }

    FORCE_INLINE int get_revolutions() {
        return revolutions;
    }

    FORCE_INLINE float get_angle() {
        return current_angle + correction;
    }

    FORCE_INLINE encoder_data get_raw_value() {
        return raw_value;
    }

    void update(bool track = false) {
        spi_cs.reset(); // CS low

        if (!induct_comm_phase) {
            // Upper 16 bits

            uint16_t tx_upper = (uint16_t)(read_pos_cmd >> 16);
            uint16_t received = 0;
            if (!spi_transmit_command_receive(tx_upper, received)) {
                spi_cs.set();
                induct_comm_phase = false;
                return;
            }
            raw_value = received;

            float new_angle = TWO_PI * residual.apply(raw_value) / 65535.0f;
            float diff = new_angle - current_angle;
            if (abs(diff) > PI_F) {
                if (diff < 0) {
                    revolutions += 1;
                    diff += TWO_PI;
                }
                else {
                    revolutions -= 1;
                    diff -= TWO_PI;
                }
            }
            // Alpha-beta tracker, double pole 0.85 per fresh 450 us sample.
            // Keep the turn count raw; capture and discontinuities seed both states.
            if (track && std::abs(diff) < 0.01f) {
                const float error = diff - (correction + step);
                correction = -0.7225f * error;
                step += 0.0225f * error;
            } else {
                correction = step = 0;
            }
            current_angle = new_angle;

            induct_comm_phase = true;
        } else {
            // Lower 16 bits
            //uint16_t tx_lower = (uint16_t)(read_pos_cmd);
            //uint16_t rx_lower = 0;
            //spi_transmit_only(tx_lower);
            //HAL_SPI_TransmitReceive(hspi, (uint8_t*)&tx_lower, (uint8_t*)&rx_lower, 1, 1000);

            spi_cs.set(); // CS high
            induct_comm_phase = false;
        }
    }
};

enum class AngleEncoderType : uint8_t {
    ROTOR,
    SHAFT
};

class VBDrive final: public FOC {
protected:
    static constexpr uint16_t max_pwm_compare = 1760; // Reserve the current-sampling window.
    static constexpr uint32_t bootstrap_charge_time_ms = 5U;

    float max_stator_temperature = DEFAULT_MAX_STATOR_TEMPERATURE_K;
    float restart_stator_temperature = DEFAULT_RESTART_STATOR_TEMPERATURE_K;
    bool stator_hot = false;
    VBDriveStatus thermal_status = VBDriveStatus::COOLING_DOWN;

    AngleEncoderType angle_encoder =  AngleEncoderType::ROTOR;
    STSPIN32G4& gate_driver;
    InductiveSensor& inductive_sensor;
    arm_atomic(uint32_t) bootstrap_charge_deadline_ms = 0;
    volatile uint32_t stop_generation = 0;
    bool startup_holding = false;

    FORCE_INLINE bool is_bootstrap_charging(uint32_t now_ms) const {
        return static_cast<int32_t>(bootstrap_charge_deadline_ms - now_ms) > 0;
    }

    FORCE_INLINE void force_bootstrap_charge() {
        bus_current = 0.0f;
        DQs[0] = 0;
        DQs[1] = 0;
        DQs[2] = 0;
        set_pwm();
    }

    void update_shaft_angle() override {
        if (angle_encoder == AngleEncoderType::SHAFT) {
            shaft_angle = inductive_sensor.get_revolutions() * TWO_PI + inductive_sensor.get_angle();
        }
        else {
            FOC::update_shaft_angle();
        }
    }

public:
    [[gnu::cold]] bool sweep_output(ncv::Sweep& sweep, const ncv::Table* prior,
                                    bool (*can_continue)()) {
        const int gear=drive_info.common.gear_ratio;
        if ((gear!=10 && gear!=36) || !lookup_table || !is_on()) return false;
        // Use the existing open-loop calibration excitation. 0.01 shaft degree per step.
        const float step=TWO_PI*gear*drive_info.common.ppairs/36000.f;
        for (int leg=0; leg<2; ++leg) {
            for (int i=0; i<=36400; ++i) {
                if (!can_continue() || !is_on()) return false;
                int index=leg ? 36400-i : i;
                set_windings_calibration(index*step);
                for (int wait=(i==0 ? 50 : 1); wait; --wait) {
                    HAL_Delay(1);
                    if (!can_continue() || !is_on()) return false;
                }
                uint16_t code;
                sweep.step=index;
                for (int attempt=0;; ++attempt) {
                    if (!update_angle()) return false;
                    sweep.sampled_motor=uint16_t(int(raw_rotor_angle*(65536.f/TWO_PI)));
                    auto result=inductive_sensor.sample_position(code,sweep.frames);
                    if (result==ncv::Position::valid) break;
                    if (result==ncv::Position::fault) return false;
                    ++sweep.rejected;
                    if (attempt==3) return false;
                    // Hold the field and reacquire both angles after a fresh DSP cycle (216 us typical).
                    HAL_Delay(1);
                    if (!can_continue() || !is_on()) return false;
                }
                if (prior) code=prior->input(code);
                if (!sweep.add(leg,code,sweep.sampled_motor,gear)) return false;
                // Abort if the rotor stops following the imposed field.
                int expected=int((int64_t(index)*65536*gear)/36000);
                if (std::abs(sweep.rotor-expected)>4096) return false;
            }
            if (!sweep.complete(leg)) return false;
        }
        return true;
    }

    VBDrive(
        float T,
        FiltersConfig&& filters_config,
        PIDConfig&& q_config,
        PIDConfig&& d_config,
        const DriveRuntimeConfig& drive_runtime_config,
        const DriveInfo& drive_info,
        TIM_HandleTypeDef* htim,
        AS5047P& encoder,
        VBInverter& inverter,
        STSPIN32G4& gate_driver,
        InductiveSensor& inductive_sensor,
        AngleEncoderType angle_encoder
    ):
        FOC(
            T,
            std::move(filters_config),
            std::move(q_config),
            std::move(d_config),
            drive_runtime_config,
            drive_info,
            htim,
            encoder,
            inverter
        ),
        angle_encoder(angle_encoder),
        gate_driver(gate_driver),
        inductive_sensor(inductive_sensor)
        {}

        VBDriveStatus get_status() const { return thermal_status; }

        ThermalState get_thermal_health() const {
            if (thermal_status == VBDriveStatus::COOLING_DOWN) return ThermalState::CAUTION;
            return static_cast<const VBInverter&>(inverter).get_stator_temperature() + 273.15f >=
                restart_stator_temperature ? ThermalState::ADVISORY : ThermalState::NOMINAL;
        }

        // Evaluate hysteresis from one temperature snapshot
        [[gnu::noinline]] void update_thermal_protection() {
            auto& temperatures = static_cast<VBInverter&>(inverter);
            temperatures.update_temperature();
            const float stator = temperatures.get_stator_temperature() + 273.15f;
            const float mcu = temperatures.get_mcu_temperature() + 273.15f;
            if (std::isfinite(stator)) {
                if (stator >= max_stator_temperature) stator_hot = true;
                else if (stator <= restart_stator_temperature) stator_hot = false;
            }
            const auto previous_status = thermal_status;
            thermal_status = !std::isfinite(stator) || !std::isfinite(mcu) || stator_hot ||
                mcu < MCU_MIN_TEMPERATURE_K || mcu > MCU_MAX_TEMPERATURE_K
                ? VBDriveStatus::COOLING_DOWN : VBDriveStatus::NOMINAL;
            if (thermal_status == VBDriveStatus::COOLING_DOWN &&
                (is_on() || previous_status != thermal_status)) stop();
        }

        void set_temperature_limits(float maximum, float restart) {
            max_stator_temperature = maximum;
            restart_stator_temperature = restart;
        }

        void set_current_regulator_params(float kp, float ki) {
            q_reg.update_config(kp, ki, 0);
            d_reg.update_config(kp, ki, 0);
        }

        void update() override {
            if (!_is_on) {
                if (!FOC::update_sensors()) stop();
            } else if (is_bootstrap_charging(HAL_GetTick())) {
                if (!FOC::update_sensors()) stop();
                else force_bootstrap_charge();
            } else {
                FOC::update();
            }

            // Poll after writing PWM, including while off or charging bootstrap.
            static uint32_t iteration = 0;
            static uint32_t inductive_update_counter = 0;
            // Encoder DSP period is 216 us (~4.63 kHz maximum update rate).
            EACH_N(iteration, inductive_update_counter, 9, {
                inductive_sensor.update(_is_on && !startup_holding);
            })
            if (!inductive_sensor.healthy()) stop();
            iteration += 1;
        }

        // for logging
        encoder_data get_rotor_encoder_value() {
            return encoder.get_value();
        }

        encoder_data get_shaft_encoder_value() {
            return inductive_sensor.get_raw_value();
        }

        [[gnu::cold]] HAL_StatusTypeDef init() override {
            // Configure channel outputs without HAL PWM_Start, which would set MOE
            // before a valid temperature snapshot and the startup enable gate.
            __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
            LL_TIM_CC_EnableChannel(htim->Instance, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2 |
                LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH1N | LL_TIM_CHANNEL_CH2N | LL_TIM_CHANNEL_CH3N);
            HAL_StatusTypeDef result = HAL_TIM_Base_Start(htim);
            if (result != HAL_OK) return result;
            inverter.start();
            result = encoder.init();
            if (result != HAL_OK) return result;
            if (!inductive_sensor.init()) return HAL_ERROR;
            update_thermal_protection();

            return result;
        }

        HAL_StatusTypeDef stop() override {
            CRITICAL_SECTION({
                startup_holding = false;
                stop_generation = stop_generation + 1U;
                __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
                _is_on = false;
                bus_current = 0.0f;
                bootstrap_charge_deadline_ms = 0;
                reset_servo_input();
                (void)set_voltage_point(0.0f);
                q_reg.reset();
                d_reg.reset();
            })
            // VBDrive powers its MCU from STSPIN: keep the regulators running.
            // Bridge PWM is disabled above; chip standby would reset the MCU.
            return HAL_OK;
        }

        uint32_t get_stop_generation() const { return stop_generation; }
        bool in_startup_band(float q) const {
            const float lo=drive_runtime_config.user_position_lower_limit, hi=drive_runtime_config.user_position_upper_limit;
            return std::isfinite(q) && std::isfinite(lo) && std::isfinite(hi) && lo<hi &&
                q>=lo-0.05235987756f && q<=hi+0.05235987756f;
        }
        bool startup_hold_current() const { return _is_on && startup_holding; }
        bool startup_servo(uint8_t type,float value,bool indexed,uint8_t index) {
            if(type==7) return startup_hold_current() && !indexed && value==0.f && in_startup_band(get_angle());
            const bool release_zero=type==TORQUE_DIRECT && value==0.f;
            if(startup_holding && !release_zero && (type!=POSITION_DIRECT || !in_startup_band(get_angle()))) return false;
            if(!set_servo_command(type,value,indexed,index)) return false;
            startup_holding=false;
            return true;
        }

        HAL_StatusTypeDef start() override {
            return start_guarded(stop_generation, nullptr);
        }

        HAL_StatusTypeDef start_guarded(uint32_t expected_generation, void (*before_enable)(), bool capture=false) {
            bool cancelled, already_on;
            CRITICAL_SECTION({
                cancelled = stop_generation != expected_generation;
                already_on = _is_on;
                if (!cancelled && !already_on) {
                    (void)stop();
                    expected_generation = stop_generation;
                }
            })
            if (cancelled) return HAL_ERROR;
            if (already_on) return !capture || startup_hold_current() ? HAL_OK : HAL_ERROR;
            if(capture && !in_startup_band(get_angle())) return HAL_ERROR;
            update_thermal_protection();
            if (thermal_status != VBDriveStatus::NOMINAL || !encoder.healthy() || !inductive_sensor.healthy()) return HAL_ERROR;
            bootstrap_charge_deadline_ms = HAL_GetTick() + bootstrap_charge_time_ms;

            HAL_StatusTypeDef result = gate_driver.wake();
            if (result != HAL_OK) {
                bootstrap_charge_deadline_ms = 0;
                return result;
            }

            bool sensors_ok;
            CRITICAL_SECTION({
                sensors_ok = encoder.healthy() && inductive_sensor.healthy() && stop_generation == expected_generation;
                if (sensors_ok) {
                    if (before_enable) before_enable();
                    __HAL_TIM_MOE_ENABLE(htim);
                }
            })
            if (!sensors_ok) return HAL_ERROR;
            force_bootstrap_charge();

            result = gate_driver.clear_faults();
            if (result != HAL_OK) {
                __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
                bootstrap_charge_deadline_ms = 0;
                return result;
            }

            quit_stall();
            CRITICAL_SECTION({
                sensors_ok = encoder.healthy() && inductive_sensor.healthy() && stop_generation == expected_generation;
                const float local = capture ? get_angle() : 0.f;
                sensors_ok = sensors_ok && (!capture || in_startup_band(local));
                if (sensors_ok) {
                    if(capture) {
                        reset_control();
                        point_type=SetPointType::POSITION;
                        target=local;
                        startup_holding=true;
                    }
                    _is_on = true;
                }
                else __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
            })
            if (!sensors_ok) return HAL_ERROR;
            return HAL_OK;
        }

        FORCE_INLINE void set_pwm() override {
            // limiting duty cycle to give ADC time to sample current reading
            // RM0440 21.4.12
            for (size_t index = 0; index < 3; index++) {
                if (DQs[index] > max_pwm_compare) {
                    DQs[index] = max_pwm_compare;
                }
            }

            htim->Instance->CCR1 = DQs[0];
            htim->Instance->CCR2 = DQs[1];
            htim->Instance->CCR3 = DQs[2];
        }
};

#endif
#endif
