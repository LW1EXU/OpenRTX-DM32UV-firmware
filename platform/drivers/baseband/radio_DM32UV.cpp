/*
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: Copyright 2026 The RadioFoundry Authors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * OpenRTX radio.h driver for the Baofeng DM-32UV (FD6818 + HR_C7000).
 * Supports analog FM (RX/TX, CTCSS/DCS, 12.5/25 kHz), M17 (RX/TX), and
 * D-Star (RX/TX), with automatic RF-A/RF-B detection and read-only factory
 * calibration from data flash page 0xA7000.
 */
extern "C" {
#include "interfaces/radio.h"
#include "interfaces/delays.h"
#include "peripherals/gpio.h"
#include "drivers/baseband/fd6818/fd6818.h"
#include "drivers/baseband/fd6818/rfbus.h"
#include "drivers/baseband/hrc7000_dm32.h"
#include "drivers/baseband/fsk4Hrc7000.h"
#include "drivers/NVM/baofeng_cal.h"
#include "drivers/NVM/hal_flash.h"
}
#include "hwconfig.h"
#include "pinmap.h"
#include "registers.h"
#include <miosix.h>

extern "C" bool nvm_readDataFlash(uint32_t addr, void *buf, uint32_t len);

#define UHF_FROM_HZ 280000000u
#define RF_PROBE_HZ 145000000u
#define RF_LOCK_MS 20u

#define FD_REG_NOISE 0x65u
#define FD_REG_RSSI 0x67u
#define FD_REG_TX_AUX 0x50u
#define FD_TX_AUX_FM_PRE 0xBB20u
#define FD_TX_AUX_FM 0x3B20u
#define FD_TX_AUX_DMR 0x3B18u
#define FD_REG_CSS_A 0x2Eu
#define FD_REG_CSS_B 0x2Fu
#define FD_REG40_BASE 0x3480u

static const rtxStatus_t *rtxConfig = NULL;
static enum opstatus radioStatus = OFF;
static enum opmode currentMode = OPMODE_FM;

static fd6818_t fd;
static rfbus_3w_t fdBus;
static bool rfB = false;
static bool rfUnlocked = false;
static bool fsk4Active = false;
static bool gmskActive = false;

/* --- Bit-banged 3-wire FD6818 bus callbacks --- */
static void fdCs(bool level)
{
    if (level)
        gpio_setPin(FD_CS);
    else
        gpio_clearPin(FD_CS);
}

static void fdClk(bool level)
{
    if (level)
        gpio_setPin(FD_CLK);
    else
        gpio_clearPin(FD_CLK);
}

static void fdDataOut(bool level)
{
    gpio_setMode(FD_DATA, OUTPUT);
    if (level)
        gpio_setPin(FD_DATA);
    else
        gpio_clearPin(FD_DATA);
}

static void fdDataRelease(void)
{
    gpio_setMode(FD_DATA, INPUT);
}

static bool fdDataIn(void)
{
    return gpio_readPin(FD_DATA) != 0;
}

static uint32_t fdCritEnter(void)
{
    uint32_t psr;
    __asm__ volatile("mfcr %0, psr\n\tpsrclr ie" : "=r"(psr) : : "memory");
    return psr;
}

static void fdCritExit(uint32_t psr)
{
    __asm__ volatile("mtcr %0, psr" : : "r"(psr) : "memory");
}

static void fdDelayUs(uint32_t us)
{
    delayUs(static_cast<unsigned int>(us));
}

static void fdDelayMs(uint32_t ms)
{
    delayMs(static_cast<unsigned int>(ms));
}

static const rfbus_3w_pins_t fdBusPins = {
    .cs = fdCs,
    .clk = fdClk,
    .data_out = fdDataOut,
    .data_release = fdDataRelease,
    .data_in = fdDataIn,
    .delay_us = fdDelayUs,
    .crit_enter = fdCritEnter,
    .crit_exit = fdCritExit,
    .delay_ms = fdDelayMs,
};

/* --- Read-only flash adapter for baofeng_cal --- */
static bool calFlashRead(uint32_t addr, void *buf, uint32_t len)
{
    return nvm_readDataFlash(addr, buf, len);
}

static const hal_flash_t calFlash = {
    .size = 0x1000000u,
    .read = calFlashRead,
};

/* --- PA / LNA / band safety helpers --- */
static void paOff(void)
{
    DAC_HW->DATA_B = 0u;
    gpio_clearPin(UHF_PA);
    gpio_clearPin(VHF_PA);
}

static void setLna(uint32_t hz, bool on)
{
    bool uhf = (hz >= UHF_FROM_HZ);
    if (on && uhf)
        gpio_setPin(UHF_LNA);
    else
        gpio_clearPin(UHF_LNA);

    if (on && !uhf)
        gpio_setPin(VHF_LNA);
    else
        gpio_clearPin(VHF_LNA);
}

static bool txFreqAllowed(uint32_t hz)
{
    /* Amateur VHF 2m (144-148 MHz) and UHF 70cm (420-450 MHz) */
    return ((hz >= 144000000u) && (hz <= 148000000u))
        || ((hz >= 420000000u) && (hz <= 450000000u));
}

static uint16_t powerToDrive(uint32_t hz, uint32_t mw)
{
    /* Map OpenRTX txPower (mW) to Baofeng calibration steps 0..8:
     * <= 500 mW -> very low (0), <= 1500 mW -> low (1),
     * <= 3000 mW -> mid (4), > 3000 mW -> high (8). */
    uint8_t step = 1u;
    if (mw <= 500u)
        step = 0u;
    else if (mw <= 1500u)
        step = 1u;
    else if (mw <= 3000u)
        step = 4u;
    else
        step = 8u;
    return bf_cal_power_level(hz, step);
}

static void paKey(uint32_t hz, uint32_t mw)
{
    uint16_t drive = powerToDrive(hz, mw);
    DAC_HW->PD_CTRL &= ~(1u << 1); /* power up DAC channel B */
    if (hz >= UHF_FROM_HZ) {
        gpio_clearPin(VHF_PA);
        gpio_setPin(UHF_PA);
    } else {
        gpio_clearPin(UHF_PA);
        gpio_setPin(VHF_PA);
    }
    DAC_HW->DATA_B = drive;
}

static uint16_t fmBwWord(uint8_t bw)
{
    return (bw == BW_25) ? fd.variant->bw_fm_25k : fd.variant->bw_fm_12k5;
}

static void decodeTone(uint16_t raw, bool en, fd6818_tone_t *fdT,
                       hrc_tone_t *hrcT, uint16_t *val)
{
    *fdT = FD6818_TONE_NONE;
    *hrcT = HRC_TONE_NONE;
    *val = 0u;
    if (!en || (raw == 0u))
        return;

    /* OpenRTX encodes DCS with bit 14 set (bit 13 = inverted), CTCSS otherwise */
    if (raw & 0x4000u) {
        bool inv = (raw & 0x2000u) != 0u;
        *val = raw & 0x01FFu;
        *fdT = inv ? FD6818_TONE_DCS_INV : FD6818_TONE_DCS;
        *hrcT = inv ? HRC_TONE_DCS_INV : HRC_TONE_DCS;
    } else {
        *val = raw;
        *fdT = FD6818_TONE_CTCSS;
        *hrcT = HRC_TONE_CTCSS;
    }
}

/* --- Public DM-32UV RF query helpers for OpMode_DSTAR --- */
extern "C" bool radio_dm32uv_isRfB(void)
{
    return rfB;
}

extern "C" uint32_t radio_dm32uv_dmrModBias(uint32_t hz)
{
    return hrc7000_dm32_mod_bias(bf_cal_tx_center(), bf_cal_modcal(hz));
}

/* --- OpenRTX radio.h API --- */
extern "C" void radio_init(const rtxStatus_t *rtxState)
{
    rtxConfig = rtxState;
    radioStatus = OFF;
    currentMode = OPMODE_FM;

    gpio_clearPin(UHF_PA);
    gpio_setMode(UHF_PA, OUTPUT);
    gpio_clearPin(VHF_PA);
    gpio_setMode(VHF_PA, OUTPUT);
    gpio_clearPin(UHF_LNA);
    gpio_setMode(UHF_LNA, OUTPUT);
    gpio_clearPin(VHF_LNA);
    gpio_setMode(VHF_LNA, OUTPUT);

    /* Load factory calibration (read-only from data flash page 0xA7000) */
    bf_cal_load(&calFlash, 0u);

    /* Bring up HR_C7000 baseband + internal audio codec (powers up DAC B/C) */
    hrc7000_dm32_init(bf_cal_tx_center());
    paOff();

    /* Bit-banged 3-wire bus for FD6818 */
    gpio_setPin(FD_CS);
    gpio_setMode(FD_CS, OUTPUT);
    gpio_clearPin(FD_CLK);
    gpio_setMode(FD_CLK, OUTPUT);
    gpio_setMode(FD_DATA, INPUT);
    rfbus_3w_attach(&fdBus, &fdBusPins);

    /* Detect RF section variant: classic (A) first, then setup B */
    static const fd6818_variant_t *const variants[] = {
        &fd6818_variant_default,
        &fd6818_variant_b_dmr6943,
    };
    uint8_t idx = fd6818_detect(&fd, &fdBus.bus, variants, 2u, RF_PROBE_HZ,
                                RF_LOCK_MS);
    rfB = (idx == 1u);
    rfUnlocked = (idx == 2u);
    fd6818_set_state(&fd, FD6818_STATE_IDLE);
    if (rfB)
        hrc7000_dm32_set_rx_invert(false);
}

extern "C" void radio_terminate()
{
    radio_disableRtx();
    fd6818_set_state(&fd, FD6818_STATE_IDLE);
}

extern "C" void radio_setOpmode(const enum opmode mode)
{
    if (mode == currentMode)
        return;

    radio_disableRtx();
    currentMode = mode;

    if (mode == OPMODE_FM)
        fd6818_set_mode(&fd, FD6818_MODE_FM);
    else
        fd6818_set_mode(&fd, FD6818_MODE_DMR);
}

extern "C" void radio_enableRx()
{
    if (rtxConfig == NULL)
        return;

    paOff();
    if (fsk4Active) {
        fsk4Hrc7000_stop();
        fsk4Hrc7000_release();
        fsk4Active = false;
    }
    if (gmskActive) {
        hrc7000_dm32_gmsk_stop();
        gmskActive = false;
    }

    uint32_t hz = rtxConfig->rxFrequency;
    setLna(hz, true);
    fd6818_set_freq(&fd, hz);

    if (currentMode == OPMODE_FM) {
        bool wide = (rtxConfig->bandwidth == BW_25);
        fd6818_set_bandwidth(&fd, fmBwWord(rtxConfig->bandwidth));
        fd6818_set_state(&fd, FD6818_STATE_RX);
        DAC_HW->PD_CTRL |= (1u << 1); /* power down DAC B during FM RX */
        hrc7000_dm32_fm_rx(wide);

        fd6818_tone_t fdT;
        hrc_tone_t hrcT;
        uint16_t tVal;
        decodeTone(rtxConfig->rxTone, rtxConfig->rxToneEn != 0, &fdT, &hrcT,
                   &tVal);
        fd6818_set_rx_tone(&fd, fdT, tVal);
        if (rfB) {
            bool ctcss = (fdT == FD6818_TONE_CTCSS);
            fd6818_write(&fd, FD_REG_CSS_A, ctcss ? 0x8608u : 0x9608u);
            fd6818_write(&fd, FD_REG_CSS_B, ctcss ? 0x1890u : 0x9890u);
        }
    } else {
        /* Digital RX (M17 4FSK or D-Star GMSK): flat discriminator to HR_C7000 ADC */
        gpio_clearPin(SPK_SOURCE);
        fd6818_set_bandwidth(&fd, fd.variant->bw_dmr);
        fd6818_set_state(&fd, FD6818_STATE_RX);
    }

    radioStatus = RX;
}

extern "C" void radio_enableTx()
{
    if (rtxConfig == NULL)
        return;

    uint32_t hz = rtxConfig->txFrequency;
    if (rfUnlocked || !txFreqAllowed(hz) || (rtxConfig->txDisable != 0))
        return;

    setLna(hz, false);
    hrc7000_dm32_afrx_stop();

    uint32_t dmrBias = radio_dm32uv_dmrModBias(hz);
    fd6818_set_freq(&fd, hz);

    if (currentMode == OPMODE_FM) {
        bool wide = (rtxConfig->bandwidth == BW_25);
        fd6818_set_rx_tone(&fd, FD6818_TONE_NONE, 0u);
        fd6818_fm_tx_prepare(&fd);
        if (rfB && bf_cal_valid()) {
            fd6818_write(&fd, FD6818_REG_BAND_B,
                         (uint16_t)(FD_REG40_BASE
                                    + bf_cal_tx_byte(hz, BF_ROW_REG40)));
        }

        fd6818_tone_t fdT;
        hrc_tone_t hrcT;
        uint16_t tVal;
        decodeTone(rtxConfig->txTone, rtxConfig->txToneEn != 0, &fdT, &hrcT,
                   &tVal);
        hrc7000_dm32_set_subtone(true, hrcT, tVal);
        hrc7000_dm32_fm_tx(wide, dmrBias);

        gpio_setPin(MIC_PATH);
        fd6818_set_bandwidth(&fd, fmBwWord(rtxConfig->bandwidth));
        if (rfB)
            fd6818_write(&fd, FD_REG_TX_AUX, FD_TX_AUX_FM_PRE);
        fd6818_set_state(&fd, FD6818_STATE_TX);
        if (rfB) {
            fd6818_write(&fd, FD_REG_TX_AUX, FD_TX_AUX_FM);
            delayMs(1);
        }
        paKey(hz, rtxConfig->txPower);
    } else if (currentMode == OPMODE_M17) {
        /* M17 4FSK TX via HR_C7000 physical-layer 4FSK modulator (+/-2.4 kHz) */
        gpio_clearPin(MIC_PATH);
        uint32_t sigCenter = hrc7000_dm32_sig_center(bf_cal_tx_center());
        uint32_t m17Bias = hrc7000_dm32_scale_mod_bias(dmrBias, 2400u);
        fsk4Hrc7000_setupCalibrated(sigCenter, m17Bias);
        fsk4Active = true;

        fd6818_set_bandwidth(&fd, fd.variant->bw_dmr);
        fd6818_set_state(&fd, FD6818_STATE_TX);
        if (rfB)
            fd6818_write(&fd, FD_REG_TX_AUX, FD_TX_AUX_DMR);
        paKey(hz, rtxConfig->txPower);
    } else if (currentMode == OPMODE_DSTAR) {
        /* D-Star GMSK TX via HR_C7000 FM sample RAM (+/-1.2 kHz) */
        gpio_clearPin(MIC_PATH);
        if (rfB) {
            fd6818_set_rx_tone(&fd, FD6818_TONE_NONE, 0u);
            fd6818_fm_tx_prepare(&fd);
            if (bf_cal_valid()) {
                fd6818_write(&fd, FD6818_REG_BAND_B,
                             (uint16_t)(FD_REG40_BASE
                                        + bf_cal_tx_byte(hz, BF_ROW_REG40)));
            }
            fd6818_set_bandwidth(&fd, fd.variant->bw_fm_12k5);
            fd6818_write(&fd, FD_REG_TX_AUX, FD_TX_AUX_FM_PRE);
            fd6818_set_state(&fd, FD6818_STATE_TX);
            fd6818_write(&fd, FD_REG_TX_AUX, FD_TX_AUX_FM);
            delayMs(1);
        } else {
            fd6818_set_bandwidth(&fd, fd.variant->bw_dmr);
            fd6818_set_state(&fd, FD6818_STATE_TX);
        }
        hrc7000_dm32_gmsk_start(rfB, dmrBias);
        gmskActive = true;
        paKey(hz, rtxConfig->txPower);
    }

    radioStatus = TX;
}

extern "C" void radio_disableRtx()
{
    paOff();
    setLna(0u, false);

    if (fsk4Active) {
        fsk4Hrc7000_stop();
        fsk4Hrc7000_release();
        fsk4Active = false;
    }
    if (gmskActive) {
        hrc7000_dm32_gmsk_stop();
        gmskActive = false;
    }
    hrc7000_dm32_fm_idle();
    fd6818_set_state(&fd, FD6818_STATE_IDLE);
    radioStatus = OFF;
}

extern "C" void radio_updateConfiguration()
{
    if (rtxConfig == NULL)
        return;

    if (radioStatus == RX) {
        radio_enableRx();
    } else if ((radioStatus == TX) && (currentMode == OPMODE_FM)) {
        if (rtxConfig->toneEn)
            hrc7000_dm32_tx_tone(1750u, rtxConfig->bandwidth == BW_25);
        else
            hrc7000_dm32_tx_tone(0u, false);
    }
}

extern "C" void radio_enableAfOutput()
{
    /* Managed by audio_DM32UV.cpp (SPK_SOURCE + AMP_EN) */
}

extern "C" void radio_disableAfOutput()
{
    /* Managed by audio_DM32UV.cpp */
}

extern "C" bool radio_checkRxDigitalSquelch()
{
    if ((rtxConfig == NULL) || (currentMode != OPMODE_FM))
        return true;
    if (rtxConfig->rxToneEn == 0)
        return true;

    fd6818_tone_t fdT;
    hrc_tone_t hrcT;
    uint16_t tVal;
    decodeTone(rtxConfig->rxTone, true, &fdT, &hrcT, &tVal);
    return fd6818_rx_tone_ok(&fd, fdT);
}

extern "C" rssi_t radio_getRssi()
{
    uint16_t r67 = fd6818_read(&fd, FD_REG_RSSI);
    return static_cast<rssi_t>(fd6818_rssi_dbm(r67));
}

extern "C" enum opstatus radio_getStatus()
{
    return radioStatus;
}
