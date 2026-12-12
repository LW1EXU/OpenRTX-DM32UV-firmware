/*
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: Copyright 2026 The RadioFoundry Authors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * M17 demodulator for HR_C7000 targets (CONFIG_M17_HW_DEMODULATOR):
 * Reads 8 kHz raw discriminator samples from hrc7000_dm32_afrx_read() and
 * runs RadioFoundry's fixed-point 4FSK air_softmodem at 4800 sym/s to recover
 * 192-symbol M17 frames (48 bytes) directly for OpMode_M17.
 */
#include "protocols/M17/Demodulator.hpp"
#include "drivers/baseband/hrc7000_dm32.h"
#include <cstring>

extern "C" {
#include "air/air_softmodem.h"
}

using namespace M17;

namespace
{

/* M17 8-symbol syncwords as dibits (01 = +3, 11 = -3):
 *   LSF    0x55F7: +3 +3 +3 +3 -3 -3 +3 -3
 *   Stream 0xFF5D: -3 -3 -3 -3 +3 +3 -3 +3
 *   Packet 0x75FF: +3 -3 +3 +3 -3 -3 -3 -3
 */
static const air_profile_t m17Profile = {
    4800u,
    4u,
    AIR_SHAPE_RRC,
    50u,
    2400u,
    AIR_TIMING_CONTINUOUS,
    0u,
    0u,
    0u,
    192u,
    0x77u,
    3u,
    {
        { 0u, 8u, 1u, 0u, 0, { 0x55u, 0xF7u, 0u, 0u, 0u, 0u } },
        { 1u, 8u, 1u, 0u, 0, { 0xFFu, 0x5Du, 0u, 0u, 0u, 0u } },
        { 2u, 8u, 1u, 0u, 0, { 0x75u, 0xFFu, 0u, 0u, 0u, 0u } },
    },
};

static air_softmodem_t modem;
static bool modemInited = false;
static uint32_t sampleTimeUs = 0;

/* Accumulate 192 symbols (= 48 bytes) per M17 frame */
static frame_t rxBuild;
static size_t symIdx = 0;
static bool inFrame = false;
static uint8_t missedSyncs = 0;
static bool gotFrame = false;
static frame_t completedFrame;

static void writeDibit(frame_t &f, size_t idx, uint8_t dibit)
{
    size_t bytePos = idx >> 2;
    size_t shift = 6u - 2u * (idx & 3u);
    if (shift == 6u)
        f[bytePos] = static_cast<uint8_t>(dibit << 6);
    else
        f[bytePos] |= static_cast<uint8_t>(dibit << shift);
}

static void onSoftmodemChunk(const air_chunk_t *chunk, void *)
{
    if (chunk == nullptr)
        return;

    if (chunk->flags & (AIR_CHUNK_GAP | AIR_CHUNK_NO_SIGNAL)) {
        inFrame = false;
        symIdx = 0;
        if (chunk->flags & AIR_CHUNK_NO_SIGNAL)
            return;
    }

    for (uint16_t i = 0; i < chunk->nsyms; ++i) {
        if ((chunk->sync_at >= 0) && (static_cast<int16_t>(i) == chunk->sync_at)) {
            symIdx = 0;
            inFrame = true;
            missedSyncs = 0;
        }
        if (!inFrame)
            continue;

        uint8_t dibit = (chunk->hard[i >> 2] >> (6u - 2u * (i & 3u))) & 3u;
        writeDibit(rxBuild, symIdx++, dibit);
        if (symIdx >= FRAME_SYMBOLS) {
            completedFrame = rxBuild;
            gotFrame = true;
            symIdx = 0;
            if (++missedSyncs > 8u)
                inFrame = false;
        }
    }
}

} // namespace

Demodulator::Demodulator() : locked(false), sampling(false)
{
}

Demodulator::~Demodulator()
{
    terminate();
}

void Demodulator::init()
{
    air_softmodem_rx_open(&modem, &m17Profile, 8000u, 0u, onSoftmodemChunk,
                          nullptr);
    modemInited = true;
    sampleTimeUs = 0;
    symIdx = 0;
    inFrame = false;
    missedSyncs = 0;
    gotFrame = false;
    locked = false;
    sampling = false;
}

void Demodulator::terminate()
{
    stopBasebandSampling();
    modemInited = false;
    locked = false;
}

void Demodulator::startBasebandSampling()
{
    if (!modemInited)
        init();
    air_softmodem_rx_reset(&modem);
    symIdx = 0;
    inFrame = false;
    missedSyncs = 0;
    gotFrame = false;
    locked = false;
    hrc7000_dm32_afrx_start();
    sampling = true;
}

void Demodulator::stopBasebandSampling()
{
    if (sampling) {
        hrc7000_dm32_afrx_stop();
        sampling = false;
    }
    locked = false;
    inFrame = false;
}

const frame_t &Demodulator::getFrame()
{
    return readyFrame;
}

void Demodulator::sample(int16_t rawSample, bool invertPhase)
{
    if (!modemInited)
        return;
    int16_t s = invertPhase ? static_cast<int16_t>(-rawSample) : rawSample;
    air_softmodem_rx(&modem, &s, 1u, sampleTimeUs);
    sampleTimeUs += 125u;
}

bool Demodulator::update(const bool invertPhase)
{
    if (!sampling || !modemInited)
        return false;

    int16_t buf[256];
    size_t n = hrc7000_dm32_afrx_read(buf, 256u, 35u);
    if (n == 0u)
        return false;

    if (invertPhase) {
        for (size_t i = 0; i < n; ++i)
            buf[i] = static_cast<int16_t>(-buf[i]);
    }

    gotFrame = false;
    air_softmodem_rx(&modem, buf, static_cast<uint16_t>(n), sampleTimeUs);
    sampleTimeUs += static_cast<uint32_t>(n) * 125u;

    locked = inFrame;
    if (gotFrame) {
        readyFrame = completedFrame;
        gotFrame = false;
        return true;
    }

    return false;
}

bool Demodulator::isLocked()
{
    return locked;
}
