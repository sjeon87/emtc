/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-common.h"

#include "ns3/abort.h"
#include "ns3/log.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcCommon");

namespace
{

// 3GPP TS 36.213 Table 7.1.7.2.1-1 subset: I_TBS = 0..24, N_PRB = 1..24 (in bits).
// Rows: I_TBS (0..24), Columns: N_PRB - 1 (0..23).
// Values are exact normative 3GPP TS 36.213 Table 7.1.7.2.1-1 entries (including I_TBS=6, N_PRB=1
// = 328).
constexpr std::array<std::array<uint16_t, 24>, 25> kTbsTableBits = {{
    // I_TBS = 0
    {16,  32,  56,  88,  120, 152, 176, 208, 224, 256, 288, 328,
     344, 376, 392, 424, 456, 488, 504, 536, 568, 600, 616, 648},
    // I_TBS = 1
    {24,  56,  88,  144, 176, 208, 224, 256, 328, 344, 376, 424,
     456, 488, 520, 568, 600, 632, 680, 712, 744, 776, 808, 872},
    // I_TBS = 2
    {32,  72,  144, 176, 208, 256, 296, 328, 376, 424, 472,  520,
     568, 616, 648, 696, 744, 776, 840, 872, 936, 968, 1000, 1064},
    // I_TBS = 3
    {40,  104, 176, 208, 256, 328,  392,  440,  504,  568,  616,  680,
     744, 808, 872, 904, 968, 1032, 1096, 1160, 1224, 1256, 1320, 1384},
    // I_TBS = 4
    {56,  120,  208,  256,  328,  408,  488,  552,  632,  696,  776,  840,
     904, 1000, 1064, 1128, 1192, 1288, 1352, 1416, 1480, 1544, 1608, 1736},
    // I_TBS = 5
    {72,   144,  224,  328,  424,  504,  600,  680,  776,  872,  968,  1032,
     1128, 1224, 1320, 1384, 1480, 1544, 1672, 1736, 1864, 1928, 2024, 2088},
    // I_TBS = 6
    {328,  176,  256,  392,  504,  600,  712,  808,  936,  1032, 1128, 1224,
     1352, 1480, 1544, 1672, 1736, 1864, 1992, 2088, 2216, 2280, 2408, 2472},
    // I_TBS = 7
    {104,  224,  328,  472,  584,  712,  840,  968,  1096, 1224, 1320, 1480,
     1608, 1672, 1800, 1928, 2088, 2216, 2344, 2472, 2536, 2664, 2792, 2984},
    // I_TBS = 8
    {120,  256,  392,  536,  680,  808,  968,  1096, 1256, 1384, 1544, 1672,
     1800, 1928, 2088, 2216, 2344, 2536, 2664, 2792, 2984, 3112, 3240, 3368},
    // I_TBS = 9
    {136,  296,  456,  616,  776,  936,  1096, 1256, 1416, 1544, 1736, 1864,
     2024, 2216, 2344, 2536, 2664, 2856, 2984, 3112, 3368, 3496, 3624, 3752},
    // I_TBS = 10
    {144,  328,  504,  680,  872,  1032, 1224, 1384, 1544, 1736, 1928, 2088,
     2280, 2472, 2664, 2792, 2984, 3112, 3368, 3496, 3752, 3880, 4008, 4264},
    // I_TBS = 11
    {176,  376,  584,  776,  1000, 1192, 1384, 1608, 1800, 2024, 2216, 2408,
     2600, 2792, 2984, 3240, 3496, 3624, 3880, 4008, 4264, 4392, 4584, 4776},
    // I_TBS = 12
    {208,  440,  680,  904,  1128, 1352, 1608, 1800, 2024, 2280, 2472, 2728,
     2984, 3240, 3368, 3624, 3880, 4136, 4392, 4584, 4776, 4968, 5352, 5544},
    // I_TBS = 13
    {224,  488,  744,  1000, 1256, 1544, 1800, 2024, 2280, 2536, 2856, 3112,
     3368, 3624, 3880, 4136, 4392, 4584, 4968, 5160, 5352, 5736, 5992, 6200},
    // I_TBS = 14
    {256,  552,  840,  1128, 1416, 1736, 1992, 2280, 2600, 2856, 3112, 3496,
     3752, 4008, 4264, 4584, 4968, 5160, 5544, 5736, 5992, 6200, 6456, 6968},
    // I_TBS = 15
    {280,  600,  904,  1224, 1544, 1800, 2152, 2472, 2728, 3112, 3368, 3624,
     4008, 4264, 4584, 4968, 5160, 5544, 5736, 6200, 6456, 6712, 6968, 7224},
    // I_TBS = 16
    {328,  632,  968,  1288, 1608, 1928, 2280, 2600, 2984, 3240, 3624, 3880,
     4264, 4584, 4968, 5160, 5544, 5992, 6200, 6456, 6712, 7224, 7480, 7736},
    // I_TBS = 17
    {336,  696,  1064, 1416, 1800, 2152, 2536, 2856, 3240, 3624, 4008, 4392,
     4776, 5160, 5352, 5736, 6200, 6456, 6712, 7224, 7480, 7992, 8248, 8760},
    // I_TBS = 18
    {376,  776,  1160, 1544, 1992, 2344, 2792, 3112, 3624, 4008, 4392, 4776,
     5160, 5544, 5992, 6200, 6712, 7224, 7480, 7992, 8248, 8760, 9144, 9528},
    // I_TBS = 19
    {408,  840,  1288, 1736, 2152, 2600, 2984, 3496, 3880, 4264, 4776, 5160,
     5544, 5992, 6456, 6968, 7224, 7736, 8248, 8504, 9144, 9528, 9912, 10296},
    // I_TBS = 20
    {440,  904,  1384, 1864, 2344, 2792, 3240, 3752, 4136, 4584,  5160,  5544,
     5992, 6456, 6968, 7480, 7992, 8248, 8760, 9144, 9912, 10296, 10680, 11064},
    // I_TBS = 21
    {488,  1000, 1480, 1992, 2472, 2984, 3496, 4008, 4584,  4968,  5544,  5992,
     6456, 6968, 7480, 7992, 8504, 9144, 9528, 9912, 10680, 11064, 11448, 12216},
    // I_TBS = 22
    {520,  1064, 1608, 2152, 2664, 3240, 3752, 4264,  4776,  5352,  5992,  6456,
     6968, 7480, 7992, 8504, 9144, 9528, 10296, 10680, 11448, 11832, 12576, 12960},
    // I_TBS = 23
    {552,  1128, 1736, 2280, 2856, 3496,  4008,  4584,  5160,  5736,  6200,  6968,
     7480, 7992, 8504, 9144, 9912, 10296, 11064, 11448, 12216, 12576, 12960, 13536},
    // I_TBS = 24
    {584,  1192, 1800, 2408, 2984,  3624,  4264,  4968,  5544,  5992,  6712,  7224,
     7992, 8504, 9144, 9912, 10296, 11064, 11448, 12216, 12960, 13536, 14112, 14688},
}};

// DL PDSCH MCS to I_TBS mapping (TS 36.213 Table 7.1.7.1-1).
// MCS 0..9 -> QPSK (I_TBS = 0..9)
// MCS 10..16 -> 16QAM (I_TBS = 9..15)
// MCS 17..24 -> 64QAM (I_TBS = 15..22)
constexpr std::array<uint8_t, 25> kDlMcsToItbs = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  // 0..9 (QPSK)
    9,  10, 11, 12, 13, 14, 15,             // 10..16 (16QAM)
    15, 16, 17, 18, 19, 20, 21, 22          // 17..24 (64QAM)
};

// UL PUSCH MCS to I_TBS mapping (TS 36.213 Table 8.6.1-1, 16QAM cap for eMTC UL).
// MCS 0..10 -> QPSK (I_TBS = 0..10)
// MCS 11..20 -> 16QAM (I_TBS = 10..19)
constexpr std::array<uint8_t, 21> kUlMcsToItbs = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, // 0..10 (QPSK)
    10, 11, 12, 13, 14, 15, 16, 17, 18, 19      // 11..20 (16QAM)
};

// Target 10% BLER SINR thresholds (dB) for DL MCS 0..24 in 1 repetition.
constexpr std::array<double, 25> kDlMcsSinrTargetDb = {
    -5.8, -4.5, -3.2, -1.8, -0.5, 0.8,  2.0,  3.2,  4.4,  5.5,  // MCS 0..9 (QPSK)
    6.2,  7.4,  8.6,  9.8,  11.0, 12.2, 13.4,                   // MCS 10..16 (16QAM)
    14.2, 15.5, 16.8, 18.0, 19.2, 20.5, 21.8, 23.0              // MCS 17..24 (64QAM)
};

// Target 10% BLER SINR thresholds (dB) for UL MCS 0..20 in 1 repetition (Table 8.6.1-1, 16QAM cap).
constexpr std::array<double, 21> kUlMcsSinrTargetDb = {
    -5.8, -4.5, -3.2, -1.8, -0.5, 0.8,  2.0,  3.2,  4.4,  5.5,  6.7, // MCS 0..10 (QPSK)
    7.4,  8.6,  9.8,  11.0, 12.2, 13.4, 15.5, 16.8, 18.0, 19.2       // MCS 11..20 (16QAM)
};

} // namespace

uint16_t
EmtcCommon::ValidateSystemPrbs(uint16_t numPrbs)
{
    switch (numPrbs)
    {
    case 6:
    case 15:
    case 25:
    case 50:
    case 75:
    case 100:
        return numPrbs;
    default:
        NS_ABORT_MSG("Invalid LTE/eMTC system bandwidth in PRBs: "
                     << numPrbs << " (valid: 6, 15, 25, 50, 75, 100)");
    }
}

uint8_t
EmtcCommon::GetNumNarrowbands(uint16_t systemPrbs)
{
    uint16_t validPrbs = ValidateSystemPrbs(systemPrbs);
    return static_cast<uint8_t>(validPrbs / EMTC_PRBS_PER_NARROWBAND);
}

uint16_t
EmtcCommon::GetNarrowbandStartPrb(uint8_t nbIndex, uint16_t systemPrbs)
{
    uint16_t validPrbs = ValidateSystemPrbs(systemPrbs);
    uint8_t numNbs = GetNumNarrowbands(validPrbs);
    NS_ABORT_MSG_IF(nbIndex >= numNbs,
                    "Narrowband index " << static_cast<uint32_t>(nbIndex)
                                        << " out of range for systemPrbs=" << validPrbs);

    // 3GPP TS 36.211 Section 6.2.7:
    // i_0 = floor(N_RB / 2) - 6 * N_NB / 2 = floor(N_RB / 2) - 3 * N_NB.
    // For odd N_RB (15, 25, 75), skip center DC PRB when nbIndex >= N_NB / 2.
    uint16_t i0 =
        static_cast<uint16_t>((validPrbs / 2) - (EMTC_PRBS_PER_NARROWBAND * numNbs) / 2);
    uint16_t startPrb = static_cast<uint16_t>(EMTC_PRBS_PER_NARROWBAND * nbIndex + i0);
    if ((validPrbs % 2 == 1) && (2 * nbIndex >= numNbs))
    {
        startPrb += 1;
    }
    return startPrb;
}

std::vector<uint16_t>
EmtcCommon::GetAllocatedPrbs(uint8_t startNb,
                             uint8_t numNbs,
                             uint8_t numPrbs,
                             uint16_t systemPrbs)
{
    uint16_t validPrbs = ValidateSystemPrbs(systemPrbs);
    uint8_t totalNbs = GetNumNarrowbands(validPrbs);
    NS_ABORT_MSG_IF(numNbs == 0, "numNbs must be >= 1");

    uint8_t clampedNumNbs = std::min<uint8_t>(numNbs, totalNbs);
    uint8_t clampedStartNb =
        std::min<uint8_t>(startNb, static_cast<uint8_t>(totalNbs - clampedNumNbs));
    uint8_t maxPrbs = static_cast<uint8_t>(clampedNumNbs * EMTC_PRBS_PER_NARROWBAND);
    uint8_t targetPrbs = std::clamp<uint8_t>(numPrbs, 1, maxPrbs);

    std::vector<uint16_t> prbs;
    prbs.reserve(targetPrbs);
    for (uint8_t nbOffset = 0; nbOffset < clampedNumNbs && prbs.size() < targetPrbs; ++nbOffset)
    {
        uint16_t base = GetNarrowbandStartPrb(static_cast<uint8_t>(clampedStartNb + nbOffset),
                                              validPrbs);
        for (uint8_t p = 0; p < EMTC_PRBS_PER_NARROWBAND && prbs.size() < targetPrbs; ++p)
        {
            prbs.push_back(static_cast<uint16_t>(base + p));
        }
    }
    return prbs;
}

uint8_t
EmtcCommon::ComputeHoppedNarrowband(uint8_t baseNb,
                                    uint16_t repIndex,
                                    uint8_t numSystemNbs,
                                    uint16_t hopIntervalSubframes,
                                    uint8_t hopOffsetNbs,
                                    bool hoppingEnabled)
{
    if (!hoppingEnabled || numSystemNbs <= 1 || hopIntervalSubframes == 0)
    {
        return static_cast<uint8_t>(baseNb % std::max<uint8_t>(1, numSystemNbs));
    }

    // 3GPP TS 36.211 Sec. 6.4.1 / 5.3.4: alternate between baseNb and
    // (baseNb + hopOffsetNbs) mod N_NB every hopIntervalSubframes.
    uint32_t hopBlock = repIndex / hopIntervalSubframes;
    uint8_t effectiveOffset = (hopOffsetNbs % numSystemNbs == 0) ? 1 : hopOffsetNbs;
    if ((hopBlock % 2) == 0)
    {
        return static_cast<uint8_t>(baseNb % numSystemNbs);
    }
    return static_cast<uint8_t>((baseNb + effectiveOffset) % numSystemNbs);
}

uint16_t
EmtcCommon::GetRawTbsBits(uint8_t itbs, uint8_t numPrbs)
{
    uint8_t clampedItbs = std::min<uint8_t>(itbs, static_cast<uint8_t>(kTbsTableBits.size() - 1));
    uint8_t clampedPrbs = std::clamp<uint8_t>(numPrbs, 1, 24);
    return kTbsTableBits[clampedItbs][clampedPrbs - 1];
}

uint8_t
EmtcCommon::GetMaxMcs(EmtcUeCategory cat, EmtcCeMode ceMode, EmtcDirection dir)
{
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        // TS 36.213 Sec. 7.1.7.1 / 8.6.1: CE Mode B supports QPSK only (MCS 0..9).
        return 9;
    }
    if (cat == EmtcUeCategory::CAT_M1)
    {
        // Rel-13 Cat-M1 supports up to 16QAM (MCS 0..15).
        return 15;
    }
    if (dir == EmtcDirection::UPLINK)
    {
        // 3GPP TS 36.213 Table 8.6.1-1: eMTC UL caps modulation at 16QAM (MCS 0..20, I_TBS 0..19).
        return 20;
    }
    // Rel-14 Cat-M2 DL supports up to 64QAM (TS 36.213 Table 7.1.7.1-1, MCS 0..24).
    return 24;
}

uint8_t
EmtcCommon::GetMaxNarrowbands(EmtcUeCategory cat, EmtcCeMode ceMode)
{
    // 3GPP TS 36.212 Sec. 5.3.3.1.11 / 5.3.3.1.13 (DCI 6-0B / 6-1B), TS 36.306
    // (ce-PDSCH-PUSCH-MaxBandwidth-r14), and TS 36.331 (ce-PDSCH-MaxBandwidth-r14 /
    // ce-PUSCH-MaxBandwidth-r14): wideband 5 MHz (4 NBs / 24 PRBs) allocation for Cat-M2 is
    // restricted to CE Mode A; CE Mode B is limited to a single 1.4 MHz narrowband (1 NB / 6 PRBs).
    if (cat == EmtcUeCategory::CAT_M2 && ceMode == EmtcCeMode::CE_MODE_A)
    {
        return 4;
    }
    return 1;
}

uint8_t
EmtcCommon::GetMaxPrbs(EmtcUeCategory cat, EmtcCeMode ceMode)
{
    return static_cast<uint8_t>(GetMaxNarrowbands(cat, ceMode) * EMTC_PRBS_PER_NARROWBAND);
}

uint8_t
EmtcCommon::GetModulationOrder(uint8_t mcs,
                               EmtcCeMode ceMode,
                               EmtcUeCategory cat,
                               EmtcDirection dir)
{
    uint8_t clamped = std::min(mcs, GetMaxMcs(cat, ceMode, dir));
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        return 2; // QPSK
    }
    if (dir == EmtcDirection::UPLINK)
    {
        // TS 36.213 Table 8.6.1-1: MCS 0..10 QPSK, MCS 11..20 16QAM.
        return (clamped <= 10) ? 2 : 4;
    }
    // TS 36.213 Table 7.1.7.1-1: MCS 0..9 QPSK, MCS 10..16 16QAM, MCS 17..24 64QAM.
    if (clamped <= 9)
    {
        return 2; // QPSK
    }
    if (clamped <= 16)
    {
        return 4; // 16QAM
    }
    return 6; // 64QAM
}

uint8_t
EmtcCommon::GetItbs(uint8_t mcs, EmtcUeCategory cat, EmtcCeMode ceMode, EmtcDirection dir)
{
    uint8_t clampedMcs = std::min(mcs, GetMaxMcs(cat, ceMode, dir));
    if (dir == EmtcDirection::UPLINK)
    {
        return kUlMcsToItbs[clampedMcs];
    }
    return kDlMcsToItbs[clampedMcs];
}

uint8_t
EmtcCommon::GetEffectiveItbs(uint8_t mcs,
                             uint8_t numPrbs,
                             EmtcUeCategory cat,
                             EmtcCeMode ceMode,
                             EmtcDirection dir)
{
    uint8_t maxPrbs = GetMaxPrbs(cat, ceMode);
    uint8_t clampedPrbs = std::clamp<uint8_t>(numPrbs, 1, maxPrbs);
    uint8_t itbs = GetItbs(mcs, cat, ceMode, dir);

    uint16_t capBits = EMTC_CAT_M1_MAX_TBS_BITS;
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        capBits = EMTC_CE_MODE_B_MAX_TBS_BITS;
    }
    else if (cat == EmtcUeCategory::CAT_M2)
    {
        capBits = (dir == EmtcDirection::DOWNLINK) ? EMTC_CAT_M2_MAX_DL_TBS_BITS
                                                   : EMTC_CAT_M2_MAX_UL_TBS_BITS;
    }

    // Step down to the largest valid TS 36.213 Table 7.1.7.2.1-1 entry within capBits.
    while (itbs > 0 && kTbsTableBits[itbs][clampedPrbs - 1] > capBits)
    {
        --itbs;
    }
    return itbs;
}

uint16_t
EmtcCommon::GetTbsBits(uint8_t mcs,
                       uint8_t numPrbs,
                       EmtcUeCategory cat,
                       EmtcCeMode ceMode,
                       EmtcDirection dir)
{
    uint8_t maxPrbs = GetMaxPrbs(cat, ceMode);
    uint8_t clampedPrbs = std::clamp<uint8_t>(numPrbs, 1, maxPrbs);
    uint8_t effectiveItbs = GetEffectiveItbs(mcs, clampedPrbs, cat, ceMode, dir);
    return kTbsTableBits[effectiveItbs][clampedPrbs - 1];
}

uint16_t
EmtcCommon::GetTbsBytes(uint8_t mcs,
                        uint8_t numPrbs,
                        EmtcUeCategory cat,
                        EmtcCeMode ceMode,
                        EmtcDirection dir)
{
    return static_cast<uint16_t>(GetTbsBits(mcs, numPrbs, cat, ceMode, dir) / 8);
}

uint8_t
EmtcCommon::GetMaxHarqProcesses(EmtcCeMode ceMode, EmtcDuplexMode duplexMode, EmtcDirection dir)
{
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        return EMTC_CE_MODE_B_MAX_HARQ_PROCESSES;
    }
    // 3GPP TS 36.212 Sec. 5.3.3.1.10 / TS 36.213 Sec. 7 & 8.0:
    // ce-PDSCH-TenProcesses-r14 (10 processes) applies to CE Mode A HD-FDD DL PDSCH only;
    // FDD UL DCI format 6-0A carries a 3-bit HARQ process field (max 8 UL processes).
    if (dir == EmtcDirection::DOWNLINK && duplexMode == EmtcDuplexMode::HD_FDD)
    {
        return EMTC_CE_MODE_A_HD_FDD_MAX_HARQ_PROCESSES;
    }
    return EMTC_CE_MODE_A_FD_FDD_MAX_HARQ_PROCESSES;
}

uint16_t
EmtcCommon::GetMaxRepetitions(EmtcCeMode ceMode)
{
    return (ceMode == EmtcCeMode::CE_MODE_A) ? 32 : 2048;
}

uint16_t
EmtcCommon::QuantizeRepetitions(uint16_t requested, EmtcCeMode ceMode)
{
    if (ceMode == EmtcCeMode::CE_MODE_A)
    {
        constexpr std::array<uint16_t, 6> kModeAReps = {1, 2, 4, 8, 16, 32};
        for (uint16_t r : kModeAReps)
        {
            if (r >= requested)
            {
                return r;
            }
        }
        return 32;
    }

    constexpr std::array<uint16_t, 10> kModeBReps = {4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048};
    for (uint16_t r : kModeBReps)
    {
        if (r >= requested)
        {
            return r;
        }
    }
    return 2048;
}

void
EmtcCommon::SelectMcsAndRepetitions(double sinrDb,
                                    EmtcUeCategory cat,
                                    EmtcCeMode ceMode,
                                    uint8_t& outMcs,
                                    uint16_t& outReps,
                                    EmtcDirection dir)
{
    uint8_t maxMcs = GetMaxMcs(cat, ceMode, dir);
    auto mcsSinrTargetDb = [dir](uint8_t m) -> double {
        return (dir == EmtcDirection::UPLINK) ? kUlMcsSinrTargetDb[m] : kDlMcsSinrTargetDb[m];
    };

    if (ceMode == EmtcCeMode::CE_MODE_A && sinrDb >= mcsSinrTargetDb(0) + 1.0)
    {
        uint8_t bestMcs = 0;
        for (uint8_t m = 0; m <= maxMcs; ++m)
        {
            if (sinrDb >= mcsSinrTargetDb(m) + 1.0)
            {
                bestMcs = m;
            }
        }
        outMcs = bestMcs;
        outReps = 1;
        return;
    }

    // CE Mode B minimum repetition is 4 (+6.02 dB combining gain), QPSK MCS 0..9.
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        double combinedAt4Db = sinrDb + 6.02;
        if (combinedAt4Db >= mcsSinrTargetDb(0) + 2.0)
        {
            uint8_t bestMcs = 0;
            for (uint8_t m = 0; m <= maxMcs; ++m)
            {
                if (combinedAt4Db >= mcsSinrTargetDb(m) + 2.0)
                {
                    bestMcs = m;
                }
            }
            outMcs = bestMcs;
            outReps = 4;
            return;
        }
    }

    // Low-SINR regime: select robust QPSK MCS 0 and scale repetitions to hit target + 3 dB margin.
    outMcs = 0;
    double targetCombinedSinrDb = mcsSinrTargetDb(outMcs) + 3.0;
    double deficitDb = std::max(0.0, targetCombinedSinrDb - sinrDb);
    double neededReps = std::pow(10.0, deficitDb / 10.0);
    uint16_t clampedReq =
        static_cast<uint16_t>(std::min(neededReps, static_cast<double>(GetMaxRepetitions(ceMode))));
    outReps = QuantizeRepetitions(std::max<uint16_t>(1, clampedReq), ceMode);
}

std::vector<EmtcRachCeLevelConfig>
EmtcCommon::GetDefaultRachCeConfigs(bool ntnMode)
{
    std::vector<EmtcRachCeLevelConfig> configs(4);

    // CE0: Normal coverage (CE Mode A)
    configs[0].ceLevel = EmtcCeLevel::CE_LEVEL_0;
    configs[0].ceMode = EmtcCeMode::CE_MODE_A;
    configs[0].rsrpThresholdDbm = -110.0;
    configs[0].preambleRepetitions = 1;
    configs[0].maxPreambleAttempts = 5;
    configs[0].firstPreambleId = 0;
    configs[0].numPreambles = 16;
    configs[0].rarWindowSubframes = ntnMode ? 40 : 10;
    configs[0].contentionResolutionTimerMs = ntnMode ? 80 : 48;
    configs[0].msg3Repetitions = 1;
    configs[0].msg4Repetitions = 1;
    configs[0].mpdcchRepetitions = 1;

    // CE1: Moderate coverage extension (CE Mode A)
    configs[1].ceLevel = EmtcCeLevel::CE_LEVEL_1;
    configs[1].ceMode = EmtcCeMode::CE_MODE_A;
    configs[1].rsrpThresholdDbm = -120.0;
    configs[1].preambleRepetitions = 4;
    configs[1].maxPreambleAttempts = 5;
    configs[1].firstPreambleId = 16;
    configs[1].numPreambles = 16;
    configs[1].rarWindowSubframes = ntnMode ? 60 : 20;
    configs[1].contentionResolutionTimerMs = ntnMode ? 120 : 64;
    configs[1].msg3Repetitions = 4;
    configs[1].msg4Repetitions = 4;
    configs[1].mpdcchRepetitions = 4;

    // CE2: Deep coverage extension (CE Mode B)
    configs[2].ceLevel = EmtcCeLevel::CE_LEVEL_2;
    configs[2].ceMode = EmtcCeMode::CE_MODE_B;
    configs[2].rsrpThresholdDbm = -130.0;
    configs[2].preambleRepetitions = 16;
    configs[2].maxPreambleAttempts = 5;
    configs[2].firstPreambleId = 32;
    configs[2].numPreambles = 16;
    configs[2].rarWindowSubframes = ntnMode ? 80 : 40;
    configs[2].contentionResolutionTimerMs = ntnMode ? 240 : 128;
    configs[2].msg3Repetitions = 16;
    configs[2].msg4Repetitions = 16;
    configs[2].mpdcchRepetitions = 16;

    // CE3: Extreme coverage extension (CE Mode B, up to 164 dB MCL)
    configs[3].ceLevel = EmtcCeLevel::CE_LEVEL_3;
    configs[3].ceMode = EmtcCeMode::CE_MODE_B;
    configs[3].rsrpThresholdDbm = -150.0;
    configs[3].preambleRepetitions = 64;
    configs[3].maxPreambleAttempts = 5;
    configs[3].firstPreambleId = 48;
    configs[3].numPreambles = 16;
    configs[3].rarWindowSubframes = ntnMode ? 120 : 80;
    configs[3].contentionResolutionTimerMs = ntnMode ? 480 : 256;
    configs[3].msg3Repetitions = 64;
    configs[3].msg4Repetitions = 64;
    configs[3].mpdcchRepetitions = 32;

    return configs;
}

double
EmtcCommon::DbToLinear(double db)
{
    return std::pow(10.0, db / 10.0);
}

double
EmtcCommon::LinearToDb(double linear)
{
    if (linear <= 0.0)
    {
        return -200.0;
    }
    return 10.0 * std::log10(linear);
}

double
EmtcCommon::DbmToWatts(double dbm)
{
    return std::pow(10.0, (dbm - 30.0) / 10.0);
}

double
EmtcCommon::WattsToDbm(double watts)
{
    if (watts <= 0.0)
    {
        return -200.0;
    }
    return 10.0 * std::log10(watts) + 30.0;
}

std::string
EmtcCommon::RrcStateToString(EmtcRrcState state)
{
    switch (state)
    {
    case EmtcRrcState::RRC_IDLE:
        return "RRC_IDLE";
    case EmtcRrcState::RRC_CONNECTING:
        return "RRC_CONNECTING";
    case EmtcRrcState::RRC_CONNECTED:
        return "RRC_CONNECTED";
    case EmtcRrcState::RRC_PSM:
        return "RRC_PSM";
    case EmtcRrcState::RRC_OUT_OF_COVERAGE:
        return "RRC_OUT_OF_COVERAGE";
    }
    return "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, EmtcRrcState state)
{
    return os << EmtcCommon::RrcStateToString(state);
}

} // namespace ns3
