/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-error-model.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcErrorModel");

NS_OBJECT_ENSURE_REGISTERED(EmtcErrorModel);

namespace
{

// Calibrated 50%-BLER inflection thresholds (dB) for Turbo-coded DL PDSCH MCS 0..24
// (TS 36.213 Table 7.1.7.1-1). At target SINR ~ threshold + 1.2 dB, BLER drops to ~10%.
constexpr std::array<double, 25> kDlMcsBler50ThresholdDb = {
    -6.8, -5.5, -4.2, -2.8, -1.5, -0.2, 1.0,  2.2,  3.4,  4.5,  // MCS 0..9 (QPSK)
    5.2,  6.4,  7.6,  8.8,  10.0, 11.2, 12.4,                   // MCS 10..16 (16QAM)
    13.2, 14.5, 15.8, 17.0, 18.2, 19.5, 20.8, 22.0              // MCS 17..24 (64QAM)
};

// Calibrated 50%-BLER inflection thresholds (dB) for Turbo-coded UL PUSCH MCS 0..20
// (TS 36.213 Table 8.6.1-1, 16QAM cap for eMTC UL).
constexpr std::array<double, 21> kUlMcsBler50ThresholdDb = {
    -6.8, -5.5, -4.2, -2.8, -1.5, -0.2, 1.0,  2.2,  3.4,  4.5,  5.7, // MCS 0..10 (QPSK)
    6.4,  7.6,  8.8,  10.0, 11.2, 12.4, 14.5, 15.8, 17.0, 18.2       // MCS 11..20 (16QAM)
};

// Calibrated 50%-BLER inflection thresholds (dB) indexed by effective I_TBS 0..22.
// Used when TBS capping steps down effective I_TBS below the signaled MCS index.
constexpr std::array<double, 23> kItbsBler50ThresholdDb = {
    -6.8, -5.5, -4.2, -2.8, -1.5, -0.2, 1.0,  2.2,  3.4,  4.5,  // I_TBS 0..9
    6.4,  7.6,  8.8,  10.0, 11.2, 12.4,                         // I_TBS 10..15
    14.5, 15.8, 17.0, 18.2, 19.5, 20.8, 22.0                    // I_TBS 16..22
};

constexpr double kPi = 3.14159265358979323846;

double
Sinc(double x)
{
    if (std::abs(x) < 1e-9)
    {
        return 1.0;
    }
    double pix = kPi * x;
    return std::sin(pix) / pix;
}

} // namespace

TypeId
EmtcErrorModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcErrorModel")
            .SetParent<Object>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcErrorModel>()
            .AddAttribute("CombiningMode",
                          "Soft combining strategy (ChaseCombining or IncrementalRedundancy)",
                          EnumValue(EmtcCombiningMode::CHASE_COMBINING),
                          MakeEnumAccessor<EmtcCombiningMode>(&EmtcErrorModel::m_combiningMode),
                          MakeEnumChecker(EmtcCombiningMode::CHASE_COMBINING,
                                          "ChaseCombining",
                                          EmtcCombiningMode::INCREMENTAL_REDUNDANCY,
                                          "IncrementalRedundancy"))
            .AddAttribute("IrGainPerRetxDb",
                          "Additional coding gain per HARQ retransmission in IR mode (dB)",
                          DoubleValue(0.8),
                          MakeDoubleAccessor(&EmtcErrorModel::m_irGainPerRetxDb),
                          MakeDoubleChecker<double>(0.0, 4.0))
            .AddAttribute("RetuningLossDb",
                          "Effective SINR penalty on a frequency-hopped retuning subframe (dB)",
                          DoubleValue(1.05),
                          MakeDoubleAccessor(&EmtcErrorModel::m_retuningLossDb),
                          MakeDoubleChecker<double>(0.0, 6.0))
            .AddAttribute("LowSinrImplLossDb",
                          "Non-coherent channel estimation loss below -10 dB raw SINR (dB)",
                          DoubleValue(1.5),
                          MakeDoubleAccessor(&EmtcErrorModel::m_lowSinrImplLossDb),
                          MakeDoubleChecker<double>(0.0, 6.0))
            .AddAttribute("Enabled",
                          "If false, all packets decode with BLER = 0",
                          BooleanValue(true),
                          MakeBooleanAccessor(&EmtcErrorModel::m_errorModelEnabled),
                          MakeBooleanChecker());
    return tid;
}

EmtcErrorModel::EmtcErrorModel()
    : m_rng(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
}

EmtcErrorModel::~EmtcErrorModel()
{
    NS_LOG_FUNCTION(this);
}

double
EmtcErrorModel::ComputeSubframeEffectiveSinr(double rawSinrLinear,
                                             bool isHopSubframe,
                                             double residualFreqOffsetHz,
                                             double residualTimingOffsetUs) const
{
    if (rawSinrLinear <= 0.0)
    {
        return 0.0;
    }

    double sinr = rawSinrLinear;

    // 1. Retuning gap overhead (2 OFDM symbols lost when switching narrowbands).
    if (isHopSubframe && m_retuningLossDb > 0.0)
    {
        sinr /= EmtcCommon::DbToLinear(m_retuningLossDb);
    }

    // 2. Low-SINR channel estimation implementation loss (smooth transition below -6 dB).
    double rawSinrDb = EmtcCommon::LinearToDb(rawSinrLinear);
    if (rawSinrDb < -6.0 && m_lowSinrImplLossDb > 0.0)
    {
        double factor = std::clamp((-6.0 - rawSinrDb) / 10.0, 0.0, 1.0);
        sinr /= EmtcCommon::DbToLinear(factor * m_lowSinrImplLossDb);
    }

    // 3. OFDM ICI penalty due to residual carrier frequency offset (CFO).
    double absCfo = std::abs(residualFreqOffsetHz);
    if (absCfo > 0.0)
    {
        double eps = absCfo / EMTC_SUBCARRIER_SPACING_HZ;
        if (eps >= 0.5)
        {
            // Beyond half subcarrier spacing, OFDM orthogonality is severely broken.
            return sinr * 1e-4;
        }
        double s = Sinc(eps);
        double s2 = s * s;
        double iciFactor = std::max(0.0, 1.0 - s2);
        sinr = (sinr * s2) / (1.0 + sinr * iciFactor);
    }

    // 4. Residual timing advance error exceeding normal cyclic prefix (4.69 us).
    double absTaErrUs = std::abs(residualTimingOffsetUs);
    if (absTaErrUs > EMTC_NORMAL_CP_US)
    {
        double excessUs = absTaErrUs - EMTC_NORMAL_CP_US;
        if (excessUs >= 0.5 * EMTC_OFDM_SYMBOL_US)
        {
            // Timing mismatch exceeds half an OFDM symbol -> complete ISI failure.
            return sinr * 1e-4;
        }
        double alpha = excessUs / EMTC_OFDM_SYMBOL_US;
        double usefulRatio = std::max(0.0, 1.0 - 2.0 * alpha);
        double isiRatio = std::min(1.0, 2.0 * alpha);
        sinr = (sinr * usefulRatio * usefulRatio) / (1.0 + sinr * isiRatio);
    }

    return std::max(0.0, sinr);
}

double
EmtcErrorModel::CombineRepetitionSinr(const std::vector<double>& subframeSinrsLinear,
                                      double priorCombinedSinrLinear,
                                      uint8_t harqRetxCount) const
{
    double sumLinear = std::max(0.0, priorCombinedSinrLinear);
    for (double s : subframeSinrsLinear)
    {
        sumLinear += std::max(0.0, s);
    }

    if (m_combiningMode == EmtcCombiningMode::INCREMENTAL_REDUNDANCY && harqRetxCount > 0 &&
        sumLinear > 0.0)
    {
        double extraGainDb = std::min(3.0, static_cast<double>(harqRetxCount) * m_irGainPerRetxDb);
        sumLinear *= EmtcCommon::DbToLinear(extraGainDb);
    }

    return sumLinear;
}

double
EmtcErrorModel::ComputeDataBler(double combinedSinrLinear,
                                uint8_t mcs,
                                uint16_t tbsBytes,
                                EmtcCeMode ceMode,
                                EmtcUeCategory cat,
                                EmtcDirection dir,
                                uint8_t numPrbs) const
{
    if (!m_errorModelEnabled)
    {
        return 0.0;
    }
    if (combinedSinrLinear <= 0.0)
    {
        return 1.0;
    }

    uint8_t clampedMcs = std::min(mcs, EmtcCommon::GetMaxMcs(cat, ceMode, dir));
    uint8_t requestedItbs = EmtcCommon::GetItbs(clampedMcs, cat, ceMode, dir);
    uint8_t maxPrbs = (cat == EmtcUeCategory::CAT_M1) ? 6 : 24;
    uint8_t refPrbs = (numPrbs > 0) ? std::clamp<uint8_t>(numPrbs, 1, maxPrbs) : maxPrbs;

    // Align BLER evaluation with the actual transmitted TBS when category/CE-mode capping
    // steps down I_TBS below the signaled MCS index.
    uint8_t effectiveItbs = requestedItbs;
    if (tbsBytes > 0)
    {
        uint32_t tbsBits = static_cast<uint32_t>(tbsBytes) * 8U;
        while (effectiveItbs > 0 && EmtcCommon::GetRawTbsBits(effectiveItbs, refPrbs) > tbsBits)
        {
            --effectiveItbs;
        }
    }

    double sinrDb = EmtcCommon::LinearToDb(combinedSinrLinear);
    double thresholdDb = 0.0;
    if (effectiveItbs < requestedItbs)
    {
        uint8_t idx =
            std::min<uint8_t>(effectiveItbs,
                              static_cast<uint8_t>(kItbsBler50ThresholdDb.size() - 1));
        thresholdDb = kItbsBler50ThresholdDb[idx];
    }
    else
    {
        thresholdDb = (dir == EmtcDirection::UPLINK) ? kUlMcsBler50ThresholdDb[clampedMcs]
                                                     : kDlMcsBler50ThresholdDb[clampedMcs];
    }

    // Small block-length coding gain adjustment (larger TBs have slightly steeper Turbo waterfall).
    double slope = (tbsBytes >= 64) ? 2.2 : 1.7;
    double exponent = std::clamp(slope * (sinrDb - thresholdDb), -40.0, 40.0);
    double bler = 1.0 / (1.0 + std::exp(exponent));
    return std::clamp(bler, 0.0, 1.0);
}

double
EmtcErrorModel::ComputeControlBler(double combinedSinrLinear, EmtcCeMode ceMode) const
{
    if (!m_errorModelEnabled)
    {
        return 0.0;
    }
    if (combinedSinrLinear <= 0.0)
    {
        return 1.0;
    }

    // MPDCCH uses robust QPSK with low effective code rate (ECCE aggregation).
    double sinrDb = EmtcCommon::LinearToDb(combinedSinrLinear);
    double thresholdDb = (ceMode == EmtcCeMode::CE_MODE_B) ? -7.5 : -6.5;
    double exponent = std::clamp(1.8 * (sinrDb - thresholdDb), -40.0, 40.0);
    return std::clamp(1.0 / (1.0 + std::exp(exponent)), 0.0, 1.0);
}

double
EmtcErrorModel::ComputePrachMissProb(double combinedSinrLinear) const
{
    if (!m_errorModelEnabled)
    {
        return 0.0;
    }
    if (combinedSinrLinear <= 0.0)
    {
        return 1.0;
    }

    // Zadoff-Chu preamble correlation provides processing gain (~ -12 dB combined SNR threshold).
    double sinrDb = EmtcCommon::LinearToDb(combinedSinrLinear);
    double thresholdDb = -11.5;
    double exponent = std::clamp(1.6 * (sinrDb - thresholdDb), -40.0, 40.0);
    return std::clamp(1.0 / (1.0 + std::exp(exponent)), 0.0, 1.0);
}

bool
EmtcErrorModel::IsDecodedSuccessfully(double bler) const
{
    if (!m_errorModelEnabled || bler <= 0.0)
    {
        return true;
    }
    if (bler >= 1.0)
    {
        return false;
    }
    return m_rng->GetValue(0.0, 1.0) >= bler;
}

int64_t
EmtcErrorModel::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

} // namespace ns3
