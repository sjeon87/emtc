/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-spectrum-value-helper.h"

#include "emtc-common.h"

#include "ns3/abort.h"
#include "ns3/log.h"

#include <cmath>
#include <map>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcSpectrumValueHelper");

namespace
{
/// Cache key: (center frequency in kHz, system PRBs).
using SpectrumModelKey = std::pair<uint64_t, uint16_t>;
std::map<SpectrumModelKey, Ptr<SpectrumModel>> g_emtcSpectrumModelMap;

/// Number of 15 kHz subcarriers (REs) per 180 kHz LTE PRB.
constexpr double kSubcarriersPerPrb = EMTC_PRB_BANDWIDTH_HZ / EMTC_SUBCARRIER_SPACING_HZ;

Ptr<SpectrumValue>
BuildTxPsd(double centerFreqHz,
           uint16_t numPrbs,
           double txPowerDbm,
           const std::vector<uint16_t>& activePrbs,
           bool useCarrierBandwidth)
{
    uint16_t validPrbs = EmtcCommon::ValidateSystemPrbs(numPrbs);
    Ptr<SpectrumModel> model = EmtcSpectrumValueHelper::GetSpectrumModel(centerFreqHz, validPrbs);
    Ptr<SpectrumValue> txPsd = Create<SpectrumValue>(model);

    if (activePrbs.empty())
    {
        return txPsd;
    }

    double totalPowerWatts = EmtcCommon::DbmToWatts(txPowerDbm);
    double denomPrbs = useCarrierBandwidth ? static_cast<double>(validPrbs)
                                           : static_cast<double>(activePrbs.size());
    double psdWattsPerHz = totalPowerWatts / (denomPrbs * EMTC_PRB_BANDWIDTH_HZ);

    for (uint16_t prb : activePrbs)
    {
        NS_ABORT_MSG_IF(prb >= validPrbs,
                        "Active PRB index " << prb
                                            << " out of range for system bandwidth numPrbs="
                                            << validPrbs);
        (*txPsd)[prb] = psdWattsPerHz;
    }
    return txPsd;
}
} // namespace

Ptr<SpectrumModel>
EmtcSpectrumValueHelper::GetSpectrumModel(double centerFreqHz, uint16_t numPrbs)
{
    uint16_t validPrbs = EmtcCommon::ValidateSystemPrbs(numPrbs);
    NS_ABORT_MSG_IF(centerFreqHz <= 0.0, "Carrier frequency must be positive");

    uint64_t freqKhz = static_cast<uint64_t>(std::llround(centerFreqHz / 1000.0));
    SpectrumModelKey key{freqKhz, validPrbs};

    auto it = g_emtcSpectrumModelMap.find(key);
    if (it != g_emtcSpectrumModelMap.end())
    {
        return it->second;
    }

    Bands bands;
    bands.reserve(validPrbs);
    double totalBwHz = static_cast<double>(validPrbs) * EMTC_PRB_BANDWIDTH_HZ;
    double lowEdgeHz = centerFreqHz - 0.5 * totalBwHz;

    for (uint16_t prb = 0; prb < validPrbs; ++prb)
    {
        BandInfo bi;
        bi.fl = lowEdgeHz + static_cast<double>(prb) * EMTC_PRB_BANDWIDTH_HZ;
        bi.fh = bi.fl + EMTC_PRB_BANDWIDTH_HZ;
        bi.fc = 0.5 * (bi.fl + bi.fh);
        bands.push_back(bi);
    }

    Ptr<SpectrumModel> model = Create<SpectrumModel>(bands);
    g_emtcSpectrumModelMap.emplace(key, model);
    return model;
}

Ptr<SpectrumValue>
EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(double centerFreqHz,
                                                      uint16_t numPrbs,
                                                      double txPowerDbm,
                                                      const std::vector<uint16_t>& activePrbs)
{
    return BuildTxPsd(centerFreqHz, numPrbs, txPowerDbm, activePrbs, false);
}

Ptr<SpectrumValue>
EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(double centerFreqHz,
                                                        uint16_t numPrbs,
                                                        double txPowerDbm,
                                                        const std::vector<uint16_t>& activePrbs)
{
    // 3GPP TS 36.104: distribute rated eNB carrier TX power across the full carrier bandwidth.
    return BuildTxPsd(centerFreqHz, numPrbs, txPowerDbm, activePrbs, true);
}

Ptr<SpectrumValue>
EmtcSpectrumValueHelper::CreateNoisePowerSpectralDensity(double centerFreqHz,
                                                         uint16_t numPrbs,
                                                         double noiseFigureDb)
{
    Ptr<SpectrumModel> model = GetSpectrumModel(centerFreqHz, numPrbs);
    Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(model);

    double noiseDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + noiseFigureDb;
    double noiseWattsPerHz = EmtcCommon::DbmToWatts(noiseDbmPerHz);

    for (uint16_t prb = 0; prb < numPrbs; ++prb)
    {
        (*noisePsd)[prb] = noiseWattsPerHz;
    }
    return noisePsd;
}

double
EmtcSpectrumValueHelper::ComputeAverageSinrLinear(Ptr<const SpectrumValue> rxSignalPsd,
                                                  Ptr<const SpectrumValue> noisePsd,
                                                  Ptr<const SpectrumValue> interferencePsd,
                                                  const std::vector<uint16_t>& prbs)
{
    if (!rxSignalPsd || !noisePsd || prbs.empty())
    {
        return 0.0;
    }

    const std::size_t nVals = rxSignalPsd->GetValuesN();
    double sinrSum = 0.0;
    uint32_t count = 0;

    for (uint16_t prb : prbs)
    {
        if (prb >= nVals)
        {
            continue;
        }
        double sig = (*rxSignalPsd)[prb];
        double noise = (*noisePsd)[prb];
        double interf = (interferencePsd && prb < interferencePsd->GetValuesN())
                            ? (*interferencePsd)[prb]
                            : 0.0;
        double denom = noise + interf;
        if (denom > 0.0)
        {
            sinrSum += sig / denom;
        }
        ++count;
    }

    return (count > 0) ? (sinrSum / static_cast<double>(count)) : 0.0;
}

double
EmtcSpectrumValueHelper::ComputeRxPowerDbm(Ptr<const SpectrumValue> rxSignalPsd,
                                           const std::vector<uint16_t>& prbs)
{
    if (!rxSignalPsd || prbs.empty())
    {
        return -200.0;
    }

    const std::size_t nVals = rxSignalPsd->GetValuesN();
    double totalWatts = 0.0;
    for (uint16_t prb : prbs)
    {
        if (prb < nVals)
        {
            totalWatts += (*rxSignalPsd)[prb] * EMTC_PRB_BANDWIDTH_HZ;
        }
    }
    return EmtcCommon::WattsToDbm(totalWatts);
}

double
EmtcSpectrumValueHelper::ComputeRsrpDbm(Ptr<const SpectrumValue> rxSignalPsd,
                                        const std::vector<uint16_t>& prbs)
{
    if (!rxSignalPsd || prbs.empty())
    {
        return -200.0;
    }

    const std::size_t nVals = rxSignalPsd->GetValuesN();
    double sumReWatts = 0.0;
    uint32_t count = 0;
    for (uint16_t prb : prbs)
    {
        if (prb < nVals)
        {
            // 3GPP TS 36.214 Sec. 5.1.1: linear average power per 15 kHz resource element.
            sumReWatts += (*rxSignalPsd)[prb] * EMTC_SUBCARRIER_SPACING_HZ;
            ++count;
        }
    }
    if (count == 0)
    {
        return -200.0;
    }
    return EmtcCommon::WattsToDbm(sumReWatts / static_cast<double>(count));
}

double
EmtcSpectrumValueHelper::ConvertRxPowerDbmToRsrpDbm(double rxPowerDbm, uint32_t numPrbs)
{
    if (numPrbs == 0 || rxPowerDbm <= -200.0)
    {
        return -200.0;
    }
    const double totalRes = static_cast<double>(numPrbs) * kSubcarriersPerPrb;
    return rxPowerDbm - 10.0 * std::log10(totalRes);
}

void
EmtcSpectrumValueHelper::ClearCache()
{
    g_emtcSpectrumModelMap.clear();
}

} // namespace ns3
