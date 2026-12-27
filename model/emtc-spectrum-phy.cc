/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-spectrum-phy.h"

#include "emtc-common.h"
#include "emtc-spectrum-value-helper.h"

#include "ns3/antenna-model.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcSpectrumPhy");

NS_OBJECT_ENSURE_REGISTERED(EmtcSpectrumPhy);

TypeId
EmtcSpectrumPhy::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcSpectrumPhy")
                            .SetParent<SpectrumPhy>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcSpectrumPhy>()
                            .AddAttribute("ExtraRxLossDb",
                                          "Additional deterministic RX attenuation in dB "
                                          "(e.g., O2I building penetration or MCL stress testing)",
                                          DoubleValue(0.0),
                                          MakeDoubleAccessor(&EmtcSpectrumPhy::m_extraRxLossDb),
                                          MakeDoubleChecker<double>(0.0));
    return tid;
}

EmtcSpectrumPhy::EmtcSpectrumPhy()
{
    NS_LOG_FUNCTION(this);
}

EmtcSpectrumPhy::~EmtcSpectrumPhy()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcSpectrumPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    for (auto& kv : m_activeRxSignals)
    {
        kv.second.endEvent.Cancel();
    }
    m_activeRxSignals.clear();
    m_device = nullptr;
    m_mobility = nullptr;
    m_channel = nullptr;
    m_antenna = nullptr;
    m_rxModel = nullptr;
    m_noisePsd = nullptr;
    m_rxEndCb.Nullify();
    SpectrumPhy::DoDispose();
}

void
EmtcSpectrumPhy::SetDevice(Ptr<NetDevice> d)
{
    m_device = d;
}

Ptr<NetDevice>
EmtcSpectrumPhy::GetDevice() const
{
    return m_device;
}

void
EmtcSpectrumPhy::SetMobility(Ptr<MobilityModel> m)
{
    m_mobility = m;
}

Ptr<MobilityModel>
EmtcSpectrumPhy::GetMobility() const
{
    return m_mobility;
}

void
EmtcSpectrumPhy::SetChannel(Ptr<SpectrumChannel> c)
{
    m_channel = c;
}

Ptr<SpectrumChannel>
EmtcSpectrumPhy::GetChannel() const
{
    return m_channel;
}

Ptr<const SpectrumModel>
EmtcSpectrumPhy::GetRxSpectrumModel() const
{
    return m_rxModel;
}

Ptr<Object>
EmtcSpectrumPhy::GetAntenna() const
{
    return m_antenna;
}

void
EmtcSpectrumPhy::SetAntenna(Ptr<Object> antenna)
{
    m_antenna = antenna;
}

void
EmtcSpectrumPhy::ConfigureSpectrum(double centerFreqHz, uint16_t numPrbs, double noiseFigureDb)
{
    NS_LOG_FUNCTION(this << centerFreqHz << numPrbs << noiseFigureDb);
    m_rxModel = EmtcSpectrumValueHelper::GetSpectrumModel(centerFreqHz, numPrbs);
    m_noisePsd =
        EmtcSpectrumValueHelper::CreateNoisePowerSpectralDensity(centerFreqHz, numPrbs, noiseFigureDb);
}

bool
EmtcSpectrumPhy::StartTx(Ptr<EmtcSpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this << params);
    if (!m_channel || !params)
    {
        return false;
    }

    params->txPhy = this;
    params->txAntenna = DynamicCast<AntennaModel>(m_antenna);
    m_channel->StartTx(params);
    return true;
}

void
EmtcSpectrumPhy::StartRx(Ptr<SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this << params);
    auto emtcParams = DynamicCast<EmtcSpectrumSignalParameters>(params);
    if (!emtcParams || !emtcParams->psd || !m_noisePsd)
    {
        return;
    }

    Ptr<SpectrumValue> rxPsd = Copy<SpectrumValue>(emtcParams->psd);
    double totalExtraLossDb = m_extraRxLossDb + std::max(0.0, emtcParams->extraPathlossDb);
    if (totalExtraLossDb > 0.0)
    {
        double linearAtten = EmtcCommon::DbToLinear(totalExtraLossDb);
        *rxPsd /= linearAtten;
    }

    const Time now = Simulator::Now();
    uint64_t sigId = m_nextSignalId++;
    ActiveRxSignal entry;
    entry.id = sigId;
    entry.params = emtcParams;
    entry.rxPsd = rxPsd;
    entry.startTime = now;
    entry.endTime = now + emtcParams->duration;
    entry.endEvent = Simulator::Schedule(emtcParams->duration, &EmtcSpectrumPhy::EndRx, this, sigId);
    m_activeRxSignals.emplace(sigId, std::move(entry));
}

void
EmtcSpectrumPhy::EndRx(uint64_t signalId)
{
    auto it = m_activeRxSignals.find(signalId);
    if (it == m_activeRxSignals.end())
    {
        return;
    }

    ActiveRxSignal current = std::move(it->second);
    m_activeRxSignals.erase(it);

    // Sum co-channel interference from any other concurrently active signals on overlapping PRBs.
    Ptr<SpectrumValue> interferencePsd = Create<SpectrumValue>(m_rxModel);
    for (const auto& kv : m_activeRxSignals)
    {
        const auto& other = kv.second;
        if (!other.rxPsd || !other.params)
        {
            continue;
        }
        // Only treat signals on the same SpectrumModel from different transmitters as interference.
        if (other.rxPsd->GetSpectrumModelUid() == m_rxModel->GetUid() &&
            other.params->txPhy != current.params->txPhy)
        {
            *interferencePsd += *other.rxPsd;
        }
    }

    double rawSinrLinear = EmtcSpectrumValueHelper::ComputeAverageSinrLinear(
        current.rxPsd,
        m_noisePsd,
        interferencePsd,
        current.params->activePrbs);
    double rxPowerDbm =
        EmtcSpectrumValueHelper::ComputeRxPowerDbm(current.rxPsd, current.params->activePrbs);

    if (!m_rxEndCb.IsNull())
    {
        m_rxEndCb(current.params, rawSinrLinear, rxPowerDbm);
    }
}

void
EmtcSpectrumPhy::SetRxEndCallback(RxEndCallback cb)
{
    m_rxEndCb = cb;
}

void
EmtcSpectrumPhy::SetExtraRxLossDb(double lossDb)
{
    m_extraRxLossDb = std::max(0.0, lossDb);
}

double
EmtcSpectrumPhy::GetExtraRxLossDb() const
{
    return m_extraRxLossDb;
}

std::vector<EmtcSpectrumPhy::ActiveRxSignalInfo>
EmtcSpectrumPhy::GetActiveRxSignals() const
{
    std::vector<ActiveRxSignalInfo> result;
    result.reserve(m_activeRxSignals.size());
    for (const auto& kv : m_activeRxSignals)
    {
        result.push_back(ActiveRxSignalInfo{kv.second.params, kv.second.startTime, kv.second.endTime});
    }
    return result;
}

} // namespace ns3
