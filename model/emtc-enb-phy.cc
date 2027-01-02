/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-enb-phy.h"

#include "emtc-spectrum-value-helper.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <array>
#include <set>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcEnbPhy");

NS_OBJECT_ENSURE_REGISTERED(EmtcEnbPhy);

namespace
{

/**
 * @brief Quantize a requested SIB1-BR / Rel-17 SIB31-NTN repetition count to the
 *        3GPP TS 36.213 Sec. 7.1.7.2.7 valid set {4, 8, 16}.
 *
 * @param requested Desired broadcast repetition count.
 * @return Valid SIB1-BR repetition count in {4, 8, 16}.
 */
uint16_t
QuantizeSib1BrRepetitions(uint16_t requested)
{
    constexpr std::array<uint16_t, 3> kValidReps = {4, 8, 16};
    for (uint16_t r : kValidReps)
    {
        if (r >= requested)
        {
            return r;
        }
    }
    return 16;
}

/**
 * @brief Resolve the UE category tag for a downlink scheduling grant.
 *
 * Propagates EmtcSchedulingGrant::ueCategory directly so 1-narrowband Cat-M2 allocations
 * retain Cat-M2 per 3GPP TS 36.213 Sec. 7.1.7.1 and TS 36.306 Sec. 4.1, keeps common RA-RNTI
 * RAR on Cat-M1, and preserves Cat-M2 labeling for legacy wideband grants that do not explicitly
 * set ueCategory.
 *
 * @param grant Downlink scheduling grant.
 * @return Effective UE category for the downlink signal.
 */
EmtcUeCategory
ResolveGrantUeCategory(const EmtcSchedulingGrant& grant)
{
    if (grant.isRar)
    {
        return EmtcUeCategory::CAT_M1;
    }
    if (grant.ueCategory == EmtcUeCategory::CAT_M2 || grant.numNarrowbands > 1 ||
        grant.numPrbs > EMTC_PRBS_PER_NARROWBAND)
    {
        return EmtcUeCategory::CAT_M2;
    }
    return EmtcUeCategory::CAT_M1;
}

} // namespace

TypeId
EmtcEnbPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcEnbPhy")
            .SetParent<EmtcPhy>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcEnbPhy>()
            .AddAttribute("SibBroadcastInterval",
                          "Periodicity of SIB1-BR and SIB31 NTN system information broadcast",
                          TimeValue(MilliSeconds(80)),
                          MakeTimeAccessor(&EmtcEnbPhy::SetSibBroadcastInterval,
                                           &EmtcEnbPhy::GetSibBroadcastInterval),
                          MakeTimeChecker(MilliSeconds(10)))
            .AddAttribute("SibBroadcastRepetitions",
                          "Number of repetitions per SIB1-BR and SIB31 NTN broadcast bundle "
                          "(quantized to 3GPP TS 36.213 Sec. 7.1.7.2.7 valid set: {4, 8, 16})",
                          UintegerValue(16),
                          MakeUintegerAccessor(&EmtcEnbPhy::SetSibBroadcastRepetitions,
                                               &EmtcEnbPhy::GetSibBroadcastRepetitions),
                          MakeUintegerChecker<uint16_t>())
            .AddTraceSource(
                "UlPhyRx",
                "UL PUSCH decoding result (cellId, rnti, mcs, reps, combinedSinrDb, bler, ok)",
                MakeTraceSourceAccessor(&EmtcEnbPhy::m_ulPhyRxTrace),
                "ns3::TracedCallback::Uint16Uint16Uint8Uint16DoubleDoubleBool");
    return tid;
}

EmtcEnbPhy::EmtcEnbPhy()
{
    NS_LOG_FUNCTION(this);
    m_txPowerDbm = 43.0;
    m_noiseFigureDb = 5.0;
    m_rachCeConfigs = EmtcCommon::GetDefaultRachCeConfigs(false);
}

EmtcEnbPhy::~EmtcEnbPhy()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcEnbPhy::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_ulSpectrumPhy)
    {
        m_ulSpectrumPhy->SetRxEndCallback(MakeCallback(&EmtcEnbPhy::HandleUlSpectrumRxEnd, this));
    }
    ConfigureCarrier(m_dlCarrierFreqHz, m_ulCarrierFreqHz, m_systemPrbs);
    Start();
    EmtcPhy::DoInitialize();
}

void
EmtcEnbPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    Stop();
    for (auto& kv : m_prachFinalizeEvents)
    {
        kv.second.Cancel();
    }
    m_prachFinalizeEvents.clear();
    m_prachOccasions.clear();
    m_ulAccumulators.clear();
    m_ueUlHarqMap.clear();
    m_activeSibWindows.clear();
    m_subframeCb.Nullify();
    m_ulDataRxCb.Nullify();
    m_ulDataRxWithSfCb.Nullify();
    m_ulCtrlRxCb.Nullify();
    m_sibBroadcastCb.Nullify();
    EmtcPhy::DoDispose();
}

void
EmtcEnbPhy::Start()
{
    if (m_running)
    {
        return;
    }
    m_running = true;
    m_currentAbsSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    m_subframeEvent = Simulator::ScheduleNow(&EmtcEnbPhy::SubframeTick, this);
}

void
EmtcEnbPhy::Stop()
{
    m_running = false;
    m_subframeEvent.Cancel();
}

bool
EmtcEnbPhy::IsRunning() const
{
    return m_running;
}

uint64_t
EmtcEnbPhy::GetCurrentAbsSubframe() const
{
    return m_currentAbsSf;
}

void
EmtcEnbPhy::SetRachCeConfigs(const std::vector<EmtcRachCeLevelConfig>& rachConfigs)
{
    m_rachCeConfigs = rachConfigs;
}

void
EmtcEnbPhy::SetSib31Config(const EmtcNtnSib31Config& sib31)
{
    m_sib31 = sib31;
}

const EmtcNtnSib31Config&
EmtcEnbPhy::GetSib31Config() const
{
    return m_sib31;
}

void
EmtcEnbPhy::SetSibBroadcastInterval(Time interval)
{
    m_sibBroadcastInterval = interval;
}

Time
EmtcEnbPhy::GetSibBroadcastInterval() const
{
    return m_sibBroadcastInterval;
}

uint64_t
EmtcEnbPhy::GetEffectiveSibBroadcastIntervalSubframes() const
{
    const uint64_t reps = static_cast<uint64_t>(QuantizeSib1BrRepetitions(m_sibBroadcastRepetitions));
    const int64_t configuredMs = m_sibBroadcastInterval.GetMilliSeconds();
    const uint64_t configuredSf = (configuredMs > 0) ? static_cast<uint64_t>(configuredMs) : 0;
    return std::max<uint64_t>({10, reps, configuredSf});
}

uint64_t
EmtcEnbPhy::GetNextPeriodicSibBroadcastSubframe() const
{
    const uint64_t sibIntervalSf = GetEffectiveSibBroadcastIntervalSubframes();
    if (!m_hasPeriodicSibBroadcast)
    {
        return (m_currentAbsSf == 0) ? 0 : sibIntervalSf;
    }
    return std::max(m_lastSibBroadcastSf + sibIntervalSf, m_lastSibBroadcastEndSf + 1);
}

const std::vector<std::pair<uint64_t, uint64_t>>&
EmtcEnbPhy::GetActiveSibBroadcastWindows() const
{
    return m_activeSibWindows;
}

void
EmtcEnbPhy::SetSibBroadcastRepetitions(uint16_t repetitions)
{
    m_sibBroadcastRepetitions = QuantizeSib1BrRepetitions(repetitions);
}

uint16_t
EmtcEnbPhy::GetSibBroadcastRepetitions() const
{
    return m_sibBroadcastRepetitions;
}

void
EmtcEnbPhy::SubframeTick()
{
    if (!m_running)
    {
        return;
    }

    m_currentAbsSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    m_activeSibWindows.erase(
        std::remove_if(m_activeSibWindows.begin(),
                       m_activeSibWindows.end(),
                       [this](const std::pair<uint64_t, uint64_t>& w) {
                           return w.second < m_currentAbsSf;
                       }),
        m_activeSibWindows.end());

    // Periodic SIB1-BR and SIB31 (NTN) broadcast.
    // Enforce interval >= max(10, reps) and wait past the prior periodic bundle's end subframe
    // so periodic DL_BROADCAST bundles never self-overlap on NB 0.
    const uint64_t nextPeriodicSf = GetNextPeriodicSibBroadcastSubframe();
    if ((!m_hasPeriodicSibBroadcast && m_currentAbsSf == 0) ||
        (m_currentAbsSf >= nextPeriodicSf &&
         (!m_hasPeriodicSibBroadcast || m_currentAbsSf > m_lastSibBroadcastEndSf)))
    {
        const uint16_t reps = QuantizeSib1BrRepetitions(m_sibBroadcastRepetitions);
        BroadcastSystemInfo();
        m_lastSibBroadcastSf = m_currentAbsSf;
        m_lastSibBroadcastEndSf = m_currentAbsSf + reps - 1;
        m_hasPeriodicSibBroadcast = true;
    }

    if (!m_subframeCb.IsNull())
    {
        m_subframeCb(m_currentAbsSf);
    }

    m_subframeEvent =
        Simulator::Schedule(MilliSeconds(EMTC_TTI_MS), &EmtcEnbPhy::SubframeTick, this);
}

void
EmtcEnbPhy::TransmitOnDlChannel(Ptr<EmtcSpectrumSignalParameters> params)
{
    if (!m_dlSpectrumPhy || !params)
    {
        return;
    }
    m_dlSpectrumPhy->StartTx(params);
}

Time
EmtcEnbPhy::GetEffectiveFeederLinkDelay() const
{
    if (m_ntnModel && m_ntnModel->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL &&
        m_ntnModel->GetPayloadType() == EmtcNtnPayloadType::TRANSPARENT)
    {
        return m_ntnModel->GetFeederLinkDelay();
    }
    return Seconds(0.0);
}

void
EmtcEnbPhy::BroadcastSystemInfo()
{
    if (!m_dlSpectrumPhy)
    {
        return;
    }

    // Refresh SIB31 ephemeris if NTN model and satellite mobility are attached.
    if (m_ntnModel && m_ntnModel->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL &&
        m_dlSpectrumPhy->GetMobility())
    {
        Vector refPt = m_sib31.referencePointEcef;
        if (refPt.GetLength() < 1.0)
        {
            // Default reference point: nadir on Earth surface below satellite.
            Vector satPos = EmtcNtnModel::GetEcefPosition(m_dlSpectrumPhy->GetMobility());
            double len = satPos.GetLength();
            if (len > 1.0)
            {
                double earthR = 6371000.0;
                refPt = Vector(satPos.x * earthR / len,
                               satPos.y * earthR / len,
                               satPos.z * earthR / len);
            }
        }
        m_sib31 = m_ntnModel->BuildSib31Config(m_dlSpectrumPhy->GetMobility(),
                                               refPt,
                                               m_dlCarrierFreqHz);
    }

    auto sib1 = Create<EmtcSib1BrMessage>();
    sib1->cellId = m_cellId;
    sib1->systemPrbs = m_systemPrbs;
    sib1->carrierFreqHz = m_dlCarrierFreqHz;
    sib1->enbTxPowerDbm = m_txPowerDbm;
    sib1->rachCeLevels = m_rachCeConfigs;

    auto sib31Msg = Create<EmtcSib31NtnMessage>();
    sib31Msg->cellId = m_cellId;
    sib31Msg->ntnInfo = m_sib31;

    // Broadcast on center narrowband 0 (6 PRBs) using 3GPP TS 36.213 Sec. 7.1.7.2.7
    // SIB1-BR / Rel-17 SIB31-NTN repetitions ({4, 8, 16}) so CE Mode B UEs can soft-combine.
    const uint16_t reps = QuantizeSib1BrRepetitions(m_sibBroadcastRepetitions);
    const uint64_t logicalSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    const uint64_t endSf = logicalSf + reps - 1;
    m_activeSibWindows.erase(
        std::remove_if(m_activeSibWindows.begin(),
                       m_activeSibWindows.end(),
                       [logicalSf](const std::pair<uint64_t, uint64_t>& w) {
                           return w.second < logicalSf;
                       }),
        m_activeSibWindows.end());
    m_activeSibWindows.emplace_back(logicalSf, endSf);
    if (!m_sibBroadcastCb.IsNull())
    {
        m_sibBroadcastCb(logicalSf, reps);
    }
    const uint16_t tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                      EMTC_PRBS_PER_NARROWBAND,
                                                      EmtcUeCategory::CAT_M1,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcDirection::DOWNLINK);
    const std::vector<uint16_t> prbs =
        EmtcCommon::GetAllocatedPrbs(0, 1, EMTC_PRBS_PER_NARROWBAND, m_systemPrbs);
    const Time feederDelay = GetEffectiveFeederLinkDelay();

    for (uint16_t r = 0; r < reps; ++r)
    {
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::DL_BROADCAST;
        sig->cellId = m_cellId;
        sig->rnti = 0;
        sig->narrowbandIndex = 0;
        sig->activePrbs = prbs;
        sig->mcs = 0;
        sig->tbsBytes = tbsBytes;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->isHopSubframe = false;
        sig->ceMode = EmtcCeMode::CE_MODE_A;
        sig->ueCategory = EmtcUeCategory::CAT_M1;
        sig->logicalSubframe = logicalSf;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(m_dlCarrierFreqHz,
                                                                           m_systemPrbs,
                                                                           m_txPowerDbm,
                                                                           prbs);
        if (r == reps - 1)
        {
            sig->ctrlMsgList.push_back(sib1);
            sig->ctrlMsgList.push_back(sib31Msg);
        }

        const Time txTimeOffset = MilliSeconds(r) + feederDelay;
        if (txTimeOffset.IsStrictlyPositive())
        {
            Simulator::Schedule(txTimeOffset, &EmtcEnbPhy::TransmitOnDlChannel, this, sig);
        }
        else
        {
            TransmitOnDlChannel(sig);
        }
    }
}

void
EmtcEnbPhy::SendMpdcchDci(Ptr<EmtcMpdcchDciMessage> dci)
{
    if (!m_dlSpectrumPhy || !dci)
    {
        return;
    }

    const auto& grant = dci->grant;
    uint16_t reps = std::max<uint16_t>(1, grant.mpdcchRepetitions);
    uint8_t numNbs = GetNumNarrowbands();
    Time feederDelay = GetEffectiveFeederLinkDelay();
    // 3GPP TS 36.213 Sec. 9.1.5: transmit MPDCCH on its reserved DL narrowband,
    // independent of the UL PUSCH narrowband carried in UL grants.
    uint8_t mpdcchBaseNb = grant.mpdcchStartNarrowband.value_or(grant.startNarrowband);
    uint8_t prevNb = mpdcchBaseNb;

    for (uint16_t r = 0; r < reps; ++r)
    {
        uint64_t targetSf = grant.mpdcchStartAbsSf + r;
        uint64_t delaySf = (targetSf > m_currentAbsSf) ? (targetSf - m_currentAbsSf) : 0;
        uint8_t nb = EmtcCommon::ComputeHoppedNarrowband(mpdcchBaseNb,
                                                         r,
                                                         numNbs,
                                                         grant.hopIntervalSubframes,
                                                         grant.hopOffsetNbs,
                                                         grant.freqHoppingEnabled);
        bool hopped = (r > 0 && nb != prevNb);
        prevNb = nb;

        std::vector<uint16_t> prbs =
            EmtcCommon::GetAllocatedPrbs(nb, 1, EMTC_PRBS_PER_NARROWBAND, m_systemPrbs);

        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::DL_MPDCCH;
        sig->cellId = m_cellId;
        sig->rnti = grant.isRar ? 0 : grant.rnti;
        sig->narrowbandIndex = nb;
        sig->activePrbs = prbs;
        sig->harqProcessId = grant.harqProcessId;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->isHopSubframe = hopped;
        sig->isRar = grant.isRar;
        sig->ceMode = grant.ceMode;
        sig->ueCategory = ResolveGrantUeCategory(grant);
        sig->logicalSubframe = grant.mpdcchStartAbsSf;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(m_dlCarrierFreqHz,
                                                                           m_systemPrbs,
                                                                           m_txPowerDbm,
                                                                           prbs);
        if (r == reps - 1)
        {
            sig->ctrlMsgList.push_back(dci);
        }

        Time txTimeOffset = MilliSeconds(delaySf) + feederDelay;
        if (txTimeOffset.IsStrictlyPositive())
        {
            Simulator::Schedule(txTimeOffset, &EmtcEnbPhy::TransmitOnDlChannel, this, sig);
        }
        else
        {
            TransmitOnDlChannel(sig);
        }
    }
}

void
EmtcEnbPhy::SendDlData(const EmtcSchedulingGrant& grant,
                       Ptr<PacketBurst> burst,
                       const std::list<Ptr<EmtcControlMessage>>& ctrlMsgs)
{
    if (!m_dlSpectrumPhy)
    {
        return;
    }

    uint16_t reps = std::max<uint16_t>(1, grant.dataRepetitions);
    uint8_t numSystemNbs = GetNumNarrowbands();
    const EmtcUeCategory grantCat = ResolveGrantUeCategory(grant);
    const uint8_t maxAllowedNbs = EmtcCommon::GetMaxNarrowbands(grantCat, grant.ceMode);
    const uint8_t allocNbs = std::clamp<uint8_t>(grant.numNarrowbands, 1, maxAllowedNbs);
    const uint8_t allocPrbs =
        std::min<uint8_t>(grant.numPrbs, static_cast<uint8_t>(allocNbs * EMTC_PRBS_PER_NARROWBAND));
    Time feederDelay = GetEffectiveFeederLinkDelay();
    uint8_t prevNb = grant.startNarrowband;

    for (uint16_t r = 0; r < reps; ++r)
    {
        uint64_t targetSf = grant.dataStartAbsSf + r;
        uint64_t delaySf = (targetSf > m_currentAbsSf) ? (targetSf - m_currentAbsSf) : 0;
        uint8_t nb = EmtcCommon::ComputeHoppedNarrowband(grant.startNarrowband,
                                                         r,
                                                         numSystemNbs,
                                                         grant.hopIntervalSubframes,
                                                         grant.hopOffsetNbs,
                                                         grant.freqHoppingEnabled);
        bool hopped = (r > 0 && nb != prevNb);
        prevNb = nb;

        std::vector<uint16_t> prbs =
            EmtcCommon::GetAllocatedPrbs(nb, allocNbs, allocPrbs, m_systemPrbs);

        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::DL_PDSCH;
        sig->cellId = m_cellId;
        sig->rnti = grant.isRar ? 0 : grant.rnti;
        sig->narrowbandIndex = nb;
        sig->activePrbs = prbs;
        sig->harqProcessId = grant.harqProcessId;
        sig->ndi = grant.ndi;
        sig->mcs = grant.mcs;
        sig->tbsBytes = grant.tbsBytes;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->isHopSubframe = hopped;
        sig->isRar = grant.isRar;
        sig->ceMode = grant.ceMode;
        sig->ueCategory = grantCat;
        sig->logicalSubframe = grant.dataStartAbsSf;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(m_dlCarrierFreqHz,
                                                                           m_systemPrbs,
                                                                           m_txPowerDbm,
                                                                           prbs);
        if (r == reps - 1)
        {
            if (burst)
            {
                sig->packetBurst = burst->Copy();
            }
            sig->ctrlMsgList = ctrlMsgs;
        }

        Time txTimeOffset = MilliSeconds(delaySf) + feederDelay;
        if (txTimeOffset.IsStrictlyPositive())
        {
            Simulator::Schedule(txTimeOffset, &EmtcEnbPhy::TransmitOnDlChannel, this, sig);
        }
        else
        {
            TransmitOnDlChannel(sig);
        }
    }
}

void
EmtcEnbPhy::SendDlControl(uint16_t rnti, Ptr<EmtcControlMessage> msg, uint16_t repetitions)
{
    if (!m_dlSpectrumPhy || !msg)
    {
        return;
    }

    // Transmit standalone non-HARQ DL control (TA Command, Paging) on DL_CONTROL (3GPP TS 36.321).
    uint16_t reps = std::max<uint16_t>(1, repetitions);
    Time feederDelay = GetEffectiveFeederLinkDelay();
    std::vector<uint16_t> prbs =
        EmtcCommon::GetAllocatedPrbs(0, 1, EMTC_PRBS_PER_NARROWBAND, m_systemPrbs);
    const uint64_t logicalSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    const uint16_t tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                      EMTC_PRBS_PER_NARROWBAND,
                                                      EmtcUeCategory::CAT_M1,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcDirection::DOWNLINK);

    for (uint16_t r = 0; r < reps; ++r)
    {
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::DL_CONTROL;
        sig->cellId = m_cellId;
        sig->rnti = rnti;
        sig->narrowbandIndex = 0;
        sig->activePrbs = prbs;
        sig->mcs = 0;
        sig->tbsBytes = tbsBytes;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->ceMode = EmtcCeMode::CE_MODE_A;
        sig->ueCategory = EmtcUeCategory::CAT_M1;
        sig->logicalSubframe = logicalSf;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(m_dlCarrierFreqHz,
                                                                           m_systemPrbs,
                                                                           m_txPowerDbm,
                                                                           prbs);
        if (r == reps - 1)
        {
            sig->ctrlMsgList.push_back(msg);
        }

        Time txTimeOffset = MilliSeconds(r) + feederDelay;
        if (txTimeOffset.IsStrictlyPositive())
        {
            Simulator::Schedule(txTimeOffset, &EmtcEnbPhy::TransmitOnDlChannel, this, sig);
        }
        else
        {
            TransmitOnDlChannel(sig);
        }
    }
}

void
EmtcEnbPhy::RegisterUeUlHarq(uint16_t rnti, Ptr<EmtcHarqEntity> harqEntity)
{
    m_ueUlHarqMap[rnti] = harqEntity;
}

void
EmtcEnbPhy::UnregisterUeUlHarq(uint16_t rnti)
{
    m_ueUlHarqMap.erase(rnti);
}

void
EmtcEnbPhy::SetSubframeIndicationCallback(SubframeIndicationCallback cb)
{
    m_subframeCb = cb;
}

void
EmtcEnbPhy::SetUlDataRxCallback(UlDataRxCallback cb)
{
    m_ulDataRxCb = cb;
    m_ulDataRxWithSfCb.Nullify();
}

void
EmtcEnbPhy::SetUlDataRxWithSubframeCallback(UlDataRxWithSubframeCallback cb)
{
    m_ulDataRxWithSfCb = cb;
    m_ulDataRxCb.Nullify();
}

void
EmtcEnbPhy::SetUlCtrlRxCallback(UlCtrlRxCallback cb)
{
    m_ulCtrlRxCb = cb;
}

void
EmtcEnbPhy::SetSibBroadcastCallback(SibBroadcastCallback cb)
{
    m_sibBroadcastCb = cb;
}

uint64_t
EmtcEnbPhy::GetPrachCollisionCount() const
{
    return m_prachCollisions;
}

void
EmtcEnbPhy::HandleUlSpectrumRxEnd(Ptr<const EmtcSpectrumSignalParameters> params,
                                  double rawSinrLinear,
                                  double rxPowerDbm)
{
    if (!params || params->cellId != m_cellId)
    {
        return;
    }

    Time feederDelay = GetEffectiveFeederLinkDelay();
    if (feederDelay.IsStrictlyPositive())
    {
        Simulator::Schedule(feederDelay,
                            &EmtcEnbPhy::ProcessUlRxAfterFeeder,
                            this,
                            params,
                            rawSinrLinear,
                            rxPowerDbm);
    }
    else
    {
        ProcessUlRxAfterFeeder(params, rawSinrLinear, rxPowerDbm);
    }
}

void
EmtcEnbPhy::ProcessUlRxAfterFeeder(Ptr<const EmtcSpectrumSignalParameters> params,
                                   double rawSinrLinear,
                                   double rxPowerDbm)
{
    double effSinrLinear =
        m_errorModel->ComputeSubframeEffectiveSinr(rawSinrLinear,
                                                   params->isHopSubframe,
                                                   params->residualFreqOffsetHz,
                                                   params->residualTimingOffsetUs);

    // Case 1: PRACH preamble reception (supports repetition combining + collision detection).
    if (params->signalType == EmtcSignalType::UL_PRACH)
    {
        Ptr<EmtcRachPreambleMessage> prachMsg;
        for (const auto& m : params->ctrlMsgList)
        {
            if (m && m->GetMessageType() == EmtcControlMessage::MessageType::RACH_PREAMBLE)
            {
                prachMsg = DynamicCast<EmtcRachPreambleMessage>(m);
                break;
            }
        }
        if (!prachMsg)
        {
            return;
        }

        PrachKey key{prachMsg->startAbsSf, prachMsg->preambleId};
        auto& entries = m_prachOccasions[key];

        // Find or add entry for this UE's IMSI.
        PrachOccasionEntry* ueEntry = nullptr;
        for (auto& e : entries)
        {
            if (e.imsi == prachMsg->imsi)
            {
                ueEntry = &e;
                break;
            }
        }
        if (!ueEntry)
        {
            PrachOccasionEntry newEntry;
            newEntry.imsi = prachMsg->imsi;
            newEntry.msg = prachMsg;
            entries.push_back(std::move(newEntry));
            ueEntry = &entries.back();
        }
        ueEntry->subframeSinrs.push_back(effSinrLinear);

        if (entries.size() > 1)
        {
            for (auto& e : entries)
            {
                e.collided = true;
            }
        }

        if (params->repetitionIndex + 1 >= params->totalRepetitions)
        {
            // Give a tiny window (2 ms) for other UEs in the same occasion with slightly different
            // propagation delays to arrive before finalizing collision detection.
            auto evIt = m_prachFinalizeEvents.find(key);
            if (evIt == m_prachFinalizeEvents.end())
            {
                m_prachFinalizeEvents[key] = Simulator::Schedule(
                    MilliSeconds(2),
                    &EmtcEnbPhy::FinalizePrachOccasion,
                    this,
                    key.first,
                    key.second);
            }
        }
        return;
    }

    // Case 2: UL PUCCH (HARQ ACK/NACK, BSR, CQI) or UL PUSCH (data + Msg3).
    UlAccKey key{params->rnti,
                 static_cast<uint8_t>(params->signalType),
                 params->harqProcessId,
                 params->logicalSubframe};

    auto& acc = m_ulAccumulators[key];
    acc.rnti = params->rnti;
    acc.harqProcessId = params->harqProcessId;
    acc.ndi = params->ndi;
    acc.mcs = params->mcs;
    acc.tbsBytes = params->tbsBytes;
    acc.numPrbs = static_cast<uint8_t>(params->activePrbs.size());
    acc.totalRepetitions = params->totalRepetitions;
    acc.logicalSubframe = params->logicalSubframe;
    acc.ceMode = params->ceMode;
    acc.ueCategory = params->ueCategory;
    acc.subframeSinrs.push_back(effSinrLinear);

    if (params->packetBurst)
    {
        acc.packetBurst = params->packetBurst->Copy();
    }
    if (!params->ctrlMsgList.empty())
    {
        acc.ctrlMsgs = params->ctrlMsgList;
    }

    if (params->repetitionIndex + 1 < params->totalRepetitions)
    {
        return;
    }

    // Final repetition arrived: combine across repetitions and decode.
    UlRepAccumulator completed = std::move(acc);
    m_ulAccumulators.erase(key);

    if (params->signalType == EmtcSignalType::UL_PUCCH)
    {
        double combinedSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
        double bler = m_errorModel->ComputeControlBler(combinedSinr, completed.ceMode);
        bool ok = m_errorModel->IsDecodedSuccessfully(bler);
        if (ok && !m_ulCtrlRxCb.IsNull())
        {
            double combinedSinrDb = EmtcCommon::LinearToDb(combinedSinr);
            for (const auto& msg : completed.ctrlMsgs)
            {
                m_ulCtrlRxCb(msg, combinedSinrDb);
            }
        }
        return;
    }

    // UL PUSCH decoding (with HARQ soft-buffer combining only for eligible Mode A occasions).
    double bundleSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
    double totalCombinedSinr = bundleSinr;
    uint8_t retxCount = 0;

    auto harqIt = m_ueUlHarqMap.find(completed.rnti);
    const bool useHarqSoftBuffer =
        (harqIt != m_ueUlHarqMap.end() && harqIt->second &&
         completed.harqProcessId < harqIt->second->GetNumProcesses() &&
         harqIt->second->ShouldUseUlRxSoftBuffer(completed.harqProcessId,
                                                 completed.logicalSubframe));
    if (useHarqSoftBuffer)
    {
        auto [comb, rc] = harqIt->second->UpdateRxSoftBuffer(completed.harqProcessId,
                                                             completed.ndi,
                                                             bundleSinr);
        totalCombinedSinr = comb;
        retxCount = rc;
        // Apply IR coding gain if configured.
        totalCombinedSinr = m_errorModel->CombineRepetitionSinr({}, totalCombinedSinr, retxCount);
    }

    double bler = m_errorModel->ComputeDataBler(totalCombinedSinr,
                                                completed.mcs,
                                                completed.tbsBytes,
                                                completed.ceMode,
                                                completed.ueCategory,
                                                EmtcDirection::UPLINK,
                                                completed.numPrbs);
    bool decodedOk = m_errorModel->IsDecodedSuccessfully(bler);
    double combinedSinrDb = EmtcCommon::LinearToDb(totalCombinedSinr);

    if (decodedOk && useHarqSoftBuffer)
    {
        harqIt->second->ClearRxSoftBuffer(completed.harqProcessId);
    }

    m_ulPhyRxTrace(m_cellId,
                   completed.rnti,
                   completed.mcs,
                   completed.totalRepetitions,
                   combinedSinrDb,
                   bler,
                   decodedOk);

    if (decodedOk && !completed.ctrlMsgs.empty() && !m_ulCtrlRxCb.IsNull())
    {
        for (const auto& msg : completed.ctrlMsgs)
        {
            m_ulCtrlRxCb(msg, combinedSinrDb);
        }
    }

    const double singleBundleSinrDb = EmtcCommon::LinearToDb(bundleSinr);
    if (!m_ulDataRxWithSfCb.IsNull())
    {
        m_ulDataRxWithSfCb(completed.rnti,
                           completed.harqProcessId,
                           decodedOk,
                           decodedOk ? completed.packetBurst : nullptr,
                           singleBundleSinrDb,
                           bler,
                           completed.totalRepetitions,
                           completed.logicalSubframe);
    }
    else if (!m_ulDataRxCb.IsNull())
    {
        m_ulDataRxCb(completed.rnti,
                     completed.harqProcessId,
                     decodedOk,
                     decodedOk ? completed.packetBurst : nullptr,
                     singleBundleSinrDb,
                     bler,
                     completed.totalRepetitions);
    }
    (void)rxPowerDbm;
}

void
EmtcEnbPhy::FinalizePrachOccasion(uint64_t startAbsSf, uint8_t preambleId)
{
    PrachKey key{startAbsSf, preambleId};
    m_prachFinalizeEvents.erase(key);

    auto it = m_prachOccasions.find(key);
    if (it == m_prachOccasions.end())
    {
        return;
    }

    auto entries = std::move(it->second);
    m_prachOccasions.erase(it);

    if (entries.size() > 1)
    {
        // Collision on the same PRACH occasion + preamble ID: neither preamble is cleanly resolved.
        ++m_prachCollisions;
        NS_LOG_INFO("PRACH collision detected at sf=" << startAbsSf
                                                      << " preamble="
                                                      << static_cast<uint32_t>(preambleId)
                                                      << " collidingUEs=" << entries.size());
        return;
    }

    const auto& entry = entries.front();
    double combinedSinr = m_errorModel->CombineRepetitionSinr(entry.subframeSinrs);
    double missProb = m_errorModel->ComputePrachMissProb(combinedSinr);
    bool detected = m_errorModel->IsDecodedSuccessfully(missProb);
    if (detected && !m_ulCtrlRxCb.IsNull())
    {
        m_ulCtrlRxCb(entry.msg, EmtcCommon::LinearToDb(combinedSinr));
    }
}

} // namespace ns3
