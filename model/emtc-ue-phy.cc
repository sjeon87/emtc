/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-ue-phy.h"

#include "emtc-spectrum-value-helper.h"

#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <array>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcUePhy");

NS_OBJECT_ENSURE_REGISTERED(EmtcUePhy);

namespace
{

/**
 * @brief Compute linear-power average per-RE RSRP (dBm) across repetition subframes
 *        per 3GPP TS 36.214 Sec. 5.1.1.
 *
 * @param rsrpSamples Per-subframe RSRP samples in dBm.
 * @param fallbackDbm Fallback value when @p rsrpSamples is empty.
 * @return Linear-averaged RSRP in dBm.
 */
double
ComputeAverageRsrpDbm(const std::vector<double>& rsrpSamples, double fallbackDbm)
{
    if (rsrpSamples.empty())
    {
        return fallbackDbm;
    }
    double sumRsrpWatts = 0.0;
    for (double sampleDbm : rsrpSamples)
    {
        if (sampleDbm > -200.0)
        {
            sumRsrpWatts += EmtcCommon::DbmToWatts(sampleDbm);
        }
    }
    return EmtcCommon::WattsToDbm(sumRsrpWatts / static_cast<double>(rsrpSamples.size()));
}

/**
 * @brief Compute linear-averaged per-subframe effective DL SINR (dB) across repetition subframes
 *        per 3GPP TS 36.213 Sec. 7.2.
 *
 * @param subframeSinrsLinear Per-subframe effective SINR samples (linear ratio).
 * @param fallbackDb Fallback SINR in dB when @p subframeSinrsLinear is empty or non-positive.
 * @return Linear-averaged per-subframe effective SINR in dB.
 */
double
ComputeAveragePerSubframeSinrDb(const std::vector<double>& subframeSinrsLinear, double fallbackDb)
{
    if (subframeSinrsLinear.empty())
    {
        return fallbackDb;
    }
    double sumLinear = 0.0;
    for (double sampleLinear : subframeSinrsLinear)
    {
        if (sampleLinear > 0.0)
        {
            sumLinear += sampleLinear;
        }
    }
    if (sumLinear <= 0.0)
    {
        return fallbackDb;
    }
    return EmtcCommon::LinearToDb(sumLinear / static_cast<double>(subframeSinrsLinear.size()));
}

/**
 * @brief Quantize a requested UL PUCCH repetition count to the valid 3GPP TS 36.213
 *        Sec. 10.1.2.2.1 / TS 36.331 Sec. 6.3.2 set ({1, 2, 4, 8} for CE Mode A;
 *        {4, 8, 16, 32} for CE Mode B).
 *
 * @param requested Desired PUCCH repetition count.
 * @param ceMode Active CE mode (CE Mode A or CE Mode B).
 * @return Valid 3GPP PUCCH repetition count.
 */
uint16_t
QuantizePucchRepetitions(uint16_t requested, EmtcCeMode ceMode)
{
    if (ceMode == EmtcCeMode::CE_MODE_B)
    {
        constexpr std::array<uint16_t, 4> kModeBPucchReps = {4, 8, 16, 32};
        for (uint16_t r : kModeBPucchReps)
        {
            if (r >= requested)
            {
                return r;
            }
        }
        return 32;
    }

    constexpr std::array<uint16_t, 4> kModeAPucchReps = {1, 2, 4, 8};
    for (uint16_t r : kModeAPucchReps)
    {
        if (r >= requested)
        {
            return r;
        }
    }
    return 8;
}

/**
 * @brief Compute the expiration timestamp for an incomplete DL repetition bundle.
 *
 * Allows remaining consecutive repetition subframes plus one subframe of propagation-drift
 * tolerance before pruning an incomplete bundle.
 *
 * @param rxEndTime End time of the current repetition subframe reception.
 * @param params Received DL spectrum signal parameters.
 * @return Absolute simulation time after which the accumulator is considered expired.
 */
Time
ComputeDlBundleExpiry(Time rxEndTime, const EmtcSpectrumSignalParameters& params)
{
    const uint16_t remainingReps =
        (params.repetitionIndex + 1 < params.totalRepetitions)
            ? static_cast<uint16_t>(params.totalRepetitions - 1 - params.repetitionIndex)
            : 0;
    const Time stepDuration =
        params.duration.IsStrictlyPositive() ? params.duration : MilliSeconds(EMTC_TTI_MS);
    return rxEndTime + stepDuration * static_cast<int64_t>(remainingReps) +
           MilliSeconds(EMTC_TTI_MS);
}

/**
 * @brief Build the DL repetition accumulator key for a received spectrum signal.
 *
 * Isolates concurrent RA-RNTI (rnti=0, isRar=true) RAR MPDCCH and PDSCH bundles across distinct
 * narrowbands at identical logical subframes per 3GPP TS 36.321 Sec. 5.1.4 and TS 36.213
 * Sec. 9.1.5, while leaving unicast and broadcast keys narrowband-independent so frequency-hopped
 * repetitions accumulate into one bundle.
 *
 * @param params Received DL spectrum signal parameters.
 * @return Tuple key for m_dlAccumulators.
 */
std::tuple<uint8_t, uint16_t, uint8_t, uint64_t, bool, uint8_t>
MakeDlAccKey(const EmtcSpectrumSignalParameters& params)
{
    const uint8_t rarNb = params.isRar ? params.narrowbandIndex : 0;
    return std::tuple<uint8_t, uint16_t, uint8_t, uint64_t, bool, uint8_t>{
        static_cast<uint8_t>(params.signalType),
        params.rnti,
        params.harqProcessId,
        params.logicalSubframe,
        params.isRar,
        rarNb};
}

/**
 * @brief Determine whether a received DL spectrum signal is monitored by this UE.
 *
 * Per 3GPP TS 36.321 Sec. 5.1.4 and TS 36.213 Sec. 9.1.5:
 * - DL_BROADCAST (SIB1-BR / SIB31) is cell-wide broadcast monitored in all RRC states.
 * - RA-RNTI Msg2 RAR (isRar=true, rnti=0) is monitored only while m_rnti == 0 (WAIT_RAR),
 *   never after acquiring a T-C-RNTI (WAIT_MSG4) or C-RNTI (RRC_CONNECTED).
 * - Idle-mode Paging (DL_CONTROL, rnti=0) is monitored only while m_rnti == 0 (RRC_IDLE).
 * - Unicast DL_MPDCCH / DL_PDSCH / DL_CONTROL require an exact non-zero RNTI match.
 *
 * @param params Received DL spectrum signal parameters.
 * @param ueRnti Current UE RNTI (0 in IDLE/WAIT_RAR, non-zero in WAIT_MSG4/RRC_CONNECTED).
 * @return True if this UE monitors and should process @p params.
 */
bool
IsDlSignalForUe(const EmtcSpectrumSignalParameters& params, uint16_t ueRnti)
{
    if (params.signalType == EmtcSignalType::DL_BROADCAST)
    {
        return true;
    }
    if (params.isRar)
    {
        return (ueRnti == 0 && params.rnti == 0);
    }
    if (params.rnti == 0)
    {
        return (ueRnti == 0 && params.signalType == EmtcSignalType::DL_CONTROL);
    }
    return (params.rnti == ueRnti);
}

} // namespace

TypeId
EmtcUePhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcUePhy")
            .SetParent<EmtcPhy>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcUePhy>()
            .AddAttribute("UeCategory",
                          "eMTC UE category (CatM1 or CatM2)",
                          EnumValue(EmtcUeCategory::CAT_M1),
                          MakeEnumAccessor<EmtcUeCategory>(&EmtcUePhy::SetUeCategory,
                                                           &EmtcUePhy::GetUeCategory),
                          MakeEnumChecker(EmtcUeCategory::CAT_M1,
                                          "CatM1",
                                          EmtcUeCategory::CAT_M2,
                                          "CatM2"))
            .AddAttribute("DuplexMode",
                          "Duplex mode (HdFdd or FdFdd)",
                          EnumValue(EmtcDuplexMode::HD_FDD),
                          MakeEnumAccessor<EmtcDuplexMode>(&EmtcUePhy::SetDuplexMode,
                                                           &EmtcUePhy::GetDuplexMode),
                          MakeEnumChecker(EmtcDuplexMode::HD_FDD,
                                          "HdFdd",
                                          EmtcDuplexMode::FD_FDD,
                                          "FdFdd"))
            .AddAttribute("HdFddSwitchGuard",
                          "HD-FDD Type B TX/RX switching guard time",
                          TimeValue(MilliSeconds(1)),
                          MakeTimeAccessor(&EmtcUePhy::m_hdFddSwitchGuard),
                          MakeTimeChecker(Seconds(0.0)))
            .AddTraceSource(
                "DlPhyRx",
                "DL PDSCH decoding result (cellId, rnti, mcs, reps, combinedSinrDb, bler, ok)",
                MakeTraceSourceAccessor(&EmtcUePhy::m_dlPhyRxTrace),
                "ns3::TracedCallback::Uint16Uint16Uint8Uint16DoubleDoubleBool");
    return tid;
}

EmtcUePhy::EmtcUePhy()
{
    NS_LOG_FUNCTION(this);
    m_txPowerDbm = 23.0; // Power Class 3 (23 dBm) standard for eMTC UE
    m_noiseFigureDb = 7.0;
}

EmtcUePhy::~EmtcUePhy()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcUePhy::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_dlSpectrumPhy)
    {
        m_dlSpectrumPhy->SetRxEndCallback(MakeCallback(&EmtcUePhy::HandleDlSpectrumRxEnd, this));
    }
    ConfigureCarrier(m_dlCarrierFreqHz, m_ulCarrierFreqHz, m_systemPrbs);
    EmtcPhy::DoInitialize();
}

void
EmtcUePhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_t317ExpiryEvent.Cancel();
    CancelPendingUlTransmissions();
    m_ulTxWindows.clear();
    m_closedLoopTaUs = 0.0;
    ClearDlAccumulatorsAndGrants();
    if (m_powerModel)
    {
        m_powerModel->TraceDisconnectWithoutContext(
            "PowerStateChange",
            MakeCallback(&EmtcUePhy::OnPowerStateChange, this));
    }
    m_servingEnbMobility = nullptr;
    m_dlHarqEntity = nullptr;
    m_powerModel = nullptr;
    m_dlDataRxCb.Nullify();
    m_dlCtrlRxCb.Nullify();
    m_ntnSyncStatusCb.Nullify();
    EmtcPhy::DoDispose();
}

void
EmtcUePhy::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
}

uint64_t
EmtcUePhy::GetImsi() const
{
    return m_imsi;
}

void
EmtcUePhy::SetRnti(uint16_t rnti)
{
    if (rnti == 0)
    {
        // 3GPP TS 36.331 Sec. 5.3.8.3 & Sec. 5.3.11 / TS 36.321 Sec. 5.1.5:
        // RRC Release, RLF, or RACH reset clears all pending UL TX, TA, HARQ soft buffers,
        // DL grants, and DL repetition accumulators (including rnti=0 broadcast/RAR/paging),
        // even when m_rnti is already 0.
        CancelPendingUlTransmissions();
        m_closedLoopTaUs = 0.0;
        if (m_dlHarqEntity)
        {
            m_dlHarqEntity->ClearAllRxSoftBuffers();
        }
        ClearDlAccumulatorsAndGrants();
        m_rnti = 0;
        return;
    }

    if (rnti != m_rnti)
    {
        m_authorizedDlGrants.clear();
        // 3GPP TS 36.321 Sec. 5.1.4 & TS 36.213 Sec. 9.1.5: acquiring a T-C-RNTI or C-RNTI ends
        // RA-RNTI and idle Paging monitoring; clear pending RAR grants and non-broadcast
        // accumulators not matching the new RNTI while preserving in-progress DL_BROADCAST.
        m_authorizedRarGrants.clear();
        PruneExpiredDlAccumulators(Simulator::Now());
        for (auto it = m_dlAccumulators.begin(); it != m_dlAccumulators.end();)
        {
            const auto accSignalType = static_cast<EmtcSignalType>(std::get<0>(it->first));
            const uint16_t accRnti = std::get<1>(it->first);
            if (accSignalType != EmtcSignalType::DL_BROADCAST &&
                (accRnti != rnti || it->second.isRar))
            {
                it = m_dlAccumulators.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }
    m_rnti = rnti;
}

uint16_t
EmtcUePhy::GetRnti() const
{
    return m_rnti;
}

void
EmtcUePhy::SetUeCategory(EmtcUeCategory cat)
{
    m_ueCategory = cat;
}

EmtcUeCategory
EmtcUePhy::GetUeCategory() const
{
    return m_ueCategory;
}

void
EmtcUePhy::SetDuplexMode(EmtcDuplexMode mode)
{
    m_duplexMode = mode;
}

EmtcDuplexMode
EmtcUePhy::GetDuplexMode() const
{
    return m_duplexMode;
}

void
EmtcUePhy::SetServingEnbMobility(Ptr<MobilityModel> enbMobility)
{
    m_servingEnbMobility = enbMobility;
}

void
EmtcUePhy::SetDlHarqEntity(Ptr<EmtcHarqEntity> harqEntity)
{
    m_dlHarqEntity = harqEntity;
}

void
EmtcUePhy::SetPowerSavingModel(Ptr<EmtcPowerSavingModel> powerModel)
{
    if (m_powerModel == powerModel)
    {
        return;
    }
    if (m_powerModel)
    {
        m_powerModel->TraceDisconnectWithoutContext(
            "PowerStateChange",
            MakeCallback(&EmtcUePhy::OnPowerStateChange, this));
    }
    m_powerModel = powerModel;
    if (m_powerModel)
    {
        m_powerModel->TraceConnectWithoutContext(
            "PowerStateChange",
            MakeCallback(&EmtcUePhy::OnPowerStateChange, this));
        if (!m_powerModel->IsReachableForDl())
        {
            ClearDlAccumulatorsAndGrants();
        }
    }
}

void
EmtcUePhy::ApplySib31Config(const EmtcNtnSib31Config& sib31)
{
    NS_LOG_FUNCTION(this);
    m_t317ExpiryEvent.Cancel();

    if (!sib31.ntnEnabled)
    {
        m_sib31 = sib31;
        m_t317Expired = false;
        m_t317ExpiryTime = Seconds(0.0);
        return;
    }

    const Time now = Simulator::Now();
    // 3GPP TS 36.331 Sec. 5.2.2.25: T317 runs for ulSyncValidityDuration from epochTime-r17.
    const Time expiryTime = sib31.ephemerisEpoch + sib31.ulSyncValidityDuration;
    const bool wasSynced = m_sib31.ntnEnabled && !m_t317Expired;
    const bool prevVisible = m_lastVisible;

    m_sib31 = sib31;
    m_t317ExpiryTime = expiryTime;

    EmtcNtnLinkState link = GetCurrentNtnLinkState();
    m_lastVisible = link.isVisible;

    if (expiryTime <= now)
    {
        m_t317Expired = true;
        CancelPendingUlTransmissions();
        if (!m_lastVisible)
        {
            ClearDlAccumulatorsAndGrants();
        }
        if (wasSynced)
        {
            ++m_t317ExpiryCount;
        }
        if ((wasSynced || prevVisible != m_lastVisible) && !m_ntnSyncStatusCb.IsNull())
        {
            m_ntnSyncStatusCb(m_lastVisible, false);
        }
        return;
    }

    m_t317Expired = false;
    if (!m_lastVisible)
    {
        CancelPendingUlTransmissions();
        ClearDlAccumulatorsAndGrants();
    }
    m_t317ExpiryEvent = Simulator::Schedule(expiryTime - now, &EmtcUePhy::OnT317Expiry, this);

    if ((!wasSynced || prevVisible != m_lastVisible) && !m_ntnSyncStatusCb.IsNull())
    {
        m_ntnSyncStatusCb(m_lastVisible, m_lastVisible);
    }
}

const EmtcNtnSib31Config&
EmtcUePhy::GetSib31Config() const
{
    return m_sib31;
}

void
EmtcUePhy::ApplyClosedLoopTaAdjustment(double deltaTaUs)
{
    m_closedLoopTaUs += deltaTaUs;
}

double
EmtcUePhy::GetClosedLoopTaUs() const
{
    return m_closedLoopTaUs;
}

EmtcNtnLinkState
EmtcUePhy::GetCurrentNtnLinkState() const
{
    if (!m_ntnModel || !m_servingEnbMobility || !m_ulSpectrumPhy || !m_ulSpectrumPhy->GetMobility())
    {
        return EmtcNtnLinkState();
    }
    return m_ntnModel->ComputeLinkState(m_servingEnbMobility,
                                        m_ulSpectrumPhy->GetMobility(),
                                        m_ulCarrierFreqHz);
}

EmtcNtnPrecompResult
EmtcUePhy::GetLastPrecompResult() const
{
    return m_lastPrecomp;
}

bool
EmtcUePhy::IsUlSynchronized() const
{
    if (!m_sib31.ntnEnabled)
    {
        if (m_ntnModel && m_ntnModel->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL)
        {
            return false;
        }
        return true;
    }
    if (m_t317Expired)
    {
        return false;
    }
    EmtcNtnLinkState link = GetCurrentNtnLinkState();
    if (!link.isVisible)
    {
        return false;
    }
    return Simulator::Now() < m_t317ExpiryTime;
}

double
EmtcUePhy::GetLastRsrpDbm() const
{
    return m_lastRsrpDbm;
}

double
EmtcUePhy::GetLastSinrDb() const
{
    return m_lastSinrDb;
}

uint64_t
EmtcUePhy::GetNonCausalDropCount() const
{
    return m_nonCausalDrops;
}

uint64_t
EmtcUePhy::GetHdFddConflictDropCount() const
{
    return m_hdFddConflictDrops;
}

uint64_t
EmtcUePhy::GetT317ExpiryCount() const
{
    return m_t317ExpiryCount;
}

uint64_t
EmtcUePhy::GetUlResyncGapCount() const
{
    return m_ulResyncGapCount;
}

void
EmtcUePhy::SetDlDataRxCallback(DlDataRxCallback cb)
{
    m_dlDataRxCb = cb;
}

void
EmtcUePhy::SetDlCtrlRxCallback(DlCtrlRxCallback cb)
{
    m_dlCtrlRxCb = cb;
}

void
EmtcUePhy::SetNtnSyncStatusCallback(NtnSyncStatusCallback cb)
{
    m_ntnSyncStatusCb = cb;
}

bool
EmtcUePhy::CheckT317AndVisibility(EmtcNtnLinkState& outLinkState)
{
    outLinkState = GetCurrentNtnLinkState();
    if (!m_sib31.ntnEnabled)
    {
        if (m_ntnModel && m_ntnModel->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL)
        {
            return false;
        }
        return true;
    }

    if (!outLinkState.isVisible)
    {
        CancelPendingUlTransmissions();
        ClearDlAccumulatorsAndGrants();
        if (m_lastVisible)
        {
            m_lastVisible = false;
            if (!m_ntnSyncStatusCb.IsNull())
            {
                m_ntnSyncStatusCb(false, false);
            }
        }
        return false;
    }

    if (!m_lastVisible)
    {
        m_lastVisible = true;
        if (!m_ntnSyncStatusCb.IsNull())
        {
            m_ntnSyncStatusCb(true, !m_t317Expired && Simulator::Now() < m_t317ExpiryTime);
        }
    }

    if (m_t317Expired)
    {
        return false;
    }

    if (Simulator::Now() >= m_t317ExpiryTime)
    {
        m_t317ExpiryEvent.Cancel();
        OnT317Expiry();
        return false;
    }

    return true;
}

void
EmtcUePhy::OnT317Expiry()
{
    NS_LOG_FUNCTION(this);
    if (!m_sib31.ntnEnabled)
    {
        return;
    }

    m_t317Expired = true;
    ++m_t317ExpiryCount;
    CancelPendingUlTransmissions();

    EmtcNtnLinkState link = GetCurrentNtnLinkState();
    m_lastVisible = link.isVisible;

    NS_LOG_INFO("UE IMSI=" << m_imsi << " T317 expired at t=" << Simulator::Now().GetSeconds()
                           << "s; suspending UL transmissions until real OTA SIB31 is decoded");
    if (!m_ntnSyncStatusCb.IsNull())
    {
        m_ntnSyncStatusCb(m_lastVisible, false);
    }
}

void
EmtcUePhy::PruneStaleAuthorizedGrants(uint64_t currentLogicalSf)
{
    constexpr uint64_t kRetentionWindowSf = 200;
    if (currentLogicalSf <= kRetentionWindowSf)
    {
        return;
    }
    const uint64_t cutoffSf = currentLogicalSf - kRetentionWindowSf;
    for (auto it = m_authorizedDlGrants.begin(); it != m_authorizedDlGrants.end();)
    {
        const uint64_t endFromReps =
            it->second.grant.dataStartAbsSf +
            std::max<uint16_t>(1, it->second.grant.dataRepetitions) - 1;
        const uint64_t endSf = std::max(it->second.grant.dataEndAbsSf, endFromReps);
        if (endSf < cutoffSf)
        {
            it = m_authorizedDlGrants.erase(it);
        }
        else
        {
            ++it;
        }
    }
    for (auto it = m_authorizedRarGrants.begin(); it != m_authorizedRarGrants.end();)
    {
        if (it->first.first < cutoffSf)
        {
            it = m_authorizedRarGrants.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
EmtcUePhy::OnPowerStateChange(uint8_t /*oldState*/,
                              uint8_t newState,
                              double /*totalEnergyJoules*/)
{
    const auto state = static_cast<EmtcPowerState>(newState);
    if (state == EmtcPowerState::EDRX_SLEEP || state == EmtcPowerState::PSM_SLEEP)
    {
        ClearDlAccumulatorsAndGrants();
    }
}

void
EmtcUePhy::ClearDlAccumulatorsAndGrants()
{
    m_dlAccumulators.clear();
    m_authorizedDlGrants.clear();
    m_authorizedRarGrants.clear();
}

void
EmtcUePhy::PruneExpiredDlAccumulators(Time now)
{
    for (auto it = m_dlAccumulators.begin(); it != m_dlAccumulators.end();)
    {
        if (now >= it->second.expiryTime)
        {
            const auto signalType = static_cast<EmtcSignalType>(std::get<0>(it->first));
            const uint64_t logicalSf = std::get<3>(it->first);
            if (signalType == EmtcSignalType::DL_PDSCH)
            {
                if (it->second.isRar)
                {
                    AuthorizedRarGrantKey rarKey{logicalSf, it->second.narrowbandIndex};
                    auto rarIt = m_authorizedRarGrants.find(rarKey);
                    if (rarIt != m_authorizedRarGrants.end())
                    {
                        if (rarIt->second <= 1)
                        {
                            m_authorizedRarGrants.erase(rarIt);
                        }
                        else
                        {
                            --rarIt->second;
                        }
                    }
                }
                else
                {
                    m_authorizedDlGrants.erase(
                        AuthorizedDlGrantKey{it->second.harqProcessId, logicalSf});
                }
            }
            it = m_dlAccumulators.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
EmtcUePhy::PruneExpiredUlTxWindows(Time now)
{
    m_ulTxWindows.erase(
        std::remove_if(m_ulTxWindows.begin(),
                       m_ulTxWindows.end(),
                       [now](const UlTxWindow& w) { return w.end <= now; }),
        m_ulTxWindows.end());
}

void
EmtcUePhy::RecordUlTxWindow(Time now,
                            uint64_t bundleId,
                            Time start,
                            Time end,
                            bool isUnscheduledPucch)
{
    PruneExpiredUlTxWindows(now);
    if (end > start)
    {
        m_ulTxWindows.push_back(UlTxWindow{bundleId, start, end, isUnscheduledPucch});
    }
}

void
EmtcUePhy::PreemptOverlappingUnscheduledPucch(Time now, Time txStart, Time txEnd)
{
    PruneExpiredUlTxWindows(now);

    std::vector<uint64_t> preemptedBundles;
    for (auto it = m_ulTxWindows.begin(); it != m_ulTxWindows.end();)
    {
        if (it->isUnscheduledPucch && txStart < it->end && txEnd > it->start)
        {
            preemptedBundles.push_back(it->bundleId);
            if (it->start > now)
            {
                it = m_ulTxWindows.erase(it);
            }
            else
            {
                it->end = std::min(it->end, m_txBusyUntil);
                if (it->end <= now)
                {
                    it = m_ulTxWindows.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
        else
        {
            ++it;
        }
    }

    if (preemptedBundles.empty())
    {
        return;
    }

    for (auto it = m_pendingUlTxEvents.begin(); it != m_pendingUlTxEvents.end();)
    {
        const bool match =
            it->second.isUnscheduledPucch &&
            (std::find(preemptedBundles.begin(), preemptedBundles.end(), it->second.bundleId) !=
             preemptedBundles.end());
        if (match)
        {
            it->second.event.Cancel();
            it = m_pendingUlTxEvents.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

bool
EmtcUePhy::HasUlTxOverlap(Time txStart, Time txEnd) const
{
    if (m_txBusyUntil.IsStrictlyPositive() && txStart < m_txBusyUntil)
    {
        return true;
    }
    for (const auto& w : m_ulTxWindows)
    {
        if (txStart < w.end && txEnd > w.start)
        {
            return true;
        }
    }
    return false;
}

bool
EmtcUePhy::HasAuthorizedDlConflict(Time txStart, Time txEnd) const
{
    for (const auto& kv : m_authorizedDlGrants)
    {
        const auto& entry = kv.second;
        if (txStart < entry.expectedRxEnd + m_hdFddSwitchGuard &&
            txEnd + m_hdFddSwitchGuard > entry.expectedRxStart)
        {
            return true;
        }
    }
    return false;
}

bool
EmtcUePhy::HasActiveInFlightDlRx() const
{
    if (!m_dlSpectrumPhy)
    {
        return false;
    }
    if (m_powerModel && !m_powerModel->IsReachableForDl())
    {
        return false;
    }

    const auto activeSignals = m_dlSpectrumPhy->GetActiveRxSignals();
    for (const auto& info : activeSignals)
    {
        const auto& params = info.params;
        if (!params || params->cellId != m_cellId)
        {
            continue;
        }

        if (!IsDlSignalForUe(*params, m_rnti))
        {
            continue;
        }

        const bool isPdsch = (params->signalType == EmtcSignalType::DL_PDSCH);
        if (isPdsch)
        {
            bool isAuthorizedPdsch = false;
            if (params->isRar)
            {
                if (m_rnti == 0)
                {
                    AuthorizedRarGrantKey rarKey{params->logicalSubframe, params->narrowbandIndex};
                    auto rarIt = m_authorizedRarGrants.find(rarKey);
                    isAuthorizedPdsch = (rarIt != m_authorizedRarGrants.end() && rarIt->second > 0);
                }
            }
            else if (m_rnti != 0)
            {
                AuthorizedDlGrantKey grantKey{params->harqProcessId, params->logicalSubframe};
                auto grantIt = m_authorizedDlGrants.find(grantKey);
                isAuthorizedPdsch = (grantIt != m_authorizedDlGrants.end() &&
                                     grantIt->second.grant.rnti == params->rnti);
            }
            if (!isAuthorizedPdsch)
            {
                continue;
            }
        }

        // Skip DL receptions already doomed by the HD-FDD UL->DL guard at rxStart.
        if (m_duplexMode == EmtcDuplexMode::HD_FDD && m_txBusyUntil.IsStrictlyPositive() &&
            info.startTime < m_txBusyUntil + m_hdFddSwitchGuard)
        {
            continue;
        }

        return true;
    }

    return false;
}

void
EmtcUePhy::ScheduleUlTransmission(Time delay,
                                  Ptr<EmtcSpectrumSignalParameters> params,
                                  uint64_t bundleId,
                                  bool isUnscheduledPucch)
{
    if (delay.IsStrictlyPositive())
    {
        const uint64_t seq = ++m_nextUlTxEventSeq;
        PendingUlTxEvent entry;
        entry.event = Simulator::Schedule(delay,
                                          &EmtcUePhy::OnScheduledUlTransmission,
                                          this,
                                          seq,
                                          params);
        entry.bundleId = bundleId;
        entry.isUnscheduledPucch = isUnscheduledPucch;
        m_pendingUlTxEvents[seq] = std::move(entry);
    }
    else
    {
        TransmitOnUlChannel(params);
    }
}

void
EmtcUePhy::OnScheduledUlTransmission(uint64_t seq, Ptr<EmtcSpectrumSignalParameters> params)
{
    m_pendingUlTxEvents.erase(seq);
    TransmitOnUlChannel(params);
}

void
EmtcUePhy::CancelPendingUlTransmissions()
{
    if (!m_pendingUlTxEvents.empty())
    {
        std::map<uint64_t, PendingUlTxEvent> pending;
        pending.swap(m_pendingUlTxEvents);
        for (auto& kv : pending)
        {
            kv.second.event.Cancel();
        }
    }

    Time now = Simulator::Now();
    for (auto it = m_ulTxWindows.begin(); it != m_ulTxWindows.end();)
    {
        if (it->start > now)
        {
            it = m_ulTxWindows.erase(it);
        }
        else
        {
            it->end = std::min(it->end, m_txBusyUntil);
            if (it->end <= now)
            {
                it = m_ulTxWindows.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }
}

void
EmtcUePhy::TransmitOnUlChannel(Ptr<EmtcSpectrumSignalParameters> params)
{
    if (!m_ulSpectrumPhy || !params)
    {
        return;
    }
    EmtcNtnLinkState linkState;
    if (!CheckT317AndVisibility(linkState))
    {
        CancelPendingUlTransmissions();
        return;
    }
    Time now = Simulator::Now();
    m_txBusyUntil = std::max(m_txBusyUntil, now + params->duration);
    if (m_powerModel)
    {
        // Background periodic CQI/BSR on PUCCH does not reset user-plane RRC inactivity timer.
        bool isUserData = (params->signalType != EmtcSignalType::UL_PUCCH);
        m_powerModel->NotifyRadioActivity(true, params->duration, isUserData);
    }
    m_ulSpectrumPhy->StartTx(params);
}

void
EmtcUePhy::SendPrachPreamble(Ptr<EmtcRachPreambleMessage> preambleMsg, uint8_t narrowbandIndex)
{
    if (!m_ulSpectrumPhy || !preambleMsg)
    {
        return;
    }

    EmtcNtnLinkState linkState;
    if (!CheckT317AndVisibility(linkState))
    {
        return;
    }

    double elapsedSinceSyncSec =
        std::max(0.0, (Simulator::Now() - m_sib31.ephemerisEpoch).GetSeconds());
    EmtcNtnPrecompResult precomp;
    if (m_ntnModel && m_sib31.ntnEnabled)
    {
        // PRACH Msg1 uses open-loop SIB31 TA only (closed-loop N_TA = 0; TS 36.213 Sec. 4.2.3).
        precomp = m_ntnModel->ComputeUePrecompensation(linkState,
                                                       m_sib31,
                                                       m_ulCarrierFreqHz,
                                                       elapsedSinceSyncSec,
                                                       0.0,
                                                       m_ulSpectrumPhy->GetMobility(),
                                                       0.0);
        m_lastPrecomp = precomp;
    }

    Time now = Simulator::Now();
    Time txStartTime = now;
    if (m_txBusyUntil.IsStrictlyPositive() && txStartTime < m_txBusyUntil)
    {
        txStartTime = m_txBusyUntil;
    }
    uint16_t reps = std::max<uint16_t>(1, preambleMsg->repetitions);
    const Time txEndTime = txStartTime + MilliSeconds(static_cast<uint64_t>(reps) * EMTC_TTI_MS);
    PreemptOverlappingUnscheduledPucch(now, txStartTime, txEndTime);
    const uint64_t bundleId = ++m_nextUlBundleId;
    RecordUlTxWindow(now, bundleId, txStartTime, txEndTime, false);
    std::vector<uint16_t> prbs =
        EmtcCommon::GetAllocatedPrbs(narrowbandIndex, 1, EMTC_PRBS_PER_NARROWBAND, m_systemPrbs);

    for (uint16_t r = 0; r < reps; ++r)
    {
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::UL_PRACH;
        sig->cellId = m_cellId;
        sig->rnti = 0;
        sig->imsi = m_imsi;
        sig->narrowbandIndex = narrowbandIndex;
        sig->activePrbs = prbs;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->logicalSubframe = preambleMsg->startAbsSf;
        sig->appliedPrecompFreqHz = precomp.precompDopplerHz;
        sig->residualFreqOffsetHz = precomp.residualFreqOffsetHz;
        sig->residualTimingOffsetUs = precomp.residualTimingErrorUs;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(m_ulCarrierFreqHz,
                                                                         m_systemPrbs,
                                                                         m_txPowerDbm,
                                                                         prbs);
        sig->ctrlMsgList.push_back(preambleMsg);

        Time delay = (txStartTime - now) + MilliSeconds(r);
        ScheduleUlTransmission(delay, sig, bundleId, false);
    }
}

bool
EmtcUePhy::SendUlData(const EmtcSchedulingGrant& grant,
                      Ptr<PacketBurst> burst,
                      const std::list<Ptr<EmtcControlMessage>>& ctrlMsgs)
{
    if (!m_ulSpectrumPhy)
    {
        return false;
    }

    EmtcNtnLinkState linkState;
    if (!CheckT317AndVisibility(linkState))
    {
        return false;
    }

    Time now = Simulator::Now();
    double elapsedSinceSyncSec =
        std::max(0.0, (now - m_sib31.ephemerisEpoch).GetSeconds());
    Ptr<const MobilityModel> ueMob = m_ulSpectrumPhy->GetMobility();

    // Planned UL transmission start time using UE's applied TA (SIB31 open-loop + closed-loop
    // N_TA in NTN, or closed-loop N_TA in TN) relative to the DL arrival of targetEnbTime.
    Time targetEnbTime = MilliSeconds(grant.dataStartAbsSf);
    Time plannedTxStartTime;
    if (m_ntnModel && m_sib31.ntnEnabled)
    {
        double plannedTaSec = m_ntnModel->ComputePlannedUeTaSec(m_sib31,
                                                                elapsedSinceSyncSec,
                                                                ueMob,
                                                                m_closedLoopTaUs);
        plannedTxStartTime = targetEnbTime + linkState.totalOneWayDelay - Seconds(plannedTaSec);
    }
    else
    {
        plannedTxStartTime = targetEnbTime - MicroSeconds(m_closedLoopTaUs);
    }

    Time txStartTime = plannedTxStartTime;
    if (txStartTime < now)
    {
        // Allow small sub-millisecond timing jitter in TN, but reject non-causal NTN K_offset!
        if (m_sib31.ntnEnabled && (now - txStartTime) > MilliSeconds(1))
        {
            ++m_nonCausalDrops;
            NS_LOG_WARN("UE RNTI=" << m_rnti << " non-causal UL grant (K_offset="
                                   << grant.kOffsetMs << " ms < RTT="
                                   << linkState.totalRtt.GetMilliSeconds()
                                   << " ms); dropping PUSCH");
            return false;
        }
        txStartTime = now;
    }

    // HD-FDD guard check: ensure at least m_hdFddSwitchGuard after last RX if HD-FDD.
    if (m_duplexMode == EmtcDuplexMode::HD_FDD && m_rxBusyUntil.IsStrictlyPositive() &&
        txStartTime < m_rxBusyUntil + m_hdFddSwitchGuard)
    {
        txStartTime = m_rxBusyUntil + m_hdFddSwitchGuard;
    }

    // 3GPP TS 36.213 Sec. 10.1.1 / TS 36.101 Sec. 6.2.2: single-carrier UL cannot overlap an
    // already-transmitted UL RF subframe still in flight on [now, m_txBusyUntil).
    if (m_txBusyUntil.IsStrictlyPositive() && txStartTime < m_txBusyUntil)
    {
        txStartTime = m_txBusyUntil;
    }

    // Extra causal-clamp, HD-FDD switching, or single-carrier UL delay relative to UE's TA-planned
    // TX start. Combined with precomp.residualTimingErrorUs (true TA - applied TA), total residual
    // equals the actual UL arrival timing offset at the eNB receiver.
    double ulDelaySlipUs = (txStartTime - plannedTxStartTime).GetSeconds() * 1e6;

    uint16_t reps = std::max<uint16_t>(1, grant.dataRepetitions);
    uint8_t numSystemNbs = GetNumNarrowbands();
    uint8_t maxAllowedNbs = EmtcCommon::GetMaxNarrowbands(m_ueCategory, grant.ceMode);
    uint8_t allocNbs = std::clamp<uint8_t>(grant.numNarrowbands, 1, maxAllowedNbs);
    uint8_t allocPrbs =
        std::min<uint8_t>(grant.numPrbs, static_cast<uint8_t>(allocNbs * EMTC_PRBS_PER_NARROWBAND));

    uint16_t maxContMs = (m_sib31.ntnEnabled && m_sib31.maxUlContTxDurationMs > 0)
                             ? m_sib31.maxUlContTxDurationMs
                             : 65535;
    uint16_t resyncGapMs = m_sib31.ntnEnabled ? m_sib31.ulResyncGapMs : 0;

    // Reserve full PUSCH UL TX span including any Rel-17 NTN re-sync gaps and preempt any
    // overlapping lower-priority unscheduled PUCCH bundle (TS 36.213 Sec. 10.1.1 / TS 36.101).
    const uint32_t numResyncGaps =
        (m_sib31.ntnEnabled && reps > maxContMs) ? ((reps - 1) / maxContMs) : 0;
    const Time txEndTime =
        txStartTime + MilliSeconds((static_cast<uint64_t>(reps) +
                                    static_cast<uint64_t>(numResyncGaps) * resyncGapMs) *
                                   EMTC_TTI_MS);
    PreemptOverlappingUnscheduledPucch(now, txStartTime, txEndTime);
    const uint64_t bundleId = ++m_nextUlBundleId;
    RecordUlTxWindow(now, bundleId, txStartTime, txEndTime, false);

    uint8_t prevNb = grant.startNarrowband;
    uint32_t cumulativeGapMs = 0;

    for (uint16_t r = 0; r < reps; ++r)
    {
        // Rel-17 IoT-NTN: insert re-synchronization gap after every maxUlContTxDurationMs
        // continuous UL subframes to prevent Doppler/LO drift from breaking orthogonality.
        if (m_sib31.ntnEnabled && r > 0 && (r % maxContMs == 0))
        {
            cumulativeGapMs += resyncGapMs;
            ++m_ulResyncGapCount;
        }

        double contSec = static_cast<double>(r % maxContMs) * 1e-3;
        EmtcNtnPrecompResult precomp;
        if (m_ntnModel && m_sib31.ntnEnabled)
        {
            precomp = m_ntnModel->ComputeUePrecompensation(linkState,
                                                           m_sib31,
                                                           m_ulCarrierFreqHz,
                                                           elapsedSinceSyncSec,
                                                           contSec,
                                                           ueMob,
                                                           m_closedLoopTaUs);
            if (r == reps - 1)
            {
                m_lastPrecomp = precomp;
            }
        }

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
        sig->signalType = EmtcSignalType::UL_PUSCH;
        sig->cellId = m_cellId;
        sig->rnti = grant.rnti;
        sig->imsi = m_imsi;
        sig->narrowbandIndex = nb;
        sig->activePrbs = prbs;
        sig->harqProcessId = grant.harqProcessId;
        sig->ndi = grant.ndi;
        sig->mcs = grant.mcs;
        sig->tbsBytes = grant.tbsBytes;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->isHopSubframe = hopped;
        sig->ceMode = grant.ceMode;
        sig->ueCategory = m_ueCategory;
        sig->logicalSubframe = grant.dataStartAbsSf;
        sig->appliedPrecompFreqHz = precomp.precompDopplerHz;
        sig->residualFreqOffsetHz = precomp.residualFreqOffsetHz;
        const double baseResidualTimingUs =
            (m_ntnModel && m_sib31.ntnEnabled) ? precomp.residualTimingErrorUs : -m_closedLoopTaUs;
        sig->residualTimingOffsetUs = baseResidualTimingUs + ulDelaySlipUs;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(m_ulCarrierFreqHz,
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

        Time delay = (txStartTime - now) + MilliSeconds(r + cumulativeGapMs);
        ScheduleUlTransmission(delay, sig, bundleId, false);
    }

    return true;
}

bool
EmtcUePhy::SendUlControl(Ptr<EmtcControlMessage> msg,
                         uint64_t targetEnbAbsSf,
                         uint16_t repetitions,
                         EmtcCeMode ceMode)
{
    if (!m_ulSpectrumPhy || !msg)
    {
        return false;
    }

    EmtcNtnLinkState linkState;
    if (!CheckT317AndVisibility(linkState))
    {
        return false;
    }

    Time now = Simulator::Now();
    uint16_t reps = QuantizePucchRepetitions(repetitions, ceMode);
    PruneExpiredDlAccumulators(now);
    PruneExpiredUlTxWindows(now);

    if (targetEnbAbsSf == 0)
    {
        const Time candidateEnd = now + MilliSeconds(static_cast<uint64_t>(reps) * EMTC_TTI_MS);
        if (m_duplexMode == EmtcDuplexMode::HD_FDD)
        {
            // 3GPP TS 36.213 Sec. 4.3: unscheduled periodic/triggered BSR/CQI must not interrupt
            // active HD-FDD DL reception (including in-flight rep-0 before EndRx), post-RX
            // switching guard, or MPDCCH-authorized DL PDSCH windows (including exact S + d start).
            if (!m_dlAccumulators.empty() || HasActiveInFlightDlRx() ||
                (m_rxBusyUntil.IsStrictlyPositive() && now < m_rxBusyUntil + m_hdFddSwitchGuard) ||
                HasAuthorizedDlConflict(now, candidateEnd))
            {
                return false;
            }
        }

        // 3GPP TS 36.213 Sec. 10.1.1 / TS 36.101 Sec. 6.2.2: single-carrier SC-FDMA uplink
        // forbids transmitting unscheduled PUCCH over any active or scheduled UL PUSCH, PRACH,
        // or PUCCH window.
        if (HasUlTxOverlap(now, candidateEnd))
        {
            return false;
        }
    }

    Ptr<const MobilityModel> ueMob = m_ulSpectrumPhy->GetMobility();
    EmtcNtnPrecompResult precomp;
    if (m_ntnModel && m_sib31.ntnEnabled)
    {
        double elapsedSinceSyncSec =
            std::max(0.0, (now - m_sib31.ephemerisEpoch).GetSeconds());
        precomp = m_ntnModel->ComputeUePrecompensation(linkState,
                                                       m_sib31,
                                                       m_ulCarrierFreqHz,
                                                       elapsedSinceSyncSec,
                                                       0.0,
                                                       ueMob,
                                                       m_closedLoopTaUs);
        m_lastPrecomp = precomp;
    }

    Time txStartTime = now;
    double ulDelaySlipUs = 0.0;
    if (targetEnbAbsSf > 0)
    {
        Time targetEnbTime = MilliSeconds(targetEnbAbsSf);
        Time desired;
        if (m_ntnModel && m_sib31.ntnEnabled)
        {
            desired = targetEnbTime + linkState.totalOneWayDelay - Seconds(precomp.totalTaSec);
        }
        else
        {
            desired = targetEnbTime - MicroSeconds(m_closedLoopTaUs);
        }
        if (desired > now)
        {
            txStartTime = desired;
        }
        if (m_duplexMode == EmtcDuplexMode::HD_FDD && m_rxBusyUntil.IsStrictlyPositive() &&
            txStartTime < m_rxBusyUntil + m_hdFddSwitchGuard)
        {
            txStartTime = m_rxBusyUntil + m_hdFddSwitchGuard;
        }
        if (m_txBusyUntil.IsStrictlyPositive() && txStartTime < m_txBusyUntil)
        {
            txStartTime = m_txBusyUntil;
        }
        ulDelaySlipUs = (txStartTime - desired).GetSeconds() * 1e6;
    }

    Time txEndTime = txStartTime + MilliSeconds(static_cast<uint64_t>(reps) * EMTC_TTI_MS);
    const bool isUnscheduledPucch = (targetEnbAbsSf == 0);
    if (!isUnscheduledPucch)
    {
        PreemptOverlappingUnscheduledPucch(now, txStartTime, txEndTime);
    }
    const uint64_t bundleId = ++m_nextUlBundleId;
    RecordUlTxWindow(now, bundleId, txStartTime, txEndTime, isUnscheduledPucch);

    std::vector<uint16_t> prbs = EmtcCommon::GetAllocatedPrbs(0, 1, 1, m_systemPrbs);
    const double baseResidualTimingUs =
        (m_ntnModel && m_sib31.ntnEnabled) ? precomp.residualTimingErrorUs : -m_closedLoopTaUs;

    for (uint16_t r = 0; r < reps; ++r)
    {
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = EmtcSignalType::UL_PUCCH;
        sig->cellId = m_cellId;
        sig->rnti = m_rnti;
        sig->imsi = m_imsi;
        sig->narrowbandIndex = 0;
        sig->activePrbs = prbs;
        sig->repetitionIndex = r;
        sig->totalRepetitions = reps;
        sig->ceMode = ceMode;
        sig->ueCategory = m_ueCategory;
        sig->logicalSubframe =
            (targetEnbAbsSf > 0) ? targetEnbAbsSf : static_cast<uint64_t>(now.GetMilliSeconds());
        sig->appliedPrecompFreqHz = precomp.precompDopplerHz;
        sig->residualFreqOffsetHz = precomp.residualFreqOffsetHz;
        sig->residualTimingOffsetUs = baseResidualTimingUs + ulDelaySlipUs;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(m_ulCarrierFreqHz,
                                                                         m_systemPrbs,
                                                                         m_txPowerDbm,
                                                                         prbs);
        if (r == reps - 1)
        {
            sig->ctrlMsgList.push_back(msg);
        }

        Time delay = (txStartTime - now) + MilliSeconds(r);
        ScheduleUlTransmission(delay, sig, bundleId, isUnscheduledPucch);
    }

    return true;
}

void
EmtcUePhy::HandleDlSpectrumRxEnd(Ptr<const EmtcSpectrumSignalParameters> params,
                                 double rawSinrLinear,
                                 double rxPowerDbm)
{
    if (!params || params->cellId != m_cellId)
    {
        return;
    }

    // Filter DL signals not monitored by this UE (TS 36.321 Sec. 5.1.4 / TS 36.213 Sec. 9.1.5).
    const bool isBroadcast = (params->signalType == EmtcSignalType::DL_BROADCAST);
    if (!IsDlSignalForUe(*params, m_rnti))
    {
        return;
    }

    // If UE is in PSM or eDRX deep sleep, DL signals are not received.
    if (m_powerModel && !m_powerModel->IsReachableForDl())
    {
        ClearDlAccumulatorsAndGrants();
        return;
    }

    // NTN elevation visibility and DL Doppler CFO check (applies even before initial OTA SIB31).
    double dlResidualCfoHz = params->residualFreqOffsetHz;
    const bool ntnActive =
        m_sib31.ntnEnabled ||
        (m_ntnModel && m_ntnModel->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL);
    if (m_ntnModel && ntnActive && m_servingEnbMobility && m_dlSpectrumPhy->GetMobility())
    {
        EmtcNtnLinkState dlLink = m_ntnModel->ComputeLinkState(m_servingEnbMobility,
                                                               m_dlSpectrumPhy->GetMobility(),
                                                               m_dlCarrierFreqHz);
        if (!dlLink.isVisible)
        {
            CancelPendingUlTransmissions();
            ClearDlAccumulatorsAndGrants();
            if (m_lastVisible)
            {
                m_lastVisible = false;
                if (!m_ntnSyncStatusCb.IsNull())
                {
                    m_ntnSyncStatusCb(false, false);
                }
            }
            return;
        }
        if (!m_lastVisible)
        {
            m_lastVisible = true;
            if (!m_ntnSyncStatusCb.IsNull())
            {
                m_ntnSyncStatusCb(true, IsUlSynchronized());
            }
        }
        if (!m_ntnModel->IsPreCompensationEnabled())
        {
            // Uncompensated DL Doppler affects OFDM reception severely in LEO.
            dlResidualCfoHz += dlLink.dopplerShiftHz;
        }
        else
        {
            // Residual DL tracking error after AFC/pre-compensation is modest (~50-100 Hz).
            dlResidualCfoHz += 0.002 * dlLink.dopplerShiftHz;
        }
    }

    Time now = Simulator::Now();
    Time rxStart = (now > params->duration) ? (now - params->duration) : Seconds(0.0);
    PruneExpiredDlAccumulators(now);

    // 3GPP TS 36.213 Sec. 7.1 / 9.1.5: UE only attempts DL PDSCH reception/decoding when
    // authorized by a prior successfully decoded MPDCCH DL DCI.
    const bool isPdsch = (params->signalType == EmtcSignalType::DL_PDSCH);
    bool isAuthorizedPdsch = false;
    if (isPdsch)
    {
        if (params->isRar)
        {
            if (m_rnti == 0)
            {
                AuthorizedRarGrantKey rarKey{params->logicalSubframe, params->narrowbandIndex};
                auto rarIt = m_authorizedRarGrants.find(rarKey);
                isAuthorizedPdsch = (rarIt != m_authorizedRarGrants.end() && rarIt->second > 0);
            }
        }
        else if (m_rnti != 0)
        {
            AuthorizedDlGrantKey grantKey{params->harqProcessId, params->logicalSubframe};
            auto grantIt = m_authorizedDlGrants.find(grantKey);
            isAuthorizedPdsch = (grantIt != m_authorizedDlGrants.end() &&
                                 grantIt->second.grant.rnti == params->rnti);
        }
    }

    // HD-FDD Type B half-duplex exclusion for DL_BROADCAST (TS 36.211 / TS 36.213 Sec. 4.3):
    // Silently ignore broadcast subframes overlapping active/scheduled UL TX or its switching
    // guard without incrementing m_hdFddConflictDrops, updating m_rxBusyUntil, or accumulating.
    if (isBroadcast && m_duplexMode == EmtcDuplexMode::HD_FDD)
    {
        bool ulConflict =
            (m_txBusyUntil.IsStrictlyPositive() && rxStart < m_txBusyUntil + m_hdFddSwitchGuard);
        if (!ulConflict)
        {
            PruneExpiredUlTxWindows(now);
            for (const auto& w : m_ulTxWindows)
            {
                if (rxStart < w.end + m_hdFddSwitchGuard && now + m_hdFddSwitchGuard > w.start)
                {
                    ulConflict = true;
                    break;
                }
            }
        }
        if (ulConflict)
        {
            if (params->repetitionIndex + 1 >= params->totalRepetitions)
            {
                m_dlAccumulators.erase(DlAccKey{static_cast<uint8_t>(params->signalType),
                                                0,
                                                0,
                                                params->logicalSubframe,
                                                false,
                                                0});
            }
            NS_LOG_LOGIC("UE RNTI=" << m_rnti
                                    << " HD-FDD silently ignoring DL_BROADCAST during UL TX/guard "
                                       "at rxStart="
                                    << rxStart.GetMilliSeconds()
                                    << " ms (txBusyUntil=" << m_txBusyUntil.GetMilliSeconds()
                                    << " ms)");
            return;
        }
    }

    // HD-FDD Type B UL->DL guard check (TS 36.211 / TS 36.213 Sec. 4.3):
    // Non-broadcast DL reception (unicast, RA-RNTI RAR, Paging) must start at least
    // m_hdFddSwitchGuard after UL TX completion.
    if ((!isPdsch || isAuthorizedPdsch) && m_duplexMode == EmtcDuplexMode::HD_FDD && !isBroadcast &&
        m_txBusyUntil.IsStrictlyPositive() && rxStart < m_txBusyUntil + m_hdFddSwitchGuard)
    {
        ++m_hdFddConflictDrops;
        if (params->repetitionIndex + 1 >= params->totalRepetitions)
        {
            m_dlAccumulators.erase(MakeDlAccKey(*params));
            if (isPdsch && isAuthorizedPdsch)
            {
                if (params->isRar)
                {
                    AuthorizedRarGrantKey rarKey{params->logicalSubframe, params->narrowbandIndex};
                    auto rarIt = m_authorizedRarGrants.find(rarKey);
                    if (rarIt != m_authorizedRarGrants.end())
                    {
                        if (rarIt->second <= 1)
                        {
                            m_authorizedRarGrants.erase(rarIt);
                        }
                        else
                        {
                            --rarIt->second;
                        }
                    }
                }
                else
                {
                    m_authorizedDlGrants.erase(
                        AuthorizedDlGrantKey{params->harqProcessId, params->logicalSubframe});
                }
            }
        }
        NS_LOG_LOGIC("UE RNTI=" << m_rnti << " HD-FDD DL/UL collision at rxStart="
                                << rxStart.GetMilliSeconds() << " ms (txBusyUntil="
                                << m_txBusyUntil.GetMilliSeconds() << " ms)");
        return;
    }

    // Update DL per-RE RSRP (3GPP TS 36.214 Sec. 5.1.1) before channel-specific decode gating.
    const std::size_t nVals =
        params->psd ? params->psd->GetValuesN() : static_cast<std::size_t>(m_systemPrbs);
    uint32_t validPrbs = 0;
    for (uint16_t prb : params->activePrbs)
    {
        if (prb < nVals)
        {
            ++validPrbs;
        }
    }
    double rsrpDbm = EmtcSpectrumValueHelper::ConvertRxPowerDbmToRsrpDbm(rxPowerDbm, validPrbs);
    m_lastRsrpDbm = rsrpDbm;

    if (isPdsch && !isAuthorizedPdsch)
    {
        double effSinrLinear =
            m_errorModel->ComputeSubframeEffectiveSinr(rawSinrLinear,
                                                       params->isHopSubframe,
                                                       dlResidualCfoHz,
                                                       params->residualTimingOffsetUs);
        m_lastSinrDb = EmtcCommon::LinearToDb(effSinrLinear);
        NS_LOG_LOGIC("UE RNTI=" << m_rnti << " ignoring unscheduled DL_PDSCH (harq="
                                << static_cast<uint32_t>(params->harqProcessId)
                                << ", sf=" << params->logicalSubframe << ") without MPDCCH DCI");
        return;
    }

    m_rxBusyUntil = std::max(m_rxBusyUntil, now);
    if (m_powerModel && !isBroadcast)
    {
        bool isUserData = (params->signalType == EmtcSignalType::DL_PDSCH && !params->isRar);
        m_powerModel->NotifyRadioActivity(false, params->duration, isUserData);
    }

    // Detect narrowband retuning between consecutive RX subframes.
    // Track DL_BROADCAST (NB 0) independently from scheduled/unicast DL (MPDCCH/PDSCH/DL_CONTROL)
    // so concurrent same-subframe broadcast and unicast signals on different narrowbands do not
    // alternate m_lastRxNarrowband and inject spurious retuning loss on every subframe.
    bool retuned = params->isHopSubframe;
    if (isBroadcast)
    {
        if (m_hasLastBroadcastRxNb && m_lastBroadcastRxNarrowband != params->narrowbandIndex)
        {
            retuned = true;
        }
        m_lastBroadcastRxNarrowband = params->narrowbandIndex;
        m_hasLastBroadcastRxNb = true;
    }
    else
    {
        if (m_hasLastRxNb && m_lastRxNarrowband != params->narrowbandIndex)
        {
            retuned = true;
        }
        m_lastRxNarrowband = params->narrowbandIndex;
        m_hasLastRxNb = true;
    }

    double effSinrLinear =
        m_errorModel->ComputeSubframeEffectiveSinr(rawSinrLinear,
                                                   retuned,
                                                   dlResidualCfoHz,
                                                   params->residualTimingOffsetUs);
    m_lastSinrDb = EmtcCommon::LinearToDb(effSinrLinear);

    // Case 1: Broadcast SIB1-BR / SIB31 (3GPP TS 36.213 Sec. 7.1.7.2.7).
    if (params->signalType == EmtcSignalType::DL_BROADCAST)
    {
        const uint8_t numPrbs =
            params->activePrbs.empty() ? EMTC_PRBS_PER_NARROWBAND
                                       : static_cast<uint8_t>(params->activePrbs.size());
        const uint16_t tbsBytes =
            (params->tbsBytes > 0)
                ? params->tbsBytes
                : EmtcCommon::GetTbsBytes(params->mcs,
                                          numPrbs,
                                          EmtcUeCategory::CAT_M1,
                                          params->ceMode,
                                          EmtcDirection::DOWNLINK);
        double combinedSinr = effSinrLinear;
        double avgRsrpDbm = rsrpDbm;
        std::list<Ptr<EmtcControlMessage>> ctrlMsgs = params->ctrlMsgList;

        if (params->totalRepetitions > 1)
        {
            DlAccKey bcastKey{static_cast<uint8_t>(params->signalType),
                              0,
                              0,
                              params->logicalSubframe,
                              false,
                              0};
            auto& acc = m_dlAccumulators[bcastKey];
            acc.mcs = params->mcs;
            acc.tbsBytes = tbsBytes;
            acc.numPrbs = numPrbs;
            acc.totalRepetitions = params->totalRepetitions;
            acc.ceMode = params->ceMode;
            acc.ueCategory = EmtcUeCategory::CAT_M1;
            acc.expiryTime = ComputeDlBundleExpiry(now, *params);
            acc.subframeSinrs.push_back(effSinrLinear);
            acc.rsrpDbmSamples.push_back(rsrpDbm);
            if (!params->ctrlMsgList.empty())
            {
                acc.ctrlMsgs = params->ctrlMsgList;
            }
            if (params->repetitionIndex + 1 < params->totalRepetitions)
            {
                return;
            }
            DlRepAccumulator completed = std::move(acc);
            m_dlAccumulators.erase(bcastKey);
            combinedSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
            avgRsrpDbm = ComputeAverageRsrpDbm(completed.rsrpDbmSamples, m_lastRsrpDbm);
            m_lastRsrpDbm = avgRsrpDbm;
            m_lastSinrDb = ComputeAveragePerSubframeSinrDb(completed.subframeSinrs, m_lastSinrDb);
            ctrlMsgs = std::move(completed.ctrlMsgs);
        }

        double bler = m_errorModel->ComputeDataBler(combinedSinr,
                                                    params->mcs,
                                                    tbsBytes,
                                                    params->ceMode,
                                                    EmtcUeCategory::CAT_M1,
                                                    EmtcDirection::DOWNLINK,
                                                    numPrbs);
        if (!m_errorModel->IsDecodedSuccessfully(bler))
        {
            return;
        }

        double combinedSinrDb = EmtcCommon::LinearToDb(combinedSinr);
        for (const auto& msg : ctrlMsgs)
        {
            if (msg && msg->GetMessageType() == EmtcControlMessage::MessageType::SIB31_NTN)
            {
                auto sib31Msg = DynamicCast<EmtcSib31NtnMessage>(msg);
                if (sib31Msg)
                {
                    ApplySib31Config(sib31Msg->ntnInfo);
                }
            }
            if (!m_dlCtrlRxCb.IsNull())
            {
                m_dlCtrlRxCb(msg, avgRsrpDbm, combinedSinrDb);
            }
        }
        return;
    }

    // Case 2: DL MPDCCH, standalone DL control, or DL PDSCH repetition accumulation.
    DlAccKey key = MakeDlAccKey(*params);

    auto& acc = m_dlAccumulators[key];
    acc.harqProcessId = params->harqProcessId;
    acc.ndi = params->ndi;
    acc.mcs = params->mcs;
    acc.tbsBytes = params->tbsBytes;
    acc.numPrbs = static_cast<uint8_t>(params->activePrbs.size());
    acc.narrowbandIndex = params->narrowbandIndex;
    acc.totalRepetitions = params->totalRepetitions;
    acc.isRar = params->isRar;
    acc.ceMode = params->ceMode;
    // 3GPP TS 36.213 Sec. 7.1.7.1 / TS 36.306 Sec. 4.1: unicast DL PDSCH decoding uses
    // the receiving UE's own configured category (Cat-M1 vs Cat-M2) rather than signal metadata.
    acc.ueCategory = (params->signalType == EmtcSignalType::DL_PDSCH && !params->isRar)
                         ? m_ueCategory
                         : params->ueCategory;
    acc.expiryTime = ComputeDlBundleExpiry(now, *params);
    acc.subframeSinrs.push_back(effSinrLinear);
    acc.rsrpDbmSamples.push_back(rsrpDbm);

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

    DlRepAccumulator completed = std::move(acc);
    m_dlAccumulators.erase(key);

    // Linear-power average of per-RE RSRP across repetition subframes (3GPP TS 36.214 Sec. 5.1.1).
    double avgRsrpDbm = ComputeAverageRsrpDbm(completed.rsrpDbmSamples, m_lastRsrpDbm);
    m_lastRsrpDbm = avgRsrpDbm;
    // Linear-averaged per-subframe effective DL SINR across repetitions (3GPP TS 36.213 Sec. 7.2).
    m_lastSinrDb = ComputeAveragePerSubframeSinrDb(completed.subframeSinrs, m_lastSinrDb);

    if (params->signalType == EmtcSignalType::DL_MPDCCH)
    {
        double combinedSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
        double bler = m_errorModel->ComputeControlBler(combinedSinr, completed.ceMode);
        bool ok = m_errorModel->IsDecodedSuccessfully(bler);
        if (ok)
        {
            PruneStaleAuthorizedGrants(params->logicalSubframe);
            for (const auto& msg : completed.ctrlMsgs)
            {
                if (msg && msg->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                {
                    auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                    if (dci)
                    {
                        if (dci->grant.isRar)
                        {
                            if (m_rnti == 0)
                            {
                                AuthorizedRarGrantKey rarKey{dci->grant.dataStartAbsSf,
                                                             dci->grant.startNarrowband};
                                ++m_authorizedRarGrants[rarKey];
                            }
                        }
                        else if (m_rnti != 0 && dci->grant.rnti == m_rnti)
                        {
                            const uint64_t pdschStartSf = dci->grant.dataStartAbsSf;
                            const uint16_t pdschReps =
                                std::max<uint16_t>(1, dci->grant.dataRepetitions);
                            const uint64_t endFromReps = pdschStartSf + pdschReps - 1;
                            const uint64_t pdschEndInclusiveSf =
                                std::max(dci->grant.dataEndAbsSf, endFromReps);
                            const Time slotDuration = params->duration.IsStrictlyPositive()
                                                          ? params->duration
                                                          : MilliSeconds(EMTC_TTI_MS);
                            const uint64_t mpdcchLastRepSf =
                                params->logicalSubframe +
                                std::max<uint16_t>(1, params->totalRepetitions) - 1;
                            const Time dlFrameOffset = rxStart - MilliSeconds(mpdcchLastRepSf);

                            AuthorizedDlGrantEntry entry;
                            entry.grant = dci->grant;
                            entry.expectedRxStart = MilliSeconds(pdschStartSf) + dlFrameOffset;
                            entry.expectedRxEnd =
                                MilliSeconds(pdschEndInclusiveSf) + slotDuration + dlFrameOffset;

                            AuthorizedDlGrantKey grantKey{dci->grant.harqProcessId, pdschStartSf};
                            m_authorizedDlGrants[grantKey] = entry;
                        }
                    }
                }
            }
            if (!m_dlCtrlRxCb.IsNull())
            {
                double combDb = EmtcCommon::LinearToDb(combinedSinr);
                for (const auto& msg : completed.ctrlMsgs)
                {
                    m_dlCtrlRxCb(msg, avgRsrpDbm, combDb);
                }
            }
        }
        return;
    }

    if (params->signalType == EmtcSignalType::DL_CONTROL)
    {
        double combinedSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
        double bler = m_errorModel->ComputeControlBler(combinedSinr, completed.ceMode);
        bool ok = m_errorModel->IsDecodedSuccessfully(bler);
        if (ok && !m_dlCtrlRxCb.IsNull())
        {
            double combDb = EmtcCommon::LinearToDb(combinedSinr);
            for (const auto& msg : completed.ctrlMsgs)
            {
                m_dlCtrlRxCb(msg, avgRsrpDbm, combDb);
            }
        }
        return;
    }

    if (completed.isRar)
    {
        AuthorizedRarGrantKey rarKey{params->logicalSubframe, params->narrowbandIndex};
        auto rarIt = m_authorizedRarGrants.find(rarKey);
        if (rarIt != m_authorizedRarGrants.end())
        {
            if (rarIt->second <= 1)
            {
                m_authorizedRarGrants.erase(rarIt);
            }
            else
            {
                --rarIt->second;
            }
        }

        double bundleSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
        double bler = m_errorModel->ComputeDataBler(bundleSinr,
                                                    completed.mcs,
                                                    completed.tbsBytes,
                                                    completed.ceMode,
                                                    completed.ueCategory,
                                                    EmtcDirection::DOWNLINK,
                                                    completed.numPrbs);
        bool decodedOk = m_errorModel->IsDecodedSuccessfully(bler);
        if (decodedOk && !completed.ctrlMsgs.empty() && !m_dlCtrlRxCb.IsNull())
        {
            double combinedSinrDb = EmtcCommon::LinearToDb(bundleSinr);
            for (const auto& msg : completed.ctrlMsgs)
            {
                m_dlCtrlRxCb(msg, avgRsrpDbm, combinedSinrDb);
            }
        }
        return;
    }

    // Consume single-use MPDCCH DL grant authorization upon PDSCH bundle completion.
    AuthorizedDlGrantKey grantKey{completed.harqProcessId, params->logicalSubframe};
    m_authorizedDlGrants.erase(grantKey);

    // DL PDSCH decoding (with HARQ soft combining).
    double bundleSinr = m_errorModel->CombineRepetitionSinr(completed.subframeSinrs);
    double totalCombinedSinr = bundleSinr;
    uint8_t retxCount = 0;

    if (m_dlHarqEntity && completed.harqProcessId < m_dlHarqEntity->GetNumProcesses())
    {
        auto [comb, rc] = m_dlHarqEntity->UpdateRxSoftBuffer(completed.harqProcessId,
                                                             completed.ndi,
                                                             bundleSinr);
        totalCombinedSinr = comb;
        retxCount = rc;
        totalCombinedSinr = m_errorModel->CombineRepetitionSinr({}, totalCombinedSinr, retxCount);
    }

    double bler = m_errorModel->ComputeDataBler(totalCombinedSinr,
                                                completed.mcs,
                                                completed.tbsBytes,
                                                completed.ceMode,
                                                m_ueCategory,
                                                EmtcDirection::DOWNLINK,
                                                completed.numPrbs);
    bool decodedOk = m_errorModel->IsDecodedSuccessfully(bler);
    double combinedSinrDb = EmtcCommon::LinearToDb(totalCombinedSinr);

    if (decodedOk && m_dlHarqEntity)
    {
        m_dlHarqEntity->ClearRxSoftBuffer(completed.harqProcessId);
    }

    m_dlPhyRxTrace(m_cellId,
                   m_rnti,
                   completed.mcs,
                   completed.totalRepetitions,
                   combinedSinrDb,
                   bler,
                   decodedOk);

    if (decodedOk && !completed.ctrlMsgs.empty() && !m_dlCtrlRxCb.IsNull())
    {
        for (const auto& msg : completed.ctrlMsgs)
        {
            m_dlCtrlRxCb(msg, avgRsrpDbm, combinedSinrDb);
        }
    }

    if (!m_dlDataRxCb.IsNull())
    {
        m_dlDataRxCb(completed.harqProcessId,
                     decodedOk,
                     decodedOk ? completed.packetBurst : nullptr,
                     combinedSinrDb,
                     bler,
                     completed.totalRepetitions);
    }
}

} // namespace ns3
