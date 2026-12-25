/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-rrc.h"

#include "ns3/ipv4-header.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcRrc");

NS_OBJECT_ENSURE_REGISTERED(EmtcEnbRrc);
NS_OBJECT_ENSURE_REGISTERED(EmtcUeRrc);

// =========================================================================
// EmtcEnbRrc
// =========================================================================

TypeId
EmtcEnbRrc::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcEnbRrc")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcEnbRrc>();
    return tid;
}

EmtcEnbRrc::EmtcEnbRrc()
{
    NS_LOG_FUNCTION(this);
}

EmtcEnbRrc::~EmtcEnbRrc()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcEnbRrc::DoDispose()
{
    NS_LOG_FUNCTION(this);
    for (auto& kv : m_ueContexts)
    {
        if (kv.second.dlRlc)
        {
            kv.second.dlRlc->Dispose();
        }
        if (kv.second.ulRlc)
        {
            kv.second.ulRlc->Dispose();
        }
    }
    m_ueContexts.clear();
    m_imsiToRnti.clear();
    m_ipv4ToRnti.clear();
    m_ipv4ToImsi.clear();
    m_mac = nullptr;
    m_ulRxCb.Nullify();
    Object::DoDispose();
}

void
EmtcEnbRrc::SetMac(Ptr<EmtcEnbMac> mac)
{
    m_mac = mac;
    if (m_mac)
    {
        m_mac->SetRachCompleteCallback(MakeCallback(&EmtcEnbRrc::OnRachComplete, this));
    }
}

Ptr<EmtcEnbMac>
EmtcEnbRrc::GetMac() const
{
    return m_mac;
}

uint16_t
EmtcEnbRrc::AdmitUe(uint64_t imsi,
                    EmtcUeCategory cat,
                    EmtcDuplexMode duplex,
                    EmtcCeMode ceMode,
                    EmtcCeLevel ceLevel,
                    uint16_t rntiOverride)
{
    uint16_t rnti = (rntiOverride != 0) ? rntiOverride : (m_mac ? m_mac->AllocateRnti() : 1);

    UeRrcContext ctx;
    ctx.imsi = imsi;
    ctx.rnti = rnti;
    ctx.dlRlc = CreateObject<EmtcRlc>();
    ctx.ulRlc = CreateObject<EmtcRlc>();
    ctx.ulRlc->SetRxSduCallback(
        MakeBoundCallback(&EmtcEnbRrc::ForwardUlRlcSdu, this, rnti));

    m_ueContexts[rnti] = ctx;
    m_imsiToRnti[imsi] = rnti;

    // Bind any pre-registered IPv4 address for this IMSI.
    for (const auto& kv : m_ipv4ToImsi)
    {
        if (kv.second == imsi)
        {
            m_ipv4ToRnti[kv.first] = rnti;
        }
    }

    if (m_mac)
    {
        m_mac->RegisterUe(rnti, imsi, cat, duplex, ceMode, ceLevel, ctx.dlRlc, ctx.ulRlc);
    }

    return rnti;
}

void
EmtcEnbRrc::OnRachComplete(uint64_t imsi,
                           uint16_t rnti,
                           EmtcCeLevel ceLevel,
                           EmtcCeMode ceMode,
                           EmtcUeCategory cat,
                           EmtcDuplexMode duplex)
{
    AdmitUe(imsi, cat, duplex, ceMode, ceLevel, rnti);
}

void
EmtcEnbRrc::MapIpv4ToRnti(Ipv4Address ueIpv4, uint16_t rnti)
{
    m_ipv4ToRnti[ueIpv4] = rnti;
}

void
EmtcEnbRrc::MapIpv4ToImsi(Ipv4Address ueIpv4, uint64_t imsi)
{
    m_ipv4ToImsi[ueIpv4] = imsi;
    auto it = m_imsiToRnti.find(imsi);
    if (it != m_imsiToRnti.end())
    {
        m_ipv4ToRnti[ueIpv4] = it->second;
    }
}

bool
EmtcEnbRrc::SendDlData(Ptr<Packet> packet)
{
    if (!packet)
    {
        return false;
    }

    Ipv4Header ipHdr;
    if (packet->PeekHeader(ipHdr) == 0)
    {
        return false;
    }

    Ipv4Address dst = ipHdr.GetDestination();
    auto it = m_ipv4ToRnti.find(dst);
    if (it == m_ipv4ToRnti.end())
    {
        // Try resolving via pre-RACH IMSI map.
        auto imsiIt = m_ipv4ToImsi.find(dst);
        if (imsiIt != m_ipv4ToImsi.end())
        {
            auto rntiIt = m_imsiToRnti.find(imsiIt->second);
            if (rntiIt != m_imsiToRnti.end())
            {
                m_ipv4ToRnti[dst] = rntiIt->second;
                return SendDlDataToRnti(rntiIt->second, packet);
            }
        }
        return false;
    }

    return SendDlDataToRnti(it->second, packet);
}

bool
EmtcEnbRrc::SendDlDataToRnti(uint16_t rnti, Ptr<Packet> packet)
{
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end() || !it->second.dlRlc)
    {
        return false;
    }
    return it->second.dlRlc->EnqueueSdu(packet);
}

void
EmtcEnbRrc::SetUlPacketRxCallback(UlPacketRxCallback cb)
{
    m_ulRxCb = cb;
}

uint16_t
EmtcEnbRrc::GetRntiByImsi(uint64_t imsi) const
{
    auto it = m_imsiToRnti.find(imsi);
    return (it != m_imsiToRnti.end()) ? it->second : 0;
}

uint32_t
EmtcEnbRrc::GetNumConnectedUes() const
{
    return static_cast<uint32_t>(m_ueContexts.size());
}

void
EmtcEnbRrc::ForwardUlRlcSdu(EmtcEnbRrc* self, uint16_t rnti, Ptr<Packet> packet)
{
    if (self)
    {
        self->OnUlRlcSduRx(rnti, packet);
    }
}

void
EmtcEnbRrc::OnUlRlcSduRx(uint16_t rnti, Ptr<Packet> packet)
{
    if (!m_ulRxCb.IsNull())
    {
        m_ulRxCb(packet, rnti);
    }
}

// =========================================================================
// EmtcUeRrc
// =========================================================================

TypeId
EmtcUeRrc::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcUeRrc")
            .SetParent<Object>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcUeRrc>()
            .AddAttribute("T318",
                          "Rel-17 TS 36.331 T318 timer duration for OTA SIB31 re-acquisition "
                          "after T317 expiry before declaring RLF",
                          TimeValue(MilliSeconds(1000)),
                          MakeTimeAccessor(&EmtcUeRrc::SetT318, &EmtcUeRrc::GetT318),
                          MakeTimeChecker(Seconds(0.0)))
            .AddTraceSource("RrcStateChange",
                            "Fired on UE RRC state transition (imsi, oldState, newState)",
                            MakeTraceSourceAccessor(&EmtcUeRrc::m_stateTrace),
                            "ns3::TracedCallback::Uint64Uint8Uint8")
            .AddTraceSource("RachComplete",
                            "Fired on UE RACH completion (imsi, ok, rnti, ceLevel, attempts, delayMs)",
                            MakeTraceSourceAccessor(&EmtcUeRrc::m_rachTrace),
                            "ns3::TracedCallback::Uint64BoolUint16Uint8Uint32Double");
    return tid;
}

EmtcUeRrc::EmtcUeRrc()
    : m_powerModel(CreateObject<EmtcPowerSavingModel>()),
      m_dlRlc(CreateObject<EmtcRlc>()),
      m_ulRlc(CreateObject<EmtcRlc>()),
      m_dlHarq(CreateObject<EmtcHarqEntity>())
{
    NS_LOG_FUNCTION(this);
    m_dlRlc->SetRxSduCallback(MakeCallback(&EmtcUeRrc::OnDlRlcSduRx, this));
    m_powerModel->SetReachabilityCallback(MakeCallback(&EmtcUeRrc::OnReachabilityChange, this));
    m_powerModel->SetInactivityCallback(MakeCallback(&EmtcUeRrc::OnInactivityTimeout, this));
    m_powerModel->SetTauWakeupCallback(MakeCallback(&EmtcUeRrc::OnTauWakeup, this));
}

EmtcUeRrc::~EmtcUeRrc()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcUeRrc::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_t318Event.Cancel();
    if (m_dlRlc)
    {
        m_dlRlc->Dispose();
    }
    if (m_ulRlc)
    {
        m_ulRlc->Dispose();
    }
    if (m_powerModel)
    {
        m_powerModel->Dispose();
    }
    m_mac = nullptr;
    m_phy = nullptr;
    m_servingEnbMac = nullptr;
    m_dlRlc = nullptr;
    m_ulRlc = nullptr;
    m_dlHarq = nullptr;
    m_powerModel = nullptr;
    m_dlRxCb.Nullify();
    Object::DoDispose();
}

void
EmtcUeRrc::SetMac(Ptr<EmtcUeMac> mac)
{
    m_mac = mac;
    if (m_mac)
    {
        m_mac->SetRlcs(m_dlRlc, m_ulRlc);
        m_mac->SetDlHarqEntity(m_dlHarq);
        m_mac->SetRachResultCallback(MakeCallback(&EmtcUeRrc::OnRachResult, this));
        m_mac->SetPagingRxCallback(MakeCallback(&EmtcUeRrc::OnPagingRx, this));
    }
}

Ptr<EmtcUeMac>
EmtcUeRrc::GetMac() const
{
    return m_mac;
}

void
EmtcUeRrc::SetPhy(Ptr<EmtcUePhy> phy)
{
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetDlHarqEntity(m_dlHarq);
        m_phy->SetPowerSavingModel(m_powerModel);
        m_phy->SetNtnSyncStatusCallback(MakeCallback(&EmtcUeRrc::OnNtnSyncStatusChange, this));
    }
}

void
EmtcUeRrc::SetPowerSavingModel(Ptr<EmtcPowerSavingModel> powerModel)
{
    m_powerModel = powerModel;
    if (m_powerModel)
    {
        m_powerModel->SetReachabilityCallback(MakeCallback(&EmtcUeRrc::OnReachabilityChange, this));
        m_powerModel->SetInactivityCallback(MakeCallback(&EmtcUeRrc::OnInactivityTimeout, this));
        m_powerModel->SetTauWakeupCallback(MakeCallback(&EmtcUeRrc::OnTauWakeup, this));
    }
    if (m_phy)
    {
        m_phy->SetPowerSavingModel(m_powerModel);
    }
}

Ptr<EmtcPowerSavingModel>
EmtcUeRrc::GetPowerSavingModel() const
{
    return m_powerModel;
}

void
EmtcUeRrc::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
    if (m_mac)
    {
        m_mac->SetImsi(imsi);
    }
    if (m_phy)
    {
        m_phy->SetImsi(imsi);
    }
}

uint64_t
EmtcUeRrc::GetImsi() const
{
    return m_imsi;
}

void
EmtcUeRrc::ConnectDirectly(uint16_t rnti,
                           EmtcCeMode ceMode,
                           EmtcCeLevel ceLevel,
                           Ptr<EmtcEnbMac> enbMac)
{
    m_rnti = rnti;
    m_servingEnbMac = enbMac;
    if (m_dlHarq && enbMac)
    {
        EmtcDuplexMode duplex = m_phy ? m_phy->GetDuplexMode() : EmtcDuplexMode::HD_FDD;
        uint8_t maxDlHarq =
            EmtcCommon::GetMaxHarqProcesses(ceMode, duplex, EmtcDirection::DOWNLINK);
        uint8_t nHarq = std::clamp<uint8_t>(enbMac->GetDefaultHarqProcesses(), 1, maxDlHarq);
        m_dlHarq->Configure(nHarq,
                            enbMac->GetDefaultHarqMaxRetx(),
                            enbMac->IsDefaultHarqFeedbackEnabled());
    }
    if (m_mac)
    {
        m_mac->SetConnected(rnti, ceMode, ceLevel);
    }
    if (m_powerModel)
    {
        m_powerModel->EnterConnected();
    }
    TransitionRrcState(EmtcRrcState::RRC_CONNECTED);
}

void
EmtcUeRrc::StartRandomAccessConnection(Ptr<EmtcEnbMac> enbMac,
                                       std::optional<EmtcCeLevel> forcedCeLevel)
{
    m_servingEnbMac = enbMac;
    TransitionRrcState(EmtcRrcState::RRC_CONNECTING);
    if (m_mac)
    {
        m_mac->StartRandomAccess(forcedCeLevel);
    }
}

bool
EmtcUeRrc::SendUlData(Ptr<Packet> packet)
{
    if (!m_ulRlc || !packet)
    {
        return false;
    }

    // Mobile-Originated UL data wakes UE from PSM / RRC_IDLE immediately.
    if (m_state == EmtcRrcState::RRC_PSM || m_state == EmtcRrcState::RRC_IDLE)
    {
        if (m_powerModel)
        {
            m_powerModel->WakeUpForMoData();
        }
        if (m_rnti != 0)
        {
            if (m_mac)
            {
                m_mac->SetConnected(m_rnti, m_mac->GetCurrentCeMode(), m_mac->GetCurrentCeLevel());
            }
            if (m_servingEnbMac)
            {
                m_servingEnbMac->SetUeDlReachability(m_rnti, true);
            }
            TransitionRrcState(EmtcRrcState::RRC_CONNECTED);
        }
        else if (m_servingEnbMac)
        {
            StartRandomAccessConnection(m_servingEnbMac);
        }
    }

    bool ok = m_ulRlc->EnqueueSdu(packet);
    if (ok && m_mac)
    {
        m_mac->NotifyUlDataQueued();
    }
    return ok;
}

void
EmtcUeRrc::SetDlPacketRxCallback(DlPacketRxCallback cb)
{
    m_dlRxCb = cb;
}

EmtcRrcState
EmtcUeRrc::GetState() const
{
    return m_state;
}

uint16_t
EmtcUeRrc::GetRnti() const
{
    return m_rnti;
}

Ptr<EmtcRlc>
EmtcUeRrc::GetDlRlc() const
{
    return m_dlRlc;
}

Ptr<EmtcRlc>
EmtcUeRrc::GetUlRlc() const
{
    return m_ulRlc;
}

uint64_t
EmtcUeRrc::GetNtnRlfCount() const
{
    return m_ntnRlfCount;
}

Time
EmtcUeRrc::GetLastRachDelay() const
{
    return m_lastRachDelay;
}

void
EmtcUeRrc::SetT318(Time duration)
{
    m_t318Duration = duration;
}

Time
EmtcUeRrc::GetT318() const
{
    return m_t318Duration;
}

void
EmtcUeRrc::TransitionRrcState(EmtcRrcState newState)
{
    if (newState != EmtcRrcState::RRC_CONNECTED)
    {
        m_t318Event.Cancel();
    }
    if (m_state != newState)
    {
        EmtcRrcState old = m_state;
        m_state = newState;
        m_stateTrace(m_imsi, static_cast<uint8_t>(old), static_cast<uint8_t>(newState));
    }

    // 3GPP TS 36.331 Sec. 7.3: if UE enters RRC_CONNECTED while NTN T317 is already expired
    // (e.g., waking from RRC_IDLE / RRC_PSM) and the satellite is visible, start T318 now.
    if (m_state == EmtcRrcState::RRC_CONNECTED && m_phy && !m_t318Event.IsPending())
    {
        const bool ntnActive =
            m_phy->GetSib31Config().ntnEnabled ||
            (m_phy->GetNtnModel() &&
             m_phy->GetNtnModel()->GetOrbitType() != EmtcNtnOrbitType::TERRESTRIAL);
        if (ntnActive && !m_phy->IsUlSynchronized())
        {
            const EmtcNtnLinkState link = m_phy->GetCurrentNtnLinkState();
            if (link.isVisible)
            {
                NS_LOG_INFO("UE IMSI=" << m_imsi
                                       << " entered RRC_CONNECTED with expired T317; starting T318="
                                       << m_t318Duration.GetMilliSeconds()
                                       << " ms for OTA SIB31 re-acquisition");
                m_t318Event = Simulator::Schedule(m_t318Duration, &EmtcUeRrc::OnT318Expiry, this);
                if (m_servingEnbMac && m_rnti != 0)
                {
                    m_servingEnbMac->SetUeUlSyncStatus(m_rnti, false);
                }
            }
        }
    }
}

void
EmtcUeRrc::OnDlRlcSduRx(Ptr<Packet> packet)
{
    if (!m_dlRxCb.IsNull())
    {
        m_dlRxCb(packet);
    }
}

void
EmtcUeRrc::OnRachResult(bool success,
                        uint16_t rnti,
                        EmtcCeLevel ceLevel,
                        EmtcCeMode ceMode,
                        uint32_t attempts,
                        Time delay)
{
    (void)ceMode;
    m_lastRachDelay = delay;
    m_rachTrace(m_imsi,
                success,
                rnti,
                static_cast<uint8_t>(ceLevel),
                attempts,
                delay.GetSeconds() * 1000.0);

    if (success)
    {
        m_rnti = rnti;
        if (m_powerModel)
        {
            m_powerModel->EnterConnected();
        }
        TransitionRrcState(EmtcRrcState::RRC_CONNECTED);
        if (m_ulRlc && m_ulRlc->GetBufferBytes() > 0 && m_mac)
        {
            m_mac->NotifyUlDataQueued();
        }
    }
    else
    {
        TransitionRrcState(EmtcRrcState::RRC_IDLE);
    }
}

void
EmtcUeRrc::OnPagingRx()
{
    if (m_state == EmtcRrcState::RRC_IDLE && m_rnti != 0)
    {
        if (m_powerModel)
        {
            m_powerModel->EnterConnected();
        }
        if (m_mac)
        {
            m_mac->SetConnected(m_rnti, m_mac->GetCurrentCeMode(), m_mac->GetCurrentCeLevel());
        }
        if (m_servingEnbMac)
        {
            m_servingEnbMac->SetUeDlReachability(m_rnti, true);
        }
        TransitionRrcState(EmtcRrcState::RRC_CONNECTED);
    }
}

void
EmtcUeRrc::OnReachabilityChange(bool reachableForDl, bool inPsm)
{
    if (inPsm)
    {
        if (m_mac)
        {
            m_mac->SetIdle();
        }
        if (m_state != EmtcRrcState::RRC_OUT_OF_COVERAGE)
        {
            TransitionRrcState(EmtcRrcState::RRC_PSM);
        }
    }
    else if (reachableForDl && m_state == EmtcRrcState::RRC_PSM)
    {
        TransitionRrcState(EmtcRrcState::RRC_IDLE);
    }

    if (m_servingEnbMac && m_rnti != 0)
    {
        m_servingEnbMac->SetUeDlReachability(m_rnti, reachableForDl);
    }
}

void
EmtcUeRrc::OnInactivityTimeout()
{
    if (m_state == EmtcRrcState::RRC_CONNECTED)
    {
        if (m_mac)
        {
            m_mac->SetIdle();
        }
        TransitionRrcState(EmtcRrcState::RRC_IDLE);
    }
}

void
EmtcUeRrc::OnTauWakeup()
{
    if (m_state == EmtcRrcState::RRC_PSM)
    {
        TransitionRrcState(EmtcRrcState::RRC_IDLE);
    }
}

void
EmtcUeRrc::ReleaseConnectionOnNtnRlf()
{
    const uint16_t oldRnti = m_rnti;
    if (m_servingEnbMac && oldRnti != 0)
    {
        m_servingEnbMac->SetUeUlSyncStatus(oldRnti, false);
        m_servingEnbMac->SetUeDlReachability(oldRnti, false);
    }
    m_rnti = 0;
    if (m_mac)
    {
        m_mac->ReleaseConnection();
    }
    else if (m_phy)
    {
        m_phy->SetRnti(0);
    }
    if (m_powerModel &&
        (m_state == EmtcRrcState::RRC_CONNECTED || m_state == EmtcRrcState::RRC_CONNECTING))
    {
        m_powerModel->EnterIdle();
    }
}

void
EmtcUeRrc::OnNtnSyncStatusChange(bool isVisible, bool isUlSynced)
{
    if (!isVisible)
    {
        m_t318Event.Cancel();
        if (m_state != EmtcRrcState::RRC_OUT_OF_COVERAGE)
        {
            ++m_ntnRlfCount;
            ReleaseConnectionOnNtnRlf();
            TransitionRrcState(EmtcRrcState::RRC_OUT_OF_COVERAGE);
        }
    }
    else if (isUlSynced)
    {
        // Valid OTA SIB31 decoded while satellite is visible: stop T318 (TS 36.331 Sec. 7.3).
        m_t318Event.Cancel();
        if (m_state == EmtcRrcState::RRC_OUT_OF_COVERAGE)
        {
            // Post-RLF RRC connection was released; camp in RRC_IDLE ready for RACH.
            TransitionRrcState(EmtcRrcState::RRC_IDLE);
        }
    }
    else if (m_state == EmtcRrcState::RRC_CONNECTED && !m_t318Event.IsPending())
    {
        // Satellite visible but T317 expired in RRC_CONNECTED: start T318 (TS 36.331 Sec. 7.3).
        NS_LOG_INFO("UE IMSI=" << m_imsi << " T317 expired; starting T318="
                               << m_t318Duration.GetMilliSeconds()
                               << " ms for OTA SIB31 re-acquisition");
        m_t318Event = Simulator::Schedule(m_t318Duration, &EmtcUeRrc::OnT318Expiry, this);
    }

    if (m_servingEnbMac && m_rnti != 0)
    {
        m_servingEnbMac->SetUeUlSyncStatus(m_rnti, isVisible && isUlSynced);
    }
}

void
EmtcUeRrc::OnT318Expiry()
{
    if (m_state != EmtcRrcState::RRC_CONNECTED)
    {
        return;
    }
    if (m_phy && m_phy->IsUlSynchronized())
    {
        return;
    }

    ++m_ntnRlfCount;
    NS_LOG_INFO("UE IMSI=" << m_imsi << " T318 expired at t=" << Simulator::Now().GetSeconds()
                           << "s without OTA SIB31 re-acquisition; declaring NTN RLF");
    // 3GPP TS 36.331 Sec. 7.3 / 5.3.11 / 5.3.12: release RRC connection and C-RNTI on T318 RLF.
    ReleaseConnectionOnNtnRlf();
    TransitionRrcState(EmtcRrcState::RRC_OUT_OF_COVERAGE);
}

} // namespace ns3
