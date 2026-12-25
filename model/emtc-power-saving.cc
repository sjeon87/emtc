/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-power-saving.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcPowerSavingModel");

NS_OBJECT_ENSURE_REGISTERED(EmtcPowerSavingModel);

TypeId
EmtcPowerSavingModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcPowerSavingModel")
            .SetParent<Object>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcPowerSavingModel>()
            .AddAttribute("PsmEnabled",
                          "Enable 3GPP Power Saving Mode (T3324 / T3412)",
                          BooleanValue(false),
                          MakeBooleanAccessor(&EmtcPowerSavingModel::m_psmEnabled),
                          MakeBooleanChecker())
            .AddAttribute("T3324ActiveTimer",
                          "PSM Active Timer T3324 before entering deep sleep",
                          TimeValue(Seconds(10.0)),
                          MakeTimeAccessor(&EmtcPowerSavingModel::m_t3324ActiveTimer),
                          MakeTimeChecker(MilliSeconds(10)))
            .AddAttribute("T3412ExtendedTau",
                          "PSM Extended Tracking Area Update timer T3412",
                          TimeValue(Seconds(600.0)),
                          MakeTimeAccessor(&EmtcPowerSavingModel::m_t3412ExtendedTau),
                          MakeTimeChecker(MilliSeconds(100)))
            .AddAttribute("EdrxEnabled",
                          "Enable 3GPP Idle-mode Extended DRX (eDRX)",
                          BooleanValue(false),
                          MakeBooleanAccessor(&EmtcPowerSavingModel::m_edrxEnabled),
                          MakeBooleanChecker())
            .AddAttribute("EdrxCycle",
                          "eDRX cycle duration",
                          TimeValue(Seconds(20.48)),
                          MakeTimeAccessor(&EmtcPowerSavingModel::m_edrxCycle),
                          MakeTimeChecker(MilliSeconds(20)))
            .AddAttribute("PagingTimeWindow",
                          "eDRX Paging Time Window (PTW) duration",
                          TimeValue(Seconds(2.56)),
                          MakeTimeAccessor(&EmtcPowerSavingModel::m_pagingTimeWindow),
                          MakeTimeChecker(MilliSeconds(10)))
            .AddAttribute("DrxEnabled",
                          "Enable connected-mode DRX light sleep between activities",
                          BooleanValue(true),
                          MakeBooleanAccessor(&EmtcPowerSavingModel::m_drxEnabled),
                          MakeBooleanChecker())
            .AddAttribute("RrcInactivityTimer",
                          "Connected-mode inactivity timer before transitioning to RRC_IDLE",
                          TimeValue(Seconds(2.0)),
                          MakeTimeAccessor(&EmtcPowerSavingModel::m_rrcInactivityTimer),
                          MakeTimeChecker(MilliSeconds(50)))
            .AddAttribute("SupplyVoltageV",
                          "UE supply voltage in Volts",
                          DoubleValue(3.6),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_supplyVoltageV),
                          MakeDoubleChecker<double>(0.1))
            .AddAttribute("TxCurrentMa",
                          "UE TX current draw in mA",
                          DoubleValue(220.0),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_txCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("RxCurrentMa",
                          "UE RX current draw in mA",
                          DoubleValue(50.0),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_rxCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("IdleCurrentMa",
                          "UE IDLE monitor current draw in mA",
                          DoubleValue(15.0),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_idleCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("DrxCurrentMa",
                          "UE connected DRX sleep current draw in mA",
                          DoubleValue(5.0),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_drxCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("EdrxCurrentMa",
                          "UE eDRX sleep current draw in mA",
                          DoubleValue(0.02),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_edrxCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("PsmCurrentMa",
                          "UE PSM deep sleep current draw in mA",
                          DoubleValue(0.003),
                          MakeDoubleAccessor(&EmtcPowerSavingModel::m_psmCurrentMa),
                          MakeDoubleChecker<double>(0.0))
            .AddTraceSource("PowerStateChange",
                            "Fired when UE power state changes (oldState, newState, energyJoules)",
                            MakeTraceSourceAccessor(&EmtcPowerSavingModel::m_stateTrace),
                            "ns3::TracedCallback::Uint8Uint8Double");
    return tid;
}

EmtcPowerSavingModel::EmtcPowerSavingModel()
{
    NS_LOG_FUNCTION(this);
    m_startTime = Simulator::Now();
    m_lastStateChangeTime = m_startTime;
}

EmtcPowerSavingModel::~EmtcPowerSavingModel()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcPowerSavingModel::DoDispose()
{
    NS_LOG_FUNCTION(this);
    CancelTimers();
    m_reachabilityCb.Nullify();
    m_inactivityCb.Nullify();
    m_tauWakeupCb.Nullify();
    Object::DoDispose();
}

void
EmtcPowerSavingModel::CancelTimers()
{
    m_activityEndEvent.Cancel();
    m_inactivityEvent.Cancel();
    m_t3324Event.Cancel();
    m_t3412Event.Cancel();
    m_ptwEvent.Cancel();
    m_edrxCycleEvent.Cancel();
}

double
EmtcPowerSavingModel::GetCurrentMa(EmtcPowerState state) const
{
    switch (state)
    {
    case EmtcPowerState::TX:
        return m_txCurrentMa;
    case EmtcPowerState::RX:
        return m_rxCurrentMa;
    case EmtcPowerState::IDLE_MONITOR:
        return m_idleCurrentMa;
    case EmtcPowerState::DRX_SLEEP:
        return m_drxCurrentMa;
    case EmtcPowerState::EDRX_SLEEP:
        return m_edrxCurrentMa;
    case EmtcPowerState::PSM_SLEEP:
        return m_psmCurrentMa;
    }
    return m_idleCurrentMa;
}

void
EmtcPowerSavingModel::TransitionState(EmtcPowerState newState)
{
    Time now = Simulator::Now();
    double dtSec = std::max(0.0, (now - m_lastStateChangeTime).GetSeconds());
    if (dtSec > 0.0)
    {
        double currentMa = GetCurrentMa(m_state);
        double powerWatts = (currentMa * 1e-3) * m_supplyVoltageV;
        m_totalEnergyJoules += powerWatts * dtSec;
        m_totalChargeMah += currentMa * (dtSec / 3600.0);
        m_timeInStateSec[static_cast<std::size_t>(m_state)] += dtSec;
    }
    m_lastStateChangeTime = now;

    if (m_state != newState)
    {
        EmtcPowerState oldState = m_state;
        bool wasReachable = IsReachableForDl();
        bool wasPsm = IsInPsm();

        m_state = newState;
        m_stateTrace(static_cast<uint8_t>(oldState),
                     static_cast<uint8_t>(newState),
                     m_totalEnergyJoules);

        bool nowReachable = IsReachableForDl();
        bool nowPsm = IsInPsm();
        if ((wasReachable != nowReachable || wasPsm != nowPsm) && !m_reachabilityCb.IsNull())
        {
            m_reachabilityCb(nowReachable, nowPsm);
        }
    }
}

void
EmtcPowerSavingModel::NotifyRadioActivity(bool isTx, Time duration, bool resetInactivity)
{
    TransitionState(isTx ? EmtcPowerState::TX : EmtcPowerState::RX);

    m_activityEndEvent.Cancel();
    m_activityEndEvent =
        Simulator::Schedule(duration, &EmtcPowerSavingModel::OnRadioActivityEnd, this);

    if (resetInactivity && m_isConnected && (m_psmEnabled || m_edrxEnabled))
    {
        m_inactivityEvent.Cancel();
        m_inactivityEvent = Simulator::Schedule(m_rrcInactivityTimer,
                                                &EmtcPowerSavingModel::OnInactivityTimeout,
                                                this);
    }
}

void
EmtcPowerSavingModel::OnRadioActivityEnd()
{
    if (m_isConnected)
    {
        TransitionState(m_drxEnabled ? EmtcPowerState::DRX_SLEEP : EmtcPowerState::RX);
    }
    else
    {
        TransitionState(EmtcPowerState::IDLE_MONITOR);
    }
}

void
EmtcPowerSavingModel::EnterConnected()
{
    NS_LOG_FUNCTION(this);
    m_isConnected = true;
    m_t3324Event.Cancel();
    m_t3412Event.Cancel();
    m_ptwEvent.Cancel();
    m_edrxCycleEvent.Cancel();

    TransitionState(EmtcPowerState::RX);

    if (m_psmEnabled || m_edrxEnabled)
    {
        m_inactivityEvent.Cancel();
        m_inactivityEvent = Simulator::Schedule(m_rrcInactivityTimer,
                                                &EmtcPowerSavingModel::OnInactivityTimeout,
                                                this);
    }
}

void
EmtcPowerSavingModel::EnterIdle()
{
    NS_LOG_FUNCTION(this);
    m_isConnected = false;
    m_activityEndEvent.Cancel();
    m_inactivityEvent.Cancel();
    m_t3324Event.Cancel();
    m_t3412Event.Cancel();
    m_ptwEvent.Cancel();
    m_edrxCycleEvent.Cancel();

    TransitionState(EmtcPowerState::IDLE_MONITOR);

    if (m_psmEnabled)
    {
        // 3GPP TS 24.301 Sec. 5.3.11 / Table 10.2.2: start T3412 and T3324 concurrently on
        // RRC_IDLE entry; skip T3324 when T3412 <= T3324 so TAU runs directly at T3412 expiry.
        m_t3412Event =
            Simulator::Schedule(m_t3412ExtendedTau, &EmtcPowerSavingModel::OnT3412Expiry, this);
        if (m_t3324ActiveTimer < m_t3412ExtendedTau)
        {
            m_t3324Event = Simulator::Schedule(m_t3324ActiveTimer,
                                               &EmtcPowerSavingModel::OnT3324Expiry,
                                               this);
        }
    }

    if (m_edrxEnabled)
    {
        Time ptw = std::min(m_pagingTimeWindow, m_edrxCycle);
        m_ptwEvent = Simulator::Schedule(ptw, &EmtcPowerSavingModel::OnPtwExpiry, this);
    }
}

void
EmtcPowerSavingModel::WakeUpForMoData()
{
    NS_LOG_FUNCTION(this);
    m_isConnected = false;
    m_activityEndEvent.Cancel();
    m_inactivityEvent.Cancel();
    m_t3324Event.Cancel();
    m_t3412Event.Cancel();
    m_ptwEvent.Cancel();
    m_edrxCycleEvent.Cancel();

    TransitionState(EmtcPowerState::RX);
}

void
EmtcPowerSavingModel::OnInactivityTimeout()
{
    NS_LOG_FUNCTION(this);
    if (!m_isConnected)
    {
        return;
    }
    EnterIdle();
    if (!m_inactivityCb.IsNull())
    {
        m_inactivityCb();
    }
}

void
EmtcPowerSavingModel::OnT3324Expiry()
{
    NS_LOG_FUNCTION(this);
    if (m_isConnected || !m_psmEnabled)
    {
        return;
    }
    m_activityEndEvent.Cancel();
    m_ptwEvent.Cancel();
    m_edrxCycleEvent.Cancel();
    TransitionState(EmtcPowerState::PSM_SLEEP);
}

void
EmtcPowerSavingModel::OnT3412Expiry()
{
    NS_LOG_FUNCTION(this);
    if (m_isConnected || !m_psmEnabled)
    {
        return;
    }
    // Periodic TAU wake-up (TS 24.301): exit sleep and notify RRC to execute OTA TAU signaling.
    EnterIdle();
    if (!m_tauWakeupCb.IsNull())
    {
        m_tauWakeupCb();
    }
}

void
EmtcPowerSavingModel::OnPtwExpiry()
{
    NS_LOG_FUNCTION(this);
    if (m_isConnected || !m_edrxEnabled || m_state == EmtcPowerState::PSM_SLEEP)
    {
        return;
    }
    m_activityEndEvent.Cancel();
    TransitionState(EmtcPowerState::EDRX_SLEEP);
    Time sleepTime = (m_edrxCycle > m_pagingTimeWindow) ? (m_edrxCycle - m_pagingTimeWindow)
                                                        : MilliSeconds(10);
    m_edrxCycleEvent =
        Simulator::Schedule(sleepTime, &EmtcPowerSavingModel::OnEdrxCycleExpiry, this);
}

void
EmtcPowerSavingModel::OnEdrxCycleExpiry()
{
    NS_LOG_FUNCTION(this);
    if (m_isConnected || !m_edrxEnabled || m_state == EmtcPowerState::PSM_SLEEP)
    {
        return;
    }
    TransitionState(EmtcPowerState::IDLE_MONITOR);
    Time ptw = std::min(m_pagingTimeWindow, m_edrxCycle);
    m_ptwEvent = Simulator::Schedule(ptw, &EmtcPowerSavingModel::OnPtwExpiry, this);
}

bool
EmtcPowerSavingModel::IsReachableForDl() const
{
    return m_state != EmtcPowerState::EDRX_SLEEP && m_state != EmtcPowerState::PSM_SLEEP;
}

bool
EmtcPowerSavingModel::IsInPsm() const
{
    return m_state == EmtcPowerState::PSM_SLEEP;
}

bool
EmtcPowerSavingModel::IsInEdrxSleep() const
{
    return m_state == EmtcPowerState::EDRX_SLEEP;
}

EmtcPowerState
EmtcPowerSavingModel::GetCurrentState() const
{
    return m_state;
}

EmtcEnergySummary
EmtcPowerSavingModel::GetEnergySummary(double batteryCapacityWh) const
{
    EmtcEnergySummary summary;
    Time now = Simulator::Now();
    double tailSec = std::max(0.0, (now - m_lastStateChangeTime).GetSeconds());
    double currentMa = GetCurrentMa(m_state);
    double tailJoules = (currentMa * 1e-3) * m_supplyVoltageV * tailSec;
    double tailMah = currentMa * (tailSec / 3600.0);

    summary.totalEnergyJoules = m_totalEnergyJoules + tailJoules;
    summary.totalChargeMah = m_totalChargeMah + tailMah;
    summary.timeInStateSec = m_timeInStateSec;
    summary.timeInStateSec[static_cast<std::size_t>(m_state)] += tailSec;

    double totalSec = std::max(1e-9, (now - m_startTime).GetSeconds());
    double avgPowerW = summary.totalEnergyJoules / totalSec;
    summary.averagePowerMw = avgPowerW * 1000.0;

    if (avgPowerW > 0.0)
    {
        double batteryJoules = batteryCapacityWh * 3600.0;
        double lifeSec = batteryJoules / avgPowerW;
        summary.estimatedBatteryYears = lifeSec / (365.25 * 86400.0);
    }

    return summary;
}

void
EmtcPowerSavingModel::SetReachabilityCallback(Callback<void, bool, bool> cb)
{
    m_reachabilityCb = cb;
}

void
EmtcPowerSavingModel::SetInactivityCallback(Callback<void> cb)
{
    m_inactivityCb = cb;
}

void
EmtcPowerSavingModel::SetTauWakeupCallback(Callback<void> cb)
{
    m_tauWakeupCb = cb;
}

void
EmtcPowerSavingModel::SetPsmEnabled(bool enabled)
{
    m_psmEnabled = enabled;
}

bool
EmtcPowerSavingModel::IsPsmEnabled() const
{
    return m_psmEnabled;
}

void
EmtcPowerSavingModel::SetT3324(Time t3324)
{
    m_t3324ActiveTimer = t3324;
}

void
EmtcPowerSavingModel::SetT3412(Time t3412)
{
    m_t3412ExtendedTau = t3412;
}

void
EmtcPowerSavingModel::SetEdrxEnabled(bool enabled)
{
    m_edrxEnabled = enabled;
}

bool
EmtcPowerSavingModel::IsEdrxEnabled() const
{
    return m_edrxEnabled;
}

void
EmtcPowerSavingModel::SetEdrxCycle(Time cycle)
{
    m_edrxCycle = cycle;
}

void
EmtcPowerSavingModel::SetPagingTimeWindow(Time ptw)
{
    m_pagingTimeWindow = ptw;
}

void
EmtcPowerSavingModel::SetInactivityTimer(Time timer)
{
    m_rrcInactivityTimer = timer;
}

} // namespace ns3
