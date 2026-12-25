/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_POWER_SAVING_H
#define EMTC_POWER_SAVING_H

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/traced-callback.h"

#include <array>
#include <cstdint>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief UE radio power consumption state for DRX, eDRX, and PSM energy modeling.
 */
enum class EmtcPowerState : uint8_t
{
    TX = 0,           ///< Active uplink transmission (~220 mA at 23 dBm)
    RX = 1,           ///< Active downlink reception / MPDCCH monitoring (~50 mA)
    IDLE_MONITOR = 2, ///< RRC_IDLE paging / PTW monitoring (~15 mA)
    DRX_SLEEP = 3,    ///< Connected-mode DRX light sleep (~5 mA)
    EDRX_SLEEP = 4,   ///< Extended DRX deep sleep between PTWs (~0.02 mA)
    PSM_SLEEP = 5     ///< Power Saving Mode ultra-deep sleep (~0.003 mA)
};

/**
 * @ingroup emtc
 * @brief Power and energy summary for an eMTC UE.
 */
struct EmtcEnergySummary
{
    double totalEnergyJoules{0.0};       ///< Total energy consumed (J)
    double totalChargeMah{0.0};          ///< Total battery charge consumed (mAh)
    double averagePowerMw{0.0};          ///< Average power draw (mW)
    double estimatedBatteryYears{0.0};   ///< Projected life on a 5 Wh battery (years)
    std::array<double, 6> timeInStateSec{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}}; ///< Seconds per state
};

/**
 * @ingroup emtc
 * @brief 3GPP eMTC UE Power Saving controller implementing C-DRX, eDRX (PTW + cycle),
 *        and PSM (T3324 Active Timer + T3412 Extended TAU Timer) with energy accounting.
 */
class EmtcPowerSavingModel : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcPowerSavingModel();
    ~EmtcPowerSavingModel() override;

    void DoDispose() override;

    /**
     * @brief Notify the power-saving controller of active radio TX or RX activity.
     * @param isTx True for TX, false for RX.
     * @param duration Activity duration (e.g., 1 ms subframe).
     * @param resetInactivity True for user-plane traffic (resets RRC inactivity timer).
     */
    void NotifyRadioActivity(bool isTx, Time duration, bool resetInactivity = true);

    /**
     * @brief Transition into RRC_CONNECTED active monitoring (resets inactivity & PSM timers).
     */
    void EnterConnected();

    /**
     * @brief Transition into RRC_IDLE (starts T3412 and T3324 concurrently if PSM enabled,
     *        or eDRX cycle if eDRX enabled, per 3GPP TS 24.301).
     */
    void EnterIdle();

    /**
     * @brief Wake the UE immediately from PSM or eDRX sleep and suspend idle timers to allow
     *        over-the-air RACH/RRC connection establishment (until EnterConnected() on setup).
     */
    void WakeUpForMoData();

    /**
     * @brief Query whether the UE is currently reachable for downlink paging or scheduling.
     * @return True if in TX, RX, IDLE_MONITOR, or DRX_SLEEP (false during EDRX_SLEEP / PSM_SLEEP).
     */
    bool IsReachableForDl() const;

    /**
     * @brief Query whether the UE is currently in PSM deep sleep.
     * @return True if in PSM_SLEEP.
     */
    bool IsInPsm() const;

    /**
     * @brief Query whether the UE is currently in eDRX sleep outside its Paging Time Window.
     * @return True if in EDRX_SLEEP.
     */
    bool IsInEdrxSleep() const;

    /**
     * @brief Get current power state.
     * @return EmtcPowerState enum.
     */
    EmtcPowerState GetCurrentState() const;

    /**
     * @brief Compute cumulative energy and battery life statistics up to Simulator::Now().
     * @param batteryCapacityWh Reference battery capacity in Watt-hours (default 5.0 Wh).
     * @return EmtcEnergySummary struct.
     */
    EmtcEnergySummary GetEnergySummary(double batteryCapacityWh = 5.0) const;

    /**
     * @brief Register callback invoked when UE enters or leaves PSM / eDRX reachability.
     * @param cb Callback receiving (isReachableForDl, isInPsm).
     */
    void SetReachabilityCallback(Callback<void, bool, bool> cb);

    /**
     * @brief Register callback invoked when RRC inactivity timer expires and UE should enter Idle.
     * @param cb Callback invoked on inactivity timeout.
     */
    void SetInactivityCallback(Callback<void> cb);

    /**
     * @brief Register callback invoked when T3412 expires (periodic TAU wake-up from PSM).
     * @param cb Callback invoked on T3412 expiry.
     */
    void SetTauWakeupCallback(Callback<void> cb);

    // Parameter configuration helpers
    void SetPsmEnabled(bool enabled);
    bool IsPsmEnabled() const;
    void SetT3324(Time t3324);
    void SetT3412(Time t3412);
    void SetEdrxEnabled(bool enabled);
    bool IsEdrxEnabled() const;
    void SetEdrxCycle(Time cycle);
    void SetPagingTimeWindow(Time ptw);
    void SetInactivityTimer(Time timer);

  private:
    /**
     * @brief Accumulate energy elapsed since m_lastStateChangeTime and switch state.
     * @param newState Target EmtcPowerState.
     */
    void TransitionState(EmtcPowerState newState);

    /**
     * @brief Return current draw in mA for a given power state.
     * @param state Power state.
     * @return Current in mA.
     */
    double GetCurrentMa(EmtcPowerState state) const;

    void OnRadioActivityEnd();
    void OnInactivityTimeout();
    void OnT3324Expiry();
    void OnT3412Expiry();
    void OnPtwExpiry();
    void OnEdrxCycleExpiry();
    void CancelTimers();

    EmtcPowerState m_state{EmtcPowerState::IDLE_MONITOR}; ///< Current power state
    Time m_lastStateChangeTime{Seconds(0.0)};             ///< Timestamp of last state transition
    Time m_startTime{Seconds(0.0)};                       ///< Measurement start timestamp
    bool m_isConnected{false};                            ///< Whether UE is RRC_CONNECTED

    // Configurable 3GPP timers and flags
    bool m_psmEnabled{false};                    ///< Enable Rel-12/13 PSM
    Time m_t3324ActiveTimer{Seconds(10.0)};      ///< T3324 Active Timer before PSM
    Time m_t3412ExtendedTau{Seconds(600.0)};     ///< T3412 Extended TAU Timer
    bool m_edrxEnabled{false};                   ///< Enable Rel-13 eDRX
    Time m_edrxCycle{Seconds(20.48)};            ///< eDRX cycle duration
    Time m_pagingTimeWindow{Seconds(2.56)};      ///< eDRX Paging Time Window (PTW)
    bool m_drxEnabled{true};                     ///< Enable connected DRX light sleep
    Time m_rrcInactivityTimer{Seconds(2.0)};     ///< Connected inactivity timer to enter Idle

    // Power model parameters (typical Cat-M1 module at 3.6 V)
    double m_supplyVoltageV{3.6};    ///< Supply voltage (V)
    double m_txCurrentMa{220.0};     ///< TX current at 23 dBm (mA)
    double m_rxCurrentMa{50.0};      ///< RX current (mA)
    double m_idleCurrentMa{15.0};    ///< IDLE monitor current (mA)
    double m_drxCurrentMa{5.0};      ///< Connected DRX sleep current (mA)
    double m_edrxCurrentMa{0.02};    ///< eDRX sleep current (mA)
    double m_psmCurrentMa{0.003};    ///< PSM deep sleep current (mA)

    // Accumulated energy metrics
    double m_totalEnergyJoules{0.0};                  ///< Cumulative energy (J)
    double m_totalChargeMah{0.0};                     ///< Cumulative charge (mAh)
    std::array<double, 6> m_timeInStateSec{{0.0}};    ///< Cumulative time per state (s)

    // Active ns-3 timers
    EventId m_activityEndEvent;
    EventId m_inactivityEvent;
    EventId m_t3324Event;
    EventId m_t3412Event;
    EventId m_ptwEvent;
    EventId m_edrxCycleEvent;

    Callback<void, bool, bool> m_reachabilityCb; ///< Reachability change callback
    Callback<void> m_inactivityCb;               ///< RRC inactivity timeout callback
    Callback<void> m_tauWakeupCb;                ///< T3412 TAU wake-up callback

    /// Trace fired on every state transition: (oldState, newState, totalEnergyJoules)
    TracedCallback<uint8_t, uint8_t, double> m_stateTrace;
};

} // namespace ns3

#endif // EMTC_POWER_SAVING_H
