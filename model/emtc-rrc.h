/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_RRC_H
#define EMTC_RRC_H

#include "emtc-common.h"
#include "emtc-mac.h"
#include "emtc-power-saving.h"
#include "emtc-rlc.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/ipv4-address.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/packet.h"
#include "ns3/traced-callback.h"

#include <cstdint>
#include <map>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief eNB RRC entity managing connected eMTC UEs, per-UE RLC bearers,
 *        IPv4-to-RNTI downlink classification, RACH admission, and NTN SIB31 control.
 */
class EmtcEnbRrc : public Object
{
  public:
    /// Callback invoked when UL IP packet arrives from a UE: (packet, rnti)
    using UlPacketRxCallback = Callback<void, Ptr<Packet>, uint16_t>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcEnbRrc();
    ~EmtcEnbRrc() override;

    void DoDispose() override;

    void SetMac(Ptr<EmtcEnbMac> mac);
    Ptr<EmtcEnbMac> GetMac() const;

    /**
     * @brief Register a UE directly (used by Attach helper or upon RACH completion).
     * @param imsi UE IMSI.
     * @param cat UE category.
     * @param duplex Duplex mode.
     * @param ceMode CE mode.
     * @param ceLevel CE level.
     * @param rntiOverride Optional pre-allocated RNTI (0 to allocate automatically).
     * @return Assigned C-RNTI.
     */
    uint16_t AdmitUe(uint64_t imsi,
                     EmtcUeCategory cat,
                     EmtcDuplexMode duplex,
                     EmtcCeMode ceMode,
                     EmtcCeLevel ceLevel,
                     uint16_t rntiOverride = 0);

    /**
     * @brief Associate a UE's IPv4 address with its C-RNTI for downlink routing.
     * @param ueIpv4 UE IPv4 address.
     * @param rnti UE C-RNTI.
     */
    void MapIpv4ToRnti(Ipv4Address ueIpv4, uint16_t rnti);

    /**
     * @brief Associate a UE's IPv4 address with its IMSI (automatically binds to RNTI after RACH).
     * @param ueIpv4 UE IPv4 address.
     * @param imsi UE IMSI.
     */
    void MapIpv4ToImsi(Ipv4Address ueIpv4, uint64_t imsi);

    /**
     * @brief Send a downlink IP packet toward the destination UE (looked up via IPv4 destination).
     * @param packet IPv4 packet.
     * @return True if enqueued to UE DL RLC, false if unknown UE or buffer full.
     */
    bool SendDlData(Ptr<Packet> packet);

    /**
     * @brief Send a downlink packet directly to a specific RNTI.
     * @param rnti Target UE C-RNTI.
     * @param packet Packet payload.
     * @return True if enqueued.
     */
    bool SendDlDataToRnti(uint16_t rnti, Ptr<Packet> packet);

    /**
     * @brief Set callback invoked when a reassembled UL packet arrives from a UE.
     * @param cb UlPacketRxCallback.
     */
    void SetUlPacketRxCallback(UlPacketRxCallback cb);

    /**
     * @brief Look up C-RNTI by UE IMSI.
     * @param imsi UE IMSI.
     * @return C-RNTI, or 0 if not yet admitted.
     */
    uint16_t GetRntiByImsi(uint64_t imsi) const;

    /**
     * @brief Get number of admitted UEs.
     * @return Connected UE count.
     */
    uint32_t GetNumConnectedUes() const;

  private:
    struct UeRrcContext
    {
        uint64_t imsi{0};
        uint16_t rnti{0};
        Ptr<EmtcRlc> dlRlc;
        Ptr<EmtcRlc> ulRlc;
    };

    void OnRachComplete(uint64_t imsi,
                        uint16_t rnti,
                        EmtcCeLevel ceLevel,
                        EmtcCeMode ceMode,
                        EmtcUeCategory cat,
                        EmtcDuplexMode duplex);
    static void ForwardUlRlcSdu(EmtcEnbRrc* self, uint16_t rnti, Ptr<Packet> packet);
    void OnUlRlcSduRx(uint16_t rnti, Ptr<Packet> packet);

    Ptr<EmtcEnbMac> m_mac;
    std::map<uint16_t, UeRrcContext> m_ueContexts; ///< RNTI -> context
    std::map<uint64_t, uint16_t> m_imsiToRnti;     ///< IMSI -> RNTI
    std::map<Ipv4Address, uint16_t> m_ipv4ToRnti;  ///< UE IPv4 -> RNTI
    std::map<Ipv4Address, uint64_t> m_ipv4ToImsi;  ///< UE IPv4 -> IMSI (pre-RACH binding)
    UlPacketRxCallback m_ulRxCb;
};

/**
 * @ingroup emtc
 * @brief UE RRC entity coordinating RRC states (IDLE / CONNECTING / CONNECTED / PSM / OUT_OF_COVERAGE),
 *        RLC bearers, power saving (DRX/eDRX/PSM), and Rel-17 NTN sync/visibility status.
 */
class EmtcUeRrc : public Object
{
  public:
    /// Callback invoked when DL IP packet arrives from network: (packet)
    using DlPacketRxCallback = Callback<void, Ptr<Packet>>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcUeRrc();
    ~EmtcUeRrc() override;

    void DoDispose() override;

    void SetMac(Ptr<EmtcUeMac> mac);
    Ptr<EmtcUeMac> GetMac() const;

    void SetPhy(Ptr<EmtcUePhy> phy);
    void SetPowerSavingModel(Ptr<EmtcPowerSavingModel> powerModel);
    Ptr<EmtcPowerSavingModel> GetPowerSavingModel() const;

    void SetImsi(uint64_t imsi);
    uint64_t GetImsi() const;

    /**
     * @brief Attach directly to an eNB (connected shortcut, bypassing RACH).
     * @param rnti Assigned C-RNTI.
     * @param ceMode CE Mode A or B.
     * @param ceLevel CE level.
     * @param enbMac Optional eNB MAC pointer read only during initial direct attach for HARQ
     *               defaults.
     */
    void ConnectDirectly(uint16_t rnti,
                         EmtcCeMode ceMode,
                         EmtcCeLevel ceLevel,
                         Ptr<EmtcEnbMac> enbMac = nullptr);

    /**
     * @brief Connect via full 4-step CE-level RACH procedure over the air.
     * @param enbMac Unused compatibility parameter (RACH signaling runs solely over the air).
     * @param forcedCeLevel Optional explicit CE level override.
     */
    void StartRandomAccessConnection(Ptr<EmtcEnbMac> enbMac = nullptr,
                                     std::optional<EmtcCeLevel> forcedCeLevel = std::nullopt);

    /**
     * @brief Send an uplink IP packet, initiating 4-step OTA RACH when in RRC_IDLE or RRC_PSM.
     * @param packet IPv4/IPv6 packet.
     * @return True if queued into UL RLC.
     */
    bool SendUlData(Ptr<Packet> packet);

    void SetDlPacketRxCallback(DlPacketRxCallback cb);

    EmtcRrcState GetState() const;
    uint16_t GetRnti() const;
    Ptr<EmtcRlc> GetDlRlc() const;
    Ptr<EmtcRlc> GetUlRlc() const;

    uint64_t GetNtnRlfCount() const;
    Time GetLastRachDelay() const;

    /**
     * @brief Set TS 36.331 T318 timer duration for OTA SIB31 re-acquisition after T317 expiry.
     * @param duration T318 timer duration.
     */
    void SetT318(Time duration);

    /**
     * @brief Get TS 36.331 T318 timer duration.
     * @return T318 timer duration.
     */
    Time GetT318() const;

  private:
    void TransitionRrcState(EmtcRrcState newState);
    void OnDlRlcSduRx(Ptr<Packet> packet);
    void OnRachResult(bool success,
                      uint16_t rnti,
                      EmtcCeLevel ceLevel,
                      EmtcCeMode ceMode,
                      uint32_t attempts,
                      Time delay);
    void OnPagingRx();
    void OnReachabilityChange(bool reachableForDl, bool inPsm);
    void OnInactivityTimeout();
    void OnTauWakeup();
    void OnNtnSyncStatusChange(bool isVisible, bool isUlSynced);
    /**
     * @brief Handle TS 36.331 T318 expiry when valid OTA SIB31 is not re-acquired in time.
     */
    void OnT318Expiry();
    /**
     * @brief Release local RRC/MAC/PHY/RLC/HARQ connection resources and C-RNTI
     *        (3GPP TS 36.331 Sec. 5.3.8.3 / TS 36.321 Sec. 5.9).
     */
    void ReleaseRrcConnection();
    /**
     * @brief Release local RRC/MAC/PHY connection state upon NTN RLF (TS 36.331 Sec. 5.3.11).
     */
    void ReleaseConnectionOnNtnRlf();

    Ptr<EmtcUeMac> m_mac;
    Ptr<EmtcUePhy> m_phy;
    Ptr<EmtcPowerSavingModel> m_powerModel;
    Ptr<EmtcRlc> m_dlRlc;
    Ptr<EmtcRlc> m_ulRlc;
    Ptr<EmtcHarqEntity> m_dlHarq;

    uint64_t m_imsi{0};
    uint16_t m_rnti{0};
    EmtcRrcState m_state{EmtcRrcState::RRC_IDLE};
    uint64_t m_ntnRlfCount{0};
    Time m_lastRachDelay{Seconds(0.0)};
    Time m_t318Duration{MilliSeconds(1000)}; ///< TS 36.331 T318 SIB31 re-acquisition timer duration
    EventId m_t318Event;                     ///< Active TS 36.331 T318 expiry event

    DlPacketRxCallback m_dlRxCb;

    /// Trace fired on RRC state transitions: (imsi, oldState, newState)
    TracedCallback<uint64_t, uint8_t, uint8_t> m_stateTrace;
    /// Trace fired on RACH completion: (imsi, success, rnti, ceLevel, attempts, delayMs)
    TracedCallback<uint64_t, bool, uint16_t, uint8_t, uint32_t, double> m_rachTrace;
};

} // namespace ns3

#endif // EMTC_RRC_H
