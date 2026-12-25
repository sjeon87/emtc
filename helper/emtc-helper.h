/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_HELPER_H
#define EMTC_HELPER_H

#include "ns3/attribute.h"
#include "ns3/emtc-common.h"
#include "ns3/emtc-core-gateway.h"
#include "ns3/emtc-net-device.h"
#include "ns3/emtc-ntn-model.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/object-factory.h"
#include "ns3/object.h"
#include "ns3/spectrum-channel.h"

#include <cstdint>
#include <optional>
#include <string>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief High-level helper for building Terrestrial (TN) and Non-Terrestrial (NTN)
 *        3GPP (e)MTC simulations in ns-3.
 */
class EmtcHelper : public Object
{
  public:
    static TypeId GetTypeId();

    EmtcHelper();
    ~EmtcHelper() override;

    void DoDispose() override;

    /**
     * @brief Configure carrier center frequencies and LTE/eMTC system bandwidth in PRBs.
     * @param dlFreqHz DL carrier center frequency in Hz.
     * @param ulFreqHz UL carrier center frequency in Hz.
     * @param systemPrbs System bandwidth in PRBs (6, 15, 25, 50, 75, 100).
     */
    void SetCarrierConfiguration(double dlFreqHz, double ulFreqHz, uint16_t systemPrbs);

    /**
     * @brief Set scheduler TypeId string (e.g., "ns3::EmtcRrScheduler", "ns3::EmtcPfScheduler",
     *        "ns3::EmtcCeAwareScheduler").
     * @param type Scheduler TypeId name.
     */
    void SetSchedulerType(const std::string& type);

    /**
     * @brief Set propagation loss model TypeId for DL and UL SpectrumChannels.
     * @param type PropagationLossModel TypeId name (e.g., "ns3::LogDistancePropagationLossModel",
     *             "ns3::ThreeGppUmaPropagationLossModel", "ns3::ThreeGppNTNRuralPropagationLossModel").
     */
    void SetPathlossModelType(const std::string& type);

    /**
     * @brief Set an attribute on the propagation loss model factory.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetPathlossModelAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set propagation delay model TypeId (default: "ns3::ConstantSpeedPropagationDelayModel").
     * @param type PropagationDelayModel TypeId name.
     */
    void SetPropagationDelayModelType(const std::string& type);

    /**
     * @brief Explicitly provide pre-configured DL and UL SpectrumChannels (e.g., from EmtcNtnHelper).
     * @param dlChannel Downlink SpectrumChannel.
     * @param ulChannel Uplink SpectrumChannel.
     */
    void SetChannels(Ptr<SpectrumChannel> dlChannel, Ptr<SpectrumChannel> ulChannel);

    Ptr<SpectrumChannel> GetDlChannel() const;
    Ptr<SpectrumChannel> GetUlChannel() const;

    /**
     * @brief Set satellite/eNB antenna gain in dBi (applied via IsotropicAntennaModel unless custom antenna set).
     * @param gainDbi eNB/satellite antenna gain in dBi.
     */
    void SetEnbAntennaGainDbi(double gainDbi);

    /**
     * @brief Set UE antenna gain in dBi.
     * @param gainDbi UE antenna gain in dBi.
     */
    void SetUeAntennaGainDbi(double gainDbi);

    /**
     * @brief Set eNB TX power and noise figure.
     * @param txPowerDbm TX power in dBm.
     * @param noiseFigureDb Receiver noise figure in dB.
     */
    void SetEnbRadioParameters(double txPowerDbm, double noiseFigureDb = 5.0);

    /**
     * @brief Set UE TX power and noise figure.
     * @param txPowerDbm TX power in dBm (e.g., 23.0 dBm Power Class 3, or 20.0 dBm Class 5).
     * @param noiseFigureDb Receiver noise figure in dB (default 7.0 dB).
     */
    void SetUeRadioParameters(double txPowerDbm, double noiseFigureDb = 7.0);

    /**
     * @brief Set default UE category (Cat-M1 or Cat-M2) and duplex mode (HD-FDD or FD-FDD).
     * @param cat UE category.
     * @param duplex Duplex mode.
     */
    void SetUeCapabilities(EmtcUeCategory cat, EmtcDuplexMode duplex);

    /**
     * @brief Configure default HARQ parameters (1..10 LTE eMTC processes, max retx, feedback toggle).
     * @param numProcesses Number of HARQ processes (clamped per UE CE mode and duplex mode).
     * @param maxRetx Max HARQ retransmissions.
     * @param feedbackEnabled Default HARQ feedback enabled flag.
     */
    void SetHarqConfiguration(uint8_t numProcesses, uint8_t maxRetx, bool feedbackEnabled);

    /**
     * @brief Attach an EmtcNtnModel for Rel-17 IoT-NTN operation.
     * @param ntnModel Configured EmtcNtnModel instance.
     */
    void SetNtnModel(Ptr<EmtcNtnModel> ntnModel);

    /**
     * @brief Get attached EmtcNtnModel (null for terrestrial mode).
     * @return Pointer to EmtcNtnModel.
     */
    Ptr<EmtcNtnModel> GetNtnModel() const;

    /**
     * @brief Set optional extra RX attenuation on DL/UL SpectrumPhys (useful for MCL testing).
     * @param extraLossDb Extra loss in dB.
     */
    void SetExtraChannelLossDb(double extraLossDb);

    /**
     * @brief Install EmtcEnbNetDevice on each node in enbNodes.
     * @param enbNodes eNB/satellite nodes.
     * @return NetDeviceContainer of installed EmtcEnbNetDevices.
     */
    NetDeviceContainer InstallEnbDevice(NodeContainer enbNodes);

    /**
     * @brief Install EmtcUeNetDevice on each node in ueNodes.
     * @param ueNodes UE nodes.
     * @return NetDeviceContainer of installed EmtcUeNetDevices.
     */
    NetDeviceContainer InstallUeDevice(NodeContainer ueNodes);

    /**
     * @brief Attach UE(s) directly to an eNB in RRC_CONNECTED state (bypassing RACH).
     * @param ueDevs Container of UE devices.
     * @param enbDev Serving eNB device.
     * @param ceMode Initial CE Mode A or B.
     * @param ceLevel Initial CE level.
     */
    void Attach(const NetDeviceContainer& ueDevs,
                Ptr<NetDevice> enbDev,
                EmtcCeMode ceMode = EmtcCeMode::CE_MODE_A,
                EmtcCeLevel ceLevel = EmtcCeLevel::CE_LEVEL_0);

    /**
     * @brief Attach a single UE directly to an eNB in RRC_CONNECTED state.
     * @param ueDev UE device.
     * @param enbDev Serving eNB device.
     * @param ceMode CE Mode A or B.
     * @param ceLevel CE level.
     */
    void Attach(Ptr<NetDevice> ueDev,
                Ptr<NetDevice> enbDev,
                EmtcCeMode ceMode = EmtcCeMode::CE_MODE_A,
                EmtcCeLevel ceLevel = EmtcCeLevel::CE_LEVEL_0);

    /**
     * @brief Trigger realistic 4-step CE-level RACH attachment for UEs toward an eNB.
     * @param ueDevs Container of UE devices.
     * @param enbDev Serving eNB device.
     * @param startTime Simulation time to start RACH (allows SIB1-BR/SIB31 reception first).
     * @param stagger Delay added between consecutive UEs (0 = simultaneous RACH for collision testing).
     * @param forcedCeLevel Optional explicit CE level override.
     */
    void AttachViaRach(const NetDeviceContainer& ueDevs,
                       Ptr<NetDevice> enbDev,
                       Time startTime = MilliSeconds(100),
                       Time stagger = MilliSeconds(10),
                       std::optional<EmtcCeLevel> forcedCeLevel = std::nullopt);

    /**
     * @brief Enable Power Saving Mode (PSM) on a UE device.
     * @param ueDev Target EmtcUeNetDevice.
     * @param t3324 T3324 Active Timer.
     * @param t3412 T3412 Extended TAU Timer.
     * @param inactivityTimer RRC connected inactivity timer.
     */
    static void EnablePsm(Ptr<NetDevice> ueDev,
                          Time t3324,
                          Time t3412,
                          Time inactivityTimer = Seconds(1.0));

    /**
     * @brief Enable Idle-mode Extended DRX (eDRX) on a UE device.
     * @param ueDev Target EmtcUeNetDevice.
     * @param edrxCycle eDRX cycle duration.
     * @param ptw Paging Time Window duration.
     * @param inactivityTimer RRC connected inactivity timer.
     */
    static void EnableEdrx(Ptr<NetDevice> ueDev,
                           Time edrxCycle,
                           Time ptw,
                           Time inactivityTimer = Seconds(1.0));

    /**
     * @brief Assign deterministic random streams across helper, channels, and installed devices.
     * @param devs Container of devices.
     * @param stream Starting stream number.
     * @return Number of streams consumed.
     */
    int64_t AssignStreams(const NetDeviceContainer& devs, int64_t stream);

  private:
    void EnsureChannelsInitialized();
    Ptr<Object> CreateAntenna(double gainDbi) const;

    Ptr<SpectrumChannel> m_dlChannel;
    Ptr<SpectrumChannel> m_ulChannel;
    Ptr<EmtcNtnModel> m_ntnModel;

    ObjectFactory m_schedulerFactory;
    ObjectFactory m_pathlossFactory;
    ObjectFactory m_delayFactory;

    double m_dlCarrierFreqHz{1.8e9};
    double m_ulCarrierFreqHz{1.71e9};
    uint16_t m_systemPrbs{25};

    double m_enbTxPowerDbm{43.0};
    double m_enbNoiseFigureDb{5.0};
    double m_enbAntennaGainDbi{15.0};

    double m_ueTxPowerDbm{23.0};
    double m_ueNoiseFigureDb{7.0};
    double m_ueAntennaGainDbi{0.0};

    double m_extraChannelLossDb{0.0};

    EmtcUeCategory m_ueCategory{EmtcUeCategory::CAT_M1};
    EmtcDuplexMode m_duplexMode{EmtcDuplexMode::HD_FDD};
    uint8_t m_numHarqProcesses{8};
    uint8_t m_harqMaxRetx{3};
    bool m_harqFeedbackEnabled{true};

    uint16_t m_nextCellId{1};
    uint64_t m_nextImsi{1};
};

} // namespace ns3

#endif // EMTC_HELPER_H
