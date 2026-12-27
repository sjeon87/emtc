/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_SPECTRUM_PHY_H
#define EMTC_SPECTRUM_PHY_H

#include "emtc-spectrum-signal-parameters.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/net-device.h"
#include "ns3/spectrum-channel.h"
#include "ns3/spectrum-phy.h"
#include "ns3/spectrum-value.h"

#include <cstdint>
#include <map>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief SpectrumPhy implementation for eMTC DL and UL channels.
 *
 * Interfaces directly with ns-3 SpectrumChannel (MultiModelSpectrumChannel)
 * to support 3GPP terrestrial and TR 38.811 NTN propagation loss, channel
 * condition, fast fading, propagation delay, and co-channel interference.
 */
class EmtcSpectrumPhy : public SpectrumPhy
{
  public:
    /**
     * @brief Callback invoked when a single subframe signal finishes reception.
     * Parameters: (signalParams, rawSinrLinear, rxPowerDbm)
     */
    using RxEndCallback =
        Callback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>;

    /**
     * @brief Read-only metadata snapshot of a currently in-flight RX signal whose EndRx has not
     *        yet completed.
     */
    struct ActiveRxSignalInfo
    {
        Ptr<const EmtcSpectrumSignalParameters> params; ///< Received signal parameters
        Time startTime{Seconds(0.0)};                   ///< Reception start time (StartRx)
        Time endTime{Seconds(0.0)};                     ///< Scheduled reception end time (EndRx)
    };

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcSpectrumPhy();
    ~EmtcSpectrumPhy() override;

    void DoDispose() override;

    // SpectrumPhy overrides
    void SetDevice(Ptr<NetDevice> d) override;
    Ptr<NetDevice> GetDevice() const override;
    void SetMobility(Ptr<MobilityModel> m) override;
    Ptr<MobilityModel> GetMobility() const override;
    void SetChannel(Ptr<SpectrumChannel> c) override;
    Ptr<const SpectrumModel> GetRxSpectrumModel() const override;
    Ptr<Object> GetAntenna() const override;
    void StartRx(Ptr<SpectrumSignalParameters> params) override;

    /**
     * @brief Set the antenna object (AntennaModel or PhasedArrayModel).
     * @param antenna Pointer to the antenna object.
     */
    void SetAntenna(Ptr<Object> antenna);

    /**
     * @brief Configure the receiver SpectrumModel and thermal noise PSD.
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param numPrbs System bandwidth in PRBs.
     * @param noiseFigureDb Receiver noise figure in dB.
     */
    void ConfigureSpectrum(double centerFreqHz, uint16_t numPrbs, double noiseFigureDb);

    /**
     * @brief Transmit an eMTC signal burst onto the attached SpectrumChannel.
     * @param params Signal parameters including PSD and duration.
     * @return True if transmitted on channel, false if channel is null.
     */
    bool StartTx(Ptr<EmtcSpectrumSignalParameters> params);

    /**
     * @brief Register callback notified when a signal completes reception.
     * @param cb RxEndCallback.
     */
    void SetRxEndCallback(RxEndCallback cb);

    /**
     * @brief Set extra deterministic attenuation applied on RX (e.g., O2I penetration test).
     * @param lossDb Extra loss in dB (>= 0).
     */
    void SetExtraRxLossDb(double lossDb);

    /**
     * @brief Get extra RX attenuation in dB.
     * @return Extra loss in dB.
     */
    double GetExtraRxLossDb() const;

    /**
     * @brief Get attached SpectrumChannel.
     * @return Pointer to SpectrumChannel.
     */
    Ptr<SpectrumChannel> GetChannel() const;

    /**
     * @brief Get snapshots of all currently active in-flight RX signals whose EndRx has not yet
     *        completed (including signals at t == endTime before EndRx executes).
     *
     * @return Vector of ActiveRxSignalInfo entries.
     */
    std::vector<ActiveRxSignalInfo> GetActiveRxSignals() const;

  private:
    struct ActiveRxSignal
    {
        uint64_t id{0};
        Ptr<EmtcSpectrumSignalParameters> params;
        Ptr<SpectrumValue> rxPsd;
        Time startTime{Seconds(0.0)}; ///< Reception start time (StartRx)
        Time endTime{Seconds(0.0)};   ///< Scheduled reception end time (EndRx)
        EventId endEvent;
    };

    void EndRx(uint64_t signalId);

    Ptr<NetDevice> m_device;                ///< Owning NetDevice
    Ptr<MobilityModel> m_mobility;          ///< Node mobility model
    Ptr<SpectrumChannel> m_channel;         ///< Attached SpectrumChannel
    Ptr<Object> m_antenna;                  ///< AntennaModel or PhasedArrayModel
    Ptr<const SpectrumModel> m_rxModel;     ///< Expected RX SpectrumModel
    Ptr<SpectrumValue> m_noisePsd;          ///< Receiver thermal noise PSD (W/Hz)
    double m_extraRxLossDb{0.0};            ///< Optional extra attenuation (dB)
    uint64_t m_nextSignalId{1};             ///< Monotonic RX signal ID
    std::map<uint64_t, ActiveRxSignal> m_activeRxSignals; ///< Concurrent RX signals for interference
    RxEndCallback m_rxEndCb;                ///< Upper PHY callback
};

} // namespace ns3

#endif // EMTC_SPECTRUM_PHY_H
