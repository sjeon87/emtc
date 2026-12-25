/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_SPECTRUM_VALUE_HELPER_H
#define EMTC_SPECTRUM_VALUE_HELPER_H

#include "ns3/spectrum-model.h"
#include "ns3/spectrum-value.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Helper for constructing LTE/eMTC SpectrumModel and narrowband Power Spectral Density
 *        (PSD) objects in W/Hz.
 */
class EmtcSpectrumValueHelper
{
  public:
    /**
     * @brief Get or create a cached SpectrumModel for a carrier frequency and PRB count.
     * @param centerFreqHz Carrier center frequency in Hz (e.g., 2.0e9 Hz for S-band NTN or
     *                     800e6/900e6/1.8e9 Hz for TN).
     * @param numPrbs System bandwidth in PRBs (6, 15, 25, 50, 75, 100).
     * @return Pointer to the SpectrumModel (one 180 kHz band per PRB).
     */
    static Ptr<SpectrumModel> GetSpectrumModel(double centerFreqHz, uint16_t numPrbs);

    /**
     * @brief Create a TX Power Spectral Density (W/Hz) distributed uniformly across active PRBs
     *        (e.g., UE uplink Power Class 3 per 3GPP TS 36.101).
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param numPrbs Total system PRBs.
     * @param txPowerDbm Total transmit power in dBm across the active PRBs.
     * @param activePrbs Indices of active PRBs receiving power.
     * @return Allocated SpectrumValue in W/Hz.
     */
    static Ptr<SpectrumValue> CreateTxPowerSpectralDensity(
        double centerFreqHz,
        uint16_t numPrbs,
        double txPowerDbm,
        const std::vector<uint16_t>& activePrbs);

    /**
     * @brief Create a downlink eNB TX Power Spectral Density (W/Hz) enforcing the rated total
     *        carrier TX power budget across all system PRBs (3GPP TS 36.104).
     *
     * Distributes @p txPowerDbm uniformly across the full @p numPrbs carrier bandwidth so per-RE
     * EPRE stays constant and concurrent multi-narrowband transmissions stay within the carrier
     * power budget. Only @p activePrbs are energized.
     *
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param numPrbs Total system PRBs (carrier bandwidth).
     * @param txPowerDbm Rated total eNB carrier transmit power in dBm.
     * @param activePrbs Indices of active PRBs receiving power.
     * @return Allocated SpectrumValue in W/Hz.
     */
    static Ptr<SpectrumValue> CreateDlTxPowerSpectralDensity(
        double centerFreqHz,
        uint16_t numPrbs,
        double txPowerDbm,
        const std::vector<uint16_t>& activePrbs);

    /**
     * @brief Create a receiver thermal noise Power Spectral Density (W/Hz).
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param numPrbs Total system PRBs.
     * @param noiseFigureDb Receiver noise figure in dB (e.g., 5 dB eNB, 7-9 dB eMTC UE).
     * @return Allocated thermal noise SpectrumValue in W/Hz.
     */
    static Ptr<SpectrumValue> CreateNoisePowerSpectralDensity(double centerFreqHz,
                                                              uint16_t numPrbs,
                                                              double noiseFigureDb);

    /**
     * @brief Compute average linear SINR over a subset of PRBs given signal, noise, and
     *        interference PSDs.
     * @param rxSignalPsd Received signal PSD (W/Hz).
     * @param noisePsd Thermal noise PSD (W/Hz).
     * @param interferencePsd Co-channel interference PSD (W/Hz), may be null.
     * @param prbs PRB indices to average over.
     * @return Mean linear SINR across the specified PRBs.
     */
    static double ComputeAverageSinrLinear(Ptr<const SpectrumValue> rxSignalPsd,
                                           Ptr<const SpectrumValue> noisePsd,
                                           Ptr<const SpectrumValue> interferencePsd,
                                           const std::vector<uint16_t>& prbs);

    /**
     * @brief Compute received power in dBm across specified PRBs from a PSD.
     * @param rxSignalPsd Received signal PSD (W/Hz).
     * @param prbs PRB indices to sum power over.
     * @return Total power in dBm across the PRBs.
     */
    static double ComputeRxPowerDbm(Ptr<const SpectrumValue> rxSignalPsd,
                                    const std::vector<uint16_t>& prbs);

    /**
     * @brief Compute per-RE Reference Signal Received Power (RSRP) in dBm per 3GPP TS 36.214
     *        Sec. 5.1.1 as the linear average power per 15 kHz resource element across @p prbs.
     * @param rxSignalPsd Received signal PSD (W/Hz).
     * @param prbs PRB indices over which to average per-RE power.
     * @return Per-RE RSRP in dBm (-200.0 dBm if input is empty or non-positive).
     */
    static double ComputeRsrpDbm(Ptr<const SpectrumValue> rxSignalPsd,
                                 const std::vector<uint16_t>& prbs);

    /**
     * @brief Convert wideband received power integrated across @p numPrbs PRBs into per-RE RSRP
     *        in dBm per 3GPP TS 36.214 Sec. 5.1.1.
     * @param rxPowerDbm Total integrated received power in dBm across @p numPrbs PRBs.
     * @param numPrbs Number of active PRBs included in @p rxPowerDbm.
     * @return Per-RE RSRP in dBm (-200.0 dBm if @p numPrbs is zero or power is at floor).
     */
    static double ConvertRxPowerDbmToRsrpDbm(double rxPowerDbm, uint32_t numPrbs);

    /**
     * @brief Clear the cached SpectrumModel map (safe to invoke in teardown if needed).
     */
    static void ClearCache();
};

} // namespace ns3

#endif // EMTC_SPECTRUM_VALUE_HELPER_H
