/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_PHY_H
#define EMTC_PHY_H

#include "emtc-common.h"
#include "emtc-error-model.h"
#include "emtc-ntn-model.h"
#include "emtc-spectrum-phy.h"

#include "ns3/object.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Base class for eMTC eNB and UE physical layers.
 */
class EmtcPhy : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcPhy();
    ~EmtcPhy() override;

    void DoDispose() override;

    /**
     * @brief Attach DL and UL SpectrumPhy instances.
     * @param dlPhy Downlink EmtcSpectrumPhy.
     * @param ulPhy Uplink EmtcSpectrumPhy.
     */
    void SetSpectrumPhys(Ptr<EmtcSpectrumPhy> dlPhy, Ptr<EmtcSpectrumPhy> ulPhy);

    /**
     * @brief Get downlink EmtcSpectrumPhy.
     * @return Pointer to DL EmtcSpectrumPhy.
     */
    Ptr<EmtcSpectrumPhy> GetDlSpectrumPhy() const;

    /**
     * @brief Get uplink EmtcSpectrumPhy.
     * @return Pointer to UL EmtcSpectrumPhy.
     */
    Ptr<EmtcSpectrumPhy> GetUlSpectrumPhy() const;

    /**
     * @brief Set cell ID.
     * @param cellId Serving cell identifier.
     */
    void SetCellId(uint16_t cellId);

    /**
     * @brief Get cell ID.
     * @return Cell ID.
     */
    uint16_t GetCellId() const;

    /**
     * @brief Configure carrier frequencies, system bandwidth, TX power, and noise figure.
     * @param dlFreqHz DL carrier center frequency in Hz.
     * @param ulFreqHz UL carrier center frequency in Hz.
     * @param systemPrbs System bandwidth in PRBs (6, 15, 25, 50, 75, 100).
     */
    virtual void ConfigureCarrier(double dlFreqHz, double ulFreqHz, uint16_t systemPrbs);

    void SetTxPowerDbm(double txPowerDbm);
    double GetTxPowerDbm() const;

    void SetNoiseFigureDb(double noiseFigureDb);
    double GetNoiseFigureDb() const;

    double GetDlCarrierFreqHz() const;
    double GetUlCarrierFreqHz() const;
    uint16_t GetSystemPrbs() const;
    uint8_t GetNumNarrowbands() const;

    void SetErrorModel(Ptr<EmtcErrorModel> errorModel);
    Ptr<EmtcErrorModel> GetErrorModel() const;

    void SetNtnModel(Ptr<EmtcNtnModel> ntnModel);
    Ptr<EmtcNtnModel> GetNtnModel() const;

  protected:
    Ptr<EmtcSpectrumPhy> m_dlSpectrumPhy; ///< Downlink SpectrumPhy
    Ptr<EmtcSpectrumPhy> m_ulSpectrumPhy; ///< Uplink SpectrumPhy
    Ptr<EmtcErrorModel> m_errorModel;     ///< Link-to-system BLER error model
    Ptr<EmtcNtnModel> m_ntnModel;         ///< Rel-17 NTN timing/Doppler model (optional)
    uint16_t m_cellId{1};                 ///< Cell ID
    double m_dlCarrierFreqHz{2.0e9};      ///< DL center frequency (Hz)
    double m_ulCarrierFreqHz{1.9e9};      ///< UL center frequency (Hz)
    uint16_t m_systemPrbs{25};            ///< LTE system bandwidth in PRBs (default 5 MHz / 4 NBs)
    double m_txPowerDbm{43.0};            ///< Transmit power (dBm)
    double m_noiseFigureDb{5.0};          ///< Receiver noise figure (dB)
};

} // namespace ns3

#endif // EMTC_PHY_H
