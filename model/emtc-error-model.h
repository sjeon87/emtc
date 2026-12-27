/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_ERROR_MODEL_H
#define EMTC_ERROR_MODEL_H

#include "emtc-common.h"

#include "ns3/object.h"
#include "ns3/random-variable-stream.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Link-to-system BLER error model for 3GPP (e)MTC and eMTC NTN.
 *
 * Models:
 * - Calibrated Turbo-coded AWGN BLER curves for MCS 0..24 (QPSK, 16QAM, 64QAM)
 * - Soft combining across eMTC repetitions (Chase Combining and Incremental Redundancy)
 * - RF narrowband retuning gap symbol overhead on frequency-hopped subframes
 * - Low-SINR non-coherent channel estimation loss (3GPP TR 36.888 / TR 36.763)
 * - NTN residual carrier frequency offset (CFO) OFDM ICI degradation
 * - NTN residual timing advance error (exceeding cyclic prefix) ISI degradation
 * - MPDCCH control channel and PRACH preamble detection probabilities
 */
class EmtcErrorModel : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcErrorModel();
    ~EmtcErrorModel() override;

    /**
     * @brief Compute effective linear SINR of a single subframe after applying
     *        retuning gap loss, residual CFO ICI, and residual timing offset ISI.
     * @param rawSinrLinear Raw received linear SINR in the subframe.
     * @param isHopSubframe True if UE retuned narrowband at the start of this subframe.
     * @param residualFreqOffsetHz Residual frequency offset after pre-compensation (Hz).
     * @param residualTimingOffsetUs Residual timing offset after TA pre-compensation (us).
     * @return Effective linear SINR for this subframe.
     */
    double ComputeSubframeEffectiveSinr(double rawSinrLinear,
                                        bool isHopSubframe,
                                        double residualFreqOffsetHz = 0.0,
                                        double residualTimingOffsetUs = 0.0) const;

    /**
     * @brief Combine per-subframe effective linear SINRs across a repetition bundle
     *        and optional prior HARQ retransmission soft buffer.
     * @param subframeSinrsLinear Per-repetition linear SINRs.
     * @param priorCombinedSinrLinear Accumulated linear SINR from previous HARQ transmissions.
     * @param harqRetxCount Number of HARQ retransmissions so far (0 for initial transmission).
     * @return Combined effective linear SINR.
     */
    double CombineRepetitionSinr(const std::vector<double>& subframeSinrsLinear,
                                 double priorCombinedSinrLinear = 0.0,
                                 uint8_t harqRetxCount = 0) const;

    /**
     * @brief Evaluate data transport block BLER (PDSCH / PUSCH) for a combined linear SINR.
     * @param combinedSinrLinear Combined effective linear SINR.
     * @param mcs MCS index.
     * @param tbsBytes Transport block size in bytes.
     * @param ceMode CE Mode A or B.
     * @param cat UE category.
     * @param dir Link direction (Downlink or Uplink).
     * @param numPrbs Allocated PRB count (0 defaults to full category/CE-mode allocation: 6 for
     *                Cat-M1 or CE Mode B, 24 for Cat-M2 in CE Mode A).
     * @return Block error probability in [0.0, 1.0].
     */
    double ComputeDataBler(double combinedSinrLinear,
                           uint8_t mcs,
                           uint16_t tbsBytes,
                           EmtcCeMode ceMode,
                           EmtcUeCategory cat,
                           EmtcDirection dir = EmtcDirection::DOWNLINK,
                           uint8_t numPrbs = 0) const;

    /**
     * @brief Evaluate MPDCCH control channel BLER.
     * @param combinedSinrLinear Combined linear SINR across MPDCCH repetitions.
     * @param ceMode CE Mode A or B.
     * @return Control decoding error probability in [0.0, 1.0].
     */
    double ComputeControlBler(double combinedSinrLinear, EmtcCeMode ceMode) const;

    /**
     * @brief Evaluate PRACH preamble missed-detection probability.
     * @param combinedSinrLinear Combined linear SINR across PRACH repetitions.
     * @return Preamble miss probability in [0.0, 1.0].
     */
    double ComputePrachMissProb(double combinedSinrLinear) const;

    /**
     * @brief Stochastically decide whether a transmission is decoded successfully.
     * @param bler Error probability in [0.0, 1.0].
     * @return True if decoded successfully (no error), false if corrupted.
     */
    bool IsDecodedSuccessfully(double bler) const;

    /**
     * @brief Assign random variable stream index for deterministic simulations.
     * @param stream Starting stream number.
     * @return Number of streams consumed.
     */
    int64_t AssignStreams(int64_t stream);

  private:
    EmtcCombiningMode m_combiningMode{EmtcCombiningMode::CHASE_COMBINING}; ///< Combining mode
    double m_irGainPerRetxDb{0.8};       ///< Incremental redundancy gain per HARQ retx (dB)
    double m_retuningLossDb{1.05};       ///< 2-symbol retuning gap overhead on hopped subframe (dB)
    double m_lowSinrImplLossDb{1.5};     ///< Extra channel estimation loss below -10 dB SINR (dB)
    bool m_errorModelEnabled{true};      ///< Toggle to bypass errors for ideal link tests
    Ptr<UniformRandomVariable> m_rng;    ///< RNG for stochastic BLER trials
};

} // namespace ns3

#endif // EMTC_ERROR_MODEL_H
