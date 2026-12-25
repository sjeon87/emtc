/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_NTN_MODEL_H
#define EMTC_NTN_MODEL_H

#include "emtc-common.h"

#include "ns3/mobility-model.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"
#include "ns3/vector.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Instantaneous NTN link geometry, propagation delay, and Doppler metrics.
 */
struct EmtcNtnLinkState
{
    double slantRangeMeters{0.0};    ///< 3D distance between satellite and UE (m)
    double elevationAngleDeg{90.0};  ///< Elevation angle from UE to satellite (deg)
    bool isVisible{true};            ///< True if elevationAngleDeg >= minElevationAngleDeg
    Time serviceLinkDelay{Seconds(0.0)}; ///< One-way service link propagation delay
    Time feederLinkDelay{Seconds(0.0)};  ///< One-way feeder link delay (0 for regenerative)
    Time totalOneWayDelay{Seconds(0.0)}; ///< Total one-way delay (service + feeder)
    Time totalRtt{Seconds(0.0)};         ///< Total round-trip time (2 * totalOneWayDelay)
    double radialVelocityMps{0.0};       ///< Relative radial speed (m/s; positive = receding)
    double dopplerShiftHz{0.0};          ///< True service-link Doppler shift (Hz)
    double dopplerRateHzPerSec{0.0};     ///< Estimated Doppler rate of change (Hz/s)
};

/**
 * @ingroup emtc
 * @brief Result of UE GNSS-assisted Timing Advance and Doppler pre-compensation.
 */
struct EmtcNtnPrecompResult
{
    double taCommonSec{0.0};            ///< Common TA component N_TA,common (s)
    double taUeSpecificSec{0.0};        ///< UE-specific TA component N_TA,ue (s)
    double totalTaSec{0.0};             ///< Total UE pre-compensated TA (s)
    double residualTimingErrorUs{0.0};  ///< Residual timing offset at eNB after pre-comp (us)
    double precompDopplerHz{0.0};       ///< Frequency pre-compensation applied by UE (Hz)
    double residualFreqOffsetHz{0.0};   ///< Residual CFO after pre-compensation (Hz)
};

/**
 * @ingroup emtc
 * @brief 3GPP Rel-17 IoT-NTN timing, ephemeris, Doppler, and pre-compensation engine.
 *
 * Implements TR 36.763 / TS 36.211 / TS 36.213 / TS 36.331 NTN adaptations for eMTC:
 * - LEO (600/1200 km) and GEO (35,786 km) satellite-to-UE geometry using ns-3
 *   GeocentricEcefMobilityModel and LeoCircularOrbitMobilityModel
 * - Transparent (feeder + service link) vs Regenerative (service link only) payload delay
 * - SIB31 broadcast generation (ephemeris, Common TA, drift rate, K_offset, K_mac, T317)
 * - GNSS-assisted UE timing advance & Doppler pre-compensation with configurable residual error
 * - Rel-17 maximum continuous UL transmission segmentation (default 256 ms + re-sync gap)
 */
class EmtcNtnModel : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcNtnModel();
    ~EmtcNtnModel() override;

    /**
     * @brief Compute instantaneous NTN link geometry, delay, and Doppler between satellite and UE.
     * @param satMobility Satellite (eNB) MobilityModel.
     * @param ueMobility Ground UE MobilityModel.
     * @param carrierFreqHz Carrier center frequency in Hz.
     * @return EmtcNtnLinkState containing range, elevation, delays, RTT, and Doppler.
     */
    EmtcNtnLinkState ComputeLinkState(Ptr<const MobilityModel> satMobility,
                                      Ptr<const MobilityModel> ueMobility,
                                      double carrierFreqHz) const;

    /**
     * @brief Build a Rel-17 SIB31 NTN broadcast configuration snapshot for the cell.
     * @param satMobility Satellite MobilityModel.
     * @param refPointEcef Reference point ECEF coordinates (e.g., cell center / nadir ground point).
     * @param carrierFreqHz Carrier frequency in Hz.
     * @param maxCellRadiusMeters Approximate footprint radius for K_cell_offset margin (m).
     * @return Populated EmtcNtnSib31Config.
     */
    EmtcNtnSib31Config BuildSib31Config(Ptr<const MobilityModel> satMobility,
                                        const Vector& refPointEcef,
                                        double carrierFreqHz,
                                        double maxCellRadiusMeters = 50000.0) const;

    /**
     * @brief Compute deterministic planned UE Timing Advance (seconds) from SIB31 ephemeris,
     *        UE GNSS position, and closed-loop N_TA (excluding random GNSS noise).
     * @param sib31 Active SIB31 broadcast received by the UE.
     * @param elapsedSinceSyncSec Elapsed seconds since SIB31 ephemerisEpoch.
     * @param ueMobility Ground UE MobilityModel for GNSS position (optional; falls back to
     *                   sib31.referencePointEcef if null).
     * @param closedLoopTaUs Accumulated closed-loop TA adjustment N_TA in microseconds
     *                       (3GPP TS 36.213 Sec. 4.2.3; 0 for PRACH Msg1).
     * @return Planned UE Timing Advance in seconds (>= 0).
     */
    double ComputePlannedUeTaSec(const EmtcNtnSib31Config& sib31,
                                 double elapsedSinceSyncSec = 0.0,
                                 Ptr<const MobilityModel> ueMobility = nullptr,
                                 double closedLoopTaUs = 0.0) const;

    /**
     * @brief Compute GNSS-assisted UE Timing Advance and Doppler pre-compensation using SIB31
     *        ephemeris (satPositionEcef, satVelocityEcef, commonTaSec) and closed-loop N_TA.
     * @param linkState Instantaneous true link geometry/Doppler (physical channel truth).
     * @param sib31 Active SIB31 broadcast received by the UE.
     * @param carrierFreqHz Carrier frequency in Hz.
     * @param elapsedSinceSyncSec Elapsed seconds since SIB31 ephemerisEpoch.
     * @param continuousUlTxSec Continuous UL transmission time since last re-sync gap (s).
     * @param ueMobility Ground UE MobilityModel for GNSS position/velocity (optional; falls back
     *                   to sib31.referencePointEcef with zero velocity if null).
     * @param closedLoopTaUs Accumulated closed-loop TA adjustment N_TA in microseconds
     *                       (3GPP TS 36.213 Sec. 4.2.3; 0 for PRACH Msg1).
     * @return EmtcNtnPrecompResult with applied pre-compensation and residual offsets at eNB.
     */
    EmtcNtnPrecompResult ComputeUePrecompensation(const EmtcNtnLinkState& linkState,
                                                  const EmtcNtnSib31Config& sib31,
                                                  double carrierFreqHz,
                                                  double elapsedSinceSyncSec = 0.0,
                                                  double continuousUlTxSec = 0.0,
                                                  Ptr<const MobilityModel> ueMobility = nullptr,
                                                  double closedLoopTaUs = 0.0) const;

    /**
     * @brief Compute recommended K_offset (in ms) ensuring causal UL scheduling and HARQ timing.
     * @param rttMs Round-trip propagation time in ms.
     * @return Recommended K_offset in ms (>= ceil(rttMs) + margin).
     */
    uint16_t ComputeRecommendedKOffsetMs(double rttMs) const;

    /**
     * @brief Compute number of extra re-sync gap subframes needed for a long UL repetition bundle
     *        under Rel-17 max continuous UL transmission duration (default 256 ms).
     * @param dataRepetitions Number of PUSCH repetitions.
     * @return Extra gap subframes inserted between continuous UL segments.
     */
    uint16_t ComputeUlResyncGapSubframes(uint16_t dataRepetitions) const;

    /**
     * @brief Extract ECEF position from any MobilityModel (prefers GeocentricConstantPositionMobilityModel).
     * @param mob Mobility model.
     * @return Position vector in ECEF meters (or local Cartesian for terrestrial models).
     */
    static Vector GetEcefPosition(Ptr<const MobilityModel> mob);

    /**
     * @brief Compute elevation angle in degrees between satellite and UE mobility models.
     * @param satMobility Satellite mobility model.
     * @param ueMobility Ground UE mobility model.
     * @return Elevation angle in degrees (negative if below horizon).
     */
    static double ComputeElevationAngleDeg(Ptr<const MobilityModel> satMobility,
                                           Ptr<const MobilityModel> ueMobility);

    /**
     * @brief Assign random streams for GNSS / oscillator residual error generators.
     * @param stream Starting stream number.
     * @return Number of streams consumed.
     */
    int64_t AssignStreams(int64_t stream);

    // Configuration accessors
    void SetOrbitType(EmtcNtnOrbitType orbitType);
    EmtcNtnOrbitType GetOrbitType() const;

    void SetPayloadType(EmtcNtnPayloadType payloadType);
    EmtcNtnPayloadType GetPayloadType() const;

    void SetFeederLinkDelay(Time delay);
    Time GetFeederLinkDelay() const;

    void SetMinElevationAngleDeg(double deg);
    double GetMinElevationAngleDeg() const;

    void SetPreCompensationEnabled(bool enabled);
    bool IsPreCompensationEnabled() const;

    void SetUlSyncValidityDuration(Time duration);
    Time GetUlSyncValidityDuration() const;

    void SetMaxUlContTxDurationMs(uint16_t ms);
    uint16_t GetMaxUlContTxDurationMs() const;

    void SetUlResyncGapMs(uint16_t ms);
    uint16_t GetUlResyncGapMs() const;

    void SetKOffsetMarginMs(uint16_t marginMs);
    uint16_t GetKOffsetMarginMs() const;

  private:
    EmtcNtnOrbitType m_orbitType{EmtcNtnOrbitType::TERRESTRIAL}; ///< Orbit preset
    EmtcNtnPayloadType m_payloadType{EmtcNtnPayloadType::TRANSPARENT}; ///< Transparent/Regenerative
    Time m_feederLinkDelay{MilliSeconds(3)};    ///< One-way feeder link delay (for transparent)
    double m_feederLinkDopplerHz{0.0};          ///< Residual feeder link Doppler (Hz)
    double m_minElevationAngleDeg{10.0};        ///< Minimum elevation angle (deg)
    bool m_preCompensationEnabled{true};        ///< GNSS TA & Doppler pre-compensation toggle
    double m_gnssPositionErrorStdMeters{10.0};  ///< 1-sigma GNSS position accuracy (m)
    double m_gnssVelocityErrorStdMps{0.5};      ///< 1-sigma GNSS velocity accuracy (m/s)
    double m_oscillatorAccuracyPpm{0.05};       ///< UE local oscillator residual drift (ppm)
    Time m_ulSyncValidityDuration{Seconds(60)}; ///< T317 UL sync validity timer (TS 36.331)
    uint16_t m_maxUlContTxDurationMs{256};      ///< Rel-17 max continuous UL tx duration (ms)
    uint16_t m_ulResyncGapMs{8};                ///< Re-sync gap after 256 ms UL tx (ms)
    uint16_t m_kOffsetMarginMs{2};              ///< Safety margin added above ceil(RTT) (ms)
    bool m_earthFixedCell{true};                ///< Earth-fixed vs Earth-moving cell
    Ptr<NormalRandomVariable> m_normalRng;      ///< Normal RNG for residual GNSS/CFO errors
};

} // namespace ns3

#endif // EMTC_NTN_MODEL_H
