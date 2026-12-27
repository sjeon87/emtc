/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_COMMON_H
#define EMTC_COMMON_H

#include "ns3/nstime.h"
#include "ns3/vector.h"

#include <cstdint>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

/**
 * @defgroup emtc 3GPP (e)MTC and IoT-NTN Module
 *
 * Implements 3GPP Rel-13 through Rel-17 enhanced Machine-Type Communications
 * (eMTC / LTE-M: Cat-M1 and Cat-M2) for both Terrestrial Networks (TN) and
 * Non-Terrestrial Networks (eMTC NTN / IoT-NTN over LEO and GEO satellites).
 */

namespace ns3
{

/// Speed of light in vacuum (m/s).
constexpr double EMTC_SPEED_OF_LIGHT_MPS = 299792458.0;

/// LTE/eMTC subcarrier spacing (15 kHz).
constexpr double EMTC_SUBCARRIER_SPACING_HZ = 15000.0;

/// LTE/eMTC PRB bandwidth (12 subcarriers * 15 kHz = 180 kHz).
constexpr double EMTC_PRB_BANDWIDTH_HZ = 180000.0;

/// Number of PRBs per eMTC narrowband (TS 36.211 Sec. 6.2.7).
constexpr uint8_t EMTC_PRBS_PER_NARROWBAND = 6;

/// LTE/eMTC TTI duration (1 ms).
constexpr uint32_t EMTC_TTI_MS = 1;

/// LTE normal cyclic prefix duration (approx 4.69 us).
constexpr double EMTC_NORMAL_CP_US = 4.69;

/// LTE OFDM symbol useful duration (1 / 15 kHz = 66.67 us).
constexpr double EMTC_OFDM_SYMBOL_US = 66.67;

/// Maximum HARQ processes in LTE eMTC (TS 36.213 Sec. 7 / TR 36.763: CE Mode A HD-FDD DL max 10).
constexpr uint8_t EMTC_MAX_HARQ_PROCESSES = 10;

/// Maximum HARQ processes in LTE eMTC CE Mode A FD-FDD (DL/UL) and HD-FDD UL (TS 36.212 / 36.213).
constexpr uint8_t EMTC_CE_MODE_A_FD_FDD_MAX_HARQ_PROCESSES = 8;

/// Maximum DL HARQ processes in LTE eMTC CE Mode A HD-FDD (TS 36.213 ce-PDSCH-TenProcesses-r14).
constexpr uint8_t EMTC_CE_MODE_A_HD_FDD_MAX_HARQ_PROCESSES = 10;

/// Maximum HARQ processes in LTE eMTC CE Mode B (TS 36.213).
constexpr uint8_t EMTC_CE_MODE_B_MAX_HARQ_PROCESSES = 2;

/// Maximum Cat-M1 transport block size in bits (Rel-13 TS 36.213).
constexpr uint16_t EMTC_CAT_M1_MAX_TBS_BITS = 1000;

/// Maximum Cat-M2 DL transport block size in bits (Rel-14 TS 36.213).
constexpr uint16_t EMTC_CAT_M2_MAX_DL_TBS_BITS = 4008;

/// Maximum Cat-M2 UL transport block size in bits (Rel-14 TS 36.213).
constexpr uint16_t EMTC_CAT_M2_MAX_UL_TBS_BITS = 6968;

/// Maximum CE Mode B transport block size in bits (TS 36.213).
constexpr uint16_t EMTC_CE_MODE_B_MAX_TBS_BITS = 936;

/// Thermal noise spectral density at 290 K (dBm/Hz).
constexpr double EMTC_THERMAL_NOISE_DBM_PER_HZ = -174.0;

/**
 * @ingroup emtc
 * @brief UE category for (e)MTC devices.
 */
enum class EmtcUeCategory : uint8_t
{
    CAT_M1 = 0, ///< Rel-13 Cat-M1: 1.4 MHz (6 PRB / 1 narrowband), max TBS 1000 bits
    CAT_M2 = 1  ///< Rel-14 Cat-M2: 5 MHz (24 PRB / 4 NBs) in CE Mode A, 1.4 MHz (6 PRB / 1 NB) in CE Mode B
};

/**
 * @ingroup emtc
 * @brief Duplex mode supported by eMTC UEs.
 */
enum class EmtcDuplexMode : uint8_t
{
    HD_FDD = 0, ///< Half-Duplex FDD Type B (1-subframe TX/RX switching guard)
    FD_FDD = 1  ///< Full-Duplex FDD (simultaneous DL RX and UL TX)
};

/**
 * @ingroup emtc
 * @brief Coverage Enhancement (CE) mode (TS 36.213).
 */
enum class EmtcCeMode : uint8_t
{
    CE_MODE_A = 0, ///< Moderate CE: repetitions 1..32, QPSK/16QAM, HARQ + CSI
    CE_MODE_B = 1  ///< Deep CE: repetitions 4..2048, QPSK only, up to 164 dB MCL
};

/**
 * @ingroup emtc
 * @brief RACH Coverage Enhancement levels (CE0..CE3).
 */
enum class EmtcCeLevel : uint8_t
{
    CE_LEVEL_0 = 0, ///< Normal coverage
    CE_LEVEL_1 = 1, ///< Moderate coverage extension
    CE_LEVEL_2 = 2, ///< Deep coverage extension
    CE_LEVEL_3 = 3  ///< Extreme coverage extension
};

/**
 * @ingroup emtc
 * @brief Link direction.
 */
enum class EmtcDirection : uint8_t
{
    DOWNLINK = 0,
    UPLINK = 1
};

/**
 * @ingroup emtc
 * @brief Soft combining strategy across repetitions and HARQ retransmissions.
 */
enum class EmtcCombiningMode : uint8_t
{
    CHASE_COMBINING = 0,       ///< Linear SINR accumulation across identical/repeated transmissions
    INCREMENTAL_REDUNDANCY = 1 ///< Chase combining plus incremental coding gain
};

/**
 * @ingroup emtc
 * @brief NTN orbit deployment type.
 */
enum class EmtcNtnOrbitType : uint8_t
{
    TERRESTRIAL = 0, ///< Terrestrial eMTC deployment (no satellite)
    LEO_600 = 1,     ///< LEO circular orbit at 600 km altitude
    LEO_1200 = 2,    ///< LEO circular orbit at 1200 km altitude
    GEO = 3,         ///< Geostationary orbit at 35,786 km altitude
    CUSTOM_ORBIT = 4 ///< Custom satellite altitude / mobility
};

/**
 * @ingroup emtc
 * @brief NTN satellite payload architecture (3GPP TR 36.763 / TR 38.821).
 */
enum class EmtcNtnPayloadType : uint8_t
{
    TRANSPARENT = 0, ///< Bent-pipe satellite; eNB on ground (service + feeder link delay)
    REGENERATIVE = 1 ///< On-board eNB on satellite (service link delay only)
};

/**
 * @ingroup emtc
 * @brief 3GPP TR 38.811 NTN propagation environment.
 */
enum class EmtcNtnScenario : uint8_t
{
    NTN_DENSE_URBAN = 0,
    NTN_URBAN = 1,
    NTN_SUBURBAN = 2,
    NTN_RURAL = 3
};

/**
 * @ingroup emtc
 * @brief UE RRC and power-saving operational state.
 */
enum class EmtcRrcState : uint8_t
{
    RRC_IDLE = 0,            ///< Idle mode (DRX / eDRX paging monitoring)
    RRC_CONNECTING = 1,      ///< Random access / RRC setup in progress
    RRC_CONNECTED = 2,       ///< Active connected state (or connected DRX)
    RRC_PSM = 3,             ///< Power Saving Mode (deep sleep; unreachable for DL paging)
    RRC_OUT_OF_COVERAGE = 4  ///< Below minimum elevation angle or radio link failure
};

/**
 * @ingroup emtc
 * @brief LTE/eMTC System Frame Number (SFN) and Subframe pair.
 */
struct EmtcSfnSubframe
{
    uint32_t frame{0};   ///< Frame number (10 ms per frame)
    uint8_t subframe{0}; ///< Subframe index within frame (0..9)

    /**
     * @brief Convert to monotonic absolute subframe index (1 ms units).
     * @return Absolute subframe index.
     */
    uint64_t GetAbsoluteSubframe() const
    {
        return static_cast<uint64_t>(frame) * 10ULL + subframe;
    }

    /**
     * @brief Construct from absolute subframe index.
     * @param absSf Absolute subframe index (1 ms units).
     * @return EmtcSfnSubframe value.
     */
    static EmtcSfnSubframe FromAbsoluteSubframe(uint64_t absSf)
    {
        EmtcSfnSubframe s;
        s.frame = static_cast<uint32_t>(absSf / 10ULL);
        s.subframe = static_cast<uint8_t>(absSf % 10ULL);
        return s;
    }

    /**
     * @brief Advance by a number of subframes.
     * @param delta Subframes to add.
     * @return New EmtcSfnSubframe.
     */
    EmtcSfnSubframe Add(uint64_t delta) const
    {
        return FromAbsoluteSubframe(GetAbsoluteSubframe() + delta);
    }
};

/**
 * @ingroup emtc
 * @brief RACH configuration for a single CE level (CE0..CE3).
 */
struct EmtcRachCeLevelConfig
{
    EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0}; ///< Coverage enhancement level
    EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};     ///< Associated CE Mode (A or B)
    double rsrpThresholdDbm{-110.0};              ///< Minimum RSRP (dBm) to select this level
    uint16_t preambleRepetitions{1};              ///< PRACH preamble repetitions (1..128)
    uint8_t maxPreambleAttempts{5};               ///< Max attempts at this CE level before escalation
    uint8_t firstPreambleId{0};                   ///< Starting preamble index in pool (0..63)
    uint8_t numPreambles{16};                     ///< Number of preambles assigned to this CE level
    uint16_t rarWindowSubframes{10};              ///< Base RAR window duration in subframes
    uint16_t contentionResolutionTimerMs{48};     ///< Base contention resolution timer in ms
    uint16_t msg3Repetitions{1};                  ///< Msg3 PUSCH repetitions
    uint16_t msg4Repetitions{1};                  ///< Msg4 PDSCH repetitions
    uint16_t mpdcchRepetitions{1};                ///< MPDCCH repetitions for this CE level
};

/**
 * @ingroup emtc
 * @brief Rel-17 SIB31 NTN broadcast parameters (3GPP TS 36.331 Sec. 6.3.1 / TR 36.763).
 */
struct EmtcNtnSib31Config
{
    bool ntnEnabled{false};                     ///< Whether NTN mode is active
    Vector satPositionEcef{0.0, 0.0, 0.0};      ///< Broadcast satellite ECEF position (m)
    Vector satVelocityEcef{0.0, 0.0, 0.0};      ///< Broadcast satellite ECEF velocity (m/s)
    Time ephemerisEpoch{Seconds(0.0)};          ///< Reference epoch for ephemeris (epochTime-r17)
    double commonTaSec{0.0};                    ///< Common Timing Advance N_TA,common (s)
    double commonTaDriftSecPerSec{0.0};         ///< Common TA drift rate (s/s)
    double commonTaDriftRateSecPerSec2{0.0};    ///< Common TA drift variation (s/s^2)
    uint16_t kCellOffsetMs{0};                  ///< Cell-specific K_offset (ms)
    uint16_t kMacMs{0};                         ///< K_mac MAC CE activation offset (ms)
    Time ulSyncValidityDuration{Seconds(60.0)}; ///< T317 UL sync validity duration (TS 36.331)
    double minElevationAngleDeg{10.0};          ///< Minimum operational elevation angle (deg)
    bool earthFixedCell{true};                  ///< True for Earth-fixed, false for Earth-moving
    Vector referencePointEcef{0.0, 0.0, 0.0};   ///< Cell reference point ECEF (m)
    uint16_t maxUlContTxDurationMs{256};        ///< Rel-17 max continuous UL tx duration (ms)
    uint16_t ulResyncGapMs{8};                  ///< Re-sync gap after max continuous UL tx (ms)
};

/**
 * @ingroup emtc
 * @brief Cross-subframe scheduling grant / assignment for eMTC DL or UL.
 */
struct EmtcSchedulingGrant
{
    uint16_t rnti{0};                              ///< Target UE C-RNTI or T-C-RNTI
    EmtcDirection direction{EmtcDirection::DOWNLINK}; ///< DL assignment or UL grant
    EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};          ///< CE Mode A or B
    EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< Target UE category (Cat-M1 or Cat-M2)
    uint8_t harqProcessId{0};                      ///< HARQ process ID (0..9)
    bool ndi{true};                                ///< New Data Indicator (true = new TB)
    uint8_t rv{0};                                 ///< Redundancy version (0..3)
    uint8_t mcs{0};                                ///< MCS index (0..15 for Cat-M1, up to 24 for Cat-M2)
    uint16_t tbsBytes{0};                          ///< Transport block size in bytes
    uint8_t startNarrowband{0};                    ///< Starting narrowband index for PDSCH/PUSCH
    std::optional<uint8_t> mpdcchStartNarrowband;  ///< Reserved DL narrowband index for MPDCCH
    uint8_t numNarrowbands{1};                     ///< 1 for Cat-M1 or CE Mode B, 1..4 for Cat-M2 CE Mode A
    uint8_t numPrbs{6};                            ///< Allocated PRBs (1..6 for Cat-M1 or CE Mode B, 1..24 for Cat-M2 CE Mode A)
    uint16_t mpdcchRepetitions{1};                 ///< MPDCCH repetitions (1..256)
    uint16_t dataRepetitions{1};                   ///< PDSCH/PUSCH repetitions (1..2048)
    uint16_t pucchRepetitions{1};                  ///< PUCCH HARQ-ACK repetitions
    bool freqHoppingEnabled{false};                ///< Whether narrowband frequency hopping is enabled
    uint16_t hopIntervalSubframes{1};              ///< N_ch_DL / N_ch_UL hopping interval (subframes)
    uint8_t hopOffsetNbs{1};                       ///< f_NB_hop offset in narrowbands
    uint64_t mpdcchStartAbsSf{0};                  ///< MPDCCH start subframe (eNB frame timeline)
    uint64_t mpdcchEndAbsSf{0};                    ///< MPDCCH end subframe (inclusive)
    uint64_t dataStartAbsSf{0};                    ///< PDSCH/PUSCH start subframe (eNB frame timeline)
    uint64_t dataEndAbsSf{0};                      ///< PDSCH/PUSCH end subframe (inclusive)
    uint64_t harqFeedbackAbsSf{0};                 ///< Expected HARQ-ACK subframe (eNB timeline)
    uint16_t kOffsetMs{0};                         ///< NTN K_offset applied to this grant (ms)
    bool harqFeedbackEnabled{true};                ///< Rel-17 per-process HARQ feedback enable/disable
    bool isRar{false};                             ///< True if PDSCH carries Msg2 RAR
    bool isMsg3{false};                            ///< True if PUSCH carries Msg3
    bool isMsg4{false};                            ///< True if PDSCH carries Msg4
};

/**
 * @ingroup emtc
 * @brief Utility helpers for 3GPP eMTC narrowband indexing, frequency hopping,
 *        and TS 36.213 MCS/TBS mapping.
 */
class EmtcCommon
{
  public:
    /**
     * @brief Validate and normalize LTE system bandwidth in PRBs.
     * @param numPrbs Requested PRBs (6, 15, 25, 50, 75, or 100).
     * @return Valid LTE PRB count.
     */
    static uint16_t ValidateSystemPrbs(uint16_t numPrbs);

    /**
     * @brief Get number of 6-PRB narrowbands for a given LTE carrier bandwidth.
     * @param systemPrbs System bandwidth in PRBs (6, 15, 25, 50, 75, 100).
     * @return Number of narrowbands floor(N_RB / 6).
     */
    static uint8_t GetNumNarrowbands(uint16_t systemPrbs);

    /**
     * @brief Get starting PRB index of a narrowband (3GPP TS 36.211 Sec. 6.2.7).
     * @param nbIndex Narrowband index [0, GetNumNarrowbands(systemPrbs)-1].
     * @param systemPrbs System bandwidth in PRBs.
     * @return Starting PRB index within [0, systemPrbs - 6].
     */
    static uint16_t GetNarrowbandStartPrb(uint8_t nbIndex, uint16_t systemPrbs);

    /**
     * @brief Get the list of PRB indices belonging to a contiguous narrowband allocation.
     * @param startNb Starting narrowband index.
     * @param numNbs Number of narrowbands (1 for Cat-M1, 1..4 for Cat-M2).
     * @param numPrbs Total PRBs allocated (clamped to numNbs * 6).
     * @param systemPrbs System bandwidth in PRBs.
     * @return Vector of PRB indices.
     */
    static std::vector<uint16_t> GetAllocatedPrbs(uint8_t startNb,
                                                  uint8_t numNbs,
                                                  uint8_t numPrbs,
                                                  uint16_t systemPrbs);

    /**
     * @brief Compute the narrowband index for a given subframe under eMTC frequency hopping.
     * @param baseNb Base narrowband index.
     * @param repIndex Repetition index (0..R-1).
     * @param numSystemNbs Total narrowbands in system bandwidth.
     * @param hopIntervalSubframes Hopping interval N_ch (subframes).
     * @param hopOffsetNbs Frequency offset f_NB_hop (narrowbands).
     * @param hoppingEnabled Whether frequency hopping is enabled.
     * @return Active narrowband index.
     */
    static uint8_t ComputeHoppedNarrowband(uint8_t baseNb,
                                           uint16_t repIndex,
                                           uint8_t numSystemNbs,
                                           uint16_t hopIntervalSubframes,
                                           uint8_t hopOffsetNbs,
                                           bool hoppingEnabled);

    /**
     * @brief Lookup normative TS 36.213 Table 7.1.7.2.1-1 transport block size in bits
     *        without category or CE-mode capping.
     * @param itbs Transport block size index I_TBS (0..24).
     * @param numPrbs Number of allocated PRBs (1..24).
     * @return Raw transport block size in bits.
     */
    static uint16_t GetRawTbsBits(uint8_t itbs, uint8_t numPrbs);

    /**
     * @brief Map MCS index to TBS index I_TBS per 3GPP TS 36.213 Table 7.1.7.1-1 (DL)
     *        or Table 8.6.1-1 (UL).
     * @param mcs MCS index.
     * @param cat UE category (Cat-M1 or Cat-M2).
     * @param ceMode CE Mode A or B.
     * @param dir Link direction (Downlink or Uplink).
     * @return TBS index I_TBS.
     */
    static uint8_t GetItbs(uint8_t mcs,
                           EmtcUeCategory cat,
                           EmtcCeMode ceMode,
                           EmtcDirection dir = EmtcDirection::DOWNLINK);

    /**
     * @brief Compute the effective TBS index I_TBS after stepping down to the largest
     *        valid TS 36.213 Table 7.1.7.2.1-1 entry within the eMTC category/CE-mode cap.
     * @param mcs MCS index.
     * @param numPrbs Number of allocated PRBs (1..24).
     * @param cat UE category (Cat-M1 or Cat-M2).
     * @param ceMode CE Mode A or B.
     * @param dir Link direction (Downlink or Uplink).
     * @return Effective TBS index I_TBS.
     */
    static uint8_t GetEffectiveItbs(uint8_t mcs,
                                    uint8_t numPrbs,
                                    EmtcUeCategory cat,
                                    EmtcCeMode ceMode,
                                    EmtcDirection dir);

    /**
     * @brief Lookup eMTC transport block size in bits (3GPP TS 36.213 Table 7.1.7.2.1-1).
     * @param mcs MCS index (0..24 DL, 0..20 UL).
     * @param numPrbs Number of allocated PRBs (1..24).
     * @param cat UE category (Cat-M1 or Cat-M2).
     * @param ceMode CE Mode A or B.
     * @param dir Downlink or Uplink.
     * @return Transport block size in bits.
     */
    static uint16_t GetTbsBits(uint8_t mcs,
                               uint8_t numPrbs,
                               EmtcUeCategory cat,
                               EmtcCeMode ceMode,
                               EmtcDirection dir);

    /**
     * @brief Lookup eMTC transport block size in bytes (floor(bits / 8)).
     * @param mcs MCS index.
     * @param numPrbs Number of allocated PRBs.
     * @param cat UE category.
     * @param ceMode CE Mode A or B.
     * @param dir Downlink or Uplink.
     * @return Transport block size in bytes.
     */
    static uint16_t GetTbsBytes(uint8_t mcs,
                                uint8_t numPrbs,
                                EmtcUeCategory cat,
                                EmtcCeMode ceMode,
                                EmtcDirection dir);

    /**
     * @brief Get modulation order Q_m for an MCS index (2=QPSK, 4=16QAM, 6=64QAM)
     *        per TS 36.213 Table 7.1.7.1-1 (DL) or Table 8.6.1-1 (UL).
     * @param mcs MCS index.
     * @param ceMode CE Mode (CE Mode B forces QPSK).
     * @param cat UE category.
     * @param dir Link direction (eMTC UL caps modulation at 16QAM).
     * @return Modulation order Q_m.
     */
    static uint8_t GetModulationOrder(uint8_t mcs,
                                      EmtcCeMode ceMode,
                                      EmtcUeCategory cat,
                                      EmtcDirection dir = EmtcDirection::DOWNLINK);

    /**
     * @brief Get maximum supported MCS index for given category, CE mode, and direction.
     * @param cat UE category.
     * @param ceMode CE mode.
     * @param dir Link direction (eMTC UL caps Cat-M2 at MCS 20 / 16QAM).
     * @return Maximum valid MCS index.
     */
    static uint8_t GetMaxMcs(EmtcUeCategory cat,
                             EmtcCeMode ceMode,
                             EmtcDirection dir = EmtcDirection::DOWNLINK);

    /**
     * @brief Get maximum narrowbands per PDSCH/PUSCH allocation for a UE category and CE mode
     *        per 3GPP TS 36.212 Sec. 5.3.3.1.11 / 5.3.3.1.13 (DCI 6-0B / 6-1B), TS 36.306
     *        (ce-PDSCH-PUSCH-MaxBandwidth-r14), and TS 36.331 (ce-PDSCH-MaxBandwidth-r14 /
     *        ce-PUSCH-MaxBandwidth-r14).
     * @param cat UE category (Cat-M1 or Cat-M2).
     * @param ceMode CE Mode A or B.
     * @return Maximum narrowbands (4 for Cat-M2 in CE Mode A; 1 for Cat-M1 or CE Mode B).
     */
    static uint8_t GetMaxNarrowbands(EmtcUeCategory cat, EmtcCeMode ceMode);

    /**
     * @brief Get maximum PRBs per PDSCH/PUSCH allocation for a UE category and CE mode.
     * @param cat UE category (Cat-M1 or Cat-M2).
     * @param ceMode CE Mode A or B.
     * @return Maximum PRBs (24 for Cat-M2 in CE Mode A; 6 for Cat-M1 or CE Mode B).
     */
    static uint8_t GetMaxPrbs(EmtcUeCategory cat, EmtcCeMode ceMode);

    /**
     * @brief Get maximum supported HARQ process count for an eMTC CE mode, duplex mode, and link
     *        direction per 3GPP TS 36.212 Sec. 5.3.3.1.10, TS 36.213 Sec. 7 / 8.0, and TR 36.763.
     *
     * Rel-14 ce-PDSCH-TenProcesses-r14 (10 HARQ processes in CE Mode A HD-FDD) applies to DL
     * PDSCH only; FDD UL DCI format 6-0A carries a 3-bit HARQ process number capping UL PUSCH
     * at 8 processes for CE Mode A (both HD-FDD and FD-FDD) and 2 processes for CE Mode B.
     *
     * @param ceMode CE Mode A or B.
     * @param duplexMode Duplex mode (HD-FDD or FD-FDD).
     * @param dir Link direction (Downlink or Uplink; defaults to Downlink).
     * @return Maximum HARQ processes (10 for DL CE Mode A HD-FDD, 8 for DL CE Mode A FD-FDD
     *         and UL CE Mode A, 2 for CE Mode B).
     */
    static uint8_t GetMaxHarqProcesses(EmtcCeMode ceMode,
                                       EmtcDuplexMode duplexMode,
                                       EmtcDirection dir = EmtcDirection::DOWNLINK);

    /**
     * @brief Get maximum allowed repetitions for a CE mode (TS 36.213).
     * @param ceMode CE mode.
     * @return Max data repetitions (32 for Mode A, 2048 for Mode B).
     */
    static uint16_t GetMaxRepetitions(EmtcCeMode ceMode);

    /**
     * @brief Snap a requested repetition count to the nearest valid 3GPP eMTC repetition value.
     * @param requested Desired repetition count.
     * @param ceMode CE Mode A or B.
     * @return Valid 3GPP repetition count (power of 2 or supported step).
     */
    static uint16_t QuantizeRepetitions(uint16_t requested, EmtcCeMode ceMode);

    /**
     * @brief Select suitable MCS and repetition factor for a target effective SINR.
     * @param sinrDb Per-subframe average SINR in dB.
     * @param cat UE category.
     * @param ceMode CE mode.
     * @param outMcs Output selected MCS index.
     * @param outReps Output selected repetition count.
     * @param dir Link direction (Downlink or Uplink).
     */
    static void SelectMcsAndRepetitions(double sinrDb,
                                        EmtcUeCategory cat,
                                        EmtcCeMode ceMode,
                                        uint8_t& outMcs,
                                        uint16_t& outReps,
                                        EmtcDirection dir = EmtcDirection::DOWNLINK);

    /**
     * @brief Create default 4-level RACH CE configuration (CE0..CE3).
     * @param ntnMode True to adapt default RAR/contention timers for NTN.
     * @return Vector of 4 EmtcRachCeLevelConfig entries ordered CE0..CE3.
     */
    static std::vector<EmtcRachCeLevelConfig> GetDefaultRachCeConfigs(bool ntnMode = false);

    /**
     * @brief Convert dB value to linear ratio.
     * @param db Value in dB.
     * @return Linear ratio.
     */
    static double DbToLinear(double db);

    /**
     * @brief Convert linear ratio to dB.
     * @param linear Positive linear value.
     * @return Value in dB.
     */
    static double LinearToDb(double linear);

    /**
     * @brief Convert dBm to Watts.
     * @param dbm Power in dBm.
     * @return Power in Watts.
     */
    static double DbmToWatts(double dbm);

    /**
     * @brief Convert Watts to dBm.
     * @param watts Power in Watts.
     * @return Power in dBm.
     */
    static double WattsToDbm(double watts);

    /**
     * @brief Human-readable name for EmtcRrcState.
     * @param state RRC state enum.
     * @return State name string.
     */
    static std::string RrcStateToString(EmtcRrcState state);
};

/**
 * @ingroup emtc
 * @brief Stream output operator for EmtcRrcState.
 * @param os Output stream.
 * @param state RRC state.
 * @return Reference to os.
 */
std::ostream& operator<<(std::ostream& os, EmtcRrcState state);

} // namespace ns3

#endif // EMTC_COMMON_H
