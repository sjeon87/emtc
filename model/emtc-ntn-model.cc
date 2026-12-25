/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-ntn-model.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcNtnModel");

NS_OBJECT_ENSURE_REGISTERED(EmtcNtnModel);

namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
} // namespace

TypeId
EmtcNtnModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcNtnModel")
            .SetParent<Object>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcNtnModel>()
            .AddAttribute("OrbitType",
                          "Satellite orbit preset (Terrestrial, Leo600, Leo1200, Geo, Custom)",
                          EnumValue(EmtcNtnOrbitType::TERRESTRIAL),
                          MakeEnumAccessor<EmtcNtnOrbitType>(&EmtcNtnModel::SetOrbitType,
                                                             &EmtcNtnModel::GetOrbitType),
                          MakeEnumChecker(EmtcNtnOrbitType::TERRESTRIAL,
                                          "Terrestrial",
                                          EmtcNtnOrbitType::LEO_600,
                                          "Leo600",
                                          EmtcNtnOrbitType::LEO_1200,
                                          "Leo1200",
                                          EmtcNtnOrbitType::GEO,
                                          "Geo",
                                          EmtcNtnOrbitType::CUSTOM_ORBIT,
                                          "Custom"))
            .AddAttribute("PayloadType",
                          "Satellite payload type (Transparent or Regenerative)",
                          EnumValue(EmtcNtnPayloadType::TRANSPARENT),
                          MakeEnumAccessor<EmtcNtnPayloadType>(&EmtcNtnModel::SetPayloadType,
                                                               &EmtcNtnModel::GetPayloadType),
                          MakeEnumChecker(EmtcNtnPayloadType::TRANSPARENT,
                                          "Transparent",
                                          EmtcNtnPayloadType::REGENERATIVE,
                                          "Regenerative"))
            .AddAttribute("FeederLinkDelay",
                          "One-way feeder link propagation delay for transparent payload",
                          TimeValue(MilliSeconds(3)),
                          MakeTimeAccessor(&EmtcNtnModel::SetFeederLinkDelay,
                                           &EmtcNtnModel::GetFeederLinkDelay),
                          MakeTimeChecker(Seconds(0.0)))
            .AddAttribute("FeederLinkDopplerHz",
                          "Residual feeder link Doppler offset in Hz (after gateway compensation)",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&EmtcNtnModel::m_feederLinkDopplerHz),
                          MakeDoubleChecker<double>())
            .AddAttribute("MinElevationAngleDeg",
                          "Minimum satellite elevation angle in degrees (3GPP default: 10 deg)",
                          DoubleValue(10.0),
                          MakeDoubleAccessor(&EmtcNtnModel::SetMinElevationAngleDeg,
                                             &EmtcNtnModel::GetMinElevationAngleDeg),
                          MakeDoubleChecker<double>(0.0, 89.0))
            .AddAttribute("PreCompensationEnabled",
                          "Enable GNSS-assisted UE Timing Advance and Doppler pre-compensation",
                          BooleanValue(true),
                          MakeBooleanAccessor(&EmtcNtnModel::SetPreCompensationEnabled,
                                              &EmtcNtnModel::IsPreCompensationEnabled),
                          MakeBooleanChecker())
            .AddAttribute("GnssPositionErrorStdMeters",
                          "1-sigma UE GNSS 3D positioning error (meters)",
                          DoubleValue(10.0),
                          MakeDoubleAccessor(&EmtcNtnModel::m_gnssPositionErrorStdMeters),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("GnssVelocityErrorStdMps",
                          "1-sigma UE GNSS velocity error (m/s)",
                          DoubleValue(0.5),
                          MakeDoubleAccessor(&EmtcNtnModel::m_gnssVelocityErrorStdMps),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("OscillatorAccuracyPpm",
                          "UE residual local oscillator frequency error (ppm)",
                          DoubleValue(0.05),
                          MakeDoubleAccessor(&EmtcNtnModel::m_oscillatorAccuracyPpm),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("UlSyncValidityDuration",
                          "Rel-17 TS 36.331 T317 UL synchronization / ephemeris validity duration",
                          TimeValue(Seconds(60.0)),
                          MakeTimeAccessor(&EmtcNtnModel::SetUlSyncValidityDuration,
                                           &EmtcNtnModel::GetUlSyncValidityDuration),
                          MakeTimeChecker(MilliSeconds(100)))
            .AddAttribute("MaxUlContTxDurationMs",
                          "Rel-17 maximum continuous UL transmission duration before re-sync (ms)",
                          UintegerValue(256),
                          MakeUintegerAccessor(&EmtcNtnModel::SetMaxUlContTxDurationMs,
                                               &EmtcNtnModel::GetMaxUlContTxDurationMs),
                          MakeUintegerChecker<uint16_t>(16, 2048))
            .AddAttribute("UlResyncGapMs",
                          "Re-synchronization gap inserted after MaxUlContTxDurationMs (ms)",
                          UintegerValue(8),
                          MakeUintegerAccessor(&EmtcNtnModel::SetUlResyncGapMs,
                                               &EmtcNtnModel::GetUlResyncGapMs),
                          MakeUintegerChecker<uint16_t>(0, 64))
            .AddAttribute("KOffsetMarginMs",
                          "Additional scheduling margin added on top of ceil(RTT) for K_offset (ms)",
                          UintegerValue(2),
                          MakeUintegerAccessor(&EmtcNtnModel::SetKOffsetMarginMs,
                                               &EmtcNtnModel::GetKOffsetMarginMs),
                          MakeUintegerChecker<uint16_t>(0, 100))
            .AddAttribute("EarthFixedCell",
                          "True for Earth-fixed beam/cell, false for Earth-moving cell",
                          BooleanValue(true),
                          MakeBooleanAccessor(&EmtcNtnModel::m_earthFixedCell),
                          MakeBooleanChecker());
    return tid;
}

EmtcNtnModel::EmtcNtnModel()
    : m_normalRng(CreateObject<NormalRandomVariable>())
{
    NS_LOG_FUNCTION(this);
    m_normalRng->SetAttribute("Mean", DoubleValue(0.0));
    m_normalRng->SetAttribute("Variance", DoubleValue(1.0));
}

EmtcNtnModel::~EmtcNtnModel()
{
    NS_LOG_FUNCTION(this);
}

Vector
EmtcNtnModel::GetEcefPosition(Ptr<const MobilityModel> mob)
{
    if (!mob)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    auto geo = DynamicCast<const GeocentricConstantPositionMobilityModel>(mob);
    if (geo)
    {
        return geo->GetGeocentricPosition();
    }
    return mob->GetPosition();
}

double
EmtcNtnModel::ComputeElevationAngleDeg(Ptr<const MobilityModel> satMobility,
                                       Ptr<const MobilityModel> ueMobility)
{
    if (!satMobility || !ueMobility)
    {
        return 90.0;
    }

    auto satGeo = DynamicCast<const GeocentricConstantPositionMobilityModel>(satMobility);
    auto ueGeo = DynamicCast<const GeocentricConstantPositionMobilityModel>(ueMobility);
    if (satGeo && ueGeo)
    {
        // Use exact geocentric calculation (const-safe copy of ns-3 formula).
        Vector a = ueGeo->GetGeocentricPosition();
        Vector b = satGeo->GetGeocentricPosition();
        if (b.GetLength() < a.GetLength())
        {
            std::swap(a, b);
        }
        Vector diff = b - a;
        double denom = a.GetLength() * diff.GetLength();
        if (denom <= 0.0)
        {
            return 90.0;
        }
        double sinElev = std::clamp((a * diff) / denom, -1.0, 1.0);
        return std::asin(sinElev) * kRadToDeg;
    }

    // Fallback for local Cartesian coordinates: elevation from z difference.
    Vector d = satMobility->GetPosition() - ueMobility->GetPosition();
    double len = d.GetLength();
    if (len <= 0.0)
    {
        return 90.0;
    }
    return std::asin(std::clamp(d.z / len, -1.0, 1.0)) * kRadToDeg;
}

EmtcNtnLinkState
EmtcNtnModel::ComputeLinkState(Ptr<const MobilityModel> satMobility,
                               Ptr<const MobilityModel> ueMobility,
                               double carrierFreqHz) const
{
    EmtcNtnLinkState state;
    if (!satMobility || !ueMobility)
    {
        return state;
    }

    Vector satPos = GetEcefPosition(satMobility);
    Vector uePos = GetEcefPosition(ueMobility);
    Vector relPos = satPos - uePos;
    double dist = relPos.GetLength();

    state.slantRangeMeters = dist;
    state.elevationAngleDeg = ComputeElevationAngleDeg(satMobility, ueMobility);
    state.isVisible = (m_orbitType == EmtcNtnOrbitType::TERRESTRIAL) ||
                      (state.elevationAngleDeg >= m_minElevationAngleDeg);

    double serviceSec = dist / EMTC_SPEED_OF_LIGHT_MPS;
    state.serviceLinkDelay = Seconds(serviceSec);
    state.feederLinkDelay = (m_orbitType != EmtcNtnOrbitType::TERRESTRIAL &&
                             m_payloadType == EmtcNtnPayloadType::TRANSPARENT)
                                ? m_feederLinkDelay
                                : Seconds(0.0);
    state.totalOneWayDelay = state.serviceLinkDelay + state.feederLinkDelay;
    state.totalRtt = state.totalOneWayDelay * 2;

    if (dist > 0.0)
    {
        Vector satVel = satMobility->GetVelocity();
        Vector ueVel = ueMobility->GetVelocity();
        Vector relVel = satVel - ueVel;
        Vector losUnit(relPos.x / dist, relPos.y / dist, relPos.z / dist);

        // Positive radial velocity = receding -> negative Doppler shift.
        double vRad = relVel.x * losUnit.x + relVel.y * losUnit.y + relVel.z * losUnit.z;
        state.radialVelocityMps = vRad;
        state.dopplerShiftHz = -(vRad / EMTC_SPEED_OF_LIGHT_MPS) * carrierFreqHz;

        // Tangential speed creates centripetal radial acceleration: a_rad ~ v_tang^2 / dist.
        double vSq = relVel.x * relVel.x + relVel.y * relVel.y + relVel.z * relVel.z;
        double vTangSq = std::max(0.0, vSq - vRad * vRad);
        double radialAccel = vTangSq / dist;
        state.dopplerRateHzPerSec = -(radialAccel / EMTC_SPEED_OF_LIGHT_MPS) * carrierFreqHz;
    }

    return state;
}

EmtcNtnSib31Config
EmtcNtnModel::BuildSib31Config(Ptr<const MobilityModel> satMobility,
                               const Vector& refPointEcef,
                               double carrierFreqHz,
                               double maxCellRadiusMeters) const
{
    EmtcNtnSib31Config sib31;
    sib31.ntnEnabled = (m_orbitType != EmtcNtnOrbitType::TERRESTRIAL);
    sib31.ephemerisEpoch = Simulator::Now();
    sib31.ulSyncValidityDuration = m_ulSyncValidityDuration;
    sib31.minElevationAngleDeg = m_minElevationAngleDeg;
    sib31.earthFixedCell = m_earthFixedCell;
    sib31.referencePointEcef = refPointEcef;
    sib31.maxUlContTxDurationMs = m_maxUlContTxDurationMs;
    sib31.ulResyncGapMs = m_ulResyncGapMs;

    if (!sib31.ntnEnabled || !satMobility)
    {
        return sib31;
    }

    Vector satPos = GetEcefPosition(satMobility);
    Vector satVel = satMobility->GetVelocity();
    sib31.satPositionEcef = satPos;
    sib31.satVelocityEcef = satVel;

    // Common TA corresponds to the round-trip propagation delay to the reference point
    // (plus feeder link RTT for transparent payloads).
    const double feederDelaySec = (m_payloadType == EmtcNtnPayloadType::TRANSPARENT)
                                      ? m_feederLinkDelay.GetSeconds()
                                      : 0.0;
    Vector rel = satPos - refPointEcef;
    double refDist = rel.GetLength();
    double oneWayRefSec = refDist / EMTC_SPEED_OF_LIGHT_MPS + feederDelaySec;
    sib31.commonTaSec = 2.0 * oneWayRefSec;

    if (refDist > 0.0)
    {
        Vector losUnit(rel.x / refDist, rel.y / refDist, rel.z / refDist);
        double vRad = satVel.x * losUnit.x + satVel.y * losUnit.y + satVel.z * losUnit.z;
        sib31.commonTaDriftSecPerSec = 2.0 * vRad / EMTC_SPEED_OF_LIGHT_MPS;
        double vSq = satVel.x * satVel.x + satVel.y * satVel.y + satVel.z * satVel.z;
        double vTangSq = std::max(0.0, vSq - vRad * vRad);
        sib31.commonTaDriftRateSecPerSec2 = 2.0 * (vTangSq / refDist) / EMTC_SPEED_OF_LIGHT_MPS;
    }

    // Account for worst-case slant range across cell footprint when picking K_cell_offset.
    double maxFootprintExtraRttMs =
        (2.0 * maxCellRadiusMeters / EMTC_SPEED_OF_LIGHT_MPS) * 1000.0;
    double refRttMs = sib31.commonTaSec * 1000.0;
    sib31.kCellOffsetMs = ComputeRecommendedKOffsetMs(refRttMs + maxFootprintExtraRttMs);

    // K_mac covers feeder link RTT for transparent payloads (0 for regenerative).
    sib31.kMacMs = (m_payloadType == EmtcNtnPayloadType::TRANSPARENT)
                       ? static_cast<uint16_t>(std::ceil(2.0 * feederDelaySec * 1000.0))
                       : 0;

    NS_LOG_INFO("Built SIB31: commonTa=" << sib31.commonTaSec * 1000.0
                                         << " ms, kCellOffset=" << sib31.kCellOffsetMs
                                         << " ms, kMac=" << sib31.kMacMs
                                         << " ms, freq=" << carrierFreqHz / 1e9 << " GHz");
    return sib31;
}

double
EmtcNtnModel::ComputePlannedUeTaSec(const EmtcNtnSib31Config& sib31,
                                    double elapsedSinceSyncSec,
                                    Ptr<const MobilityModel> ueMobility,
                                    double closedLoopTaUs) const
{
    if (!sib31.ntnEnabled)
    {
        return std::max(0.0, closedLoopTaUs * 1e-6);
    }

    const double dt = std::max(0.0, elapsedSinceSyncSec);
    const double taCommonSec = sib31.commonTaSec + sib31.commonTaDriftSecPerSec * dt +
                               0.5 * sib31.commonTaDriftRateSecPerSec2 * dt * dt;
    const double closedLoopTaSec = closedLoopTaUs * 1e-6;

    if (!m_preCompensationEnabled)
    {
        return std::max(0.0, taCommonSec + closedLoopTaSec);
    }

    // Propagate satellite ECEF position from SIB31 ephemeris state vector over dt.
    const Vector satPosEst = sib31.satPositionEcef + (sib31.satVelocityEcef * dt);
    const Vector uePos = ueMobility ? GetEcefPosition(ueMobility) : sib31.referencePointEcef;
    const double estUeDist = (satPosEst - uePos).GetLength();
    const double estRefDist = (satPosEst - sib31.referencePointEcef).GetLength();
    const double taUeSpecificSec = (2.0 * (estUeDist - estRefDist)) / EMTC_SPEED_OF_LIGHT_MPS;

    return std::max(0.0, taCommonSec + taUeSpecificSec + closedLoopTaSec);
}

EmtcNtnPrecompResult
EmtcNtnModel::ComputeUePrecompensation(const EmtcNtnLinkState& linkState,
                                       const EmtcNtnSib31Config& sib31,
                                       double carrierFreqHz,
                                       double elapsedSinceSyncSec,
                                       double continuousUlTxSec,
                                       Ptr<const MobilityModel> ueMobility,
                                       double closedLoopTaUs) const
{
    EmtcNtnPrecompResult res;
    if (!sib31.ntnEnabled)
    {
        return res;
    }

    const double trueTotalTaSec = linkState.totalRtt.GetSeconds();
    const double dt = std::max(0.0, elapsedSinceSyncSec);

    // 3GPP TS 36.213 Sec. 4.2.3: Common TA polynomial from SIB31 (ta-Common, drift, driftVariant).
    res.taCommonSec = sib31.commonTaSec + sib31.commonTaDriftSecPerSec * dt +
                      0.5 * sib31.commonTaDriftRateSecPerSec2 * dt * dt;

    // Propagate satellite ECEF state from SIB31 ephemeris (never from live satellite mobility).
    const Vector satPosEst = sib31.satPositionEcef + (sib31.satVelocityEcef * dt);
    const Vector satVelEst = sib31.satVelocityEcef;

    const Vector uePos = ueMobility ? GetEcefPosition(ueMobility) : sib31.referencePointEcef;
    const Vector ueVel = ueMobility ? ueMobility->GetVelocity() : Vector(0.0, 0.0, 0.0);

    // Differential UE-specific TA relative to SIB31 reference point.
    const Vector estRelPos = satPosEst - uePos;
    const double estUeDist = estRelPos.GetLength();
    const double estRefDist = (satPosEst - sib31.referencePointEcef).GetLength();
    res.taUeSpecificSec = (2.0 * (estUeDist - estRefDist)) / EMTC_SPEED_OF_LIGHT_MPS;

    const double closedLoopTaSec = closedLoopTaUs * 1e-6;
    const double feederDopplerHz =
        (m_payloadType == EmtcNtnPayloadType::TRANSPARENT) ? m_feederLinkDopplerHz : 0.0;

    if (!m_preCompensationEnabled)
    {
        // Without GNSS pre-compensation, UE applies only common TA + closed-loop TA and no Doppler
        // pre-compensation; differential propagation delay and full service-link Doppler remain.
        res.totalTaSec = std::max(0.0, res.taCommonSec + closedLoopTaSec);
        res.residualTimingErrorUs = (trueTotalTaSec - res.totalTaSec) * 1e6;
        res.precompDopplerHz = 0.0;
        res.residualFreqOffsetHz = linkState.dopplerShiftHz + feederDopplerHz;
        return res;
    }

    // With GNSS pre-compensation (TS 36.213 Sec. 4.2.3):
    // T_TA = T_TA,common + T_TA,UE-specific + T_TA,closed-loop + GNSS position error.
    // Positive residualTimingErrorUs indicates late UL arrival at eNB (under-advanced TX).
    const double posErrMeters = m_normalRng->GetValue() * m_gnssPositionErrorStdMeters;
    const double taGnssErrSec = (2.0 * posErrMeters) / EMTC_SPEED_OF_LIGHT_MPS;
    res.totalTaSec =
        std::max(0.0, res.taCommonSec + res.taUeSpecificSec + closedLoopTaSec + taGnssErrSec);
    res.residualTimingErrorUs = (trueTotalTaSec - res.totalTaSec) * 1e6;

    // Estimate service-link Doppler purely from propagated SIB31 ephemeris and UE GNSS velocity.
    double estDopplerHz = 0.0;
    if (estUeDist > 0.0)
    {
        const Vector estLosUnit(estRelPos.x / estUeDist,
                                estRelPos.y / estUeDist,
                                estRelPos.z / estUeDist);
        const Vector estRelVel = satVelEst - ueVel;
        const double estVRad =
            estRelVel.x * estLosUnit.x + estRelVel.y * estLosUnit.y + estRelVel.z * estLosUnit.z;
        estDopplerHz = -(estVRad / EMTC_SPEED_OF_LIGHT_MPS) * carrierFreqHz;
    }
    res.precompDopplerHz = -estDopplerHz;

    // Doppler residual = (true physical Doppler + UE pre-comp) + GNSS velocity / LO / UL drift.
    const double velErrMps = m_normalRng->GetValue() * m_gnssVelocityErrorStdMps;
    const double gnssDopplerErrHz = (velErrMps / EMTC_SPEED_OF_LIGHT_MPS) * carrierFreqHz;
    const double loErrHz = m_normalRng->GetValue() * (m_oscillatorAccuracyPpm * 1e-6 * carrierFreqHz);
    const double effectiveContSec = std::max(0.0, continuousUlTxSec);
    const double driftErrHz = 0.05 * linkState.dopplerRateHzPerSec * effectiveContSec;

    res.residualFreqOffsetHz = (linkState.dopplerShiftHz + res.precompDopplerHz) +
                               gnssDopplerErrHz + loErrHz + driftErrHz + feederDopplerHz;
    return res;
}

uint16_t
EmtcNtnModel::ComputeRecommendedKOffsetMs(double rttMs) const
{
    if (rttMs <= 0.0)
    {
        return 0;
    }
    return static_cast<uint16_t>(std::ceil(rttMs)) + m_kOffsetMarginMs;
}

uint16_t
EmtcNtnModel::ComputeUlResyncGapSubframes(uint16_t dataRepetitions) const
{
    if (m_orbitType == EmtcNtnOrbitType::TERRESTRIAL || m_maxUlContTxDurationMs == 0 ||
        dataRepetitions <= m_maxUlContTxDurationMs)
    {
        return 0;
    }
    uint16_t numGaps = static_cast<uint16_t>((dataRepetitions - 1) / m_maxUlContTxDurationMs);
    return static_cast<uint16_t>(numGaps * m_ulResyncGapMs);
}

int64_t
EmtcNtnModel::AssignStreams(int64_t stream)
{
    m_normalRng->SetStream(stream);
    return 1;
}

void
EmtcNtnModel::SetOrbitType(EmtcNtnOrbitType orbitType)
{
    m_orbitType = orbitType;
}

EmtcNtnOrbitType
EmtcNtnModel::GetOrbitType() const
{
    return m_orbitType;
}

void
EmtcNtnModel::SetPayloadType(EmtcNtnPayloadType payloadType)
{
    m_payloadType = payloadType;
}

EmtcNtnPayloadType
EmtcNtnModel::GetPayloadType() const
{
    return m_payloadType;
}

void
EmtcNtnModel::SetFeederLinkDelay(Time delay)
{
    m_feederLinkDelay = delay;
}

Time
EmtcNtnModel::GetFeederLinkDelay() const
{
    return m_feederLinkDelay;
}

void
EmtcNtnModel::SetMinElevationAngleDeg(double deg)
{
    m_minElevationAngleDeg = deg;
}

double
EmtcNtnModel::GetMinElevationAngleDeg() const
{
    return m_minElevationAngleDeg;
}

void
EmtcNtnModel::SetPreCompensationEnabled(bool enabled)
{
    m_preCompensationEnabled = enabled;
}

bool
EmtcNtnModel::IsPreCompensationEnabled() const
{
    return m_preCompensationEnabled;
}

void
EmtcNtnModel::SetUlSyncValidityDuration(Time duration)
{
    m_ulSyncValidityDuration = duration;
}

Time
EmtcNtnModel::GetUlSyncValidityDuration() const
{
    return m_ulSyncValidityDuration;
}

void
EmtcNtnModel::SetMaxUlContTxDurationMs(uint16_t ms)
{
    m_maxUlContTxDurationMs = ms;
}

uint16_t
EmtcNtnModel::GetMaxUlContTxDurationMs() const
{
    return m_maxUlContTxDurationMs;
}

void
EmtcNtnModel::SetUlResyncGapMs(uint16_t ms)
{
    m_ulResyncGapMs = ms;
}

uint16_t
EmtcNtnModel::GetUlResyncGapMs() const
{
    return m_ulResyncGapMs;
}

void
EmtcNtnModel::SetKOffsetMarginMs(uint16_t marginMs)
{
    m_kOffsetMarginMs = marginMs;
}

uint16_t
EmtcNtnModel::GetKOffsetMarginMs() const
{
    return m_kOffsetMarginMs;
}

} // namespace ns3
