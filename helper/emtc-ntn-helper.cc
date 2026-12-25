/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-ntn-helper.h"

#include "ns3/boolean.h"
#include "ns3/channel-condition-model.h"
#include "ns3/double.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/log.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/three-gpp-propagation-loss-model.h"

#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcNtnHelper");

NS_OBJECT_ENSURE_REGISTERED(EmtcNtnHelper);

namespace
{
constexpr double kPi = 3.14159265358979323846;

Ptr<ThreeGppNTNPropagationLossModel>
CreateNtnPropagationLoss(EmtcNtnScenario scenario, double freqHz, bool shadowingEnabled)
{
    Ptr<ThreeGppNTNPropagationLossModel> loss;
    Ptr<ChannelConditionModel> cond;

    switch (scenario)
    {
    case EmtcNtnScenario::NTN_DENSE_URBAN:
        loss = CreateObject<ThreeGppNTNDenseUrbanPropagationLossModel>();
        cond = CreateObject<ThreeGppNTNDenseUrbanChannelConditionModel>();
        break;
    case EmtcNtnScenario::NTN_URBAN:
        loss = CreateObject<ThreeGppNTNUrbanPropagationLossModel>();
        cond = CreateObject<ThreeGppNTNUrbanChannelConditionModel>();
        break;
    case EmtcNtnScenario::NTN_SUBURBAN:
        loss = CreateObject<ThreeGppNTNSuburbanPropagationLossModel>();
        cond = CreateObject<ThreeGppNTNSuburbanChannelConditionModel>();
        break;
    case EmtcNtnScenario::NTN_RURAL:
    default:
        loss = CreateObject<ThreeGppNTNRuralPropagationLossModel>();
        cond = CreateObject<ThreeGppNTNRuralChannelConditionModel>();
        break;
    }

    loss->SetAttribute("Frequency", DoubleValue(freqHz));
    loss->SetAttribute("ShadowingEnabled", BooleanValue(shadowingEnabled));
    loss->SetChannelConditionModel(cond);
    return loss;
}

} // namespace

TypeId
EmtcNtnHelper::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcNtnHelper")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcNtnHelper>();
    return tid;
}

EmtcNtnHelper::EmtcNtnHelper()
{
    NS_LOG_FUNCTION(this);
}

EmtcNtnHelper::~EmtcNtnHelper()
{
    NS_LOG_FUNCTION(this);
}

Ptr<EmtcNtnModel>
EmtcNtnHelper::ConfigureNtnSystem(Ptr<EmtcHelper> emtcHelper,
                                  EmtcNtnScenario scenario,
                                  EmtcNtnOrbitType orbitType,
                                  EmtcNtnPayloadType payloadType,
                                  double dlFreqHz,
                                  double ulFreqHz,
                                  uint16_t systemPrbs,
                                  bool shadowingEnabled)
{
    NS_LOG_FUNCTION(this << emtcHelper);
    NS_ABORT_MSG_IF(!emtcHelper, "EmtcHelper must not be null");

    auto ntnModel = CreateObject<EmtcNtnModel>();
    ntnModel->SetOrbitType(orbitType);
    ntnModel->SetPayloadType(payloadType);

    // 3GPP TR 36.763 S-band presets for LEO (600/1200 km) and GEO (35,786 km).
    // Per TS 36.212 / TS 36.213 / TR 36.763, LTE eMTC supports up to 10 DL HARQ processes in CE
    // Mode A HD-FDD, 8 in CE Mode A FD-FDD DL and all CE Mode A UL, and 2 in CE Mode B
    // (enforced per UE and direction in EmtcEnbMac).
    if (orbitType == EmtcNtnOrbitType::GEO)
    {
        ntnModel->SetFeederLinkDelay(payloadType == EmtcNtnPayloadType::TRANSPARENT
                                         ? MilliSeconds(125)
                                         : Seconds(0.0));
        // GEO Set-1: high-gain parabolic dish (~51 dBi), LTE eMTC HD-FDD max 10 DL HARQ (UL capped at 8).
        emtcHelper->SetEnbAntennaGainDbi(51.0);
        emtcHelper->SetEnbRadioParameters(49.0, 5.0);
        emtcHelper->SetHarqConfiguration(EMTC_CE_MODE_A_HD_FDD_MAX_HARQ_PROCESSES, 3, true);
    }
    else if (orbitType == EmtcNtnOrbitType::LEO_1200)
    {
        ntnModel->SetFeederLinkDelay(payloadType == EmtcNtnPayloadType::TRANSPARENT
                                         ? MilliSeconds(6)
                                         : Seconds(0.0));
        // LEO-1200 Set-1: ~30 dBi satellite beam gain, 8 HARQ processes (CE Mode A default).
        emtcHelper->SetEnbAntennaGainDbi(30.0);
        emtcHelper->SetEnbRadioParameters(43.0, 5.0);
        emtcHelper->SetHarqConfiguration(EMTC_CE_MODE_A_FD_FDD_MAX_HARQ_PROCESSES, 3, true);
    }
    else
    {
        // LEO-600 default: ~30 dBi satellite beam gain, 3 ms transparent feeder link, 8 HARQ procs.
        ntnModel->SetFeederLinkDelay(payloadType == EmtcNtnPayloadType::TRANSPARENT
                                         ? MilliSeconds(3)
                                         : Seconds(0.0));
        emtcHelper->SetEnbAntennaGainDbi(30.0);
        emtcHelper->SetEnbRadioParameters(40.0, 5.0);
        emtcHelper->SetHarqConfiguration(EMTC_CE_MODE_A_FD_FDD_MAX_HARQ_PROCESSES, 3, true);
    }

    // Power Class 3 IoT-NTN UE (23 dBm, 0 dBi omnidirectional antenna, 7 dB NF).
    emtcHelper->SetUeAntennaGainDbi(0.0);
    emtcHelper->SetUeRadioParameters(23.0, 7.0);
    emtcHelper->SetCarrierConfiguration(dlFreqHz, ulFreqHz, systemPrbs);
    emtcHelper->SetNtnModel(ntnModel);

    // Build DL and UL MultiModelSpectrumChannels with 3GPP TR 38.811 NTN pathloss + speed-of-light delay.
    auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
    dlChannel->AddPropagationLossModel(
        CreateNtnPropagationLoss(scenario, dlFreqHz, shadowingEnabled));
    dlChannel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());

    auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
    ulChannel->AddPropagationLossModel(
        CreateNtnPropagationLoss(scenario, ulFreqHz, shadowingEnabled));
    ulChannel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());

    emtcHelper->SetChannels(dlChannel, ulChannel);
    return ntnModel;
}

void
EmtcNtnHelper::InstallGeoSatelliteMobility(Ptr<Node> satNode,
                                           double latDeg,
                                           double lonDeg,
                                           double altitudeKm)
{
    auto mob = CreateObject<GeocentricEcefMobilityModel>();
    mob->SetGeographicPosition(Vector(latDeg, lonDeg, altitudeKm * 1000.0));
    satNode->AggregateObject(mob);
}

void
EmtcNtnHelper::InstallLeoSatelliteMobility(Ptr<Node> satNode,
                                           double altitudeKm,
                                           double inclinationDeg,
                                           double ascendingNodeLonDeg,
                                           double argOfLatDeg,
                                           bool dynamicOrbit)
{
    if (dynamicOrbit)
    {
        auto leo = CreateObject<LeoCircularOrbitMobilityModel>();
        leo->SetAltitudeKm(altitudeKm);
        leo->SetInclination(inclinationDeg);
        leo->SetAttribute("Resolution", TimeValue(MilliSeconds(100)));
        // LeoCircularOrbitMobilityModel::SetPosition expects (longitudeDeg, argOfLatDeg, satIdx).
        leo->SetPosition(Vector(ascendingNodeLonDeg, argOfLatDeg, 0.0));
        satNode->AggregateObject(leo);
    }
    else
    {
        auto mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(Vector(argOfLatDeg, ascendingNodeLonDeg, altitudeKm * 1000.0));
        satNode->AggregateObject(mob);
    }
}

void
EmtcNtnHelper::InstallGroundUeMobility(NodeContainer ueNodes,
                                       double centerLatDeg,
                                       double centerLonDeg,
                                       double footprintRadiusMeters)
{
    // Approx meters per degree latitude on spherical Earth (~111,195 m/deg).
    constexpr double kMetersPerDegLat = 111195.0;
    double cosLat = std::max(0.1, std::cos(centerLatDeg * kPi / 180.0));

    for (uint32_t i = 0; i < ueNodes.GetN(); ++i)
    {
        auto mob = CreateObject<GeocentricEcefMobilityModel>();
        double lat = centerLatDeg;
        double lon = centerLonDeg;
        if (ueNodes.GetN() > 1 && footprintRadiusMeters > 0.0)
        {
            double angle = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(ueNodes.GetN());
            double frac = 0.25 + 0.75 * (static_cast<double>(i + 1) / static_cast<double>(ueNodes.GetN()));
            double dNorth = footprintRadiusMeters * frac * std::sin(angle);
            double dEast = footprintRadiusMeters * frac * std::cos(angle);
            lat = std::clamp(centerLatDeg + dNorth / kMetersPerDegLat, -89.9, 89.9);
            lon = centerLonDeg + dEast / (kMetersPerDegLat * cosLat);
        }
        // Altitude 0.0 m ensures consistent hemisphere / ground identification in TR 38.811 models.
        mob->SetGeographicPosition(Vector(lat, lon, 0.0));
        ueNodes.Get(i)->AggregateObject(mob);
    }
}

bool
EmtcNtnHelper::IsCircularApertureAntennaAvailable()
{
    TypeId tid;
    return TypeId::LookupByNameFailSafe("ns3::CircularApertureAntennaModel", &tid);
}

} // namespace ns3
