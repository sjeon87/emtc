/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_NTN_HELPER_H
#define EMTC_NTN_HELPER_H

#include "emtc-helper.h"

#include "ns3/emtc-common.h"
#include "ns3/emtc-ntn-model.h"
#include "ns3/node-container.h"
#include "ns3/object.h"

namespace ns3
{

/**
 * @ingroup emtc
 * @brief High-level helper for configuring 3GPP Rel-17 eMTC NTN (IoT-NTN) deployments
 *        with LEO/GEO satellite mobility and 3GPP TR 38.811 NTN channels.
 */
class EmtcNtnHelper : public Object
{
  public:
    static TypeId GetTypeId();

    EmtcNtnHelper();
    ~EmtcNtnHelper() override;

    /**
     * @brief Configure an EmtcHelper with 3GPP TR 38.811 NTN propagation loss, channel condition,
     *        speed-of-light propagation delay, TR 36.763 link-budget radio presets, and EmtcNtnModel.
     * @param emtcHelper Target EmtcHelper to configure.
     * @param scenario TR 38.811 environment (DenseUrban, Urban, Suburban, Rural).
     * @param orbitType LEO_600, LEO_1200, or GEO.
     * @param payloadType TRANSPARENT (feeder + service delay) or REGENERATIVE (service delay only).
     * @param dlFreqHz DL carrier center frequency in Hz (default 2.0 GHz S-band per TR 36.763).
     * @param ulFreqHz UL carrier center frequency in Hz (default 1.98 GHz S-band).
     * @param systemPrbs System bandwidth in PRBs (default 25 PRBs = 5 MHz / 4 narrowbands).
     * @param shadowingEnabled Enable/disable TR 38.811 log-normal shadowing.
     * @return Created and attached EmtcNtnModel.
     */
    Ptr<EmtcNtnModel> ConfigureNtnSystem(Ptr<EmtcHelper> emtcHelper,
                                         EmtcNtnScenario scenario,
                                         EmtcNtnOrbitType orbitType,
                                         EmtcNtnPayloadType payloadType,
                                         double dlFreqHz = 2.0e9,
                                         double ulFreqHz = 1.98e9,
                                         uint16_t systemPrbs = 25,
                                         bool shadowingEnabled = true);

    /**
     * @brief Install a Geostationary (GEO) satellite mobility model (GeocentricEcefMobilityModel)
     *        at (latDeg, lonDeg, altitudeKm * 1000 m).
     * @param satNode Satellite node.
     * @param latDeg Sub-satellite latitude in degrees (typically 0.0).
     * @param lonDeg Sub-satellite longitude in degrees.
     * @param altitudeKm Orbit altitude in km (default 35786.0 km).
     */
    static void InstallGeoSatelliteMobility(Ptr<Node> satNode,
                                            double latDeg = 0.0,
                                            double lonDeg = 0.0,
                                            double altitudeKm = 35786.0);

    /**
     * @brief Install a LEO satellite mobility model (dynamic LeoCircularOrbitMobilityModel
     *        or static GeocentricEcefMobilityModel snapshot).
     * @param satNode Satellite node.
     * @param altitudeKm Orbit altitude in km (e.g., 600.0 or 1200.0).
     * @param inclinationDeg Orbital inclination in degrees (e.g., 53.0 or 90.0).
     * @param ascendingNodeLonDeg Longitude of ascending node in degrees.
     * @param argOfLatDeg Initial argument of latitude in degrees.
     * @param dynamicOrbit If true, install LeoCircularOrbitMobilityModel; if false, static ECEF.
     */
    static void InstallLeoSatelliteMobility(Ptr<Node> satNode,
                                            double altitudeKm = 600.0,
                                            double inclinationDeg = 53.0,
                                            double ascendingNodeLonDeg = 0.0,
                                            double argOfLatDeg = 0.0,
                                            bool dynamicOrbit = true);

    /**
     * @brief Install ground UE mobility models using GeocentricEcefMobilityModel clustered around
     *        a geographic cell center (latDeg, lonDeg, altitude 0 m).
     * @param ueNodes Ground UE nodes.
     * @param centerLatDeg Cell center latitude in degrees.
     * @param centerLonDeg Cell center longitude in degrees.
     * @param footprintRadiusMeters Radius over which UEs are distributed around cell center (m).
     */
    static void InstallGroundUeMobility(NodeContainer ueNodes,
                                        double centerLatDeg = 0.0,
                                        double centerLonDeg = 0.0,
                                        double footprintRadiusMeters = 10000.0);

    /**
     * @brief Check whether ns-3's CircularApertureAntennaModel is available in this build.
     * @return True if CircularApertureAntennaModel TypeId is registered.
     */
    static bool IsCircularApertureAntennaAvailable();
};

} // namespace ns3

#endif // EMTC_NTN_HELPER_H
