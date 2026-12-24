/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_STATS_CALCULATOR_H
#define EMTC_STATS_CALCULATOR_H

#include "ns3/emtc-net-device.h"
#include "ns3/net-device-container.h"
#include "ns3/object.h"

#include <cstdint>
#include <ostream>
#include <string>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Aggregated KPI snapshot collected by EmtcStatsCalculator.
 */
struct EmtcSimulationKpis
{
    uint64_t dlTbTotal{0};
    uint64_t dlTbSuccess{0};
    double dlBler{0.0};
    double dlMeanSinrDb{0.0};
    double dlMeanRepetitions{0.0};

    uint64_t ulTbTotal{0};
    uint64_t ulTbSuccess{0};
    double ulBler{0.0};
    double ulMeanSinrDb{0.0};
    double ulMeanRepetitions{0.0};

    uint64_t dlGrants{0};
    uint64_t ulGrants{0};

    uint64_t rachAttemptsCompleted{0};
    uint64_t rachSuccesses{0};
    double rachMeanDelayMs{0.0};
};

/**
 * @ingroup emtc
 * @brief KPI trace collector and summary reporter for eMTC TN and NTN simulations.
 */
class EmtcStatsCalculator : public Object
{
  public:
    static TypeId GetTypeId();

    EmtcStatsCalculator();
    ~EmtcStatsCalculator() override;

    /**
     * @brief Connect trace sinks to an eNB device and its attached UE devices.
     * @param enbDev Serving EmtcEnbNetDevice.
     * @param ueDevs Container of EmtcUeNetDevices.
     */
    void ConnectTraces(Ptr<NetDevice> enbDev, const NetDeviceContainer& ueDevs);

    /**
     * @brief Compute aggregated KPI metrics across all traced events.
     * @return EmtcSimulationKpis struct.
     */
    EmtcSimulationKpis GetKpis() const;

    /**
     * @brief Print human-readable KPI summary to an output stream.
     * @param os Target stream (e.g., std::cout).
     * @param title Optional header label.
     */
    void PrintSummary(std::ostream& os, const std::string& title = "eMTC KPI Summary") const;

  private:
    void OnDlPhyRx(uint16_t cellId,
                   uint16_t rnti,
                   uint8_t mcs,
                   uint16_t reps,
                   double sinrDb,
                   double bler,
                   bool ok);
    void OnUlPhyRx(uint16_t cellId,
                   uint16_t rnti,
                   uint8_t mcs,
                   uint16_t reps,
                   double sinrDb,
                   double bler,
                   bool ok);
    void OnScheduling(uint64_t absSf,
                      uint16_t rnti,
                      bool isUl,
                      uint8_t mcs,
                      uint16_t tbsBytes,
                      uint16_t reps,
                      uint8_t harqId);
    void OnRachComplete(uint64_t imsi,
                        bool ok,
                        uint16_t rnti,
                        uint8_t ceLevel,
                        uint32_t attempts,
                        double delayMs);

    uint64_t m_dlTbTotal{0};
    uint64_t m_dlTbSuccess{0};
    double m_dlSinrSumDb{0.0};
    uint64_t m_dlRepsSum{0};

    uint64_t m_ulTbTotal{0};
    uint64_t m_ulTbSuccess{0};
    double m_ulSinrSumDb{0.0};
    uint64_t m_ulRepsSum{0};

    uint64_t m_dlGrants{0};
    uint64_t m_ulGrants{0};

    uint64_t m_rachTotal{0};
    uint64_t m_rachSuccess{0};
    double m_rachDelaySumMs{0.0};
};

} // namespace ns3

#endif // EMTC_STATS_CALCULATOR_H
