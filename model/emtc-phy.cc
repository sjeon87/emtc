/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-phy.h"

#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/uinteger.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcPhy");

NS_OBJECT_ENSURE_REGISTERED(EmtcPhy);

TypeId
EmtcPhy::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcPhy")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddAttribute("DlCarrierFreqHz",
                                          "Downlink carrier center frequency in Hz",
                                          DoubleValue(2.0e9),
                                          MakeDoubleAccessor(&EmtcPhy::m_dlCarrierFreqHz),
                                          MakeDoubleChecker<double>(1e6))
                            .AddAttribute("UlCarrierFreqHz",
                                          "Uplink carrier center frequency in Hz",
                                          DoubleValue(1.9e9),
                                          MakeDoubleAccessor(&EmtcPhy::m_ulCarrierFreqHz),
                                          MakeDoubleChecker<double>(1e6))
                            .AddAttribute("SystemPrbs",
                                          "Carrier bandwidth in PRBs (6, 15, 25, 50, 75, 100)",
                                          UintegerValue(25),
                                          MakeUintegerAccessor(&EmtcPhy::m_systemPrbs),
                                          MakeUintegerChecker<uint16_t>(6, 100))
                            .AddAttribute("TxPowerDbm",
                                          "Transmit power in dBm",
                                          DoubleValue(43.0),
                                          MakeDoubleAccessor(&EmtcPhy::m_txPowerDbm),
                                          MakeDoubleChecker<double>(-30.0, 70.0))
                            .AddAttribute("NoiseFigureDb",
                                          "Receiver noise figure in dB",
                                          DoubleValue(5.0),
                                          MakeDoubleAccessor(&EmtcPhy::m_noiseFigureDb),
                                          MakeDoubleChecker<double>(0.0, 30.0));
    return tid;
}

EmtcPhy::EmtcPhy()
    : m_errorModel(CreateObject<EmtcErrorModel>())
{
    NS_LOG_FUNCTION(this);
}

EmtcPhy::~EmtcPhy()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_dlSpectrumPhy = nullptr;
    m_ulSpectrumPhy = nullptr;
    m_errorModel = nullptr;
    m_ntnModel = nullptr;
    Object::DoDispose();
}

void
EmtcPhy::SetSpectrumPhys(Ptr<EmtcSpectrumPhy> dlPhy, Ptr<EmtcSpectrumPhy> ulPhy)
{
    m_dlSpectrumPhy = dlPhy;
    m_ulSpectrumPhy = ulPhy;
}

Ptr<EmtcSpectrumPhy>
EmtcPhy::GetDlSpectrumPhy() const
{
    return m_dlSpectrumPhy;
}

Ptr<EmtcSpectrumPhy>
EmtcPhy::GetUlSpectrumPhy() const
{
    return m_ulSpectrumPhy;
}

void
EmtcPhy::SetCellId(uint16_t cellId)
{
    m_cellId = cellId;
}

uint16_t
EmtcPhy::GetCellId() const
{
    return m_cellId;
}

void
EmtcPhy::ConfigureCarrier(double dlFreqHz, double ulFreqHz, uint16_t systemPrbs)
{
    m_dlCarrierFreqHz = dlFreqHz;
    m_ulCarrierFreqHz = ulFreqHz;
    m_systemPrbs = EmtcCommon::ValidateSystemPrbs(systemPrbs);

    if (m_dlSpectrumPhy)
    {
        m_dlSpectrumPhy->ConfigureSpectrum(m_dlCarrierFreqHz, m_systemPrbs, m_noiseFigureDb);
    }
    if (m_ulSpectrumPhy)
    {
        m_ulSpectrumPhy->ConfigureSpectrum(m_ulCarrierFreqHz, m_systemPrbs, m_noiseFigureDb);
    }
}

void
EmtcPhy::SetTxPowerDbm(double txPowerDbm)
{
    m_txPowerDbm = txPowerDbm;
}

double
EmtcPhy::GetTxPowerDbm() const
{
    return m_txPowerDbm;
}

void
EmtcPhy::SetNoiseFigureDb(double noiseFigureDb)
{
    m_noiseFigureDb = noiseFigureDb;
    if (m_dlSpectrumPhy)
    {
        m_dlSpectrumPhy->ConfigureSpectrum(m_dlCarrierFreqHz, m_systemPrbs, m_noiseFigureDb);
    }
    if (m_ulSpectrumPhy)
    {
        m_ulSpectrumPhy->ConfigureSpectrum(m_ulCarrierFreqHz, m_systemPrbs, m_noiseFigureDb);
    }
}

double
EmtcPhy::GetNoiseFigureDb() const
{
    return m_noiseFigureDb;
}

double
EmtcPhy::GetDlCarrierFreqHz() const
{
    return m_dlCarrierFreqHz;
}

double
EmtcPhy::GetUlCarrierFreqHz() const
{
    return m_ulCarrierFreqHz;
}

uint16_t
EmtcPhy::GetSystemPrbs() const
{
    return m_systemPrbs;
}

uint8_t
EmtcPhy::GetNumNarrowbands() const
{
    return EmtcCommon::GetNumNarrowbands(m_systemPrbs);
}

void
EmtcPhy::SetErrorModel(Ptr<EmtcErrorModel> errorModel)
{
    m_errorModel = errorModel;
}

Ptr<EmtcErrorModel>
EmtcPhy::GetErrorModel() const
{
    return m_errorModel;
}

void
EmtcPhy::SetNtnModel(Ptr<EmtcNtnModel> ntnModel)
{
    m_ntnModel = ntnModel;
}

Ptr<EmtcNtnModel>
EmtcPhy::GetNtnModel() const
{
    return m_ntnModel;
}

} // namespace ns3
