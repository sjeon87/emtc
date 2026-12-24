/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-helper.h"

#include "ns3/double.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/log.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcHelper");

NS_OBJECT_ENSURE_REGISTERED(EmtcHelper);

TypeId
EmtcHelper::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcHelper")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcHelper>();
    return tid;
}

EmtcHelper::EmtcHelper()
{
    NS_LOG_FUNCTION(this);
    m_schedulerFactory.SetTypeId("ns3::EmtcRrScheduler");
    m_pathlossFactory.SetTypeId("ns3::LogDistancePropagationLossModel");
    m_delayFactory.SetTypeId("ns3::ConstantSpeedPropagationDelayModel");
}

EmtcHelper::~EmtcHelper()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcHelper::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
    m_ntnModel = nullptr;
    Object::DoDispose();
}

void
EmtcHelper::SetCarrierConfiguration(double dlFreqHz, double ulFreqHz, uint16_t systemPrbs)
{
    m_dlCarrierFreqHz = dlFreqHz;
    m_ulCarrierFreqHz = ulFreqHz;
    m_systemPrbs = EmtcCommon::ValidateSystemPrbs(systemPrbs);
}

void
EmtcHelper::SetSchedulerType(const std::string& type)
{
    m_schedulerFactory.SetTypeId(type);
}

void
EmtcHelper::SetPathlossModelType(const std::string& type)
{
    m_pathlossFactory.SetTypeId(type);
}

void
EmtcHelper::SetPathlossModelAttribute(const std::string& name, const AttributeValue& value)
{
    m_pathlossFactory.Set(name, value);
}

void
EmtcHelper::SetPropagationDelayModelType(const std::string& type)
{
    m_delayFactory.SetTypeId(type);
}

void
EmtcHelper::SetChannels(Ptr<SpectrumChannel> dlChannel, Ptr<SpectrumChannel> ulChannel)
{
    m_dlChannel = dlChannel;
    m_ulChannel = ulChannel;
}

Ptr<SpectrumChannel>
EmtcHelper::GetDlChannel() const
{
    return m_dlChannel;
}

Ptr<SpectrumChannel>
EmtcHelper::GetUlChannel() const
{
    return m_ulChannel;
}

void
EmtcHelper::SetEnbAntennaGainDbi(double gainDbi)
{
    m_enbAntennaGainDbi = gainDbi;
}

void
EmtcHelper::SetUeAntennaGainDbi(double gainDbi)
{
    m_ueAntennaGainDbi = gainDbi;
}

void
EmtcHelper::SetEnbRadioParameters(double txPowerDbm, double noiseFigureDb)
{
    m_enbTxPowerDbm = txPowerDbm;
    m_enbNoiseFigureDb = noiseFigureDb;
}

void
EmtcHelper::SetUeRadioParameters(double txPowerDbm, double noiseFigureDb)
{
    m_ueTxPowerDbm = txPowerDbm;
    m_ueNoiseFigureDb = noiseFigureDb;
}

void
EmtcHelper::SetUeCapabilities(EmtcUeCategory cat, EmtcDuplexMode duplex)
{
    m_ueCategory = cat;
    m_duplexMode = duplex;
}

void
EmtcHelper::SetHarqConfiguration(uint8_t numProcesses, uint8_t maxRetx, bool feedbackEnabled)
{
    m_numHarqProcesses = std::clamp<uint8_t>(numProcesses, 1, EMTC_MAX_HARQ_PROCESSES);
    m_harqMaxRetx = maxRetx;
    m_harqFeedbackEnabled = feedbackEnabled;
}

void
EmtcHelper::SetNtnModel(Ptr<EmtcNtnModel> ntnModel)
{
    m_ntnModel = ntnModel;
}

Ptr<EmtcNtnModel>
EmtcHelper::GetNtnModel() const
{
    return m_ntnModel;
}

void
EmtcHelper::SetExtraChannelLossDb(double extraLossDb)
{
    m_extraChannelLossDb = std::max(0.0, extraLossDb);
}

void
EmtcHelper::EnsureChannelsInitialized()
{
    if (!m_dlChannel)
    {
        m_dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlLoss = m_pathlossFactory.Create<PropagationLossModel>();
        if (dlLoss)
        {
            // Set Frequency attribute if supported (e.g., ThreeGpp* / Friis models).
            TypeId::AttributeInformation info;
            if (dlLoss->GetInstanceTypeId().LookupAttributeByName("Frequency", &info))
            {
                dlLoss->SetAttribute("Frequency", DoubleValue(m_dlCarrierFreqHz));
            }
            m_dlChannel->AddPropagationLossModel(dlLoss);
        }
        auto dlDelay = m_delayFactory.Create<PropagationDelayModel>();
        if (dlDelay)
        {
            m_dlChannel->SetPropagationDelayModel(dlDelay);
        }
    }

    if (!m_ulChannel)
    {
        m_ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulLoss = m_pathlossFactory.Create<PropagationLossModel>();
        if (ulLoss)
        {
            TypeId::AttributeInformation info;
            if (ulLoss->GetInstanceTypeId().LookupAttributeByName("Frequency", &info))
            {
                ulLoss->SetAttribute("Frequency", DoubleValue(m_ulCarrierFreqHz));
            }
            m_ulChannel->AddPropagationLossModel(ulLoss);
        }
        auto ulDelay = m_delayFactory.Create<PropagationDelayModel>();
        if (ulDelay)
        {
            m_ulChannel->SetPropagationDelayModel(ulDelay);
        }
    }
}

Ptr<Object>
EmtcHelper::CreateAntenna(double gainDbi) const
{
    auto ant = CreateObject<IsotropicAntennaModel>();
    ant->SetAttribute("Gain", DoubleValue(gainDbi));
    return ant;
}

NetDeviceContainer
EmtcHelper::InstallEnbDevice(NodeContainer enbNodes)
{
    NS_LOG_FUNCTION(this << enbNodes.GetN());
    EnsureChannelsInitialized();

    NetDeviceContainer devices;
    for (uint32_t i = 0; i < enbNodes.GetN(); ++i)
    {
        Ptr<Node> node = enbNodes.Get(i);
        uint16_t cellId = m_nextCellId++;

        auto dev = CreateObject<EmtcEnbNetDevice>();
        auto dlSpecPhy = CreateObject<EmtcSpectrumPhy>();
        auto ulSpecPhy = CreateObject<EmtcSpectrumPhy>();
        auto phy = CreateObject<EmtcEnbPhy>();
        auto mac = CreateObject<EmtcEnbMac>();
        auto rrc = CreateObject<EmtcEnbRrc>();
        auto sched = m_schedulerFactory.Create<EmtcScheduler>();

        Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
        Ptr<Object> dlAnt = CreateAntenna(m_enbAntennaGainDbi);
        Ptr<Object> ulAnt = CreateAntenna(m_enbAntennaGainDbi);

        dlSpecPhy->SetDevice(dev);
        dlSpecPhy->SetMobility(mob);
        dlSpecPhy->SetChannel(m_dlChannel);
        dlSpecPhy->SetAntenna(dlAnt);
        dlSpecPhy->SetExtraRxLossDb(m_extraChannelLossDb);

        ulSpecPhy->SetDevice(dev);
        ulSpecPhy->SetMobility(mob);
        ulSpecPhy->SetChannel(m_ulChannel);
        ulSpecPhy->SetAntenna(ulAnt);
        ulSpecPhy->SetExtraRxLossDb(m_extraChannelLossDb);

        phy->SetSpectrumPhys(dlSpecPhy, ulSpecPhy);
        phy->SetCellId(cellId);
        phy->SetTxPowerDbm(m_enbTxPowerDbm);
        phy->SetNoiseFigureDb(m_enbNoiseFigureDb);
        phy->ConfigureCarrier(m_dlCarrierFreqHz, m_ulCarrierFreqHz, m_systemPrbs);

        if (m_ntnModel)
        {
            phy->SetNtnModel(m_ntnModel);
            // Pre-populate SIB31 immediately so Attach() sees valid K_offset / HARQ count before t=0.
            Vector refPt(0.0, 0.0, 0.0);
            if (mob)
            {
                Vector satPos = EmtcNtnModel::GetEcefPosition(mob);
                double len = satPos.GetLength();
                if (len > 1.0)
                {
                    double earthR = 6371000.0;
                    refPt = Vector(satPos.x * earthR / len,
                                   satPos.y * earthR / len,
                                   satPos.z * earthR / len);
                }
            }
            EmtcNtnSib31Config sib31 =
                m_ntnModel->BuildSib31Config(mob, refPt, m_dlCarrierFreqHz);
            sib31.numHarqProcesses = m_numHarqProcesses;
            sib31.defaultHarqFeedbackEnabled = m_harqFeedbackEnabled;
            phy->SetSib31Config(sib31);
            mac->SetRachCeConfigs(EmtcCommon::GetDefaultRachCeConfigs(sib31.ntnEnabled));
        }

        // Register UL receiver on UL SpectrumChannel after spectrum model is configured.
        m_ulChannel->AddRx(ulSpecPhy);

        mac->ConfigureHarqDefaults(m_numHarqProcesses, m_harqMaxRetx, m_harqFeedbackEnabled);
        mac->SetScheduler(sched);
        mac->SetPhy(phy);
        rrc->SetMac(mac);

        dev->SetNode(node);
        dev->SetCellId(cellId);
        dev->SetPhy(phy);
        dev->SetMac(mac);
        dev->SetRrc(rrc);

        node->AddDevice(dev);
        dev->Initialize();
        devices.Add(dev);
    }

    return devices;
}

NetDeviceContainer
EmtcHelper::InstallUeDevice(NodeContainer ueNodes)
{
    NS_LOG_FUNCTION(this << ueNodes.GetN());
    EnsureChannelsInitialized();

    NetDeviceContainer devices;
    for (uint32_t i = 0; i < ueNodes.GetN(); ++i)
    {
        Ptr<Node> node = ueNodes.Get(i);
        uint64_t imsi = m_nextImsi++;

        auto dev = CreateObject<EmtcUeNetDevice>();
        auto dlSpecPhy = CreateObject<EmtcSpectrumPhy>();
        auto ulSpecPhy = CreateObject<EmtcSpectrumPhy>();
        auto phy = CreateObject<EmtcUePhy>();
        auto mac = CreateObject<EmtcUeMac>();
        auto rrc = CreateObject<EmtcUeRrc>();

        Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
        Ptr<Object> dlAnt = CreateAntenna(m_ueAntennaGainDbi);
        Ptr<Object> ulAnt = CreateAntenna(m_ueAntennaGainDbi);

        dlSpecPhy->SetDevice(dev);
        dlSpecPhy->SetMobility(mob);
        dlSpecPhy->SetChannel(m_dlChannel);
        dlSpecPhy->SetAntenna(dlAnt);
        dlSpecPhy->SetExtraRxLossDb(m_extraChannelLossDb);

        ulSpecPhy->SetDevice(dev);
        ulSpecPhy->SetMobility(mob);
        ulSpecPhy->SetChannel(m_ulChannel);
        ulSpecPhy->SetAntenna(ulAnt);
        ulSpecPhy->SetExtraRxLossDb(m_extraChannelLossDb);

        phy->SetSpectrumPhys(dlSpecPhy, ulSpecPhy);
        phy->SetTxPowerDbm(m_ueTxPowerDbm);
        phy->SetNoiseFigureDb(m_ueNoiseFigureDb);
        phy->SetUeCategory(m_ueCategory);
        phy->SetDuplexMode(m_duplexMode);
        phy->ConfigureCarrier(m_dlCarrierFreqHz, m_ulCarrierFreqHz, m_systemPrbs);

        if (m_ntnModel)
        {
            phy->SetNtnModel(m_ntnModel);
        }

        // Register DL receiver on DL SpectrumChannel after spectrum model is configured.
        m_dlChannel->AddRx(dlSpecPhy);

        mac->SetPhy(phy);
        rrc->SetPhy(phy);
        rrc->SetMac(mac);

        dev->SetNode(node);
        dev->SetPhy(phy);
        dev->SetMac(mac);
        dev->SetRrc(rrc);
        dev->SetImsi(imsi);

        node->AddDevice(dev);
        dev->Initialize();
        devices.Add(dev);
    }

    return devices;
}

void
EmtcHelper::Attach(const NetDeviceContainer& ueDevs,
                   Ptr<NetDevice> enbDev,
                   EmtcCeMode ceMode,
                   EmtcCeLevel ceLevel)
{
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        Attach(ueDevs.Get(i), enbDev, ceMode, ceLevel);
    }
}

void
EmtcHelper::Attach(Ptr<NetDevice> ueDevBase,
                   Ptr<NetDevice> enbDevBase,
                   EmtcCeMode ceMode,
                   EmtcCeLevel ceLevel)
{
    auto ueDev = DynamicCast<EmtcUeNetDevice>(ueDevBase);
    auto enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevBase);
    NS_ABORT_MSG_IF(!ueDev || !enbDev, "Attach requires EmtcUeNetDevice and EmtcEnbNetDevice");

    ueDev->SetTargetEnb(enbDev);
    ueDev->GetPhy()->SetCellId(enbDev->GetCellId());
    ueDev->GetPhy()->SetServingEnbMobility(enbDev->GetNode()->GetObject<MobilityModel>());

    // Propagate SIB31 NTN config immediately for direct attach.
    if (enbDev->GetPhy()->GetSib31Config().ntnEnabled)
    {
        ueDev->GetPhy()->ApplySib31Config(enbDev->GetPhy()->GetSib31Config());
    }

    uint16_t rnti = enbDev->GetRrc()->AdmitUe(ueDev->GetImsi(),
                                              ueDev->GetPhy()->GetUeCategory(),
                                              ueDev->GetPhy()->GetDuplexMode(),
                                              ceMode,
                                              ceLevel);
    ueDev->GetRrc()->ConnectDirectly(rnti, ceMode, ceLevel, enbDev->GetMac());
}

void
EmtcHelper::AttachViaRach(const NetDeviceContainer& ueDevs,
                          Ptr<NetDevice> enbDevBase,
                          Time startTime,
                          Time stagger,
                          std::optional<EmtcCeLevel> forcedCeLevel)
{
    auto enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevBase);
    NS_ABORT_MSG_IF(!enbDev, "AttachViaRach requires EmtcEnbNetDevice");

    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        auto ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(i));
        if (!ueDev)
        {
            continue;
        }
        ueDev->SetTargetEnb(enbDev);
        ueDev->GetPhy()->SetCellId(enbDev->GetCellId());
        ueDev->GetPhy()->SetServingEnbMobility(enbDev->GetNode()->GetObject<MobilityModel>());

        if (enbDev->GetPhy()->GetSib31Config().ntnEnabled)
        {
            ueDev->GetPhy()->ApplySib31Config(enbDev->GetPhy()->GetSib31Config());
        }

        Time t = startTime + stagger * i;
        Simulator::Schedule(t,
                            &EmtcUeRrc::StartRandomAccessConnection,
                            ueDev->GetRrc(),
                            enbDev->GetMac(),
                            forcedCeLevel);
    }
}

void
EmtcHelper::EnablePsm(Ptr<NetDevice> ueDevBase, Time t3324, Time t3412, Time inactivityTimer)
{
    auto ueDev = DynamicCast<EmtcUeNetDevice>(ueDevBase);
    if (!ueDev || !ueDev->GetRrc() || !ueDev->GetRrc()->GetPowerSavingModel())
    {
        return;
    }
    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
    ps->SetPsmEnabled(true);
    ps->SetT3324(t3324);
    ps->SetT3412(t3412);
    ps->SetInactivityTimer(inactivityTimer);
}

void
EmtcHelper::EnableEdrx(Ptr<NetDevice> ueDevBase, Time edrxCycle, Time ptw, Time inactivityTimer)
{
    auto ueDev = DynamicCast<EmtcUeNetDevice>(ueDevBase);
    if (!ueDev || !ueDev->GetRrc() || !ueDev->GetRrc()->GetPowerSavingModel())
    {
        return;
    }
    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
    ps->SetEdrxEnabled(true);
    ps->SetEdrxCycle(edrxCycle);
    ps->SetPagingTimeWindow(ptw);
    ps->SetInactivityTimer(inactivityTimer);
}

int64_t
EmtcHelper::AssignStreams(const NetDeviceContainer& devs, int64_t stream)
{
    int64_t current = stream;
    if (m_dlChannel)
    {
        current += m_dlChannel->AssignStreams(current);
    }
    if (m_ulChannel)
    {
        current += m_ulChannel->AssignStreams(current);
    }
    if (m_ntnModel)
    {
        current += m_ntnModel->AssignStreams(current);
    }
    for (uint32_t i = 0; i < devs.GetN(); ++i)
    {
        if (auto enb = DynamicCast<EmtcEnbNetDevice>(devs.Get(i)))
        {
            current += enb->GetPhy()->GetErrorModel()->AssignStreams(current);
        }
        else if (auto ue = DynamicCast<EmtcUeNetDevice>(devs.Get(i)))
        {
            current += ue->GetPhy()->GetErrorModel()->AssignStreams(current);
            current += ue->GetMac()->AssignStreams(current);
        }
    }
    return current - stream;
}

} // namespace ns3
