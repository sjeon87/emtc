/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-spectrum-signal-parameters.h"

#include "emtc-control-messages.h"

#include "ns3/log.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcSpectrumSignalParameters");

EmtcSpectrumSignalParameters::EmtcSpectrumSignalParameters()
{
    NS_LOG_FUNCTION(this);
}

EmtcSpectrumSignalParameters::~EmtcSpectrumSignalParameters()
{
    NS_LOG_FUNCTION(this);
}

EmtcSpectrumSignalParameters::EmtcSpectrumSignalParameters(const EmtcSpectrumSignalParameters& p)
    : SpectrumSignalParameters(p),
      signalType(p.signalType),
      cellId(p.cellId),
      rnti(p.rnti),
      imsi(p.imsi),
      narrowbandIndex(p.narrowbandIndex),
      activePrbs(p.activePrbs),
      harqProcessId(p.harqProcessId),
      ndi(p.ndi),
      mcs(p.mcs),
      tbsBytes(p.tbsBytes),
      repetitionIndex(p.repetitionIndex),
      totalRepetitions(p.totalRepetitions),
      isHopSubframe(p.isHopSubframe),
      isRar(p.isRar),
      ceMode(p.ceMode),
      ueCategory(p.ueCategory),
      logicalSubframe(p.logicalSubframe),
      appliedPrecompFreqHz(p.appliedPrecompFreqHz),
      residualFreqOffsetHz(p.residualFreqOffsetHz),
      residualTimingOffsetUs(p.residualTimingOffsetUs),
      extraPathlossDb(p.extraPathlossDb),
      ctrlMsgList(p.ctrlMsgList)
{
    NS_LOG_FUNCTION(this << &p);
    if (p.packetBurst)
    {
        packetBurst = p.packetBurst->Copy();
    }
}

Ptr<SpectrumSignalParameters>
EmtcSpectrumSignalParameters::Copy() const
{
    NS_LOG_FUNCTION(this);
    return Create<EmtcSpectrumSignalParameters>(*this);
}

} // namespace ns3
