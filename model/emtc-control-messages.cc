/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-control-messages.h"

namespace ns3
{

EmtcSib1BrMessage::EmtcSib1BrMessage()
{
    SetMessageType(MessageType::SIB1_BR);
}

EmtcSib31NtnMessage::EmtcSib31NtnMessage()
{
    SetMessageType(MessageType::SIB31_NTN);
}

EmtcMpdcchDciMessage::EmtcMpdcchDciMessage(EmtcDirection dir)
{
    SetMessageType(dir == EmtcDirection::DOWNLINK ? MessageType::MPDCCH_DL_DCI
                                                  : MessageType::MPDCCH_UL_DCI);
    grant.direction = dir;
}

EmtcRachPreambleMessage::EmtcRachPreambleMessage()
{
    SetMessageType(MessageType::RACH_PREAMBLE);
}

EmtcRachRarMessage::EmtcRachRarMessage()
{
    SetMessageType(MessageType::RACH_RAR);
}

EmtcRrcConnRequestMessage::EmtcRrcConnRequestMessage()
{
    SetMessageType(MessageType::RRC_CONN_REQUEST);
}

EmtcRrcConnSetupMessage::EmtcRrcConnSetupMessage()
{
    SetMessageType(MessageType::RRC_CONN_SETUP);
}

EmtcHarqFeedbackMessage::EmtcHarqFeedbackMessage()
{
    SetMessageType(MessageType::HARQ_FEEDBACK);
}

EmtcBsrMessage::EmtcBsrMessage()
{
    SetMessageType(MessageType::BSR);
}

EmtcCqiReportMessage::EmtcCqiReportMessage()
{
    SetMessageType(MessageType::CQI_REPORT);
}

EmtcTaCommandMessage::EmtcTaCommandMessage()
{
    SetMessageType(MessageType::TA_COMMAND);
}

EmtcPagingMessage::EmtcPagingMessage()
{
    SetMessageType(MessageType::PAGING);
}

} // namespace ns3
