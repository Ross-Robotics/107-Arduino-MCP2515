/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

#ifndef MCP2515_MCP2515_CONFIG_H_
#define MCP2515_MCP2515_CONFIG_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2515_Io.h"
#include "MCP2515_Types.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2515
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

enum class Mode : uint8_t
{
  Normal     = 0x00,
  Sleep      = 0x20,
  Loopback   = 0x40,
  ListenOnly = 0x60,
  Config     = 0x80
};

typedef struct
{
  uint8_t CNF1;
  uint8_t CNF2;
  uint8_t CNF3;
} CanBitRateConfig;

/**************************************************************************************
 * GLOBAL CONSTANTS
 **************************************************************************************/

static CanBitRateConfig constexpr BitRate_10kBPS_16MHz  = {0x31, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_20kBPS_16MHz  = {0x18, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_50kBPS_16MHz  = {0x09, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_100kBPS_16MHz  = {0x04, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_125kBPS_16MHz  = {0x03, 0xF0, 0x86};
static CanBitRateConfig constexpr BitRate_250kBPS_16MHz  = {0x41, 0xF1, 0x85};
static CanBitRateConfig constexpr BitRate_500kBPS_16MHz  = {0x00, 0xF0, 0x86};
static CanBitRateConfig constexpr BitRate_800kBPS_16MHz  = {0x00, 0x9a, 0x01};
static CanBitRateConfig constexpr BitRate_1000kBPS_16MHz = {0x00, 0xD0, 0x82};

static CanBitRateConfig constexpr BitRate_10kBPS_8MHz  = {0x18, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_20kBPS_8MHz  = {0x09, 0xbf, 0x02};
static CanBitRateConfig constexpr BitRate_50kBPS_8MHz  = {0x04, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_100kBPS_8MHz  = {0x01, 0xbf, 0x02};
static CanBitRateConfig constexpr BitRate_125kBPS_8MHz  = {0x01, 0xb1, 0x05};
static CanBitRateConfig constexpr BitRate_250kBPS_8MHz  = {0x00, 0xb1, 0x05};
static CanBitRateConfig constexpr BitRate_500kBPS_8MHz  = {0x00, 0x90, 0x02};
static CanBitRateConfig constexpr BitRate_800kBPS_8MHz  = {0x00, 0x80, 0x01};
static CanBitRateConfig constexpr BitRate_1000kBPS_8MHz = {0x00, 0x80, 0x00};

static CanBitRateConfig constexpr BitRate_10kBPS_10MHz  = {0x18, 0xbf, 0x02};
static CanBitRateConfig constexpr BitRate_20kBPS_10MHz  = {0x18, 0x9a, 0x01};
static CanBitRateConfig constexpr BitRate_50kBPS_10MHz  = {0x04, 0xbf, 0x02};
static CanBitRateConfig constexpr BitRate_100kBPS_10MHz  = {0x04, 0x9a, 0x01};
static CanBitRateConfig constexpr BitRate_125kBPS_10MHz  = {0x01, 0xB6, 0x04};
static CanBitRateConfig constexpr BitRate_250kBPS_10MHz  = {0x00, 0xB6, 0x04};
static CanBitRateConfig constexpr BitRate_500kBPS_10MHz  = {0x00, 0x9A, 0x01};
//static CanBitRateConfig constexpr BitRate_800kBPS_10MHz  = {0x00, 0x00, 0x00}; // 10 mhz is to slow for this speed - not possible
static CanBitRateConfig constexpr BitRate_1000kBPS_10MHz = {0x00, 0x80, 0x01};

static CanBitRateConfig constexpr BitRate_10kBPS_12MHz = {0x27, 0xad, 0x01};
static CanBitRateConfig constexpr BitRate_20kBPS_12MHz = {0x13, 0xad, 0x01};
static CanBitRateConfig constexpr BitRate_50kBPS_12MHz = {0x07, 0xad, 0x01};
static CanBitRateConfig constexpr BitRate_100kBPS_12MHz = {0x03, 0xad, 0x01};
static CanBitRateConfig constexpr BitRate_125kBPS_12MHz = {0x02, 0xb5, 0x01};
static CanBitRateConfig constexpr BitRate_250kBPS_12MHz = {0x01, 0xa3, 0x01};
static CanBitRateConfig constexpr BitRate_500kBPS_12MHz = {0x00, 0xa3, 0x01};
//static CanBitRateConfig constexpr BitRate_800kBPS_12MHz = {0x00, 0x00, 0x00}; // 12 mhz is to slow for this speed - not possible
static CanBitRateConfig constexpr BitRate_1000kBPS_12MHz = {0x00, 0x88, 0x01};

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

class MCP2515_Config
{
public:
  MCP2515_Config(MCP2515_Io & io, MilliSecondFunc millis);


         void setMode            (Mode const mode, std::function<void(bool)> on_complete);
         void setBitRateConfig   (CanBitRateConfig const bit_rate_config, SpiCompletionCallback on_complete);

  inline void setFilterId_RxF0  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF0SIDH, id, std::move(on_complete)); }
  inline void setFilterId_RxF1  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF1SIDH, id, std::move(on_complete)); }
  inline void setFilterId_RxF2  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF2SIDH, id, std::move(on_complete)); }
  inline void setFilterId_RxF3  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF3SIDH, id, std::move(on_complete)); }
  inline void setFilterId_RxF4  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF4SIDH, id, std::move(on_complete)); }
  inline void setFilterId_RxF5  (uint32_t const id, SpiCompletionCallback on_complete)   { setFilterId(Register::RXF5SIDH, id, std::move(on_complete)); }
  inline void setFilterMask_RxB0(uint32_t const mask, SpiCompletionCallback on_complete) { setFilterMask(Register::RXM0SIDH, mask, std::move(on_complete)); }
  inline void setFilterMask_RxB1(uint32_t const mask, SpiCompletionCallback on_complete) { setFilterMask(Register::RXM1SIDH, mask, std::move(on_complete)); }

  inline void enableIntFlag      (CANINTE const int_flag, SpiCompletionCallback on_complete) { _io.setBit(Register::CANINTE, bp(int_flag), std::move(on_complete)); }
  inline void disableFilter_RxB0 (SpiCompletionCallback on_complete)                        { _io.modifyRegister(Register::RXB0CTRL, RXB0CTRL_RXM_MASK, RXB0CTRL_RXM_MASK, std::move(on_complete)); }
  inline void disableFilter_RxB1 (SpiCompletionCallback on_complete)                        { _io.modifyRegister(Register::RXB1CTRL, RXB1CTRL_RXM_MASK, RXB1CTRL_RXM_MASK, std::move(on_complete)); }
  inline void enableRollover_RxB0(SpiCompletionCallback on_complete)                        { _io.setBit(Register::RXB0CTRL, bp(RXB0CTRL::BUKT), std::move(on_complete)); }
  inline void enableFilter_RxB0  (SpiCompletionCallback on_complete)                        { _io.modifyRegister(Register::RXB0CTRL, RXB0CTRL_RXM_MASK, 0, std::move(on_complete)); }
  inline void enableFilter_RxB1  (SpiCompletionCallback on_complete)                        { _io.modifyRegister(Register::RXB1CTRL, RXB1CTRL_RXM_MASK, 0, std::move(on_complete)); }


private:
  MCP2515_Io & _io;
  MilliSecondFunc _millis;

  /* Scratch state for async setMode polling */
  uint8_t _mode_poll_result{0};

  void setFilterId  (Register const rxf_n_sidh, uint32_t const id, SpiCompletionCallback on_complete);
  void setFilterMask(Register const rxm_n_sidh, uint32_t const mask, SpiCompletionCallback on_complete);
  void pollModeReady(uint8_t mode_val, unsigned long start, std::function<void(bool)> on_complete);
};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2515 */

#endif /* MCP2515_MCP2515_CONFIG_H_ */
