/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

#ifndef ARDUINO_MCP2515_H_
#define ARDUINO_MCP2515_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "MCP2515/MCP2515_Io.h"
#include "MCP2515/MCP2515_Config.h"
#include "MCP2515/MCP2515_Control.h"
#include "MCP2515/MCP2515_Types.h"

#undef min
#undef max
#include <vector>
#include <string>
#include <functional>

// #if defined __has_include
// #  if __has_include (<libcanard/canard.h>)
// #    include <libcanard/canard.h>
// #    define LIBCANARD 1
// #  elif __has_include (<canard.h>)
// #    include <canard.h>
// #    define LIBCANARD 1
// #  endif
// #else
// #  define LIBCANARD 0
// #endif

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

enum class CanBitRate : size_t
{
  BR_10kBPS_16MHZ = 0,
  BR_20kBPS_16MHZ,
  BR_50kBPS_16MHZ,
  BR_100kBPS_16MHZ,
  BR_125kBPS_16MHZ,
  BR_250kBPS_16MHZ,
  BR_500kBPS_16MHZ,
  BR_800kBPS_16MHZ,
  BR_1000kBPS_16MHZ,

  BR_10kBPS_8MHZ,
  BR_20kBPS_8MHZ,
  BR_50kBPS_8MHZ,
  BR_100kBPS_8MHZ,
  BR_125kBPS_8MHZ,
  BR_250kBPS_8MHZ,
  BR_500kBPS_8MHZ,
  BR_800kBPS_8MHZ,
  BR_1000kBPS_8MHZ,

  BR_10kBPS_10MHZ,
  BR_20kBPS_10MHZ,
  BR_50kBPS_10MHZ,
  BR_100kBPS_10MHZ,
  BR_125kBPS_10MHZ,
  BR_250kBPS_10MHZ,
  BR_500kBPS_10MHZ,
  BR_1000kBPS_10MHZ,

  BR_10kBPS_12MHZ,
  BR_20kBPS_12MHZ,
  BR_50kBPS_12MHZ,
  BR_100kBPS_12MHZ,
  BR_125kBPS_12MHZ,
  BR_250kBPS_12MHZ,
  BR_500kBPS_12MHZ,
  BR_1000kBPS_12MHZ
};

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class ArduinoMCP2515
{

public:

  ArduinoMCP2515(MCP2515::SpiSelectFunc select,
                 MCP2515::SpiDeselectFunc deselect,
                 MCP2515::SpiAsyncTransferFunc async_transfer,
                 MicroSecondFunc micros,
                 MilliSecondFunc millis,
                 OnReceiveBufferFullFunc on_rx_buf_full,
                 OnTransmitBufferEmptyFunc on_tx_buf_empty,
                 OnCanErrorFunc on_error,
                 OnCanWarningFunc on_warning);

  ArduinoMCP2515(MCP2515::SpiSelectFunc select,
                 MCP2515::SpiDeselectFunc deselect,
                 MCP2515::SpiAsyncTransferFunc async_transfer,
                 MicroSecondFunc micros,
                 MilliSecondFunc millis,
                 OnReceiveBufferFullFunc on_rx_buf_full,
                 OnTransmitBufferEmptyFunc on_tx_buf_empty)
  : ArduinoMCP2515{select, deselect, async_transfer, micros, millis, on_rx_buf_full, on_tx_buf_empty, nullptr, nullptr}
  { }


  void begin(MCP2515::SpiCompletionCallback on_complete);

  void setBitRate(CanBitRate const bit_rate, MCP2515::SpiCompletionCallback on_complete);

  void setNormalMode    (std::function<void(bool)> on_complete) { _cfg.setMode(MCP2515::Mode::Normal, std::move(on_complete)); }
  void setSleepMode     (std::function<void(bool)> on_complete) { _cfg.setMode(MCP2515::Mode::Sleep, std::move(on_complete)); }
  void setLoopbackMode  (std::function<void(bool)> on_complete) { _cfg.setMode(MCP2515::Mode::Loopback, std::move(on_complete)); }
  void setListenOnlyMode(std::function<void(bool)> on_complete) { _cfg.setMode(MCP2515::Mode::ListenOnly, std::move(on_complete)); }
  void setConfigMode    (std::function<void(bool)> on_complete) { _cfg.setMode(MCP2515::Mode::Config, std::move(on_complete)); }

  void enableFilter(MCP2515::RxB const rxb, uint32_t const mask, uint32_t const * filter, size_t const filter_size, MCP2515::SpiCompletionCallback on_complete);

  bool transmit(uint32_t const id, uint8_t const * data, uint8_t const len, MCP2515::SpiCompletionCallback on_complete);

  void onExternalEventHandler(MCP2515::SpiCompletionCallback on_complete);


private:

  MCP2515::MCP2515_Io _io;
  MCP2515::MCP2515_Config _cfg;
  MCP2515::MCP2515_Control _ctrl;
  MicroSecondFunc _micros;
  OnReceiveBufferFullFunc _on_rx_buf_full;
  OnTransmitBufferEmptyFunc _on_tx_buf_empty;
  OnCanErrorFunc _on_error;
  OnCanWarningFunc _on_warning;

  /* Scratch state for async operations */
  uint8_t _status_result{0};
  uint8_t _error_result{0};
  uint8_t _txb_ctrl_result{0};

  /* Async receive state */
  uint32_t _rx_id{0};
  uint8_t  _rx_data[8]{};
  uint8_t  _rx_len{0};

  void transmitCANFrame        (uint32_t const id, uint8_t const * data, uint8_t const len, MCP2515::SpiCompletionCallback on_complete);
  void onReceiveBuffer_0_Full  (MCP2515::SpiCompletionCallback on_complete);
  void onReceiveBuffer_1_Full  (MCP2515::SpiCompletionCallback on_complete);
  void onTransmitBuffer_0_Empty(MCP2515::SpiCompletionCallback on_complete);
  void onTransmitBuffer_1_Empty(MCP2515::SpiCompletionCallback on_complete);
  void onTransmitBuffer_2_Empty(MCP2515::SpiCompletionCallback on_complete);
  void onReceiveBuffer_n_Full  (unsigned long const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len) const;

  void handleEventStatus(MCP2515::SpiCompletionCallback on_complete);
  void handleErrors     (MCP2515::SpiCompletionCallback on_complete);
};

#endif /* ARDUINO_MCP2515_H_ */
