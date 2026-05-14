/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

#ifndef MCP2515_MCP2515_IO_H_
#define MCP2515_MCP2515_IO_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>

#undef max
#undef min
#include <functional>

#include <rrl_spi_types/rrl_spi_types.hpp>

#include "MCP2515_Const.h"
#include "MCP2515_Types.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2515
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

typedef std::function<void()>                 SpiSelectFunc;
typedef std::function<void()>                 SpiDeselectFunc;

using SpiAsyncTransferFunc = RRL::Platform::SPI::AsyncTransferFunc;
using SpiCompletionCallback = RRL::Platform::SPI::CompletionCallback;

enum class TxB : uint8_t
{
  TxB0 = 0,
  TxB1 = 1,
  TxB2 = 2
};

enum class RxB : uint8_t
{
  RxB0 = 0,
  RxB1 = 1
};

union RxTxBuffer
{
  struct
  {
    uint8_t sidh;
    uint8_t sidl;
    uint8_t eid8;
    uint8_t eid0;
    uint8_t dlc;
    uint8_t data[8];
  } reg;
  uint8_t buf[5+8];
};

union RxFilterId
{
  struct
  {
    uint8_t sidh;
    uint8_t sidl;
    uint8_t eid8;
    uint8_t eid0;
  } reg;
  uint8_t buf[4];
};

typedef RxFilterId RxFilterMask;

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class MCP2515_Io
{

public:

  MCP2515_Io(SpiSelectFunc select, SpiDeselectFunc deselect, SpiAsyncTransferFunc async_transfer, MicroSecondFunc micros);


  static uint8_t constexpr TX_BUF_SIZE = 5 + 8;
  static uint8_t constexpr RX_BUF_SIZE = TX_BUF_SIZE;
  static uint8_t constexpr MAX_BUF_SIZE = 1 + TX_BUF_SIZE; /* instruction + payload */


  void    reset       (SpiCompletionCallback on_complete);
  void    status      (uint8_t * result, SpiCompletionCallback on_complete);
  void    readRegister  (Register const reg, uint8_t * result, SpiCompletionCallback on_complete);
  void    writeRegister (Register const reg, uint8_t const data, SpiCompletionCallback on_complete);
  void    writeRegister (Register const reg, uint8_t const * data, size_t const num_bytes, SpiCompletionCallback on_complete);
  void    modifyRegister(Register const reg, uint8_t const mask, uint8_t const data, SpiCompletionCallback on_complete);
  void    setBit        (Register const reg, uint8_t const bit_pos, SpiCompletionCallback on_complete);
  void    clrBit        (Register const reg, uint8_t const bit_pos, SpiCompletionCallback on_complete);
  void    loadTxBuffer  (TxB const txb, uint8_t const * tx_buf_data, SpiCompletionCallback on_complete);
  void    requestTx     (TxB const txb, SpiCompletionCallback on_complete);
  void    readRxBuffer  (RxB const rxb, uint8_t * rx_buf_data, SpiCompletionCallback on_complete);


private:

  SpiSelectFunc _select;
  SpiDeselectFunc _deselect;
  SpiAsyncTransferFunc _async_transfer;
  MicroSecondFunc _micros;

  /* Scratch buffers — only one SPI operation active at a time per bus */
  uint8_t _tx_buf[MAX_BUF_SIZE];
  uint8_t _rx_buf[MAX_BUF_SIZE];
};

static_assert(sizeof(RxTxBuffer) == MCP2515_Io::TX_BUF_SIZE, "Union RxTxBuffer exceeds expected size of MCP2515_Io::TX/RX_BUF_SIZE bytes");

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2515 */

#endif /* MCP2515_MCP2515_IO_H_ */
