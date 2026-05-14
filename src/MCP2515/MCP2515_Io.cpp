/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2515_Io.h"

#include <assert.h>
#include <cstring>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2515
{

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static Instruction const TABLE_LOAD_TX_BUFFER[] =
{
  Instruction::LOAD_TX0,
  Instruction::LOAD_TX1,
  Instruction::LOAD_TX2
};

static Instruction const TABLE_REQUEST_TO_SEND[] =
{
  Instruction::RTS_TX0,
  Instruction::RTS_TX1,
  Instruction::RTS_TX2
};

static Instruction const TABLE_READ_RX_BUFFER[] =
{
  Instruction::READ_RX0,
  Instruction::READ_RX1
};

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

MCP2515_Io::MCP2515_Io(SpiSelectFunc select, SpiDeselectFunc deselect, SpiAsyncTransferFunc async_transfer, MicroSecondFunc micros)
: _select{select}
, _deselect{deselect}
, _async_transfer{async_transfer}
, _micros{micros}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

void MCP2515_Io::reset(SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::RESET);

  _select();
  _async_transfer(_tx_buf, _rx_buf, 1, [this, on_complete = std::move(on_complete)]() {
    _deselect();

    /* Delay 10 ms via busy wait after reset */
    auto const start_time = _micros();
    while ((_micros() - start_time) < (10*1000UL))
    {
      asm volatile("nop");
    }

    if (on_complete) on_complete();
  });
}

void MCP2515_Io::status(uint8_t * result, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::READ_STATUS);
  _tx_buf[1] = 0;

  _select();
  _async_transfer(_tx_buf, _rx_buf, 2, [this, result, on_complete = std::move(on_complete)]() {
    _deselect();
    *result = _rx_buf[1];
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::readRegister(Register const reg, uint8_t * result, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::READ);
  _tx_buf[1] = static_cast<uint8_t>(reg);
  _tx_buf[2] = 0;

  _select();
  _async_transfer(_tx_buf, _rx_buf, 3, [this, result, on_complete = std::move(on_complete)]() {
    _deselect();
    *result = _rx_buf[2];
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::writeRegister(Register const reg, uint8_t const data, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::WRITE);
  _tx_buf[1] = static_cast<uint8_t>(reg);
  _tx_buf[2] = data;

  _select();
  _async_transfer(_tx_buf, _rx_buf, 3, [this, on_complete = std::move(on_complete)]() {
    _deselect();
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::writeRegister(Register const reg, uint8_t const * data, size_t const num_bytes, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::WRITE);
  _tx_buf[1] = static_cast<uint8_t>(reg);
  assert(num_bytes <= MAX_BUF_SIZE - 2);
  memcpy(&_tx_buf[2], data, num_bytes);

  _select();
  _async_transfer(_tx_buf, _rx_buf, 2 + num_bytes, [this, on_complete = std::move(on_complete)]() {
    _deselect();
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::modifyRegister(Register const reg, uint8_t const mask, uint8_t const data, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(Instruction::BITMOD);
  _tx_buf[1] = static_cast<uint8_t>(reg);
  _tx_buf[2] = mask;
  _tx_buf[3] = data;

  _select();
  _async_transfer(_tx_buf, _rx_buf, 4, [this, on_complete = std::move(on_complete)]() {
    _deselect();
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::setBit(Register const reg, uint8_t const bit_pos, SpiCompletionCallback on_complete)
{
  assert(bit_pos < 8);
  uint8_t const bit_mask = (1<<bit_pos);
  modifyRegister(reg, bit_mask, bit_mask, std::move(on_complete));
}

void MCP2515_Io::clrBit(Register const reg, uint8_t const bit_pos, SpiCompletionCallback on_complete)
{
  assert(bit_pos < 8);
  uint8_t const bit_mask = (1<<bit_pos);
  modifyRegister(reg, bit_mask, 0, std::move(on_complete));
}

void MCP2515_Io::loadTxBuffer(TxB const txb, uint8_t const * tx_buf_data, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(TABLE_LOAD_TX_BUFFER[static_cast<uint8_t>(txb)]);
  memcpy(&_tx_buf[1], tx_buf_data, TX_BUF_SIZE);

  _select();
  _async_transfer(_tx_buf, _rx_buf, 1 + TX_BUF_SIZE, [this, on_complete = std::move(on_complete)]() {
    _deselect();
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::requestTx(TxB const txb, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(TABLE_REQUEST_TO_SEND[static_cast<uint8_t>(txb)]);

  _select();
  _async_transfer(_tx_buf, _rx_buf, 1, [this, on_complete = std::move(on_complete)]() {
    _deselect();
    if (on_complete) on_complete();
  });
}

void MCP2515_Io::readRxBuffer(RxB const rxb, uint8_t * rx_buf_data, SpiCompletionCallback on_complete)
{
  _tx_buf[0] = static_cast<uint8_t>(TABLE_READ_RX_BUFFER[static_cast<uint8_t>(rxb)]);
  memset(&_tx_buf[1], 0, RX_BUF_SIZE);

  _select();
  _async_transfer(_tx_buf, _rx_buf, 1 + RX_BUF_SIZE, [this, rx_buf_data, on_complete = std::move(on_complete)]() {
    _deselect();
    memcpy(rx_buf_data, &_rx_buf[1], RX_BUF_SIZE);
    if (on_complete) on_complete();
  });
}

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2515 */
