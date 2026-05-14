/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

#ifndef MCP2515_MCP2515_CONTROL_H_
#define MCP2515_MCP2515_CONTROL_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2515_Io.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2515
{

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

class MCP2515_Control
{

public:

  MCP2515_Control(MCP2515_Io & io);


  void transmit(TxB const txb, uint32_t const   id, uint8_t const * data, uint8_t const   len, SpiCompletionCallback on_complete);
  void receive (RxB const rxb, uint32_t       & id, uint8_t       * data, uint8_t       & len, SpiCompletionCallback on_complete);

  void error(uint8_t * result, SpiCompletionCallback on_complete);

  inline void    reset       (SpiCompletionCallback on_complete)                        { _io.reset(std::move(on_complete)); }
  inline void    status      (uint8_t * result, SpiCompletionCallback on_complete)      { _io.status(result, std::move(on_complete)); }
  inline void    clearIntFlag(CANINTF const int_flag, SpiCompletionCallback on_complete) { _io.clrBit(Register::CANINTF, bp(int_flag), std::move(on_complete)); }
  inline void    clearErrFlag(EFLG const err_flag, SpiCompletionCallback on_complete)    { _io.clrBit(Register::EFLG, bp(err_flag), std::move(on_complete)); }

private:

  MCP2515_Io & _io;

  /* Scratch state for async receive — stores readRxBuffer result */
  RxTxBuffer _rx_buffer;
  uint8_t _ctrl_reg_result{0};
};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2515 */

#endif /* MCP2515_MCP2515_CONTROL_H_ */
