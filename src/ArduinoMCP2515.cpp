/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2020 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2515/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <107-Arduino-MCP2515.h>

#include <algorithm>
#include <cstring>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

using namespace MCP2515;

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static CanBitRateConfig const BIT_RATE_CONFIG_ARRAY[] =
{
  BitRate_10kBPS_16MHz,
  BitRate_20kBPS_16MHz,
  BitRate_50kBPS_16MHz,
  BitRate_100kBPS_16MHz,
  BitRate_125kBPS_16MHz,
  BitRate_250kBPS_16MHz,
  BitRate_500kBPS_16MHz,
  BitRate_800kBPS_16MHz,
  BitRate_1000kBPS_16MHz,

  BitRate_10kBPS_8MHz,
  BitRate_20kBPS_8MHz,
  BitRate_50kBPS_8MHz,
  BitRate_100kBPS_8MHz,
  BitRate_125kBPS_8MHz,
  BitRate_250kBPS_8MHz,
  BitRate_500kBPS_8MHz,
  BitRate_800kBPS_8MHz,
  BitRate_1000kBPS_8MHz,

  BitRate_10kBPS_10MHz,
  BitRate_20kBPS_10MHz,
  BitRate_50kBPS_10MHz,
  BitRate_1000kBPS_10MHz,
  BitRate_125kBPS_10MHz,
  BitRate_250kBPS_10MHz,
  BitRate_500kBPS_10MHz,
  BitRate_1000kBPS_10MHz,

  BitRate_10kBPS_12MHz,
  BitRate_20kBPS_12MHz,
  BitRate_50kBPS_12MHz,
  BitRate_100kBPS_12MHz,
  BitRate_125kBPS_12MHz,
  BitRate_250kBPS_12MHz,
  BitRate_500kBPS_12MHz,
  BitRate_1000kBPS_12MHz
};

/**************************************************************************************
 * INLINE FUNCTIONS
 **************************************************************************************/

inline bool isBitSet(uint8_t const reg_val, uint8_t const bit_pos)
{
  return ((reg_val & (1<<bit_pos)) == (1<<bit_pos));
}

inline bool isBitClr(uint8_t const reg_val, uint8_t const bit_pos)
{
  return !isBitSet(reg_val, bit_pos);
}

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

ArduinoMCP2515::ArduinoMCP2515(SpiSelectFunc select,
                               SpiDeselectFunc deselect,
                               SpiAsyncTransferFunc async_transfer,
                               MicroSecondFunc micros,
                               MilliSecondFunc millis,
                               OnReceiveBufferFullFunc on_rx_buf_full,
                               OnTransmitBufferEmptyFunc on_tx_buf_empty,
                               OnCanErrorFunc on_error,
                               OnCanWarningFunc on_warning)
: _io{select, deselect, async_transfer, micros}
, _cfg{_io, millis}
, _ctrl{_io}
, _micros{micros}
, _on_rx_buf_full{on_rx_buf_full}
, _on_tx_buf_empty{on_tx_buf_empty}
, _on_error{on_error}
, _on_warning{on_warning}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

void ArduinoMCP2515::begin(SpiCompletionCallback on_complete)
{
  _ctrl.reset(
    [this, on_complete = std::move(on_complete)]() {
      _cfg.disableFilter_RxB0(
        [this, on_complete = std::move(on_complete)]() {
          _cfg.disableFilter_RxB1(
            [this, on_complete = std::move(on_complete)]() {
              _cfg.enableRollover_RxB0(
                [this, on_complete = std::move(on_complete)]() {
                  /* Enable TX interrupt flags if callback registered */
                  auto enable_tx = [this, on_complete = std::move(on_complete)]() {
                    auto enable_rx = [this, on_complete = std::move(on_complete)]() {
                      /* Enable RX interrupt flags if callback registered */
                      auto enable_err = [this, on_complete = std::move(on_complete)]() {
                        /* Enable error interrupt if callbacks registered */
                        if (_on_error || _on_warning) {
                          _cfg.enableIntFlag(CANINTE::ERRIE, std::move(on_complete));
                        } else {
                          if (on_complete) on_complete();
                        }
                      };
                      if (_on_rx_buf_full) {
                        _cfg.enableIntFlag(CANINTE::RX0IE,
                          [this, enable_err = std::move(enable_err)]() {
                            _cfg.enableIntFlag(CANINTE::RX1IE, std::move(enable_err));
                          });
                      } else {
                        enable_err();
                      }
                    };
                    if (_on_tx_buf_empty) {
                      _cfg.enableIntFlag(CANINTE::TX0IE,
                        [this, enable_rx = std::move(enable_rx)]() {
                          _cfg.enableIntFlag(CANINTE::TX1IE,
                            [this, enable_rx = std::move(enable_rx)]() {
                              _cfg.enableIntFlag(CANINTE::TX2IE, std::move(enable_rx));
                            });
                        });
                    } else {
                      enable_rx();
                    }
                  };
                  enable_tx();
                });
            });
        });
    });
}

void ArduinoMCP2515::setBitRate(CanBitRate const bit_rate, SpiCompletionCallback on_complete)
{
  _cfg.setBitRateConfig(BIT_RATE_CONFIG_ARRAY[static_cast<size_t>(bit_rate)], std::move(on_complete));
}

void ArduinoMCP2515::enableFilter(RxB const rxb, uint32_t const mask, uint32_t const * filter, size_t const filter_size, SpiCompletionCallback on_complete)
{
  /* Build a chain of async filter-set calls using a recursive lambda approach.
   * For simplicity, we'll chain them sequentially.
   */
  if (rxb == RxB::RxB0)
  {
    auto set_mask_and_enable = [this, mask, on_complete = std::move(on_complete)]() {
      _cfg.setFilterMask_RxB0(mask,
        [this, on_complete = std::move(on_complete)]() {
          _cfg.enableFilter_RxB0(std::move(on_complete));
        });
    };

    auto set_f1 = [this, filter, filter_size, set_mask_and_enable = std::move(set_mask_and_enable)]() {
      if (filter_size >= 2) {
        _cfg.setFilterId_RxF1(filter[1], std::move(set_mask_and_enable));
      } else {
        set_mask_and_enable();
      }
    };

    if (filter_size >= 1) {
      _cfg.setFilterId_RxF0(filter[0], std::move(set_f1));
    } else {
      set_f1();
    }
  }
  else
  {
    auto set_mask_and_enable = [this, mask, on_complete = std::move(on_complete)]() {
      _cfg.setFilterMask_RxB1(mask,
        [this, on_complete = std::move(on_complete)]() {
          _cfg.enableFilter_RxB1(std::move(on_complete));
        });
    };

    auto set_f3_2 = [this, filter, filter_size, set_mask_and_enable = std::move(set_mask_and_enable)]() {
      if (filter_size >= 4) {
        _cfg.setFilterId_RxF3(filter[3], std::move(set_mask_and_enable));
      } else {
        set_mask_and_enable();
      }
    };

    auto set_f5 = [this, filter, filter_size, set_f3_2 = std::move(set_f3_2)]() {
      if (filter_size >= 3) {
        _cfg.setFilterId_RxF5(filter[2], std::move(set_f3_2));
      } else {
        set_f3_2();
      }
    };

    auto set_f3 = [this, filter, filter_size, set_f5 = std::move(set_f5)]() {
      if (filter_size >= 2) {
        _cfg.setFilterId_RxF3(filter[1], std::move(set_f5));
      } else {
        set_f5();
      }
    };

    if (filter_size >= 1) {
      _cfg.setFilterId_RxF2(filter[0], std::move(set_f3));
    } else {
      set_f3();
    }
  }
}

bool ArduinoMCP2515::transmit(uint32_t const id, uint8_t const * data, uint8_t const len, SpiCompletionCallback on_complete)
{
  transmitCANFrame(id, data, len, std::move(on_complete));
  return true;
}

void ArduinoMCP2515::onExternalEventHandler(SpiCompletionCallback on_complete)
{
  /* Read status register, then dispatch to handlers */
  _ctrl.status(&_status_result,
    [this, on_complete = std::move(on_complete)]() {
      handleEventStatus(std::move(on_complete));
    });
}

/**************************************************************************************
 * PRIVATE MEMBER FUNCTIONS
 **************************************************************************************/

void ArduinoMCP2515::handleEventStatus(SpiCompletionCallback on_complete)
{
  /* Chain: RX0 → RX1 → TX0 → TX1 → TX2 → errors → done */

  auto after_tx2 = [this, on_complete = std::move(on_complete)]() {
    handleErrors(std::move(on_complete));
  };

  auto do_tx2 = [this, after_tx2 = std::move(after_tx2)]() {
    if (isBitSet(_status_result, bp(STATUS::TX2IF))) {
      onTransmitBuffer_2_Empty(std::move(after_tx2));
    } else {
      after_tx2();
    }
  };

  auto do_tx1 = [this, do_tx2 = std::move(do_tx2)]() {
    if (isBitSet(_status_result, bp(STATUS::TX1IF))) {
      onTransmitBuffer_1_Empty(std::move(do_tx2));
    } else {
      do_tx2();
    }
  };

  auto do_tx0 = [this, do_tx1 = std::move(do_tx1)]() {
    if (isBitSet(_status_result, bp(STATUS::TX0IF))) {
      onTransmitBuffer_0_Empty(std::move(do_tx1));
    } else {
      do_tx1();
    }
  };

  auto do_rx1 = [this, do_tx0 = std::move(do_tx0)]() {
    if (isBitSet(_status_result, bp(STATUS::RX1IF))) {
      onReceiveBuffer_1_Full(std::move(do_tx0));
    } else {
      do_tx0();
    }
  };

  if (isBitSet(_status_result, bp(STATUS::RX0IF))) {
    onReceiveBuffer_0_Full(std::move(do_rx1));
  } else {
    do_rx1();
  }
}

void ArduinoMCP2515::handleErrors(SpiCompletionCallback on_complete)
{
  if (!_on_error && !_on_warning) {
    if (on_complete) on_complete();
    return;
  }

  _ctrl.error(&_error_result,
    [this, on_complete = std::move(on_complete)]() {
      bool const is_error = (_error_result > EFLG_ERR_MASK) > 0;

      auto clear_err_int = [this, on_complete = std::move(on_complete)]() {
        bool const is_warning = (_error_result > EFLG_WAR_MASK) > 0;
        if (is_warning && _on_warning)
          _on_warning(static_cast<EFLG>(_error_result & EFLG_WAR_MASK));

        _ctrl.clearIntFlag(CANINTF::ERRIF, std::move(on_complete));
      };

      if (is_error && _on_error) {
        _on_error(static_cast<EFLG>(_error_result & EFLG_ERR_MASK));

        /* Clear overflow flags */
        auto clear_ovr1 = [this, clear_err_int = std::move(clear_err_int)]() {
          if (isBitSet(_error_result, bp(EFLG::RX1OVR))) {
            _ctrl.clearErrFlag(EFLG::RX1OVR, std::move(clear_err_int));
          } else {
            clear_err_int();
          }
        };

        if (isBitSet(_error_result, bp(EFLG::RX0OVR))) {
          _ctrl.clearErrFlag(EFLG::RX0OVR, std::move(clear_ovr1));
        } else {
          clear_ovr1();
        }
      } else {
        clear_err_int();
      }
    });
}

void ArduinoMCP2515::transmitCANFrame(uint32_t const id, uint8_t const * data, uint8_t const len, SpiCompletionCallback on_complete)
{
  /* Read TXB0CTRL to check if buffer is free */
  _io.readRegister(Register::TXB0CTRL, &_txb_ctrl_result,
    [this, id, data, len, on_complete = std::move(on_complete)]() {
      if (isBitClr(_txb_ctrl_result, bp(TXBnCTRL::TXREQ))) {
        _ctrl.transmit(TxB::TxB0, id, data, len, std::move(on_complete));
      } else {
        /* Buffer busy — drop frame (single buffer used for Cyphal priority) */
        if (on_complete) on_complete();
      }
    });
}

void ArduinoMCP2515::onReceiveBuffer_0_Full(SpiCompletionCallback on_complete)
{
  unsigned long const rx_timestamp_us = _micros();

  _rx_id = 0;
  _rx_len = 0;
  memset(_rx_data, 0, sizeof(_rx_data));

  _ctrl.receive(RxB::RxB0, _rx_id, _rx_data, _rx_len,
    [this, rx_timestamp_us, on_complete = std::move(on_complete)]() {
      onReceiveBuffer_n_Full(rx_timestamp_us, _rx_id, _rx_data, _rx_len);
      _ctrl.clearIntFlag(CANINTF::RX0IF, std::move(on_complete));
    });
}

void ArduinoMCP2515::onReceiveBuffer_1_Full(SpiCompletionCallback on_complete)
{
  unsigned long const rx_timestamp_us = _micros();

  _rx_id = 0;
  _rx_len = 0;
  memset(_rx_data, 0, sizeof(_rx_data));

  _ctrl.receive(RxB::RxB1, _rx_id, _rx_data, _rx_len,
    [this, rx_timestamp_us, on_complete = std::move(on_complete)]() {
      onReceiveBuffer_n_Full(rx_timestamp_us, _rx_id, _rx_data, _rx_len);
      _ctrl.clearIntFlag(CANINTF::RX1IF, std::move(on_complete));
    });
}

void ArduinoMCP2515::onTransmitBuffer_0_Empty(SpiCompletionCallback on_complete)
{
  if (_on_tx_buf_empty)
    _on_tx_buf_empty(this);
  _ctrl.clearIntFlag(CANINTF::TX0IF, std::move(on_complete));
}

void ArduinoMCP2515::onTransmitBuffer_1_Empty(SpiCompletionCallback on_complete)
{
  if (_on_tx_buf_empty)
    _on_tx_buf_empty(this);
  _ctrl.clearIntFlag(CANINTF::TX1IF, std::move(on_complete));
}

void ArduinoMCP2515::onTransmitBuffer_2_Empty(SpiCompletionCallback on_complete)
{
  if (_on_tx_buf_empty)
    _on_tx_buf_empty(this);
  _ctrl.clearIntFlag(CANINTF::TX2IF, std::move(on_complete));
}

void ArduinoMCP2515::onReceiveBuffer_n_Full(unsigned long const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len) const
{
  if (_on_rx_buf_full)
  {
#if LIBCANARD
    CanardFrame const frame
    {
#if (CANARD_VERSION_MAJOR == 1)
      timestamp_us,                        /* timestamp_usec  */
#endif
      id & CAN_ADR_BITMASK,                /* extended_can_id limited to 29 bit */
      len,                                 /* payload_size    */
      reinterpret_cast<const void *>(data) /* payload         */
    };
    _on_rx_buf_full(frame);
#else
    _on_rx_buf_full(timestamp_us, id, data, len);
#endif
  }
}
