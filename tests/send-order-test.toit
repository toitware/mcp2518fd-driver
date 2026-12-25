// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import expect show *
import gpio
import io
import mcp2518fd
import mcp2518fd.mcp2518fd show Mcp2518fdState_ create-configuration_
import spi

/**
Checks that messages are sent in the right order, when the controller receives
  so many messages that the driver is always busy with interrupts.
*/

NUM-MESSAGES ::= 200

main:
  chip := SimulatedChip
  configuration := create-configuration_
      --bit-rate=500_000
      --data-bit-rate=null
      --oscillator=40_000_000
      --max-payload=8
      --clko=null
      --internal-loopback=false
  driver := Mcp2518fdState_ chip (InterruptPin chip) configuration
  driver.initialize_

  task::
    catch --unwind=(: not driver.closed_): driver.run
  task::
    catch --unwind=(: not driver.closed_): while true: driver.receive

  chip.is-receiving = true
  NUM-MESSAGES.repeat:
    driver.send (mcp2518fd.Message it #[])
    // Give the driver the chance to work.
    (it % 7).repeat: yield
  with-timeout --ms=10_000:
    while chip.sent.size < NUM-MESSAGES: sleep --ms=1
  expect-list-equals (List NUM-MESSAGES: it) chip.sent
  driver.close

/**
A minimal simulation of the controller.

Supports the FIFO 1 (receive) and 2 (transmit). Each transfer advances the time.
*/
class SimulatedChip implements spi.Device:
  static INT ::= 0x1c
  static RX-CON ::= 0x5c
  static RX-STA ::= 0x60
  static TX-CON ::= 0x68
  static TX-STA ::= 0x6c

  memory/ByteArray := ByteArray 0x1000
  sent/List ::= []
  /** Whether other nodes on the bus send messages all the time. */
  is-receiving/bool := false

  received_/int := 0
  is-sending_/bool := false
  transfers_/int := 0

  constructor:
    memory[0xe01] = 0b101  // The oscillator is ready.

  update_ -> none:
    transfers_++
    // The bus alternates between messages of others and our own.
    if transfers_ % 8 == 0 and is-receiving: received_ = min 27 (received_ + 1)
    if transfers_ % 8 == 4 and is-sending_:
      sent.add (io.LITTLE-ENDIAN.uint32 memory 0x800)
      is-sending_ = false
    memory[RX-STA] = received_ > 0 ? 1 : 0
    memory[TX-STA] = is-sending_ ? 0 : 1
    io.LITTLE-ENDIAN.put-uint32 memory 0x70 0x400  // The transmit buffer is at 0x800.
    flags := 0
    if received_ > 0: flags |= 0b10
    if not is-sending_ and memory[TX-CON] & 1 != 0: flags |= 0b01
    memory[INT] = flags
    memory[INT + 1] = 0

  has-interrupt -> bool:
    update_
    return memory[INT] != 0

  transfer data/ByteArray
      --from/int=0
      --to/int=data.size
      --read/bool=false
      --dc/int=0
      --command/int=0
      --address/int=0
      --keep-cs-active/bool=false
      -> none:
    // Transfers on a real bus let other tasks run.
    yield
    update_
    command-and-address := io.BIG-ENDIAN.uint16 data from
    register := command-and-address & 0xfff
    if command-and-address >> 12 == 0b0011:
      data.replace (from + 2) memory register (register + to - from - 2)
      return
    if command-and-address >> 12 != 0b0010: return
    memory.replace register data (from + 2) to
    if register == 0x03:  // Mode request.
      memory[0x02] = (memory[0x03] & 7) << 5
      memory[0x03] &= 7  // All transmissions are aborted.
    if register == 0xe00: memory[0xe01] = 0b100 | (memory[0xe00] & 0x10)
    if register == RX-CON + 1 and received_ > 0: received_--
    if register == TX-CON + 1 and memory[register] & 0b11 == 0b11:
      expect-not is-sending_
      is-sending_ = true
      memory[TX-STA] = 0

  registers --byte-size/int=1 --byte-order/io.ByteOrder=io.BIG-ENDIAN -> spi.Registers: unreachable
  read size/int -> ByteArray: unreachable
  write bytes/ByteArray --keep-cs-active/bool=false -> none: unreachable
  with-reserved-bus [block]: block.call
  close: null

class InterruptPin extends gpio.VirtualPin:
  chip_/SimulatedChip

  constructor .chip_:
    super:: unreachable

  get -> int: return chip_.has-interrupt ? 0 : 1

  wait-for value -> none:
    while get != value: sleep --ms=1
