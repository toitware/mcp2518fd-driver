// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import io
import spi
import system

import mcp2518fd

MOSI ::= 12
MISO ::= 14
CLOCK ::= 27
CS ::= 26
INT ::= 25

SPI-READ-COMMAND ::= 0b0011 << 12

CON-REG ::= 0x000
INT-REG ::= 0x01c
FIFO2-CON-REG ::= 0x068
FIFO2-STA-REG ::= 0x06c
FILTER-CON-REG ::= 0x1d0
FILTER-OBJECT-REG ::= 0x1f0
FILTER-MASK-REG ::= 0x1f4

MODE-NORMAL ::= 0
MODE-INTERNAL-LOOPBACK ::= 2
MODE-CONFIGURATION ::= 4

main:
  if system.architecture != system.ARCHITECTURE-ESP32: return

  bus := spi.Bus --mosi=MOSI --miso=MISO --clock=CLOCK
  device := bus.device --cs=CS --frequency=1_000_000

  try:
    test-loopback-and-close device
    test-filters device
    test-no-ack-retransmission device
    print "MCP2518FD ESP32 HARDWARE TEST PASS"
  finally:
    device.close
    bus.close

test-loopback-and-close device/spi.Device:
  print "TEST loopback, validation, RTR, snapshot, and close"
  controller := mcp2518fd.Mcp2518fd device
      --int=INT
      --internal-loopback
      --max-payload=64
      --data-bit-rate=2_000_000

  try:
    check-equals MODE-INTERNAL-LOOPBACK (mode device) "loopback mode"
    check-equals 0x03 (read-u8 device INT-REG 2) "RX/TX interrupt enables"
    check-equals 0xb8 (read-u8 device INT-REG 3) "error interrupt enables"

    task:: controller.run

    before-system-errors := controller.num-system-errors
    invalid-error := catch:
      invalid := mcp2518fd.Mcp2518fd device --int=33 --bit-rate=0
      invalid.close
    check (invalid-error != null) "invalid bit rate was accepted"
    sleep --ms=300
    check-equals
        before-system-errors
        controller.num-system-errors
        "invalid construction reset the active controller"

    send-and-check controller
        mcp2518fd.Message 0x123 #[1, 2, 3]

    payload := #[0x11, 0x22, 0x33, 0x44]
    controller.send
        mcp2518fd.Message 0x321 payload --extended
    payload[0] = 0xff
    received := with-timeout --ms=2_000: controller.receive
    check-equals 0x11 received.data[0] "send did not snapshot mutable data"

    controller.send
        mcp2518fd.Message 0x456 (ByteArray 8 --initial=0x5a) --rtr
    remote := with-timeout --ms=2_000: controller.receive
    check remote.rtr "RTR flag was not received"
    check-equals 8 remote.data.size "RTR DLC"
    remote.data.do: check-equals 0 it "RTR payload contents"

    too-large-error := catch:
      controller.send
          mcp2518fd.Message 0x555 (ByteArray 64) --fd
    check-not too-large-error "64-byte frame unexpectedly failed"
    large := with-timeout --ms=2_000: controller.receive
    check-equals 64 large.data.size "64-byte CAN FD payload"

    send-and-check controller
        mcp2518fd.Message 0x654 (ByteArray 12 --initial=0xa5) --fd --brs
  finally:
    controller.close

  check-closed-hardware device

  reopened := mcp2518fd.Mcp2518fd device --int=INT --internal-loopback
  try:
    task:: reopened.run
    send-and-check reopened
        mcp2518fd.Message 0x42 #[0xca, 0xfe]
  finally:
    reopened.close
  check-closed-hardware device

test-filters device/spi.Device:
  print "TEST filter addressing, replacement, update, and IDE matching"
  controller := mcp2518fd.Mcp2518fd device --int=INT --internal-loopback
  standard-mask ::= 0x4000_07ff

  try:
    controller.add-filter 5 standard-mask 0x123
    check-equals
        0
        ((read-u8 device FILTER-CON-REG 0) & (1 << 7))
        "default filter disabled"
    check-equals 0x81 (read-u8 device FILTER-CON-REG 5) "filter 5 control"
    check-equals
        0x123
        (read-u32 device (FILTER-OBJECT-REG + 8 * 5))
        "filter 5 object"
    check-equals
        standard-mask
        (read-u32 device (FILTER-MASK-REG + 8 * 5))
        "filter 5 mask"

    task:: controller.run
    send-and-check controller
        mcp2518fd.Message 0x123 #[0x12]
    send-and-expect-filtered controller
        mcp2518fd.Message 0x124 #[0x12]

    controller.add-filter 5 standard-mask 0x321
    send-and-expect-filtered controller
        mcp2518fd.Message 0x123 #[0x12]
    send-and-check controller
        mcp2518fd.Message 0x321 #[0x32]

    extended-id ::= 0x123
    extended-object := (encode-extended-id extended-id) | (1 << 30)
    extended-mask ::= 0x5fff_ffff
    controller.add-filter 7 extended-mask extended-object

    send-and-check controller
        mcp2518fd.Message extended-id #[0xe1] --extended
    send-and-expect-filtered controller
        mcp2518fd.Message extended-id #[0x51]
  finally:
    controller.close
  check-closed-hardware device

test-no-ack-retransmission device/spi.Device:
  print "TEST no-ACK retransmission at 200 kbit/s and abort-on-close"
  controller := mcp2518fd.Mcp2518fd device --int=INT --bit-rate=200_000

  try:
    check-equals MODE-NORMAL (mode device) "normal CAN FD mode"
    controller.send
        mcp2518fd.Message 0x7aa #[0xde, 0xad, 0xbe, 0xef]
    sleep --ms=500

    tx-control := read-u8 device FIFO2-CON-REG 1
    tx-status := read-u8 device FIFO2-STA-REG 0
    interrupt-flags := read-u16 device INT-REG
    print "No-ACK state: FIFOCON2[15:8]=0x$(tx-control.to-string --radix=16), FIFOSTA2=0x$(tx-status.to-string --radix=16), INT=0x$(interrupt-flags.to-string --radix=16)"

    if tx-control & (1 << 1) == 0:
      print "NO-ACK RETRANSMISSION SKIP: frame was acknowledged by another node"
    else:
      check-equals 0 (tx-status & 1) "pending TX FIFO should remain full"
      print "NO-ACK RETRANSMISSION PASS: TXREQ remained set"
  finally:
    controller.close

  check-closed-hardware device

check-closed-hardware device/spi.Device:
  check-equals 0 (read-u8 device INT-REG 2) "interrupt enables after close"
  check-equals 0 (read-u8 device INT-REG 3) "error enables after close"
  check-equals MODE-CONFIGURATION (mode device) "mode after close"
  check-equals 0 ((read-u8 device FIFO2-CON-REG 1) & (1 << 1)) "TXREQ after close"

send-and-check controller/mcp2518fd.Mcp2518fd expected/mcp2518fd.Message:
  controller.send expected
  actual := with-timeout --ms=2_000: controller.receive
  check-equals expected.id actual.id "received ID"
  check-equals expected.extended actual.extended "received IDE"
  check-equals expected.fd actual.fd "received FDF"
  check-equals expected.brs actual.brs "received BRS"
  check-equals expected.rtr actual.rtr "received RTR"
  check-equals expected.data actual.data "received payload"

send-and-expect-filtered
    controller/mcp2518fd.Mcp2518fd
    message/mcp2518fd.Message:
  controller.send message
  error := catch:
    with-timeout --ms=250: controller.receive
  check (error != null) "filter accepted an unexpected frame"

encode-extended-id id/int -> int:
  return (id >> 18 & 0x7ff) | ((id & 0x3_ffff) << 11)

mode device/spi.Device -> int:
  return (read-u8 device CON-REG 2) >> 5

read-u8 device/spi.Device register/int offset/int -> int:
  buffer := ByteArray 3
  io.BIG-ENDIAN.put-uint16 buffer 0 (register + offset) | SPI-READ-COMMAND
  device.transfer buffer --read --to=3
  return buffer[2]

read-u16 device/spi.Device register/int -> int:
  buffer := ByteArray 4
  io.BIG-ENDIAN.put-uint16 buffer 0 register | SPI-READ-COMMAND
  device.transfer buffer --read --to=4
  return io.LITTLE-ENDIAN.uint16 buffer 2

read-u32 device/spi.Device register/int -> int:
  buffer := ByteArray 6
  io.BIG-ENDIAN.put-uint16 buffer 0 register | SPI-READ-COMMAND
  device.transfer buffer --read --to=6
  return io.LITTLE-ENDIAN.uint32 buffer 2

check condition/bool message/string:
  if not condition: throw "HARDWARE_TEST_FAILED: $message"

check-not condition message/string:
  check (not condition) message

check-equals expected actual message/string:
  if expected != actual:
    throw "HARDWARE_TEST_FAILED: $message: expected=$expected, actual=$actual"
