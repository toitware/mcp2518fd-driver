// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import spi
import system

import mcp2518fd

MOSI ::= 12
MISO ::= 14
CLOCK ::= 27
CS ::= 26
INT ::= 25

main:
  if system.architecture != system.ARCHITECTURE-ESP32: return

  bus := spi.Bus --mosi=MOSI --miso=MISO --clock=CLOCK

  try:
    [
      [1_000_000, 0],
      [5_000_000, 0],
      [10_000_000, 0],
      [1_000_000, 3],
      [5_000_000, 3],
      [10_000_000, 3],
    ].do: |configuration/List|
      test-configuration bus configuration[0] configuration[1]
  finally:
    bus.close

  print "MCP2518FD SPI MATRIX TEST PASS"

test-configuration bus/spi.Bus frequency/int mode/int:
  print "TEST SPI frequency=$frequency mode=$mode"
  device := bus.device --cs=CS --frequency=frequency --mode=mode
  controller := mcp2518fd.Mcp2518fd device
      --int=INT
      --internal-loopback
      --max-payload=64
      --data-bit-rate=2_000_000

  try:
    task:: controller.run
    send-and-check controller
        mcp2518fd.Message 0x123 #[0xde, 0xad] --extended
    send-and-check controller
        mcp2518fd.Message 0x456 (ByteArray 64 --initial=0xa5) --fd --brs
  finally:
    try:
      controller.close
    finally:
      device.close

send-and-check controller/mcp2518fd.Mcp2518fd expected/mcp2518fd.Message:
  controller.send expected
  actual := with-timeout --ms=2_000: controller.receive
  if actual.id != expected.id: throw "ID_MISMATCH"
  if actual.extended != expected.extended: throw "IDE_MISMATCH"
  if actual.fd != expected.fd: throw "FDF_MISMATCH"
  if actual.brs != expected.brs: throw "BRS_MISMATCH"
  if actual.data != expected.data: throw "DATA_MISMATCH"
