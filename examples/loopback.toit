// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import spi

import mcp2518fd

MOSI ::= 12
MISO ::= 14
CLOCK ::= 27
CS ::= 26
INT ::= 25

main args:
  frequency := args.is-empty ? 1_000_000 : int.parse args[0]
  mode := args.size < 2 ? 0 : int.parse args[1]
  print "Testing MCP2518FD internal loopback at $frequency Hz in SPI mode $mode"

  bus := spi.Bus --mosi=MOSI --miso=MISO --clock=CLOCK
  device := bus.device --cs=CS --frequency=frequency --mode=mode
  controller := mcp2518fd.Mcp2518fd device --int=INT

  try:
    controller.configure --internal-loopback

    task:: controller.run

    messages := [
      mcp2518fd.Message 0x123 #[],
      mcp2518fd.Message 0x456 #[0x5a],
      mcp2518fd.Message 0x7ff #[0, 1, 2, 3, 4, 5, 6, 7],
      mcp2518fd.Message 0x1a_bc_de #[0xde, 0xad, 0xbe, 0xef],
    ]

    messages.do: |sent|
      controller.send sent
      received := with-timeout --ms=2_000: controller.receive
      check-message sent received
      print "Received id=0x$(received.id.to-string --radix=16) data=$(received.data)"

    print "MCP2518FD LOOPBACK PASS"
  finally:
    try:
      controller.close
    finally:
      device.close
      bus.close

check-message expected/mcp2518fd.Message actual/mcp2518fd.Message:
  if actual.id != expected.id:
    throw "ID_MISMATCH: expected=$(expected.id), actual=$(actual.id)"
  if actual.data.size != expected.data.size:
    throw "LENGTH_MISMATCH: expected=$(expected.data.size), actual=$(actual.data.size)"
  actual.data.size.repeat:
    if actual.data[it] != expected.data[it]:
      throw "DATA_MISMATCH: index=$it, expected=$(expected.data[it]), actual=$(actual.data[it])"
