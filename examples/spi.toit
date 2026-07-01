// Copyright (C) 2021 Toitware ApS. All rights reserved.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import binary
import spi

import mcp2518fd

MOSI := 12
MISO := 13
CLOCK := 14
CS := 15

INT := 5

main:
  bus := spi.Bus --mosi=MOSI --miso=MISO --clock=CLOCK

  device := bus.device --cs=CS --frequency=20_000_000

  driver := mcp2518fd.Driver device
  driver.configure

  task::
    driver.run INT

  while true:
    msg := driver.receive
    print "received: $msg.id$msg.data"
