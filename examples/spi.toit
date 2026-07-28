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

  device := bus.device --cs=CS --frequency=1_000_000

  controller := mcp2518fd.Mcp2518fd device --int=INT
  controller.configure

  task::
    controller.run

  while true:
    msg := controller.receive
    print "received: $msg.id$msg.data"
