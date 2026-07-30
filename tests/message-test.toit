// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import expect show *
import mcp2518fd

main:
  test-frame-properties
  test-identifiers
  test-payload-sizes
  test-frame-combinations

test-frame-properties:
  message := mcp2518fd.Message 0x123 #[1, 2, 3]
      --extended
      --fd
      --brs
  expect-equals 0x123 message.id
  expect-equals #[1, 2, 3] message.data
  expect message.extended
  expect message.fd
  expect message.brs
  expect-not message.rtr

test-identifiers:
  expect-no-throw (: mcp2518fd.Message 0x7ff #[])
  expect-throw
      "INVALID_ARGUMENT: CAN identifier is out of range"
      (: mcp2518fd.Message 0x800 #[])

  expect-no-throw (: mcp2518fd.Message 0x123 #[] --extended)
  expect-no-throw (: mcp2518fd.Message 0x1fff_ffff #[] --extended)
  expect-throw
      "INVALID_ARGUMENT: CAN identifier is out of range"
      (: mcp2518fd.Message 0x2000_0000 #[] --extended)
  expect-throw
      "INVALID_ARGUMENT: CAN identifier is out of range"
      (: mcp2518fd.Message -1 #[])

test-payload-sizes:
  9.repeat: |size|
    expect-no-throw (: mcp2518fd.Message 0x123 (ByteArray size))
  expect-throw
      "INVALID_ARGUMENT: Classic CAN payload exceeds 8 bytes"
      (: mcp2518fd.Message 0x123 (ByteArray 9))

  [0, 1, 8, 12, 16, 20, 24, 32, 48, 64].do: |size|
    expect-no-throw (: mcp2518fd.Message 0x123 (ByteArray size) --fd)
  [9, 10, 11, 13, 63, 65].do: |size|
    expect-throw
        "INVALID_ARGUMENT: unsupported CAN FD payload size"
        (: mcp2518fd.Message 0x123 (ByteArray size) --fd)

test-frame-combinations:
  expect-no-throw (: mcp2518fd.Message 0x123 (ByteArray 8) --rtr)
  expect-throw
      "INVALID_ARGUMENT: bit-rate switching requires a CAN FD frame"
      (: mcp2518fd.Message 0x123 #[] --brs)
  expect-throw
      "INVALID_ARGUMENT: remote frames are not supported by CAN FD"
      (: mcp2518fd.Message 0x123 #[] --fd --rtr)
