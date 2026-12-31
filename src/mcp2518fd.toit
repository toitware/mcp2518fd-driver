// Copyright (C) 2021 Toitware ApS. All rights reserved.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import gpio
import io
import monitor
import spi

import .channel

/**
CAN-bus message.

For a remote frame, the size of $data is the requested payload length and its
  contents are ignored. CAN FD payload sizes must be one of 0 through 8, 12,
  16, 20, 24, 32, 48, or 64 bytes.
*/
class Message:
  id/int
  data/ByteArray
  extended/bool
  fd/bool
  brs/bool
  rtr/bool

  /**
  Constructs a CAN-bus message.

  The $extended flag selects a 29-bit identifier even when $id would fit in an
    11-bit identifier. The $fd flag selects the CAN FD frame format, and $brs
    selects the configured data bit rate for the data phase. The $rtr flag
    selects a Classic CAN remote frame.
  */
  constructor .id .data
      --extended/bool=false
      --fd/bool=false
      --brs/bool=false
      --rtr/bool=false:
    this.extended = extended
    this.fd = fd
    this.brs = brs
    this.rtr = rtr
    validate_

  snapshot_ -> Message:
    return Message id data.copy
        --extended=extended
        --fd=fd
        --brs=brs
        --rtr=rtr

  validate_:
    max-id := extended ? 0x1fff_ffff : 0x7ff
    if id < 0 or id > max-id:
      throw "INVALID_ARGUMENT: CAN identifier is out of range"
    if brs and not fd:
      throw "INVALID_ARGUMENT: bit-rate switching requires a CAN FD frame"
    if rtr and fd:
      throw "INVALID_ARGUMENT: remote frames are not supported by CAN FD"
    if fd:
      if not is-fd-payload-size_ data.size:
        throw "INVALID_ARGUMENT: unsupported CAN FD payload size"
    else if data.size > 8:
      throw "INVALID_ARGUMENT: Classic CAN payload exceeds 8 bytes"

class Filter_:
  mask/int
  object/int

  constructor .mask .object:

class Configuration_:
  bit-rate/int
  data-bit-rate/int
  oscillator/int
  max-payload/int
  clko/int?
  internal-loopback/bool
  nominal-bit-timing/int
  data-bit-timing/int
  tdc/int
  osc/int

  constructor
      .bit-rate
      .data-bit-rate
      .oscillator
      .max-payload
      .clko
      .internal-loopback
      .nominal-bit-timing
      .data-bit-timing
      .tdc
      .osc:

/**
Controls an MCP2518FD CAN bus controller using SPI.

The instance owns the interrupt GPIO. The caller retains ownership of the SPI
  device and of the task that calls $run.
*/
class Mcp2518fd:
  state_/Mcp2518fdState_

  /**
  Constructs an MCP2518FD controller.

  The $int GPIO is reserved as an input with its pull-up enabled.
  The $device remains owned by the caller.
  The $bit-rate can be a round frequency that divides neatly into the
    controller's 20MHz system clock, such as 200kHz, 250kHz, or 500kHz.
  The optional $data-bit-rate configures the data phase of CAN FD frames. It
    defaults to $bit-rate.
  The $oscillator is the crystal frequency, usually 4, 20, or 40MHz.
  The $max-payload must be 8 or 64.
  The $clko is the frequency on the CLKO output.
  If $internal-loopback is set, transmitted messages are received internally
    without requiring a CAN bus or an external acknowledgment.
  */
  constructor device/spi.Device
      --bit-rate/int=500_000
      --data-bit-rate/int?=null
      --oscillator/int=40_000_000
      --max-payload/int=8
      --clko/int?=null
      --internal-loopback/bool=false
      --send-queue-size/int=8
      --receive-queue-size/int=64
      --int/int:
    if send-queue-size <= 0 or receive-queue-size <= 0:
      throw "INVALID_ARGUMENT: queue sizes must be positive"
    configuration := create-configuration_
        --bit-rate=bit-rate
        --data-bit-rate=data-bit-rate
        --oscillator=oscillator
        --max-payload=max-payload
        --clko=clko
        --internal-loopback=internal-loopback
    state_ = create-state_ device int configuration
        --send-queue-size=send-queue-size
        --receive-queue-size=receive-queue-size
    succeeded := false
    try:
      state_.initialize_
      state ::= state_
      // Keep the finalizer independent of this so it can become unreachable.
      add-finalizer this:: state.close
      succeeded = true
    finally:
      if not succeeded: state_.close

  /**
  Stops $run, shuts down the controller, and releases the interrupt GPIO.

  If $run is active in another task, waits for it to return. Pending
    transmissions are aborted, interrupts are disabled, and the controller is
    left in Configuration mode. This method does not close the SPI device. It
    is safe to call it more than once.
  */
  close -> none:
    critical-do --no-respect-deadline:
      remove-finalizer this
      state_.close

  /**
  Processes controller interrupts until $close is called.

  This method must be called exactly once and blocks for the lifetime of the
    controller. Callers normally invoke it in a task they own so errors can be
    handled there.
  */
  run -> none:
    state_.run

  /**
  Configures and enables a filter.

  The $index is zero-based and must be from 0 through 31. The $mask and
    $object values use the controller's native filter register layout. The
    first call replaces the temporary accept-all filter installed by the
    constructor.
  */
  add-filter index/int mask/int object/int -> none:
    state_.add-filter index mask object

  /**
  Sends the $message on the CAN bus.

  Returns as soon as the message has been enqueued, not when it has been
    transmitted.
  */
  send message/Message -> none:
    state_.send message

  /**
  Receives the next message from the CAN bus.

  Blocks until a message is available.
  */
  receive -> Message:
    return state_.receive

  /** Returns the accumulated number of messages dropped due to queue overflow. */
  num-dropped-messages -> int:
    return state_.num-dropped-messages

  /** Returns the accumulated number of invalid messages received. */
  num-invalid-messages -> int:
    return state_.num-invalid-messages

  /** Returns the accumulated number of CAN bus errors. */
  num-can-bus-errors -> int:
    return state_.num-can-bus-errors

  /** Returns the accumulated number of controller system errors. */
  num-system-errors -> int:
    return state_.num-system-errors

class Mcp2518fdState_:
  static CLOSED-ERROR_      ::= "MCP2518FD_CLOSED"
  static ALREADY-RUN-ERROR_ ::= "MCP2518FD_ALREADY_RUN"

  static PAYLOAD-SIZE-8_  ::= 0
  static PAYLOAD-SIZE-64_ ::= 7

  static CON-REG_       ::= 0x000
  static NBTCFG-REG_    ::= 0x004
  static DBTCFG-REG_    ::= 0x008
  static TDC-REG_       ::= 0x00C
  static INT-REG_       ::= 0x01C
  static RAM-START-REG_ ::= 0x400  // Inclusive.
  static RAM-END-REG_   ::= 0xC00  // Exclusive.
  static OSC-REG_       ::= 0xE00
  static IOCON-REG_     ::= 0xE04
  static ECCCON-REG_    ::= 0xE0C
  static DEVID-REG_     ::= 0xE14

  static MODE-NORMAL_               ::= 0b000  // Mix CAN FD and Classic CAN 2.0 frames.
  static MODE-SLEEP_                ::= 0b001
  static MODE-INTERNAL-LOOPBACK_    ::= 0b010
  static MODE-LISTEN-ONLY_          ::= 0b011
  static MODE-CONFIGURATION_        ::= 0b100
  static MODE-EXTERNAL-LOOPBACK_    ::= 0b101
  static MODE-NORMAL-CAN_           ::= 0b110  // Normal CAN 2.0 mode; error on CAN FD frames.
  static MODE-RESTRICTED-OPERATION_ ::= 0b111

  static FIFO-RX-CON0_  ::= 0b0000_1001  // Enable TFNRFNIE and RXOVIE.
  static FIFO-TX-CON0_  ::= 0b1000_0000  // Configure the FIFO for transmission.
  static FIFO-NOT-FULL_ ::= 0b1

  static RECEIVE-FIFO-INDEX_ ::= 1
  static TRANSMIT-FIFO-INDEX_ ::= 2

  static FRAME-FLAG-EXT_ ::= 1 << 4
  static FRAME-FLAG-RTR_ ::= 1 << 5
  static FRAME-FLAG-BRS_ ::= 1 << 6
  static FRAME-FLAG-FD_  ::= 1 << 7

  static SPI-READ-COMMAND_  ::= 0b0011 << 12
  static SPI-WRITE-COMMAND_ ::= 0b0010 << 12

  static KNOWN-FLAGS_ ::= 0b1011_1100_0000_1011

  device_/spi.Device
  interrupt_/gpio.Pin
  device-mutex_/monitor.Mutex ::= monitor.Mutex
  run-finished_/monitor.Latch ::= monitor.Latch
  close-finished_/monitor.Latch ::= monitor.Latch
  run-task_/Task? := null
  run-started_/bool := false
  initialized_/bool := false
  closed_/bool := false

  /// Accumulated number of messages that were dropped, due to queue overflow.
  num-dropped-messages/int := 0
  /// Accumulated number of invalid messages received.
  num-invalid-messages/int := 0
  /// Accumulated number of CAN bus errors.
  num-can-bus-errors/int := 0
  /// Accumulated number of system errors of the CAN controller.
  num-system-errors/int := 0

  buffer_/ByteArray ::= ByteArray 74

  send-queue_/Channel_
  receive-queue_/Channel_
  configuration_/Configuration_
  filters_/List ::= List 32
  has-explicit-filters_/bool := false

  transmit-fifo-full_ := false

  constructor .device_ .interrupt_ .configuration_
      --send-queue-size=8
      --receive-queue-size=64:
    send-queue_ = Channel_ send-queue-size
    receive-queue_ = Channel_ receive-queue-size

  close:
    critical-do --no-respect-deadline: close_

  close_:
    first-close := false
    running-task/Task? := null
    device-mutex_.do:
      if not closed_:
        closed_ = true
        first-close = true
      running-task = run-task_

    if not first-close:
      close-finished_.get
      return

    try:
      send-queue_.close CLOSED-ERROR_
      receive-queue_.close CLOSED-ERROR_

      // $run belongs to the caller, so do not cancel it. It polls the closed
      // flag and will return without further SPI access.
      if running-task and running-task != Task.current:
        run-finished_.get
      if initialized_:
        device-mutex_.do: shutdown_ device_
    finally:
      try:
        interrupt_.close
      finally:
        close-finished_.set null

  check-open_:
    if closed_: throw CLOSED-ERROR_

  initialize_:
    configure_ device_
    initialized_ = true

  recover_ device/spi.Device:
    num-system-errors++
    configure_ device

  configure_ device/spi.Device:
    reset_ device
    transmit-fifo-full_ = false

    // Enable ECC before the first RAM access so every initialized word gets
    // valid parity bits.
    write-u8_ device ECCCON-REG_ 0 1

    // Test access to RAM.
    test-memory_ device

    // TODO(anders): Reconfigure SPI frequency when possible.

    clear-memory_ device

    // Configure CLK0 PIN.
    iocon3 := 0x03 // Respect PM1-PM0 default values
    write-u8_ device IOCON-REG_ 3 iocon3

    // Configure ISO CRC Enable bit. Enable PXEDIS and ISO CRC.
    con0 := 0b0110_0000
    write-u8_ device CON-REG_ 0 con0

    // Keep RTXAT clear so ISO-compliant unlimited retransmission is used.
    con2 := 0
    write-u8_ device CON-REG_ 2 con2

    // Configure RX FIFO.
    configure-fifo_ device RECEIVE-FIFO-INDEX_ --size=27

    // Configure TX FIFO.
    configure-fifo_ device TRANSMIT-FIFO-INDEX_ --tx

    configure-filters_ device

    // Enable RX and TX interrupts.
    int2 := 0b11
    write-u8_ device INT-REG_ 2 int2
    // Enable receive overflow and all errors exposed by the counters.
    int3 := 0b1011_1000
    write-u8_ device INT-REG_ 3 int3

    write-u32_ device NBTCFG-REG_ configuration_.nominal-bit-timing
    write-u32_ device DBTCFG-REG_ configuration_.data-bit-timing
    write-u32_ device TDC-REG_ configuration_.tdc
    write-u8_ device OSC-REG_ 0 configuration_.osc
    wait-for-clock_ device

    mode := configuration_.internal-loopback
        ? MODE-INTERNAL-LOOPBACK_
        : MODE-NORMAL_
    enter-mode_ device mode

  /**
  Configures and enables a filter.

  Index is 0-based.
  */
  add-filter index/int mask/int obj/int:
    if index < 0 or index >= filters_.size:
      throw "INVALID_ARGUMENT: filter index is out of range"
    if mask < 0 or mask > int.MAX-U32 or obj < 0 or obj > int.MAX-U32:
      throw "INVALID_ARGUMENT: filter values must fit in 32 bits"

    device-mutex_.do:
      check-open_
      if not has-explicit-filters_:
        has-explicit-filters_ = true
        if index != 0: disable-filter_ device_ 0
      filters_[index] = Filter_ mask obj
      write-filter_ device_ index mask obj

  configure-filters_ device/spi.Device:
    if not has-explicit-filters_:
      write-filter_ device 0 0 0
      return
    filters_.size.repeat:
      filter := filters_[it]
      if filter:
        write-filter_ device it filter.mask filter.object

  disable-filter_ device/spi.Device index/int:
    write-u8_ device (filter-con-reg_ index) 0 0

  write-filter_ device/spi.Device index/int mask/int obj/int:
    disable-filter_ device index
    write-u32_ device (filter-mask-reg_ index) mask
    write-u32_ device (filter-obj-reg_ index) obj
    flt-con0 := 1 << 7  // Filter is enabled.
    // Add messages to receive FIFO.
    flt-con0 |= RECEIVE-FIFO-INDEX_
    write-u8_ device (filter-con-reg_ index) 0 flt-con0

  run:
    device-mutex_.do:
      check-open_
      if run-started_: throw ALREADY-RUN-ERROR_
      run-started_ = true
      run-task_ = Task.current

    try:
      run-loop_
    finally:
      critical-do --no-respect-deadline:
        run-task_ = null
        run-finished_.set null

  run-loop_:
    no-events-count := 0

    while true:
      if closed_: return
      if process-interrupts_:
        no-events-count = 0
      else:
        if closed_: return
        no-events-count++
        if no-events-count > 5:
          throw "possibly wrong interrupt pin number"

      drain-send-queue_

      while true:
        if closed_: return
        e := catch --unwind=(: it != DEADLINE-EXCEEDED-ERROR):
          with-timeout --ms=250:
            interrupt_.wait-for 0
            break
        if e:
          device-mutex_.do:
            if closed_: return
            // Check if the device was rebooted by reading the mode.
            // It powers up in configuration mode.
            if (get-mode_ device_) == MODE-CONFIGURATION_:
              recover_ device_
          // Poll the transmit queue even when the interrupt stays high.
          drain-send-queue_

  drain-send-queue_:
    device-mutex_.do:
      if closed_: return
      send-queued-messages_

  // Must be called with the $device-mutex_ locked.
  send-queued-messages_:
    while not transmit-fifo-full_:
      msg := send-queue_.try-receive
      if not msg: break
      send_ device_ msg

  send msg/Message:
    msg = msg.snapshot_
    if msg.data.size > configuration_.max-payload:
      throw "INVALID_ARGUMENT: message exceeds the configured FIFO payload size"

    enqueue := false
    device-mutex_.do:
      check-open_
      // Messages must not overtake the ones that are already waiting.
      if transmit-fifo-full_ or not send-queue_.is-empty:
        enqueue = true
      else:
        send_ device_ msg
    if enqueue:
      send-queue_.send msg
      // The FIFO might have become empty while this task waited for the queue.
      if not transmit-fifo-full_: drain-send-queue_

  receive -> Message:
    device-mutex_.do: check-open_
    return receive-queue_.receive

  send_ device/spi.Device msg/Message:
    ram-offset := read-u32_ device (fifoua-reg_ TRANSMIT-FIFO-INDEX_)
    reg := RAM-START-REG_ + ram-offset

    id := msg.id
    if msg.extended:
      id = (id >> 18 & 0x7ff) | ((id & 0x3_ffff) << 11)

    data := msg.data
    flags := length-to-dlc_ data.size
    if msg.extended: flags |= FRAME-FLAG-EXT_
    if msg.rtr: flags |= FRAME-FLAG-RTR_
    if msg.brs: flags |= FRAME-FLAG-BRS_
    if msg.fd: flags |= FRAME-FLAG-FD_

    // Write word-aligned.
    words ::= msg.rtr ? 0 : (data.size + 3) / 4

    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-WRITE-COMMAND_
    io.LITTLE-ENDIAN.put-uint32 buffer_ 2 id
    io.LITTLE-ENDIAN.put-uint32 buffer_ 6 flags
    if not msg.rtr: buffer_.replace 10 data

    // 0-pad to aligned end.
    aligned-end := 10 + 4 * words
    if not msg.rtr:
      buffer_.fill --from=10 + data.size --to=aligned-end 0

    device.transfer buffer_ --to=aligned-end

    // Set UINC and TXREQ.
    tra-con1 := 0b11
    write-u8_ device (fifocon-reg_ TRANSMIT-FIFO-INDEX_) 1 tra-con1

    // Check if full.
    status := read-u8_ device (fifosta-reg_ TRANSMIT-FIFO-INDEX_) 0
    if status & 1 == 0:
      transmit-fifo-full_ = true
      // Add not-full interrupt.
      tra-con0 := FIFO-TX-CON0_ | FIFO-NOT-FULL_
      write-u8_ device (fifocon-reg_ TRANSMIT-FIFO-INDEX_) 0 tra-con0

  receive_ device/spi.Device:
    ram-offset := read-u32_ device (fifoua-reg_ RECEIVE-FIFO-INDEX_)
    reg := RAM-START-REG_ + ram-offset

    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-READ-COMMAND_

    device.transfer buffer_ --read --to=10 + configuration_.max-payload

    // Decode data in buffer.
    id := io.LITTLE-ENDIAN.uint32 buffer_ 2
    flags := io.LITTLE-ENDIAN.uint32 buffer_ 6
    extended := flags & FRAME-FLAG-EXT_ != 0
    fd := flags & FRAME-FLAG-FD_ != 0
    brs := flags & FRAME-FLAG-BRS_ != 0
    rtr := flags & FRAME-FLAG-RTR_ != 0
    if extended:
      id = (id >> 11) | ((id & 0x7FF) << 18)

    length := dlc-to-length_ (flags & 0xf) fd
    if length > configuration_.max-payload:
      length = configuration_.max-payload
    data := rtr ? ByteArray length : buffer_.copy 10 10 + length

    // Buffer is free, increment FIFO.
    rec-con1 := 0b1
    write-u8_ device_ (fifocon-reg_ RECEIVE-FIFO-INDEX_) 1 rec-con1

    msg := Message id data
        --extended=extended
        --fd=fd
        --brs=brs
        --rtr=rtr
    if not receive-queue_.try-send msg:
      num-dropped-messages++

  process-interrupts_ -> bool:
    has-events := false
    while true:
      device-mutex_.do:
        if closed_: return has-events
        32.repeat:
          flags := read-u16_ device_ INT-REG_ 0
          if flags == 0: return has-events
          has-events = true

          if flags & ~KNOWN-FLAGS_ != 0: throw "UNEXPECTED FLAGS: 0x$(flags.to-string --radix=16)"

          if flags & (1 << 12) != 0:
            write-u8_ device_ INT-REG_ 1 ~(1 << 4)
            recover_ device_
            return true

          // RXIF.
          if flags & (1 << 1) != 0:
            receive_ device_

          // TXATIF.
          if flags & (1 << 10) != 0:
            // Clear Pending Transmit Attempt interrupt bit.
            write-u8_ device_ (fifosta-reg_ TRANSMIT-FIFO-INDEX_) 0 ~(1 << 4)

          // TXIF.
          if flags & (1 << 0) != 0:
            transmit-fifo-full_ = false
            // Transmit complete, disable not-full interrupt.
            tra-con0 := FIFO-TX-CON0_
            write-u8_ device_ (fifocon-reg_ TRANSMIT-FIFO-INDEX_) 0 tra-con0
            // If the bus is busy, then there might always be another interrupt.
            // Don't wait until all of them are handled.
            send-queued-messages_

          // MODIF
          if flags & (1 << 3) != 0:
            // Clear the MODIF bit.
            write-u8_ device_ INT-REG_ 0 ~(1 << 3)

          // RXOVIF
          if flags & (1 << 11) != 0:
            // Clear RXOVIF flag on receive buffer.
            write-u8_ device_ (fifosta-reg_ RECEIVE-FIFO-INDEX_) 0 ~(1 << 3)
            num-dropped-messages++

          // IVMIF Invalid message occurred.
          if flags & (1 << 15) != 0:
            num-invalid-messages++
            // Clear the IVMIF bit.
            write-u8_ device_ INT-REG_ 1 ~(1 << 7)

          // CERRIF CAN Bus error.
          if flags & (1 << 13) != 0:
            num-can-bus-errors++
            // Clear the IVMIF bit.
            write-u8_ device_ INT-REG_ 1 ~(1 << 5)


      // Sleep for a short while to not starve.
      sleep --ms=2

  // Configures a FIFO buffer.
  // Index is 1-based.
  configure-fifo_ device/spi.Device index/int --size/int=1 --tx=false --priority/int=0:
    if tx:
      // Set priority. CiCON.RTXAT is clear, so retries are unlimited.
      con2 := priority
      write-u8_ device (fifocon-reg_ index) 2 con2

    // Set payload and size.
    payload-size := configuration_.max-payload == 8
        ? PAYLOAD-SIZE-8_
        : PAYLOAD-SIZE-64_
    con3 := (payload-size << 5) | (size - 1)
    write-u8_ device (fifocon-reg_ index) 3 con3

    con0 := tx ? FIFO-TX-CON0_ : FIFO-RX-CON0_
    write-u8_ device (fifocon-reg_ index) 0 con0

  enter-mode_ device/spi.Device mode/int:
    con3 := mode
    with-timeout --ms=50:
      while true:
        write-u8_ device CON-REG_ 3 con3
        if (get-mode_ device) == mode: break
        sleep --ms=1

  get-mode_ device/spi.Device -> int:
    val := read-u8_ device CON-REG_ 2
    return val >> 5

  wait-for-clock_ device/spi.Device:
    expected-s-clock-divide := (configuration_.osc >> 4) & 1
    pll-enabled := configuration_.osc & 1
    with-timeout --ms=100:
      while true:
        status := read-u8_ device OSC-REG_ 1
        oscillator-ready := status & (1 << 2) != 0
        pll-ready := pll-enabled == 0 or status & 1 != 0
        s-clock-ready := (status >> 4) & 1 == expected-s-clock-divide
        if oscillator-ready and pll-ready and s-clock-ready: break
        sleep --ms=1

  shutdown_ device/spi.Device:
    // Prevent any new assertion of the interrupt pin.
    write-u8_ device INT-REG_ 2 0
    write-u8_ device INT-REG_ 3 0

    // Abort every pending transmit FIFO before requesting Configuration mode.
    con3 := read-u8_ device CON-REG_ 3
    write-u8_ device CON-REG_ 3 (con3 | (1 << 3))
    with-timeout --ms=100:
      while (read-u8_ device CON-REG_ 3) & (1 << 3) != 0:
        sleep --ms=1

    enter-mode_ device MODE-CONFIGURATION_

  test-memory_ device/spi.Device:
    for i := 1; i <= int.MAX-U32; i <<= 1:
      write-u32_ device RAM-START-REG_ i
      actual := read-u32_ device RAM-START-REG_
      if i != actual:
        oscillator := read-u32_ device OSC-REG_
        device-id := read-u32_ device DEVID-REG_
        throw "SPI_ERROR: expected=0x$(i.to-string --radix=16), actual=0x$(actual.to-string --radix=16), oscillator=0x$(oscillator.to-string --radix=16), device-id=0x$(device-id.to-string --radix=16)"

  // Writes 0 into all ram words.
  clear-memory_ device/spi.Device:
    for reg := RAM-START-REG_; reg < RAM-END-REG_; reg += 4:
      write-u32_ device reg 0

  read-u8_ device/spi.Device reg/int byte-offset/int -> int:
    reg += byte-offset
    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-READ-COMMAND_
    device.transfer buffer_ --read --to=3
    return buffer_[2]

  read-u16_ device/spi.Device reg/int byte-offset/int -> int:
    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-READ-COMMAND_
    device.transfer buffer_ --read --to=4
    return io.LITTLE-ENDIAN.uint16 buffer_ 2

  read-u32_ device/spi.Device reg/int -> int:
    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-READ-COMMAND_
    device.transfer buffer_ --read --to=6
    return io.LITTLE-ENDIAN.uint32 buffer_ 2

  write-u8_ device/spi.Device reg/int byte-offset/int value/int:
    reg += byte-offset
    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-WRITE-COMMAND_
    buffer_[2] = value
    device.transfer buffer_ --to=3

  write-u32_ device/spi.Device reg/int value/int:
    io.BIG-ENDIAN.put-uint16 buffer_ 0 reg | SPI-WRITE-COMMAND_
    io.LITTLE-ENDIAN.put-uint32 buffer_ 2 value
    device.transfer buffer_ --to=6

  reset_ device/spi.Device:
    // The SPI RESET instruction is only accepted in Configuration mode.
    // Writing OSC also wakes a controller that was left in Sleep mode.
    write-u8_ device OSC-REG_ 0 0x60
    with-timeout --ms=100:
      while (read-u8_ device OSC-REG_ 1) & (1 << 2) == 0:
        sleep --ms=1
    enter-mode_ device MODE-CONFIGURATION_

    zeros := ByteArray 2
    device.transfer zeros
    with-timeout --ms=100:
      while (read-u8_ device OSC-REG_ 1) & (1 << 2) == 0:
        sleep --ms=1
    with-timeout --ms=50:
      while (get-mode_ device) != MODE-CONFIGURATION_:
        sleep --ms=1

  static fifocon-reg_ index:
    return 0x05C + 12 * (index - 1)

  static fifosta-reg_ index:
    return 0x060 + 12 * (index - 1)

  static fifoua-reg_ index:
    return 0x064 + 12 * (index - 1)

  static filter-con-reg_ index:
    return 0x1D0 + index

  static filter-obj-reg_ index:
    return 0x1F0 + 8 * index

  static filter-mask-reg_ index:
    return 0x1F4 + 8 * index

create-configuration_
    --bit-rate/int
    --data-bit-rate/int?
    --oscillator/int
    --max-payload/int
    --clko/int?
    --internal-loopback/bool
    -> Configuration_:
  if max-payload != 8 and max-payload != 64:
    throw "INVALID_ARGUMENT: max payload must be 8 or 64"

  data-rate/int := bit-rate
  if data-bit-rate: data-rate = data-bit-rate

  nominal-bit-timing := bit-timing_
      bit-rate
      --min-tseg1=2
      --max-tseg1=256
      --max-tseg2=128
  data-bit-timing := bit-timing_
      data-rate
      --min-tseg1=1
      --max-tseg1=32
      --max-tseg2=16

  s-clock-divide/int := ?
  pll-control/int := ?
  clko-input/int := ?
  if oscillator == 40_000_000:
    pll-control = 0
    s-clock-divide = 1
    clko-input = oscillator
  else if oscillator == 20_000_000:
    pll-control = 0
    s-clock-divide = 0
    clko-input = oscillator
  else if oscillator == 4_000_000:
    pll-control = 1
    s-clock-divide = 1
    clko-input = oscillator * 10
  else if oscillator == 2_000_000:
    pll-control = 1
    s-clock-divide = 0
    clko-input = oscillator * 10
  else:
    throw "INVALID_ARGUMENT: unsupported oscillator input"

  clock-divide/int := ?
  if not clko:
    clock-divide = 0b11
  else if clko == clko-input:
    clock-divide = 0b00
  else if clko * 2 == clko-input:
    clock-divide = 0b01
  else if clko * 4 == clko-input:
    clock-divide = 0b10
  else if clko * 10 == clko-input:
    clock-divide = 0b11
  else:
    throw "INVALID_ARGUMENT: unsupported CLKO frequency"

  data-tseg1 := ((data-bit-timing >> 16) & 0x1f) + 1
  // Enable edge filtering and automatic transmitter delay compensation.
  tdc := (1 << 26) | (2 << 16) | (data-tseg1 << 8)
  osc := (clock-divide << 5) | (s-clock-divide << 4) | pll-control

  return Configuration_
      bit-rate
      data-rate
      oscillator
      max-payload
      clko
      internal-loopback
      nominal-bit-timing
      data-bit-timing
      tdc
      osc

bit-timing_
    bit-rate/int
    --min-tseg1/int
    --max-tseg1/int
    --max-tseg2/int
    -> int:
  if bit-rate <= 0:
    throw "INVALID_ARGUMENT: bit rate must be positive"

  sys-clock ::= 20_000_000
  for brp := 1; brp <= 256; brp++:
    denominator := brp * bit-rate
    if sys-clock % denominator == 0:
      tq-per-cycle := sys-clock / denominator
      tseg1-plus-tseg2 := tq-per-cycle - 1
      tseg1 := (4 * tseg1-plus-tseg2) / 5
      tseg2 := tseg1-plus-tseg2 - tseg1
      if min-tseg1 <= tseg1 <= max-tseg1 and 1 <= tseg2 <= max-tseg2:
        sjw := tseg2
        return ((brp - 1) << 24)
            | ((tseg1 - 1) << 16)
            | ((tseg2 - 1) << 8)
            | (sjw - 1)

  throw "INVALID_ARGUMENT: unsupported bit rate $bit-rate"

is-fd-payload-size_ size/int -> bool:
  return size <= 8
      or size == 12
      or size == 16
      or size == 20
      or size == 24
      or size == 32
      or size == 48
      or size == 64

length-to-dlc_ length/int -> int:
  if length <= 8: return length
  if length == 12: return 9
  if length == 16: return 10
  if length == 20: return 11
  if length == 24: return 12
  if length == 32: return 13
  if length == 48: return 14
  if length == 64: return 15
  throw "INVALID_ARGUMENT: unsupported CAN FD payload size"

dlc-to-length_ dlc/int fd/bool -> int:
  if dlc <= 8: return dlc
  if not fd: return 8
  return [12, 16, 20, 24, 32, 48, 64][dlc - 9]

create-state_
    device/spi.Device
    interrupt/int
    configuration/Configuration_
    --send-queue-size/int
    --receive-queue-size/int
    -> Mcp2518fdState_:
  pin := gpio.Pin interrupt --input --pull-up
  succeeded := false
  try:
    state := Mcp2518fdState_ device pin configuration
        --send-queue-size=send-queue-size
        --receive-queue-size=receive-queue-size
    succeeded = true
    return state
  finally:
    if not succeeded: pin.close
