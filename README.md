# MCP2518FD

Driver for the MCP2518FD CAN FD controller.

`Mcp2518fd` owns its interrupt GPIO. The caller retains ownership of the SPI
device and starts the interrupt-processing task, so errors surface in a task
chosen by the application.

```toit
import spi
import mcp2518fd

main:
  bus := spi.Bus --mosi=12 --miso=13 --clock=14
  device := bus.device --cs=15 --frequency=1_000_000
  controller := mcp2518fd.Mcp2518fd device --int=5

  task::
    controller.run

  while true:
    message := controller.receive
    print "received: id=$(message.id) data=$(message.data)"
```

The controller accepts both Classic CAN and CAN FD messages. Frame format is
explicit, so a low-valued 29-bit identifier is not confused with an 11-bit
identifier:

```toit
controller := mcp2518fd.Mcp2518fd device
    --int=5
    --max-payload=64
    --data-bit-rate=2_000_000

controller.send
    mcp2518fd.Message 0x123 (ByteArray 12 --initial=0x5a)
        --extended
        --fd
        --brs
```

CAN FD payload sizes are 0 through 8, 12, 16, 20, 24, 32, 48, or 64 bytes.
Set `--max-payload=64` when frames larger than eight bytes are needed.

The constructor installs a temporary accept-all receive filter. The first
`add-filter` call replaces it; later calls add or update filters. Filter masks
and objects use the native MCP2518FD register layout.

Call `controller.close` to stop `run`, disable controller interrupts, abort
pending transmissions, leave the controller in Configuration mode, and
release the interrupt GPIO. Closing the controller does not close the SPI
device or bus.
