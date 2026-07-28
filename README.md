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
  controller.configure

  task::
    controller.run

  while true:
    message := controller.receive
    print "received: $message.id$message.data"
```

Call `controller.close` to stop `run` and release the interrupt GPIO. Closing
the controller does not close the SPI device or bus.
