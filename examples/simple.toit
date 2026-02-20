import gpio
import i2c
import serial
import vl53l4cx show *

main:
  bus := i2c.Bus
    --sda=gpio.Pin 21
    --scl=gpio.Pin 22

  device := bus.device Vl53l4cx.I2C-ADDRESS

  sensor := Vl53l4cx device

  print "Initializing sensor..."
  sensor.init
  print "Sensor initialized."
  
  // Optional: Set distance mode (defaults to MEDIUM)
  // sensor.set-distance-mode Vl53l4cx.DISTANCE-MODE-SHORT
  // sensor.set-distance-mode Vl53l4cx.DISTANCE-MODE-LONG

  print "Starting measurement..."
  sensor.start-measurement

  while true:
    try:
      // Basic read
      distance := sensor.read
      if distance:
        print "Distance: $(distance) mm"
      else:
        print "Distance: None (Invalid/Out-of-range)"
        
      // Example of multi-zone read.
      /*
      rois := [
        [0, 15, 7, 8],
        [8, 15, 15, 8]
      ]
      distances := sensor.read-zones rois
      print "Zones: $distances"
      */
    finally:
      // Keep going
      sleep --ms=10
