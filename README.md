# kratos the mapper 🤖
(our NASA Space Grant rover)

[![demo](https://img.youtube.com/vi/nwSeEV4vIQw/hqdefault.jpg)](https://www.youtube.com/shorts/nwSeEV4vIQw)

▶️ click for the video

spins a camera around, makes a map, gets a path, drives it.
6 of us built it, presented it at a statewide symposium.

## how it works
1. ZED stereo cam turns and scans
2. Jetson Nano turns depth into a grid map (8 cm cells)
3. map goes over LoRa to a laptop, laptop runs A*
4. waypoints come back, ESP32 drives the mecanum wheels

## my part
- team lead
- mapping + C++ on the Jetson
- UART talk between the Jetson and 3 ESP32s
- teammates did the LoRa link

## stuff that's still janky
- driving is timed: send waypoint, wait 10 s, send the next one
- i wrote a 20 Hz P controller but it didn't make it into the final run

<img width="500" height="600" alt="the rover" src="https://github.com/user-attachments/assets/96b3e499-1adc-4f64-90f1-4a02b61c6626" />
