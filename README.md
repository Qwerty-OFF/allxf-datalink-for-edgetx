**English** · [Русский](README.ru.md)

# ALLXF Datalink for EdgeTX

The script reads head tracking data from the ALLXF Datalink receiver and gives you **Yaw**, **Pitch** and **Roll** in the EdgeTX mixer. The radio sends those channels to the model over its RC link.

![Signal path from the head tracker and Datalink transmitter through the Datalink receiver and EdgeTX radio to the flight controller and camera gimbal.](docs/allxf-signal-path-overview.svg)

With the receiver by the radio, you can turn your head freely without a cable between the tracker and the radio. If you mount the receiver on the model, head tracking is limited by the Datalink's short range. Sending head tracking over the same RC link you fly with gives it better range and a more reliable connection.

## Hardware setup

**Turn the radio off before wiring.**

Plug the Datalink transmitter into the head tracker. Connect the receiver to a UART port on your radio. Check your radio's manual to find the port and its pinout.

![Receiver pins from left to right are GND, 5 V, TX, and NC. Connect GND to GND, 5 V to 5 V, and receiver TX to radio RX. Radio TX to NC is optional. Leave CTR free.](docs/allxf-tx16s-receiver-pinout.png)

You can connect the receiver's NC wire to radio TX to keep it from hanging loose.

The receiver can also go inside the radio case.

![Datalink receiver wired to AUX2 inside a TX16S.](docs/tx16s-datalink-inside.jpg)

## Installation

Use an EdgeTX radio that supports mixer scripts and has a UART port you can set to **Lua**.

1. Copy [ALLXF.lua](ALLXF.lua) to `/SCRIPTS/MIXES/ALLXF.lua` on the radio's SD card.
2. Open **SYS → Hardware → Serial Port** and set the port you wired to **Lua**. Turn on **Port Power** if your radio has that option.
3. See the Datalink manual for pairing.
4. From the main screen, press **MDL** and go to **Model Settings → Custom Scripts**. Open an empty slot and select **ALLXF** from the script list.

   If the **Custom Scripts** tab is hidden, set it to **On** in **Model Setup → Enabled Features** first.
5. In **Mixes**, add or edit a mix on each gimbal channel and choose its output under **Source → Lua Scripts**.

## Tracking loss and lag

After **500 ms** without fresh tracker data, **Yaw**, **Pitch**, and **Roll** go to neutral. Tracking resumes when fresh data comes in.

Other Lua scripts can delay gimbal updates and make the movement jerky. This can happen with the [INAV telemetry widget](https://github.com/iNavFlight/OpenTX-Telemetry-Widget).
