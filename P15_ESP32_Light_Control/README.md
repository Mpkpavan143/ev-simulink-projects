# P15 - ESP32 Light Control

A one-page web remote that switches a light on and off through an ESP32 on the same Wi-Fi network.

## How it works

`index.html` sends a plain HTTP request to the ESP32: `GET http://<address>/on` to turn the light on and `GET http://<address>/off` to turn it off. The ESP32 firmware is expected to serve those two paths and drive the output pin that switches the light (for example through a relay module).

## Use

1. Download `index.html` and open it in a browser on a device that is on the same network as the ESP32.
2. Type the ESP32's address into the box (the default is `192.168.7.69`).
3. Press **Turn ON** or **Turn OFF**. The page shows a status line once the command has been sent.

Open the file from your computer or over plain `http`. A page served over `https` cannot call a plain-`http` device, because browsers block that as mixed content.

## Scope

- This folder holds the browser page only. The ESP32 firmware is not included yet.
- The page confirms that a command was sent. It cannot read the ESP32's reply, because the ESP32 sends no CORS headers.

## Roadmap

ESP32 firmware sketch, wiring diagram for the relay, and a status read-back endpoint so the page can show the real light state.

## Author

Munavath Pavan Kalyan. [LinkedIn](https://www.linkedin.com/in/m-kalyan-eee) · [GitHub](https://github.com/Mpkpavan143)

Back to the [main README](../README.md).
