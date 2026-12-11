# Pirate Boat Swing

Drives the main servo with a pendulum-like swing that builds up and eases back down.

[Pirate Boat Swing on mini-fair](https://mini-fair.com/en/model/pirate-boat-swing/)

[Building instructions](https://mini-fair.com/wp-content/uploads/2025/10/Anleitung_black_pearl.pdf) · [Wiring diagram](https://mini-fair.com/wp-content/uploads/2025/10/wiring_black_pearl.pdf) · [STL files on Cults3D](https://cults3d.com/en/3d-model/game/3d-printable-pirate-ship-swing-ride-model)

## Build and upload

1. Copy [`black_pearl.ino`](black_pearl.ino) into a folder named `black_pearl` and open it in the Arduino IDE.
2. In Boards Manager, install the package for the board specified in the wiring diagram. Select your board and serial port under **Tools**.
3. Install **Servo** from Library Manager. Click **Verify** and then **Upload**. Keep the linkage free during the first test.

## Pin assignments

These are the pin numbers used by the sketch. Use the model documentation for the power supply and complete wiring.

| Arduino pin | Connection |
| --- | --- |
| D4 | Main swing servo |

## Configuration

Set `maxAmplitude` and `timeStep` for the mechanical travel and pace. `pos` is the startup angle, and the running swing is centered by the expression `80 + amplitude * cos(omega * t)`.

## License

The original mini-fair firmware and repository documentation are covered by the [MIT License](LICENSE). See [third-party notices](THIRD_PARTY_LICENSES.md) for the Arduino platform and libraries. Downloadable model files follow the terms on their own listing.
