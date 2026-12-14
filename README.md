# libphon

Cross-platform **C++20 / C11** core SDK for **Phon** custom headphone firmware and **OpenHaylou** stock Bluetooth audio devices.

## Features

- **Phon BLE GATT v1 (`phon::PhonGattClient` / `phon_gatt_*`)**:
  - Uses [`phon-proto`](deps/phon-proto) wire contracts directly (`"PH"` v1 frames, CRC-16/CCITT-FALSE, 28 opcodes, 9 telemetry events).
  - Smart ANC (Quiet Room, Wind, Hood, Anti-Shock, Hum Notch, Speak-to-Chat, Transparency Profiles, Fit Calibration).
  - 64-band Pro PEQ Studio (`0x14` fast delta + latest-wins conflated transmitter, AutoEQ `.txt`/JSON parser, RBJ curve & auto-preamp evaluator).
  - Live Psychoacoustics (`0x15`: Fletcher-Munson, BS2B + M/S stereo width, Tube Warmth + Psycho-Bass).
  - 48 kHz Partitioned Stereo Convolver (`0x16`: `.wav` / `.irs` resampling & upload).
  - Extended Peripherals (`0x20`), Dual-Mode Multipoint (`0x25`), Fast/Swift Pair (`0x26`), Find-My Siren & Beacons (`0x27`), `.phonota` Dual-Bank OTA (`0x30`..`0x34`), and `PHON` Crash Store decoder (`0x35`).
- **OpenHaylou Stock Device Support (`phon::OpenHaylouClient` / `phon_openhaylou_*`)**:
  - `DeviceRegistry` covering 37 Haylou models (`"Haylou S40"`, `"Haylou W1"`, etc.) via PID & advertised BLE name.
  - Classic `AA BB CC ... DD EE FF` control protocol, 10-band custom EQ, JieLi `.ufw` deep verifier, and RCSP OTA with SAFER+-128 authentication.
- **Built-in Simulator & Dual Packaging**:
  - `SimulatedS40Transport` and `cphon_sim_peer_*` byte-stream harness for offline & UI testing.
  - Native **CMake** (`phon::core` / `libphon::phon`) and **Swift Package Manager** (`CPhon` umbrella module) support.

## Building & Testing

### CMake + CTest

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPHON_BUILD_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
cmake --install build --prefix build/install
```

Optional: set `PHON_TEST_UFW_DIR` to run additional read-only verification against local stock `.ufw` images.

### Swift Package Manager

```sh
swift build
```

## License

Licensed under the **3-Clause BSD License** (`BSD-3-Clause`). See [`LICENSE`](LICENSE).
