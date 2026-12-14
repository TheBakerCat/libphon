# libphon

[![build](https://img.shields.io/github/actions/workflow/status/thebakercat/libphon/ci.yml?style=flat-square&label=build)](https://github.com/TheBakerCat/libphon/actions/workflows/ci.yml)
[![release](https://img.shields.io/github/v/release/thebakercat/libphon?style=flat-square&color=555)](https://github.com/TheBakerCat/libphon/releases)
[![license](https://img.shields.io/badge/license-BSD--3--Clause-555?style=flat-square)](LICENSE)
[![Telegram](https://telegram-badge.vercel.app/api/telegram-badge?channelId=@thebakerc_at&style=flat-square)](https://t.me/thebakerc_at)

> [!NOTE]
> Most of this codebase was written with AI. If you find this unacceptable and are experiencing butthurt, feel free to leave this repository and write your own absolutely true implementation.

Cross-platform client library for [phon-fw](https://github.com/TheBakerCat/phon-fw) devices and stock Haylou Bluetooth audio hardware.

## What it provides

- Phon BLE GATT client (`phon::PhonGattClient` / `phon_gatt_*`): device state, PEQ/AutoEQ, convolver and psychoacoustics, Smart ANC, LE Audio / Auracast / multipoint, logs & crash dumps, bank switching, and signed `.phonota` OTA.
- Stock Haylou client (`phon::OpenHaylouClient` / `phon_openhaylou_*`): model registry, ANC/EQ/touch controls, and JieLi `.ufw` verification & RCSP OTA.
- Built-in simulated peer transport for offline and UI testing.
- CMake (`phon::core`) and Swift Package Manager (`CPhon`) packaging.

## Build & test

CMake:

```bash
git clone --recursive https://github.com/TheBakerCat/libphon.git
cd libphon
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPHON_BUILD_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Optional: set `PHON_TEST_UFW_DIR` to run extra verification against local stock `.ufw` files.

Swift Package Manager:

```bash
swift build
```

## Related projects

- Wire protocol: [phon-proto](https://github.com/TheBakerCat/phon-proto)
- Firmware: [phon-fw](https://github.com/TheBakerCat/phon-fw)
- Apps: [Android](https://github.com/TheBakerCat/openhaylou-android) · [iOS / macOS](https://github.com/TheBakerCat/openhaylou-ios) · [Desktop](https://github.com/TheBakerCat/openhaylou-desktop)

## License

BSD-3-Clause. See [`LICENSE`](LICENSE).
