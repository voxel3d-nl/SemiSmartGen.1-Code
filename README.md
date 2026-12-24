# SemiSmart Gen.1 firmware

Firmware for the **Voxel3D SemiSmart Gen.1** filament dryer (main board Rev1.5 with HMI board Rev1.0), for the classic Arduino Nano, Nano R4 and Nano ESP32, with a 128 × 64 (SSD1306) or 128 × 128 (SH1107) display.

The source code is free to use, change and share for non-commercial purposes: see [License](#license).

| I want to... | Go to |
|---|---|
| Install or update the firmware | The [web flasher](https://voxel3d.nl/pages/semismart-webflasher) (Chrome or Edge, nothing to install) |
| Learn how to use the dryer | The [user manual](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/wiki) on the wiki, or the [interactive manual](https://voxel3d.nl/pages/semismart-manual) |
| Get help | [Discord](https://discord.gg/Am5hsrCZjn) |
| Report a bug or suggest an idea | [Issues](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/issues) |
| Change the firmware, make my own version, or contribute | [CONTRIBUTING.md](CONTRIBUTING.md) and the wiki page [Working on the firmware](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/wiki/Working-on-the-firmware) |
| Understand how the code is built (boards, I²C, the classic Nano build) | The wiki page [Developer notes](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/wiki/Developer-notes) |

**Gen.1 only.** The SemiSmart Gen 2 uses a different Nano pinout. Do not install this firmware on a Gen 2 dryer.

## Credits

The SemiSmart Gen.1 firmware is made by **Voxel3D** and **@RA2Storm**, with contributions from the community. Thanks to everyone who tests, reports bugs and sends improvements: see the [contributors](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/graphs/contributors).

Sharing your own version? Credit Voxel3D and @RA2Storm, as described in [LICENSE](LICENSE) and [TRADEMARKS.md](TRADEMARKS.md).

## License

Copyright (c) 2024-2026 Voxel3D and the SemiSmart Gen.1 firmware contributors.

The firmware is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE):

- **Allowed:** using it, changing it for your own use, and sharing your own version for non-commercial purposes, with credit to Voxel3D and @RA2Storm (keep the `Required Notice:` lines from [LICENSE](LICENSE) and link this repository). Owners of a SemiSmart Gen.1 dryer with boards from Voxel3D, companies included, may run it on the SemiSmart dryers they own for any purpose. On other hardware, such as a self-built dryer with other parts or with boards not made or sold by Voxel3D, only non-commercial use is allowed.
- **Not allowed without permission from Voxel3D:** selling the firmware or a changed version, or distributing it, or products that include it, for a commercial purpose.
- **Not official:** a changed version may not be called the official firmware or use the Voxel3D or SemiSmart names as its own. See [TRADEMARKS.md](TRADEMARKS.md).
- **No warranty:** the firmware controls a heater and comes as is, without any warranty. You use changed firmware at your own risk.

Parts based on other projects keep their own licenses: see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). For commercial use, contact Voxel3D via <https://voxel3d.nl>.
