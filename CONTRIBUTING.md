# Contributing to the SemiSmart Gen.1 firmware

Thanks for wanting to improve the firmware. The SemiSmart Gen.1 firmware is made by **Voxel3D** and **@RA2Storm**, with contributions from the community. This page is the short version. The full guide, with every step and command, is on the wiki: **[Working on the firmware](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/wiki/Working-on-the-firmware)**.

## Three ways to work on the firmware

| You want to... | Do this |
|---|---|
| Change a setting or two on your own dryer | Download the code, change `user_config.h`, build and upload. No GitHub needed. |
| Make and share your own version | **Fork** this repository, give your version its own build tag and name, and share it from your fork (non-commercially). |
| Fix a bug or add something for every SemiSmart user | **Fork**, make a branch, and open a **pull request** to `main` here. |

Not sure which fits, or planning something bigger? Ask on [Discord](https://discord.gg/Am5hsrCZjn) or open an issue first. It saves you work on something that can't be merged.

## Pull requests

Nobody commits directly to `main`. Every change comes in as a pull request and needs an approving review from a maintainer before it is merged. The PR template asks for everything below.

- **One topic per PR.** A bug fix and a new feature are two PRs.
- **Every board keeps working**: classic Nano, Nano R4 and Nano ESP32, with the SSD1306 and (Nano R4 / ESP32) the SH1107 display. The automatic build checks all of them on every PR.
- **The classic Nano stays below 98 % program memory** (30,105 of 30,720 bytes). It is at about 97.9 % now, so there is almost no room left. A new feature that doesn't fit goes behind a setting in `user_config.h` that is **off on the classic Nano** (on by default on the other boards, if that's what you want). Keep text in flash with `F("...")`. The automatic build fails when the classic Nano goes over 98 %.
- **Safety first.** Don't weaken the safety checks, and don't raise the limits that protect the hardware (`HEATER_MAX_DUTY_PCT`, `HEATER_OUTLET_MAX_C`, the box safety limit). If you think a limit is wrong, explain why in an issue or on Discord first.
- **Test on a real SemiSmart** and describe how: boards, displays, what you did, what you saw. A piece of the serial log helps.
- **Same style as the existing code**: plain names, a short comment that explains *why*, new settings in `user_config.h` with a default that keeps the current behaviour.
- **Tell us if users will notice the change**, so the manual on the wiki can be updated with it.

## License of your contribution

The firmware is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE): free to use, change and share for non-commercial purposes. Voxel3D ships the official firmware with the SemiSmart, so it needs to be able to use contributions in its products.

By opening a pull request, you confirm that:

1. the contribution is your own work, or you have the right to submit it; and
2. you grant Voxel3D a perpetual, worldwide, non-exclusive, royalty-free and irrevocable license to use, copy, change, distribute and sublicense your contribution, also commercially. That way Voxel3D can include it in the official firmware it ships with its products. Everyone else gets your contribution under the firmware's license, like the rest of the code.

## Credits and names

- **Your contribution:** your name stays in the commit history and in the list of [contributors](https://github.com/voxel3d-nl/SemiSmartGen.1-Code/graphs/contributors).
- **Your own version:** credit the original, *"Based on the SemiSmart Gen.1 firmware by Voxel3D and @RA2Storm"*, and keep the `Required Notice:` lines from [LICENSE](LICENSE).
- Your own version is never the *official* firmware. Give it its own build tag and name. See [TRADEMARKS.md](TRADEMARKS.md).
