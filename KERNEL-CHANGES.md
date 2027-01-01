# Kernel changes against v7.4

Everything this branch (`camellia-7.4`) adds to or changes in Linux v7.4, for the
Xiaomi Redmi Note 10 5G (camellia, MediaTek MT6833). Update this file in the same
commit as the change it describes. To list the files:

    git diff v7.4 --stat -- . ':!drivers/misc/mediatek'

Why each change was made is in the commit messages.

## Changed mainline files

These can conflict when moving to a newer kernel.

### Fixes and new features

| File | Change | Can go when |
|---|---|---|
| `drivers/gpu/drm/mediatek/mtk_dsi.c` | C-PHY support: lane rate, signal timing and blanking. Used if the PHY has `phy-type = <PHY_TYPE_CPHY>` | mainline supports C-PHY here |
| `drivers/media/i2c/ov8856.c` | Front camera sensor. New: runs from a 24 MHz clock with two data lanes, with its own PLL settings; it only knew 19.2 MHz. Fix: only setting the format changes the pixel order. Reading or trying a format, or opening the device, reset it, so streams with the order that is not the default failed to start. Fix: powers off in suspend even while streaming | upstream has the fixes and 24 MHz support |
| `drivers/usb/typec/tcpm/tcpci_mt6360.c` | Turns on the alert interrupts at the end of init, so cables are noticed | upstream has its own fix |
| `drivers/usb/musb/musb_core.c`, `musb_gadget.c`, `musb_gadget.h` | Two backports by Elvira Khabirova: no lost USB packets, no stuck endpoints | we move to v7.5, which should have them |
| `sound/soc/codecs/mt6359-accdet.c`, `mt6359-accdet.h`, `Kconfig` | Headphone jack detection, two patches. Posted by Nícolas F. R. A. Prado in March 2025 and not merged: a compatible, without which the driver never starts. Ours: measures the voltage to tell the headset's buttons apart; before, each one was play/pause | upstream has them |
| `drivers/thermal/mediatek/lvts_thermal.c` | Sets the temperature sensors up again after a sleep that made them forget it; before, they stopped reading | upstream has it |
| `drivers/usb/musb/mediatek.c` | Suspend and resume: powers the PHY down and stops the clocks, which kept the main clock on | upstream has it |

### MT6833 entries

Data for our chip in drivers that already support similar ones. Other chips
behave as before.

| File | Entry |
|---|---|
| `drivers/cpufreq/mediatek-cpufreq.c`, `cpufreq-dt-platdev.c` | CPU voltage limits, and which cpufreq driver to use |
| `drivers/devfreq/mtk-cci-devfreq.c` | Voltage limits of the bus between the CPU clusters (CCI) |
| `drivers/gpu/drm/mediatek/mtk_drm_drv.c` | Order of the display blocks |
| `drivers/gpu/drm/panfrost/panfrost_drv.c` | Mali-G57 with two power domains. Its clock and supplies are off in suspend |
| `drivers/media/i2c/dw9768.c`, `Documentation/devicetree/bindings/media/i2c/dongwoon,dw9768.yaml` | Focus motor of the rear camera, Giantec GT9764. It rests near the infinity position from the module's memory chip, not at 0 |
| `drivers/memory/mtk-smi.c` | Bus priorities of the display, camera and video blocks |
| `drivers/phy/mediatek/phy-mtk-mipi-dsi.c`, `phy-mtk-mipi-dsi.h` | Display transmitter |
| `drivers/phy/mediatek/phy-mtk-tphy.c` | USB PHY. Adds `avalid_from_mode`, because this PHY can't sense VBUS |
| `drivers/pmdomain/mediatek/mtk-pm-domains.c` | Power domains |
| `drivers/soc/mediatek/mtk-mmsys.c` | Display routing, clocks and resets |
| `drivers/soc/mediatek/mtk-pmic-wrap.c` | Registers for talking to the MT6359 PMIC |
| `drivers/thermal/mediatek/lvts_thermal.c` | Temperature sensors of the CPU, GPU, SoC, wireless and modem |
| `include/dt-bindings/thermal/mediatek,lvts-thermal.h`, `Documentation/devicetree/bindings/thermal/mediatek,lvts-thermal.yaml` | Sensor numbers and compatible for the above |
| `sound/soc/mediatek/mt8192/mt8192-afe-pcm.c` | Audio. 32-bit memory interfaces and the audio reset become per-chip data, as MT6833 uses neither. Switches off in suspend even with a stream open, as its clocks kept the main clock on, and restores where each buffer ends |

### Build files

One or a few lines each, to build the new files below.

- `arch/arm64/boot/dts/mediatek/Makefile`
- `drivers/misc/Kconfig`, `Makefile`
- `drivers/phy/mediatek/Makefile`
- `sound/soc/mediatek/mt8192/Makefile`, `sound/soc/mediatek/Kconfig`
- `Kconfig` and `Makefile` in `drivers/clk/mediatek`, `drivers/gpu/drm/panel`,
  `drivers/iio/accel`, `drivers/input/touchscreen`, `drivers/pinctrl/mediatek`,
  `drivers/power/supply`, `drivers/video/backlight` and `sound/soc/codecs`

## New files

### Device tree and config

| File | Purpose |
|---|---|
| `arch/arm64/boot/dts/mediatek/mt6833.dtsi` | The MT6833 chip |
| `arch/arm64/boot/dts/mediatek/mt6833-xiaomi-camellia.dts` | The phone: what is connected, supplies, pins, reserved memory |
| `arch/arm64/configs/camellia_deepin_defconfig` | Base config. The main repo's `nura/kernel.config` adds to it |
| `include/dt-bindings/clock/mediatek,mt6833-clk.h` | Clock numbers |
| `include/dt-bindings/memory/mediatek,mt6833-memory-port.h` | IOMMU port numbers |
| `include/dt-bindings/pinctrl/mediatek,mt6833-pinfunc.h` | Pin functions |
| `include/dt-bindings/power/mediatek,mt6833-power.h` | Power domain numbers |

### Chip

| File | Purpose |
|---|---|
| `drivers/clk/mediatek/clk-mt6833-apmixed.c` | PLLs |
| `drivers/clk/mediatek/clk-mt6833-topckgen.c` | Main clock muxes and dividers |
| `drivers/clk/mediatek/clk-mt6833-infra.c` | Bus and peripheral clocks |
| `drivers/clk/mediatek/clk-mt6833-audsys.c` | Audio clocks |
| `drivers/clk/mediatek/clk-mt6833-imp_iic_wrap.c` | I2C clocks |
| `drivers/clk/mediatek/clk-mt6833-mcu.c` | CPU and CCI clock switches |
| `drivers/clk/mediatek/clk-mt6833-mfgcfg.c` | GPU clock |
| `drivers/clk/mediatek/clk-mt6833-mm.c` | Display clocks |
| `drivers/clk/mediatek/clk-mt6833-cam.c` | Camera clocks |
| `drivers/clk/mediatek/clk-mt6833-venc.c` | Video encoder clocks |
| `drivers/clk/mediatek/clk-mt6833-img.c` | Image processor clocks |
| `drivers/pinctrl/mediatek/pinctrl-mt6833.c`, `pinctrl-mtk-mt6833.h` | Pins |
| `drivers/pmdomain/mediatek/mt6833-pm-domains.h` | Power domains: audio, wireless, GPU, display, camera, image processor, video encoder, modem. Nothing uses the modem, so it goes off after boot |
| `drivers/soc/mediatek/mtk-mt6833-mcupm.c` | Whole-chip sleep. Starts the firmware that switches the CPU block off in suspend, so that the main clock and the memory sleep too, and lets the MT6359 supplies go into low-power mode with them, as stock does. Warns after a sleep that left the main clock on, and names what blocked it |
| `drivers/soc/mediatek/mt6833-mmsys.h` | Display routing table |
| `drivers/phy/mediatek/phy-mtk-mipi-dsi-mt6833.c` | Display transmitter, C-PHY only |
| `drivers/phy/mediatek/phy-mtk-mipi-csi-mt6833.c` | Camera receiver PHY |
| `drivers/media/platform/mediatek/isp6s/mtk_seninf.c` | Camera receivers and the muxes behind them |
| `drivers/media/platform/mediatek/isp6s/mtk_camsv.c` | CAMSV unit, writes the rear sensor's pixels for phase detection to memory |
| `drivers/media/platform/mediatek/isp6s/mtk_raw.c`, `mtk_raw_regs.h` | First stage of the image processor, raw pictures in full and scaled, corrections, lens shading, removal of outlier pixels, statistics, a small brightness map for the tone curve |
| `drivers/media/platform/mediatek/isp6s/mtk_dip.c`, `mtk_dip_regs.h` | Second stage of the image processor, raw to NV12 through the command engine, with black level, lens shading, white balance, color matrix, gamma, two tone curves, sharpening and noise reduction, also with the previous picture. Separate nodes for preview and photos |
| `drivers/media/platform/mediatek/isp6s/mtk_dip_strips.c`, `.h` | Cuts pictures into strips and writes their tables |
| `drivers/media/platform/mediatek/venc/mtk_venc.c`, `mtk_venc_regs.h` | H.264 video encoder, up to 1920x1920, without firmware |
| `drivers/media/platform/mediatek/venc/mtk_venc_h264.c`, `.h` | Writes the stream headers |
| `drivers/media/platform/mediatek/venc/mtk_venc_rc.c`, `.h` | Picks the quality of each picture for a wanted bitrate |
| `include/uapi/linux/media/mediatek/mt6833-isp.h` | Raw formats, settings and statistics of the image processor, for programs |

The clock drivers are by Akari Tsuyukusa and the pin driver by evilMyQueen, both
from the [MT6833-Mainline](https://github.com/MT6833-Mainline/linux-mt6833) tree.

### Phone

| File | Purpose |
|---|---|
| `drivers/gpu/drm/panel/panel-tianma-ft8722.c` | Screen, 1080x2400 at 60 and 90 Hz |
| `drivers/input/touchscreen/ft8722.c` | Touch and double tap to wake. Loads the chip's firmware at each start, and again when the screen turns on or off. The double tap also wakes the phone from suspend |
| `drivers/video/backlight/ktd3137-camellia.c` | Backlight |
| `drivers/iio/accel/icm40607.c` | Accelerometer, off in suspend |
| `drivers/power/supply/mt6359-fuel-gauge.c` | Battery level |
| `drivers/power/supply/sleep-current.c` | Temporary test module: charge used in each sleep. Loaded by hand |
| `drivers/media/i2c/ov48b.c` | Rear camera sensor, 4000x3000 at 30 fps. Takes its correction tables from the module's memory chip |
| `drivers/regulator/wl2866d-regulator.c` | Camera supply chip, Willsemi WL2866D |
| `sound/soc/codecs/fs1815.c` | Speaker amplifier |
| `sound/soc/mediatek/mt8192/mt6833-mt6359.c` | Sound card, with the headphone jack |

### Vendor Wi-Fi and Bluetooth

`drivers/misc/mediatek/connectivity/` is MediaTek's driver from a Samsung Galaxy
A22 5G release, adapted to newer kernels. It is most of the added code, and
should be replaced one day.

| Folder | Purpose |
|---|---|
| `common/` | Starts the wireless chip and loads its firmware |
| `btif/` | Link to the chip for Bluetooth and control |
| `bt/` | Bluetooth |
| `wlan/` | Wi-Fi |
| `compat/` | Stand-ins for vendor kernel headers |
| `firmware/`, `tools/` | Settings and start-up scripts |

`A22X-CHANGES.md` there lists the earlier changes to it. Since then, Wi-Fi goes
quiet before a suspend. Otherwise it could keep waking the chip, which then never
slept. It stops the driver's monitor, waits for scans to end and hands over to
its firmware (`suspend_fw_own`, now on by default).
