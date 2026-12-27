"""Hardware-Firmware Bidirectional Pinmux, AF/DMA Conflict Validator & Git-Apply Patch Engine.

Supports bidirectional synchronization and datasheet-grounded validation across:
1. STM32CubeMX `.ioc` (`Mcu.*`, `<PIN>.*` including escaped pin keys, `SH.*`, and `Dma.*` requests)
2. Linux / Zephyr DeviceTree `.dts` / `.dtsi` (Rockchip `<bank RK_Pxx func &pcfg>`, STM32
   `STM32_PINMUX('B', 8, AF4)`, generic `pins = "..."; function = "...";`, and `*-gpios = <...>`)
3. ESP-IDF / Embedded C/C++ `pins.h` / `board_pins.h` (`#define`, `static const`, `constexpr`)
"""

from __future__ import annotations

import bisect
from collections import defaultdict
from dataclasses import asdict, dataclass, field
import difflib
from pathlib import Path
import re
from typing import Any

from .datasheet_ingest import McuDatasheetProfile, ingest_mcu_datasheet

__all__ = [
    "FirmwareDmaBinding", "FirmwarePinBinding", "FirmwarePinmuxSpec",
    "PinmuxValidationFinding", "PinmuxValidationReport",
    "build_hardware_remap_constraints_from_firmware", "canonicalize_pin_name",
    "parse_firmware_pinmux", "sync_firmware_pinmux", "validate_pinmux_and_dma",
]


# --- 1. Core Dataclasses ---
@dataclass
class FirmwarePinBinding:
    signal: str
    pin: str
    raw_pin: str = ""
    label: str = ""
    peripheral_signal: str = ""
    af: str = ""
    mode: str = ""
    node_name: str = ""
    locked: bool = False
    line_start: int = 0
    line_end: int = 0
    span: tuple[int, int] = (0, 0)
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {**asdict(self), "span": list(self.span)}


@dataclass
class FirmwareDmaBinding:
    request: str
    controller_stream: str
    channel: str = ""
    index: str = "0"
    direction: str = ""
    priority: str = ""
    line_number: int = 0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class FirmwarePinmuxSpec:
    format_kind: str  # "stm32_ioc" | "devicetree_dts" | "c_header"
    source_path: str = ""
    mcu_name: str = ""
    mcu_family: str = ""
    mcu_package: str = ""
    bindings: list[FirmwarePinBinding] = field(default_factory=list)
    dma_bindings: list[FirmwareDmaBinding] = field(default_factory=list)
    locked_pins: set[str] = field(default_factory=set)
    signal_to_pin: dict[str, str] = field(default_factory=dict)
    raw_metadata: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "format_kind": self.format_kind, "source_path": self.source_path,
            "mcu_name": self.mcu_name, "mcu_family": self.mcu_family, "mcu_package": self.mcu_package,
            "bindings": [b.to_dict() for b in self.bindings], "dma_bindings": [d.to_dict() for d in self.dma_bindings],
            "locked_pins": sorted(self.locked_pins), "signal_to_pin": dict(self.signal_to_pin),
            "raw_metadata": dict(self.raw_metadata),
        }


@dataclass
class PinmuxValidationFinding:
    code: str
    severity: str
    signal: str
    pin: str
    message: str
    suggestions: list[str] = field(default_factory=list)
    auto_fixable: bool = False
    suggested_dma_stream: str = ""
    suggested_dma_channel: str = ""
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PinmuxValidationReport:
    mcu_name: str
    mcu_family: str
    valid: bool
    findings: list[PinmuxValidationFinding] = field(default_factory=list)
    dma_resolutions: list[dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "mcu_name": self.mcu_name, "mcu_family": self.mcu_family, "valid": self.valid,
            "finding_count": len(self.findings),
            "critical_count": sum(1 for f in self.findings if f.severity == "CRITICAL"),
            "findings": [f.to_dict() for f in self.findings], "dma_resolutions": list(self.dma_resolutions),
        }


def _af_err(sig: str, pin: str, msg: str, sugg: list[str] | None = None, metrics: dict[str, Any] | None = None) -> PinmuxValidationFinding:
    return PinmuxValidationFinding("FW_PIN_AF_INCOMPATIBLE", "CRITICAL", sig, pin, msg, list(sugg or []), metrics=dict(metrics or {}))

def _dma_err(
    sig: str, pin: str, msg: str, sugg: list[str] | None = None, *,
    auto_fixable: bool = False, stream: str = "", channel: str = "", metrics: dict[str, Any] | None = None,
) -> PinmuxValidationFinding:
    return PinmuxValidationFinding(
        "FW_DMA_CHANNEL_CONFLICT", "CRITICAL", sig, pin, msg, list(sugg or []),
        auto_fixable=auto_fixable, suggested_dma_stream=stream, suggested_dma_channel=channel, metrics=dict(metrics or {}),
    )


# --- 2. Deterministic Hardware AF & DMA Reference Tables ---
def _parse_af_spec(spec_text: str) -> dict[str, dict[str, str]]:
    out: dict[str, dict[str, str]] = {}
    for item in re.split(r"[|\n]+", spec_text.strip()):
        if ":" in (tok := item.strip()):
            sig, rhs = tok.split(":", 1)
            out[sig.strip()] = {p.strip(): af.strip() for pair in rhs.split(",") if "=" in pair for p, af in [pair.split("=", 1)]}
    return out

def _parse_f1_dma_spec(spec_text: str) -> dict[str, str]:
    return {req.strip(): ch.strip() for ln in spec_text.strip().splitlines() if ":" in ln for ch, rhs in [ln.split(":", 1)] for req in rhs.split(",")}

def _parse_f4_dma_spec(spec_text: str) -> dict[str, tuple[tuple[str, str], ...]]:
    out: dict[str, tuple[tuple[str, str], ...]] = {}
    for item in re.split(r"[|\n]+", spec_text.strip()):
        if ":" in (tok := item.strip()):
            req, rhs = tok.split(":", 1)
            out[req.strip()] = tuple((f"DMA{s.strip()[1]}_Stream{s.strip()[3]}", f"DMA_CHANNEL_{c.strip()}") for pair in rhs.split(",") for s, c in [pair.strip().split("=", 1)])
    return out

# STM32F1 Fixed Non-Muxed DMA Mapping (RM0008 Table 78 & Table 79)
_STM32F1_DMA_REQ_TO_CH: dict[str, str] = _parse_f1_dma_spec("""
DMA1_Channel1: ADC1,TIM2_CH3,TIM4_CH1
DMA1_Channel2: SPI1_RX,USART3_TX,TIM1_CH1,TIM2_UP,TIM3_CH3
DMA1_Channel3: SPI1_TX,USART3_RX,TIM1_CH2,TIM3_CH4,TIM3_UP
DMA1_Channel4: SPI2_RX,I2S2_RX,USART1_TX,I2C2_TX,TIM1_CH4,TIM1_TRIG,TIM1_COM,TIM4_CH2
DMA1_Channel5: SPI2_TX,I2S2_TX,USART1_RX,I2C2_RX,TIM1_UP,TIM2_CH1,TIM4_CH3
DMA1_Channel6: USART2_RX,I2C1_TX,TIM1_CH3,TIM3_CH1,TIM3_TRIG
DMA1_Channel7: USART2_TX,I2C1_RX,TIM2_CH2,TIM2_CH4,TIM4_UP
DMA2_Channel1: SPI3_RX,I2S3_RX,TIM5_CH4,TIM5_TRIG,TIM8_CH3,TIM8_UP
DMA2_Channel2: SPI3_TX,I2S3_TX,TIM5_CH3,TIM5_UP,TIM8_CH4,TIM8_TRIG
DMA2_Channel3: UART4_RX,TIM6_UP,DAC_CH1,DAC1,TIM8_CH1
DMA2_Channel4: SDIO,SDIO_RX,SDIO_TX,TIM5_CH2,TIM7_UP,DAC_CH2,DAC2
DMA2_Channel5: ADC3,UART4_TX,TIM5_CH1,TIM8_CH2
""")

# STM32F4 Exact RM0090 Table 42 (DMA1) & Table 43 (DMA2) Request Mapping
_STM32F4_DMA_TABLE: dict[str, tuple[tuple[str, str], ...]] = _parse_f4_dma_spec("""
SPI3_RX:D1S0=0,D1S2=0 | SPI3_TX:D1S5=0,D1S7=0 | SPI2_RX:D1S3=0 | SPI2_TX:D1S4=0 | I2S2_RX:D1S3=0 | I2S2_TX:D1S4=0
I2S3_RX:D1S0=0,D1S2=0 | I2S3_TX:D1S5=0,D1S7=0 | I2S3_EXT_RX:D1S2=2,D1S0=3 | I2S2_EXT_RX:D1S3=3 | I2S2_EXT_TX:D1S4=2 | I2S3_EXT_TX:D1S5=2
I2C1_RX:D1S0=1,D1S5=1 | I2C1_TX:D1S6=1,D1S7=1 | I2C2_RX:D1S2=7,D1S3=7 | I2C2_TX:D1S7=7 | I2C3_RX:D1S2=3 | I2C3_TX:D1S4=3
USART2_RX:D1S5=4 | USART2_TX:D1S6=4 | USART3_RX:D1S1=4 | USART3_TX:D1S3=4,D1S4=7 | UART4_RX:D1S2=4 | UART4_TX:D1S4=4
UART5_RX:D1S0=4 | UART5_TX:D1S7=4 | DAC1:D1S5=7 | DAC_CH1:D1S5=7 | DAC2:D1S6=7 | DAC_CH2:D1S6=7
TIM2_CH1:D1S5=3 | TIM2_CH2:D1S6=3 | TIM2_CH3:D1S1=3 | TIM2_CH4:D1S6=3,D1S7=3 | TIM2_UP:D1S1=3,D1S7=3
TIM3_CH1:D1S4=5 | TIM3_CH2:D1S5=5 | TIM3_CH3:D1S7=5 | TIM3_CH4:D1S2=5 | TIM3_UP:D1S2=5 | TIM3_TRIG:D1S4=5
TIM4_CH1:D1S0=2 | TIM4_CH2:D1S3=2 | TIM4_CH3:D1S7=2 | TIM4_UP:D1S6=2 | TIM6_UP:D1S1=7 | TIM7_UP:D1S2=1,D1S4=1
TIM5_CH1:D1S2=6 | TIM5_CH2:D1S4=6 | TIM5_CH3:D1S0=6 | TIM5_CH4:D1S1=6,D1S3=6 | TIM5_UP:D1S0=6,D1S6=6 | TIM5_TRIG:D1S1=6,D1S3=6
ADC1:D2S0=0,D2S4=0 | ADC2:D2S2=1,D2S3=1 | ADC3:D2S0=2,D2S1=2 | DCMI:D2S1=1,D2S7=1 | SDIO:D2S3=4,D2S6=4 | SDIO_RX:D2S3=4,D2S6=4 | SDIO_TX:D2S6=4,D2S3=4
SPI1_RX:D2S0=3,D2S2=3 | SPI1_TX:D2S3=3,D2S5=3 | SPI4_RX:D2S0=4,D2S3=5 | SPI4_TX:D2S1=4,D2S4=5
USART1_RX:D2S2=4,D2S5=4 | USART1_TX:D2S7=4 | USART6_RX:D2S1=5,D2S2=5 | USART6_TX:D2S6=5,D2S7=5
TIM1_TRIG:D2S0=6,D2S4=6 | TIM1_CH1:D2S1=6,D2S3=6,D2S6=0 | TIM1_CH2:D2S2=6,D2S6=0 | TIM1_CH3:D2S6=6,D2S6=0 | TIM1_CH4:D2S4=6 | TIM1_COM:D2S4=6 | TIM1_UP:D2S5=6
TIM8_UP:D2S1=7 | TIM8_CH1:D2S2=7,D2S2=0 | TIM8_CH2:D2S3=7,D2S2=0 | TIM8_CH3:D2S4=7,D2S2=0 | TIM8_CH4:D2S7=7 | TIM8_TRIG:D2S7=7 | TIM8_COM:D2S7=7
""")

# STM32F405/F407 AF Table (DS8626 Table 9) + F411 overlay (DS10314 Table 9)
_STM32F4_SIG_PINS: dict[str, dict[str, str]] = _parse_af_spec("""
I2C1_SCL:PB6=AF4,PB8=AF4 | I2C1_SDA:PB7=AF4,PB9=AF4 | I2C1_SMBA:PB5=AF4 | I2C2_SCL:PB10=AF4,PF1=AF4,PH4=AF4 | I2C2_SDA:PB11=AF4,PF0=AF4,PH5=AF4
I2C3_SCL:PA8=AF4,PH7=AF4 | I2C3_SDA:PC9=AF4,PH8=AF4 | SPI1_NSS:PA4=AF5,PA15=AF5 | SPI1_SCK:PA5=AF5,PB3=AF5 | SPI1_MISO:PA6=AF5,PB4=AF5 | SPI1_MOSI:PA7=AF5,PB5=AF5
SPI2_NSS:PB9=AF5,PB12=AF5,PI0=AF5 | SPI2_SCK:PB10=AF5,PB13=AF5,PC7=AF5,PD3=AF5,PI1=AF5 | SPI2_MISO:PB14=AF5,PC2=AF5,PI2=AF5 | SPI2_MOSI:PB15=AF5,PC3=AF5,PI3=AF5
I2S2_WS:PB9=AF5,PB12=AF5,PI0=AF5 | I2S2_CK:PB10=AF5,PB13=AF5,PC7=AF5,PD3=AF5,PI1=AF5 | I2S2_SD:PB15=AF5,PC3=AF5,PI3=AF5 | I2S2_MCK:PC6=AF5
SPI3_NSS:PA4=AF6,PA15=AF6 | SPI3_SCK:PB3=AF6,PC10=AF6 | SPI3_MISO:PB4=AF6,PC11=AF6 | SPI3_MOSI:PB5=AF6,PC12=AF6
I2S3_WS:PA4=AF6,PA15=AF6 | I2S3_CK:PB3=AF6,PC10=AF6 | I2S3_SD:PB5=AF6,PC12=AF6 | I2S3_MCK:PC7=AF6
SPI4_NSS:PE4=AF5,PE11=AF5 | SPI4_SCK:PE2=AF5,PE12=AF5 | SPI4_MISO:PE5=AF5,PE13=AF5 | SPI4_MOSI:PE6=AF5,PE14=AF5
USART1_TX:PA9=AF7,PB6=AF7 | USART1_RX:PA10=AF7,PB7=AF7 | USART1_CK:PA8=AF7 | USART1_CTS:PA11=AF7 | USART1_RTS:PA12=AF7
USART2_CTS:PA0=AF7,PD3=AF7 | USART2_RTS:PA1=AF7,PD4=AF7 | USART2_TX:PA2=AF7,PD5=AF7 | USART2_RX:PA3=AF7,PD6=AF7 | USART2_CK:PA4=AF7,PD7=AF7
USART3_TX:PB10=AF7,PC10=AF7,PD8=AF7 | USART3_RX:PB11=AF7,PC11=AF7,PD9=AF7 | USART3_CK:PB12=AF7,PC12=AF7,PD10=AF7 | USART3_CTS:PB13=AF7,PD11=AF7 | USART3_RTS:PB14=AF7,PD12=AF7
UART4_TX:PA0=AF8,PC10=AF8 | UART4_RX:PA1=AF8,PC11=AF8 | UART5_TX:PC12=AF8 | UART5_RX:PD2=AF8 | USART6_TX:PC6=AF8,PG14=AF8 | USART6_RX:PC7=AF8,PG9=AF8
CAN1_RX:PA11=AF9,PB8=AF9,PD0=AF9,PI9=AF9 | CAN1_TX:PA12=AF9,PB9=AF9,PD1=AF9,PH13=AF9 | CAN2_RX:PB5=AF9,PB12=AF9 | CAN2_TX:PB6=AF9,PB13=AF9
USB_DM:PA11=AF10 | USB_DP:PA12=AF10 | DAC_OUT1:PA4=ANALOG | DAC_OUT2:PA5=ANALOG
TIM1_CH1:PA8=AF1,PE9=AF1 | TIM1_CH2:PA9=AF1,PE11=AF1 | TIM1_CH3:PA10=AF1,PE13=AF1 | TIM1_CH4:PA11=AF1,PE14=AF1
TIM1_CH1N:PA7=AF1,PB13=AF1,PE8=AF1 | TIM1_CH2N:PB0=AF1,PB14=AF1,PE10=AF1 | TIM1_CH3N:PB1=AF1,PB15=AF1,PE12=AF1
TIM2_CH1:PA0=AF1,PA5=AF1,PA15=AF1 | TIM2_CH2:PA1=AF1,PB3=AF1 | TIM2_CH3:PA2=AF1,PB10=AF1 | TIM2_CH4:PA3=AF1,PB11=AF1
TIM3_CH1:PA6=AF2,PB4=AF2,PC6=AF2 | TIM3_CH2:PA7=AF2,PB5=AF2,PC7=AF2 | TIM3_CH3:PB0=AF2,PC8=AF2 | TIM3_CH4:PB1=AF2,PC9=AF2
TIM4_CH1:PB6=AF2,PD12=AF2 | TIM4_CH2:PB7=AF2,PD13=AF2 | TIM4_CH3:PB8=AF2,PD14=AF2 | TIM4_CH4:PB9=AF2,PD15=AF2
TIM5_CH1:PA0=AF2 | TIM5_CH2:PA1=AF2 | TIM5_CH3:PA2=AF2 | TIM5_CH4:PA3=AF2 | TIM8_CH1:PC6=AF3 | TIM8_CH2:PC7=AF3 | TIM8_CH3:PC8=AF3 | TIM8_CH4:PC9=AF3
SDIO_D0:PC8=AF12 | SDIO_D1:PC9=AF12 | SDIO_D2:PC10=AF12 | SDIO_D3:PC11=AF12 | SDIO_D4:PB8=AF12 | SDIO_D5:PB9=AF12 | SDIO_D6:PC6=AF12 | SDIO_D7:PC7=AF12 | SDIO_CK:PC12=AF12 | SDIO_CMD:PD2=AF12
SYS_JTMS-SWDIO:PA13=AF0 | SYS_JTCK-SWCLK:PA14=AF0 | SYS_JTDI:PA15=AF0 | SYS_JTDO-SWO:PB3=AF0 | SYS_JTRST:PB4=AF0
RCC_OSC_IN:PH0=OSC,PD0=OSC | RCC_OSC_OUT:PH1=OSC,PD1=OSC | RCC_OSC32_IN:PC14=OSC32 | RCC_OSC32_OUT:PC15=OSC32
""")

_STM32F411_SIG_PINS: dict[str, dict[str, str]] = {k: dict(v) for k, v in _STM32F4_SIG_PINS.items()}
_STM32F411_SIG_PINS.update(_parse_af_spec("""
I2C2_SDA:PB11=AF4,PB3=AF9,PB9=AF9 | I2C3_SDA:PC9=AF4,PB4=AF9,PB8=AF9
SPI3_MOSI:PB5=AF6,PC12=AF6,PD6=AF5 | I2S3_SD:PB5=AF6,PC12=AF6,PD6=AF5
USART1_TX:PA9=AF7,PB6=AF7,PA15=AF7 | USART1_RX:PA10=AF7,PB7=AF7,PB3=AF7
USART6_TX:PC6=AF8,PA11=AF8 | USART6_RX:PC7=AF8,PA12=AF8
"""))

# STM32F103 Independent AF/Remap Table (DS5319 / RM0008 — no Ports H/I, no F4 AFx numbers)
_STM32F1_SIG_PINS: dict[str, dict[str, str]] = _parse_af_spec("""
I2C1_SCL:PB6=DEFAULT,PB8=REMAP | I2C1_SDA:PB7=DEFAULT,PB9=REMAP | I2C1_SMBA:PB5=DEFAULT | I2C2_SCL:PB10=DEFAULT | I2C2_SDA:PB11=DEFAULT
SPI1_NSS:PA4=DEFAULT,PA15=REMAP | SPI1_SCK:PA5=DEFAULT,PB3=REMAP | SPI1_MISO:PA6=DEFAULT,PB4=REMAP | SPI1_MOSI:PA7=DEFAULT,PB5=REMAP
SPI2_NSS:PB12=DEFAULT | SPI2_SCK:PB13=DEFAULT | SPI2_MISO:PB14=DEFAULT | SPI2_MOSI:PB15=DEFAULT
I2S2_WS:PB12=DEFAULT | I2S2_CK:PB13=DEFAULT | I2S2_SD:PB15=DEFAULT | I2S2_MCK:PC6=DEFAULT
SPI3_NSS:PA15=DEFAULT,PA4=REMAP | SPI3_SCK:PB3=DEFAULT,PC10=REMAP | SPI3_MISO:PB4=DEFAULT,PC11=REMAP | SPI3_MOSI:PB5=DEFAULT,PC12=REMAP
I2S3_WS:PA15=DEFAULT,PA4=REMAP | I2S3_CK:PB3=DEFAULT,PC10=REMAP | I2S3_SD:PB5=DEFAULT,PC12=REMAP | I2S3_MCK:PC7=DEFAULT
USART1_TX:PA9=DEFAULT,PB6=REMAP | USART1_RX:PA10=DEFAULT,PB7=REMAP | USART1_CK:PA8=DEFAULT | USART1_CTS:PA11=DEFAULT | USART1_RTS:PA12=DEFAULT
USART2_CTS:PA0=DEFAULT,PD3=REMAP | USART2_RTS:PA1=DEFAULT,PD4=REMAP | USART2_TX:PA2=DEFAULT,PD5=REMAP | USART2_RX:PA3=DEFAULT,PD6=REMAP | USART2_CK:PA4=DEFAULT,PD7=REMAP
USART3_TX:PB10=DEFAULT,PC10=REMAP,PD8=REMAP | USART3_RX:PB11=DEFAULT,PC11=REMAP,PD9=REMAP | USART3_CK:PB12=DEFAULT,PC12=REMAP,PD10=REMAP | USART3_CTS:PB13=DEFAULT,PD11=REMAP | USART3_RTS:PB14=DEFAULT,PD12=REMAP
UART4_TX:PC10=DEFAULT | UART4_RX:PC11=DEFAULT | UART5_TX:PC12=DEFAULT | UART5_RX:PD2=DEFAULT
CAN1_RX:PA11=DEFAULT,PB8=REMAP,PD0=REMAP | CAN1_TX:PA12=DEFAULT,PB9=REMAP,PD1=REMAP
USB_DM:PA11=DEFAULT | USB_DP:PA12=DEFAULT | DAC_OUT1:PA4=ANALOG | DAC_OUT2:PA5=ANALOG
TIM1_CH1:PA8=DEFAULT,PE9=REMAP | TIM1_CH2:PA9=DEFAULT,PE11=REMAP | TIM1_CH3:PA10=DEFAULT,PE13=REMAP | TIM1_CH4:PA11=DEFAULT,PE14=REMAP
TIM1_CH1N:PB13=DEFAULT,PA7=REMAP,PE8=REMAP | TIM1_CH2N:PB14=DEFAULT,PB0=REMAP,PE10=REMAP | TIM1_CH3N:PB15=DEFAULT,PB1=REMAP,PE12=REMAP
TIM2_CH1:PA0=DEFAULT,PA15=REMAP | TIM2_CH2:PA1=DEFAULT,PB3=REMAP | TIM2_CH3:PA2=DEFAULT,PB10=REMAP | TIM2_CH4:PA3=DEFAULT,PB11=REMAP
TIM3_CH1:PA6=DEFAULT,PB4=REMAP,PC6=REMAP | TIM3_CH2:PA7=DEFAULT,PB5=REMAP,PC7=REMAP | TIM3_CH3:PB0=DEFAULT,PC8=REMAP | TIM3_CH4:PB1=DEFAULT,PC9=REMAP
TIM4_CH1:PB6=DEFAULT,PD12=REMAP | TIM4_CH2:PB7=DEFAULT,PD13=REMAP | TIM4_CH3:PB8=DEFAULT,PD14=REMAP | TIM4_CH4:PB9=DEFAULT,PD15=REMAP
TIM5_CH1:PA0=DEFAULT | TIM5_CH2:PA1=DEFAULT | TIM5_CH3:PA2=DEFAULT | TIM5_CH4:PA3=DEFAULT
TIM8_CH1:PC6=DEFAULT | TIM8_CH2:PC7=DEFAULT | TIM8_CH3:PC8=DEFAULT | TIM8_CH4:PC9=DEFAULT
SDIO_D0:PC8=DEFAULT | SDIO_D1:PC9=DEFAULT | SDIO_D2:PC10=DEFAULT | SDIO_D3:PC11=DEFAULT | SDIO_D4:PB8=DEFAULT | SDIO_D5:PB9=DEFAULT | SDIO_D6:PC6=DEFAULT | SDIO_D7:PC7=DEFAULT | SDIO_CK:PC12=DEFAULT | SDIO_CMD:PD2=DEFAULT
SYS_JTMS-SWDIO:PA13=DEFAULT | SYS_JTCK-SWCLK:PA14=DEFAULT | SYS_JTDI:PA15=DEFAULT | SYS_JTDO-SWO:PB3=DEFAULT | SYS_JTRST:PB4=DEFAULT
RCC_OSC_IN:PD0=OSC | RCC_OSC_OUT:PD1=OSC | RCC_OSC32_IN:PC14=OSC32 | RCC_OSC32_OUT:PC15=OSC32
""")

# STM32G4 Independent AF Table (DS12589 Table 13 — accurate TIM1=AF6/AF2, TIM8=AF4, UART4/5=AF5, USB=ANALOG)
_STM32G4_SIG_PINS: dict[str, dict[str, str]] = _parse_af_spec("""
I2C1_SCL:PA13=AF4,PA15=AF4,PB8=AF4 | I2C1_SDA:PA14=AF4,PB7=AF4,PB9=AF4 | I2C1_SMBA:PB5=AF4
I2C2_SCL:PA9=AF4,PC4=AF4,PF6=AF4 | I2C2_SDA:PA8=AF4,PF0=AF4 | I2C3_SCL:PA8=AF2,PC8=AF8 | I2C3_SDA:PB5=AF8,PC9=AF8,PC11=AF8
SPI1_NSS:PA4=AF5,PA15=AF5 | SPI1_SCK:PA5=AF5,PB3=AF5 | SPI1_MISO:PA6=AF5,PB4=AF5 | SPI1_MOSI:PA7=AF5,PB5=AF5
SPI2_NSS:PB12=AF5,PF0=AF5 | SPI2_SCK:PB13=AF5,PF1=AF5,PF9=AF5,PF10=AF5 | SPI2_MISO:PA10=AF5,PB14=AF5 | SPI2_MOSI:PA11=AF5,PB15=AF5
SPI3_NSS:PA4=AF6,PA15=AF6 | SPI3_SCK:PB3=AF6,PC10=AF6 | SPI3_MISO:PB4=AF6,PC11=AF6 | SPI3_MOSI:PB5=AF6,PC12=AF6
USART1_TX:PA9=AF7,PB6=AF7,PC4=AF7 | USART1_RX:PA10=AF7,PB7=AF7,PC5=AF7 | USART1_CK:PA8=AF7 | USART1_CTS:PA11=AF7 | USART1_RTS:PA12=AF7
USART2_CTS:PA0=AF7,PD3=AF7 | USART2_RTS:PA1=AF7,PD4=AF7 | USART2_TX:PA2=AF7,PA14=AF7,PB3=AF7,PD5=AF7 | USART2_RX:PA3=AF7,PA15=AF7,PB4=AF7,PD6=AF7 | USART2_CK:PA4=AF7,PB5=AF7,PD7=AF7
USART3_TX:PB9=AF7,PB10=AF7,PC10=AF7,PD8=AF7 | USART3_RX:PB8=AF7,PB11=AF7,PC11=AF7,PD9=AF7,PE15=AF7 | USART3_CK:PB12=AF7,PC12=AF7,PD10=AF7 | USART3_CTS:PA13=AF7,PB13=AF7,PD11=AF7 | USART3_RTS:PB14=AF7,PD12=AF7
UART4_TX:PC10=AF5 | UART4_RX:PC11=AF5 | UART5_TX:PC12=AF5 | UART5_RX:PD2=AF5
FDCAN1_RX:PA11=AF9,PB8=AF9,PD0=AF9 | FDCAN1_TX:PA12=AF9,PB9=AF9,PD1=AF9 | CAN1_RX:PA11=AF9,PB8=AF9,PD0=AF9 | CAN1_TX:PA12=AF9,PB9=AF9,PD1=AF9
USB_DM:PA11=ANALOG | USB_DP:PA12=ANALOG | DAC_OUT1:PA4=ANALOG | DAC_OUT2:PA5=ANALOG
TIM1_CH1:PA8=AF6,PC0=AF2,PE9=AF2 | TIM1_CH2:PA9=AF6,PC1=AF2,PE11=AF2 | TIM1_CH3:PA10=AF6,PC2=AF2,PE13=AF2 | TIM1_CH4:PA11=AF11,PC3=AF2,PE14=AF2
TIM1_CH1N:PA7=AF6,PA11=AF6,PB13=AF6,PC13=AF4,PE8=AF2 | TIM1_CH2N:PA12=AF6,PB0=AF6,PB14=AF6,PE10=AF2 | TIM1_CH3N:PB1=AF6,PB9=AF12,PB15=AF4,PE12=AF2
TIM2_CH1:PA0=AF1,PA5=AF1,PA15=AF1,PD3=AF2 | TIM2_CH2:PA1=AF1,PB3=AF1,PD4=AF2 | TIM2_CH3:PA2=AF1,PA9=AF10,PB10=AF1,PD7=AF2 | TIM2_CH4:PA3=AF1,PA10=AF10,PB11=AF1,PD6=AF2
TIM3_CH1:PA6=AF2,PB4=AF2,PC6=AF2,PE2=AF2 | TIM3_CH2:PA4=AF2,PA7=AF2,PB5=AF2,PC7=AF2,PE3=AF2 | TIM3_CH3:PB0=AF2,PC8=AF2,PE4=AF2 | TIM3_CH4:PB1=AF2,PB7=AF10,PC9=AF2,PE5=AF2
TIM4_CH1:PA11=AF10,PB6=AF2,PD12=AF2 | TIM4_CH2:PA12=AF10,PB7=AF2,PD13=AF2 | TIM4_CH3:PA13=AF10,PB8=AF2,PD14=AF2 | TIM4_CH4:PB9=AF2,PD15=AF2
TIM8_CH1:PA15=AF2,PB6=AF5,PC6=AF4 | TIM8_CH2:PA14=AF5,PB8=AF10,PC7=AF4 | TIM8_CH3:PB9=AF10,PC8=AF4 | TIM8_CH4:PC9=AF4,PD1=AF4
SYS_JTMS-SWDIO:PA13=AF0 | SYS_JTCK-SWCLK:PA14=AF0 | SYS_JTDI:PA15=AF0 | SYS_JTDO-SWO:PB3=AF0 | SYS_JTRST:PB4=AF0
RCC_OSC_IN:PF0=OSC | RCC_OSC_OUT:PF1=OSC | RCC_OSC32_IN:PC14=OSC32 | RCC_OSC32_OUT:PC15=OSC32
""")

# STM32H7 Independent AF Table (DS12556 — USART6=AF7, SPI3_MOSI PB5=AF7, I2C4, no F411 PB3/PB9 I2C2_SDA)
_STM32H7_SIG_PINS: dict[str, dict[str, str]] = {k: dict(v) for k, v in _STM32F4_SIG_PINS.items()}
_STM32H7_SIG_PINS.update(_parse_af_spec("""
I2C4_SCL:PB6=AF6,PB8=AF6,PD12=AF4,PF14=AF4,PH11=AF4 | I2C4_SDA:PB7=AF6,PB9=AF6,PD13=AF4,PF15=AF4,PH12=AF4
USART1_TX:PA9=AF7,PB6=AF7,PB14=AF4 | USART1_RX:PA10=AF7,PB7=AF7,PB15=AF4
USART6_TX:PC6=AF7,PG14=AF7 | USART6_RX:PC7=AF7,PG9=AF7
SPI1_NSS:PA4=AF5,PA15=AF5,PG10=AF5 | SPI1_SCK:PA5=AF5,PB3=AF5,PG11=AF5 | SPI1_MISO:PA6=AF5,PB4=AF5,PG9=AF5 | SPI1_MOSI:PA7=AF5,PB5=AF5,PD7=AF5
SPI3_MOSI:PB5=AF7,PB2=AF7,PC12=AF6,PD6=AF5 | I2S3_SD:PB5=AF7,PB2=AF7,PC12=AF6,PD6=AF5
"""))

_STM32F1_F4_ADC_CH_PIN: dict[int, str] = {i: f"PA{i}" for i in range(8)} | {8: "PB0", 9: "PB1"} | {10 + i: f"PC{i}" for i in range(6)}
_STM32_ADC_PINS_BY_FAM: dict[str, set[str]] = {
    "STM32F1": set(_STM32F1_F4_ADC_CH_PIN.values()) | {f"PF{i}" for i in range(6, 11)},
    "STM32F4": set(_STM32F1_F4_ADC_CH_PIN.values()) | {f"PF{i}" for i in range(3, 11)},
    "STM32G4": {"PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1", "PB2", "PB11", "PB12", "PB14", "PB15", "PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "PF0", "PF1"},
    "STM32H7": set(_STM32F1_F4_ADC_CH_PIN.values()) | {f"PF{i}" for i in range(3, 15)},
}

_RK3566_PERIPH_PINS: dict[str, dict[str, str]] = _parse_af_spec("""
I2C0:GPIO0_B1=1,GPIO0_B2=1 | I2C0_SCL:GPIO0_B1=1 | I2C0_SDA:GPIO0_B2=1 | I2C1:GPIO0_B3=1,GPIO0_B4=1 | I2C1_SCL:GPIO0_B3=1 | I2C1_SDA:GPIO0_B4=1
I2C2:GPIO0_B5=1,GPIO0_B6=1,GPIO4_B5=1,GPIO4_B4=1 | I2C2_SCL:GPIO0_B5=1,GPIO4_B5=1 | I2C2_SDA:GPIO0_B6=1,GPIO4_B4=1
I2C3:GPIO1_A1=1,GPIO1_A0=1,GPIO3_B5=4,GPIO3_B6=4 | I2C3_SCL:GPIO1_A1=1,GPIO3_B5=4 | I2C3_SDA:GPIO1_A0=1,GPIO3_B6=4
I2C4:GPIO4_B3=1,GPIO4_B2=1,GPIO2_B2=2,GPIO2_B1=2 | I2C4_SCL:GPIO4_B3=1,GPIO2_B2=2 | I2C4_SDA:GPIO4_B2=1,GPIO2_B1=2
I2C5:GPIO3_B3=4,GPIO3_B4=4,GPIO4_D0=2,GPIO4_C7=2 | I2C5_SCL:GPIO3_B3=4,GPIO4_D0=2 | I2C5_SDA:GPIO3_B4=4,GPIO4_C7=2
UART1:GPIO2_B4=2,GPIO2_B3=2,GPIO3_D6=4,GPIO3_D7=4 | UART2:GPIO0_D1=1,GPIO0_D0=1,GPIO1_D5=2,GPIO1_D6=2 | UART3:GPIO1_A1=2,GPIO1_A0=2,GPIO3_B7=4,GPIO3_C0=4 | UART4:GPIO1_A6=2,GPIO1_A4=2,GPIO3_B2=4,GPIO3_B1=4
SPI0:GPIO0_B5=2,GPIO0_B6=2,GPIO0_C5=2,GPIO0_C6=2,GPIO2_D3=3,GPIO2_D1=3,GPIO2_D0=3,GPIO2_D2=3 | SPI1:GPIO2_B5=3,GPIO2_B7=3,GPIO2_B6=3,GPIO2_C0=3,GPIO3_C3=3,GPIO3_C1=3,GPIO3_C2=3,GPIO3_A1=3,GPIO1_A4=3
SPI2:GPIO2_C1=4,GPIO2_C2=4,GPIO2_C3=4,GPIO2_C4=4,GPIO3_A0=3,GPIO2_D7=3,GPIO2_D6=3,GPIO2_D5=3 | SPI3:GPIO4_B3=4,GPIO4_B2=4,GPIO4_B0=4,GPIO4_A6=4,GPIO4_C2=2,GPIO4_C3=2,GPIO4_C5=2,GPIO4_C6=2
I2S1:GPIO1_A2=1,GPIO1_A3=1,GPIO1_A4=1,GPIO1_A7=1,GPIO1_B3=1
""")


# --- 3. MCU Family & Canonical Pin/Signal Helpers ---
def _extract_stm32_port_token(pin_name: str) -> str | None:
    m = re.search(r"(?:^|[^A-Z0-9])(P[A-K](?:1[0-5]|[0-9]))(?=$|[^A-Z0-9])", pin_name.strip().upper())
    return m.group(1) if m else None

def _extract_gpio_index(pin_name: str) -> int | None:
    u = pin_name.strip().upper()
    if m_num := re.match(r"^GPIO_NUM_(\d{1,3})$", u):
        return int(m_num.group(1))
    if m := re.search(r"(?:^|/|_|[^A-Z0-9])G?P?IO_?(\d{1,2})(?:\b|/|_|[^0-9])", u):
        return int(m.group(1))
    m2 = re.match(r"^(?:GPIO|IO)_?(\d{1,2})$", u)
    return int(m2.group(1)) if m2 else None

def _infer_mcu_family(mcu_name: str) -> str:
    u = mcu_name.strip().upper().replace("_", "-")
    for tok in ("STM32F1", "STM32F4", "STM32G4", "STM32H7", "ESP32-S3", "ESP32-C3", "RK3588", "RK3568", "RK3566"):
        if tok in u or tok.replace("-", "") in u:
            return tok
    if m_st := re.search(r"STM32([A-Z][0-9])", u):
        return f"STM32{m_st.group(1)}"
    return "ESP32" if "ESP32" in u else ("RK3566" if ("RK35" in u or "ROCKCHIP" in u) else "")


def canonicalize_pin_name(raw_pin: str, mcu_family: str = "") -> str:
    """Normalize physical pin tokens (`PA13\\ (JTMS-SWDIO)`, `GPIO_NUM_18`, `1 RK_PA4`, `PIN_PB6`) to canonical form."""
    s = raw_pin.strip().replace("\\ ", " ").replace("\\:", ":")
    if not s:
        return ""
    u, fam = s.upper().strip("()\"'"), mcu_family.upper()
    if m_rk := re.match(r"^(?:GPIO(\d)_([A-Z])(\d)|(\d)\s+RK_P([A-Z])(\d))$", u.replace("-", "_")):
        b, g, i = (m_rk.group(1), m_rk.group(2), m_rk.group(3)) if m_rk.group(1) else (m_rk.group(4), m_rk.group(5), m_rk.group(6))
        return f"GPIO{b}_{g}{i}"
    if (m_rk3 := re.match(r"^(\d)\s+(\d{1,2})$", u)) and 0 <= int(m_rk3.group(1)) <= 4 and 0 <= int(m_rk3.group(2)) < 32:
        off = int(m_rk3.group(2))
        return f"GPIO{m_rk3.group(1)}_{chr(ord('A') + (off // 8))}{off % 8}"
    if m_p := re.match(r"^PIN_P?([A-K])(1[0-5]|[0-9])$", u):
        return f"P{m_p.group(1)}{m_p.group(2)}"
    if st_port := _extract_stm32_port_token(u):
        return st_port
    if m_gn := re.match(r"^(?:GPIO_NUM_|GPIO_?|IO_?)(\d{1,3})$", u):
        return f"GPIO{int(m_gn.group(1))}"
    return (f"GPIO{int(u)}" if "ESP32" in fam else u) if u.isdigit() else u


def _normalize_logical_signal(macro_or_prop: str) -> str:
    s = re.sub(r"^k(?=[A-Z])", "", macro_or_prop.strip())
    s = re.sub(r"([a-z0-9])([A-Z][a-z])", r"\1_\2", re.sub(r"([a-z])([A-Z])", r"\1_\2", s))
    u = s.upper().replace("-", "_")
    for pfx in ("CONFIG_PIN_", "BOARD_PIN_", "GPIO_PIN_", "PIN_", "PAD_", "IO_"):
        if u.startswith(pfx) and len(u) > len(pfx):
            u = u[len(pfx):]
            break
    for sfx in ("_GPIO_PIN", "_GPIOS", "_GPIO", "_PIN", "_PAD", "_IO"):
        if u.endswith(sfx) and len(u) > len(sfx):
            u = u[: -len(sfx)]
            break
    return u or macro_or_prop.strip()

def _canonicalize_hw_peripheral_signal(sig: str) -> str:
    u = sig.strip().upper().replace("-", "_")
    u = u[2:] if (u.startswith("S_") and len(u) > 2) else u
    u = re.sub(r"^(SPI\d+)_CLK$", r"\1_SCK", re.sub(r"^(SPI\d+)_CSN?$", r"\1_NSS", re.sub(r"^(I2S\d+)_(?:BCLK|SCK)$", r"\1_CK", u)))
    aliases = {
        "CAN_RX": "CAN1_RX", "FDCAN1_RX": "CAN1_RX", "CAN_TX": "CAN1_TX", "FDCAN1_TX": "CAN1_TX",
        "USB_OTG_FS_DM": "USB_DM", "USB_D_": "USB_DM", "USBDM": "USB_DM", "USB_OTG_FS_DP": "USB_DP", "USBDP": "USB_DP",
        "DAC1_OUT1": "DAC_OUT1", "DAC_CH1": "DAC_OUT1", "DAC1_OUT2": "DAC_OUT2", "DAC_CH2": "DAC_OUT2",
    }
    m_sd = re.match(r"^SDMMC1_(CK|CMD|D[0-7])$", u)
    return aliases.get(u, f"SDIO_{m_sd.group(1)}" if m_sd else u)

def _canonicalize_dma_stream(raw_inst: str) -> str:
    s, u = raw_inst.strip(), raw_inst.strip().upper().replace(" ", "")
    if m := re.match(r"^DMA(\d+)_?STREAM_?(\d+)$", u):
        return f"DMA{m.group(1)}_Stream{m.group(2)}"
    if m := re.match(r"^DMA(\d+)_?(?:CHANNEL|CH)_?(\d+)$", u):
        return f"DMA{m.group(1)}_Channel{m.group(2)}"
    if m := re.match(r"^BDMA_?(?:CHANNEL|CH)_?(\d+)$", u):
        return f"BDMA_Channel{m.group(1)}"
    m = re.match(r"^GDMA_?(?:CHANNEL|CH)_?(\d+)(?:_(TX|RX))?$", u)
    return (f"GDMA_Channel{m.group(1)}" + (f"_{m.group(2)}" if m.group(2) else "")) if m else s

def _canonicalize_dma_channel(raw_ch: str) -> str:
    u = raw_ch.strip().upper().replace(" ", "")
    m = re.match(r"^(?:DMA_?CH(?:ANNEL)?_?)?(\d+)$", u)
    return f"DMA_CHANNEL_{int(m.group(1))}" if m else raw_ch.strip()

def _detect_format(text: str, source_path: str, format_hint: str) -> str:
    h, suf = format_hint.strip().lower(), (Path(source_path).suffix.lower() if source_path else "")
    if h in ("stm32_ioc", "ioc") or suf == ".ioc":
        return "stm32_ioc"
    if h in ("devicetree_dts", "dts", "dtsi", "overlay", "devicetree") or suf in (".dts", ".dtsi", ".overlay"):
        return "devicetree_dts"
    if h in ("c_header", "h", "hpp", "header") or suf in (".h", ".hpp", ".hh", ".c", ".cpp"):
        return "c_header"
    if re.search(r"(?m)^(?:Mcu\.(?:Family|Name|PinsNb)|File\.Version|ProjectManager\.|P[A-K](?:1[0-5]|[0-9])[^=\r\n]*\.Signal)=", text):
        return "stm32_ioc"
    if re.search(r"(?m)^\s*/dts-v1/\s*;|rockchip,pins\s*=|STM32_PINMUX\s*\(|[a-z0-9_,-]+-gpios\s*=\s*<", text):
        return "devicetree_dts"
    if re.search(r"(?m)^\s*#\s*define\s+\w+|constexpr\s+gpio_num_t", text):
        return "c_header"
    raise ValueError("Unable to detect firmware pinmux format; expected .ioc, .dts/.dtsi, or C/C++ pins.h.")

def _load_source_text(source: str | Path) -> tuple[str, str]:
    if isinstance(source, Path):
        if not source.is_file():
            raise FileNotFoundError(f"Firmware pinmux file not found: {source}")
        return source.read_bytes().decode("utf-8", errors="replace").lstrip("\ufeff"), str(source)
    s = str(source)
    if "\n" not in s and "\r" not in s and len(s) <= 512:
        p = Path(s)
        if p.is_file():
            return p.read_bytes().decode("utf-8", errors="replace").lstrip("\ufeff"), str(p)
        if p.suffix.lower() in (".ioc", ".dts", ".dtsi", ".overlay", ".h", ".hpp") and not any(ch in s for ch in ("=", "{", ";", "#")):
            raise FileNotFoundError(f"Firmware pinmux file not found: {s}")
    return s.lstrip("\ufeff"), ""


# --- 4. Multi-Format Parsers (`.ioc`, `.dts`/`.dtsi`, `pins.h`) ---
_IOC_KV_RE = re.compile(r"^((?:\\.|[^=])+?)=(.*)$")
_IOC_NON_PIN_PREFIXES = frozenset({"Mcu", "Dma", "NVIC", "ProjectManager", "PCC", "RCC", "SH", "File", "CAD", "GPIO", "SYS", "FREERTOS", "FATFS"})
_COMMENT_OR_STR_RE = re.compile(r'"(?:\\.|[^"\\])*"|//[^\r\n]*|/\*[\s\S]*?\*/')

def _unescape_ioc(s: str) -> str:
    return re.sub(r"\\(.)", r"\1", s)

def _escape_ioc_pin_key(s: str) -> str:
    return s.replace(" ", "\\ ")

def _is_ioc_physical_pin_key(raw_key_prefix: str) -> bool:
    if raw_key_prefix in _IOC_NON_PIN_PREFIXES or raw_key_prefix.startswith("VP_"):
        return False
    unesc = _unescape_ioc(raw_key_prefix)
    return _extract_stm32_port_token(unesc) is not None or unesc.upper() in ("BOOT0", "BOOT1", "NRST")

def _mask_comments_preserve_offsets(text: str) -> str:
    return _COMMENT_OR_STR_RE.sub(lambda m: m.group(0) if m.group(0).startswith('"') else re.sub(r"[^\r\n]", " ", m.group(0)), text)

def _parse_stm32_ioc(text: str, source_path: str, target_mcu: str) -> FirmwarePinmuxSpec:
    meta: dict[str, str] = {}
    mcu_pins_list: dict[int, str] = {}
    sh_map: dict[str, tuple[str, str]] = {}
    pin_props: dict[str, dict[str, Any]] = {}
    pin_lines: dict[str, list[int]] = defaultdict(list)
    pin_signal_span: dict[str, tuple[int, int]] = {}
    dma_reqs_by_idx: dict[int, str] = {}
    dma_blocks: dict[tuple[str, str], dict[str, Any]] = {}

    offset = 0
    for line_no, raw_ln in enumerate(text.splitlines(keepends=True), start=1):
        ln_body, line_start_off = raw_ln.rstrip("\r\n"), offset
        offset += len(raw_ln)
        if not ln_body or ln_body.lstrip().startswith("#") or not (m := _IOC_KV_RE.match(ln_body)):
            continue
        raw_k, raw_v = m.group(1), m.group(2)
        val = _unescape_ioc(raw_v.strip())
        if raw_k in ("Mcu.Family", "Mcu.Name", "Mcu.UserName", "Mcu.Package", "Mcu.PinsNb"):
            meta[raw_k] = val
        elif m_mp := re.match(r"^Mcu\.Pin(\d+)$", raw_k):
            mcu_pins_list[int(m_mp.group(1))] = raw_v.strip()
        elif m_sh := re.match(r"^SH\.([^.]+)\.\d+$", raw_k):
            parts = [p.strip() for p in val.split(",", 1)]
            sh_map[m_sh.group(1)] = (parts[0], parts[1] if len(parts) > 1 else "")
        elif m_dr := re.match(r"^Dma\.Request(\d+)$", raw_k):
            dma_reqs_by_idx[int(m_dr.group(1))] = val.upper()
        elif m_db := re.match(r"^Dma\.([^.]+)\.(\d+)\.([A-Za-z0-9_]+)$", raw_k):
            dma_blocks.setdefault((m_db.group(1).upper(), m_db.group(2)), {"line_number": line_no})[m_db.group(3)] = val
        elif "." in raw_k:
            p_raw, prop = raw_k.split(".", 1)
            if _is_ioc_physical_pin_key(p_raw):
                pin_props.setdefault(p_raw, {})[prop] = val
                pin_lines[p_raw].append(line_no)
                if prop == "Signal":
                    pin_signal_span[p_raw] = (line_start_off, line_start_off + len(ln_body))

    mcu_family, mcu_name, mcu_user = meta.get("Mcu.Family", ""), meta.get("Mcu.Name", ""), meta.get("Mcu.UserName", "")
    eff_mcu = target_mcu.strip() or mcu_user or mcu_name
    eff_fam = _infer_mcu_family(eff_mcu) or _infer_mcu_family(mcu_family) or mcu_family.upper()
    bindings: list[FirmwarePinBinding] = []
    locked_pins: set[str] = set()
    signal_to_pin: dict[str, str] = {}

    for p_raw, props in pin_props.items():
        canon_pin = canonicalize_pin_name(_unescape_ioc(p_raw), eff_fam)
        raw_sig, label = str(props.get("Signal") or "").strip(), str(props.get("GPIO_Label") or "").strip()
        resolved_sig, sh_mode = sh_map.get(raw_sig, (raw_sig, ""))
        is_locked = str(props.get("Locked") or "").strip().lower() == "true"
        if is_locked and canon_pin:
            locked_pins.add(canon_pin)
        if not raw_sig and not label:
            continue
        primary_sig, ln_list = (resolved_sig or label), pin_lines.get(p_raw, [0])
        bindings.append(FirmwarePinBinding(
            primary_sig, canon_pin, p_raw, label, resolved_sig, "", str(props.get("Mode") or sh_mode or "").strip(),
            "", is_locked, min(ln_list), max(ln_list), pin_signal_span.get(p_raw, (0, 0)),
            {k: v for k, v in props.items() if k not in ("Signal", "GPIO_Label", "Mode", "Locked")},
        ))
        for k_sig in (primary_sig, label):
            if k_sig:
                signal_to_pin[k_sig] = canon_pin

    dma_bindings: list[FirmwareDmaBinding] = []
    seen_dma: set[str] = set()
    for (req_n, idx_s), blk in sorted(dma_blocks.items(), key=lambda kv: (int(kv[0][1]), kv[0][0])):
        seen_dma.add(req_n)
        inst = _canonicalize_dma_stream(str(blk.get("Instance") or "")) or (_STM32F1_DMA_REQ_TO_CH.get(req_n, "") if eff_fam == "STM32F1" else "")
        dma_bindings.append(FirmwareDmaBinding(
            req_n, inst, _canonicalize_dma_channel(str(blk.get("Channel") or "")), idx_s,
            str(blk.get("Direction") or ""), str(blk.get("Priority") or ""), int(blk.get("line_number") or 0),
        ))
    for idx_i, req_n in sorted(dma_reqs_by_idx.items()):
        if req_n not in seen_dma:
            dma_bindings.append(FirmwareDmaBinding(req_n, _STM32F1_DMA_REQ_TO_CH.get(req_n, "") if eff_fam == "STM32F1" else "", index=str(idx_i)))

    pins_nb_s = meta.get("Mcu.PinsNb", "0")
    return FirmwarePinmuxSpec(
        "stm32_ioc", source_path, eff_mcu, eff_fam, meta.get("Mcu.Package", ""), bindings, dma_bindings, locked_pins, signal_to_pin,
        {"mcu_name": mcu_name, "mcu_user_name": mcu_user, "pins_nb": int(pins_nb_s) if pins_nb_s.isdigit() else 0, "mcu_pins": {str(k): _unescape_ioc(v) for k, v in sorted(mcu_pins_list.items())}},
    )

_DTS_GENERIC_SUBNODES = frozenset({
    "pins", "pins0", "pins1", "pins2", "pins3",
    "group", "group0", "group1", "group2",
    "mux", "mux0", "mux1", "config", "pinctrl",
})


def _build_dts_offset_index(masked: str) -> tuple[list[int], list[tuple[int, int, str, str]]]:
    """Build 1-based line-offset table and (open_off, close_off, node_name, node_path) spans."""
    line_starts = [0] + [m.end() for m in re.finditer(r"\n", masked)]
    stack: list[tuple[int, str, str]] = []
    node_spans: list[tuple[int, int, str, str]] = []
    header_buf: list[str] = []
    in_str = False
    esc = False

    for i, ch in enumerate(masked):
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
            header_buf.append(ch)
            continue
        if ch == '"':
            in_str = True
            header_buf.append(ch)
        elif ch == "{":
            raw_hdr = "".join(header_buf).strip()
            last_ln = raw_hdr.splitlines()[-1].strip() if raw_hdr else ""
            if ":" in last_ln:
                lhs, rhs = [p.strip() for p in last_ln.split(":", 1)]
                chosen = lhs if re.match(r"^[A-Za-z_][A-Za-z0-9_,-]*$", lhs) else (rhs or lhs)
            else:
                chosen = last_ln
            clean_name = chosen.lstrip("&").split("@")[0].strip() or "/"
            parent_path = stack[-1][2] if stack else ""
            full_path = clean_name if not parent_path or parent_path == "/" else f"{parent_path}/{clean_name}"
            stack.append((i, clean_name, full_path))
            header_buf.clear()
        elif ch == "}":
            if stack:
                s_off, n_name, f_path = stack.pop()
                node_spans.append((s_off, i, n_name, f_path))
            header_buf.clear()
        elif ch == ";":
            header_buf.clear()
        else:
            header_buf.append(ch)
    return line_starts, node_spans


def _enclosing_dts_node(
    pos: int, node_spans: list[tuple[int, int, str, str]]
) -> tuple[str, str, int, int]:
    best: tuple[int, int, str, str] | None = None
    for s_off, e_off, n_name, f_path in node_spans:
        if s_off <= pos <= e_off:
            if best is None or (e_off - s_off) < (best[1] - best[0]):
                best = (s_off, e_off, n_name, f_path)
    if best is None:
        return "", "", 0, 0
    s_off, e_off, n_name, f_path = best
    parts = [p for p in f_path.split("/") if p and p != "/"]
    eff_name = n_name
    if eff_name.lower() in _DTS_GENERIC_SUBNODES:
        for anc in reversed(parts):
            if anc.lower() not in _DTS_GENERIC_SUBNODES:
                eff_name = anc
                break
    return eff_name, f_path, s_off, e_off


def _stm32_af_table_for_family(eff_fam: str, eff_mcu: str = "") -> dict[str, dict[str, str]]:
    if eff_fam == "STM32F4" and "F411" in eff_mcu.upper():
        return _STM32F411_SIG_PINS
    return {
        "STM32F1": _STM32F1_SIG_PINS,
        "STM32F4": _STM32F4_SIG_PINS,
        "STM32G4": _STM32G4_SIG_PINS,
        "STM32H7": _STM32H7_SIG_PINS,
    }.get(eff_fam, {})


def _infer_dts_mcu(masked: str, target_mcu: str) -> tuple[str, str]:
    if target_mcu.strip():
        return target_mcu.strip(), _infer_mcu_family(target_mcu)
    for m_c in re.finditer(r'\bcompatible\s*=\s*([^;]+);', masked):
        rhs_u = m_c.group(1).upper()
        for pat, mcu_val in (
            (r"ROCKCHIP,(RK35(?:66|68|88)[A-Z0-9-]*)", ""),
            (r"ST,(STM32[A-Z][0-9][A-Z0-9]*)", ""),
            (r"ESPRESSIF,(ESP32[-_]?S3[A-Z0-9-]*)", "ESP32-S3"),
            (r"ESPRESSIF,(ESP32[-_]?C3[A-Z0-9-]*)", "ESP32-C3"),
            (r"ESPRESSIF,(ESP32)\b", "ESP32"),
        ):
            if m_id := re.search(pat, rhs_u):
                found = mcu_val or m_id.group(1).replace("_", "-")
                return found, _infer_mcu_family(found)
    if re.search(r"\bRK_P[A-D][0-7]\b|rockchip,pins\b", masked):
        return "RK3566", "RK3566"
    if re.search(r"\bSTM32_PINMUX\s*\(", masked):
        return "STM32F4", "STM32F4"
    return "", ""


def _infer_dts_periph_and_signal(
    node_name: str,
    node_path: str,
    func_hint: str,
    pin: str,
    af: str,
    idx_in_node: int,
    eff_fam: str,
) -> tuple[str, str]:
    ctx = f"{func_hint} {node_name} {node_path}".strip()
    ctx_u = ctx.upper().replace("-", "_")
    if af in ("0", "GPIO") or "RK_FUNC_GPIO" in af.upper():
        base = _normalize_logical_signal(node_name or "GPIO")
        return (base if idx_in_node == 0 else f"{base}_{idx_in_node}"), "GPIO"

    m_per = re.search(r"\b(I2C\d+|SPI\d+|I2S\d+|USART\d+|UART\d+|CAN\d+|FDCAN\d+|SDMMC\d+|SDIO|TIM\d+|ADC\d+|USB(?:_OTG_FS)?)", ctx_u)
    base_per = m_per.group(1) if m_per else ""
    if base_per.startswith("FDCAN"):
        base_per = f"CAN{base_per[5:] or '1'}"
    elif base_per.startswith("SDMMC"):
        base_per = "SDIO"

    role = ""
    for r_pat, r_std in (
        (r"(?:^|_)(SCL)(?:$|_|M\d)", "SCL"),
        (r"(?:^|_)(SDA)(?:$|_|M\d)", "SDA"),
        (r"(?:^|_)(MOSI)(?:$|_|M\d)", "MOSI"),
        (r"(?:^|_)(MISO)(?:$|_|M\d)", "MISO"),
        (r"(?:^|_)(SCK|SCLK|CLK)(?:$|_|M\d)", "SCK"),
        (r"(?:^|_)(NSS|CSN?\d*)(?:$|_|M\d)", "NSS"),
        (r"(?:^|_)(TXD?|TX)(?:$|_|M\d)", "TX"),
        (r"(?:^|_)(RXD?|RX)(?:$|_|M\d)", "RX"),
        (r"(?:^|_)(CTS)(?:$|_|M\d)", "CTS"),
        (r"(?:^|_)(RTS)(?:$|_|M\d)", "RTS"),
    ):
        if re.search(r_pat, node_name.upper().replace("-", "_")):
            role = r_std
            break

    if eff_fam.startswith("STM32"):
        fam_tbl = _stm32_af_table_for_family(eff_fam)
        st_base = f"USART{base_per[4:]}" if base_per in ("UART1", "UART2", "UART3", "UART6") else base_per
        if st_base and role:
            cand = _canonicalize_hw_peripheral_signal(f"{st_base}_{role}")
            if cand in fam_tbl:
                return cand, cand
        if st_base:
            prefix = f"{st_base}_"
            af_u = af.upper()
            exact_af_matches = [
                s for s, pmap in fam_tbl.items()
                if s.startswith(prefix) and pin in pmap and (not af_u.startswith("AF") or pmap[pin].upper() == af_u)
            ]
            if len(exact_af_matches) == 1:
                return exact_af_matches[0], exact_af_matches[0]
            pin_matches = [s for s, pmap in fam_tbl.items() if s.startswith(prefix) and pin in pmap]
            if len(pin_matches) == 1:
                return pin_matches[0], pin_matches[0]
            ordered_roles = (
                ("SCL", "SDA") if st_base.startswith("I2C")
                else ("TX", "RX", "CTS", "RTS") if st_base.startswith(("USART", "UART"))
                else ("RX", "TX") if st_base.startswith("CAN")
                else ("SCK", "MISO", "MOSI", "NSS") if st_base.startswith("SPI")
                else ()
            )
            if idx_in_node < len(ordered_roles):
                cand = f"{st_base}_{ordered_roles[idx_in_node]}"
                if cand in fam_tbl:
                    return cand, cand

    if eff_fam in ("RK3566", "RK3568") and base_per:
        if base_per.startswith("I2C"):
            for sub in (f"{base_per}_SCL", f"{base_per}_SDA"):
                if pin in _RK3566_PERIPH_PINS.get(sub, {}):
                    return sub, sub
            if role in ("SCL", "SDA"):
                sub = f"{base_per}_{role}"
                return sub, sub
            if idx_in_node in (0, 1):
                sub = f"{base_per}_{'SCL' if idx_in_node == 0 else 'SDA'}"
                return sub, (sub if sub in _RK3566_PERIPH_PINS else base_per)
        if base_per in _RK3566_PERIPH_PINS:
            sig_lbl = f"{base_per}_{role}" if role else (base_per if idx_in_node == 0 else f"{base_per}_PIN{idx_in_node}")
            return sig_lbl, base_per

    if base_per:
        sig_out = f"{base_per}_{role}" if role else (base_per if idx_in_node == 0 else f"{base_per}_PIN{idx_in_node}")
        return sig_out, (f"{base_per}_{role}" if role else base_per)

    fallback = _normalize_logical_signal(func_hint or node_name or "PIN")
    return (fallback if idx_in_node == 0 else f"{fallback}_{idx_in_node}"), fallback


def _canonicalize_dts_gpio_phandle(ctrl: str, pin_tok: str, eff_fam: str) -> str:
    c_clean = ctrl.strip().lstrip("&")
    p_clean = pin_tok.strip().upper()
    if p_clean.startswith("RK_P") and (m_b := re.search(r"(\d+)$", c_clean)):
        return canonicalize_pin_name(f"{m_b.group(1)} {p_clean}", eff_fam)
    if (m_st := re.match(r"^(?:gpio|port|pio)_?([a-k])$", c_clean, re.IGNORECASE)) and p_clean.isdigit():
        return f"P{m_st.group(1).upper()}{int(p_clean)}"
    if "RK35" in eff_fam and (m_rk := re.match(r"^gpio(\d)$", c_clean, re.IGNORECASE)) and p_clean.isdigit():
        return canonicalize_pin_name(f"{m_rk.group(1)} {p_clean}", eff_fam)
    if p_clean.isdigit():
        num = int(p_clean)
        if "ESP32" in eff_fam and c_clean.lower() == "gpio1":
            return f"GPIO{32 + num}"
        return f"GPIO{num}"
    return canonicalize_pin_name(p_clean, eff_fam)


def _parse_devicetree_dts(text: str, source_path: str, target_mcu: str) -> FirmwarePinmuxSpec:
    masked = _mask_comments_preserve_offsets(text)
    line_starts, node_spans = _build_dts_offset_index(masked)
    eff_mcu, eff_fam = _infer_dts_mcu(masked, target_mcu)

    def _line_of(off: int) -> int:
        return max(1, bisect.bisect_right(line_starts, off))

    bindings: list[FirmwarePinBinding] = []
    node_pin_counts: dict[int, int] = defaultdict(int)
    node_func_cache: dict[tuple[int, int], str] = {}
    for s_off, e_off, _, _ in node_spans:
        blk = masked[s_off:e_off + 1]
        if m_fn := re.search(r'\bfunction\s*=\s*"([^"]+)"\s*;', blk):
            node_func_cache[(s_off, e_off)] = m_fn.group(1).strip()

    # 1) Rockchip `<bank RK_Pxx func &pcfg...>` tuples
    rk_re = re.compile(r"<\s*(\d)\s+(RK_P[A-D][0-7])\s+([A-Za-z0-9_]+)(?:\s+(&[A-Za-z0-9_,-]+))?\s*>")
    for m in rk_re.finditer(masked):
        bank_s, rk_pin, raw_fn, pcfg = m.group(1), m.group(2), m.group(3), (m.group(4) or "")
        fn_norm = "0" if raw_fn.upper() == "RK_FUNC_GPIO" else re.sub(r"^RK_FUNC_(\d+)$", r"\1", raw_fn.upper())
        node_name, node_path, n_s, n_e = _enclosing_dts_node(m.start(), node_spans)
        idx_in = node_pin_counts[n_s]
        node_pin_counts[n_s] += 1
        canon_pin = canonicalize_pin_name(f"{bank_s} {rk_pin}", eff_fam or "RK3566")
        if not eff_fam:
            eff_fam = "RK3566"
        sig, per_sig = _infer_dts_periph_and_signal(
            node_name, node_path, node_func_cache.get((n_s, n_e), ""), canon_pin, fn_norm, idx_in, eff_fam
        )
        bindings.append(FirmwarePinBinding(
            signal=sig, pin=canon_pin, raw_pin=f"{bank_s} {rk_pin}", label=node_name,
            peripheral_signal=per_sig, af=fn_norm, mode="GPIO" if fn_norm == "0" else "AF",
            node_name=node_name, locked=False, line_start=_line_of(m.start()), line_end=_line_of(m.end()),
            span=(m.start(), m.end()),
            extra={
                "dts_kind": "rockchip_pin", "node_path": node_path, "pcfg": pcfg,
                "bank_pin_span": (m.start(1), m.end(2)), "func_span": (m.start(3), m.end(3)), "raw_func": raw_fn,
            },
        ))

    # 2) STM32 `STM32_PINMUX('B', 8, AF4)` / `STM32_PINMUX('A', 9, ANALOG)`
    st_re = re.compile(r"\bSTM32_PINMUX\s*\(\s*('?[A-K]'?)\s*,\s*(1[0-5]|[0-9])\s*,\s*([A-Za-z0-9_]+)\s*\)")
    for m in st_re.finditer(masked):
        port_tok, num_s, af_raw = m.group(1), m.group(2), m.group(3)
        port_ch = port_tok.strip("'").upper()
        canon_pin = f"P{port_ch}{int(num_s)}"
        af_norm = f"AF{af_raw}" if af_raw.isdigit() else af_raw.upper()
        if not eff_fam:
            eff_fam = "STM32F4"
        node_name, node_path, n_s, n_e = _enclosing_dts_node(m.start(), node_spans)
        idx_in = node_pin_counts[n_s]
        node_pin_counts[n_s] += 1
        sig, per_sig = _infer_dts_periph_and_signal(
            node_name, node_path, node_func_cache.get((n_s, n_e), ""), canon_pin, af_norm, idx_in, eff_fam
        )
        bindings.append(FirmwarePinBinding(
            signal=sig, pin=canon_pin, raw_pin=text[m.start():m.end()], label=node_name,
            peripheral_signal=per_sig, af=af_norm, mode="ANALOG" if af_norm == "ANALOG" else "AF",
            node_name=node_name, locked=False, line_start=_line_of(m.start()), line_end=_line_of(m.end()),
            span=(m.start(), m.end()),
            extra={
                "dts_kind": "stm32_pinmux", "node_path": node_path, "quoted_port": port_tok.startswith("'"),
                "port_span": (m.start(1), m.end(1)), "num_span": (m.start(2), m.end(2)), "af_span": (m.start(3), m.end(3)),
            },
        ))

    # 3) Generic pinctrl `pins = "PB8", "PB9";` + sibling `function = "i2c1";`
    pins_prop_re = re.compile(r"(?<![A-Za-z0-9_,-])pins\s*=\s*([^;]+);")
    for m_p in pins_prop_re.finditer(masked):
        rhs_text, rhs_off = m_p.group(1), m_p.start(1)
        if "<" in rhs_text:
            continue
        node_name, node_path, n_s, n_e = _enclosing_dts_node(m_p.start(), node_spans)
        fn_val = node_func_cache.get((n_s, n_e), "")
        for m_q in re.finditer(r'"([^"]+)"', rhs_text):
            raw_p = m_q.group(1).strip()
            inner_s, inner_e = rhs_off + m_q.start(1), rhs_off + m_q.end(1)
            canon_pin = canonicalize_pin_name(raw_p, eff_fam)
            if not eff_fam and _extract_stm32_port_token(canon_pin):
                eff_fam = "STM32F4"
            idx_in = node_pin_counts[n_s]
            node_pin_counts[n_s] += 1
            sig, per_sig = _infer_dts_periph_and_signal(
                node_name, node_path, fn_val, canon_pin, fn_val, idx_in, eff_fam
            )
            bindings.append(FirmwarePinBinding(
                signal=sig, pin=canon_pin, raw_pin=raw_p, label=node_name,
                peripheral_signal=per_sig, af=fn_val, mode="AF" if fn_val else "",
                node_name=node_name, locked=False, line_start=_line_of(inner_s), line_end=_line_of(inner_e),
                span=(inner_s, inner_e),
                extra={"dts_kind": "generic_pins", "node_path": node_path, "inner_span": (inner_s, inner_e), "function": fn_val},
            ))

    # 4) GPIO property bindings `<prop>-gpios = <&gpio... pin flags>;`, `<prop>-gpio = <...>;`, and `gpios = <&gpio...>;`
    gpio_prop_re = re.compile(r"(?<![A-Za-z0-9_,-])([A-Za-z0-9_,-]+-gpios?|gpios)\s*=\s*(<[^;]+>)\s*;")
    phandle_re = re.compile(r"<\s*&([A-Za-z0-9_]+)\s+([A-Za-z0-9_]+)(?:\s+([^>]+?))?\s*>")
    prop_counts: dict[str, int] = defaultdict(int)
    raw_gpio_hits: list[tuple[str, str, str, re.Match[str], str, int]] = []
    for m_gp in gpio_prop_re.finditer(masked):
        prop_name, tuples_s, tup_off = m_gp.group(1), m_gp.group(2), m_gp.start(2)
        node_name, node_path, _, _ = _enclosing_dts_node(m_gp.start(), node_spans)
        prop_base = _normalize_logical_signal(node_name if prop_name == "gpios" else prop_name)
        for m_ph in phandle_re.finditer(tuples_s):
            prop_counts[prop_base] += 1
            raw_gpio_hits.append((prop_name, prop_base, node_name, m_ph, node_path, tup_off))

    per_sig_seen: dict[str, int] = defaultdict(int)
    for prop_name, prop_base, node_name, m_ph, node_path, tup_off in raw_gpio_hits:
        ctrl, pin_tok, flags = m_ph.group(1), m_ph.group(2), (m_ph.group(3) or "").strip()
        canon_pin = _canonicalize_dts_gpio_phandle(ctrl, pin_tok, eff_fam)
        node_clean = _normalize_logical_signal(node_name) if node_name and node_name != "/" else ""
        sig = f"{node_clean}_{prop_base}" if (prop_counts[prop_base] > 1 and node_clean and node_clean != prop_base) else prop_base
        dup_idx = per_sig_seen[sig]
        per_sig_seen[sig] += 1
        if dup_idx > 0:
            sig = f"{sig}_{dup_idx}"
        abs_s, abs_e = tup_off + m_ph.start(), tup_off + m_ph.end()
        cp_s, cp_e = tup_off + m_ph.start(1), tup_off + m_ph.end(2)
        bindings.append(FirmwarePinBinding(
            signal=sig, pin=canon_pin, raw_pin=f"&{ctrl} {pin_tok}", label=prop_name,
            peripheral_signal="GPIO_Output", af="", mode=flags or "GPIO",
            node_name=node_name, locked=False, line_start=_line_of(abs_s), line_end=_line_of(abs_e),
            span=(abs_s, abs_e),
            extra={
                "dts_kind": "gpio_prop", "node_path": node_path, "prop_name": prop_name,
                "prop_signal": prop_base, "node_signal": f"{node_clean}_{prop_base}" if node_clean else prop_base,
                "ctrl": ctrl, "pin_tok": pin_tok, "flags": flags, "ctrl_pin_span": (cp_s, cp_e),
            },
        ))

    bindings.sort(key=lambda b: b.span[0])
    # Ensure multi-pin pinctrl nodes without distinct role suffixes have unique logical `signal` keys
    sig_occurrences: dict[str, list[FirmwarePinBinding]] = defaultdict(list)
    for b in bindings:
        sig_occurrences[b.signal].append(b)
    for sig_k, grp in sig_occurrences.items():
        if len(grp) > 1 and len({b.pin for b in grp}) > 1 and all(b.extra.get("dts_kind") != "gpio_prop" for b in grp):
            nodes_set = {b.node_name for b in grp}
            if len(nodes_set) == 1:
                for idx_g, b_item in enumerate(grp):
                    b_item.signal = f"{sig_k}_PIN{idx_g}"

    signal_to_pin: dict[str, str] = {}
    for b in bindings:
        if b.signal and b.pin:
            signal_to_pin[b.signal] = b.pin
        if prop_sig := str(b.extra.get("prop_signal") or ""):
            signal_to_pin.setdefault(prop_sig, b.pin)

    # Optional DTS `dmas = <&dma2 3 4 ...>; dma-names = "rx", "tx";`
    dma_bindings: list[FirmwareDmaBinding] = []
    for s_off, e_off, n_name, _ in node_spans:
        blk = masked[s_off:e_off + 1]
        if (m_dmas := re.search(r"\bdmas\s*=\s*([^;]+);", blk)) and eff_fam.startswith("STM32"):
            names = re.findall(r'"([^"]+)"', m_dn.group(1)) if (m_dn := re.search(r"\bdma-names\s*=\s*([^;]+);", blk)) else []
            per_u = n_name.upper().replace("-", "_")
            for idx_d, m_dt in enumerate(re.finditer(r"<\s*&(dma\d+)\s+(\d+)(?:\s+(\d+))?[^>]*>", m_dmas.group(1), re.IGNORECASE)):
                ctrl_u, st_n, ch_n = m_dt.group(1).upper(), m_dt.group(2), (m_dt.group(3) or "")
                dir_sfx = names[idx_d].upper() if idx_d < len(names) else ""
                req_name = f"{per_u}_{dir_sfx}" if dir_sfx in ("RX", "TX") else per_u
                inst = f"{ctrl_u}_Channel{st_n}" if eff_fam == "STM32F1" else f"{ctrl_u}_Stream{st_n}"
                dma_bindings.append(FirmwareDmaBinding(
                    request=req_name, controller_stream=inst,
                    channel=f"DMA_CHANNEL_{ch_n}" if ch_n and eff_fam != "STM32F1" else "",
                    index=str(idx_d), line_number=_line_of(s_off + m_dmas.start()),
                ))

    return FirmwarePinmuxSpec(
        format_kind="devicetree_dts", source_path=source_path, mcu_name=eff_mcu,
        mcu_family=eff_fam, bindings=bindings, dma_bindings=dma_bindings, signal_to_pin=signal_to_pin,
    )


_C_PIN_IDENT_HINT_RE = re.compile(
    r"(?:^|_)(?:PIN|GPIO|IO|PAD|SDA|SCL|MOSI|MISO|SCK|SCLK|CLK|CS|CSN|NSS|TX|TXD|RX|RXD|CTS|RTS|"
    r"LED|BTN|BUTTON|RST|RESET|IRQ|INT|PWM|ADC|DAC|BCLK|LRCLK|WS|DOUT|DIN|EN|WAKE)(?:$|[0-9_])",
    re.IGNORECASE,
)
_C_NON_PIN_SUFFIX_RE = re.compile(
    r"_(?:BAUD|BAUDRATE|RATE|FREQ|HZ|KHZ|MHZ|MS|US|NS|SEC|SIZE|LEN|LENGTH|COUNT|CNT|MAX|MIN|"
    r"ADDR|ADDRESS|PORT|HOST|BUS|CH|CHANNEL|MODE|TIMEOUT|DELAY|WIDTH|HEIGHT|BITS|MASK|REG|OFFSET|VERSION)$",
    re.IGNORECASE,
)


def _classify_c_pin_value(ident: str, raw_rhs: str, rhs_base_off: int, eff_fam: str) -> tuple[str, str, tuple[int, int]] | None:
    ident_u = ident.strip().upper()
    if ident_u.endswith(("_H", "_H_", "_HPP", "_HPP_", "_INCLUDED")) or _C_NON_PIN_SUFFIX_RE.search(ident_u):
        return None
    s = raw_rhs.strip()
    if not s:
        return None
    l_trim = len(raw_rhs) - len(raw_rhs.lstrip())
    tok_s, tok_e = rhs_base_off + l_trim, rhs_base_off + l_trim + len(s)

    # Unwrap optional C cast e.g. `(gpio_num_t)18` or `static_cast<gpio_num_t>(18)` and outer `(...)`
    if m_sc := re.match(r"^static_cast\s*<\s*gpio_num_t\s*>\s*\(\s*([^()]+?)\s*\)$", s):
        tok_s, tok_e, s = rhs_base_off + l_trim + m_sc.start(1), rhs_base_off + l_trim + m_sc.end(1), m_sc.group(1)
    elif m_cc := re.match(r"^\(\s*gpio_num_t\s*\)\s*(.+)$", s):
        tok_s, tok_e, s = rhs_base_off + l_trim + m_cc.start(1), rhs_base_off + l_trim + m_cc.end(1), m_cc.group(1).strip()
    while s.startswith("(") and s.endswith(")") and "(" not in s[1:-1] and ")" not in s[1:-1]:
        inner = s[1:-1].strip()
        if not inner:
            return None
        delta = s.find(inner)
        tok_s, tok_e, s = tok_s + delta, tok_s + delta + len(inner), inner

    su = s.upper()
    if su in ("-1", "GPIO_NUM_NC", "NC", "NULL", "TRUE", "FALSE"):
        return None
    if re.match(r"^GPIO_NUM_(\d{1,2})$", su):
        return canonicalize_pin_name(su, eff_fam or "ESP32"), "GPIO_NUM", (tok_s, tok_e)
    if re.match(r"^PIN_P([A-K])(1[0-5]|[0-9])$", su):
        return canonicalize_pin_name(su, eff_fam or "STM32F4"), "PIN_PX", (tok_s, tok_e)
    if re.match(r"^P([A-K])(1[0-5]|[0-9])$", su):
        return canonicalize_pin_name(su, eff_fam or "STM32F4"), "STM32_PX", (tok_s, tok_e)
    if m_gx := re.match(r"^(GPIO_|GPIO|IO_|IO|PIN_)(\d{1,2})$", su):
        return f"GPIO{int(m_gx.group(2))}", f"PFX:{s[:len(m_gx.group(1))]}", (tok_s, tok_e)
    if re.match(r"^GPIO\d_[A-D][0-7]$", su):
        return su, "RK_GPIO", (tok_s, tok_e)
    if re.match(r"^\d{1,2}$", su):
        val_i = int(su)
        if 0 <= val_i <= 63 and _C_PIN_IDENT_HINT_RE.search(ident_u):
            return f"GPIO{val_i}", "INT", (tok_s, tok_e)
    return None


def _parse_c_header(text: str, source_path: str, target_mcu: str) -> FirmwarePinmuxSpec:
    # Preserve offsets even if caller passed raw text with leading UTF-8 BOM
    masked = _mask_comments_preserve_offsets((" " + text[1:]) if text.startswith("\ufeff") else text)
    line_starts = [0] + [m.end() for m in re.finditer(r"\n", masked)]
    eff_mcu = target_mcu.strip()
    eff_fam = _infer_mcu_family(eff_mcu)
    if not eff_fam:
        upper_all = text.upper()
        for hint_tok, fam_val in (
            ("ESP32-S3", "ESP32-S3"), ("ESP32S3", "ESP32-S3"), ("ESP32-C3", "ESP32-C3"), ("ESP32C3", "ESP32-C3"),
            ("STM32F1", "STM32F1"), ("STM32F4", "STM32F4"), ("STM32G4", "STM32G4"), ("STM32H7", "STM32H7"),
            ("RK3566", "RK3566"),
        ):
            if hint_tok in upper_all:
                eff_fam = fam_val
                eff_mcu = eff_mcu or fam_val
                break
        if not eff_fam:
            if re.search(r"\bGPIO_NUM_\d+\b|driver/gpio\.h|\bgpio_num_t\b", masked):
                eff_fam = "ESP32"
            elif re.search(r"\b(?:PIN_)?P[A-K](?:1[0-5]|[0-9])\b", masked):
                eff_fam = "STM32F4"
            else:
                eff_fam = "ESP32"

    def _line_of(off: int) -> int:
        return max(1, bisect.bisect_right(line_starts, off))

    candidates: list[tuple[int, str, str, int, str]] = []
    # Match object-like `#define MACRO (18)` or `(gpio_num_t)19`; line below filters true function-like `#define MACRO(x)` (no space before `(`)
    def_re = re.compile(r"(?m)^[ \t]*#[ \t]*define[ \t]+([A-Za-z_][A-Za-z0-9_]*)[ \t]+([^\r\n]+)")
    for m in def_re.finditer(masked):
        if m.end(1) < len(masked) and masked[m.end(1)] == "(":
            continue
        candidates.append((m.start(), m.group(1), m.group(2), m.start(2), "define"))

    const_re = re.compile(
        r"(?m)^[ \t]*(?:static[ \t]+)?(?:constexpr|const)[ \t]+(?:unsigned[ \t]+)?"
        r"(?:int|uint8_t|uint16_t|uint32_t|int32_t|gpio_num_t|PinName)[ \t]+"
        r"([A-Za-z_][A-Za-z0-9_]*)[ \t]*=[ \t]*([^;\r\n]+);"
    )
    for m in const_re.finditer(masked):
        candidates.append((m.start(), m.group(1), m.group(2), m.start(2), "const"))

    candidates.sort(key=lambda item: item[0])
    bindings: list[FirmwarePinBinding] = []
    signal_to_pin: dict[str, str] = {}

    for stmt_off, ident, raw_rhs, rhs_off, decl_kind in candidates:
        classified = _classify_c_pin_value(ident, raw_rhs, rhs_off, eff_fam)
        if classified is None:
            continue
        canon_pin, val_style, val_span = classified
        norm_sig = _normalize_logical_signal(ident)
        hw_sig = _canonicalize_hw_peripheral_signal(norm_sig)
        ln = _line_of(stmt_off)
        bindings.append(FirmwarePinBinding(
            signal=norm_sig, pin=canon_pin, raw_pin=text[val_span[0]:val_span[1]], label=ident,
            peripheral_signal=hw_sig, af="", mode="", node_name="", locked=False,
            line_start=ln, line_end=_line_of(val_span[1]), span=val_span,
            extra={"c_ident": ident, "decl_kind": decl_kind, "val_style": val_style},
        ))
        signal_to_pin[norm_sig] = canon_pin
        signal_to_pin[ident] = canon_pin

    return FirmwarePinmuxSpec(
        format_kind="c_header", source_path=source_path, mcu_name=eff_mcu,
        mcu_family=eff_fam, bindings=bindings, signal_to_pin=signal_to_pin,
    )


def parse_firmware_pinmux(
    source: str | Path,
    *,
    format_hint: str = "",
    target_mcu: str = "",
) -> FirmwarePinmuxSpec:
    """Parse `.ioc`, `.dts`/`.dtsi`, or `pins.h`/`board_pins.h` into a normalized `FirmwarePinmuxSpec`."""
    text, source_path = _load_source_text(source)
    fmt = _detect_format(text, source_path, format_hint)
    if fmt == "stm32_ioc":
        return _parse_stm32_ioc(text, source_path, target_mcu)
    if fmt == "devicetree_dts":
        return _parse_devicetree_dts(text, source_path, target_mcu)
    return _parse_c_header(text, source_path, target_mcu)


# --- 5. Datasheet-Grounded AF Multiplexing & DMA Bipartite Validator ---
_ESP32_OUTPUT_SIGNAL_RE = re.compile(
    r"(?:^|_)(?:TX|TXD|SCK|SCLK|CLK|MOSI|SDA|SCL|PWM|LED|CS|CSN|NSS|RST|RESET|EN|OUT|OUTPUT|BCLK|WS|LRCLK|DOUT|DAC)(?:$|[0-9_])",
    re.IGNORECASE,
)


def _normalize_stm32_signal_for_lookup(sig: str, fam_table: dict[str, dict[str, str]]) -> str:
    hw = _canonicalize_hw_peripheral_signal(sig)
    if hw in fam_table:
        return hw
    if m_u := re.match(r"^UART([1236])_(TX|RX|CTS|RTS|CK)$", hw):
        cand = f"USART{m_u.group(1)}_{m_u.group(2)}"
        if cand in fam_table:
            return cand
    return hw


def _is_sleep_or_idle_pinctrl_state(node_name: str) -> bool:
    u = node_name.strip().lower()
    return u.endswith(("_sleep", "-sleep", "_idle", "-idle", "_off", "-off"))


def _solve_stm32f4_bipartite_dma(
    bindings: list[FirmwareDmaBinding],
) -> tuple[dict[int, tuple[str, str]] | None, set[int]]:
    """Solve collision-free STM32F4 `(Stream, Channel)` assignment per connected stream component.

    Returns `(resolved_map, unsolvable_indices)` where `resolved_map` maps binding index -> `(stream, channel)`
    for all solvable components, and `unsolvable_indices` contains binding indices in over-saturated components.
    """
    n = len(bindings)
    cands: list[list[tuple[str, str]]] = []
    cur_pairs: list[tuple[str, str]] = []
    for d in bindings:
        req = d.request.strip().upper()
        cur_st = _canonicalize_dma_stream(d.controller_stream)
        cur_ch = _canonicalize_dma_channel(d.channel)
        cur_pairs.append((cur_st, cur_ch))
        if req in _STM32F4_DMA_TABLE:
            opts = list(_STM32F4_DMA_TABLE[req])
            # Prefer current stream first so zero-move solutions are explored first
            opts.sort(key=lambda pair: (0 if pair[0] == cur_st else 1, pair[0], pair[1]))
            cands.append(opts)
        elif cur_st:
            cands.append([(cur_st, cur_ch)])
        else:
            cands.append([])

    # Partition active indices into connected components over shared candidate/current streams
    active_idxs = [i for i in range(n) if cands[i]]
    stream_to_idxs: dict[str, list[int]] = defaultdict(list)
    for i in active_idxs:
        for st, _ in cands[i]:
            stream_to_idxs[st].append(i)
        if cur_pairs[i][0]:
            stream_to_idxs[cur_pairs[i][0]].append(i)

    visited: set[int] = set()
    resolved_all: dict[int, tuple[str, str]] = {}
    unsolvable: set[int] = set()

    def _retention_bonus(req_name: str, pos_idx: int) -> int:
        ru = req_name.upper()
        high_bw = 25 if ru.startswith(("SDIO", "DCMI", "ADC")) else 0
        return high_bw + max(0, 16 - pos_idx)

    for start_i in active_idxs:
        if start_i in visited:
            continue
        comp: list[int] = []
        queue = [start_i]
        visited.add(start_i)
        while queue:
            u_i = queue.pop()
            comp.append(u_i)
            rel_streams = {st for st, _ in cands[u_i]} | ({cur_pairs[u_i][0]} if cur_pairs[u_i][0] else set())
            for st in rel_streams:
                for v_i in stream_to_idxs[st]:
                    if v_i not in visited:
                        visited.add(v_i)
                        queue.append(v_i)

        # Order variables by Minimum Remaining Values (MRV) for instant pruning
        comp_ordered = sorted(comp, key=lambda idx: (len(cands[idx]), idx))
        best_cost: list[int] = [10**9]
        best_assign: dict[int, tuple[str, str]] = {}
        cur_assign: dict[int, tuple[str, str]] = {}
        used_streams: set[str] = set()

        def _dfs(pos: int, cost_so_far: int) -> None:
            if cost_so_far >= best_cost[0]:
                return
            if pos == len(comp_ordered):
                best_cost[0] = cost_so_far
                best_assign.clear()
                best_assign.update(cur_assign)
                return
            b_idx = comp_ordered[pos]
            orig_st, orig_ch = cur_pairs[b_idx]
            move_pen = 100 + _retention_bonus(bindings[b_idx].request, b_idx)
            for cand_st, cand_ch in cands[b_idx]:
                if cand_st in used_streams:
                    continue
                step_cost = 0 if (cand_st == orig_st and (not orig_ch or cand_ch == orig_ch)) else (1 if cand_st == orig_st else move_pen)
                used_streams.add(cand_st)
                cur_assign[b_idx] = (cand_st, cand_ch)
                _dfs(pos + 1, cost_so_far + step_cost)
                used_streams.remove(cand_st)

        _dfs(0, 0)
        if best_assign:
            resolved_all.update(best_assign)
        else:
            unsolvable.update(comp)

    return (resolved_all if not unsolvable else resolved_all), unsolvable


def validate_pinmux_and_dma(
    spec: FirmwarePinmuxSpec,
    *,
    target_mcu: str = "",
    datasheet_profile: McuDatasheetProfile | None = None,
) -> PinmuxValidationReport:
    """Validate physical pin double-assignments, datasheet AF multiplexing, bus coherence, and DMA conflicts."""
    eff_mcu = target_mcu.strip() or spec.mcu_name or (datasheet_profile.part_number if datasheet_profile else "")
    eff_fam = (
        _infer_mcu_family(eff_mcu)
        or spec.mcu_family
        or (_infer_mcu_family(datasheet_profile.part_number) if datasheet_profile else "")
    )

    if datasheet_profile is None and eff_mcu:
        try:
            datasheet_profile = ingest_mcu_datasheet(eff_mcu, allow_live_lcsc=False, download_pdf=False)
        except (FileNotFoundError, ValueError, OSError) as exc:
            _ = str(exc)
            datasheet_profile = None

    findings: list[PinmuxValidationFinding] = []
    dma_resolutions: list[dict[str, Any]] = []

    ds_pin_by_canon: dict[str, Any] = {}
    complete_pkg_pins: set[str] = set()
    if datasheet_profile is not None:
        for p_spec in datasheet_profile.pins.values():
            cp = canonicalize_pin_name(p_spec.pin_name.split("/")[0], eff_fam)
            if cp:
                ds_pin_by_canon[cp] = p_spec
        # Only enforce exact package pin-bonding when target MCU package/pin-count actually matches the loaded profile!
        _STM32_PIN_LETTER = {"F": 20, "G": 28, "K": 32, "T": 36, "C": 48, "R": 64, "M": 81, "V": 100, "Z": 144, "I": 176}
        inferred_target_pins: int | None = None
        if spec.mcu_package and (m_pkg_n := re.search(r"(\d{2,3})", spec.mcu_package)):
            inferred_target_pins = int(m_pkg_n.group(1))
        elif m_st_let := re.search(r"STM32[A-Z]\d{3}([FGKTCRMVZI])[0-9A-Z]", eff_mcu.upper()):
            inferred_target_pins = _STM32_PIN_LETTER.get(m_st_let.group(1))
        pkg_matches_profile = (
            inferred_target_pins is not None
            and datasheet_profile.pin_count > 0
            and inferred_target_pins == datasheet_profile.pin_count
        ) or (
            inferred_target_pins is None
            and eff_mcu.upper() == datasheet_profile.part_number.upper()
        )
        if pkg_matches_profile and len(datasheet_profile.pins) >= datasheet_profile.pin_count:
            complete_pkg_pins = set(ds_pin_by_canon.keys())

    # 1. FW_PIN_DOUBLE_ASSIGNED check
    active_by_pin: dict[str, list[FirmwarePinBinding]] = defaultdict(list)
    for b in spec.bindings:
        if b.pin and not _is_sleep_or_idle_pinctrl_state(b.node_name):
            active_by_pin[b.pin].append(b)

    for pin_k, grp in sorted(active_by_pin.items()):
        if len(grp) < 2:
            continue
        distinct_sigs: list[str] = []
        norm_hw_set: set[str] = set()
        for b in grp:
            s_key = (b.peripheral_signal or b.signal).strip().upper()
            norm_hw_set.add(_canonicalize_hw_peripheral_signal(s_key))
            if b.signal not in distinct_sigs:
                distinct_sigs.append(b.signal)
        if len(distinct_sigs) >= 2 and len(norm_hw_set) >= 2:
            findings.append(PinmuxValidationFinding(
                code="FW_PIN_DOUBLE_ASSIGNED",
                severity="CRITICAL",
                signal=", ".join(distinct_sigs),
                pin=pin_k,
                message=f"Physical pin {pin_k} is double-assigned to {len(distinct_sigs)} distinct signals: {', '.join(distinct_sigs)}.",
                metrics={"signals": distinct_sigs, "binding_count": len(grp)},
            ))

    # 2. FW_PIN_AF_INCOMPATIBLE & Datasheet Trap Checks
    fam_table = _stm32_af_table_for_family(eff_fam, eff_mcu)
    pin_reverse_caps: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for sig_name, p_map in fam_table.items():
        for p_k, af_v in p_map.items():
            pin_reverse_caps[p_k].append((sig_name, af_v))

    unnumbered_bus_candidates: dict[tuple[str, str], list[tuple[FirmwarePinBinding, set[str]]]] = defaultdict(list)

    for b in spec.bindings:
        if not b.pin:
            continue
        # Datasheet power/ground/reset electrical trap check
        if (ds_p := ds_pin_by_canon.get(b.pin)) is not None:
            etype = str(ds_p.electrical_type or "").upper()
            if etype in ("POWER", "GND"):
                findings.append(_af_err(
                    b.signal, b.pin,
                    f"Pin {b.pin} ({ds_p.pin_name}) is a fixed {etype} pin on {datasheet_profile.part_number if datasheet_profile else eff_mcu} and cannot carry signal {b.signal}.",
                ))
                continue

        # --- STM32 AF Validation ---
        if eff_fam.startswith("STM32") and fam_table:
            if complete_pkg_pins and b.pin not in complete_pkg_pins and _extract_stm32_port_token(b.pin):
                findings.append(_af_err(
                    b.signal, b.pin,
                    f"Pin {b.pin} is not bonded out on package {datasheet_profile.package if datasheet_profile else ''} of {eff_mcu}.",
                ))
                continue

            raw_per = (b.peripheral_signal or b.signal).strip()
            ru = raw_per.upper()
            if ru.startswith("GPIO") or ru == "":
                continue
            hw_sig = _normalize_stm32_signal_for_lookup(raw_per, fam_table)

            if hw_sig in fam_table:
                allowed = fam_table[hw_sig]
                if b.pin not in allowed:
                    ds_funcs = [str(fn).upper() for fn in (ds_p.functions if ds_p else [])]
                    if hw_sig not in ds_funcs:
                        sugg = [p for p in sorted(allowed) if not complete_pkg_pins or p in complete_pkg_pins] or sorted(allowed)
                        per_prefix = hw_sig.split("_", 1)[0][:3]
                        same_class = [f"{s} ({a})" for s, a in pin_reverse_caps.get(b.pin, []) if s.startswith(per_prefix)]
                        alt_note = f" ({b.pin} supports {', '.join(same_class)})" if same_class else ""
                        findings.append(_af_err(
                            b.signal, b.pin,
                            f"Pin {b.pin} cannot mux {hw_sig} on {eff_mcu or eff_fam}{alt_note}; valid pins: {', '.join(sugg)}.",
                            sugg,
                            metrics={"expected_signal": hw_sig, "pin_capabilities": [s for s, _ in pin_reverse_caps.get(b.pin, [])]},
                        ))
                elif b.af:
                    b_af_u = b.af.strip().upper()
                    exp_af = allowed[b.pin].upper()
                    if (b_af_u.startswith("AF") or b_af_u == "ANALOG") and exp_af not in ("DEFAULT", "REMAP", "OSC", "OSC32") and b_af_u != exp_af:
                        findings.append(_af_err(
                            b.signal, b.pin,
                            f"Pin {b.pin} supports {hw_sig} on {exp_af}, not {b_af_u}.",
                            [f"{b.pin} ({exp_af})"],
                            metrics={"expected_af": exp_af, "actual_af": b_af_u},
                        ))
            elif m_adc := re.match(r"^ADC(\d*)_IN(\d+)$", hw_sig):
                adc_inst, ch_idx = m_adc.group(1), int(m_adc.group(2))
                fam_adc_pins = _STM32_ADC_PINS_BY_FAM.get(eff_fam, set())
                fixed_pin = _STM32F1_F4_ADC_CH_PIN.get(ch_idx) if eff_fam in ("STM32F1", "STM32F4") and adc_inst in ("", "1", "2") else None
                if fixed_pin and b.pin != fixed_pin:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"{hw_sig} on {eff_mcu or eff_fam} is hardwired to {fixed_pin}, not {b.pin}.",
                        [fixed_pin],
                    ))
                elif b.pin not in fam_adc_pins:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} has no ADC analog channel on {eff_mcu or eff_fam}.",
                        sorted(fam_adc_pins),
                    ))
                elif b.af and b.af.strip().upper().startswith("AF"):
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"ADC input {hw_sig} on {b.pin} requires ANALOG mode, not {b.af.strip().upper()}.",
                        [f"{b.pin} (ANALOG)"],
                    ))
            elif m_un := re.match(r"^(I2C|SPI|UART|USART)_(SCL|SDA|SCK|MOSI|MISO|NSS|TX|RX|CTS|RTS)$", hw_sig):
                bus_cls, role = m_un.group(1), m_un.group(2)
                cls_prefixes = ("USART", "UART") if bus_cls in ("UART", "USART") else (bus_cls,)
                matching_insts: set[str] = set()
                all_role_pins: set[str] = set()
                for k_sig, p_map in fam_table.items():
                    if k_sig.endswith(f"_{role}") and k_sig.startswith(cls_prefixes):
                        all_role_pins.update(p_map.keys())
                        if b.pin in p_map:
                            matching_insts.add(k_sig.split("_", 1)[0])
                if not matching_insts:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} does not support any {bus_cls}_{role} function on {eff_mcu or eff_fam}.",
                        sorted(all_role_pins),
                    ))
                else:
                    unnumbered_bus_candidates[(bus_cls if bus_cls not in ("UART", "USART") else "UART", b.node_name or "")].append((b, matching_insts))

        # --- ESP32 / ESP32-S3 / ESP32-C3 Validation ---
        elif "ESP32" in eff_fam:
            g_idx = _extract_gpio_index(b.pin)
            if g_idx is None:
                continue
            mcu_u = f"{eff_mcu} {spec.mcu_name} {datasheet_profile.part_number if datasheet_profile else ''}".upper()
            if eff_fam == "ESP32-S3":
                safe_s3 = ["GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9", "GPIO10", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "GPIO15", "GPIO16", "GPIO17", "GPIO18", "GPIO21"]
                has_octal_psram = any(tok in mcu_u for tok in ("N16R8", "N8R8", "R8", "R16", "OCTAL", "PSRAM"))
                if g_idx < 0 or g_idx > 48 or 22 <= g_idx <= 25:
                    findings.append(_af_err(b.signal, b.pin, f"Pin {b.pin} does not exist on ESP32-S3.", safe_s3[:6]))
                elif 26 <= g_idx <= 32:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} on ESP32-S3 is reserved for in-package SPI Flash/PSRAM and cannot be used for {b.signal}.",
                        safe_s3[:6],
                    ))
                elif 33 <= g_idx <= 37 and has_octal_psram:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} on {eff_mcu or 'ESP32-S3 (Octal Flash/PSRAM)'} conflicts with Octal SPI Flash/PSRAM bus (GPIO33..37).",
                        safe_s3[:6],
                    ))
            elif eff_fam == "ESP32-C3":
                safe_c3 = ["GPIO0", "GPIO1", "GPIO2", "GPIO3", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9", "GPIO10"]
                if g_idx < 0 or g_idx > 21:
                    findings.append(_af_err(b.signal, b.pin, f"Pin {b.pin} does not exist on ESP32-C3.", safe_c3[:6]))
                elif 12 <= g_idx <= 17:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} on ESP32-C3 is reserved for internal SPI Flash (GPIO12..17).",
                        safe_c3[:6],
                    ))
            else:
                safe_esp = ["GPIO16", "GPIO17", "GPIO18", "GPIO19", "GPIO21", "GPIO22", "GPIO23", "GPIO25", "GPIO26", "GPIO27", "GPIO32", "GPIO33"]
                if g_idx < 0 or g_idx > 39 or g_idx in (20, 24, 28, 29, 30, 31):
                    findings.append(_af_err(b.signal, b.pin, f"Pin {b.pin} is not a valid GPIO on ESP32.", safe_esp[:6]))
                elif 6 <= g_idx <= 11:
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} on ESP32 is connected to integrated SPI Flash (GPIO6..11) and unusable for {b.signal}.",
                        safe_esp[:6],
                    ))
                elif 34 <= g_idx <= 39:
                    sig_ctx = f"{b.signal} {b.label} {b.peripheral_signal} {b.mode}"
                    if _ESP32_OUTPUT_SIGNAL_RE.search(sig_ctx) or "OUTPUT" in b.mode.upper():
                        findings.append(_af_err(
                            b.signal, b.pin,
                            f"Pin {b.pin} on classic ESP32 is input-only (GPIO34..39, no output driver or pull-up) and cannot drive {b.signal}.",
                            safe_esp[:6],
                        ))

        # --- Rockchip RK3566 / RK3568 Validation ---
        elif eff_fam in ("RK3566", "RK3568"):
            if not re.match(r"^GPIO[0-4]_[A-D][0-7]$", b.pin):
                findings.append(_af_err(b.signal, b.pin, f"Pin {b.pin} is not a valid RK3566 GPIO0..4_[A-D][0-7] pad."))
                continue
            if b.af in ("0", "GPIO") or b.mode.upper() == "GPIO" or (b.peripheral_signal or "").upper().startswith("GPIO"):
                continue
            per_u = (b.peripheral_signal or b.signal).strip().upper()
            rk_key = per_u if per_u in _RK3566_PERIPH_PINS else ""
            if not rk_key and (m_rk_p := re.match(r"^(I2C[0-5](?:_SCL|_SDA)?|SPI[0-3]|UART[1-4]|I2S1)", per_u)):
                cand_k = m_rk_p.group(1)
                rk_key = cand_k if cand_k in _RK3566_PERIPH_PINS else cand_k.split("_", 1)[0]
            if rk_key in _RK3566_PERIPH_PINS:
                rk_map = _RK3566_PERIPH_PINS[rk_key]
                if b.pin not in rk_map:
                    base_k = rk_key.split("_", 1)[0]
                    alt_rk = [k for k, mp in _RK3566_PERIPH_PINS.items() if "_" not in k and b.pin in mp]
                    alt_s = f" ({b.pin} muxes {', '.join(f'{k}:func{ _RK3566_PERIPH_PINS[k][b.pin] }' for k in alt_rk)})" if alt_rk else ""
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} cannot mux {rk_key} on {eff_mcu or eff_fam}{alt_s}; valid pins: {', '.join(sorted(rk_map))}.",
                        sorted(rk_map),
                        metrics={"peripheral": rk_key, "base_peripheral": base_k},
                    ))
                elif b.af and b.af.isdigit() and b.af != rk_map[b.pin]:
                    exp_fn = rk_map[b.pin]
                    findings.append(_af_err(
                        b.signal, b.pin,
                        f"Pin {b.pin} supports {rk_key} on mux function {exp_fn}, but firmware specified function {b.af}.",
                        [f"{b.pin} (func {exp_fn})"],
                        metrics={"expected_af": exp_fn, "actual_af": b.af},
                    ))
            elif m_un_rk := re.match(r"^(I2C)_(SCL|SDA)$", per_u):
                role_rk = m_un_rk.group(2)
                insts_rk = {f"I2C{i}" for i in range(6) if b.pin in _RK3566_PERIPH_PINS.get(f"I2C{i}_{role_rk}", {})}
                if not insts_rk:
                    all_rk = sorted({p for i in range(6) for p in _RK3566_PERIPH_PINS.get(f"I2C{i}_{role_rk}", {})})
                    findings.append(_af_err(b.signal, b.pin, f"Pin {b.pin} does not support any I2C_{role_rk} on {eff_fam}.", all_rk))
                else:
                    unnumbered_bus_candidates[("I2C", b.node_name or "")].append((b, insts_rk))

    # 3. Cross-Instance Bus Incoherence (`FW_PERIPHERAL_INSTANCE_SPLIT`)
    for (bus_cls, _), items in unnumbered_bus_candidates.items():
        if len(items) < 2:
            continue
        common = set.intersection(*(inst_set for _, inst_set in items))
        if not common:
            desc = ", ".join(f"{b_i.signal}={b_i.pin} ({'/'.join(sorted(insts))})" for b_i, insts in items)
            anchor_inst = sorted(items[0][1])[0]
            bad_b, bad_insts = items[-1]
            role_sfx = (bad_b.peripheral_signal or bad_b.signal).upper().split("_")[-1]
            sugg_pins: list[str] = []
            if eff_fam.startswith("STM32") and fam_table:
                sugg_pins = sorted(fam_table.get(f"{anchor_inst}_{role_sfx}", {}).keys())
            elif eff_fam in ("RK3566", "RK3568"):
                sugg_pins = sorted(_RK3566_PERIPH_PINS.get(f"{anchor_inst}_{role_sfx}", {}).keys())
            findings.append(PinmuxValidationFinding(
                code="FW_PERIPHERAL_INSTANCE_SPLIT",
                severity="CRITICAL",
                signal=bad_b.signal,
                pin=bad_b.pin,
                message=f"Cross-instance {bus_cls} bus split: {desc} cannot share a single hardware {bus_cls} controller.",
                suggestions=sugg_pins,
                metrics={"anchor_instance": anchor_inst, "conflicting_instances": sorted(bad_insts)},
            ))

    # 4. FW_DMA_CHANNEL_CONFLICT & Stream Re-Allocation
    if spec.dma_bindings:
        if eff_fam == "STM32F1":
            by_f1_ch: dict[str, list[FirmwareDmaBinding]] = defaultdict(list)
            for d in spec.dma_bindings:
                req = d.request.strip().upper()
                exp_ch = _STM32F1_DMA_REQ_TO_CH.get(req, "")
                cur_ch = _canonicalize_dma_stream(d.controller_stream)
                if exp_ch and cur_ch and cur_ch != exp_ch:
                    findings.append(_dma_err(
                        req, cur_ch,
                        f"On STM32F1, DMA request {req} is hardwired to {exp_ch}, not {cur_ch}.",
                        [exp_ch], auto_fixable=True, stream=exp_ch,
                    ))
                eff_ch = exp_ch or cur_ch
                if eff_ch:
                    by_f1_ch[eff_ch].append(d)
            for ch_name, grp in sorted(by_f1_ch.items()):
                reqs = list(dict.fromkeys(d.request.strip().upper() for d in grp))
                if len(reqs) >= 2 and set(reqs) != {"SDIO_RX", "SDIO_TX"}:
                    findings.append(_dma_err(
                        ", ".join(reqs), ch_name,
                        f"Hardwired STM32F1 DMA conflict on {ch_name}: {', '.join(reqs)} map to fixed {ch_name} with no stream mux.",
                        [], auto_fixable=False, metrics={"channel": ch_name, "requests": reqs},
                    ))

        elif eff_fam == "STM32F4":
            resolved_map, unsolvable_idxs = _solve_stm32f4_bipartite_dma(spec.dma_bindings)
            by_cur_stream: dict[str, list[int]] = defaultdict(list)
            for idx_d, d in enumerate(spec.dma_bindings):
                st_norm = _canonicalize_dma_stream(d.controller_stream)
                if st_norm:
                    by_cur_stream[st_norm].append(idx_d)

            reported_unsolvable_streams: set[str] = set()
            for idx_d, d in enumerate(spec.dma_bindings):
                req = d.request.strip().upper()
                cur_st = _canonicalize_dma_stream(d.controller_stream)
                cur_ch = _canonicalize_dma_channel(d.channel)
                valid_opts = _STM32F4_DMA_TABLE.get(req, ())

                if idx_d in unsolvable_idxs:
                    key_st = cur_st or (valid_opts[0][0] if valid_opts else req)
                    if key_st not in reported_unsolvable_streams:
                        reported_unsolvable_streams.add(key_st)
                        peer_reqs = [
                            spec.dma_bindings[j].request.strip().upper()
                            for j in sorted(unsolvable_idxs)
                            if (_canonicalize_dma_stream(spec.dma_bindings[j].controller_stream) == cur_st or not cur_st)
                        ] or [req]
                        findings.append(_dma_err(
                            ", ".join(dict.fromkeys(peer_reqs)),
                            key_st,
                            f"Unsolvable STM32F4 DMA stream saturation on {key_st} across {', '.join(dict.fromkeys(peer_reqs))}: no collision-free stream assignment exists in RM0090 DMA matrix.",
                            [], auto_fixable=False, metrics={"requests": peer_reqs},
                        ))
                    continue

                assigned = (resolved_map or {}).get(idx_d)
                # Check invalid table entry first
                if valid_opts and cur_st:
                    ch_for_st = [c for s, c in valid_opts if s == cur_st]
                    if not ch_for_st:
                        new_st, new_ch = assigned or valid_opts[0]
                        dma_resolutions.append({
                            "request": d.request, "index": d.index,
                            "old_stream": cur_st, "old_channel": cur_ch,
                            "new_stream": new_st, "new_channel": new_ch,
                            "reason": "invalid_stream_for_request",
                        })
                        findings.append(_dma_err(
                            req, cur_st,
                            f"Invalid STM32F4 DMA stream {cur_st} for {req}; valid options: {', '.join(f'{s}/{c}' for s, c in valid_opts)}.",
                            [f"{s} ({c})" for s, c in valid_opts],
                            auto_fixable=True, stream=new_st, channel=new_ch,
                        ))
                        continue
                    if cur_ch and cur_ch not in ch_for_st and len(by_cur_stream.get(cur_st, [])) == 1:
                        exp_ch = ch_for_st[0]
                        dma_resolutions.append({
                            "request": d.request, "index": d.index,
                            "old_stream": cur_st, "old_channel": cur_ch,
                            "new_stream": cur_st, "new_channel": exp_ch,
                            "reason": "invalid_channel_for_stream",
                        })
                        findings.append(_dma_err(
                            req, cur_st,
                            f"Invalid STM32F4 DMA channel {cur_ch} for {req} on {cur_st}; expected {exp_ch}.",
                            [f"{cur_st} ({exp_ch})"],
                            auto_fixable=True, stream=cur_st, channel=exp_ch,
                        ))
                        continue

                # Check stream collision OR augmenting-path displacement resolved by bipartite matching
                if cur_st and assigned is not None:
                    new_st, new_ch = assigned
                    if new_st != cur_st or (cur_ch and new_ch != cur_ch):
                        peers = [spec.dma_bindings[j].request for j in by_cur_stream.get(cur_st, []) if j != idx_d]
                        is_direct_coll = len(peers) >= 1
                        dma_resolutions.append({
                            "request": d.request, "index": d.index,
                            "old_stream": cur_st, "old_channel": cur_ch,
                            "new_stream": new_st, "new_channel": new_ch,
                            "colliding_with": peers,
                            "reason": "stream_collision_reallocated" if is_direct_coll else "stream_displaced_for_collision_resolution",
                        })
                        if is_direct_coll:
                            findings.append(_dma_err(
                                req, cur_st,
                                f"DMA stream collision on {cur_st} between {', '.join([*peers, d.request])}; reallocate {req} to {new_st} ({new_ch}).",
                                [f"{new_st} ({new_ch})"],
                                auto_fixable=True, stream=new_st, channel=new_ch,
                                metrics={"colliding_with": peers},
                            ))
                        else:
                            findings.append(PinmuxValidationFinding(
                                code="FW_DMA_CHANNEL_CONFLICT",
                                severity="WARNING",
                                signal=req,
                                pin=cur_st,
                                message=f"Augmenting-path DMA reallocation: shift {req} from {cur_st} to {new_st} ({new_ch}) to make room for colliding stream neighbor.",
                                suggestions=[f"{new_st} ({new_ch})"],
                                auto_fixable=True,
                                suggested_dma_stream=new_st,
                                suggested_dma_channel=new_ch,
                                metrics={"reason": "stream_displaced_for_collision_resolution"},
                            ))

        else:
            # STM32G4 / STM32H7 (DMAMUX) & ESP32-S3 / ESP32-C3 (GDMA)
            _H7_D3_BDMA_PREFIXES = ("LPUART1", "SPI6", "I2C4", "ADC3", "SAI4", "BDMA")
            cap_info: tuple[int, list[str]] | None = None
            if eff_fam == "STM32G4":
                max_ch = 12 if "G431" in eff_mcu.upper() else 16
                per_ctrl = max_ch // 2
                pool = [f"DMA{c}_Channel{i}" for c in (1, 2) for i in range(1, per_ctrl + 1)]
                cap_info = (max_ch, pool)
            elif eff_fam == "STM32H7":
                h7_dma_pool = [f"DMA{c}_Stream{i}" for c in (1, 2) for i in range(8)]
                h7_bdma_pool = [f"BDMA_Channel{i}" for i in range(8)]
                cap_info = (24, h7_dma_pool + h7_bdma_pool)
            elif eff_fam in ("ESP32-S3", "ESP32-C3"):
                max_g = 5 if eff_fam == "ESP32-S3" else 3
                pool = [f"GDMA_Channel{i}" for i in range(max_g)]
                cap_info = (max_g * 2, [f"GDMA_Channel{i}_{d_dir}" for i in range(max_g) for d_dir in ("RX", "TX")] + pool)

            if cap_info is not None:
                max_total, valid_pool = cap_info
                if len(spec.dma_bindings) > max_total:
                    findings.append(_dma_err(
                        "DMA_POOL", eff_mcu or eff_fam,
                        f"Active DMA request count ({len(spec.dma_bindings)}) exceeds {eff_fam} hardware DMA channel capacity ({max_total}).",
                        [], auto_fixable=False,
                    ))
                by_mux_st: dict[str, list[FirmwareDmaBinding]] = defaultdict(list)
                used_set: set[str] = set()
                for d in spec.dma_bindings:
                    st_c = _canonicalize_dma_stream(d.controller_stream)
                    if not st_c:
                        continue
                    if valid_pool and st_c not in valid_pool:
                        findings.append(_dma_err(
                            d.request, st_c,
                            f"DMA stream/channel {st_c} is out of range on {eff_mcu or eff_fam}.",
                            valid_pool[:4], auto_fixable=False,
                        ))
                        continue
                    if eff_fam == "STM32H7" and st_c.startswith("BDMA_") and not d.request.strip().upper().startswith(_H7_D3_BDMA_PREFIXES):
                        findings.append(_dma_err(
                            d.request, st_c,
                            f"On STM32H7, {st_c} (DMAMUX2/D3 domain) cannot service D1/D2 peripheral {d.request}; use DMA1/DMA2_Stream0..7.",
                            [f"DMA1_Stream{i}" for i in range(4)], auto_fixable=False,
                        ))
                        continue
                    if eff_fam in ("ESP32-S3", "ESP32-C3") and re.fullmatch(r"GDMA_Channel\d+", st_c):
                        used_set.update({st_c, f"{st_c}_TX", f"{st_c}_RX"})
                        by_mux_st[f"{st_c}_TX"].append(d)
                        by_mux_st[f"{st_c}_RX"].append(d)
                    else:
                        used_set.add(st_c)
                        if m_gdir := re.fullmatch(r"(GDMA_Channel\d+)_(TX|RX)", st_c):
                            used_set.add(m_gdir.group(1))
                        by_mux_st[st_c].append(d)
                reallocated_ids: set[int] = set()
                for st_c, grp in sorted(by_mux_st.items()):
                    if len(grp) >= 2:
                        for extra_d in grp[1:]:
                            if id(extra_d) in reallocated_ids:
                                continue
                            reallocated_ids.add(id(extra_d))
                            req_u = extra_d.request.strip().upper()
                            if eff_fam == "STM32H7":
                                eligible = (
                                    [f"BDMA_Channel{i}" for i in range(8)]
                                    if req_u.startswith(_H7_D3_BDMA_PREFIXES)
                                    else [f"DMA{c}_Stream{i}" for c in (1, 2) for i in range(8)]
                                )
                                free_cands = [p for p in eligible if p not in used_set]
                            elif eff_fam in ("ESP32-S3", "ESP32-C3"):
                                max_g = 5 if eff_fam == "ESP32-S3" else 3
                                if req_u.endswith("_TX") or st_c.endswith("_TX"):
                                    free_cands = [f"GDMA_Channel{i}_TX" for i in range(max_g) if f"GDMA_Channel{i}_TX" not in used_set]
                                elif req_u.endswith("_RX") or st_c.endswith("_RX"):
                                    free_cands = [f"GDMA_Channel{i}_RX" for i in range(max_g) if f"GDMA_Channel{i}_RX" not in used_set]
                                else:
                                    free_cands = [
                                        f"GDMA_Channel{i}" for i in range(max_g)
                                        if f"GDMA_Channel{i}_TX" not in used_set and f"GDMA_Channel{i}_RX" not in used_set
                                    ]
                            else:
                                free_cands = [p for p in valid_pool if p not in used_set]
                            if free_cands:
                                chosen_free = free_cands[0]
                                used_set.add(chosen_free)
                                if eff_fam in ("ESP32-S3", "ESP32-C3") and re.fullmatch(r"GDMA_Channel\d+", chosen_free):
                                    used_set.update({f"{chosen_free}_TX", f"{chosen_free}_RX"})
                                dma_resolutions.append({
                                    "request": extra_d.request, "index": extra_d.index,
                                    "old_stream": _canonicalize_dma_stream(extra_d.controller_stream) or st_c,
                                    "old_channel": extra_d.channel,
                                    "new_stream": chosen_free, "new_channel": extra_d.channel,
                                    "reason": "dmamux_duplicate_channel",
                                })
                                findings.append(_dma_err(
                                    extra_d.request, st_c,
                                    f"Duplicate explicit DMAMUX/GDMA channel {st_c} shared by {grp[0].request} and {extra_d.request}; move {extra_d.request} to {chosen_free}.",
                                    [chosen_free], auto_fixable=True, stream=chosen_free,
                                ))
                            else:
                                findings.append(_dma_err(
                                    extra_d.request, st_c,
                                    f"Duplicate explicit DMAMUX/GDMA channel {st_c} with no free compatible channels remaining.",
                                    [], auto_fixable=False,
                                ))

    is_valid = not any(f.severity == "CRITICAL" for f in findings)
    return PinmuxValidationReport(
        mcu_name=eff_mcu,
        mcu_family=eff_fam,
        valid=is_valid,
        findings=findings,
        dma_resolutions=dma_resolutions,
    )


# --- 6. Hardware Remap Constraint Builder ---
def build_hardware_remap_constraints_from_firmware(
    spec_or_path: FirmwarePinmuxSpec | str | Path,
) -> dict[str, Any]:
    """Build PCB GPIO remap lock & DMA saturation constraints from an existing firmware pinmux spec."""
    spec = spec_or_path if isinstance(spec_or_path, FirmwarePinmuxSpec) else parse_firmware_pinmux(spec_or_path)
    eff_fam = spec.mcu_family or _infer_mcu_family(spec.mcu_name)
    pin_to_signal = {b.pin: b.signal for b in spec.bindings if b.pin and b.signal}
    active_reqs = sorted({d.request.strip().upper() for d in spec.dma_bindings if d.request.strip()})
    active_set = set(active_reqs)
    forbidden_dma: list[str] = []

    if eff_fam == "STM32F1" and spec.dma_bindings:
        occupied_chs = {
            _STM32F1_DMA_REQ_TO_CH.get(d.request.strip().upper(), "") or _canonicalize_dma_stream(d.controller_stream)
            for d in spec.dma_bindings
        } - {""}
        for cand_req, fixed_ch in sorted(_STM32F1_DMA_REQ_TO_CH.items()):
            if cand_req not in active_set and fixed_ch in occupied_chs:
                forbidden_dma.append(cand_req)
    elif eff_fam == "STM32F4" and spec.dma_bindings:
        _, base_unsolvable = _solve_stm32f4_bipartite_dma(spec.dma_bindings)
        for cand_req in sorted(_STM32F4_DMA_TABLE):
            if cand_req in active_set:
                continue
            probe_list = [*spec.dma_bindings, FirmwareDmaBinding(request=cand_req, controller_stream="", index="99")]
            _, probe_unsolvable = _solve_stm32f4_bipartite_dma(probe_list)
            if len(probe_unsolvable) > len(base_unsolvable):
                forbidden_dma.append(cand_req)

    return {
        "mcu_name": spec.mcu_name,
        "mcu_family": eff_fam,
        "locked_pins": sorted(spec.locked_pins),
        "signal_to_pin": dict(spec.signal_to_pin),
        "pin_to_signal": pin_to_signal,
        "active_dma_requests": active_reqs,
        "forbidden_dma_requests": sorted(forbidden_dma),
    }


# --- 7. Bidirectional Firmware Synchronizer & `git apply` Patch Generator ---
_POWER_GND_NETS = frozenset({
    "", "NC", "GND", "AGND", "DGND", "PGND", "VSS", "VSSA", "VDD", "VDDA",
    "VBAT", "VCC", "3V3", "+3V3", "+3.3V", "3.3V", "5V", "+5V", "1V8", "+1V8", "VBUS",
})


def _extract_pcb_mcu_pin_map(
    project_path: str | Path,
    eff_fam: str,
    eff_mcu: str,
) -> tuple[str, dict[str, str], dict[str, str], dict[str, str]]:
    """Extract `(mcu_part, net_to_pin, norm_net_to_pin, pin_to_net)` from an EasyEDA `.eprj3`/`.epcb2` project."""
    from ..eprj3.parser import find_epcb2_files, pad_belongs_to_comp_id, parse_epcb2

    p_obj = Path(project_path)
    try:
        epcb_files = find_epcb2_files(p_obj)
    except FileNotFoundError:
        if p_obj.is_file():
            epcb_files = find_epcb2_files(p_obj.parent)
        else:
            raise
    doc = parse_epcb2(epcb_files[0])

    best_cid = ""
    best_score = -1
    best_part = ""
    for cid, comp in doc.components.items():
        des = (comp.designator or "").strip().upper()
        val = str(comp.attrs.get("Value") or "").strip()
        mpn = str(comp.attrs.get("Manufacturer Part") or comp.attrs.get("LCSC Part Name") or "").strip()
        dev_raw = str(comp.attrs.get("DeviceName") or comp.attrs.get("Device") or comp.attrs.get("Name") or "").strip()
        fp_name = str(comp.attrs.get("FootprintName") or comp.attrs.get("Footprint") or "").strip()
        blob = f"{des} {val} {mpn} {dev_raw} {fp_name}".upper()
        pin_cnt = max(
            len(doc.component_pin_meta.get(cid, {})),
            sum(1 for pid in doc.pads if pad_belongs_to_comp_id(pid, cid)),
        )
        score = pin_cnt
        if des.startswith(("U", "IC", "MCU")):
            score += 20
        if any(tok in blob for tok in ("STM32", "ESP32", "RK35", "RP2040", "NRF52", "GD32", "CH32")):
            score += 200
        if eff_mcu and eff_mcu.upper() in blob:
            score += 150
        elif eff_fam and eff_fam.upper() in blob:
            score += 100
        if score > best_score:
            best_score = score
            best_cid = cid
            best_part = mpn or val or dev_raw or fp_name or des

    if not best_cid:
        return "", {}, {}, {}

    resolved_fam = eff_fam or _infer_mcu_family(best_part)
    ds_prof: McuDatasheetProfile | None = None
    for cand_part in (eff_mcu, best_part):
        if cand_part and ds_prof is None:
            try:
                ds_prof = ingest_mcu_datasheet(cand_part, allow_live_lcsc=False, download_pdf=False)
            except (FileNotFoundError, ValueError, OSError) as exc:
                _ = str(exc)

    pin_meta = doc.component_pin_meta.get(best_cid, {})
    pin_nets = doc.component_pin_nets.get(best_cid, {})
    pad_nums = set(pin_meta.keys()) | set(pin_nets.keys())
    pad_net_fallback: dict[str, str] = {}
    for pid, pad in doc.pads.items():
        if pad_belongs_to_comp_id(pid, best_cid):
            pad_nums.add(pad.num)
            if pad.net_name:
                pad_net_fallback[pad.num] = pad.net_name

    net_to_pin: dict[str, str] = {}
    norm_net_to_pin: dict[str, str] = {}
    pin_to_net: dict[str, str] = {}
    for p_num in sorted(pad_nums):
        meta = pin_meta.get(p_num, {})
        raw_pname = str(meta.get("name") or "").strip()
        if not raw_pname and ds_prof is not None and p_num in ds_prof.pins:
            raw_pname = ds_prof.pins[p_num].pin_name.split("/")[0]
        canon_p = canonicalize_pin_name(raw_pname or p_num, resolved_fam)
        net_s = str(pin_nets.get(p_num) or meta.get("net") or pad_net_fallback.get(p_num) or "").strip()
        if not canon_p or not net_s or net_s.upper() in _POWER_GND_NETS:
            continue
        net_to_pin[net_s] = canon_p
        pin_to_net[canon_p] = net_s
        for alias in (net_s.upper(), _normalize_logical_signal(net_s), _canonicalize_hw_peripheral_signal(net_s)):
            if alias:
                norm_net_to_pin.setdefault(alias, canon_p)

    return best_part, net_to_pin, norm_net_to_pin, pin_to_net


def _resolve_binding_migrations(
    spec: FirmwarePinmuxSpec,
    eff_fam: str,
    eff_mcu: str,
    project_path: str | Path | None,
    before_project_path: str | Path | None,
    pin_migrations: list[dict[str, str]] | dict[str, str] | None,
) -> tuple[dict[int, dict[str, Any]], list[dict[str, Any]]]:
    """Match PCB net/pin changes + explicit `pin_migrations` to `spec.bindings` indices, honoring locked pins."""
    planned: dict[int, dict[str, Any]] = {}

    if project_path is not None:
        _, after_n2p, after_norm2p, _ = _extract_pcb_mcu_pin_map(project_path, eff_fam, eff_mcu)
        before_p2n: dict[str, str] = {}
        if before_project_path is not None:
            _, _, _, before_p2n = _extract_pcb_mcu_pin_map(before_project_path, eff_fam, eff_mcu)

        for idx_b, b in enumerate(spec.bindings):
            new_p = ""
            if b.pin in before_p2n:
                moved_net = before_p2n[b.pin]
                new_p = after_n2p.get(moved_net, "")
            if not new_p:
                for cand_k in (
                    b.signal, b.label, b.peripheral_signal,
                    str(b.extra.get("prop_signal") or ""), str(b.extra.get("node_signal") or ""),
                    _normalize_logical_signal(b.signal), _normalize_logical_signal(b.label),
                    _canonicalize_hw_peripheral_signal(b.peripheral_signal or b.signal),
                ):
                    if cand_k:
                        hit = after_n2p.get(cand_k) or after_norm2p.get(cand_k.upper())
                        if hit:
                            new_p = hit
                            break
            if new_p and new_p != b.pin:
                planned[idx_b] = {
                    "binding_index": idx_b, "signal": b.signal, "old_pin": b.pin,
                    "new_pin": new_p, "new_af": "", "source": "pcb_project", "explicit": False,
                }

    # Merge explicit `pin_migrations` (overrides automatic PCB inference & allows explicit locked override)
    raw_items: list[dict[str, str]] = []
    if isinstance(pin_migrations, dict):
        for k_raw, v_raw in pin_migrations.items():
            k_s, v_s = str(k_raw).strip(), str(v_raw).strip()
            k_as_pin = canonicalize_pin_name(k_s, eff_fam)
            if any(b.pin == k_as_pin for b in spec.bindings):
                raw_items.append({"old_pin": k_as_pin, "new_pin": v_s})
            else:
                raw_items.append({"signal": k_s, "new_pin": v_s})
    elif isinstance(pin_migrations, list):
        raw_items = [dict(item) for item in pin_migrations]

    for item in raw_items:
        sig_q = str(item.get("signal") or "").strip()
        old_q_raw = str(item.get("old_pin") or "").strip()
        old_q = canonicalize_pin_name(old_q_raw, eff_fam) if old_q_raw else ""
        new_p = canonicalize_pin_name(str(item.get("new_pin") or ""), eff_fam)
        new_af = str(item.get("new_af") or "").strip()
        new_sig = str(item.get("new_signal") or "").strip()
        if not new_p:
            continue
        sig_qu = sig_q.upper()
        sig_q_norm = _normalize_logical_signal(sig_q) if sig_q else ""

        for idx_b, b in enumerate(spec.bindings):
            pin_ok = (not old_q) or (b.pin == old_q)
            if sig_q:
                aliases = {
                    b.signal.upper(), b.label.upper(), b.peripheral_signal.upper(),
                    _normalize_logical_signal(b.signal), _normalize_logical_signal(b.label),
                    _canonicalize_hw_peripheral_signal(b.peripheral_signal or b.signal),
                    str(b.extra.get("prop_signal") or "").upper(),
                    str(b.extra.get("node_signal") or "").upper(),
                    str(b.extra.get("c_ident") or "").upper(),
                } - {""}
                sig_ok = sig_qu in aliases or (bool(sig_q_norm) and sig_q_norm in aliases)
            else:
                sig_ok = bool(old_q)
            if pin_ok and sig_ok:
                planned[idx_b] = {
                    "binding_index": idx_b, "signal": b.signal, "old_pin": b.pin,
                    "new_pin": new_p, "new_af": new_af, "new_signal": new_sig,
                    "source": "explicit_migration", "explicit": True,
                }

    accepted: dict[int, dict[str, Any]] = {}
    skipped_locked: list[dict[str, Any]] = []
    for idx_b, mig in sorted(planned.items()):
        b = spec.bindings[idx_b]
        if mig["new_pin"] == b.pin and not mig.get("new_af"):
            continue
        if (b.locked or b.pin in spec.locked_pins) and not mig["explicit"]:
            skipped_locked.append({
                "signal": b.signal, "pin": b.pin, "attempted_new_pin": mig["new_pin"],
                "reason": "Pin is locked in firmware; pass explicit pin_migrations entry to override.",
            })
            continue
        mig["locked_override"] = bool(b.locked or b.pin in spec.locked_pins)
        accepted[idx_b] = mig

    return accepted, skipped_locked


_ADC_PIN_TO_F1_F4_CH: dict[str, int] = {p: ch for ch, p in _STM32F1_F4_ADC_CH_PIN.items()}


def _patch_ioc_text(
    orig_lf: str,
    spec: FirmwarePinmuxSpec,
    eff_fam: str,
    migrations: dict[int, dict[str, Any]],
    dma_resolutions: list[dict[str, Any]],
) -> tuple[str, list[dict[str, Any]]]:
    raw_pin_map: dict[str, tuple[str, dict[str, Any], FirmwarePinBinding]] = {}
    canon_pin_map: dict[str, str] = {}
    exti_renames: dict[str, str] = {}
    applied_list: list[dict[str, Any]] = []

    for idx_b, mig in migrations.items():
        b = spec.bindings[idx_b]
        new_pin = mig["new_pin"]
        raw_pin_map[b.raw_pin] = (new_pin, mig, b)
        canon_pin_map[b.pin] = new_pin
        if (m_ex := re.match(r"^GPXTI(\d+)$", b.signal.upper())) or (m_ex := re.match(r"^GPIO_EXTI(\d+)$", b.peripheral_signal.upper())):
            if m_np := re.match(r"^P[A-K](\d+)$", new_pin):
                exti_renames[m_ex.group(1)] = m_np.group(1)
        applied_list.append({
            "signal": b.signal, "old_pin": b.pin, "new_pin": new_pin,
            "old_af": b.af, "new_af": mig.get("new_af", ""), "source": mig["source"],
            "locked_override": mig.get("locked_override", False),
        })

    dma_by_req_idx: dict[tuple[str, str], dict[str, Any]] = {
        (str(r["request"]).upper(), str(r["index"])): r for r in dma_resolutions
    }
    has_channel_line: set[tuple[str, str]] = set()
    for ln in orig_lf.splitlines():
        if m_ch := re.match(r"^Dma\.([^.=]+)\.(\d+)\.Channel=", ln):
            has_channel_line.add((m_ch.group(1).upper(), m_ch.group(2)))

    dom_eol = "\r\n" if "\r\n" in orig_lf else "\n"
    migrated_dest_pins_u = {
        canonicalize_pin_name(new_p, eff_fam).upper()
        for new_p, _, _ in raw_pin_map.values()
        if new_p
    }
    out_lines: list[str] = []
    for raw_ln in orig_lf.splitlines(keepends=True):
        if raw_ln.endswith("\r\n"):
            body, nl = raw_ln[:-2], "\r\n"
        elif raw_ln.endswith("\n"):
            body, nl = raw_ln[:-1], "\n"
        elif raw_ln.endswith("\r"):
            body, nl = raw_ln[:-1], "\r"
        else:
            body, nl = raw_ln, ""
        m_kv = _IOC_KV_RE.match(body)
        if not m_kv or body.lstrip().startswith("#"):
            out_lines.append(raw_ln)
            continue

        raw_k, raw_v = m_kv.group(1), m_kv.group(2)
        if re.match(r"^Mcu\.Pin\d+$", raw_k):
            unesc_v = _unescape_ioc(raw_v.strip())
            v_canon = canonicalize_pin_name(unesc_v, eff_fam)
            if raw_v.strip() in raw_pin_map:
                new_p = raw_pin_map[raw_v.strip()][0]
                out_lines.append(f"{raw_k}={_escape_ioc_pin_key(new_p)}{nl}")
                continue
            if v_canon in canon_pin_map:
                out_lines.append(f"{raw_k}={_escape_ioc_pin_key(canon_pin_map[v_canon])}{nl}")
                continue
            if v_canon.upper() in migrated_dest_pins_u:
                continue

        if m_sh := re.match(r"^SH\.GPXTI(\d+)\.(\d+)$", raw_k):
            old_ex = m_sh.group(1)
            if old_ex in exti_renames:
                new_ex = exti_renames[old_ex]
                new_v = re.sub(rf"\bGPIO_EXTI{old_ex}\b", f"GPIO_EXTI{new_ex}", raw_v)
                out_lines.append(f"SH.GPXTI{new_ex}.{m_sh.group(2)}={new_v}{nl}")
                continue

        if m_dm := re.match(r"^Dma\.([^.=]+)\.(\d+)\.([A-Za-z0-9_]+)$", raw_k):
            req_raw, idx_s, prop_d = m_dm.group(1), m_dm.group(2), m_dm.group(3)
            if (res := dma_by_req_idx.get((req_raw.upper(), idx_s))) is not None:
                if prop_d == "Instance" and res.get("new_stream"):
                    if res.get("new_channel") and (req_raw.upper(), idx_s) not in has_channel_line:
                        sep_nl = nl or dom_eol
                        out_lines.append(f"Dma.{req_raw}.{idx_s}.Instance={res['new_stream']}{sep_nl}")
                        out_lines.append(f"Dma.{req_raw}.{idx_s}.Channel={res['new_channel']}{nl}")
                    else:
                        out_lines.append(f"Dma.{req_raw}.{idx_s}.Instance={res['new_stream']}{nl}")
                    continue
                if prop_d == "Channel" and res.get("new_channel"):
                    out_lines.append(f"Dma.{req_raw}.{idx_s}.Channel={res['new_channel']}{nl}")
                    continue

        if "." in raw_k:
            p_raw, prop = raw_k.split(".", 1)
            if p_raw in raw_pin_map:
                new_p, mig_d, b_obj = raw_pin_map[p_raw]
                new_v = raw_v
                if prop == "Signal":
                    if mig_d.get("new_signal"):
                        new_v = str(mig_d["new_signal"])
                    elif (m_ex_v := re.match(r"^(GPXTI|GPIO_EXTI)(\d+)$", raw_v.strip())) and (m_np := re.match(r"^P[A-K](\d+)$", new_p)):
                        new_v = f"{m_ex_v.group(1)}{m_np.group(2)}"
                    elif (
                        eff_fam in ("STM32F1", "STM32F4")
                        and (m_ad_v := re.match(r"^(ADC([12]?)_IN)(\d+)$", raw_v.strip()))
                        and new_p in _ADC_PIN_TO_F1_F4_CH
                    ):
                        new_v = f"{m_ad_v.group(1)}{_ADC_PIN_TO_F1_F4_CH[new_p]}"
                out_lines.append(f"{_escape_ioc_pin_key(new_p)}.{prop}={new_v}{nl}")
                _ = b_obj
                continue
            if _is_ioc_physical_pin_key(p_raw):
                p_canon_u = canonicalize_pin_name(_unescape_ioc(p_raw), eff_fam).upper()
                if p_canon_u in migrated_dest_pins_u:
                    continue

        out_lines.append(raw_ln)

    return "".join(out_lines), applied_list


def _patch_dts_text(
    orig_text: str,
    spec: FirmwarePinmuxSpec,
    eff_fam: str,
    migrations: dict[int, dict[str, Any]],
) -> tuple[str, list[dict[str, Any]]]:
    edits: list[tuple[int, int, str]] = []
    applied_list: list[dict[str, Any]] = []
    fam_tbl = _stm32_af_table_for_family(eff_fam, spec.mcu_name)

    for idx_b, mig in migrations.items():
        b = spec.bindings[idx_b]
        new_pin = mig["new_pin"]
        dts_kind = str(b.extra.get("dts_kind") or "")
        new_af = str(mig.get("new_af") or "").strip()

        if dts_kind == "rockchip_pin":
            m_rk = re.match(r"^GPIO(\d)_([A-D])([0-7])$", new_pin)
            if not m_rk:
                raise ValueError(f"Cannot format non-Rockchip pin '{new_pin}' into Rockchip DTS <bank RK_Pxx> tuple.")
            bp_s, bp_e = b.extra["bank_pin_span"]
            fn_s, fn_e = b.extra["func_span"]
            if not new_af:
                per_k = (b.peripheral_signal or b.signal).upper()
                rk_map = _RK3566_PERIPH_PINS.get(per_k) or _RK3566_PERIPH_PINS.get(per_k.split("_", 1)[0], {})
                new_af = rk_map.get(new_pin, b.af)
            raw_fn_orig = str(b.extra.get("raw_func") or "")
            if raw_fn_orig.upper().startswith("RK_FUNC_") and new_af.isdigit():
                fn_tok = "RK_FUNC_GPIO" if new_af == "0" else f"RK_FUNC_{new_af}"
            else:
                fn_tok = new_af
            edits.append((bp_s, bp_e, f"{m_rk.group(1)} RK_P{m_rk.group(2)}{m_rk.group(3)}"))
            if fn_tok and fn_tok != orig_text[fn_s:fn_e]:
                edits.append((fn_s, fn_e, fn_tok))

        elif dts_kind == "stm32_pinmux":
            m_st = re.match(r"^P([A-K])(1[0-5]|[0-9])$", new_pin)
            if not m_st:
                raise ValueError(f"Cannot format non-STM32 pin '{new_pin}' into STM32_PINMUX(...) macro.")
            p_s, p_e = b.extra["port_span"]
            n_s, n_e = b.extra["num_span"]
            a_s, a_e = b.extra["af_span"]
            if not new_af and fam_tbl:
                hw_s = _normalize_stm32_signal_for_lookup(b.peripheral_signal or b.signal, fam_tbl)
                cand_af = fam_tbl.get(hw_s, {}).get(new_pin, b.af)
                new_af = b.af if cand_af in ("DEFAULT", "REMAP") else cand_af
            new_af = new_af or b.af
            port_repl = f"'{m_st.group(1)}'" if b.extra.get("quoted_port", True) else m_st.group(1)
            edits.append((p_s, p_e, port_repl))
            edits.append((n_s, n_e, m_st.group(2)))
            if new_af and new_af != orig_text[a_s:a_e]:
                edits.append((a_s, a_e, new_af))

        elif dts_kind == "generic_pins":
            in_s, in_e = b.extra["inner_span"]
            old_raw = orig_text[in_s:in_e]
            repl = new_pin.lower() if old_raw.islower() else new_pin
            edits.append((in_s, in_e, repl))

        elif dts_kind == "gpio_prop":
            cp_s, cp_e = b.extra["ctrl_pin_span"]
            ctrl_orig = str(b.extra.get("ctrl") or "gpio")
            ptok_orig = str(b.extra.get("pin_tok") or "")
            if m_rk := re.match(r"^GPIO(\d)_([A-D])([0-7])$", new_pin):
                if ptok_orig.upper().startswith("RK_P"):
                    repl_cp = f"gpio{m_rk.group(1)} RK_P{m_rk.group(2)}{m_rk.group(3)}"
                else:
                    off_i = (ord(m_rk.group(2)) - ord("A")) * 8 + int(m_rk.group(3))
                    repl_cp = f"gpio{m_rk.group(1)} {off_i}"
            elif m_st := re.match(r"^P([A-K])(1[0-5]|[0-9])$", new_pin):
                m_cp = re.match(r"^(gpio|port|pio)(_?)([a-kA-K])$", ctrl_orig)
                if m_cp:
                    p_ch = m_st.group(1).lower() if m_cp.group(3).islower() else m_st.group(1)
                    repl_cp = f"{m_cp.group(1)}{m_cp.group(2)}{p_ch} {m_st.group(2)}"
                else:
                    repl_cp = f"gpio{m_st.group(1).lower()} {m_st.group(2)}"
            elif (g_num := _extract_gpio_index(new_pin)) is not None:
                if "ESP32" in eff_fam and ctrl_orig.lower() in ("gpio0", "gpio1"):
                    bank_i, off_i = (1, g_num - 32) if g_num >= 32 else (0, g_num)
                    repl_cp = f"gpio{bank_i} {off_i}"
                else:
                    repl_cp = f"{ctrl_orig} {g_num}"
            else:
                repl_cp = f"{ctrl_orig} {new_pin}"
            edits.append((cp_s, cp_e, repl_cp))

        applied_list.append({
            "signal": b.signal, "old_pin": b.pin, "new_pin": new_pin,
            "old_af": b.af, "new_af": new_af or b.af, "source": mig["source"],
            "locked_override": mig.get("locked_override", False),
        })

    patched = orig_text
    for s_off, e_off, repl_s in sorted(edits, key=lambda item: item[0], reverse=True):
        patched = patched[:s_off] + repl_s + patched[e_off:]
    return patched, applied_list


def _format_c_pin_token(new_pin: str, val_style: str) -> str:
    if val_style == "GPIO_NUM" and (g_idx := _extract_gpio_index(new_pin)) is not None:
        return f"GPIO_NUM_{g_idx}"
    if val_style == "INT" and (g_idx := _extract_gpio_index(new_pin)) is not None:
        return str(g_idx)
    if val_style == "PIN_PX" and re.match(r"^P[A-K](?:1[0-5]|[0-9])$", new_pin):
        return f"PIN_{new_pin}"
    if val_style == "STM32_PX" and re.match(r"^P[A-K](?:1[0-5]|[0-9])$", new_pin):
        return new_pin
    if val_style.startswith("PFX:") and (g_idx := _extract_gpio_index(new_pin)) is not None:
        return f"{val_style[4:]}{g_idx}"
    return new_pin


def _patch_c_header_text(
    orig_text: str,
    spec: FirmwarePinmuxSpec,
    migrations: dict[int, dict[str, Any]],
) -> tuple[str, list[dict[str, Any]]]:
    edits: list[tuple[int, int, str]] = []
    applied_list: list[dict[str, Any]] = []
    for idx_b, mig in migrations.items():
        b = spec.bindings[idx_b]
        new_pin = mig["new_pin"]
        s_off, e_off = b.span
        repl_tok = _format_c_pin_token(new_pin, str(b.extra.get("val_style") or ""))
        edits.append((s_off, e_off, repl_tok))
        applied_list.append({
            "signal": b.signal, "label": b.label, "old_pin": b.pin, "new_pin": new_pin,
            "old_token": orig_text[s_off:e_off], "new_token": repl_tok, "source": mig["source"],
            "locked_override": mig.get("locked_override", False),
        })

    patched = orig_text
    for s_off, e_off, repl_s in sorted(edits, key=lambda item: item[0], reverse=True):
        patched = patched[:s_off] + repl_s + patched[e_off:]
    return patched, applied_list


def _generate_board_pins_header(spec: FirmwarePinmuxSpec) -> str:
    eff_fam = spec.mcu_family or _infer_mcu_family(spec.mcu_name)
    lines = [
        "/* Auto-generated by rf-pilot-easyeda fw_pinmux_sync — DO NOT EDIT MANUALLY */",
        "#pragma once",
        "",
        f"/* Target MCU: {spec.mcu_name or eff_fam or 'GENERIC'} ({spec.format_kind}) */",
    ]
    seen_macros: set[str] = set()
    for b in spec.bindings:
        if not b.pin:
            continue
        raw_m = re.sub(r"[^A-Za-z0-9_]", "_", (b.label if spec.format_kind == "c_header" and b.label else f"PIN_{b.signal}").upper())
        macro = raw_m if not raw_m[0].isdigit() else f"PIN_{raw_m}"
        if macro in seen_macros:
            macro = f"{macro}_{b.pin}"
        seen_macros.add(macro)
        if "ESP32" in eff_fam and (g_idx := _extract_gpio_index(b.pin)) is not None:
            val_expr = f"GPIO_NUM_{g_idx}"
        else:
            val_expr = f'"{b.pin}"' if "RK35" in eff_fam else b.pin
        af_comment = f" /* {b.peripheral_signal or b.signal}{f' ({b.af})' if b.af else ''} */"
        lines.append(f"#define {macro:<28} {val_expr}{af_comment}")
    if spec.dma_bindings:
        lines.append("")
        lines.append("/* Active DMA Stream/Channel Allocations */")
        for d in spec.dma_bindings:
            ch_part = f" ({d.channel})" if d.channel else ""
            lines.append(f"/* DMA {d.request}: {d.controller_stream or 'UNASSIGNED'}{ch_part} */")
    lines.append("")
    return "\n".join(lines)


def _build_git_unified_diff(orig_raw: str, patched_raw: str, rel_filename: str) -> str:
    """Build a standard `git apply`-compatible unified diff preserving exact per-line LF/CRLF endings."""
    if orig_raw == patched_raw:
        return ""
    orig_lines = orig_raw.splitlines(keepends=True)
    patched_lines = patched_raw.splitlines(keepends=True)
    diff_iter = difflib.unified_diff(
        orig_lines,
        patched_lines,
        fromfile=f"a/{rel_filename}",
        tofile=f"b/{rel_filename}",
        lineterm="\n",
    )
    out_chunks: list[str] = [f"diff --git a/{rel_filename} b/{rel_filename}\n"]
    for chunk in diff_iter:
        if chunk.endswith("\n"):
            out_chunks.append(chunk)
        else:
            out_chunks.append(f"{chunk}\n\\ No newline at end of file\n")
    return "".join(out_chunks)


def _resolve_git_rel_path(fw_path: Path) -> str:
    resolved = fw_path.resolve()
    for parent in resolved.parents:
        if (parent / ".git").exists():
            return resolved.relative_to(parent).as_posix()
    return fw_path.name


def _render_sync_markdown_report(
    fw_path: Path,
    post_spec: FirmwarePinmuxSpec,
    applied_migrations: list[dict[str, Any]],
    dma_resolutions: list[dict[str, Any]],
    skipped_locked: list[dict[str, Any]],
    pre_report: PinmuxValidationReport,
    post_report: PinmuxValidationReport,
) -> str:
    lines = [
        "# Hardware-Firmware Pinmux Synchronization Report",
        "",
        f"- **Firmware Source**: `{fw_path.name}` (`{post_spec.format_kind}`)",
        f"- **Target MCU**: `{post_report.mcu_name or post_report.mcu_family or 'Generic'}`",
        f"- **Pre-Sync Validation**: `{'PASS' if pre_report.valid else 'FAIL'}` ({len(pre_report.findings)} findings)",
        f"- **Post-Sync Validation**: `{'PASS' if post_report.valid else 'FAIL'}` ({len(post_report.findings)} findings)",
        "",
        "## Pin Migrations Applied",
    ]
    if applied_migrations:
        for m in applied_migrations:
            lines.append(f"- `{m['signal']}`: `{m['old_pin']}` -> `{m['new_pin']}` (source: `{m['source']}`)")
    else:
        lines.append("- None")
    if dma_resolutions:
        lines.extend(["", "## Automatic DMA Conflict Resolutions"])
        for r in dma_resolutions:
            lines.append(f"- `{r['request']}`: `{r['old_stream']}` -> `{r['new_stream']}` (`{r.get('new_channel') or ''}`)")
    if skipped_locked:
        lines.extend(["", "## Locked Pins Preserved (Not Overridden)"])
        for sk in skipped_locked:
            lines.append(f"- `{sk['signal']}` on `{sk['pin']}` (attempted `{sk['attempted_new_pin']}`): {sk['reason']}")
    if post_report.findings:
        lines.extend(["", "## Post-Sync Validation Findings"])
        for f in post_report.findings:
            lines.append(f"- **[{f.severity}] `{f.code}`** (`{f.signal}` @ `{f.pin}`): {f.message}")
    lines.append("")
    return "\n".join(lines)


def sync_firmware_pinmux(
    firmware_path: str | Path,
    *,
    project_path: str | Path | None = None,
    before_project_path: str | Path | None = None,
    pin_migrations: list[dict[str, str]] | dict[str, str] | None = None,
    target_mcu: str = "",
    output_dir: str | Path | None = None,
    apply_in_place: bool = False,
) -> dict[str, Any]:
    """Synchronize firmware `.ioc`, `.dts`/`.dtsi`, or `pins.h` with PCB pin remaps and emit a `git apply` patch."""
    fw_path = Path(firmware_path)
    if not fw_path.is_file():
        raise FileNotFoundError(f"Firmware pinmux file not found: {fw_path}")

    orig_bytes = fw_path.read_bytes()
    orig_text = orig_bytes.decode("utf-8", errors="replace")
    has_bom = orig_text.startswith("\ufeff")
    orig_body = orig_text[1:] if has_bom else orig_text

    # Parse & patch directly on `orig_body` to preserve exact per-line mixed LF/CRLF endings!
    pre_spec = parse_firmware_pinmux(orig_body, format_hint=fw_path.suffix.lstrip("."), target_mcu=target_mcu)
    eff_mcu = target_mcu.strip() or pre_spec.mcu_name
    eff_fam = _infer_mcu_family(eff_mcu) or pre_spec.mcu_family

    pre_report = validate_pinmux_and_dma(pre_spec, target_mcu=eff_mcu)
    accepted_migs, skipped_locked = _resolve_binding_migrations(
        pre_spec, eff_fam, eff_mcu, project_path, before_project_path, pin_migrations
    )

    applied_dma_res = list(pre_report.dma_resolutions) if pre_spec.format_kind == "stm32_ioc" else []
    if pre_spec.format_kind == "stm32_ioc":
        patched_body, applied_migrations = _patch_ioc_text(orig_body, pre_spec, eff_fam, accepted_migs, applied_dma_res)
    elif pre_spec.format_kind == "devicetree_dts":
        patched_body, applied_migrations = _patch_dts_text(orig_body, pre_spec, eff_fam, accepted_migs)
    else:
        patched_body, applied_migrations = _patch_c_header_text(orig_body, pre_spec, accepted_migs)

    patched_text = ("\ufeff" if has_bom else "") + patched_body
    post_spec = parse_firmware_pinmux(patched_body, format_hint=pre_spec.format_kind, target_mcu=eff_mcu)
    post_report = validate_pinmux_and_dma(post_spec, target_mcu=eff_mcu)

    rel_name = _resolve_git_rel_path(fw_path)
    patch_text = _build_git_unified_diff(orig_text, patched_text, rel_name)
    board_pins_h = _generate_board_pins_header(post_spec)
    report_md = _render_sync_markdown_report(
        fw_path, post_spec, applied_migrations, applied_dma_res, skipped_locked, pre_report, post_report
    )

    artifacts: dict[str, str] = {}
    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        patch_file = out_p / "pinmux_diff.patch"
        hdr_file = out_p / "board_pins.h"
        patched_file = out_p / f"patched_{fw_path.name}"
        rep_file = out_p / "pinmux_sync_report.md"

        patch_file.write_bytes(patch_text.encode("utf-8"))
        hdr_file.write_bytes(board_pins_h.encode("utf-8"))
        patched_file.write_bytes(patched_text.encode("utf-8"))
        rep_file.write_bytes(report_md.encode("utf-8"))
        artifacts = {
            "patch_path": str(patch_file),
            "board_pins_h_path": str(hdr_file),
            "patched_firmware_path": str(patched_file),
            "report_md_path": str(rep_file),
        }

    critical_count = sum(1 for f in post_report.findings if f.severity == "CRITICAL")
    applied_in_place = False
    if apply_in_place and critical_count == 0 and orig_text != patched_text:
        fw_path.write_bytes(patched_text.encode("utf-8"))
        applied_in_place = True

    return {
        "firmware_path": str(fw_path),
        "format_kind": pre_spec.format_kind,
        "mcu_name": post_report.mcu_name or eff_mcu,
        "mcu_family": post_report.mcu_family or eff_fam,
        "valid": post_report.valid,
        "critical_count": critical_count,
        "changed": orig_text != patched_text,
        "applied_in_place": applied_in_place,
        "applied_migrations": applied_migrations,
        "dma_resolutions": applied_dma_res,
        "skipped_locked_migrations": skipped_locked,
        "pre_validation": pre_report.to_dict(),
        "post_validation": post_report.to_dict(),
        "pre_spec": pre_spec.to_dict(),
        "post_spec": post_spec.to_dict(),
        "patched_text": patched_text,
        "patch_text": patch_text,
        "board_pins_h": board_pins_h,
        "artifacts": artifacts,
    }
