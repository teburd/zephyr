#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0
"""
Generate devicetree headers naming the trigger multiplexer inputs that can
trigger a DMA controller.

The trigger inputs of DMA channels are driven by trigger multiplexer groups.
A multiplexer group selects one of its inputs by number, and that number is
given in the DMA specifier of the peripheral that uses the channel. The PDL
device configuration header of each die lists the inputs of every group in an
en_*_trig_input_*_t enum whose enumerators carry the group number in bits 8
and up and the input number in bits 0 to 7, with the trigger signal name of
the reference manual in a comment:

    TRIG_IN_MUX_0_SCB_TX4 = 0x00000058u, /* scb[4].tr_tx_req */

The enumerator names differ between dies for the same signal, so each macro is
named after the signal instead and holds the input number only:

    #define IFX_PSC3_DW_TRIG_SCB4_TR_TX_REQ 0x58U /* scb[4].tr_tx_req */

The headers are written below dts/ of this module, which is a devicetree root,
so devicetree sources include them as <infineon/...>.

Usage
-----
    scripts/gen_trigmux_headers.py           write every header
    scripts/gen_trigmux_headers.py --check   fail if a header is not up to date
"""

import argparse
import re
import sys
from pathlib import Path

MODULE_ROOT = Path(__file__).resolve().parent.parent

# One header per die and DMA controller type: the PDL enum of the multiplexer
# group that drives the controller channels. Where several groups drive the
# channels of one controller type, they number their inputs the same way.
HEADERS = [
    {
        "output": "dts/infineon/psc3/psc3-dw-trigmux.h",
        "source": "mtb-pdl-cat1/devices/COMPONENT_CAT1B/include/psc3_config.h",
        "enum": "en_trig_input_pdma0_tr_t",
        "prefix": "IFX_PSC3_DW_TRIG_",
        "soc": "PSOC Control C3",
        "dma": "DataWire",
    },
    {
        "output": "dts/infineon/psc3/psc3m6-dw-trigmux.h",
        "source": "mtb-template-psc3m6/files/devices/include/psc3m6_config.h",
        "enum": "en_trig_input_pdma0_tr_t",
        "prefix": "IFX_PSC3M6_DW_TRIG_",
        "soc": "PSOC Control C3M6",
        "dma": "DataWire",
    },
    {
        "output": "dts/infineon/psc3/psc3m8-dw-trigmux.h",
        "source": "mtb-template-psc3m8/files/devices/include/psc3_p8_config.h",
        "enum": "en_trig_input_pdma0_tr_t",
        "prefix": "IFX_PSC3M8_DW_TRIG_",
        "soc": "PSOC Control C3M8",
        "dma": "DataWire",
    },
    {
        "output": "dts/infineon/pse84/pse84-dw-trigmux.h",
        "source": "mtb-template-pse8xxgp/files/devices/include/pse84_config.h",
        "enum": "en_peri0_trig_input_pdma0_tr_t",
        "prefix": "IFX_PSE84_DW_TRIG_",
        "soc": "PSOC Edge E84",
        "dma": "DataWire",
    },
    {
        "output": "dts/infineon/pse84/pse84-mdma-trigmux.h",
        "source": "mtb-template-pse8xxgp/files/devices/include/pse84_config.h",
        "enum": "en_peri1_trig_input_axidma0_tr_t",
        "prefix": "IFX_PSE84_MDMA_TRIG_",
        "soc": "PSOC Edge E84",
        "dma": "M-DMA (AXI DMAC)",
    },
]

ENUMERATOR = re.compile(
    r"^\s*[A-Za-z0-9_]+\s*=\s*(?P<value>0x[0-9A-Fa-f]+|\d+)[uU]?\s*,?\s*"
    r"/\*\s*(?P<signal>.*?)\s*\*/",
    re.MULTILINE,
)


def parse_enum(text, enum):
    """Return the (value, signal) pairs of a typedef enum, in order."""
    match = re.search(r"typedef\s+enum\s*\{(?P<body>[^}]*)\}\s*" + re.escape(enum) + r"\s*;", text)
    if match is None:
        raise ValueError(f"enum {enum} not found")

    entries = [(int(m["value"], 0), m["signal"]) for m in ENUMERATOR.finditer(match["body"])]
    if not entries:
        raise ValueError(f"enum {enum} has no enumerators")

    return entries


def macro_name(signal):
    """Derive a macro name from a trigger signal name, e.g. scb[4].tr_tx_req -> SCB4_TR_TX_REQ."""
    name = re.sub(r"^(\w+)\[(\d+)\]\.", r"\1\2.", signal)
    name = re.sub(r"\[(\d+)\]", r"_\1", name)
    name = name.replace(".", "_").upper()
    if re.fullmatch(r"[A-Z0-9_]+", name) is None:
        raise ValueError(f"cannot name signal {signal!r}")

    return name


def generate(header):
    """Return the text of one header."""
    source = MODULE_ROOT / header["source"]
    entries = parse_enum(source.read_text(), header["enum"])

    macros = []
    seen = set()
    for value, signal in entries:
        name = header["prefix"] + macro_name(signal)
        if name in seen:
            raise ValueError(f"{header['enum']}: duplicate macro {name}")
        seen.add(name)
        macros.append((name, value & 0xFF, signal))

    guard = "INFINEON_" + re.sub(
        r"[^A-Z0-9]", "_", header["output"].upper()[len("dts/infineon/") :]
    )
    guard += "_"
    width = max(len(name) for name, _, _ in macros)

    lines = [
        "/*",
        " * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,",
        " * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights"
        " reserved.",
        " *",
        " * SPDX-License-Identifier: Apache-2.0",
        " */",
        "",
        "/*",
        f" * Trigger multiplexer inputs that can trigger the {header['soc']}",
        f" * {header['dma']} channels: the input of the multiplexer group that drives",
        " * a channel trigger, given in the DMA specifier of the peripheral. Each macro",
        " * is named after the trigger signal of the reference manual.",
        " *",
        f" * Generated by scripts/gen_trigmux_headers.py from {header['enum']}",
        f" * in {Path(header['source']).name}. Do not edit.",
        " */",
        "",
        f"#ifndef {guard}",
        f"#define {guard}",
        "",
    ]
    lines += [
        f"#define {name:<{width}} 0x{value:02X}U /* {signal} */" for name, value, signal in macros
    ]
    lines += ["", f"#endif /* {guard} */", ""]

    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0].strip(),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="report headers that are not up to date instead of writing them",
    )
    args = parser.parse_args()

    stale = []
    for header in HEADERS:
        output = MODULE_ROOT / header["output"]
        text = generate(header)
        if args.check:
            if not output.is_file() or output.read_text() != text:
                stale.append(header["output"])
        else:
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(text)
            print(f"wrote {header['output']}")

    if stale:
        for path in stale:
            print(f"{path} is not up to date", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
