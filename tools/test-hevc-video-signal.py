#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise the HEVC RPM colour-description handling with the host compiler."""

import os
from pathlib import Path
import re
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
source = (root / "drivers/frame_provider/decoder/h265/vh265.c").read_text()
mask = re.search(r"^#define VIDEO_SIGNAL_TYPE_AVAILABLE_MASK\s+\S+", source, re.M).group()
start = source.index("static u32 hevc_video_signal(")
helper = source[start:source.index("\n}", start) + 2]
test = """
#include <assert.h>
#include <stdint.h>
typedef uint32_t u32;
#define BIT(n) (1UL << (n))
""" + mask + "\n" + helper + """
int main(void)
{
    /* Untagged clips with chroma location data after the absent description. */
    assert(hevc_video_signal(0x34a4, 0x1000) == 0x34020202);
    assert(hevc_video_signal(0x34b6, 0x1000) == 0x34020202);
    assert(hevc_video_signal(0x34e1, 0x0000) == 0x34020202);

    /* Explicit BT.709, PQ and HLG. */
    assert(hevc_video_signal(0x3501, 0x0101) == 0x35010101);
    assert(hevc_video_signal(0x3509, 0x1009) == 0x35091009);
    assert(hevc_video_signal(0x3509, 0x1209) == 0x35091209);

    /* Vary format, range, presence flags, primaries and transfer function. */
    for (u32 v = 0; v <= 0xffff; ++v) {
        for (u32 t = 0; t <= 0xff; ++t) {
            u32 c = (t << 8) | 9;
            u32 expected = (v << 16) | c;
            if ((v & 0x2000) && !(v & 0x0100))
                expected = ((v & 0xff00) << 16) | 0x020202;
            assert(hevc_video_signal(v, c) == expected);
        }
    }
}
"""

with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "hevc-video-signal"
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all",
                    "-x", "c", "-", "-o", exe], input=test, text=True, check=True)
    subprocess.run([exe], check=True)
print("HEVC video signal checks passed")
