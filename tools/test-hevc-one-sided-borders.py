#!/usr/bin/env python3
"""Exercise the HEVC live border measurement on synthetic 8-bit tap surfaces."""

import ctypes
from pathlib import Path
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[1]
    driver = (root / "drivers/frame_provider/decoder/h265/vh265.c").read_text()
    start = driver.index("#define P3I_BORDER_BLACK_MAX")
    end = driver.index("/* Match Kodi's common ratios", start)
    helpers = driver[start:end]
    crop = driver[driver.index('static bool p3i_cropped_l5('):driver.index('static bool p3i_border_supported(')]
    publish = driver[driver.index('static void p3i_publish_frame_l5('):driver.index('static void p3i_measure_borders(')]
    wrapper = """
#include <stdbool.h>
#include <stdlib.h>
typedef unsigned char u8;
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
struct vframe_s {unsigned width,height; bool discard_dv_data;};
struct provider_active_area_req_s {
    const struct vframe_s *vf; bool valid; u8 clear_edges; unsigned short top,bottom,left,right;
};
struct hevc_state_s {
    bool dv_duallayer; unsigned short p3i_crop_width, p3i_crop_height;
    struct provider_active_area_req_s p3i_last_frame_area, p3i_frame_area[2];
};
""" + helpers + crop + publish + """
#include <assert.h>
void check_slots(void) {
    struct hevc_state_s state = {0};
    struct vframe_s vf[2] = {{3840,1744,0},{3840,2160,0}};
    unsigned int offsets[] = {170,170,0,0};
    assert(p3i_frame_l5_supported(&state, vf));
    state.dv_duallayer = true;
    assert(!p3i_frame_l5_supported(&state, vf));
    state.dv_duallayer = false;
    p3i_publish_frame_l5(&state,vf+1,1,true,true,offsets,0,0);
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,3,0);
    assert(!state.p3i_frame_area[0].valid && state.p3i_frame_area[0].clear_edges==3);
    assert(state.p3i_frame_area[1].valid && state.p3i_frame_area[1].top==170);
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,0,0);
    assert(state.p3i_frame_area[0].clear_edges==3); /* dark frame, no new evidence */
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,0,1);
    assert(state.p3i_frame_area[0].clear_edges==2);
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,0,2);
    assert(!state.p3i_frame_area[0].clear_edges);
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,3,0);
    vf->height=2024;
    p3i_publish_frame_l5(&state,vf,0,true,false,offsets,0,0);
    assert(!state.p3i_frame_area[0].clear_edges);
    p3i_publish_frame_l5(&state,vf,0,false,false,offsets,15,0);
    assert(!state.p3i_frame_area[0].clear_edges);
    p3i_publish_frame_l5(&state,vf+1,1,true,false,offsets,0,0);
    assert(!state.p3i_frame_area[1].valid);
}
u8 edge_evidence(const u8 *luma, int w, int h) {
    const struct p3i_border_edge edges[] = {
        {0,w,1,w,h}, {(h-1)*w,-w,1,w,h}, {0,1,w,h,w}, {w-1,-1,w,h,w}
    };
    unsigned int border[4];
    u8 clear = p3i_clear_edges(luma,edges);
    u8 bars = p3i_measure_edges(luma,edges,border) ? p3i_bar_edges(luma,edges,border) : 0;
    return clear | (bars << 4);
}

bool measure(const u8 *luma, int w, int h, int stride, unsigned int *border)
{
    const struct p3i_border_edge edges[4] = {
        {0, stride, 1, w, h}, {(h - 1) * stride, -stride, 1, w, h},
        {0, 1, stride, h, w}, {w - 1, -1, stride, h, w}
    };
    return p3i_measure_edges(luma, edges, border);
}
"""
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "edge.so"
        subprocess.run(["cc", "-std=c99", "-O2", "-shared", "-fPIC", "-x", "c", "-",
                        "-o", lib], input=wrapper, text=True, check=True)
        driver_lib = ctypes.CDLL(str(lib))
        driver_lib.check_slots()
        evidence = driver_lib.edge_evidence
        evidence.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int]
        evidence.restype = ctypes.c_ubyte
        for scale in (2, 4):
            w, h = 3840 // scale, 1744 // scale
            def edges(data):
                masks = evidence(bytes(data), w, h)
                return masks & 15, masks >> 4  # picture, confirmed bar

            picture = bytes([90]) * (w * h)
            assert edges(picture) == (15, 0)
            assert edges(bytes([16]) * (w * h)) == (0, 0)
            for rows in (1, 172 // scale):
                bar = bytes([16]) * (rows * w)
                assert edges(bar + picture[len(bar):]) == (14, 1 if rows > 1 else 0)
                assert edges(picture[:-len(bar)] + bar) == (13, 2 if rows > 1 else 0)
                bars = bytearray(bar + picture[len(bar):-len(bar)] + bar)
                assert edges(bars) == (12, 3 if rows > 1 else 0)
                if rows > 1:
                    # Isolated noise and a bright outer line both defeat the raw zero test.
                    for j in (1, 2):
                        bars[w // 4 + (w // 2) * j // 17] = 90
                    assert edges(bars)[0] == 12
                    bars[:w] = picture[:w]
                    assert edges(bars)[0] == 12
        measure = driver_lib.measure
        measure.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.POINTER(ctypes.c_uint)]
        measure.restype = ctypes.c_bool
        run_cases(measure)


def run_cases(measure):
    width, height, stride = 160, 96, 192

    def check(label, bounds, side=0, overlay=None, expected=True):
        top, bottom, left, right = bounds
        image = bytearray([255]) * (stride * height)
        for y in range(height):
            for x in range(width):
                active = top <= y < height - bottom and left <= x < width - right
                luma = 90 if active else 16
                # Coordinates along and inward from the selected edge.
                along = x if side < 2 else y
                depth = (y, height - 1 - y, x, width - 1 - x)[side]
                if overlay:
                    luma = overlay(along, depth, luma)
                image[y * stride + x] = luma
        offsets = (ctypes.c_uint * 4)()
        valid = measure(bytes(image), width, height, stride, offsets)
        assert valid == expected, (label, valid, tuple(offsets))
        if expected:
            assert tuple(offsets) == tuple(bounds), (label, tuple(offsets), bounds)

    def raised(along, depth, luma):
        return 20 if luma == 16 else luma

    check("full frame", [0, 0, 0, 0])
    check("unequal paired mattes", [10, 17, 8, 13])
    check("one tap of difference", [7, 8, 0, 0])
    for side in range(4):
        span = width if side < 2 else height
        bounds = [0] * 4
        bounds[side] = 7
        check("one-sided matte", bounds, side)
        for opposite in (0, 1):
            bounds[side ^ 1] = opposite
            for far_end in (False, True):
                def jersey(along, depth, luma):
                    pos = span - 1 - along if far_end else along
                    return 44 if pos < span // 4 and depth < 7 else luma
                check("picture inside band", bounds, side, jersey, False)
        bounds[side ^ 1] = 0

        def middle_only(along, depth, luma):
            if span // 4 <= along < 3 * span // 4 or depth > 10:
                return luma
            return 16
        check("boundary visible only in center", bounds, side, middle_only, False)
        check("isolated bright speck", bounds, side,
              lambda p, d, luma: 60 if p == span // 10 and d == 1 else luma)

        # A dim scene can look like two bars even when both center
        # boundaries have strong contrast. Exercise both axes and ends.
        def black_matte(along, depth, luma):
            if luma == 16:
                return 18
            return 20 if along < span // 4 and depth < 11 else luma

        for opposite in (7, 8, 10):
            bounds[side ^ 1] = opposite

            check("raised matte with wide boundary", bounds, side, raised)
            check("near-black matte beside dark picture", bounds, side, black_matte)
            for far_end in (False, True):
                def shadow(along, depth, luma):
                    pos = span - 1 - along if far_end else along
                    if pos < span // 4 and depth < 11:
                        return 20
                    return raised(along, depth, luma)
                check("raised band fades into picture", bounds, side, shadow, False)

        bounds[side ^ 1] = 0
        # The outer probes must fall inside the perpendicular mattes.
        across = 2 if side < 2 else 0
        bounds[across] = bounds[across + 1] = span // 5
        check("genuine one-sided matte with perpendicular mattes", bounds, side)
        bounds[side ^ 1] = 7
        check("raised paired mattes with perpendicular mattes", bounds, side, raised)


if __name__ == "__main__":
    main()
