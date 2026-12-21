#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host-only MT6797 CAM_A pass-1 parameter/CQ contract checks.

No kernel build or hardware access. Register values in the fabricated blocks are
sentinel data: the test checks their layout and transport, not tuning quality.
"""

import argparse
import re
from pathlib import Path

CHECKS = 0


def check(condition, message):
    global CHECKS
    CHECKS += 1
    if not condition:
        raise AssertionError(message)


def block_size(words):
    return 8 + ((words * 4 + 7) & ~7)


def command(reg, words):
    check(0 < words <= 1024 and reg < 0x4000 and not (reg & 3), "CQ range")
    return reg | ((reg >> 16) << 29) | ((words - 1) << 16)


class Sequence:
    """Independent model of the documented apply/retain/complete rules."""

    def __init__(self):
        self.queued = []
        self.cq_enabled = False
        self.armed = None
        self.active = None
        self.lsc_owner = None
        self.bpci_owner = None
        self.done = []

    def queue(self, name):
        self.queued.append(name)

    def arm(self):
        if self.armed is None and self.queued:
            self.armed = self.queued.pop(0)
            self.cq_enabled = True

    def replace(self, which, new):
        old = getattr(self, which)
        if old == new:
            return
        setattr(self, which, None)
        if (old is not None and old != self.active and
                old != self.lsc_owner and old != self.bpci_owner):
            self.done.append(old)
        if new is not None:
            setattr(self, which, new)

    def pass1_done(self):
        # Descriptor replacement is allowed only after the current frame.
        self.arm()
        if self.armed is None and self.cq_enabled:
            self.cq_enabled = False

    def sof(self, lsc=False, bpci=False, disable_lsc=False,
            disable_bpci=False):
        # cam_params_age_active(): only non-owner buffers leave immediately.
        old = self.active
        self.active = None
        if old is not None and old != self.lsc_owner and old != self.bpci_owner:
            self.done.append(old)
        if self.armed is not None:
            self.active = self.armed
            self.armed = None
            if lsc:
                self.replace("lsc_owner", self.active)
            elif disable_lsc:
                self.replace("lsc_owner", None)
            if bpci:
                self.replace("bpci_owner", self.active)
            elif disable_bpci:
                self.replace("bpci_owner", None)


class ControlFlow:
    """Model next-state and live control rebasing across queue/start/cancel."""

    OBC = 1
    BNR = 2
    RPG = 4

    def __init__(self):
        self.base_ctl = 0
        self.base_dma = 0
        self.actual_blocks = 0
        self.actual_bpci = False
        self.next_blocks = 0
        self.next_bpci = False
        self.queued = []
        self.armed = None
        self.active = None
        self.arm_values = None

    def prepare(self, blocks, table=False):
        if blocks & self.BNR and not table and not self.next_bpci:
            raise ValueError("first BPCI install has no table")
        if blocks & self.BNR:
            self.next_bpci = self.next_bpci or table
        else:
            self.next_bpci = False
        self.next_blocks = blocks
        self.queued.append((blocks, self.next_bpci))

    def rechain(self):
        config = self.armed or self.active
        self.next_blocks = (config[0] if config else self.actual_blocks)
        self.next_bpci = (config[1] if config else self.actual_bpci)

    def arm(self):
        if self.armed is not None or not self.queued:
            return
        self.armed = self.queued.pop(0)
        # This is the value written at arming, not serialized at prepare().
        self.arm_values = (self.base_ctl | self.armed[0], self.base_dma)

    def start(self, ctl, dma):
        self.base_ctl = ctl
        self.base_dma = dma
        self.arm()

    def sof(self):
        self.active = self.armed
        self.armed = None
        if self.active:
            self.actual_blocks = self.active[0]
            self.actual_bpci = self.active[1]

    def cancel(self):
        self.queued.clear()
        self.rechain()


class ReleaseModel:
    def __init__(self):
        self.releases = 0
        self.queue_released = False
        self.vdev = True

    def release(self):
        self.releases += 1
        self.queue_released = True

    def unregister(self):
        if self.queue_released:
            return
        self.release()
        self.vdev = False

    def remove(self):
        self.unregister()

    def fail_pad_link(self):
        self.release()
        self.vdev = False


def main():
    global CHECKS

    parser = argparse.ArgumentParser()
    parser.add_argument("--tree", type=Path,
                        default=Path(__file__).resolve().parents[4])
    args = parser.parse_args()
    root = args.tree
    cam = root / "drivers/media/platform/mediatek/mt6797-cam"
    uapi = root / "include/uapi/linux/media/mediatek/mt6797-isp-config.h"
    core = (cam / "mt6797-cam-p1-core.c").read_text()
    params = (cam / "mt6797-cam-p1-params.c").read_text()
    header = uapi.read_text()
    makefile = (cam / "Makefile").read_text()

    check("CAM_PAD_PARAMS" in (cam / "mt6797-cam-p1.h").read_text(),
          "missing subdev pad 4")
    check("CAM_PAD_PARAMS].flags = MEDIA_PAD_FL_SINK" in core,
          "params pad is not a sink")
    check("V4L2_CAP_META_OUTPUT" in params and "V4L2_BUF_TYPE_META_OUTPUT" in params,
          "not a metadata output node")
    check("mt6797-cam-p1-core.o mt6797-cam-p1-params.o" in makefile,
          "params object not linked")
    check("DIP" not in (cam / "Kconfig").read_text() and
          "mt6797-dip" not in makefile, "DIP leaked into pass-1 S2")
    videodev = (root / "include/uapi/linux/videodev2.h").read_text()
    check(re.search(r"V4L2_META_FMT_MT6797_ISP_PARAMS\s+v4l2_fourcc\('M', 'P', '1', 'P'\)",
                    videodev), "P1 params fourcc missing or collides with DIP M67P")
    check("CAM_PAD_PARAMS) = cam_stats_fmt" in core,
          "params subdev pad lacks metadata format")

    expected = {
        "RMG": (0x5A0, "CAM_RMG_HDR_CFG", 2),
        "RMM": (0x5C0, "CAM_RMM_OSC", 9),
        "OBC": (0x5F0, "CAM_OBC_OFFST0", 8),
        "RPG": (0x6C0, "CAM_RPG_SATU_1", 6),
        "RRZ": (0x6E0, "CAM_RRZ_CTL", 11),
        "AWB": (0x920, "CAM_AWB_WIN_ORG", 37),
        "AE": (0x9C0, "CAM_AE_HST_CTL", 32),
        "DBS": (0xB40, "CAM_DBS_SIGMA", 6),
    }
    for name, (reg, macro, words) in expected.items():
        check(f"[MT6797_ISP_BLK_{name}] = {{ {macro}, {words} }}" in params,
              f"missing {name} span")
        check(re.search(rf"@{name}[^\n]*{words}(?: words| register words)", header) or
              re.search(rf"@MT6797_ISP_BLK_{name}[^\n]*{words} words", header),
              f"{name} UAPI description")
        check(block_size(words) == 8 + ((4 * words + 7) & ~7),
              f"{name} ABI rounding")
        check(command(reg, words) == reg | ((words - 1) << 16),
              f"{name} descriptor encoding")

    check("{ CAM_BNR_BPC_CON, 0, 12 }" in params, "BPC span")
    check("{ CAM_BNR_NR1_CON, 12, 2 }" in params, "NR1 span")
    check("{ CAM_BNR_PDC_CON, 14, 16 }" in params, "PDC span")
    check("CAM_BNR_BPC_CON, 0, 12" in params and "CAM_BNR_PDC_CON, 14, 16" in params,
          "BNR split register lists")
    check("CAM_BNR_PDC_CON, 14, 16" in params and "CAM_BNR_NR1_CON, 12, 2" in params,
          "BNR words")
    check(re.search(r"CAM_BNR_BPC_CON\s+0x620", params) and
          re.search(r"CAM_BNR_NR1_CON\s+0x650", params) and
          re.search(r"CAM_BNR_PDC_CON\s+0x660", params), "BNR offsets")
    check("0x658" not in params and "0x65c" not in params and
          "0xb58" not in params, "reserved registers programmed")
    check("MT6797_ISP_BNR_BLOCK_SIZE(bpci_size)" in header and
          "MT6797_ISP_LSC_BLOCK_SIZE(xnum, ynum)" in header,
          "dynamic block size macros")
    check("MT6797_ISP_PARAMS_BLOCK_SIZE(words)" in header,
          "fixed block ABI macro")

    for x, y in ((1, 1), (15, 17), (31, 31)):
        size = (x + 1) * 64 * (y + 1)
        check(size <= 65536, "LSCI capacity")
        if (x, y) == (31, 31):
            check(size == 65536, "LSCI maximum")
    check("lsc->xnum > 31" in params and "lsc->ynum > 31" in params,
          "LSCI bounds")
    check("CAM_BPCI_XSIZE, bnr->bpci_size - 1" in params and
          "CAM_LSCI_XSIZE, table_size - 1" in params,
          "DMA sizes use bytes minus one")
    check("!bnr->bpci_size && !have_table" in params,
          "first BPCI install cannot have an empty table")
    check("cam_params_rechain(params);" in params and
          "params->next_blocks = params->armed ? params->armed->blocks" in params,
          "cancel must drop speculative next state")
    check("params->queue_released" in params and
          "vb2_video_unregister_device() releases the queue too" in params,
          "queue release must be idempotent")
    check("params->next_bpci = params->armed ? params->armed->effective_bpci" in params,
          "next BPCI derives only from surviving active/armed configs")
    check("params->actual_bpci = buf->effective_bpci;" in params,
          "surviving applied config feeds actual BPCI")
    start_streaming = params.index("static int cam_params_start_streaming")
    stop_streaming = params.index("static void cam_params_stop_streaming")
    check("cam_params_rechain(params);" in params[start_streaming:stop_streaming],
          "metadata-output start failure also drops speculative next state")
    arm_start = params.index("static void cam_params_arm(struct cam_params *params)")
    arm_end = params.index("static void cam_params_complete", arm_start)
    arm_source = params[arm_start:arm_end]
    check(arm_source.index("cam_params_ctl_en(params, buf->blocks)") <
          arm_source.index("CAM_CQ_THR0_BASE"),
          "controls must rebase before CQ base/descriptor write")
    check("buf->scratch[buf->dma_scratch] = cpu_to_le32(params->base_dma_en);" in arm_source,
          "live DMA_EN is written at actual arming")
    failure = params.index("ret = media_create_pad_link")
    failure_end = params.index("return 0;", failure)
    check("params->queue_released = true;" in params[failure:failure_end],
          "pad-link failure must mark the queue released")
    check("CAM_LSCI_STRIDE, stride" in params and
          "CAM_BPCI_STRIDE, bnr->bpci_size" in params,
          "DMA strides")
    check("seen & BIT(type)" in params, "duplicate types rejected")
    check("if (disable) {" in params and "header->size != sizeof(*header)" in params,
          "header-only disables")
    check("CAM_CQ_THR0_MODE_SOF" in params and
          "CAM_CQ_THR0_BASE" in params and "CAM_CQ_THR0_DESC_SIZE" in params,
          "SOF CQ setup")
    check("cam_params_sof(cam->params);" in core.split("cam->next_sequence++;", 1)[1],
          "SOF hook")
    check("cam_params_pass1_done(cam->params);" in core and
          "if (*params->running)\n\t\tcam_params_arm(params);" not in params,
          "QBUF may not race descriptor arming")

    seq = Sequence()
    seq.queue("A")
    seq.queue("B")
    seq.arm()  # Initial arming happens before the first frame only.
    check(seq.armed == "A" and seq.queued == ["B"], "initial arm")
    seq.sof()
    seq.pass1_done()
    check(seq.active == "A" and seq.armed == "B" and not seq.done,
          "first SOF applies A; PASS1_DON arms B")
    seq.sof()
    seq.pass1_done()
    check(seq.active == "B" and seq.done == ["A"],
          "second SOF completes A")
    seq.sof()
    seq.pass1_done()
    check(seq.active is None and seq.done == ["A", "B"],
          "plain buffers retire on following SOF")

    seq = Sequence()
    seq.queue("table")
    seq.arm()
    seq.sof(lsc=True)
    seq.pass1_done()
    seq.sof()
    seq.pass1_done()
    seq.sof()
    seq.pass1_done()
    check(seq.done == [] and seq.lsc_owner == "table" and seq.active is None,
          "LSCI owner retained with no updates")
    seq.queue("replacement")
    seq.pass1_done()
    seq.sof(lsc=True)
    check(seq.done == ["table"] and seq.lsc_owner == "replacement",
          "LSCI replacement retires previous owner")
    seq.sof()
    seq.pass1_done()
    check(seq.done == ["table"] and seq.lsc_owner == "replacement",
          "new owner still retained")
    seq.queue("disable")
    seq.pass1_done()
    seq.sof(disable_lsc=True)
    check(seq.done == ["table", "replacement"],
          "disable retires LSCI owner")

    seq = Sequence()
    seq.queue("both")
    seq.arm()
    seq.sof(lsc=True, bpci=True)
    seq.pass1_done()
    seq.sof()
    check(seq.done == [] and seq.lsc_owner == "both" and
          seq.bpci_owner == "both", "one buffer can own two tables")
    seq.queue("plain")
    seq.pass1_done()
    seq.sof()
    check(seq.done == [] and seq.lsc_owner == "both",
          "plain config does not clear table owners")
    seq.queue("lsc-only")
    seq.pass1_done()
    seq.sof(lsc=True)
    check(seq.done == ["plain"] and seq.bpci_owner == "both",
          "replacing one table cannot free its shared owner")
    seq.queue("drop-bpci")
    seq.pass1_done()
    seq.sof(disable_bpci=True)
    check(seq.done == ["plain", "both"],
          "last table owner frees the shared buffer")

    # Prequeue before start: no MMIO, then live stream controls at first arm.
    flow = ControlFlow()
    flow.prepare(flow.BNR, table=True)
    check(flow.arm_values is None, "prequeue must not arm or write DMA")
    flow.start(0x15000, 0x27)
    check(flow.arm_values == (0x15000 | flow.BNR, 0x27),
          "prequeued first config rebases DMA_EN/CTL_EN at start")
    flow.sof()
    check(flow.actual_bpci and flow.actual_blocks == flow.BNR,
          "first SOF commits the prequeued config")

    # A canceled uninstalled table cannot satisfy a later zero-table update.
    flow = ControlFlow()
    flow.prepare(flow.BNR, table=True)
    flow.cancel()
    check(not flow.next_bpci and not flow.actual_bpci,
          "cancel drops an uninstalled BPCI table from next state")
    try:
        flow.prepare(flow.BNR)
        raise AssertionError("canceled BPCI table leaked into later config")
    except ValueError:
        CHECKS += 1

    # Canceled blocks cannot leak, while active/armed state survives.
    flow = ControlFlow()
    flow.prepare(flow.OBC)
    flow.start(0, 0)
    flow.sof()
    flow.prepare(flow.RPG)
    flow.cancel()
    check(flow.next_blocks == flow.OBC and not flow.next_bpci,
          "cancel restores surviving active block state")
    flow.prepare(flow.BNR, table=True)
    flow.prepare(flow.RPG)
    flow.arm()
    flow.cancel()
    check(flow.next_blocks == flow.BNR and flow.next_bpci,
          "cancel drops only queued config, preserving armed state")

    # Normal unregister/remove and failed pad-link registration release once.
    release = ReleaseModel()
    release.unregister()
    release.unregister()
    release.remove()
    check(release.releases == 1, "normal unregister/remove releases exactly once")
    release = ReleaseModel()
    release.fail_pad_link()
    release.unregister()
    release.remove()
    check(release.releases == 1, "failed pad-link/remove releases exactly once")
    release = ReleaseModel()
    release.vdev = False
    release.unregister()
    release.remove()
    check(release.releases == 1, "unregistered queue releases exactly once")

    print(f"PASS: MT6797 CAM_A host contract ({CHECKS} checks); "
          "not compiled, not a device result")


if __name__ == "__main__":
    main()
