// Real-source Mac host C++ unit test for OPD2515 Iris4 (vpu40_1v) VideoProto
// Compiled with -fsanitize=address,undefined against production Opd2515VideoProto.h.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../board/opd2515/package/Opd2515VideoProto.h"
#include "../board/opd2515/package/qcom_iris/kernel/VtWire.h"

using namespace opd2515_video;

static void testHardwareConstants() {
    assert(kVpuBase == 0x02000000ULL);
    assert(kVideoCcBase == 0x020f0000ULL);
    assert(kCarveoutPhys == 0x9c800000ULL);
    assert(kCarveoutSize == 0x00800000ULL);
    assert(kVpuPasId == 9u);
    assert(kVpuIntId == 206u);
    assert(kVpuNumPipes == 1u);
    assert(kVpuSmmuActlr == 0x103u);
    assert(kAlorProtectRegions[0].cpId == 1u && kAlorProtectRegions[0].start == 0x01000000u && kAlorProtectRegions[0].size == 0x24800000u);
    assert(kAlorProtectRegions[1].cpId == 5u && kAlorProtectRegions[1].start == 0x25800000u && kAlorProtectRegions[1].size == 0xda400000u);
    assert(kAlorPresetRegs[0].offset == 0xb0088u && kAlorPresetRegs[0].value == 0u);
    assert(kAlorPresetRegs[7].offset == 0xa013cu && kAlorPresetRegs[7].value == 0x99u);
}

static void testUcRegionAndQueueWrap() {
    std::vector<uint8_t> uc(kHfiUcRegionBytes, 0x5au);
    initUcRegion(uc.data(), kVpuIovaBase);

    auto *qt = reinterpret_cast<HfiQueueTable *>(uc.data());
    assert(qt->tbl.size == 456u);
    assert(qt->tbl.qhdr0_offset == 0x120u);
    assert(qt->tbl.qhdr_size == 56u);
    assert(qt->tbl.num_q == 3u && qt->tbl.num_active_q == 3u);
    assert(qt->q[0].start_addr == kVpuIovaBase + kHfiQ0Offset);
    assert(qt->q[1].start_addr == kVpuIovaBase + kHfiQ1Offset);
    assert(qt->q[2].start_addr == kVpuIovaBase + kHfiQ2Offset);
    assert(qt->q[0].q_size == kHfiQueueDwords);
    assert(qt->q[0].rx_req == 1u && qt->q[1].rx_req == 1u && qt->q[2].rx_req == 0u);

    uint32_t sfr0 = 0, mmap0 = 0;
    memcpy(&sfr0, uc.data() + kHfiSfrOffset, 4);
    memcpy(&mmap0, uc.data() + kHfiMmapOffset, 4);
    assert(sfr0 == 4096u);
    assert(mmap0 == 1u);

    // Build SYS_INIT & IMAGE_VERSION and verify round-trip through ring including wrap-around
    uint8_t pkt[512];
    uint32_t initLen = buildSysInitPacket(pkt, sizeof(pkt), 1u, 10u);
    assert(initLen == 32u + 8u * 36u);
    assert(hfiQueueWrite(&qt->q[0], uc.data() + kHfiQ0Offset, pkt, initLen));
    assert(qt->q[0].write_idx == initLen / 4u);

    uint8_t rx[512];
    int got = hfiQueueRead(&qt->q[0], uc.data() + kHfiQ0Offset, rx, sizeof(rx));
    assert(got == static_cast<int>(initLen));
    assert(memcmp(pkt, rx, initLen) == 0);
    assert(qt->q[0].read_idx == qt->q[0].write_idx);
    assert(hfiQueueRead(&qt->q[0], uc.data() + kHfiQ0Offset, rx, sizeof(rx)) == 0);

    // Force wrap-around near end of queue
    qt->q[1].read_idx = kHfiQueueDwords - 10u;
    qt->q[1].write_idx = kHfiQueueDwords - 10u;
    uint32_t verLen = buildImageVersionPacket(pkt, sizeof(pkt), 2u, 20u);
    assert(verLen == 64u);
    assert(hfiQueueWrite(&qt->q[1], uc.data() + kHfiQ1Offset, pkt, verLen));
    assert(qt->q[1].write_idx == 6u); // wrapped: (N-10 + 16) % N = 6
    int gotWrap = hfiQueueRead(&qt->q[1], uc.data() + kHfiQ1Offset, rx, sizeof(rx));
    assert(gotWrap == static_cast<int>(verLen));
    assert(memcmp(pkt, rx, verLen) == 0);
    assert(qt->q[1].read_idx == 6u);
}

static void testParseSysResponse() {
    // Construct a mock firmware response with HFI_CMD_INIT + HFI_PROP_IMAGE_VERSION string
    uint8_t resp[256] = {};
    auto *hdr = reinterpret_cast<HfiHeader *>(resp);
    hdr->size = sizeof(HfiHeader);
    hdr->num_packets = 0;

    appendHfiPktU32(resp, sizeof(resp), kHfiCmdInit, kHfiFlagIsResponse, kHfiPayloadU32, 1u, 0u, true);

    const char *verStr = "vfw-4.0:rel0050-PROD_IRIS4_1P";
    const uint32_t slen = static_cast<uint32_t>(strlen(verStr) + 1u);
    const uint32_t aligned = (slen + 3u) & ~3u;
    HfiPacket vp = {};
    vp.size = static_cast<uint32_t>(sizeof(HfiPacket)) + aligned;
    vp.type = kHfiPropImageVersion;
    vp.flags = kHfiFlagIsResponse;
    vp.payload_info = kHfiPayloadString;
    memcpy(resp + hdr->size, &vp, sizeof(vp));
    memcpy(resp + hdr->size + sizeof(vp), verStr, slen);
    hdr->size += vp.size;
    hdr->num_packets += 1u;

    SysRespSummary sum = {};
    parseSysResponse(resp, hdr->size, sum);
    assert(sum.gotInitResp);
    assert(sum.gotImgVer);
    assert(sum.sysErrType == 0u);
    assert(sum.totalPackets == 2u);
    assert(strstr(sum.imgVersion, "vfw-4.0:rel0050-PROD_IRIS4_1P") != nullptr);
}

static void testVtWireBplistAndEncoderProps() {
    using namespace vtwire;
    // Independent authoritative Apple bplist00 vectors (NSPropertyListBinaryFormat_v1_0 / plistlib.FMT_BINARY).
    static const uint8_t kBpBitrate8M[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0x12, 0x00, 0x7a, 0x12, 0x00, 0x08, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d
    };
    static const uint8_t kBpFps2997[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0x23, 0x40, 0x3d, 0xf8, 0x51, 0xeb, 0x85, 0x1e,
        0xb8, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x11
    };
    static const uint8_t kBpDataRateLimits[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xa2, 0x01, 0x02, 0x12, 0x00, 0x13, 0x12, 0xd0,
        0x23, 0x3f, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x0b, 0x10, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19
    };
    static const uint8_t kBpDataRateHalfSec[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xa2, 0x01, 0x02, 0x12, 0x00, 0x07, 0xa1, 0x20,
        0x23, 0x3f, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x0b, 0x10, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19
    };
    static const uint8_t kBpEmulDict[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd6, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x5f, 0x10, 0x14, 0x41, 0x6c, 0x6c, 0x6f, 0x77, 0x46, 0x72, 0x61,
        0x6d, 0x65, 0x52, 0x65, 0x6f, 0x72, 0x64, 0x65, 0x72, 0x69, 0x6e, 0x67, 0x5e, 0x41, 0x76, 0x65,
        0x72, 0x61, 0x67, 0x65, 0x42, 0x69, 0x74, 0x52, 0x61, 0x74, 0x65, 0x5f, 0x10, 0x11, 0x45, 0x78,
        0x70, 0x65, 0x63, 0x74, 0x65, 0x64, 0x46, 0x72, 0x61, 0x6d, 0x65, 0x52, 0x61, 0x74, 0x65, 0x5f,
        0x10, 0x13, 0x4d, 0x61, 0x78, 0x4b, 0x65, 0x79, 0x46, 0x72, 0x61, 0x6d, 0x65, 0x49, 0x6e, 0x74,
        0x65, 0x72, 0x76, 0x61, 0x6c, 0x5f, 0x10, 0x1b, 0x4d, 0x61, 0x78, 0x4b, 0x65, 0x79, 0x46, 0x72,
        0x61, 0x6d, 0x65, 0x49, 0x6e, 0x74, 0x65, 0x72, 0x76, 0x61, 0x6c, 0x44, 0x75, 0x72, 0x61, 0x74,
        0x69, 0x6f, 0x6e, 0x58, 0x52, 0x65, 0x61, 0x6c, 0x54, 0x69, 0x6d, 0x65, 0x08, 0x12, 0x00, 0x5b,
        0x8d, 0x80, 0x23, 0x40, 0x4e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x78, 0x23, 0x40, 0x04,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09, 0x08, 0x15, 0x2c, 0x3b, 0x4f, 0x65, 0x83, 0x8c, 0x8d,
        0x92, 0x9b, 0x9d, 0xa6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xa7
    };
    static const uint8_t kBpForceKeyFrameDict[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd1, 0x01, 0x02, 0x5f, 0x10, 0x14, 0x45, 0x6e,
        0x63, 0x6f, 0x64, 0x65, 0x72, 0x46, 0x6f, 0x72, 0x63, 0x65, 0x4b, 0x65, 0x79, 0x66, 0x72, 0x61,
        0x6d, 0x65, 0x09, 0x08, 0x0b, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x23
    };
    static const uint8_t kBpForceKeyFrameFalse[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd1, 0x01, 0x02, 0x5f, 0x10, 0x14, 0x45, 0x6e,
        0x63, 0x6f, 0x64, 0x65, 0x72, 0x46, 0x6f, 0x72, 0x63, 0x65, 0x4b, 0x65, 0x79, 0x66, 0x72, 0x61,
        0x6d, 0x65, 0x08, 0x08, 0x0b, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x23
    };

    // 1. Integer & IEEE-754 float64/float32 decoding without FP instructions
    {
        BplistView bp;
        assert(bp.init(kBpBitrate8M, sizeof(kBpBitrate8M)));
        int64_t v = 0;
        assert(bp.readInt64(bp.top, v) && v == 8000000);
    }
    {
        BplistView bp;
        assert(bp.init(kBpFps2997, sizeof(kBpFps2997)));
        int64_t v = 0, ms = 0;
        assert(bp.readInt64(bp.top, v) && v == 30);
        assert(bp.readScaledNumber(bp.top, 1000, ms) && ms == 29970);
    }
    {
        // IEEE-754 float32 1.5f (0x3fc00000) and NaN/Inf rejection
        int64_t ms = 0;
        assert(BplistView::ieee32ToScaledInt(0x3fc00000u, 1000, ms) && ms == 1500);
        assert(!BplistView::ieee32ToScaledInt(0x7fc00000u, 1000, ms));
        assert(!BplistView::ieee32ToScaledInt(0x7f800000u, 1000, ms));
        assert(!BplistView::ieee64ToScaledInt(0x7ff8000000000000ull, 1, ms));
        assert(!BplistView::ieee64ToScaledInt(0x7ff0000000000000ull, 1, ms));
        assert(BplistView::ieee64ToScaledInt(0x0000000000000000ull, 1000, ms) && ms == 0);
    }

    // 2. DataRateLimits [bytes, seconds] -> bits/s
    {
        BplistView bp;
        assert(bp.init(kBpDataRateLimits, sizeof(kBpDataRateLimits)));
        int64_t bytes = 0, ms = 0;
        assert(bp.readRateLimitPair(bp.top, bytes, ms) && bytes == 1250000 && ms == 1000);
        assert((bytes * 8000) / ms == 10000000);
    }
    {
        BplistView bp;
        assert(bp.init(kBpDataRateHalfSec, sizeof(kBpDataRateHalfSec)));
        int64_t bytes = 0, ms = 0;
        assert(bp.readRateLimitPair(bp.top, bytes, ms) && bytes == 500000 && ms == 500);
        assert((bytes * 8000) / ms == 8000000);
    }

    // 3. emul dictionary (VTSessionSetProperties)
    {
        BplistView bp;
        assert(bp.init(kBpEmulDict, sizeof(kBpEmulDict)));
        int matched = 0;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "AverageBitRate")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 6000000); matched++; }
            else if (!strcmp(k, "ExpectedFrameRate")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 60); matched++; }
            else if (!strcmp(k, "MaxKeyFrameInterval")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 120); matched++; }
            else if (!strcmp(k, "MaxKeyFrameIntervalDuration")) { int64_t v = 0; assert(bp.readScaledNumber(vi, 1000, v) && v == 2500); matched++; }
            else if (!strcmp(k, "AllowFrameReordering")) { bool b = true; assert(bp.readBool(vi, b) && !b); matched++; }
            else if (!strcmp(k, "RealTime")) { bool b = false; assert(bp.readBool(vi, b) && b); matched++; }
        }));
        assert(matched == 6);
    }

    // 4. efrm ,fpr EncoderForceKeyframe (true & false)
    {
        BplistView bp;
        assert(bp.init(kBpForceKeyFrameDict, sizeof(kBpForceKeyFrameDict)));
        bool forced = false;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "EncoderForceKeyframe")) { bool b = false; if (bp.readBool(vi, b) && b) forced = true; }
        }));
        assert(forced);
    }
    {
        BplistView bp;
        assert(bp.init(kBpForceKeyFrameFalse, sizeof(kBpForceKeyFrameFalse)));
        bool forced = false;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "EncoderForceKeyframe")) { bool b = false; if (bp.readBool(vi, b) && b) forced = true; }
        }));
        assert(!forced);
    }

    // 5. Boundary & malformed/0xFF corruption inputs must fail cleanly without OOB reads
    {
        BplistView bp;
        assert(!bp.init(nullptr, 0));
        assert(!bp.init(kBpBitrate8M, 39));
        uint8_t allFF[64];
        memset(allFF, 0xff, sizeof(allFF));
        assert(!bp.init(allFF, sizeof(allFF)));
        memcpy(allFF, "bplist00", 8);
        assert(!bp.init(allFF, sizeof(allFF)));
        // Truncate valid dict by 1 byte -> trailer offset table becomes invalid
        assert(!bp.init(kBpEmulDict, sizeof(kBpEmulDict) - 1));
    }

    // 6. ProfileLevel parser, AutoLevel calculation, and esup wire round-trip (avc1 & hvc1)
    {
        ProfileLevelSpec spec = {};
        assert(parseProfileLevel("H264_High_AutoLevel", false, spec) && spec.profile == 4 && spec.level == -1);
        assert(parseProfileLevel("H264_Main_AutoLevel", false, spec) && spec.profile == 2 && spec.level == -1);
        assert(parseProfileLevel("H264_Baseline_3_1", false, spec) && spec.profile == 0 && spec.level == 9);
        assert(parseProfileLevel("H264_ConstrainedBaseline_AutoLevel", false, spec) && spec.profile == 1 && spec.level == -1);
        assert(parseProfileLevel("H264_ConstrainedHigh_AutoLevel", false, spec) && spec.profile == 17 && spec.level == -1);
        assert(parseProfileLevel("H264_High_5_2", false, spec) && spec.profile == 4 && spec.level == 16);
        assert(parseProfileLevel("HEVC_Main_AutoLevel", true, spec) && spec.profile == 0 && spec.level == -1);
        assert(!parseProfileLevel("HEVC_Main_AutoLevel", false, spec));
        assert(!parseProfileLevel("H264_High_AutoLevel", true, spec));
        assert(!parseProfileLevel("", false, spec));
        assert(!parseProfileLevel(nullptr, false, spec));
        assert(!parseProfileLevel("H264_Bogus_9_9", false, spec));

        // AutoLevel sizing (including OPD2515 native 2520x1680 @ 60fps screen recording)
        assert(autoH264Level(1920, 1080, 30) == 14u);
        assert(autoH264Level(2520, 1680, 30) == 14u);
        assert(autoH264Level(2520, 1680, 60) == 16u);
        assert(autoH264Level(3840, 2160, 60) == 16u);
        assert(autoH264Level(7680, 4320, 60) == 17u);
        assert(autoHevcLevel(2520, 1680, 60) == 7u);
        assert(autoHevcLevel(3840, 2160, 60) == 8u);
        assert(autoHevcLevel(7680, 4320, 60) == 11u);

        auto verifyEsup = [](bool hevc) {
            Plist p;
            const int sup = buildEncoderSupportedProperties(p, hevc);
            assert(p.ok() && sup >= 0);
            uint8_t msg[4096] = {};
            uint8_t uuid[16] = {1, 2, 3, 4};
            Writer w(msg, sizeof(msg));
            w.header(cc("esup"), FlagReply, uuid, 42);
            w.s32(cc(",err"), 0);
            w.plist(cc(",sup"), p, sup);
            assert(w.ok() && w.size() > 64 && w.size() < sizeof(msg));

            Param supParam;
            assert(param(msg, w.size(), cc(",sup"), supParam) && supParam.type == cc("=pls"));
            BplistView bp;
            assert(bp.init(supParam.value, supParam.size));

            bool sawProfile = false, sawVbv = false, sawPrimaries = false, sawEntropy = false, sawHw = false;
            bool sawTemporal = false;
            bool sawTargetProfile = false;
            const char *wantProfile = hevc ? "HEVC_Main_AutoLevel" : "H264_High_AutoLevel";
            assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
                if (!strcmp(k, "UsingHardwareAcceleratedVideoEncoder")) sawHw = true;
                else if (!strcmp(k, "VBVMaxBitRate")) sawVbv = true;
                else if (!strcmp(k, "ColorPrimaries")) sawPrimaries = true;
                else if (!strcmp(k, "H264EntropyMode")) sawEntropy = true;
                else if (!strcmp(k, "AllowTemporalCompression")) {
                    bool sawBool = false, sawRw = false;
                    assert(bp.forEachDict(vi, [&](const char *tk, uint64_t tvi) {
                        char sval[32] = "";
                        if (!strcmp(tk, "PropertyType")) {
                            assert(bp.readString(tvi, sval, sizeof sval) && !strcmp(sval, "Boolean"));
                            sawBool = true;
                        } else if (!strcmp(tk, "ReadWriteStatus")) {
                            assert(bp.readString(tvi, sval, sizeof sval) && !strcmp(sval, "ReadWrite"));
                            sawRw = true;
                        }
                    }));
                    assert(sawBool && sawRw);
                    sawTemporal = true;
                }
                else if (!strcmp(k, "ProfileLevel")) {
                    sawProfile = true;
                    bool sawEnum = false, sawRw = false, sawList = false;
                    assert(bp.forEachDict(vi, [&](const char *pk, uint64_t pvi) {
                        char sval[64] = "";
                        if (!strcmp(pk, "PropertyType")) {
                            assert(bp.readString(pvi, sval, sizeof sval) && !strcmp(sval, "Enumeration"));
                            sawEnum = true;
                        } else if (!strcmp(pk, "ReadWriteStatus")) {
                            assert(bp.readString(pvi, sval, sizeof sval) && !strcmp(sval, "ReadWrite"));
                            sawRw = true;
                        } else if (!strcmp(pk, "SupportedValueList")) {
                            sawList = true;
                            uint64_t off = 0, cnt = 0, at = 0;
                            assert(bp.objectOffset(pvi, off) && (bp.p[off] & 0xf0u) == 0xa0u);
                            assert(bp.readCount(off, cnt, at));
                            assert(cnt == (hevc ? 1u : 33u));
                            for (uint64_t i = 0; i < cnt; ++i) {
                                uint64_t ref = 0;
                                assert(bp.readBe(at + i * bp.refSize, bp.refSize, ref));
                                char item[64] = "";
                                assert(bp.readString(ref, item, sizeof item));
                                if (!strcmp(item, wantProfile)) sawTargetProfile = true;
                            }
                        }
                    }));
                    assert(sawEnum && sawRw && sawList);
                }
            }));
            assert(sawHw && sawProfile && sawVbv && sawPrimaries && sawTemporal && sawTargetProfile);
            assert(sawEntropy == !hevc);
        };
        verifyEsup(false);
        verifyEsup(true);
    }

    // 7. tinyPlist int64 + appendDecodedPictureBuffer wire validation (VCPRealtimeEncoder 0x108ce8 + VideoToolbox CopyCFDictionary)
    {
        // tinyPlist int64 round-trip via BplistView
        const int64_t samples[] = {0, 1, 682, 1024, 90000, -1, 1000000000LL};
        for (int64_t want : samples) {
            uint8_t bpBuf[128] = {};
            const uint32_t bpLen = tinyPlist(bpBuf, sizeof bpBuf, 'i', &want, sizeof want);
            assert(bpLen == 50u);
            BplistView bp;
            assert(bp.init(bpBuf, bpLen));
            int64_t got = 0x5555;
            assert(bp.readInt64(bp.top, got) && got == want);
        }

        // VCPRealtimeEncoder DPB tracking: parseEncodeFrameOptions + updateEncoderDpb + appendDecodedPictureBuffer
        DpbRef tracked[MaxDpbRefs] = {};
        DpbRef prior[MaxDpbRefs] = {};
        uint32_t trackedCount = 0, ltFromIdr = 0;

        // Frame 0: IDR with UserFrameType=3 + MarkCurrentFrameAsLTR=true (no SetDPB)
        {
            Plist fp;
            const int fk[2] = {fp.string("UserFrameType"), fp.string("MarkCurrentFrameAsLTR")};
            const int fv[2] = {fp.integer(3), fp.boolean(true)};
            const int ftop = fp.dict(fk, fv, 2);
            uint8_t fpBuf[512] = {};
            const uint32_t fpLen = fp.write(ftop, fpBuf, sizeof fpBuf);
            assert(fpLen > 0);
            BplistView bp;
            assert(bp.init(fpBuf, fpLen));
            DpbFrameOpts opts = {};
            parseEncodeFrameOptions(bp, bp.top, opts);
            assert(opts.forceKeyFrame && opts.isIdr && opts.markAsLtr && !opts.nonRef && !opts.hasSetDpb);

            DpbRef cur = {};
            const uint32_t pc = updateEncoderDpb(tracked, trackedCount, ltFromIdr, opts, true,
                                                 0u, 0u, 1000LL, 90000, cur, prior);
            assert(pc == 0u && trackedCount == 1u && ltFromIdr == 1u);
            assert(cur.frameNumber == 0u && cur.referenceType == 2u);
            assert(tracked[0].frameNumber == 0u && tracked[0].referenceType == 2u);
        }

        // Frame 1: P-frame referencing LTR frame 0 via SetDPB, MarkCurrentFrameAsLTR=false -> ReferenceType=1 (short_term)
        DpbRef cur1 = {};
        uint32_t pc1 = 0;
        {
            Plist fp;
            const int rk[5] = {fp.string("FrameNumber"), fp.string("FrameNumberFromIDR"), fp.string("ReferenceType"),
                               fp.string("PresentationTimestamp"), fp.string("PTSTimescale")};
            const int rv[5] = {fp.integer(0), fp.integer(0), fp.integer(2), fp.integer(1000), fp.integer(90000)};
            const int ref0 = fp.dict(rk, rv, 5);
            const int arr = fp.array(&ref0, 1);
            const int sk[1] = {fp.string("DPBReferenceFrames")};
            const int sv[1] = {arr};
            const int setDpb = fp.dict(sk, sv, 1);
            const int fk[2] = {fp.string("UserFrameType"), fp.string("SetDPB")};
            const int fv[2] = {fp.integer(1), setDpb};
            const int ftop = fp.dict(fk, fv, 2);
            uint8_t fpBuf[1024] = {};
            const uint32_t fpLen = fp.write(ftop, fpBuf, sizeof fpBuf);
            assert(fpLen > 0);
            BplistView bp;
            assert(bp.init(fpBuf, fpLen));
            DpbFrameOpts opts = {};
            parseEncodeFrameOptions(bp, bp.top, opts);
            assert(!opts.forceKeyFrame && !opts.isIdr && !opts.markAsLtr && opts.hasSetDpb && opts.setDpbCount == 1u);
            assert(opts.setDpbRefs[0].frameNumber == 0u && opts.setDpbRefs[0].referenceType == 2u);

            pc1 = updateEncoderDpb(tracked, trackedCount, ltFromIdr, opts, false,
                                   1u, 1u, 4000LL, 90000, cur1, prior);
            assert(pc1 == 1u && trackedCount == 2u && ltFromIdr == 1u);
            assert(cur1.frameNumber == 1u && cur1.referenceType == 1u);
            assert(prior[0].frameNumber == 0u && prior[0].referenceType == 2u);
        }

        // Frame 2: LTR replacement (FrameNumForLTRToReplace=0) evicts frame 0, keeps frame 1, adds frame 2 as LTR
        {
            Plist fp;
            const int fk[3] = {fp.string("UserFrameType"), fp.string("MarkCurrentFrameAsLTR"), fp.string("FrameNumForLTRToReplace")};
            const int fv[3] = {fp.integer(1), fp.boolean(true), fp.integer(0)};
            const int ftop = fp.dict(fk, fv, 3);
            uint8_t fpBuf[512] = {};
            const uint32_t fpLen = fp.write(ftop, fpBuf, sizeof fpBuf);
            assert(fpLen > 0);
            BplistView bp;
            assert(bp.init(fpBuf, fpLen));
            DpbFrameOpts opts = {};
            parseEncodeFrameOptions(bp, bp.top, opts);
            assert(opts.markAsLtr && opts.replaceLtrFrame == 0);

            DpbRef cur2 = {};
            DpbRef prior2[MaxDpbRefs] = {};
            const uint32_t pc2 = updateEncoderDpb(tracked, trackedCount, ltFromIdr, opts, false,
                                                  2u, 2u, 7000LL, 90000, cur2, prior2);
            assert(pc2 == 1u && prior2[0].frameNumber == 1u && prior2[0].referenceType == 1u);
            assert(cur2.frameNumber == 2u && cur2.referenceType == 2u);
            assert(trackedCount == 2u && ltFromIdr == 2u);
        }

        // appendDecodedPictureBuffer inside an sary->aray->dict sample-attachments container (cur1 + prior[0])
        uint8_t buf[8192] = {};
        AtomOut a(buf, sizeof buf);
        const uint32_t attDict = a.begin(cc("dict"));
        appendDecodedPictureBuffer(a, cur1, prior, pc1, 1u, 1024u, 682u);
        a.end(attDict);
        assert(a.ok() && a.size() > 512u && a.size() < 6000u);

        auto readStrKey = [](const Atom &atom, char *out, size_t cap) -> bool {
            if (atom.type != cc("strk")) return false;
            BplistView bp;
            return bp.init(atom.body, atom.size) && bp.readString(bp.top, out, cap);
        };
        auto readIntVal = [](const Atom &atom, int64_t &out) -> bool {
            if (atom.type != cc("nmbv")) return false;
            BplistView bp;
            return bp.init(atom.body, atom.size) && bp.readInt64(bp.top, out);
        };
        auto walkDict = [&](const Atom &dictAtom, auto &&fn) {
            assert(dictAtom.type == cc("dict"));
            const uint8_t *p = dictAtom.body, *end = dictAtom.body + dictAtom.size;
            Atom kv;
            int count = 0;
            while (next(p, end, kv)) {
                assert(kv.type == cc("keyv"));
                const uint8_t *kp = kv.body, *kend = kv.body + kv.size;
                Atom kAtom, vAtom;
                assert(next(kp, kend, kAtom) && next(kp, kend, vAtom) && kp == kend);
                char key[64] = "";
                assert(readStrKey(kAtom, key, sizeof key));
                fn(key, vAtom);
                ++count;
            }
            assert(p == end);
            // Critical: macOS VideoToolbox _vtParavirtualizationAtomDataReaderCopyCFDictionary rejects empty dicts!
            assert(count > 0);
        };

        const uint8_t *topP = buf, *topEnd = buf + a.size();
        Atom rootDict;
        assert(next(topP, topEnd, rootDict) && topP == topEnd);

        bool sawDpb = false;
        walkDict(rootDict, [&](const char *k, const Atom &v) {
            assert(!strcmp(k, "DecodedPictureBuffer"));
            sawDpb = true;
            int topFields = 0;
            walkDict(v, [&](const char *dk, const Atom &dv) {
                int64_t iv = -999;
                if (!strcmp(dk, "FrameNumberFromIDR")) { assert(readIntVal(dv, iv) && iv == 1); topFields |= 1; }
                else if (!strcmp(dk, "LongTermFrameNumberFromIDR")) { assert(readIntVal(dv, iv) && iv == 1); topFields |= 2; }
                else if (!strcmp(dk, "HowManyShortTermFromIDR")) { assert(readIntVal(dv, iv) && iv == 1); topFields |= 4; }
                else if (!strcmp(dk, "NumberOfReferenceFrames")) { assert(readIntVal(dv, iv) && iv == 1); topFields |= 8; }
                else if (!strcmp(dk, "DPBReferenceFrames")) {
                    assert(dv.type == cc("aray"));
                    const uint8_t *ap = dv.body, *aend = dv.body + dv.size;
                    Atom elem0, elem1;
                    assert(next(ap, aend, elem0) && next(ap, aend, elem1) && ap == aend);
                    auto verifyElem = [&](const Atom &elem, int64_t wantFn, int64_t wantIdr, int64_t wantRt, int64_t wantPts) {
                        int refFields = 0;
                        walkDict(elem, [&](const char *rk, const Atom &rv) {
                            int64_t riv = -999;
                            if (!strcmp(rk, "FrameNumber")) { assert(readIntVal(rv, riv) && riv == wantFn); refFields |= 1; }
                            else if (!strcmp(rk, "FrameNumberFromIDR")) { assert(readIntVal(rv, riv) && riv == wantIdr); refFields |= 2; }
                            else if (!strcmp(rk, "ReferenceType")) { assert(readIntVal(rv, riv) && riv == wantRt); refFields |= 4; }
                            else if (!strcmp(rk, "PresentationTimestamp")) { assert(readIntVal(rv, riv) && riv == wantPts); refFields |= 8; }
                            else if (!strcmp(rk, "PTSTimescale")) { assert(readIntVal(rv, riv) && riv == 90000); refFields |= 16; }
                            else if (!strcmp(rk, "SWRCMetaData")) {
                                bool sawAck = false;
                                walkDict(rv, [&](const char *sk, const Atom &sv) {
                                    int64_t svv = -1;
                                    assert(!strcmp(sk, "Acknowledged") && readIntVal(sv, svv) && svv == 0);
                                    sawAck = true;
                                });
                                assert(sawAck);
                                refFields |= 32;
                            } else if (!strcmp(rk, "OriginalBuffer") || !strcmp(rk, "RVRABuffer")) {
                                int dims = 0;
                                walkDict(rv, [&](const char *bk, const Atom &bv) {
                                    int64_t bvv = -1;
                                    if (!strcmp(bk, "Width")) { assert(readIntVal(bv, bvv) && bvv == 1024); dims |= 1; }
                                    else if (!strcmp(bk, "Height")) { assert(readIntVal(bv, bvv) && bvv == 682); dims |= 2; }
                                });
                                assert(dims == 3);
                                refFields |= (!strcmp(rk, "OriginalBuffer") ? 64 : 128);
                            }
                        });
                        assert(refFields == 255);
                    };
                    verifyElem(elem0, 1, 1, 1, 4000LL);
                    verifyElem(elem1, 0, 0, 2, 1000LL);
                    topFields |= 16;
                }
            });
            assert(topFields == 31);
        });
        assert(sawDpb);
    }
}

int main() {
    testHardwareConstants();
    testUcRegionAndQueueWrap();
    testParseSysResponse();
    testVtWireBplistAndEncoderProps();
    std::printf("PASS: video_host_test (Iris4 alor regs + HFI Gen2 queues/wrap + SysInit/ImgVer + VtWire bplist00 ASan+UBSan 100%% OK)\n");
    return 0;
}
