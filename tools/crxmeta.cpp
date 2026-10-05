// SPDX-License-Identifier: LGPL-2.1-only
// crxmeta: prints the R5 Mark II CTMD CameraInfo fields of CR3 files, one line per file (tab separated, raw numbers),
// through the path form of the library (default) or the handle form (-h). -b also copies the raw block and prints
// its length and byte order. Used by the equivalence checks.
//
//   crxmeta [-h] [-b] file.CR3 ...
#include "crxfast/ctmd.h"

#include <cstdio>
#include <cstring>
#include <vector>

int main(int argc, char **argv)
{
    bool handle = false, block = false;
    int first = 1;
    for (; first < argc && argv[first][0] == '-'; first++) {
        if (!strcmp(argv[first], "-h")) handle = true;
        else if (!strcmp(argv[first], "-b")) block = true;
        else return fprintf(stderr, "usage: crxmeta [-h] [-b] file.CR3 ...\n"), 2;
    }
    if (crxfast_struct_size(CRXFAST_STRUCT_R5M2_META) != sizeof(crxfast_r5m2_meta))
        return fprintf(stderr, "struct size mismatch\n"), 3;
    for (int i = first; i < argc; i++) {
        crxfast_r5m2_meta m;
        memset(&m, 0xAA, sizeof(m));
        crxfast_handle *h = nullptr;
        if (handle && crxfast_open(argv[i], &h)) {
            printf("%s\topen-failed\t%s\n", argv[i], crxfast_last_error());
            continue;
        }
        int rc = handle ? crxfast_get_r5m2_meta(h, &m) : crxfast_r5m2_meta_path(argv[i], &m);
        if (rc) {
            printf("%s\trc=%d\n", argv[i], rc);
            if (h) crxfast_close(h);
            continue;
        }
        int32_t blen = 0, be = -1;
        if (block) {
            std::vector<uint8_t> buf(65536);
            int32_t st = handle ? crxfast_get_camera_info(h, buf.data(), (int32_t)buf.size(), &blen, &be)
                                : crxfast_camera_info_path(argv[i], buf.data(), (int32_t)buf.size(), &blen, &be);
            if (st < 0) blen = st;
        }
        printf(
            "%s\trc=0\tvalid=%u\tpot=%u\tct=%u\tburst=%u\tism=%d\tfmt=%u\tdir=%u\tpof=%u\twake=%u\tarea=%u,%u,%u,%u\t"
            "afrate=%u\tsubj=%u\ttarget=%u\tparts=%u\teye=%u\tblock=%d\tbe=%d\n",
            argv[i], m.valid, m.power_on_time, m.capture_time, m.burst_shot_number, m.image_stabilization_mode,
            m.format_file_number, m.power_on_directory_number, m.power_on_file_number, m.wake_file_number,
            m.af_tracking_area[0], m.af_tracking_area[1], m.af_tracking_area[2], m.af_tracking_area[3],
            m.af_sampling_rate, m.af_detected_subject, m.af_tracking_target, m.af_detected_parts, m.af_eye_used, blen,
            be);
        if (h) crxfast_close(h);
    }
    return 0;
}
