/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast io.cpp - file access.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

#ifndef _WIN32
#include <sys/stat.h>
#endif

namespace crx {

#ifdef _WIN32
crx_fd crx_fopen(const char *path)
{ return CreateFileA(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL); }
void crx_fclose(crx_fd fd) { CloseHandle(fd); }
int64_t crx_fsize(crx_fd fd)
{
    LARGE_INTEGER sz;
    return GetFileSizeEx(fd, &sz) ? (int64_t)sz.QuadPart : -1;
}
int64_t crx_pread(crx_fd fd, void *buf, size_t n, int64_t off)
{
    size_t done = 0;
    while (done < n) {
        OVERLAPPED ov;
        memset(&ov, 0, sizeof(ov));
        ov.Offset = (DWORD)((off + done) & 0xffffffffu);
        ov.OffsetHigh = (DWORD)((off + done) >> 32);
        DWORD want = (DWORD)_min(n - done, (size_t)(1u << 30)), got = 0;
        if (!ReadFile(fd, (char *)buf + done, want, &got, &ov)) {
            if (GetLastError() == ERROR_HANDLE_EOF) break;
            return done ? (int64_t)done : -1;
        }
        if (!got) break;
        done += got;
    }
    return (int64_t)done;
}
void crx_willneed(crx_fd, int64_t, int64_t) {}
#else
crx_fd crx_fopen(const char *path) { return open(path, O_RDONLY); }
void crx_fclose(crx_fd fd) { close(fd); }
int64_t crx_fsize(crx_fd fd)
{
    struct stat st;
    return fstat(fd, &st) == 0 ? (int64_t)st.st_size : -1;
}
int64_t crx_pread(crx_fd fd, void *buf, size_t n, int64_t off)
{
    size_t done = 0;
    while (done < n) {
        ssize_t r = pread(fd, (char *)buf + done, n - done, off + done);
        if (r < 0) return done ? (int64_t)done : -1;
        if (r == 0) break;
        done += (size_t)r;
    }
    return (int64_t)done;
}
/* Asks the kernel to start reading [off, off + n) into the page cache without waiting for it. */
void crx_willneed(crx_fd fd, int64_t off, int64_t n)
{
#if defined(POSIX_FADV_WILLNEED)
    (void)posix_fadvise(fd, (off_t)off, (off_t)n, POSIX_FADV_WILLNEED);
#elif defined(F_RDADVISE)
    struct radvisory ra;
    ra.ra_offset = (off_t)off;
    ra.ra_count = (int)_min(n, (int64_t)0x7fffffff);
    (void)fcntl(fd, F_RDADVISE, &ra);
#else
    (void)fd, (void)off, (void)n;
#endif
}
#endif

} // namespace crx
