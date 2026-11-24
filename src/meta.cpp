/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast meta.cpp - the CR3 metadata reader: the CMT1 / CMT2 / CMT3 TIFF blocks of the CR3 header and the Canon
 * binary sub-directories in them, written as JSON text (crxfast/meta.h).
 *
 * A port of the Python reader of the Magpie viewer (field/fastmeta.py and the CR3 parts of field/r5m2tags.py), which
 * was checked against exiftool on thousands of frames; the conversions, conditions and tag priorities follow ExifTool
 * 13.59 (Phil Harvey; see NOTICE.md), whose Canon tables are the source of src/meta_tables.cpp.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "crxfast/afring.h"
#include "crxfast/meta.h"

#include "internal.h"
#include "meta_tables.h"

#include <cmath>

namespace crx {

namespace {

const size_t HEAD_READ = 768 * 1024; /* bytes of the file read first to find the end of the header */
const size_t HEAD_MORE = 64 * 1024;  /* slack read past the last box that was seen whole */
const size_t XMP_SCAN = 65536;       /* bytes of an XMP packet searched for tags that share names with these tags */

/* Thrown when the reader is unsure (CRXFAST_META_UNSUPPORTED); the message goes to crxfast_last_error(). */
struct Unsupported {
    std::string why;
};

/* ---- byte access */

CRX_INLINE uint32_t ld16(const uint8_t *p, bool be)
{ return be ? ((uint32_t)p[0] << 8 | p[1]) : ((uint32_t)p[1] << 8 | p[0]); }
CRX_INLINE uint32_t ld32(const uint8_t *p, bool be)
{
    return be ? ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3])
              : ((uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0]);
}

/* ---- JSON text */

/* A string as a JSON string literal (the text is UTF-8 already). */
std::string jstr(const std::string &s)
{
    std::string o = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') {
            o += '\\';
            o += (char)c;
        } else if (c < 0x20) {
            char b[8];
            snprintf(b, sizeof b, "\\u%04x", c);
            o += b;
        } else o += (char)c;
    }
    return o + "\"";
}

std::string jint(int64_t v) { return std::to_string((long long)v); }

/* A float as ExifTool's JSON writes it: an integer when integral, else 15 significant digits. A non-finite value
 * (a zero denominator) is not a tag value this reader can give: unsupported. */
std::string jnum(double v)
{
    if (!std::isfinite(v)) throw Unsupported{"a rational with a zero denominator"};
    if (v == std::floor(v) && std::fabs(v) < 1e15) return jint((int64_t)v);
    char b[48];
    snprintf(b, sizeof b, "%.15g", v);
    std::string s = b;
    for (char &c : s)
        if (c == ',') c = '.'; /* a host that set LC_NUMERIC */
    if (s.find_first_of(".eE") == std::string::npos) s += ".0"; /* stays a float after parsing */
    return s;
}

/* A float with the fewest digits (15 to 17) that read back as the same double, for values that feed arithmetic
 * (the focal-plane resolution): the Python reader passed the exact rational quotient on. */
std::string jexact(double v)
{
    if (!std::isfinite(v)) throw Unsupported{"a rational with a zero denominator"};
    char b[48];
    for (int digits = 15; digits <= 17; digits++) {
        snprintf(b, sizeof b, "%.*g", digits, v);
        if (strtod(b, nullptr) == v) break;
    }
    std::string s = b;
    for (char &c : s)
        if (c == ',') c = '.';
    if (s.find_first_of(".eE") == std::string::npos) s += ".0";
    return s;
}

/* The object under construction: keys in insertion order, a repeated key replaces the value in place (a later tag
 * of higher priority overrides an earlier one). Values are JSON text. */
struct Out {
    std::vector<std::pair<std::string, std::string>> kv;
    void set(const char *k, std::string v)
    {
        for (auto &p : kv)
            if (p.first == k) {
                p.second = std::move(v);
                return;
            }
        kv.emplace_back(k, std::move(v));
    }
    bool has(const char *k) const
    {
        for (auto &p : kv)
            if (p.first == k) return true;
        return false;
    }
    std::string text() const
    {
        std::string o = "{";
        for (size_t i = 0; i < kv.size(); i++) {
            if (i) o += ',';
            o += jstr(kv[i].first) + ':' + kv[i].second;
        }
        return o + '}';
    }
};

/* ---- Python-compatible text decoding */

/* True for the code points Python's str.strip() removes. */
bool py_space(uint32_t c)
{
    return (c >= 0x09 && c <= 0x0d) || (c >= 0x1c && c <= 0x20) || c == 0x85 || c == 0xa0 || c == 0x1680 ||
           (c >= 0x2000 && c <= 0x200a) || c == 0x2028 || c == 0x2029 || c == 0x202f || c == 0x205f || c == 0x3000;
}

/* Bytes up to the first NUL, decoded as UTF-8 with invalid sequences replaced by U+FFFD (one per maximal invalid
 * subpart, as Python's errors='replace'), stripped of white space, as UTF-8. */
std::string py_text(const uint8_t *p, size_t n)
{
    size_t len = 0;
    while (len < n && p[len]) len++;
    std::vector<uint32_t> cp;
    for (size_t i = 0; i < len;) {
        uint8_t b = p[i];
        if (b < 0x80) {
            cp.push_back(b);
            i++;
            continue;
        }
        int need;
        uint8_t lo = 0x80, hi = 0xBF;
        uint32_t c;
        if (b >= 0xC2 && b <= 0xDF) need = 1, c = b & 0x1F;
        else if (b >= 0xE0 && b <= 0xEF) {
            need = 2, c = b & 0x0F;
            if (b == 0xE0) lo = 0xA0;
            if (b == 0xED) hi = 0x9F;
        } else if (b >= 0xF0 && b <= 0xF4) {
            need = 3, c = b & 0x07;
            if (b == 0xF0) lo = 0x90;
            if (b == 0xF4) hi = 0x8F;
        } else {
            cp.push_back(0xFFFD);
            i++;
            continue;
        }
        size_t j = i + 1;
        bool ok = true;
        for (int k = 0; k < need; k++, j++) {
            if (j >= len || p[j] < (k == 0 ? lo : 0x80) || p[j] > (k == 0 ? hi : 0xBF)) {
                ok = false;
                break;
            }
            c = c << 6 | (p[j] & 0x3F);
        }
        cp.push_back(ok ? c : 0xFFFD);
        i = j;
    }
    size_t a = 0, z = cp.size();
    while (a < z && py_space(cp[a])) a++;
    while (z > a && py_space(cp[z - 1])) z--;
    std::string o;
    for (size_t i = a; i < z; i++) {
        uint32_t c = cp[i];
        if (c < 0x80) o += (char)c;
        else if (c < 0x800) o += (char)(0xC0 | c >> 6), o += (char)(0x80 | (c & 0x3F));
        else if (c < 0x10000) {
            o += (char)(0xE0 | c >> 12), o += (char)(0x80 | (c >> 6 & 0x3F)), o += (char)(0x80 | (c & 0x3F));
        } else {
            o += (char)(0xF0 | c >> 18), o += (char)(0x80 | (c >> 12 & 0x3F)), o += (char)(0x80 | (c >> 6 & 0x3F));
            o += (char)(0x80 | (c & 0x3F));
        }
    }
    return o;
}

bool word_char(unsigned char c) { return isalnum(c) || c == '_' || c >= 0x80; }

/* True when `needle` occurs in s with a word boundary on both sides (the regular expression \bneedle\b). */
bool has_word(const std::string &s, const char *needle)
{
    size_t n = strlen(needle);
    for (size_t i = s.find(needle); i != std::string::npos; i = s.find(needle, i + 1)) {
        bool l = i == 0 || !word_char((unsigned char)s[i - 1]);
        bool r = i + n == s.size() || !word_char((unsigned char)s[i + n]);
        if (l && r) return true;
    }
    return false;
}

/* The model ends in "EOS R5m2" as a whole word (the regular expression \bEOS R5m2$). */
bool is_r5m2(const std::string &m)
{
    const char *t = "EOS R5m2";
    size_t n = strlen(t);
    return m.size() >= n && m.compare(m.size() - n, n, t) == 0 &&
           (m.size() == n || !word_char((unsigned char)m[m.size() - n - 1]));
}

/* The regular expression \bEOS R(P|\d+)?(m\d)?\b of ExifTool's condition of the Extender tag. */
bool is_rmount(const std::string &m)
{
    const char *t = "EOS R";
    size_t tl = strlen(t);
    auto bound = [&](size_t pos) { /* \b at pos: a word character on exactly one side */
                                   bool l = pos > 0 && word_char((unsigned char)m[pos - 1]);
                                   bool r = pos < m.size() && word_char((unsigned char)m[pos]);
                                   return l != r;
    };
    for (size_t i = m.find(t); i != std::string::npos; i = m.find(t, i + 1)) {
        if (i > 0 && word_char((unsigned char)m[i - 1])) continue;
        size_t q = i + tl;
        /* group 1: P, or one or more digits (any shorter run too), or nothing */
        std::vector<size_t> after1{q};
        if (q < m.size() && m[q] == 'P') after1.push_back(q + 1);
        size_t d = q;
        while (d < m.size() && isdigit((unsigned char)m[d])) after1.push_back(++d);
        for (size_t p : after1) {
            if (bound(p)) return true;
            if (p + 1 < m.size() && m[p] == 'm' && isdigit((unsigned char)m[p + 1]) && bound(p + 2)) return true;
        }
    }
    return false;
}

/* ---- TIFF blocks */

/* Byte sizes of the TIFF value types 1 to 13; any other type counts as 1. */
const uint8_t TSIZE[14] = {1, 1, 1, 2, 4, 8, 1, 1, 2, 4, 8, 4, 8, 4};

struct Entry {
    uint16_t tag;
    const uint8_t *v; /* value bytes */
    size_t n;
    uint16_t typ;
};

/* One TIFF block of the header: its bytes, byte order and IFD entries in file order. */
struct Tiff {
    const uint8_t *buf = nullptr;
    size_t n = 0;
    bool be = false;
    std::vector<Entry> e;
    /* the last entry of the tag (a later duplicate overrides), or null */
    const Entry *find(uint16_t tag) const
    {
        for (size_t i = e.size(); i-- > 0;)
            if (e[i].tag == tag) return &e[i];
        return nullptr;
    }
};

/* The first occurrence of the 4-byte name in head[0, n), or n. */
size_t find4(const uint8_t *head, size_t n, const char *name, size_t from = 0)
{
    for (size_t i = from; i + 4 <= n; i++) {
        const void *q = memchr(head + i, name[0], n - 3 - i);
        if (!q) return n;
        i = (size_t)((const uint8_t *)q - head);
        if (!memcmp(head + i, name, 4)) return i;
    }
    return n;
}

/* The TIFF block of the box `name` (CMT1, CMT2, CMT3): the box is found by its name, then its size, then the TIFF
 * header and the first IFD are read. Unsupported when anything is missing or out of range. */
Tiff parse_tiff(const uint8_t *head, size_t n, const char *name)
{
    size_t i = find4(head, n, name);
    if (i < 4 || i == n) throw Unsupported{std::string("no ") + name + " box"};
    uint32_t size = ld32(head + i - 4, true);
    if (size < 16 || (uint64_t)i - 4 + size > n) throw Unsupported{std::string(name) + " box size out of range"};
    Tiff t;
    t.buf = head + i + 4;
    t.n = size - 8;
    if (t.buf[0] == 'I' && t.buf[1] == 'I') t.be = false;
    else if (t.buf[0] == 'M' && t.buf[1] == 'M') t.be = true;
    else throw Unsupported{std::string(name) + " is not TIFF"};
    uint32_t off = ld32(t.buf + 4, t.be);
    if ((uint64_t)off + 2 > t.n) throw Unsupported{"IFD out of range"};
    uint32_t cnt = ld16(t.buf + off, t.be);
    for (uint32_t k = 0; k < cnt; k++) {
        uint64_t at = (uint64_t)off + 2 + 12ull * k;
        if (at + 12 > t.n) throw Unsupported{"IFD entry out of range"};
        const uint8_t *p = t.buf + at;
        Entry en;
        en.tag = (uint16_t)ld16(p, t.be);
        en.typ = (uint16_t)ld16(p + 2, t.be);
        uint64_t size = (uint64_t)(en.typ >= 1 && en.typ <= 13 ? TSIZE[en.typ] : 1) * ld32(p + 4, t.be);
        if (size <= 4) {
            en.v = p + 8;
            en.n = (size_t)size;
        } else {
            uint64_t vo = ld32(p + 8, t.be);
            if (vo + size > t.n) throw Unsupported{"tag value out of range"};
            en.v = t.buf + vo;
            en.n = (size_t)size;
        }
        t.e.push_back(en);
    }
    return t;
}

/* An unsigned 16-bit value at the start of the entry's value; Unsupported when the value is shorter. */
uint32_t first16(const Entry &e, bool be)
{
    if (e.n < 2) throw Unsupported{"short tag value"};
    return ld16(e.v, be);
}
uint32_t first32(const Entry &e, bool be)
{
    if (e.n < 4) throw Unsupported{"short tag value"};
    return ld32(e.v, be);
}

/* The first rational of the entry as a double (NaN for a zero denominator). */
double rational(const Entry &e, bool be, bool is_signed = false)
{
    if (e.n < 8) throw Unsupported{"short rational"};
    uint32_t a = ld32(e.v, be), b = ld32(e.v + 4, be);
    if (!b) return std::nan("");
    return is_signed ? (double)(int32_t)a / (double)(int32_t)b : (double)a / (double)b;
}

/* An array view of a value as 16- or 32-bit words, signed or unsigned (a trailing partial word is ignored). */
struct Arr {
    const uint8_t *p = nullptr;
    size_t len = 0; /* bytes */
    bool be = false;
    int w = 2;
    size_t size() const { return len / (size_t)w; }
    int64_t s(size_t i) const
    { return w == 2 ? (int64_t)(int16_t)ld16(p + 2 * i, be) : (int64_t)(int32_t)ld32(p + 4 * i, be); }
    int64_t u(size_t i) const { return w == 2 ? (int64_t)ld16(p + 2 * i, be) : (int64_t)ld32(p + 4 * i, be); }
};
Arr arr(const Entry &e, bool be, int w)
{
    Arr a;
    a.p = e.v, a.len = e.n, a.be = be, a.w = w;
    return a;
}

/* Canon::Validate: the first int16u of a binary sub-directory is its size in bytes; ExifTool skips the directory
 * when it is not. */
const Entry *valid(const Tiff &mn, uint16_t tag)
{
    const Entry *e = mn.find(tag);
    if (!e || e->n < 2 || ld16(e->v, mn.be) != e->n) return nullptr;
    return e;
}

/* ---- enumerations */

struct Ctx {
    bool strict;
};

/* The PrintConv text of a raw value (a JSON string literal); a value missing from the table is unsupported in strict
 * mode and ExifTool's "Unknown (N)" text ("Unknown (0xN)" for a PrintHex tag) in partial mode. */
std::string look(const Ctx &c, const MetaTable &t, const char *name, int64_t v, bool hex = false)
{
    size_t lo = 0, hi = t.n;
    while (lo < hi) {
        size_t mid = (lo + hi) / 2;
        if (t.e[mid].key < v) lo = mid + 1;
        else hi = mid;
    }
    if (lo < t.n && t.e[lo].key == v) return jstr(t.e[lo].text);
    if (c.strict) throw Unsupported{std::string(name) + " = " + std::to_string((long long)v) + " is not in the table"};
    char b[40];
    if (hex) snprintf(b, sizeof b, "Unknown (0x%llx)", (unsigned long long)v);
    else snprintf(b, sizeof b, "Unknown (%lld)", (long long)v);
    return jstr(b);
}

/* The value as the table gives it, else the number itself (ExifTool's OTHER => sub { shift }). */
std::string look_or_number(const MetaTable &t, int64_t v)
{
    for (size_t i = 0; i < t.n; i++)
        if (t.e[i].key == v) return jstr(t.e[i].text);
    return jint(v);
}

struct Small {
    int v;
    const char *text;
};
/* A short fixed table of the second tier (the ExifTool fork); a missing value is always "Unknown (N)". */
template <size_t N> std::string look_small(const Small (&t)[N], int64_t v)
{
    for (const Small &s : t)
        if (s.v == v) return jstr(s.text);
    return jstr("Unknown (" + std::to_string((long long)v) + ")");
}

const Small T_EXTENDER[] = {{-1, "None"}, {5, "Extender RF1.4x"}, {6, "Extender RF2x"}};
const Small T_BLACKOUT[] = {{0, "On"}, {1, "Off"}};
const Small T_ISMODE[] = {{-1, "n/a"}, {0, "Mode 1"}, {1, "Mode 2"}, {2, "Mode 3"}};
const Small T_SUBJECT[] = {{0, "n/a"},
                           {1, "None"},
                           {2, "None"},
                           {3, "None"},
                           {4, "None"},
                           {5, "Person"},
                           {6, "Animal (cat)"},
                           {7, "Animal (dog or bird)"},
                           {8, "Animal (horse)"},
                           {9, "Vehicle"}};
const Small T_TARGET[] = {{0, "n/a"}, {1, "None"}, {2, "Head"}, {3, "Body"}, {4, "Face"}, {5, "Eye"}};
const char *const PARTS[5] = {"Head", "Body", "Face", "Eye", "Both Eyes"}; /* AFDetectedParts BITMASK, bit 0 first */
const Small T_EYE[] = {{0, "n/a"}, {1, "Left"}, {2, "Right"}, {3, "Unresolved"}};
const int LENS_TYPE_MACRO = 124; /* FileInfo 16 is the macro magnification, not ExitPupilCode, for this LensType */

/* ---- the metadata */

/* Canon's exposure value code (CameraSettings MaxAperture and MinAperture) as ExifTool's CanonEv(). */
double canon_ev(int64_t v)
{
    int sign = 1;
    if (v < 0) v = -v, sign = -1;
    double frac = (double)(v & 0x1f);
    v -= v & 0x1f;
    if (frac == 0x0c) frac = 0x20 / 3.0;
    else if (frac == 0x14) frac = 0x40 / 3.0;
    return sign * ((double)v + frac) / 0x20;
}

/* The tags of the second tier that the CMT3 maker notes hold (the Python field/r5m2tags.maker_note_tags). cs and fi
 * are CameraSettings and FileInfo as signed 16-bit words, null when the directory is absent. */
void second_tier_cmt3(Out &out, const std::string &model, const Arr *cs, const Arr *fi, const Entry *lens_info)
{
    bool r5 = is_r5m2(model);
    if (fi) {
        size_t n = fi->size();
        bool macro = cs && cs->size() > 22 && cs->s(22) == LENS_TYPE_MACRO;
        if (r5 && n > 16 && !macro) out.set("ExitPupilCode", jint(fi->s(16)));
        if (n > 26 && is_rmount(model)) out.set("Extender", look_small(T_EXTENDER, fi->s(26)));
        if (r5) {
            if (n > 87) out.set("CameraTemperature2", jint(fi->s(87) - 128));
            if (n > 88) out.set("CameraTemperature3", jint(fi->s(88) - 128));
        }
    }
    if (r5 && cs && cs->size() > 69) out.set("BlackoutFreeShooting", look_small(T_BLACKOUT, cs->s(69)));
    if (r5 && lens_info) {
        static const struct {
            size_t at;
            const char *key;
        } L[] = {{6, "LensFocusDriveCount"}, {9, "LensDriveCount2"}, {12, "LensInitializationCount"}};
        for (auto &l : L)
            if (lens_info->n >= l.at + 3) {
                const uint8_t *p = lens_info->v + l.at;
                out.set(l.key, jint((int64_t)p[0] << 16 | p[1] << 8 | p[2]));
            }
    }
}

/* Values of record 0x010c of the Custom Functions 2 directory (maker-note tag 0x0099) of a little-endian block: the
 * words are a size in bytes, a group count, then per group an id, a size in bytes and a record count, then per record a
 * tag, a word count and the words. False when absent or malformed. */
bool custom2_010c(const Tiff &mn, std::vector<uint32_t> &vals)
{
    const Entry *e = mn.find(0x0099);
    if (!e || mn.be || e->n < 8) return false;
    size_t nw = e->n / 4;
    auto w = [&](size_t i) { return ld32(e->v + 4 * i, false); };
    size_t p = 2, groups = w(1);
    for (size_t g = 0; g < std::min<size_t>(groups, 16); g++) {
        if (p + 3 > nw) return false;
        size_t cnt = w(p + 2);
        p += 3;
        for (size_t r = 0; r < std::min<size_t>(cnt, 256); r++) {
            if (p + 2 > nw) return false;
            uint32_t tag = w(p), k = w(p + 1);
            if (tag == 0x010C) {
                for (size_t i = p + 2; i < std::min<size_t>(p + 2 + k, nw); i++) vals.push_back(w(i));
                return true;
            }
            p += 2 + (size_t)k;
        }
    }
    return false;
}

/* The bits per sample the CRX codec header (the CMP1 box of the moov box) of the file declares, or 0. The box
 * data is read as the CR3 open does: version at +4, bits at +24. */
int cmp1_bits(const uint8_t *head, size_t n)
{
    size_t i = find4(head, n, "CMP1");
    if (i < 4 || i == n) return 0;
    uint32_t size = ld32(head + i - 4, true);
    if (size < 8 + 40 || (uint64_t)i - 4 + size > n) return 0;
    const uint8_t *d = head + i + 4;
    uint32_t version = ld16(d + 4, true);
    if ((version != 0x100 && version != 0x200) || d[24] < 1 || d[24] > 15) return 0;
    return d[24];
}

/* "YYYY:MM:DD HH:MM:SS" of a Unix time, as UTC (the camera stores its local time in that encoding). */
std::string unix_time_text(uint32_t t)
{
    int64_t days = t / 86400, rem = t % 86400;
    int64_t z = days + 719468; /* civil_from_days */
    int64_t era = z / 146097, doe = z - era * 146097;
    int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365, y = yoe + era * 400;
    int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
    int64_t d = doy - (153 * mp + 2) / 5 + 1, m = mp < 10 ? mp + 3 : mp - 9;
    if (m <= 2) y++;
    char b[32];
    snprintf(b, sizeof b, "%04lld:%02lld:%02lld %02lld:%02lld:%02lld", (long long)y, (long long)m, (long long)d,
             (long long)(rem / 3600), (long long)(rem % 3600 / 60), (long long)(rem % 60));
    return b;
}

/* The CTMD CameraInfo keys of an R5 Mark II (crxfast/ctmd.h) as JSON values. */
void ctmd_keys(Out &out, const crxfast_r5m2_meta &m)
{
    if (m.valid & CRXFAST_R5M2_POWER_ON_TIME) out.set("PowerOnTime", jstr(unix_time_text(m.power_on_time)));
    if (m.valid & CRXFAST_R5M2_FORMAT_FILE_NUMBER) out.set("FormatFileNumber", jint(m.format_file_number));
    if (m.valid & CRXFAST_R5M2_POWER_ON_FILE_NUMBER) out.set("PowerOnFileNumber", jint(m.power_on_file_number));
    if (m.valid & CRXFAST_R5M2_WAKE_FILE_NUMBER) out.set("WakeFileNumber", jint(m.wake_file_number));
    out.set("PowerOnDirectoryNumber", jint(m.power_on_directory_number));
    out.set("BurstShotNumber", jint(m.burst_shot_number));
    out.set("ImageStabilizationMode", look_small(T_ISMODE, m.image_stabilization_mode));
    if (m.valid & CRXFAST_R5M2_AF_SAMPLING_RATE) out.set("AFSamplingRate", jint(m.af_sampling_rate));
    if (m.valid & CRXFAST_R5M2_AF_TRACKING) {
        out.set("AFDetectedSubject", look_small(T_SUBJECT, m.af_detected_subject));
        out.set("AFTrackingTarget", look_small(T_TARGET, m.af_tracking_target));
        std::string parts;
        for (int j = 0; j < 5; j++)
            if (m.af_detected_parts & (1 << j)) parts += (parts.empty() ? "" : ", ") + std::string(PARTS[j]);
        out.set("AFDetectedParts", jstr(parts.empty() ? "(none)" : parts));
        std::string area;
        for (int i = 0; i < 4; i++) area += (i ? " " : "") + std::to_string(m.af_tracking_area[i]);
        out.set("AFTrackingArea", jstr(area));
        out.set("AFEyeUsed", look_small(T_EYE, m.af_eye_used));
    }
}

/* The sharpness of CameraSettings as ExifTool's JSON writes it ('$val > 0 ? "+$val" : $val'). */
std::string sharpness_text(int64_t v) { return v > 0 ? jstr("+" + std::to_string((long long)v)) : jint(v); }

/* The "xmlns:(tiff|exif|exifEX|aux)=" of an XMP packet in head[from, to). */
bool xmp_ns(const uint8_t *head, size_t from, size_t to)
{
    static const char *const NS[] = {"xmlns:tiff=", "xmlns:exif=", "xmlns:exifEX=", "xmlns:aux="};
    for (size_t i = from; i + 6 <= to; i++) {
        if (head[i] != 'x') continue;
        for (const char *ns : NS) {
            size_t l = strlen(ns);
            if (i + l <= to && !memcmp(head + i, ns, l)) return true;
        }
    }
    return false;
}

/* The metadata of the header head[0, n) as JSON text. fd (or CRX_BADFD) is the file the CTMD keys come from. */
std::string build_meta(const uint8_t *head, size_t n, int flags, crx_fd fd)
{
    Ctx c{!(flags & CRXFAST_META_PARTIAL)};
    bool more = (flags & CRXFAST_META_MORE) != 0;
    Tiff ifd0 = parse_tiff(head, n, "CMT1");
    Tiff exif = parse_tiff(head, n, "CMT2");
    Tiff mn = parse_tiff(head, n, "CMT3");
    bool bo = mn.be;
    if (c.strict) {
        /* tag sources ExifTool would merge into these tags and this reader does not model */
        if (exif.find(0xA40A)) throw Unsupported{"Exif Sharpness tag present"};
        if (mn.find(0x0012)) throw Unsupported{"old AFInfo 0x0012 present"};
        static const uint8_t XMP_UUID[16] = {0xbe, 0x7a, 0xcf, 0xcb, 0x97, 0xa9, 0x42, 0xe8,
                                             0x9c, 0x71, 0x99, 0x94, 0x91, 0xe3, 0xaf, 0xac};
        for (size_t x = 0; x + 16 <= n; x++) {
            if (head[x] != XMP_UUID[0] || memcmp(head + x, XMP_UUID, 16)) continue;
            if (xmp_ns(head, x, std::min(n, x + XMP_SCAN))) throw Unsupported{"XMP with tiff/exif/aux tags"};
            break;
        }
    }
    Out out;
    std::string model;
    if (const Entry *e = ifd0.find(0x110)) {
        model = py_text(e->v, e->n);
        out.set("Model", jstr(model));
    }
    if (const Entry *e = ifd0.find(0x112))
        out.set("Orientation", look(c, META_T_Orientation, "Orientation", first16(*e, ifd0.be)));
    /* Exif IFD */
    bool eb = exif.be;
    if (const Entry *e = exif.find(0x829A)) out.set("ExposureTime", jnum(rational(*e, eb)));
    if (const Entry *e = exif.find(0x829D)) out.set("FNumber", jnum(rational(*e, eb)));
    if (const Entry *e = exif.find(0x8827)) out.set("ISO", jint(first16(*e, eb)));
    if (const Entry *e = exif.find(0x9204)) out.set("ExposureCompensation", jnum(rational(*e, eb, true)));
    if (const Entry *e = exif.find(0x9003)) {
        std::string dto = py_text(e->v, e->n);
        const Entry *s = exif.find(0x9291), *o = exif.find(0x9011);
        std::string sub = s ? py_text(s->v, s->n) : "", off = o ? py_text(o->v, o->n) : "";
        if (!dto.empty()) out.set("SubSecDateTimeOriginal", jstr(dto + (sub.empty() ? "" : "." + sub) + off));
        else if (c.strict) throw Unsupported{"empty DateTimeOriginal"};
    }
    if (const Entry *e = exif.find(0xA434)) out.set("LensModel", jstr(py_text(e->v, e->n)));
    if (const Entry *e = exif.find(0x920A)) out.set("FocalLength", jnum(rational(*e, eb)));
    /* Canon maker notes: binary sub-directories, in tag order (a later priority-1 tag overrides an earlier one; a
     * Priority 0 tag is only stored when the tag is still absent) */
    Arr cs_a, fi_a;
    const Arr *cs = nullptr, *fi = nullptr;
    if (const Entry *e = valid(mn, 0x0001)) cs_a = arr(*e, bo, 2), cs = &cs_a;
    if (cs) {
        size_t k = cs->size();
        if (k > 3) out.set("Quality", look(c, META_T_Quality, "Quality", cs->s(3)));
        if (k > 5) out.set("ContinuousDrive", look(c, META_T_ContinuousDrive, "ContinuousDrive", cs->s(5)));
        if (k > 7) out.set("FocusMode", look(c, META_T_FocusMode, "FocusMode", cs->s(7)));
        if (k > 17) out.set("MeteringMode", look(c, META_T_MeteringMode, "MeteringMode", cs->s(17)));
        if (k > 20) out.set("CanonExposureMode", look(c, META_T_CanonExposureMode, "CanonExposureMode", cs->s(20)));
        if (k > 15 && cs->s(15) != 0x7FFF) out.set("Sharpness", sharpness_text(cs->s(15)));
        if (k > 34 && cs->s(34) != -1) /* RawConv: -1 = not reported */
            out.set("ImageStabilization", look(c, META_T_ImageStabilization, "ImageStabilization", cs->s(34)));
    }
    if (const Entry *e = mn.find(0x0002)) { /* CanonFocalLength [1] / FocalUnits: Priority 0, zero = undef */
        if (!out.has("FocalLength")) {
            Arr fl = arr(*e, bo, 2);
            if (fl.size() > 1 && fl.u(1)) {
                int64_t fu = cs && cs->size() > 25 && cs->s(25) ? cs->s(25) : 1;
                out.set("FocalLength", jnum((double)fl.u(1) / (double)fu));
            }
        }
    }
    if (const Entry *e = valid(mn, 0x0004)) {
        Arr si = arr(*e, bo, 2);
        size_t k = si.size();
        if (k > 3) out.set("MeasuredEV", jnum((double)si.s(3) / 32 + 5));
        if (k > 7) out.set("WhiteBalance", look(c, META_T_WhiteBalance, "WhiteBalance", si.s(7)));
        if (k > 9) out.set("SequenceNumber", jint(si.s(9)));
        if (k > 20 && si.u(19)) {
            out.set("FocusDistanceUpper", jnum((double)si.u(19) / 100));
            out.set("FocusDistanceLower", jnum((double)si.u(20) / 100));
        }
    }
    for (uint16_t tag : {(uint16_t)0x0026, (uint16_t)0x003C}) { /* AFInfo2, then AFInfo3 (the later one wins) */
        const Entry *e = mn.find(tag);
        if (!e) continue;
        if (tag == 0x0026 && e->n >= 4 && !ld32(e->v, false)) continue;
        if (!valid(mn, tag)) continue;
        if (e->n < 16) throw Unsupported{"short AFInfo"};
        Arr a = arr(*e, bo, 2);
        size_t np = (size_t)a.u(2);
        size_t need = 16 + 8 * np + 2 * ((np + 15) / 16);
        if (e->n < need) {
            if (c.strict) throw Unsupported{"short AFInfo"};
            continue;
        }
        out.set("AFAreaMode", look(c, META_T_AFAreaMode, "AFAreaMode", a.u(1)));
        out.set("NumAFPoints", jint(a.u(2)));
        out.set("ValidAFPoints", jint(a.u(3)));
        out.set("AFImageWidth", jint(a.u(6)));
        out.set("AFImageHeight", jint(a.u(7)));
        static const char *const KEYS[4] = {"AFAreaWidths", "AFAreaHeights", "AFAreaXPositions", "AFAreaYPositions"};
        size_t p = 16;
        for (const char *k : KEYS) {
            std::string s;
            for (size_t i = 0; i < np; i++) {
                if (i) s += ' ';
                s += std::to_string((long long)(int16_t)ld16(e->v + p + 2 * i, bo));
            }
            out.set(k, jstr(s));
            p += 2 * np;
        }
        std::vector<int> lst;
        size_t words = (np + 15) / 16;
        for (size_t j = 0; j < words; j++) {
            uint32_t v = ld16(e->v + p + 2 * j, bo);
            for (int i = 0; i < 16; i++)
                if (v & (1u << i)) lst.push_back((int)(16 * j) + i);
        }
        if (lst.size() == 1) out.set("AFPointsInFocus", jint(lst[0]));
        else if (lst.empty()) out.set("AFPointsInFocus", jstr("(none)"));
        else {
            std::string s;
            for (size_t i = 0; i < lst.size(); i++) s += (i ? "," : "") + std::to_string(lst[i]);
            out.set("AFPointsInFocus", jstr(s));
        }
    }
    if (const Entry *e = valid(mn, 0x0093)) { /* FileInfo (its FocusDistance overrides ShotInfo's) */
        fi_a = arr(*e, bo, 2), fi = &fi_a;
        size_t k = fi->size();
        if (k > 21 && fi->u(20)) {
            out.set("FocusDistanceUpper", jnum((double)fi->u(20) / 100));
            out.set("FocusDistanceLower", jnum((double)fi->u(21) / 100));
        }
        if (k > 23) out.set("ShutterMode", look(c, META_T_ShutterMode, "ShutterMode", fi->s(23)));
        if (k > 61) out.set("RFLensType", look(c, META_T_RFLensType, "RFLensType", fi->u(61)));
    }
    if (const Entry *e = mn.find(0x0095)) out.set("LensModel", jstr(py_text(e->v, e->n)));
    if (const Entry *e = valid(mn, 0x00A0)) { /* ProcessingInfo */
        Arr pr = arr(*e, bo, 2);
        size_t k = pr.size();
        if (k > 2 && !out.has("Sharpness") && !has_word(model, "20D") && !has_word(model, "350D") &&
            !has_word(model, "REBEL XT") && !has_word(model, "Kiss Digital N"))
            out.set("Sharpness", jint(pr.s(2))); /* Priority 0 */
        if (k > 10) out.set("PictureStyle", look(c, META_T_PictureStyle, "PictureStyle", pr.s(10), true));
    }
    if (const Entry *e = valid(mn, 0x4018)) {
        Arr lo = arr(*e, bo, 4);
        if (lo.size() > 5)
            out.set("HighISONoiseReduction", look(c, META_T_HighISONoiseReduction, "HighISONoiseReduction", lo.s(5)));
    }
    if (const Entry *e = valid(mn, 0x4026)) { /* LogInfo: a PRIORITY 0 table */
        Arr lg = arr(*e, bo, 4);
        if (lg.size() > 6 && lg.s(6) != 0x7FFFFFFF && !out.has("Sharpness")) out.set("Sharpness", jint(lg.s(6)));
    }
    if (const Entry *e = valid(mn, 0x4028)) { /* AFConfig */
        Arr ac = arr(*e, bo, 4);
        size_t k = ac.size();
        if (k > 2) out.set("AFTrackingSensitivity", look_or_number(META_T_AFTrackingSensitivity, ac.s(2)));
        if (k > 3) out.set("AFAccelDecelTracking", look_or_number(META_T_AFAccelDecelTracking, ac.s(3)));
        bool cond = model.find("EOS-1D X") != std::string::npos || model.find("EOS R") != std::string::npos;
        static const struct {
            size_t i;
            const char *key;
            const MetaTable *t;
        } AC[] = {{5, "AIServoFirstImage", &META_T_AIServoFirstImage},
                  {6, "AIServoSecondImage", &META_T_AIServoSecondImage},
                  {19, "InitialAFPointInServo", &META_T_InitialAFPointInServo},
                  {20, "SubjectToDetect", &META_T_SubjectToDetect},
                  {21, "SubjectSwitching", &META_T_SubjectSwitching},
                  {24, "EyeDetection", &META_T_EyeDetection},
                  {26, "WholeAreaTracking", &META_T_WholeAreaTracking},
                  {27, "ServoAFCharacteristics", &META_T_ServoAFCharacteristics},
                  {28, "CaseAutoSetting", &META_T_CaseAutoSetting},
                  {29, "ActionPriority", &META_T_ActionPriority}};
        for (auto &a : AC) {
            if (a.i == 19 && !cond) continue;
            if (k > a.i) out.set(a.key, look(c, *a.t, a.key, ac.s(a.i)));
        }
    }
    if (const Entry *e = valid(mn, 0x403F)) {
        Arr rb = arr(*e, bo, 4);
        if (rb.size() > 1) out.set("RawBurstImageNum", jint(rb.u(1)));
    }
    if (const Entry *e = mn.find(0x4058)) {
        Arr a = arr(*e, bo, 4);
        std::string s;
        for (size_t i = 0; i < a.size(); i++) s += (i ? " " : "") + std::to_string((long long)a.u(i));
        out.set("Canon_0x4058", jstr(s));
    }
    if (const Entry *e = valid(mn, 0x4059)) { /* LevelInfo */
        Arr lv = arr(*e, bo, 4);
        size_t k = lv.size();
        if (k > 5) {
            int64_t r = lv.s(4), p = lv.s(5);
            r = r > 1800 ? r - 3600 : r;
            p = p > 1800 ? p - 3600 : p;
            out.set("RollAngle", jnum((double)-r / 10));
            out.set("PitchAngle", jnum((double)p / 10));
        }
        if (k > 7) out.set("FocalLength", jnum((double)lv.s(7) / 10));
    }
    if (!out.has("ValidAFPoints") && c.strict) throw Unsupported{"no AF info"};

    if (more) {
        /* the second tier: a failing key group is left out, never fatal */
        try {
            second_tier_cmt3(out, model, cs, fi, mn.find(0x4019));
        } catch (const Unsupported &) {}
        try {
            if (cs) {
                size_t k = cs->size();
                if (k > 22 && cs->u(22)) out.set("LensType", jint(cs->u(22)));
                int64_t fu = k > 25 && cs->s(25) ? cs->s(25) : 1;
                if (k > 23) out.set("MaxFocalLength", jnum((double)cs->u(23) / (double)fu));
                if (k > 24) out.set("MinFocalLength", jnum((double)cs->u(24) / (double)fu));
                if (k > 26 && cs->s(26) > 0)
                    out.set("MaxAperture", jnum(std::exp(canon_ev(cs->s(26)) * std::log(2.0) / 2)));
                if (k > 27 && cs->s(27) > 0)
                    out.set("MinAperture", jnum(std::exp(canon_ev(cs->s(27)) * std::log(2.0) / 2)));
            }
            if (const Entry *e = valid(mn, 0x4053)) { /* FocusBracketingInfo */
                Arr fb = arr(*e, bo, 4);
                size_t k = fb.size();
                if (k > 1)
                    out.set("FocusBracketing", look(Ctx{false}, META_T_FocusBracketing, "FocusBracketing", fb.s(1)));
                if (k > 2) out.set("FocusBracketingImageCount", jint(fb.s(2)));
                if (k > 3) out.set("FocusBracketingFocusIncrement", jint(fb.s(3)));
            }
            if (int bits = cmp1_bits(head, n)) out.set("RawBitDepth", jint(bits));
            static const struct {
                uint16_t tag;
                const char *key;
            } RES[] = {{0xA20E, "FocalPlaneXResolution"}, {0xA20F, "FocalPlaneYResolution"}};
            for (auto &r : RES)
                if (const Entry *e = exif.find(r.tag)) {
                    double v = rational(*e, eb);
                    if (std::isfinite(v)) out.set(r.key, jexact(v));
                }
            if (const Entry *e = exif.find(0xA210)) out.set("FocalPlaneResolutionUnit", jint(first16(*e, eb)));
            static const struct {
                uint16_t tag;
                const char *key;
            } DIM[] = {{0xA002, "ExifImageWidth"}, {0xA003, "ExifImageHeight"}};
            for (auto &d : DIM)
                if (const Entry *e = exif.find(d.tag))
                    out.set(d.key, jint(e->typ == 3 ? first16(*e, eb) : first32(*e, eb)));
            std::vector<uint32_t> cf;
            if (custom2_010c(mn, cf)) {
                std::string s = "[";
                for (size_t i = 0; i < cf.size(); i++) s += (i ? "," : "") + std::to_string(cf[i]);
                out.set("Canon_0x0099_010c", s + "]");
            }
            /* the body and lens serial numbers (Exif BodySerialNumber 0xA431, LensSerialNumber 0xA435; ExifTool names
             * the first SerialNumber) and the body firmware (Canon CanonFirmwareVersion 0x0007), as text */
            static const struct {
                uint16_t tag;
                const char *key;
            } SER[] = {{0xA431, "SerialNumber"}, {0xA435, "LensSerialNumber"}};
            for (auto &t : SER)
                if (const Entry *e = exif.find(t.tag)) {
                    std::string v = py_text(e->v, e->n);
                    if (!v.empty()) out.set(t.key, jstr(v));
                }
            if (const Entry *e = mn.find(0x0007)) {
                std::string v = py_text(e->v, e->n);
                if (!v.empty()) out.set("CanonFirmwareVersion", jstr(v));
            }
        } catch (const Unsupported &) {}
        if (fd != CRX_BADFD && is_r5m2(model)) {
            crxfast_r5m2_meta m;
            if (meta_of_fd(fd, &m) == 0) ctmd_keys(out, m);
        }
    }
    return out.text();
}

/* Reads the header of the file behind fd: the bytes up to its mdat box (HEAD_READ bytes first, more when the boxes
 * run past them). */
std::vector<uint8_t> read_head(crx_fd fd)
{
    std::vector<uint8_t> head(HEAD_READ);
    int64_t got = crx_pread(fd, head.data(), head.size(), 0);
    if (got < 0) throw ic::error(IC_E_IO, "cannot read the file header");
    head.resize((size_t)got);
    uint64_t pos = 0;
    while (pos + 16 <= head.size()) {
        uint64_t size = ld32(head.data() + pos, true);
        uint32_t typ = ld32(head.data() + pos + 4, true);
        if (size == 1) size = (uint64_t)ld32(head.data() + pos + 8, true) << 32 | ld32(head.data() + pos + 12, true);
        if (typ == 0x6d646174) { /* mdat */
            head.resize((size_t)pos);
            return head;
        }
        if (size < 8 || size >= (1ull << 62)) break;
        pos += size;
        if (pos + 16 > head.size()) {
            size_t want = (size_t)(pos + HEAD_MORE - head.size());
            std::vector<uint8_t> more(want);
            int64_t g = crx_pread(fd, more.data(), want, (int64_t)head.size());
            if (g < 0) throw ic::error(IC_E_IO, "cannot read the file header");
            head.insert(head.end(), more.begin(), more.begin() + g);
        }
    }
    return head;
}

/* Runs the reader and copies the text out by the buf / cap / length protocol of crxfast/meta.h. */
ic_status deliver(const uint8_t *head, size_t n, int32_t flags, crx_fd fd, char *buf, int32_t cap, int32_t *length)
{
    std::string text;
    try {
        text = build_meta(head, n, flags, fd);
    } catch (const Unsupported &u) {
        if (length) *length = 0;
        ic::set_error(u.why.c_str());
        return (ic_status)CRXFAST_META_UNSUPPORTED;
    }
    if (length) *length = (int32_t)text.size();
    if (cap < 0 || (size_t)cap < text.size() + 1) {
        ic::set_error("buffer too small for the metadata text");
        return IC_E_SMALL;
    }
    memcpy(buf, text.c_str(), text.size() + 1);
    return IC_OK;
}

void check_args(int32_t flags, char *buf, int32_t cap)
{
    ic::require(!(flags & ~(CRXFAST_META_PARTIAL | CRXFAST_META_MORE)), "unknown flag bits");
    ic::require(cap >= 0 && !(cap > 0 && !buf), "invalid buffer");
}


/* ---- AF tracking history (crxfast/afring.h) */

/* A non-OK status of the AF history: the reason text goes to crxfast_last_error(), *length is 0. */
ic_status af_fail(int status, const char *why, int32_t *length)
{
    if (length) *length = 0;
    ic::set_error(why);
    return (ic_status)status;
}

/* The AF history of the file behind fd as JSON text, by the buf / cap / length protocol. See crxfast/afring.h for the
 * statuses and the order of the checks. */
ic_status af_history(crx_fd fd, char *buf, int32_t cap, int32_t *length)
{
    std::vector<uint8_t> head = read_head(fd);
    if (head.size() < 12 || memcmp(head.data() + 4, "ftypcrx ", 8)) throw ic::error(IC_E_FORMAT, "not a CR3 file");
    Tiff ifd0, mn;
    try {
        ifd0 = parse_tiff(head.data(), head.size(), "CMT1");
        mn = parse_tiff(head.data(), head.size(), "CMT3");
    } catch (const Unsupported &u) {
        return af_fail(CRXFAST_META_MALFORMED, u.why.c_str(), length);
    }
    const Entry *me = ifd0.find(0x110);
    AfBody body;
    if (!me || !af_body_of_model(py_text(me->v, me->n), &body))
        return af_fail(CRXFAST_META_NA, "the body is not supported (no AF ring layout verified for this Model)",
                       length);
    /* A present CTMD CameraInfo takes precedence for every body; only absence permits CMT3 fallback. */
    std::vector<uint8_t> ci;
    const char *source = nullptr;
    bool be = false;
    const char *why = "";
    int rc = camera_info_ex(fd, ci, &be, &why);
    if (rc < 0) throw ic::error(IC_E_IO, "read error in the CTMD track");
    if (rc == CRXFAST_META_MALFORMED) return af_fail(rc, why, length);
    if (rc == 0) {
        if (be) return af_fail(CRXFAST_META_MALFORMED, "CTMD CameraInfo is big-endian", length);
        source = "ctmd";
    }
    if (!source) {
        const Entry *e = mn.find(0x000D);
        if (!e) return af_fail(CRXFAST_META_NA, "no CameraInfo in the CTMD track or the CMT3 maker note", length);
        if (mn.be || (e->typ != 7 && e->typ != 1))
            return af_fail(CRXFAST_META_MALFORMED, "CMT3 tag 0x000d is not a little-endian byte block", length);
        ci.assign(e->v, e->v + e->n);
        source = "cmt3";
    }
    std::vector<AfRecord> recs;
    int layout = body.layout;
    rc = af_ring_decode(body.layout, body.marker, ci.data(), ci.size(), recs, &why, &layout, body.ring112);
    if (rc) return af_fail(rc, why, length);
    /* the AF image size of AFInfo2: the frame of the coordinates, never assumed */
    const Entry *af = mn.find(0x0026);
    if (!af) return af_fail(CRXFAST_AF_GEOMETRY_UNAVAILABLE, "AFInfo2 image dimensions unavailable", length);
    if (mn.be) return af_fail(CRXFAST_META_MALFORMED, "AFInfo2 is big-endian", length);
    if (af->n >= 4 && !ld32(af->v, false))
        return af_fail(CRXFAST_AF_GEOMETRY_UNAVAILABLE, "AFInfo2 image dimensions unavailable", length);
    if (!valid(mn, 0x0026) || af->n < 16) return af_fail(CRXFAST_META_MALFORMED, "AFInfo2 is malformed", length);
    int width = (int)ld16(af->v + 12, false), height = (int)ld16(af->v + 14, false);
    if (!width || !height)
        return af_fail(CRXFAST_AF_GEOMETRY_UNAVAILABLE, "AFInfo2 image dimensions unavailable", length);
    const Entry *af3 = valid(mn, 0x003c);
    if (af3 && af3->n >= 16) {
        int width3 = (int)ld16(af3->v + 12, false), height3 = (int)ld16(af3->v + 14, false);
        if (width3 && height3 && (width3 != width || height3 != height))
            return af_fail(CRXFAST_AF_GEOMETRY_UNAVAILABLE,
                           "AFInfo2 and AFInfo3 image sizes differ; ring geometry is ambiguous", length);
    }
    AfCrop crop = {};
    if (const Entry *e = mn.find(0x0098)) {
        if (e->typ != 3 || e->n < 8 || e->n % 2)
            return af_fail(CRXFAST_META_MALFORMED, "CropInfo is not a complete uint16 margin array", length);
        crop.has_margins = true;
        for (int i = 0; i < 4; i++) crop.margins[i] = (uint16_t)ld16(e->v + 2 * i, mn.be);
    }
    if (const Entry *e = mn.find(0x009a)) {
        if (e->typ != 4 || e->n < 4 || e->n % 4)
            return af_fail(CRXFAST_META_MALFORMED, "AspectInfo is not a complete uint32 array", length);
        for (size_t i = 0; i < 5 && 4 * i < e->n; i++) {
            crop.has_aspect[i] = true;
            crop.aspect[i] = ld32(e->v + 4 * i, mn.be);
        }
    }
    std::string text = af_history_json(width, height, source, layout, crop, recs);
    if (length) *length = (int32_t)text.size();
    if ((size_t)cap < text.size() + 1) {
        ic::set_error("buffer too small for the AF history text");
        return IC_E_SMALL;
    }
    memcpy(buf, text.c_str(), text.size() + 1);
    return IC_OK;
}

} // namespace

} // namespace crx

extern "C" {

CRXFAST_API ic_status crxfast_read_meta(const crxfast_handle *h, int32_t flags, char *buf, int32_t cap, int32_t *length)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        ic::require(h != nullptr, "invalid argument");
        crx::check_args(flags, buf, cap);
        std::vector<uint8_t> head = crx::read_head(h->fd);
        return crx::deliver(head.data(), head.size(), flags, h->fd, buf, cap, length);
    });
}

CRXFAST_API ic_status crxfast_read_meta_buf(const uint8_t *head, size_t n, int32_t flags, char *buf, int32_t cap,
                                            int32_t *length)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        ic::require(head != nullptr || n == 0, "invalid argument");
        crx::check_args(flags, buf, cap);
        static const uint8_t none = 0;
        return crx::deliver(head ? head : &none, n, flags, CRX_BADFD, buf, cap, length);
    });
}

CRXFAST_API ic_status crxfast_read_meta_path(const char *path, int32_t flags, char *buf, int32_t cap, int32_t *length)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        crx::check_args(flags, buf, cap);
        return with_path(path, [&](crx_fd fd) {
            std::vector<uint8_t> head = crx::read_head(fd);
            return crx::deliver(head.data(), head.size(), flags, fd, buf, cap, length);
        });
    });
}

CRXFAST_API ic_status crxfast_af_history_path(const char *path, char *buf, int32_t cap, int32_t *length)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        ic::require(cap >= 0 && !(cap > 0 && !buf), "invalid buffer");
        return with_path(path, [&](crx_fd fd) { return crx::af_history(fd, buf, cap, length); });
    });
}

} // extern "C"
