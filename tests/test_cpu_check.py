#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""The run-time CPU check (src/cpucheck.cpp): on this CPU crxfast_check_cpu() returns 0, an export that does no file
work (crxfast_open of a missing path) fails with its usual status, not CRXFAST_E_CPU; and with CRXFAST_TEST_CPU_FAIL=1
(a child process, because the result is computed once per process) crxfast_check_cpu() and crxfast_open() return
CRXFAST_E_CPU (-100) with the message that names the missing features and the rebuild advice. CRXFAST_LIB selects the
library as for python/crxfast.py.

    CRXFAST_LIB=build/libcrxfast.so python tests/test_cpu_check.py
"""

import ctypes as C
import os
import subprocess
import sys

E_CPU = -100


def lib_path():
    p = os.environ.get('CRXFAST_LIB')
    if not p:
        print('SKIP test_cpu_check (CRXFAST_LIB not set)')
        sys.exit(0)
    return p


def probe(path):
    """(check status, check message, open status, open message) of the library in this process"""
    lib = C.CDLL(path)
    lib.crxfast_last_error.restype = C.c_char_p
    out = []
    st = lib.crxfast_check_cpu()
    out += [st, lib.crxfast_last_error().decode()]
    h = C.c_void_p()
    st = lib.crxfast_open(b'/nonexistent/none.CR3', C.byref(h))
    out += [st, lib.crxfast_last_error().decode()]
    return tuple(out)


def main():
    path = lib_path()
    if len(sys.argv) > 1 and sys.argv[1] == '--child':
        print(repr(probe(path)))
        return 0
    chk, msg, ost, omsg = probe(path)
    assert chk == 0, 'crxfast_check_cpu on this CPU: %d %s' % (chk, msg)
    assert ost != E_CPU and ost < 0, 'crxfast_open of a missing file: %d %s' % (ost, omsg)
    env = dict(os.environ, CRXFAST_TEST_CPU_FAIL='1')
    r = subprocess.run(
        [sys.executable, os.path.abspath(__file__), '--child'], env=env, capture_output=True, text=True, check=True
    )
    chk, msg, ost, omsg = eval(r.stdout)
    print(msg)
    assert chk == E_CPU and ost == E_CPU, 'forced failure: %d %d' % (chk, ost)
    for m in (msg, omsg):
        assert 'this crxfast build needs' in m and 'rebuild with CRXFAST_MARCH=x86-64-v3 or native' in m, m
    assert 'this crxfast build needs' in r.stderr, 'no message on stderr at load: %r' % r.stderr
    print('OK test_cpu_check')
    return 0


if __name__ == '__main__':
    sys.exit(main())
