# Patch LiteX's OpenOCD jtagstream Tcl (used by litex_server --jtag = jtagbone
# and litex_term --jtag = JTAG UART) for this host's OpenOCD (0.12.0+dev-snapshot
# 2026-07-11, the one with the ch347 driver). Import before using either tool.
#
# LiteX's jtagstream Tcl does `split [drscan ...] " "`, but this OpenOCD returns
# one scan field per LINE ("0000\n0001"), so the split yields a single token and
# `expr "0x$rxj"` fails ("expected integer but got 0x0000..."): the stream dies on
# the first poll. Patch the generated stream.cfg to split on any whitespace.
#
# Second problem: this OpenOCD's Jim Tcl is built with UTF-8, so `format %c`
# of a byte >= 0x80 yields 2 bytes and `split $tx ""` merges valid UTF-8 pairs:
# target->host bytes >= 0x80 arrived UTF-8 encoded (0xcafe1234 read back as
# 0xc38ac3be) and the extra bytes desynced the stream. Work on raw bytes with
# Jim's pack/unpack and string bytelength instead.
#
# Keep stdin open (e.g. `sleep inf | litex_jtag_server.py ...`) when running in
# the background: jtagstream_serve exits as soon as stdin becomes readable.
from litex.build import openocd

REPL = [
    ("set m [string length $tx]", "set m [string bytelength $tx]"),
    ("""    foreach txj [split $tx ""] {
        lset txi $i 1 [format 0x%4.4X [expr { 0x201 | ([scan $txj %c] << 1) }]]
        incr i
        #echo tx[scan $txj %c]
    }""",
     """    for {set i 0} {$i < $m} {incr i} {
        set b [unpack $tx -uintle [expr {$i * 8}] 8]
        lset txi $i 1 [format 0x%4.4X [expr { 0x201 | ($b << 1) }]]
    }"""),
    ("""append rx [format %c [expr { ("0x${rxj}" >> 1) & 0xff }]]""",
     """pack ch [expr { ("0x${rxj}" >> 1) & 0xff }] -intle 8
            append rx $ch"""),
    ("([string length $rx] < $max_rx)", "([string bytelength $rx] < $max_rx)"),
    ("if {[string length $rx]} {", "if {[string bytelength $rx]} {"),
]

_write = openocd.write_to_file

def _write_patched(filename, contents, *args, **kwargs):
    if filename.endswith("stream.cfg"):
        contents = contents.replace('set rxi [split [drscan', 'set rxi [regexp -all -inline {\\S+} [drscan')
        contents = contents.replace('] " "]', ']]')
        for a, b in REPL:
            assert a in contents, a
            contents = contents.replace(a, b)
    return _write(filename, contents, *args, **kwargs)

openocd.write_to_file = _write_patched

