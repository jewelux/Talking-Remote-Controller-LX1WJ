"""Copy espeak-ng (translator and its own synthesizer) out of an espeak-ng checkout and patch it to read its data files from memory (espk_vfs).

Usage: python prepare_espeak.py ESPEAK_NG_CHECKOUT OUTDIR (make_library.py calls prepare())

Made with espeak-ng commit fe4ad0aa63a91d1ba3b90bb634e6aead00cd8aba (2026-12-15).

Patches (every one must apply exactly once, or the script stops):
  - GetFileLength() asks espk_vfs (sizes, -EISDIR for directories).
  - phontab/phonindex/phondata/intonations and the _dict file are used in
    place (pointers into flash), not copied into RAM, and never freed.
  - fopen() of voice and config files goes through espk_vfs_fopen().
  - The clause and phoneme buffers are sized for the firmware's short phrases,
    and the two phoneme-sized arrays on the stack are static.
"""
import shutil
import sys
from pathlib import Path

SOURCES = """common.c mnemonics.c error.c ieee80.c compiledata.c compiledict.c dictionary.c
encoding.c intonation.c langopts.c numbers.c phoneme.c phonemelist.c readclause.c setlengths.c
soundicon.c spect.c ssml.c synthdata.c synthesize.c tr_languages.c translate.c translateword.c
voices.c wavegen.c speech.c espeak_api.c""".split()
UCD = "case.c categories.c ctype.c proplist.c scripts.c tostring.c".split()

# What the upstream code triggers with the Arduino build's --warnings all. A library is
# built with the sketch's warning flags, and the firmware's own warnings must stay
# visible, so every vendored file starts with espeak_warnings.h, which turns these off.
UPSTREAM_WARNINGS = ("calloc-transposed-args", "char-subscripts", "format-overflow", "format-truncation",
                     "implicit-fallthrough", "maybe-uninitialized")

VFS_INCLUDE = '#define ESPK_VFS_REDIRECT\n#include "espk_vfs.h"\n'


def patch(text, old, new, name):
    n = text.count(old)
    if n != 1:
        sys.exit(f"{name}: expected one match, found {n}:\n{old}")
    return text.replace(old, new)


def add_vfs_include(text, name):
    # after the first #include "config.h"
    return patch(text, '#include "config.h"\n', '#include "config.h"\n' + VFS_INCLUDE, name)


def prepare(checkout, out):
    src = Path(checkout) / "src"
    out = Path(out)
    if out.exists():
        shutil.rmtree(out)
    (out / "espeak-ng").mkdir(parents=True)
    lib = src / "libespeak-ng"
    for f in SOURCES:
        shutil.copy(lib / f, out / f)
    for h in lib.glob("*.h"):
        shutil.copy(h, out / h.name)
    for f in UCD:
        shutil.copy(src / "ucd-tools" / "src" / f, out / ("ucd_" + f))
    shutil.copy(src / "ucd-tools" / "src" / "include" / "ucd" / "ucd.h", out / "ucd.h")
    for h in (src / "include" / "espeak-ng").glob("*.h"):
        shutil.copy(h, out / "espeak-ng" / h.name)

    def edit(name, fn):
        p = out / name
        t = p.read_text(encoding="utf-8")
        t = fn(t)
        p.write_text(t, encoding="utf-8", newline="\n")

    # ucd-tools include <ucd/ucd.h>; flatten
    for f in UCD:
        edit("ucd_" + f, lambda t: t.replace("#include \"ucd/ucd.h\"", "#include \"ucd.h\""))
    for p in out.glob("*.[ch]"):
        t = p.read_text(encoding="utf-8")
        t2 = t.replace("#include <ucd/ucd.h>", "#include \"ucd.h\"").replace("#include \"ucd/ucd.h\"", "#include \"ucd.h\"")
        if t2 != t:
            p.write_text(t2, encoding="utf-8", newline="\n")

    # 1. GetFileLength
    def common(t):
        t = add_vfs_include(t, "common.c")
        return patch(t, "int GetFileLength(const char *filename)\n{",
                     "int GetFileLength(const char *filename)\n{\n\treturn espk_vfs_length(filename);\n}\n\n"
                     "int GetFileLength_unused(const char *filename)\n{", "common.c")
    edit("common.c", common)

    # 2. phoneme data in place
    def synthdata(t):
        t = add_vfs_include(t, "synthdata.c")
        t = patch(t, "\tif ((f_in = fopen(buf, \"rb\")) == NULL)\n\t\treturn create_file_error_context(context, errno, buf);\n",
                  "\t{\n\t\tsize_t vlen = 0;\n\t\tconst void *vdata = espk_vfs_data(buf, &vlen);\n"
                  "\t\tif (vdata == NULL)\n\t\t\treturn create_file_error_context(context, ENOENT, buf);\n"
                  "\t\t*ptr = length == 0 ? NULL : (void *)vdata;\n"
                  "\t\tif (size != NULL)\n\t\t\t*size = length;\n\t\treturn ENS_OK;\n\t}\n"
                  "\tif ((f_in = fopen(buf, \"rb\")) == NULL)\n\t\treturn create_file_error_context(context, errno, buf);\n",
                  "synthdata.c")
        t = patch(t, "\tfree(phoneme_tab_data);\n\tfree(phoneme_index);\n\tfree(phondata_ptr);\n\tfree(tunes);\n",
                  "\t/* espk_vfs: the tables live in flash */\n", "synthdata.c")
        return t
    edit("synthdata.c", synthdata)

    # 3. dictionary in place
    def dictionary(t):
        t = add_vfs_include(t, "dictionary.c")
        t = patch(t, "\tfree(tr->data_dictlist);\n\ttr->data_dictlist = NULL;\n\ttr->data_dictrules = NULL;\n",
                  "\t/* espk_vfs: the dictionary lives in flash */\n\ttr->data_dictlist = NULL;\n"
                  "\ttr->data_dictrules = NULL;\n", "dictionary.c")
        t = patch(t, "\trelease_dictionary(tr);\n\n\tf = fopen(fname, \"rb\");",
                  "\trelease_dictionary(tr);\n\n\t{\n\t\tsize_t vlen = 0;\n"
                  "\t\tconst void *vdata = espk_vfs_data(fname, &vlen);\n"
                  "\t\tif (vdata == NULL || size <= 0) {\n"
                  "\t\t\tif (no_error == 0)\n\t\t\t\tfprintf(stderr, \"Can't read dictionary file: '%s'\\n\", fname);\n"
                  "\t\t\treturn 1;\n\t\t}\n"
                  "\t\ttr->data_dictlist = (char *)vdata;\n\t\tf = NULL;\n\t\tgoto have_dict;\n\t}\n\n"
                  "\tf = fopen(fname, \"rb\");", "dictionary.c")
        t = patch(t, "\tsize = fread(tr->data_dictlist, 1, size, f);\n\tfclose(f);\n",
                  "\tsize = fread(tr->data_dictlist, 1, size, f);\n\tfclose(f);\nhave_dict:\n", "dictionary.c")
        return t
    edit("dictionary.c", dictionary)
    edit("translate.c", lambda t: patch(t, "\tif (tr->data_dictlist != NULL)\n\t\tfree(tr->data_dictlist);\n",
                                        "\t/* espk_vfs: the dictionary lives in flash */\n", "translate.c"))

    # 4. smaller buffers: a clause of 300 bytes instead of 800, and the phoneme lists in
    #    proportion (upstream: 1000 phonemes for 800 bytes). Longer clauses are split.
    edit("translate.h", lambda t: patch(t, "#define N_TR_SOURCE      800", "#define N_TR_SOURCE      300",
                                        "translate.h"))
    edit("synthesize.h", lambda t: patch(t, "#define N_PHONEME_LIST 1000", "#define N_PHONEME_LIST 400",
                                         "synthesize.h"))

    # 5. the phoneme-sized arrays on the stack (13 KB at 400 phonemes) become static:
    #    neither function is reentrant, and a small task stack stays enough.
    edit("phonemelist.c", lambda t: patch(t, "\tPHONEME_LIST ph_list3[N_PHONEME_LIST];",
                                          "\tstatic PHONEME_LIST ph_list3[N_PHONEME_LIST];", "phonemelist.c"))
    edit("intonation.c", lambda t: patch(t, "\tSYLLABLE syllable_tab[N_PHONEME_LIST];",
                                         "\tstatic SYLLABLE syllable_tab[N_PHONEME_LIST];", "intonation.c"))

    # 6. text files (voices, config) through espk_vfs_fopen
    for f in ("voices.c", "langopts.c", "soundicon.c"):
        edit(f, lambda t, f=f: add_vfs_include(t, f))

    (out / "config.h").write_text(
        "#pragma once\n/* espeak-ng with its own synthesizer: no audio device, no async, no Klatt, no mbrola */\n"
        "#define HAVE_MKSTEMP 0\n#define HAVE_NBTOOL_CONFIG_H 0\n#define HAVE_DECL_OPTRESET 0\n"
        "#define HAVE_SYS_ENDIAN_H 0\n#define HAVE_ISWBLANK 1\n#define USE_ASYNC 0\n#define USE_KLATT 0\n"
        "#define USE_LIBPCAUDIO 0\n#define USE_LIBSONIC 0\n#define USE_MBROLA 0\n#define USE_SPEECHPLAYER 0\n"
        "#define PACKAGE_VERSION \"1.53.0\"\n#define PATH_ESPEAK_DATA \"/espeak\"\n",
        encoding="utf-8", newline="\n")
    (out / "espeak_warnings.h").write_text(
        "/* Upstream espeak-ng code, built with the firmware's warning flags. */\n#pragma once\n"
        + "".join(f'#pragma GCC diagnostic ignored "-W{w}"\n' for w in UPSTREAM_WARNINGS),
        encoding="utf-8", newline="\n")
    for p in out.glob("*.c"):
        p.write_text('#include "espeak_warnings.h"\n' + p.read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
    print(f"espeak-ng in {out}: {len(list(out.glob('*.c')))} C files")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    prepare(sys.argv[1], sys.argv[2])


if __name__ == "__main__":
    main()
