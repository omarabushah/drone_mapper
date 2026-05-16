#!/usr/bin/env python3
"""
Patch mp-units v2.5.0 for GCC < 12.

GCC 11 has two bugs that prevent mp-units from compiling:

1. Deduction guides may not be defined inside a class body (CWG 2466).
   The `quantity_formatter` deduction guide in quantity.h triggers this.
   Fix: remove the two-line deduction guide.

2. Concept-constrained partial specialisations of an out-of-namespace template
   (fmt::formatter) are incorrectly treated as redefinitions of each other when
   the constraints differ only in concept identity.
   Fix: wrap each formatter<> class (plus its preceding template<>/requires lines)
   in  #if !defined(__GNUC__) || __GNUC__ >= 12 / #endif.
   Since our project never prints mp-units types we lose nothing at runtime.
"""

import sys, re

GUARD_OPEN  = "#if !defined(__GNUC__) || __GNUC__ >= 12  // mp-units GCC-11 patch\n"
GUARD_CLOSE = "#endif  // mp-units GCC-11 patch\n"


def find_class_end(lines, class_line_idx):
    """Find the line index of the closing `};` for the top-level class whose
    `class … {` line is at class_line_idx.

    Top-level class members are always indented, so the outer `};` appears at
    column 0 (no leading whitespace).  This avoids having to tokenise the C++
    source to balance braces, which would fail on braces inside char/string
    literals like  *it == '}').
    """
    for i in range(class_line_idx + 1, len(lines)):
        if re.match(r'^};', lines[i]):
            return i
    raise ValueError(f"No top-level '}};' found after class at line {class_line_idx + 1}")


def find_template_start(lines, class_line_idx):
    """Walk backwards from the `class` line to find the first line of the
    surrounding template<>/requires block, including any #if/#else/#endif
    preprocessor conditionals that are part of the template declaration."""
    i = class_line_idx - 1
    while i >= 0:
        s = lines[i].strip()
        if (s.startswith('template<') or
                s.startswith('requires ') or s.startswith('requires\t') or
                s.startswith('#if ') or s.startswith('#ifdef ') or
                s.startswith('#ifndef ') or s.startswith('#else') or
                s.startswith('#endif')):
            i -= 1
        else:
            break
    return i + 1


def wrap_formatter_classes(path):
    with open(path) as f:
        lines = f.readlines()

    patches = []
    for i, line in enumerate(lines):
        if re.match(r'^class MP_UNITS_STD_FMT::formatter<', line):
            tmpl_start = find_template_start(lines, i)
            end        = find_class_end(lines, i)
            patches.append((tmpl_start, end))

    if not patches:
        print(f"  no formatter classes found in {path}")
        return

    # Insert guards back-to-front so line indices stay valid.
    for (start, end) in reversed(patches):
        lines.insert(end + 1, GUARD_CLOSE)
        lines.insert(start,   GUARD_OPEN)

    with open(path, 'w') as f:
        f.writelines(lines)

    print(f"  wrapped {len(patches)} formatter class(es) in {path}")


def remove_deduction_guide(path):
    with open(path) as f:
        content = f.read()

    before = len(content)
    content = re.sub(
        r"  template<typename OutputIt, typename\.\.\. Args>\n"
        r"  quantity_formatter\(const formatter&, OutputIt, Args\.\.\.\)"
        r" -> quantity_formatter<OutputIt>;\n",
        "",
        content,
    )
    with open(path, 'w') as f:
        f.write(content)

    if len(content) < before:
        print(f"  removed deduction guide in {path}")
    else:
        print(f"  deduction guide already absent in {path}")


if len(sys.argv) != 2:
    print("usage: patch_mp_units_gcc11.py <mp-units-source-dir>")
    sys.exit(1)

src = sys.argv[1]
fw  = f"{src}/src/core/include/mp-units/framework"

print("Applying mp-units GCC-11 compatibility patches …")
remove_deduction_guide(f"{fw}/quantity.h")
wrap_formatter_classes(f"{fw}/quantity.h")
wrap_formatter_classes(f"{fw}/unit.h")
wrap_formatter_classes(f"{fw}/dimension.h")
print("Done.")
