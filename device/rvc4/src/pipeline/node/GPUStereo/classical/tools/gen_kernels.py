#!/usr/bin/env python3
"""Generate classical_kernels.cpp from the reference method.py (stereo-autoresearch branch p7v2, commit 9fa4db0:
deploy-v2.12 with the input resolution / grid cell / D derived from the input, Phase 7): the OpenCL programs
verbatim (Python %-format templates) plus the node-specific edits listed in EDITS. The C++ engine performs the same
%-substitution as method.py's _pipeline() (see ClassicalStereo.cpp formatValues()).

method.py builds six programs per context: KERNELS and five Phase S programs that are a prefix of
KERNELS plus their own code (KERNELS_IMG / _RF / _Q / _BW: the shared defines before "/* Full-res
sparse census"; KERNELS_WI: everything before "#define WAVE_SGM 1"). They are composed here from the
EDITED KERNELS exactly as method.py composes them, and emitted as the main template plus, per extra
program, the length of its KERNELS prefix and its (edited) own code.

    gen_kernels.py <method.py> <out classical_kernels.cpp> [--ref-formatted out_dir [WxH]]

--ref-formatted writes each program formatted with method.py's own substitution dict for a WxH input (default
1280x800; GPU-only node values of the node-only keys SV8S / LD8) for a byte comparison with the C++ formatter.
"""
import ast
import os
import sys

TAG = "p7v2 9fa4db0"   # Phase 7 (v2.x): any input resolution (deploy-v2.12 + p7-base + p7b-cell4)

# Extra programs: (C++ name, method.py variable, KERNELS prefix marker)
PROGRAMS = [
    ("img", "KERNELS_IMG", "/* Full-res sparse census"),
    ("rf", "KERNELS_RF", "/* Full-res sparse census"),
    ("wi", "KERNELS_WI", "#define WAVE_SGM 1"),
    ("q", "KERNELS_Q", "/* Full-res sparse census"),
    ("bw", "KERNELS_BW", "/* Full-res sparse census"),
]

GUARD_ROW = ("int row = ((g - W / PP8A) * PP8A + p) * W, lastI = img[row];",
             "int ry = (g - W / PP8A) * PP8A + p, rok = ry < H;   /* row guard (H %% PP8A != 0) */\n"
             "        int row = min(ry, H - 1) * W, lastI = img[row];")
# 16-lane wave kernels with a lane count per pixel that is not a power of two (NT = D / 8 = 12, 24, ...): the
# reference's subgroup reductions / launches assume NT | 16 or 32. Pixels get NL = NT rounded up to 8 / 16 / 32
# lanes; the extra lanes (sub >= NT) behave as disparities with cost 255 (they never lower the per-step minimum),
# store nothing and never win the WTA. NL == NT (D 64, 128, 256): LOK is constant 1, the code is the reference's.
NL_DEFS = ("#define PP16 (WLS / NT)   /* pixels per work-group, NT lanes each */\n",
           "#define NL (NT <= 8 ? 8 : NT <= 16 ? 16 : 32)   /* lanes per pixel: NT rounded up to a power of two (node) */\n"
           "#define LOK (NL == NT || sub < NT)   /* lane of a real disparity chunk (node: NT not a power of two) */\n"
           "#define PP16 (WLS / NL)   /* pixels per work-group, NL lanes each */\n")
LANES = ("p = l / NT, sub = l %% NT", "p = l / NL, sub = l %% NL")
J_ST = ("V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);", "if (LOK) V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);")
J_LD = ("float8 v = convert_float8(V[(size_t)i * NT + sub]);", "float8 v = LOK ? convert_float8(V[(size_t)i * NT + sub]) : (float8)0.0f;")
LD_ST = ("Ld[(size_t)i * NT + sub] = convert_uchar8(L);", "if (LOK) Ld[(size_t)i * NT + sub] = convert_uchar8(L);")
SV_ST = ("Sv[(size_t)i * svs + sub] = convert_uchar8(", "if (LOK) Sv[(size_t)i * svs + sub] = convert_uchar8(")
LR_ST = ("Sv[(size_t)i * svs + NT + sub] = convert_uchar8(L);", "if (LOK) Sv[(size_t)i * svs + NT + sub] = convert_uchar8(L);")
SVB_RD = ("size_t os = (size_t)i * svs + sub;", "size_t os = (size_t)i * svs + (LOK ? sub : 0);")
KEY = ("int8 key = (S << 8) | dv;", "int8 key = LOK ? (S << 8) | dv : (int8)BIG;")
SQW = ("if (sl >= 0 && sl < 3) sqw", "if (LOK && sl >= 0 && sl < 3) sqw")

# Pre-census blur at BLR 6 (cell 4): the sums reach 255 x 4096^2 > INT_MAX. The reference's int sums give the right
# byte only through the wrap-around of the (uchar) cast (blur_v; the laptop reference output); its image variant
# (blur_vi, Adreno census path) saturates the negative value to 255 instead. Unsigned sums as research track B
# (sar-p7b blur_v / blur_vi): the same bytes as the reference's blur_v, and blur_vi now equal to it.
BLUR_V = ("    int v = 0;\n    for (int j = -BLR; j <= BLR; j++) v += BINW[j + BLR] * tmp[clamp(y + j, 0, H - 1) * W + x];",
          "    uint v = 0;   /* node: unsigned (255 x 4096^2 overflows int at BLR 6; as research track B) */\n"
          "    for (int j = -BLR; j <= BLR; j++) v += (uint)BINW[j + BLR] * tmp[clamp(y + j, 0, H - 1) * W + x];")
BLUR_2D = (("    int v = 0;\n    for (int j = -BLR; j <= BLR; j++) {", "    uint v = 0;   /* node: unsigned (overflows int at BLR 6) */\n    for (int j = -BLR; j <= BLR; j++) {"),
           ("v += BINW[j + BLR] * h;", "v += (uint)BINW[j + BLR] * (uint)h;"))

# (program, kernel scope start or None, old, new, expected count within the scope); applied in order.
# "main" edits KERNELS; the other programs' edits apply to their own code only (their prefix is the
# already edited KERNELS).
EDITS = [
    ("main", "void blur_v(", *BLUR_V, 1),
    ("main", "void blur3(", *BLUR_2D[0], 1),
    ("main", "void blur3(", *BLUR_2D[1], 1),
    ("img", "void blur_vi(", *BLUR_V, 1),
    ("img", "void blur3n(", *BLUR_2D[0], 1),
    ("img", "void blur3n(", *BLUR_2D[1], 1),
    # 8-lane wave kernels: layout macros (GPU-only: Sv pixel stride 16 with Lr in its upper half, as the reference at
    # NT = 16; the reference's NT stride overlaps the next pixel when NT < 16)
    ("main", None, "#define PP8A (WLSA8 / 8)\n",
     "#define PP8A (WLSA8 / 8)\n"
     "#define SV8S %(SV8S)d   /* 8-lane Sv pixel stride: 16 (GPU-only, Lr in the upper half), NT (GPU+CPU: the CPU reads Sv) */\n"
     "#define LD8(i) %(LD8)s   /* 8-lane Ld scratch: V's upper half when NT >= 16, else the Ld buffer */\n", 1),
    ("main", "void sgmA_w8(", "V[(size_t)i * NT + 8 + sub]", "LD8(i)", 2),
    ("main", "void sgmA_w8(", "Sv[(size_t)i * NT + sub]", "Sv[(size_t)i * SV8S + sub]", 1),
    ("main", "void sgmA_w8(", *GUARD_ROW, 1),
    ("main", "void sgmA_w8(", "            Sv[(size_t)i * NT + 8 + sub] = convert_uchar8(L);",
     "            if (rok) Sv[(size_t)i * SV8S + 8 + sub] = convert_uchar8(L);", 1),
    ("main", "void sgmB_w8(", "size_t o = (size_t)i * NT + sub;", "size_t o = (size_t)i * SV8S + sub;", 1),
    # 16-lane wave kernels: NL lanes per pixel
    ("main", None, *NL_DEFS, 1),
    ("main", None, "#if NT >= 32   /* Phase 7: D 256 -> 32 lanes per pixel */", "#if NL >= 32   /* Phase 7: D 256 -> 32 lanes per pixel */", 1),
    ("main", "void sgmA_w(", *LANES, 1),
    ("main", "void sgmA_w(", *J_ST, 2),
    ("main", "void sgmA_w(", *J_LD, 1),
    ("main", "void sgmA_w(", *LD_ST, 1),
    ("main", "void sgmA_w(", *SV_ST, 1),
    ("main", "void sgmA_w(", *LR_ST, 1),
    ("main", "void sgmB_w(", *LANES, 1),
    ("main", "void sgmB_w(", *SVB_RD, 1),
    ("main", "void sgmB_w(", *KEY, 1),
    ("main", "void sgmB_w(", *SQW, 1),
    # wave kernels through image views: as in KERNELS
    ("wi", "void sgmA_wi(", *LANES, 1),
    ("wi", "void sgmA_wi(", *J_ST, 2),
    ("wi", "void sgmA_wi(", *J_LD, 1),
    ("wi", "void sgmA_wi(", *LD_ST, 1),
    ("wi", "void sgmA_wi(", *SV_ST, 1),
    ("wi", "void sgmA_wi(", *LR_ST, 1),
    ("wi", "void sgmB_wi(", *LANES, 1),
    ("wi", "void sgmB_wi(", *SVB_RD, 1),
    ("wi", "void sgmB_wi(", *KEY, 1),
    ("wi", "void sgmB_wi(", *SQW, 1),
    ("wi", "void sgmA_w8i(", "V[(size_t)i * NT + 8 + sub]", "LD8(i)", 2),
    ("wi", "void sgmA_w8i(", "Sv[(size_t)i * NT + sub]", "Sv[(size_t)i * SV8S + sub]", 1),
    ("wi", "void sgmA_w8i(", *GUARD_ROW, 1),
    ("wi", "void sgmA_w8i(", "            Sv[(size_t)i * NT + 8 + sub] = convert_uchar8(L);",
     "            if (rok) Sv[(size_t)i * SV8S + 8 + sub] = convert_uchar8(L);", 1),
    ("wi", "void sgmB_w8i(", "(int2)(x * NT + sub, ys_)", "(int2)(x * SV8S + sub, ys_)", 1),
    ("wi", "void sgmB_w8i(", "(int2)(x * NT + 8 + sub, ys_)", "(int2)(x * SV8S + 8 + sub, ys_)", 1),
]


def module_strings(path):
    """method.py's module-level assignments of KERNELS and the extra program strings (+ _section)."""
    tree = ast.parse(open(path).read())
    env = {}
    names = {"KERNELS"} | {p[1] for p in PROGRAMS}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "_section":
            exec(compile(ast.Module([node], []), path, "exec"), env)
    nodes = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) in names:
            nodes[node.targets[0].id] = node
    assert set(nodes) == names, names - set(nodes)
    return env, nodes


def scoped_replace(src, scope, old, new, cnt):
    if scope is None:
        n = src.count(old)
        assert n == cnt, (old, n, cnt)
        return src.replace(old, new)
    a = src.index(scope)
    b = src.find("__kernel", a)
    b = len(src) if b < 0 else b
    seg = src[a:b]
    assert seg.count(old) == cnt, (scope, old, seg.count(old), cnt)
    return src[:a] + seg.replace(old, new) + src[b:]


def build(path):
    """-> (edited KERNELS, [(name, prefix length, edited own code)])"""
    env, nodes = module_strings(path)
    exec(compile(ast.Module([nodes["KERNELS"]], []), path, "exec"), env)
    main = env["KERNELS"]
    for prog, scope, old, new, cnt in EDITS:
        if prog == "main":
            main = scoped_replace(main, scope, old, new, cnt)
    env["KERNELS"] = main
    out = []
    for name, var, marker in PROGRAMS:
        exec(compile(ast.Module([nodes[var]], []), path, "exec"), env)   # composed from the edited KERNELS
        s = env[var]
        pre = main[:main.index(marker)]
        assert s.startswith(pre), name
        own = s[len(pre):]
        for prog, scope, old, new, cnt in EDITS:
            if prog == name:
                own = scoped_replace(own, scope, old, new, cnt)
        out.append((name, len(pre), own))
    return main, out


def ref_format(src, path, fw=1280, fh=800):
    """method.py's substitution dict (module defaults) for a fw x fh input, evaluated from the file's constants."""
    import math
    import numpy as np
    tree = ast.parse(open(path).read())
    env = {"np": np, "math": math}
    for node in tree.body:   # module-level constant assignments and the geometry helpers only
        if isinstance(node, ast.FunctionDef) and node.name in ("_blr", "_cell", "_geom"):
            exec(compile(ast.Module([node], []), path, "exec"), env)
        if isinstance(node, ast.Assign) and not (isinstance(node.value, ast.Constant) and isinstance(node.value.value, str) and len(node.value.value) > 1000):
            try:
                exec(compile(ast.Module([node], []), path, "exec"), env)
            except Exception:
                pass
    env["CELL"] = env["_cell"]((fh, fw))
    W, H, D = env["_geom"]((fh, fw), env["CELL"])
    env.update(W=W, H=H, D=D)
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_pipeline")
    asg = next(n for n in ast.walk(fn) if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", None) == "kparams")
    d = eval(compile(ast.Expression(asg.value), path, "eval"), env)
    nt = D // 8
    d.update(SV8S=16, LD8="V[(size_t)(i) * NT + 8 + sub]" if nt >= 16 else "Ld[(size_t)(i) * NT + sub]")
    return src % d


def cstr(name, s):
    assert ")CLSRC\"" not in s
    return f"const char* const {name} = R\"CLSRC({s})CLSRC\";\n\n"


def main():
    path, out = sys.argv[1], sys.argv[2]
    src, progs = build(path)
    with open(out, "w") as f:
        f.write(f"// GENERATED by tools/gen_kernels.py from stereo-autoresearch method.py (tag {TAG}).\n")
        f.write("// Python %-format templates: substituted at runtime by ClassicalStereo (kernelSource). Do not edit by hand.\n")
        f.write("#include \"classical_kernels.h\"\n\nnamespace classical {\n\n")
        f.write(cstr("kKernelTemplate", src))
        for name, plen, own in progs:
            f.write(cstr(f"kKernelOwn_{name}", own))
        f.write("const KernelProgram kKernelPrograms[] = {\n")
        for name, plen, own in progs:
            f.write(f"    {{\"{name}\", {plen}, kKernelOwn_{name}}},\n")
        f.write("};\nconst int kKernelProgramCount = %d;\n\n}  // namespace classical\n" % len(progs))
    if "--ref-formatted" in sys.argv:
        k = sys.argv.index("--ref-formatted")
        od = sys.argv[k + 1]
        fw, fh = map(int, sys.argv[k + 2].split("x")) if len(sys.argv) > k + 2 else (1280, 800)
        os.makedirs(od, exist_ok=True)
        open(os.path.join(od, "main.cl"), "w").write(ref_format(src, path, fw, fh))
        for name, plen, own in progs:
            open(os.path.join(od, name + ".cl"), "w").write(ref_format(src[:plen] + own, path, fw, fh))


if __name__ == "__main__":
    main()
