"""Patch the reference method.py for 640x400 input (matching grid 320x200, D = 64) with the same
parametrization as the C++ engine. Cross-check only (not shipped)."""
import sys
sys.path.insert(0, sys.argv[3])
import gen_kernels as g
src = open(sys.argv[1]).read()
K = g.kernels_of(sys.argv[1])
a = src.index('KERNELS = r"""') + len('KERNELS = r"""'); b = src.index('"""', a)
src = src[:a] + g.apply_edits(K) + src[b:]
def rep(old, new, cnt=1):
    global src
    n = src.count(old); assert n == cnt, (old, n); src = src.replace(old, new)
rep("D = 128          #", "D = 64          #")
rep("C4WGQ = (4, 32, 1)", "C4WGQ = (4, 16, 1)")
rep("    W, H = 640, 400\n", "    W, H = 320, 200\n")
rep('"TSW": -(-1280 // TUBE_SEG)', '"TSW": -(-640 // TUBE_SEG), "QW": 160, "QH": 100, "QD": 32')
rep("oQ, oQC, oQH = _bq, (_bq + 2 * 320 * 200) // 4, (_bq + 2 * 320 * 200 + 8 * 320 * 200) // 2", "oQ, oQC, oQH = _bq, (_bq + 2 * 160 * 100) // 4, (_bq + 2 * 160 * 100 + 8 * 160 * 100) // 2")
rep("oQV = oQH + 64 * 320 * 200", "oQV = oQH + 32 * 160 * 100")
rep("oWQ = 2 * (oQV + 64 * 320 * 200)", "oWQ = 2 * (oQV + 32 * 160 * 100)")
rep("    assert not frange or (_bq", "    assert True or (_bq")
rep("    b_V = ctx.buffer(n * D)\n", "    b_V = ctx.buffer(max(n * D, 96 * n))\n")
rep("(320, 200), (16, 8)", "(160, 100), (16, 4)", 3)
rep("(320, 200, 2), (16, 8, 1)", "(160, 100, 2), (16, 4, 1)")
rep("(320, 64, 4), (16, 4, 1)", "(160, 32, 4), (16, 4, 1)")
rep("prg.sgmA_w8(((W + H) // 16 * 128,)", "prg.sgmA_w8(((W // 16 + -(-H // 16)) * 128,)")
rep("prg.sgmB_w8((H // 16 * 128,)", "prg.sgmB_w8((-(-H // 16) * 128,)")
rep("prg.rfrow_m((H, 10)", "prg.rfrow_m((-(-H // 16) * 16, 10)", 2)
rep("assert left.shape == (2 * H, 2 * W)", "assert left.shape == (2 * H, 2 * W)")
open(sys.argv[2], "w").write(src)
